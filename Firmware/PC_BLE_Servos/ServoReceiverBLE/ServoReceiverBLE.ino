#include "LinkConfig.h"
#include "HeadConfig.h"
#include "ServoTravel.h"
#include "ServoMotion.h"
#include "MotionSettings.h"
#include "PcBleChannel.h"
#include <NimBLEDevice.h> // NimBLE-Arduino 2.3.9 (2.x callback API)
#include <ESP32Servo.h>
#include <atomic>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

constexpr int PAN_SERVO_PIN = 20;
constexpr int TILT_SERVO_PIN = 10;
Servo panServo, tiltServo;
ServoMotion panMotion, tiltMotion;
ServoSettings servoSettings;
MotionSettings motionSettings;
bool manualServoControl=false;
NimBLEServer *server = nullptr;
NimBLECharacteristic *statusCharacteristic = nullptr;
QueueHandle_t commandQueue = nullptr;
NimBLECharacteristic *headChannel = nullptr;
struct HeadArrival { HeadSample sample; uint32_t receivedAt, epoch; };
QueueHandle_t headQueue = nullptr;
struct ConfigArrival { HeadConfigMessage message; uint32_t epoch; };
QueueHandle_t configQueue = nullptr;
bool configurationOverride = false;
HeadConfigMessage pendingConfig;
bool configWaiting = false;
uint32_t configSentAt = 0;
HeadArrival lastHead{};
bool haveHead = false;
BlePeers peers;
PcBleChannel pcChannel(peers);
bool processingPcCommand=false,configurationFromPc=false;
uint32_t seenEpoch = 0;
constexpr uint32_t SERVO_STEP_MS = 10, STATUS_PERIOD_MS = 100;
int panAngle = SERVO_CENTER, tiltAngle = SERVO_CENTER;
int panTarget = SERVO_CENTER, tiltTarget = SERVO_CENTER;
uint32_t lastCommand = 0, lastStep = 0, lastPrint = 0, lastStatus = 0;
uint32_t controllerSession = 0, acceptedSequence = 0;
bool haveCommand = false, commandEnabled = false, localOverride = false;
StickReading lastStick{};
// A reboot must not command a blind return to center or restart tracking.
bool releaseRequested = true, outputsReleased = true, startupLocked = true;

// BLE callbacks run in the host task. They never drive servos or change targets.
class ConnectionCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, NimBLEConnInfo &) override {
    // Keep advertising so the headset and the PC can connect independently.
    if (s->getConnectedCount()<CONFIG_BT_NIMBLE_MAX_CONNECTIONS) NimBLEDevice::startAdvertising();
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &info, int) override {
    pcChannel.disconnected(info.getConnHandle());
    peers.disconnect(info.getConnHandle());
    NimBLEDevice::startAdvertising();
  }
} connectionCallbacks;

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *characteristic, NimBLEConnInfo &info) override {
    const NimBLEAttValue value = characteristic->getValue();
    if (value.size()!=sizeof(ControlPacket) && value.size()!=sizeof(ThumbCommand)) return;
    ReceivedCommand command = {};
    memcpy(&command.packet, value.data(), sizeof(command.packet));
    if (!validCommand(command.packet)) return;
    if (value.size()==sizeof(ThumbCommand)) {
      memcpy(&command.stick,value.data()+sizeof(ControlPacket),sizeof(StickReading));
      if (!validStick(command.stick)) return;
    }
    if (!peers.claimHead(info.getConnHandle())) return;
    command.receivedAt = millis();
    command.connectionEpoch = peers.headEpoch.load();
    // Keep only the latest target: an old queue cannot prolong motion.
    xQueueOverwrite(commandQueue, &command);
  }
} commandCallbacks;

class HeadCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &info) override {
    if (peers.head.load()!=info.getConnHandle()) return;
    const NimBLEAttValue bytes = c->getValue();
    if (bytes.size() != sizeof(HeadSample)) return;
    HeadConfigMessage config;
    memcpy(&config, bytes.data(), sizeof(config));
    if (validHeadEnvelope(config)) {
      ConfigArrival arrival{config, peers.headEpoch.load()};
      xQueueSend(configQueue, &arrival, 0);
      return;
    }
    HeadArrival arrival{};
    memcpy(&arrival.sample, bytes.data(), sizeof(HeadSample));
    if (arrival.sample.magic != PACKET_MAGIC || arrival.sample.version != PROTOCOL_VERSION ||
        (arrival.sample.flags & ~3)) return;
    arrival.receivedAt = millis();
    arrival.epoch = peers.headEpoch.load();
    xQueueOverwrite(headQueue, &arrival);
  }
} headCallbacks;

bool notifyHead(const uint8_t *data,size_t length) {
  const uint16_t handle=peers.head.load();
  return handle!=BlePeers::NONE && headChannel->notify(data,length,handle);
}

void outputLine(const char *line,size_t length) {
  if (Serial && Serial.availableForWrite()>=int(length)) Serial.write(reinterpret_cast<const uint8_t *>(line),length);
  pcChannel.publish(line,length,true);
}

bool recentHead() {
  return haveHead && peers.headConnected() && lastHead.epoch == peers.headEpoch.load() &&
         millis() - lastHead.receivedAt < 300;
}

bool remoteActive() {
  return peers.headConnected() && peers.headEpoch.load() == seenEpoch &&
         haveCommand && commandEnabled && !releaseRequested && !localOverride &&
         millis() - lastCommand < LINK_TIMEOUT_MS;
}

void receiveCommands() {
  const uint32_t epoch = peers.headEpoch.load();
  if (epoch != seenEpoch) {
    seenEpoch = epoch;
    haveCommand = false; commandEnabled = false;
    if (configurationOverride) { configurationOverride=false; localOverride=false; }
    if (!localOverride) { panTarget = panAngle; tiltTarget = tiltAngle; }
  }
  ReceivedCommand received;
  if (xQueueReceive(commandQueue, &received, 0) != pdTRUE) return;
  const ControlPacket &packet = received.packet;
  if (!peers.headConnected() || peers.headEpoch.load() != epoch || received.connectionEpoch != epoch ||
      millis() - received.receivedAt >= LINK_TIMEOUT_MS) return;
  if (haveCommand && packet.session == controllerSession &&
      int32_t(packet.sequence - acceptedSequence) <= 0) return;
  controllerSession = packet.session; acceptedSequence = packet.sequence;
  // Use the arrival time, not the time the main loop processes the packet.
  lastCommand = received.receivedAt; haveCommand = true;
  lastStick = received.stick;
  commandEnabled = (packet.flags & COMMAND_ENABLE) && !startupLocked;
  if (packet.flags & COMMAND_RECENTER) {
    startupLocked=false;
    // This flag comes only from an explicit headset/PC recenter request.
    localOverride=false; manualServoControl=false; configurationOverride=false; configurationFromPc=false;
    configWaiting=false; commandEnabled=false;
    panTarget=panAngle; tiltTarget=tiltAngle;
  }
  if ((packet.flags & COMMAND_RELEASE) && !manualServoControl) {
    // Releasing pulses also overrides local USB control.
    localOverride = false; releaseRequested = true;
    panTarget = panAngle; tiltTarget = tiltAngle;
  } else if (!localOverride) {
    if (commandEnabled) releaseRequested = false;
    if (commandEnabled) {
      panTarget = servoSettings.travel.pan.map(packet.pan,90);
      tiltTarget = servoSettings.travel.tilt.map(packet.tilt,180);
    }
    else { panTarget = panAngle; tiltTarget = tiltAngle; }
  }
}

void printHeadConfig(const HeadConfigMessage &message) {
  char line[160];
  const int n=snprintf(line,sizeof(line),"HC1,%lu,%lu,%u,%u,%u,%d,%d,%u,%u,%u,%u\n",
    (unsigned long)millis(), (unsigned long)message.request, unsigned(message.operation),
    unsigned(message.result), unsigned(message.step), int(message.panInput), int(message.tiltInput),
    unsigned(message.panPositive), unsigned(message.panNegative),
    unsigned(message.tiltPositive), unsigned(message.tiltNegative));
  if (n>0 && n<int(sizeof(line))) outputLine(line,n);
}

void receiveHeadConfig() {
  ConfigArrival arrival;
  while (xQueueReceive(configQueue, &arrival, 0)==pdTRUE) {
    if (!peers.headConnected() || arrival.epoch!=peers.headEpoch.load()) continue;
    printHeadConfig(arrival.message);
    if (configWaiting && arrival.message.request==pendingConfig.request) {
      if (arrival.message.result==HEAD_BUSY) configSentAt=millis();
      else configWaiting=false;
    }
    if (configurationOverride && arrival.message.request==pendingConfig.request &&
        (arrival.message.step==0 || arrival.message.step==6)) {
      configurationOverride=false; configurationFromPc=false; localOverride=false; commandEnabled=false;
      panTarget=panAngle; tiltTarget=tiltAngle;
      xQueueReset(commandQueue);
    }
  }
  if (configWaiting && millis()-configSentAt>2500) {
    pendingConfig.result=HEAD_TIMEOUT;
    printHeadConfig(pendingConfig);
    configWaiting=false;
  }
}

void configureHead(const char *line) {
  unsigned operation, step, positivePan, negativePan, positiveTilt, negativeTilt;
  unsigned long request;
  int panInput, tiltInput, used=0;
  if (sscanf(line, "@H,%u,%lu,%u,%d,%d,%u,%u,%u,%u%n", &operation, &request, &step,
      &panInput, &tiltInput, &positivePan, &negativePan, &positiveTilt, &negativeTilt, &used)!=9 ||
      line[used]!='\0' || operation<HEAD_QUERY || operation>HEAD_CAL_CANCEL || request==0 ||
      step>5 || panInput<-3 || panInput>3 || tiltInput<-3 || tiltInput>3 ||
      positivePan>36000 || negativePan>36000 || positiveTilt>36000 || negativeTilt>36000) return;
  HeadConfigMessage message;
  message.operation=uint8_t(operation); message.request=request; message.step=uint8_t(step);
  message.panInput=int8_t(panInput); message.tiltInput=int8_t(tiltInput);
  message.panPositive=positivePan; message.panNegative=negativePan;
  message.tiltPositive=positiveTilt; message.tiltNegative=negativeTilt;
  if (operation==HEAD_APPLY && !validHeadMapping(message)) {
    message.result=HEAD_INVALID; printHeadConfig(message); return;
  }
  if (!recentHead()) { message.result=HEAD_NO_LINK; printHeadConfig(message); return; }
  if (operation!=HEAD_QUERY) {
    configurationFromPc=processingPcCommand;
    manualServoControl=false;
    configurationOverride=true; localOverride=true; commandEnabled=false;
    panTarget=panAngle; tiltTarget=tiltAngle;
  }
  pendingConfig=message; configSentAt=millis(); configWaiting=true;
  if (!notifyHead(reinterpret_cast<const uint8_t *>(&message), sizeof(message))) {
    message.result=HEAD_NO_LINK; printHeadConfig(message); configWaiting=false;
  }
}

void configureServo(const char *requestLine) {
  ServoRequest request;
  if (!parseServoRequest(requestLine,request)) return;
  bool changed=false;
  const ServoReply response=servoSettings.process(request,panAngle,tiltAngle,
    panTarget,tiltTarget,manualServoControl,configurationOverride,changed);
  if (changed) {
    localOverride=true; manualServoControl=true; commandEnabled=false;
    // Saving limits holds position unless it lies outside the new limits.
    // Saving alone does not reattach outputs that the user released.
    if (request.operation!=2) { releaseRequested=false; startupLocked=false; }
    if (recentHead()) {
      const uint8_t key='x'; notifyHead(&key,1);
    }
  }
  const auto &p=response.travel.pan; const auto &t=response.travel.tilt;
  char line[160];
  const int n=snprintf(line,sizeof(line),"SC1,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
    (unsigned long)millis(),(unsigned long)response.id,response.operation,response.result,
    p.minimum,p.center,p.maximum,t.minimum,t.center,t.maximum,response.panTarget,response.tiltTarget);
  if (n>0 && n<int(sizeof(line))) outputLine(line,n);
}

void configureMotion(const char *line) {
  MotionRequest request;
  if (!parseMotionRequest(line,request)) return;
  const int result=motionSettings.process(request);
  panMotion.setMaxSpeed(motionSettings.speed);
  tiltMotion.setMaxSpeed(motionSettings.speed);
  char reply[96];
  const int n=snprintf(reply,sizeof(reply),"MC1,%lu,%lu,%d,%d,%d\n",
      (unsigned long)millis(),(unsigned long)request.id,request.operation,result,motionSettings.speed);
  if (n>0 && n<int(sizeof(reply))) outputLine(reply,n);
}

void localKey(char key) {
    if (key == 'i' && recentHead()) {
      manualServoControl=false;
      localOverride = false; commandEnabled = false;
      panTarget = panAngle; tiltTarget = tiltAngle;
      notifyHead(reinterpret_cast<const uint8_t *>(&key), 1);
      return;
    }
    if (key == 'x') {
      manualServoControl=false;
      localOverride = true; commandEnabled = false;
      panTarget = panAngle; tiltTarget = tiltAngle;
      if (recentHead()) notifyHead(reinterpret_cast<const uint8_t *>(&key), 1);
      return;
    }
    if (key == 'r') {
      manualServoControl=false;
      localOverride = false; commandEnabled = false;
      panTarget = panAngle; tiltTarget = tiltAngle;
      Serial.println("BLE selected; waiting for a new command.");
      return;
    }
    if (key == 'v') {
      manualServoControl=false;
      if (recentHead()) notifyHead(reinterpret_cast<const uint8_t *>(&key), 1);
      localOverride = true; releaseRequested = true;
      panTarget = panAngle; tiltTarget = tiltAngle;
      return;
    }
    if (key != 'q' && key != 'w' && key != 'a' && key != 's' && key != 'c') return;
    if (!localOverride) { panTarget = panAngle; tiltTarget = tiltAngle; }
    localOverride = true;
    manualServoControl = true;
    startupLocked = false;
    releaseRequested = false;
    if (recentHead()) { const uint8_t stop='x'; notifyHead(&stop,1); }
    switch (key) {
      case 'q': panTarget -= 5; break;
      case 'w': panTarget += 5; break;
      case 'a': tiltTarget -= 5; break;
      case 's': tiltTarget += 5; break;
      case 'c': panTarget=servoSettings.travel.pan.center; tiltTarget=servoSettings.travel.tilt.center; break;
    }
    panTarget=servoSettings.travel.pan.clamp(panTarget);
    tiltTarget=servoSettings.travel.tilt.clamp(tiltTarget);

}

void localKeys() {
  static char configLine[128];
  static size_t configLength=0;
  static bool readingConfig=false, overflow=false;
  static uint32_t lastConfigByte=0;
  if (readingConfig && millis()-lastConfigByte>1000) { readingConfig=false; configLength=0; }
  while (Serial.available()) {
    const char key = Serial.read();
    if (key=='@') { readingConfig=true; overflow=false; configLength=0; }
    if (readingConfig) {
      lastConfigByte=millis();
      if (key=='\n') {
        configLine[configLength]='\0';
        if (!overflow) {
          if (configLine[1]=='S') configureServo(configLine);
          else if (configLine[1]=='M') configureMotion(configLine);
          else configureHead(configLine);
        }
        readingConfig=false; configLength=0;
      } else if (key!='\r') {
        if (configLength<sizeof(configLine)-1) configLine[configLength++]=key;
        else overflow=true;
      }
      continue;
    }
    localKey(key);
  }
}

bool attachOutputs() {
  if (!panServo.attached()) panServo.attach(PAN_SERVO_PIN, PULSE_MIN_US, PULSE_MAX_US);
  if (!tiltServo.attached()) tiltServo.attach(TILT_SERVO_PIN, PULSE_MIN_US, PULSE_MAX_US);
  if (!panServo.attached() || !tiltServo.attached()) {
    panServo.detach(); tiltServo.detach();
    return false;
  }
  panServo.writeMicroseconds(panMotion.pulse());
  tiltServo.writeMicroseconds(tiltMotion.pulse());
  return true;
}

void pcCommands() {
  static PcLineBuffer line;
  static uint32_t seenPcEpoch=0,seenFaults=0,lastByte=0;
  const uint32_t epoch=peers.pcEpoch.load();
  if (seenPcEpoch!=epoch) {
    seenPcEpoch=epoch; line.reset();
    if (configurationFromPc) {
      const uint8_t stop='x'; notifyHead(&stop,1);
      configurationFromPc=false; configurationOverride=false; configWaiting=false;
      localOverride=false; commandEnabled=false; panTarget=panAngle; tiltTarget=tiltAngle;
    }
  }
  if (seenFaults!=pcChannel.faults()) {
    seenFaults=pcChannel.faults(); line.reset(); pcChannel.clearInput();
  }
  if (millis()-lastByte>1000) line.reset();
  PcBleChannel::Chunk chunk;
  while (pcChannel.receive(chunk)) {
    if (chunk.epoch!=epoch || !pcChannel.connected() || millis()-chunk.at>1000) { line.reset(); continue; }
    lastByte=millis();
    for (unsigned i=0;i<chunk.length;++i) if (line.feed(chunk.data[i])) {
      processingPcCommand=true;
      if (line.text[0]=='@' && line.text[1]=='S') configureServo(line.text);
      else if (line.text[0]=='@' && line.text[1]=='M') configureMotion(line.text);
      else if (line.text[0]=='@' && line.text[1]=='H') configureHead(line.text);
      else if (line.text[1]=='\0' && (line.text[0]=='i' || line.text[0]=='x' || line.text[0]=='v')) localKey(line.text[0]);
      processingPcCommand=false;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  delay(1000);
  servoSettings.load();
  motionSettings.load();
  panMotion.setMaxSpeed(motionSettings.speed);
  tiltMotion.setMaxSpeed(motionSettings.speed);
  panAngle=panTarget=servoSettings.travel.pan.center;
  tiltAngle=tiltTarget=servoSettings.travel.tilt.center;
  panMotion.reset(panAngle); tiltMotion.reset(tiltAngle);
  pinMode(PAN_SERVO_PIN, OUTPUT); digitalWrite(PAN_SERVO_PIN, LOW);
  pinMode(TILT_SERVO_PIN, OUTPUT); digitalWrite(TILT_SERVO_PIN, LOW);
  Serial.printf("Receiver boot; reset reason %d. Servo pulses OFF until explicit recenter/manual move.\n",int(esp_reset_reason()));
  commandQueue = xQueueCreate(1, sizeof(ReceivedCommand));
  headQueue = xQueueCreate(1, sizeof(HeadArrival));
  configQueue = xQueueCreate(4, sizeof(ConfigArrival));
  if (!commandQueue || !headQueue || !configQueue) {
    Serial.println("Queue allocation failed; reset board.");
    while (true) delay(1000);
  }
  panServo.setPeriodHertz(50); tiltServo.setPeriodHertz(50);
  // Do not attach here: actual shaft positions are unknown after a power loss.
  NimBLEDevice::init("C3-Gimbal-RX");
  NimBLEDevice::setPower(3);
  NimBLEDevice::setMTU(247);
  static_assert(CONFIG_BT_NIMBLE_MAX_CONNECTIONS>=2,"Headset and PC need two BLE connections");
  server = NimBLEDevice::createServer();
  server->setCallbacks(&connectionCallbacks);
  NimBLEService *service = server->createService(SERVICE_UUID);
  NimBLECharacteristic *commands = service->createCharacteristic(
    COMMAND_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR,
    sizeof(ThumbCommand));
  commands->setCallbacks(&commandCallbacks);
  statusCharacteristic = service->createCharacteristic(
    STATUS_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY, sizeof(StatusPacket));
  headChannel = service->createCharacteristic(HEAD_UUID, NIMBLE_PROPERTY::WRITE_NR |
    NIMBLE_PROPERTY::NOTIFY, sizeof(HeadSample));
  headChannel->setCallbacks(&headCallbacks);
  service->start();
  if (!pcChannel.begin(server)) {
    Serial.println("PC Bluetooth queue allocation failed; reset receiver.");
    while (true) delay(1000);
  }
  NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
  // Put the full name in the scan response; a 128-bit service UUID already
  // occupies most of the 31-byte primary advertisement.
  advertising->enableScanResponse(true);
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setName("C3-Gimbal-RX");
  Serial.println(advertising->start() ? "Advertising C3-Gimbal-RX; separate headset and PC Bluetooth links ready." :
                                      "BLE advertising failed; reset board.");
  Serial.printf("GPIO%d pan, GPIO%d tilt. q/w/a/s local; c center; r BLE; v release pulses.\n",
                PAN_SERVO_PIN, TILT_SERVO_PIN);
}

void loop() {
  receiveCommands();
  if (xQueueReceive(headQueue, &lastHead, 0) == pdTRUE) haveHead = true;
  receiveHeadConfig();
  localKeys();
  pcCommands();
  if (releaseRequested) {
    if (!outputsReleased) {
      panServo.detach(); tiltServo.detach();
      pinMode(PAN_SERVO_PIN, OUTPUT); digitalWrite(PAN_SERVO_PIN, LOW);
      pinMode(TILT_SERVO_PIN, OUTPUT); digitalWrite(TILT_SERVO_PIN, LOW);
      outputsReleased = true;
    }
  } else if (outputsReleased) {
    if (attachOutputs()) outputsReleased = false;
    else { releaseRequested = true; commandEnabled = false; }
  }
  if (!localOverride && !remoteActive()) { panTarget = panAngle; tiltTarget = tiltAngle; }
  const uint32_t now = millis();
  const bool motionAllowed=!outputsReleased && !startupLocked &&
    ((localOverride && manualServoControl) || remoteActive());
  if (!motionAllowed) { panMotion.stop(); tiltMotion.stop(); lastStep=now; }
  if (motionAllowed && now - lastStep >= SERVO_STEP_MS) {
    const uint32_t elapsed=now-lastStep;
    lastStep = now;
    panMotion.advance(panTarget,elapsed,servoSettings.travel.pan.minimum,servoSettings.travel.pan.maximum);
    tiltMotion.advance(tiltTarget,elapsed,servoSettings.travel.tilt.minimum,servoSettings.travel.tilt.maximum);
    panAngle=int(lroundf(panMotion.angle())); tiltAngle=int(lroundf(tiltMotion.angle()));
    panServo.writeMicroseconds(panMotion.pulse());
    tiltServo.writeMicroseconds(tiltMotion.pulse());
  }
  if (peers.headConnected() && now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    StatusPacket status = {PACKET_MAGIC, PROTOCOL_VERSION,
      uint8_t((remoteActive() ? STATUS_ACTIVE : 0) | (localOverride ? STATUS_LOCAL : 0) |
              (outputsReleased ? STATUS_RELEASED : 0)),
      controllerSession, acceptedSequence, int16_t(panAngle), int16_t(tiltAngle),
      uint16_t(outputsReleased ? 0 : panMotion.pulse()),
      uint16_t(outputsReleased ? 0 : tiltMotion.pulse())};
    statusCharacteristic->setValue(reinterpret_cast<const uint8_t *>(&status), sizeof(status));
    const uint16_t handle=peers.head.load();
    if (handle!=BlePeers::NONE) statusCharacteristic->notify(handle);
  }
  if (now - lastPrint >= 50) {
    lastPrint = now;
    const HeadSample &h = lastHead.sample;
    const bool fresh = recentHead() && (h.flags & 1);
    const int mode = outputsReleased ? 4 : localOverride ? 2 : remoteActive() ? 1 : 0;
    char line[192];
    const int n = snprintf(line, sizeof(line),
      "G3,%lu,%d,%d,%u,%u,%d,%d,%d,%d,%lu,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f\n"
      "J1,%lu,%d,%d,%d,%d\n",
      (unsigned long)now, panAngle, tiltAngle, unsigned(outputsReleased ? 0 : panMotion.pulse()),
      unsigned(outputsReleased ? 0 : tiltMotion.pulse()), mode, int(peers.headConnected()),
      int(fresh), int(fresh && (h.flags & 2)), (unsigned long)h.sampleMs,
      h.yaw * 0.01, h.pitch * 0.01, h.roll * 0.01,
      h.ax * 0.00980665, h.ay * 0.00980665, h.az * 0.00980665,
      (unsigned long)now, int(haveCommand && peers.headConnected() && seenEpoch==peers.headEpoch.load() &&
          now-lastCommand<300 && lastStick.tag==STICK_TAG),
      int(lastStick.x), int(lastStick.y), int(lastStick.flags));
    if (n > 0 && n < int(sizeof(line))) {
      if (Serial && Serial.availableForWrite() >= n) Serial.write((const uint8_t*)line, n);
      static uint32_t lastPcTelemetry=0;
      if (now-lastPcTelemetry>=100) {
        lastPcTelemetry=now;
        const char *end=strchr(line,'\n');
        if (end) pcChannel.publish(line,size_t(end-line)+1);
      }
    }
  }
  pcChannel.poll(server);
  delay(1);
}

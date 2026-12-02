#include "LinkConfig.h"
#include <NimBLEDevice.h> // NimBLE-Arduino 2.3.9 (2.x callback API)
#include <ESP32Servo.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

Servo servo10, servo20;
NimBLEServer *server = nullptr;
NimBLECharacteristic *statusCharacteristic = nullptr;
QueueHandle_t commandQueue = nullptr;
std::atomic<bool> bleConnected{false};
std::atomic<uint32_t> connectionEpoch{0};
uint32_t seenEpoch = 0;
constexpr uint32_t SERVO_STEP_MS = 10, STATUS_PERIOD_MS = 100;
int angle10 = SERVO_CENTER, angle20 = SERVO_CENTER;
int target10 = SERVO_CENTER, target20 = SERVO_CENTER;
uint32_t lastCommand = 0, lastStep = 0, lastPrint = 0, lastStatus = 0;
uint32_t controllerSession = 0, acceptedSequence = 0;
bool haveCommand = false, commandEnabled = false, localOverride = false;

// BLE callbacks run in the host task. They never drive servos or change targets.
class ConnectionCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override {
    connectionEpoch.fetch_add(1);
    bleConnected.store(true);
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override {
    bleConnected.store(false);
    connectionEpoch.fetch_add(1);
    NimBLEDevice::startAdvertising();
  }
} connectionCallbacks;

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *characteristic, NimBLEConnInfo &) override {
    const NimBLEAttValue value = characteristic->getValue();
    if (!bleConnected.load() || value.size() != sizeof(ControlPacket)) return;
    ReceivedCommand command = {};
    memcpy(&command.packet, value.data(), sizeof(command.packet));
    if (!validCommand(command.packet)) return;
    command.receivedAt = millis();
    command.connectionEpoch = connectionEpoch.load();
    // Keep only the latest target: an old queue cannot prolong motion.
    xQueueOverwrite(commandQueue, &command);
  }
} commandCallbacks;

bool remoteActive() {
  return bleConnected.load() && connectionEpoch.load() == seenEpoch &&
         haveCommand && commandEnabled && !localOverride &&
         millis() - lastCommand < LINK_TIMEOUT_MS;
}

void receiveCommands() {
  const uint32_t epoch = connectionEpoch.load();
  if (epoch != seenEpoch) {
    seenEpoch = epoch;
    haveCommand = false; commandEnabled = false;
    if (!localOverride) { target10 = angle10; target20 = angle20; }
  }
  ReceivedCommand received;
  if (xQueueReceive(commandQueue, &received, 0) != pdTRUE) return;
  const ControlPacket &packet = received.packet;
  if (!bleConnected.load() || connectionEpoch.load() != epoch || received.connectionEpoch != epoch ||
      millis() - received.receivedAt >= LINK_TIMEOUT_MS) return;
  if (haveCommand && packet.session == controllerSession &&
      int32_t(packet.sequence - acceptedSequence) <= 0) return;
  controllerSession = packet.session; acceptedSequence = packet.sequence;
  // Use the arrival time, not the time the main loop processes the packet.
  lastCommand = received.receivedAt; haveCommand = true;
  commandEnabled = packet.flags & COMMAND_ENABLE;
  if (!localOverride) {
    if (commandEnabled) { target10 = packet.pan; target20 = packet.tilt; }
    else { target10 = angle10; target20 = angle20; }
  }
}

void localKeys() {
  while (Serial.available()) {
    const char key = Serial.read();
    if (key == 'r') {
      localOverride = false; commandEnabled = false;
      target10 = angle10; target20 = angle20;
      Serial.println("BLE selected; waiting for a new command.");
      continue;
    }
    if (key != 'q' && key != 'w' && key != 'a' && key != 's' && key != 'c') continue;
    if (!localOverride) { target10 = angle10; target20 = angle20; }
    localOverride = true;
    switch (key) {
      case 'q': target10 -= 5; break;
      case 'w': target10 += 5; break;
      case 'a': target20 -= 5; break;
      case 's': target20 += 5; break;
      case 'c': target10 = target20 = SERVO_CENTER; break;
    }
    target10 = limitAngle(target10); target20 = limitAngle(target20);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  commandQueue = xQueueCreate(1, sizeof(ReceivedCommand));
  if (!commandQueue) {
    Serial.println("Queue allocation failed; reset board.");
    while (true) delay(1000);
  }
  servo10.setPeriodHertz(50); servo20.setPeriodHertz(50);
  servo10.attach(10, 1000, 2000); servo20.attach(20, 1000, 2000);
  if (!servo10.attached() || !servo20.attached()) {
    servo10.detach(); servo20.detach();
    Serial.println("Servo PWM failed; reset after fixing.");
    while (true) delay(1000);
  }
  servo10.write(angle10); servo20.write(angle20);
  NimBLEDevice::init("C3-Gimbal-RX");
  NimBLEDevice::setPower(3);
  server = NimBLEDevice::createServer();
  server->setCallbacks(&connectionCallbacks);
  NimBLEService *service = server->createService(SERVICE_UUID);
  NimBLECharacteristic *commands = service->createCharacteristic(
    COMMAND_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR,
    sizeof(ControlPacket));
  commands->setCallbacks(&commandCallbacks);
  statusCharacteristic = service->createCharacteristic(
    STATUS_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY, sizeof(StatusPacket));
  service->start();
  NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
  // Put the full name in the scan response; a 128-bit service UUID already
  // occupies most of the 31-byte primary advertisement.
  advertising->enableScanResponse(true);
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setName("C3-Gimbal-RX");
  Serial.println(advertising->start() ? "Advertising C3-Gimbal-RX; waiting for ControllerBLE." :
                                      "BLE advertising failed; reset board.");
  Serial.println("GPIO10 pan, GPIO20 tilt. q/w/a/s local; c center; r return to BLE.");
}

void loop() {
  receiveCommands();
  localKeys();
  if (!localOverride && !remoteActive()) { target10 = angle10; target20 = angle20; }
  const uint32_t now = millis();
  if (now - lastStep >= SERVO_STEP_MS) {
    lastStep = now;
    angle10 += (target10 > angle10) - (target10 < angle10);
    angle20 += (target20 > angle20) - (target20 < angle20);
    servo10.write(angle10); servo20.write(angle20);
  }
  if (bleConnected.load() && now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    StatusPacket status = {PACKET_MAGIC, PROTOCOL_VERSION,
      uint8_t((remoteActive() ? STATUS_ACTIVE : 0) | (localOverride ? STATUS_LOCAL : 0)),
      controllerSession, acceptedSequence, uint8_t(angle10), uint8_t(angle20)};
    statusCharacteristic->setValue(reinterpret_cast<const uint8_t *>(&status), sizeof(status));
    statusCharacteristic->notify();
  }
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("BLE=%s %s commanded=%d/%d target=%d/%d seq=%lu\n",
      bleConnected.load() ? "CONNECTED" : "WAITING",
      localOverride ? "LOCAL" : remoteActive() ? "REMOTE" : "HOLD",
      angle10, angle20, target10, target20, (unsigned long)acceptedSequence);
  }
  delay(1);
}

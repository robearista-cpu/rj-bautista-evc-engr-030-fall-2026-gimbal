// Head-mounted MPU-9250 -> ESP32-C3 -> BLE -> existing ServoReceiverBLE.
// SDA -> GPIO4, SCL -> GPIO5, VCC -> 3V3, GND -> GND.
// CS -> 3V3, AD0 -> GND. Optional button between GPIO3 and GND.
// Mount sensor +X forward and +Z upward when your head is level.
// USB CDC On Boot enabled. Libraries MPU9250 0.4.8 and NimBLE-Arduino 2.3.9.

#include "ControllerBleTransport.h"
#include "HeadImu.h"
#include "HeadPose.h"
#include "HeadSetup.h"
#include "HeadTrackingFilter.h"
#include "RecenterRequest.h"
#include <esp_system.h>

constexpr int IMU_SDA = 4, IMU_SCL = 5, BUTTON = 3;
constexpr int PAN_FORWARD = 90, TILT_FORWARD = 90;
constexpr uint32_t IMU_TIMEOUT_MS = 150, SETTLE_MS = 3000;

ControllerBleTransport ble;
HeadSetup headSetup(ble);
HeadImu imu;
HeadPose pose;
HeadTrackingFilter panFilter(0, 180), tiltFilter(-90, 270);
HeadQuaternion orientation{1, 0, 0, 0};
HeadSample sample{PACKET_MAGIC, PROTOCOL_VERSION};
StatusPacket reply{};
bool imuReady = false, haveSample = false, haveReply = false;
bool armed = false, released = false;
RecenterRequest recenter;
uint32_t session = 0, sequence = 0, generation = 0;
uint32_t connectedAt = 0, lastReply = 0, lastSend = 0, lastTelemetry = 0;
uint32_t lastPrint = 0, lastImuAttempt = 0, validSince = 0;
int pan = PAN_FORWARD, tilt = TILT_FORWARD;

bool freshImu() {
  return haveSample && millis() - sample.sampleMs < IMU_TIMEOUT_MS;
}

bool freshReceiver() {
  return ble.connected() && haveReply && millis() - lastReply < LINK_TIMEOUT_MS;
}

void hold() {
  armed = false;
  recenter.cancel();
}

void sendControl() {
  const uint32_t now = millis();
  if (!ble.connected() || now - lastSend < SEND_PERIOD_MS) return;
  lastSend = now;
  uint8_t flags = released ? COMMAND_RELEASE : armed ? COMMAND_ENABLE : 0;
  if (recenter.active) flags |= COMMAND_RECENTER;
  if (tilt < SERVO_MIN_DEG || tilt > SERVO_MAX_DEG) flags |= COMMAND_EXTENDED;
  const ControlPacket command{PACKET_MAGIC, PROTOCOL_VERSION, flags, session,
                              ++sequence, int16_t(pan), int16_t(tilt)};
  if (!ble.send(command)) hold();
  else recenter.markSent(command.sequence);
}

void action(char key) {
  if (key == 'x' || key == 'v') {
    headSetup.cancel();
    hold();
    if (key == 'v') released = true;
  } else if (key == 'i') {
    headSetup.cancel();
    if (!freshImu() || !freshReceiver() || millis() - validSince < SETTLE_MS) {
      Serial.println("Wait for fresh IMU and gimbal feedback, then press again.");
      return;
    }
    // Claim control explicitly, including after USB manual control or release.
    // Wait for acknowledgement before commanding the saved servo centers.
    hold();
    released = false;
    recenter.begin(orientation,millis());
  } else if ((key == 'c' || key == 'm') && imuReady) {
    headSetup.cancel();
    hold();
    lastSend = millis() - SEND_PERIOD_MS;
    sendControl();
    ble.disconnect();
    haveReply = false;
    haveSample = false;
    imuReady = imu.calibrate(key);
    lastImuAttempt = millis();
    validSince = millis();
    Serial.println("Face forward and press the button after Bluetooth reconnects.");
  }
}

void readButton() {
  static bool previous = HIGH, stable = HIGH;
  static uint32_t changed = 0;
  const bool level = digitalRead(BUTTON);
  if (level != previous) {
    previous = level;
    changed = millis();
  }
  if (level != stable && millis() - changed >= 30) {
    stable = level;
    if (stable == LOW) action('i');
  }
}

bool readImu() {
  if (!imuReady) return false;
  if (!imu.update()) {
    if (imu.wire.failed) {
      haveSample = false;
      imuReady = false;
      hold();
    }
    return false;
  }
  HeadQuaternion next{imu.sensor.getQuaternionW(), imu.sensor.getQuaternionX(),
                      imu.sensor.getQuaternionY(), imu.sensor.getQuaternionZ()};
  if (!next.normalize()) {
    haveSample = false;
    imuReady = false;
    hold();
    return false;
  }
  // Clamp the inverse-sine input at vertical poses, where rounding can exceed 1.
  constexpr float TO_DEGREES = 180.0f / PI;
  const float yaw = atan2f(2*(next.w*next.z + next.x*next.y),
                           1 - 2*(next.y*next.y + next.z*next.z)) * TO_DEGREES;
  const float pitch = asinf(constrain(2*(next.w*next.y - next.z*next.x), -1.0f, 1.0f)) * TO_DEGREES;
  const float roll = atan2f(2*(next.w*next.x + next.y*next.z),
                            1 - 2*(next.x*next.x + next.y*next.y)) * TO_DEGREES;
  const uint32_t now = millis();
  if (!freshImu()) validSince = now;
  orientation = next;
  headSetup.sample(orientation);
  sample.sampleMs = now;
  sample.yaw = int16_t(lroundf(yaw * 100));
  sample.pitch = int16_t(lroundf(pitch * 100));
  sample.roll = int16_t(lroundf(roll * 100));
  sample.ax = int16_t(lroundf(imu.sensor.getAccX() * 1000));
  sample.ay = int16_t(lroundf(imu.sensor.getAccY() * 1000));
  sample.az = int16_t(lroundf(imu.sensor.getAccZ() * 1000));
  haveSample = true;
  return true;
}

void setup() {
  Serial.begin(115200);
  // A USB cable may be plugged in with no Serial Monitor reading it.
  // Drop diagnostics when the host stops consuming; never stall IMU/BLE work.
  Serial.setTxTimeoutMs(0);
  pinMode(BUTTON, INPUT_PULLUP);
  Wire.begin(IMU_SDA, IMU_SCL, 100000);
  Wire.setTimeOut(20);
  delay(500);
  imu.loadCalibration();
  headSetup.load();
  imuReady = imu.begin();
  lastImuAttempt = millis();
  if (!ble.begin()) {
    Serial.println("Bluetooth initialization failed. Reset the head controller.");
    while (true) delay(1000);
  }
  Serial.println("MPU head controller. Each button press recenters and starts tracking.");
  Serial.println("i = face forward and track, x = hold, v = release, c/m = calibrate sensors.");
}

void loop() {
  if (!freshImu() || !freshReceiver()) hold();
  if (!ble.connected()) headSetup.disconnect();
  // Connection discovery may block. Read the IMU again before sending targets.
  ble.poll();
  if (generation != ble.connectionId()) {
    generation = ble.connectionId();
    session = esp_random();
    sequence = 0;
    connectedAt = millis();
    haveReply = false;
    headSetup.disconnect();
    hold();
  }
  ReceivedStatus received;
  while (ble.receive(received)) {
    if (received.packet.session != session ||
        (haveReply && int32_t(received.packet.sequence - reply.sequence) <= 0)) continue;
    reply = received.packet;
    lastReply = received.receivedAt;
    haveReply = true;
    if (reply.flags & STATUS_LOCAL) armed = false;
  }
  if (!imuReady && millis() - lastImuAttempt >= 2000) {
    hold();
    imuReady = imu.begin();
    lastImuAttempt = millis();
  }
  const bool newImuSample = readImu();
  const uint32_t lastSensorActivity = haveSample ? sample.sampleMs : lastImuAttempt;
  if (imuReady && millis() - lastSensorActivity >= 2000) {
    imuReady = false;
    haveSample = false;
    hold();
  }
  if (!freshImu() || !freshReceiver()) hold();
  uint8_t key;
  while (ble.remoteKey(key)) action(char(key));
  HeadConfigMessage request;
  while (ble.receiveConfig(request)) {
    if (request.operation!=HEAD_QUERY) hold();
    headSetup.handle(request, freshImu() && millis()-validSince>=SETTLE_MS, millis());
  }
  headSetup.poll(millis(), freshImu());
  while (Serial.available()) action(char(Serial.read()));
  readButton();

  const uint32_t now = millis();
  if (recenter.expired(now,LINK_TIMEOUT_MS)) recenter.cancel();
  if (freshImu() && freshReceiver() && recenter.acknowledged(reply.sequence,reply.flags & STATUS_LOCAL)) {
    pose.center(recenter.reference);
    pan = PAN_FORWARD;
    tilt = TILT_FORWARD;
    panFilter.reset(pan, sample.sampleMs);
    tiltFilter.reset(tilt, sample.sampleMs);
    recenter.cancel();
    released = false;
    armed = true;
    Serial.println("Forward captured. Head tracking active.");
  }
  if (armed && newImuSample) {
    pose.update(orientation,headSetup.mapping.panInput,headSetup.mapping.tiltInput);
    pan = panFilter.update(headSetup.mapping.panAim(pose), sample.sampleMs);
    tilt = tiltFilter.update(headSetup.mapping.tiltAim(pose), sample.sampleMs);
  }
  sendControl();
  if (ble.connected() && now - lastTelemetry >= 50) {
    lastTelemetry = now;
    sample.flags = uint8_t((freshImu() ? 1 : 0) | (armed ? 2 : 0));
    if (!ble.sendHead(sample)) {
      ble.disconnect();
      hold();
    }
  }
  if (ble.connected() && now - (haveReply ? lastReply : connectedAt) > 2000) {
    ble.disconnect();
    hold();
  }
  if (Serial && now - lastPrint >= 500) {
    lastPrint = now;
    char line[160];
    const int length = snprintf(line, sizeof(line),
                  "IMU %s | BLE %s | %s | head %.1f / %.1f | target %d / %d\n",
                  freshImu() ? "OK" : "WAIT", freshReceiver() ? "OK" : "WAIT",
                  armed ? "TRACKING" : released ? "RELEASED" : "HOLD",
                  pose.panDegrees, pose.tiltDegrees, pan, tilt);
    if (length > 0 && length < int(sizeof(line)) && Serial.availableForWrite() >= length)
      Serial.write(reinterpret_cast<const uint8_t *>(line), length);
  }
  delay(1);
}

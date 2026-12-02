#include "LinkConfig.h"
#include "ControllerBleTransport.h"
#include "Bno055Checked.h"
#include <esp_system.h>

ControllerBleTransport ble;
Bno055Checked imu;
ImuSample orientation;
StatusPacket remoteStatus = {};
constexpr bool TILT_USES_ROLL = false;
constexpr float PAN_GAIN = 1.0f, TILT_GAIN = 1.0f;
constexpr bool REVERSE_PAN = false, REVERSE_TILT = false;
constexpr uint32_t SENSOR_FRESH_MS = 100;
uint32_t sessionId = 0, sequenceNumber = 0;
uint32_t lastSend = 0, lastPrint = 0, lastSample = 0, lastGoodSample = 0;
uint32_t lastStatus = 0, connectedAt = 0, lastConnectionId = 0;
bool bleReady = false, wasConnected = false, haveStatus = false;
bool imuReady = false, sampleGood = false, tracking = false, enabled = true;
int panTarget = SERVO_CENTER, tiltTarget = SERVO_CENTER;
float zeroHeading = 0, zeroTilt = 0;

float tiltReading() { return TILT_USES_ROLL ? orientation.roll : orientation.pitch; }
float wrappedDegrees(float angle) {
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}
bool sensorUsable() {
  return sampleGood && millis() - lastGoodSample <= SENSOR_FRESH_MS &&
    orientation.systemCal >= 1 && orientation.gyroCal >= 2 &&
    orientation.accelCal >= 2 && orientation.magCal >= 2;
}
void sendTargets() {
  ControlPacket packet = {PACKET_MAGIC, PROTOCOL_VERSION,
    uint8_t(enabled ? COMMAND_ENABLE : 0), sessionId, ++sequenceNumber,
    uint8_t(panTarget), uint8_t(tiltTarget)};
  ble.send(packet);
}
void printHelp() {
  Serial.println("q/w: pan -/+5; a/s: tilt -/+5 (manual)");
  Serial.println("c: center/manual; i or z: zero IMU and track; m: manual");
  Serial.println("x: stop/hold; r: enable manual; b: stop + retry BNO055; h: help");
}
void handleKeys() {
  while (Serial.available()) {
    const char key = Serial.read();
    switch (key) {
      case 'q': tracking = false; enabled = true; panTarget -= 5; break;
      case 'w': tracking = false; enabled = true; panTarget += 5; break;
      case 'a': tracking = false; enabled = true; tiltTarget -= 5; break;
      case 's': tracking = false; enabled = true; tiltTarget += 5; break;
      case 'c':
        tracking = false; enabled = true;
        panTarget = tiltTarget = SERVO_CENTER;
        break;
      case 'i': case 'z':
        if (sensorUsable()) {
          zeroHeading = orientation.heading; zeroTilt = tiltReading();
          panTarget = tiltTarget = SERVO_CENTER;
          tracking = true; enabled = true;
          Serial.println("Neutral captured; IMU tracking enabled.");
        } else Serial.println("IMU not ready: fresh data + CAL system>=1, other sensors>=2 needed.");
        break;
      case 'm': tracking = false; break;
      case 'x': tracking = false; enabled = false; break;
      case 'r': tracking = false; enabled = true; break;
      case 'b':
        tracking = false; enabled = false;
        sendTargets(); // Stop before blocking sensor reset; timeout is backup.
        imuReady = imu.begin(); sampleGood = false;
        Serial.println(imuReady ? "BNO055 initialized; calibrate then i, or r for manual." :
                                 "BNO055 unavailable; r enables manual.");
        break;
      case 'h': printHelp(); break;
    }
    panTarget = limitAngle(panTarget); tiltTarget = limitAngle(tiltTarget);
  }
}
void receiveStatus() {
  ReceivedStatus received;
  while (ble.receive(received)) {
    const StatusPacket &packet = received.packet;
    if (packet.session != sessionId) continue;
    if (!haveStatus || int32_t(packet.sequence - remoteStatus.sequence) > 0) {
      remoteStatus = packet; lastStatus = received.receivedAt; haveStatus = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("ControllerBLE: built-in ESP32-C3 Bluetooth LE, no nRF24 needed.");
  sessionId = esp_random();
  bleReady = ble.begin();
  Serial.println(bleReady ? "BLE ready; automatically searching for receiver." :
                           "BLE initialization failed; reset board.");
  imuReady = imu.begin();
  Serial.println(imuReady ? "BNO055 initialized; calibrate, hold neutral, then i." :
                           "BNO055 unavailable; manual BLE controls still work.");
  printHelp();
}

void loop() {
  // Disconnected scans/connects happen before sampling, never after it.
  if (bleReady) ble.poll();
  bool connected = ble.connected();
  if (connected && ble.connectionId() != lastConnectionId) {
    lastConnectionId = ble.connectionId();
    connectedAt = millis(); haveStatus = false;
  } else if (!connected && wasConnected) Serial.println("BLE disconnected; receiver will hold.");
  wasConnected = connected;

  uint32_t now = millis();
  if (imuReady && now - lastSample >= SEND_PERIOD_MS) {
    lastSample = now;
    sampleGood = imu.sample(orientation);
    if (sampleGood) lastGoodSample = millis();
  }
  if (tracking && !sensorUsable()) {
    tracking = false; enabled = false;
    Serial.println("IMU fault/calibration lost: STOP. Fix and press i, or r for manual.");
  }
  handleKeys();
  if (tracking) {
    panTarget = limitAngle(lroundf(SERVO_CENTER + (REVERSE_PAN ? -1 : 1) *
      PAN_GAIN * wrappedDegrees(orientation.heading - zeroHeading)));
    tiltTarget = limitAngle(lroundf(SERVO_CENTER + (REVERSE_TILT ? -1 : 1) *
      TILT_GAIN * wrappedDegrees(tiltReading() - zeroTilt)));
  }
  now = millis();
  if (connected && now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now; sendTargets();
  }
  receiveStatus();
  now = millis();
  // Recover a connection that exists at BLE level but isn't returning replies.
  if (connected && now - (haveStatus ? lastStatus : connectedAt) > 2000) {
    Serial.println("Application status timed out; reconnecting BLE.");
    ble.disconnect();
  }
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("mode=%s BLE=%s target=%d/%d ",
      !enabled ? "STOP" : tracking ? "IMU" : "MANUAL",
      ble.connected() ? "CONNECTED" : "SEARCHING", panTarget, tiltTarget);
    if (haveStatus) {
      Serial.printf("RX commanded=%u/%u flags=%u seq=%lu age=%lums ",
        remoteStatus.pan, remoteStatus.tilt, remoteStatus.flags,
        (unsigned long)remoteStatus.sequence, (unsigned long)(now - lastStatus));
    } else Serial.print("RX status=waiting ");
    Serial.printf("IMU=%s H/R/P=%.1f/%.1f/%.1f CAL=%u/%u/%u/%u\n",
      sampleGood ? "OK" : "INVALID", orientation.heading, orientation.roll,
      orientation.pitch, orientation.systemCal, orientation.gyroCal,
      orientation.accelCal, orientation.magCal);
  }
  delay(1);
}

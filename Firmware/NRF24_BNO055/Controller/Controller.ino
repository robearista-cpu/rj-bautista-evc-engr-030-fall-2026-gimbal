#include "LinkConfig.h"
#include "Bno055Checked.h"
#include <esp_system.h>

RF24 radio(RADIO_CE, RADIO_CSN, 4000000);
Bno055Checked imu;
ImuSample orientation;
StatusPacket remoteStatus = {};

// For the initial mounting: heading drives pan; BNO055 pitch drives tilt.
// Change TILT_USES_ROLL if the sensor is mounted sideways.
constexpr bool TILT_USES_ROLL = false;
constexpr float PAN_GAIN = 1.0f, TILT_GAIN = 1.0f;
constexpr bool REVERSE_PAN = false, REVERSE_TILT = false;
constexpr uint32_t SENSOR_FRESH_MS = 100;

uint32_t sessionId = 0, sequenceNumber = 0;
uint32_t lastSend = 0, lastPrint = 0, lastSample = 0, lastGoodSample = 0;
uint32_t lastAck = 0, lastStatus = 0;
uint32_t sentCount = 0, ackCount = 0;
bool radioReady = false, imuReady = false, sampleGood = false;
bool tracking = false, enabled = true, haveAck = false, haveStatus = false;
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

void printHelp() {
  Serial.println("q/w: pan -/+5; a/s: tilt -/+5 (switch to manual)");
  Serial.println("c: center/manual; i: zero and start IMU; z: re-zero IMU");
  Serial.println("m: manual/hold; x: stop remote motion; r: enable manual");
  Serial.println("b: retry BNO055 (manual hold); h: help");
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
          Serial.println("IMU zero captured; tracking enabled.");
        } else Serial.println("IMU not ready: need fresh data and CAL sys>=1, others>=2.");
        break;
      case 'm': tracking = false; break;
      case 'x': tracking = false; enabled = false; break;
      case 'r': tracking = false; enabled = true; break;
      case 'b': {
        tracking = false; enabled = false;
        if (radioReady) {
          ControlPacket stop = {PACKET_MAGIC, PROTOCOL_VERSION, 0, sessionId,
            ++sequenceNumber, uint8_t(panTarget), uint8_t(tiltTarget)};
          radio.write(&stop, sizeof(stop));
        }
        // Stop before bounded setup; timeout also holds if the stop is lost.
        imuReady = imu.begin(); sampleGood = false;
        Serial.println(imuReady ? "BNO055 initialized." : "BNO055 unavailable.");
        break;
      }
      case 'h': printHelp(); break;
    }
    panTarget = limitAngle(panTarget); tiltTarget = limitAngle(tiltTarget);
  }
}

void receiveStatus() {
  while (radio.available()) {
    const uint8_t bytes = radio.getDynamicPayloadSize();
    if (bytes == 0 || bytes > 32) { radio.flush_rx(); break; }
    if (bytes != sizeof(StatusPacket)) {
      uint8_t discard[32]; radio.read(discard, bytes); continue;
    }
    StatusPacket packet;
    radio.read(&packet, sizeof(packet));
    if (packet.magic != PACKET_MAGIC || packet.version != PROTOCOL_VERSION ||
        packet.session != sessionId || packet.pan < SERVO_MIN_DEG ||
        packet.pan > SERVO_MAX_DEG || packet.tilt < SERVO_MIN_DEG ||
        packet.tilt > SERVO_MAX_DEG) continue;
    // Only advancing application replies refresh telemetry age.
    if (!haveStatus || packet.sequence != remoteStatus.sequence) {
      remoteStatus = packet; lastStatus = millis(); haveStatus = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000); // Runs without a computer; do not wait forever for USB Serial.
  Serial.println("Controller: ESP32-C3 + nRF24L01+ + BNO055");
  sessionId = esp_random();
  radioReady = startRadio(radio);
  if (radioReady) {
    radio.openWritingPipe(RADIO_ADDRESS);
    radio.stopListening();
  }
  Serial.println(radioReady ? "Radio SPI OK." : "RADIO ERROR: check 3.3V and SPI wiring; reset after fixing.");
  imuReady = imu.begin();
  Serial.println(imuReady ? "BNO055 NDOF initialized; calibrate, then press i." :
                 "BNO055 unavailable; manual radio control still works. Press b to retry.");
  printHelp();
}

void loop() {
  uint32_t now = millis();
  if (imuReady && now - lastSample >= SEND_PERIOD_MS) {
    lastSample = now;
    sampleGood = imu.sample(orientation);
    if (sampleGood) lastGoodSample = millis();
  }
  if (tracking && !sensorUsable()) {
    tracking = false; enabled = false;
    Serial.println("IMU fault/calibration lost: STOP. Recalibrate and press i, or r for manual.");
  }
  handleKeys();
  if (tracking) {
    panTarget = limitAngle(lroundf(SERVO_CENTER +
      (REVERSE_PAN ? -1 : 1) * PAN_GAIN * wrappedDegrees(orientation.heading - zeroHeading)));
    tiltTarget = limitAngle(lroundf(SERVO_CENTER +
      (REVERSE_TILT ? -1 : 1) * TILT_GAIN * wrappedDegrees(tiltReading() - zeroTilt)));
  }
  now = millis();
  if (radioReady && now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now;
    ControlPacket packet = {PACKET_MAGIC, PROTOCOL_VERSION,
      uint8_t(enabled ? COMMAND_ENABLE : 0), sessionId, ++sequenceNumber,
      uint8_t(panTarget), uint8_t(tiltTarget)};
    ++sentCount;
    if (radio.write(&packet, sizeof(packet))) {
      ++ackCount; lastAck = millis(); haveAck = true;
    }
    receiveStatus();
  }
  now = millis();
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("mode=%s radio=%s target=%d/%d ACK=%lu/%lu ",
      !enabled ? "STOP" : tracking ? "IMU" : "MANUAL",
      haveAck && now - lastAck < LINK_TIMEOUT_MS ? "OK" : "NO-LINK",
      panTarget, tiltTarget, (unsigned long)ackCount, (unsigned long)sentCount);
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

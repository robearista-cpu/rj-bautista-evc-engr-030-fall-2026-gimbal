#include "LinkConfig.h"
#include <ESP32Servo.h>

// Same servo pins, Servo objects, 50 Hz, and q/w/a/s behavior as sketch_oct19a.
Servo servo10;
Servo servo20;
RF24 radio(RADIO_CE, RADIO_CSN, 4000000);
constexpr uint32_t SERVO_STEP_MS = 10; // At most one degree per step: 100 deg/s.
int angle10 = SERVO_CENTER, angle20 = SERVO_CENTER;
int target10 = SERVO_CENTER, target20 = SERVO_CENTER;
uint32_t lastCommand = 0, lastStep = 0, lastPrint = 0;
uint32_t controllerSession = 0, acceptedSequence = 0;
bool radioReady = false, haveCommand = false, commandEnabled = false;
bool localOverride = false;

bool remoteActive() {
  return haveCommand && commandEnabled && !localOverride &&
         millis() - lastCommand < LINK_TIMEOUT_MS;
}

void queueStatus() {
  StatusPacket status = {PACKET_MAGIC, PROTOCOL_VERSION,
    uint8_t((remoteActive() ? STATUS_ACTIVE : 0) | (localOverride ? STATUS_LOCAL : 0)),
    controllerSession, acceptedSequence, uint8_t(angle10), uint8_t(angle20)};
  // ACK is prepared for a FUTURE command, typically one frame later.
  // Replace any unsent reply so status cannot accumulate in the three-slot FIFO.
  radio.flush_tx();
  radio.writeAckPayload(1, &status, sizeof(status));
}

void receiveCommands() {
  bool received = false;
  uint8_t pipe = 0;
  while (radio.available(&pipe)) {
    received = true;
    const uint8_t bytes = radio.getDynamicPayloadSize();
    if (bytes == 0 || bytes > 32) { radio.flush_rx(); break; }
    if (bytes != sizeof(ControlPacket)) {
      uint8_t discard[32]; radio.read(discard, bytes); continue;
    }
    ControlPacket packet;
    radio.read(&packet, sizeof(packet));
    if (pipe != 1 || packet.magic != PACKET_MAGIC ||
        packet.version != PROTOCOL_VERSION || (packet.flags & ~COMMAND_ENABLE) ||
        packet.pan < SERVO_MIN_DEG || packet.pan > SERVO_MAX_DEG ||
        packet.tilt < SERVO_MIN_DEG || packet.tilt > SERVO_MAX_DEG) continue;
    // New boot sessions can restart sequence numbers. Same-session commands
    // must advance, including across uint32 wrap; duplicates do not feed timeout.
    if (haveCommand && packet.session == controllerSession &&
        int32_t(packet.sequence - acceptedSequence) <= 0) continue;
    controllerSession = packet.session; acceptedSequence = packet.sequence;
    lastCommand = millis(); haveCommand = true;
    commandEnabled = packet.flags & COMMAND_ENABLE;
    if (!localOverride) {
      if (commandEnabled) { target10 = packet.pan; target20 = packet.tilt; }
      else { target10 = angle10; target20 = angle20; }
    }
  }
  if (received) queueStatus();
}

void localKeys() {
  while (Serial.available()) {
    const char key = Serial.read();
    if (key == 'r') {
      localOverride = false;
      // Require a new radio packet before remote motion can resume.
      commandEnabled = false; target10 = angle10; target20 = angle20;
      Serial.println("Radio control selected; waiting for next command.");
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
  servo10.setPeriodHertz(50); servo20.setPeriodHertz(50);
  // Narrower pulse range than the library defaults for initial testing.
  servo10.attach(10, 1000, 2000); servo20.attach(20, 1000, 2000);
  if (!servo10.attached() || !servo20.attached()) {
    servo10.detach(); servo20.detach();
    Serial.println("SERVO PWM ERROR: both outputs detached; reset after fixing.");
    while (true) delay(1000);
  }
  servo10.write(angle10); servo20.write(angle20);
  radioReady = startRadio(radio);
  if (radioReady) {
    radio.openReadingPipe(1, RADIO_ADDRESS);
    queueStatus(); radio.startListening();
  }
  Serial.println(radioReady ? "Receiver radio SPI OK." : "RADIO ERROR: local servo keys still work.");
  Serial.println("GPIO10=pan; GPIO20=tilt. q/w/a/s=local override; c=center; r=radio.");
}

void loop() {
  if (radioReady) receiveCommands();
  localKeys();
  if (!localOverride && !remoteActive()) {
    // Stop the ramp at the current PWM command. Keep holding torque; do not
    // detach or jump to center when radio traffic stops or COMMAND_ENABLE=0.
    target10 = angle10; target20 = angle20;
  }
  const uint32_t now = millis();
  if (now - lastStep >= SERVO_STEP_MS) {
    lastStep = now;
    angle10 += (target10 > angle10) - (target10 < angle10);
    angle20 += (target20 > angle20) - (target20 < angle20);
    servo10.write(angle10); servo20.write(angle20);
  }
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("%s commanded=%d/%d target=%d/%d seq=%lu\n",
      localOverride ? "LOCAL" : remoteActive() ? "RADIO" : "HOLD",
      angle10, angle20, target10, target20, (unsigned long)acceptedSequence);
  }
  delay(1);
}

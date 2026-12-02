#pragma once
#include <Arduino.h>

// Version 2 uses signed targets and reports pulse widths. Re-upload the receiver.
constexpr char SERVICE_UUID[] = "7af71001-c0de-4b10-a91b-7170616e7469";
constexpr char COMMAND_UUID[] = "7af71002-c0de-4b10-a91b-7170616e7469";
constexpr char STATUS_UUID[] = "7af71003-c0de-4b10-a91b-7170616e7469";
constexpr char HEAD_UUID[] = "7af71004-c0de-4b10-a91b-7170616e7469";
constexpr uint16_t PACKET_MAGIC = 0x474D;
constexpr uint8_t PROTOCOL_VERSION = 2;
constexpr uint32_t SEND_PERIOD_MS = 20, LINK_TIMEOUT_MS = 500;
constexpr int SERVO_MIN_DEG = 0, SERVO_MAX_DEG = 180, SERVO_CENTER = 90;
constexpr int TEST_MIN_DEG = -90, TEST_MAX_DEG = 270;
constexpr int PULSE_MIN_US = 500, PULSE_MAX_US = 2500;
constexpr uint8_t COMMAND_ENABLE = 1, COMMAND_EXTENDED = 2, COMMAND_RELEASE = 4;
constexpr uint8_t COMMAND_RECENTER = 8;
constexpr uint8_t STATUS_ACTIVE = 1, STATUS_LOCAL = 2, STATUS_RELEASED = 4;

// Preserve previous 1000us=0, 1500us=90, 2000us=180 calibration, then
// extrapolate in nominal degrees. Actual shaft travel must be measured.
constexpr int angleToPulse(int angle) {
  return 1000 + (angle * 1000 + (angle >= 0 ? 90 : -90)) / 180;
}
static_assert(angleToPulse(0) == 1000 && angleToPulse(90) == 1500 &&
              angleToPulse(180) == 2000 && angleToPulse(185) == 2028 &&
              angleToPulse(-5) == 972 && angleToPulse(TEST_MIN_DEG) == PULSE_MIN_US &&
              angleToPulse(TEST_MAX_DEG) == PULSE_MAX_US, "Pulse calibration mismatch");

struct __attribute__((packed)) ControlPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t session;
  uint32_t sequence;
  int16_t pan;
  int16_t tilt;
};
struct __attribute__((packed)) StatusPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t session;
  uint32_t sequence;
  int16_t pan; // Nominal command, not measured shaft position.
  int16_t tilt;
  uint16_t panPulseUs; // Zero when output pulses are released.
  uint16_t tiltPulseUs;
};
// Optional four-byte thumbstick extension to the existing 16-byte command.
constexpr uint8_t STICK_TAG = 0x53, STICK_DOWN = 1, STICK_CENTERING = 2;
struct __attribute__((packed)) StickReading {
  uint8_t tag;
  int8_t x, y; // percent of calibrated travel, before the steering dead zone
  uint8_t flags;
};
struct __attribute__((packed)) ThumbCommand { ControlPacket control; StickReading stick; };
static_assert(sizeof(ThumbCommand)==20, "Thumbstick command must fit the default BLE MTU");
inline bool validStick(const StickReading &s) {
  return s.tag==STICK_TAG && s.x>=-100 && s.x<=100 && s.y>=-100 && s.y<=100 &&
         !(s.flags & ~(STICK_DOWN | STICK_CENTERING));
}
struct ReceivedCommand {
  ControlPacket packet;
  StickReading stick;
  uint32_t receivedAt;
  uint32_t connectionEpoch;
};
// Head -> receiver. Receiver -> head uses one-byte 'i', 'x' or 'v' notifications.
struct __attribute__((packed)) HeadSample {
  uint16_t magic;
  uint8_t version, flags;  // bit 0: fresh IMU sample; bit 1: tracking
  uint32_t sampleMs;
  int16_t yaw, pitch, roll;  // hundredths of a degree
  int16_t ax, ay, az;        // milli-g
};
static_assert(sizeof(HeadSample) == 20, "HeadSample must fit the default BLE MTU");
struct ReceivedStatus {
  StatusPacket packet;
  uint32_t receivedAt;
};
static_assert(sizeof(ControlPacket) == 16 && sizeof(StatusPacket) == 20,
              "BLE packets must fit the default 20-byte ATT payload");
inline int limitAngle(int value) {
  return constrain(value, SERVO_MIN_DEG, SERVO_MAX_DEG);
}
inline bool validCommand(const ControlPacket &p) {
  const int minimum = p.flags & COMMAND_EXTENDED ? TEST_MIN_DEG : SERVO_MIN_DEG;
  const int maximum = p.flags & COMMAND_EXTENDED ? TEST_MAX_DEG : SERVO_MAX_DEG;
  return p.magic == PACKET_MAGIC && p.version == PROTOCOL_VERSION &&
    !(p.flags & ~(COMMAND_ENABLE | COMMAND_EXTENDED | COMMAND_RELEASE | COMMAND_RECENTER)) &&
    !((p.flags & COMMAND_RECENTER) && (p.flags & (COMMAND_ENABLE | COMMAND_RELEASE))) &&
    !((p.flags & COMMAND_ENABLE) && (p.flags & COMMAND_RELEASE)) &&
    p.pan >= minimum && p.pan <= maximum && p.tilt >= TEST_MIN_DEG && p.tilt <= TEST_MAX_DEG;
}
inline bool validStatus(const StatusPacket &p) {
  return p.magic == PACKET_MAGIC && p.version == PROTOCOL_VERSION &&
    !(p.flags & ~(STATUS_ACTIVE | STATUS_LOCAL | STATUS_RELEASED)) && p.pan >= TEST_MIN_DEG &&
    p.pan <= TEST_MAX_DEG && p.tilt >= TEST_MIN_DEG && p.tilt <= TEST_MAX_DEG &&
    (p.flags & STATUS_RELEASED ? p.panPulseUs == 0 && p.tiltPulseUs == 0 :
      p.panPulseUs>=PULSE_MIN_US && p.panPulseUs<=PULSE_MAX_US &&
      p.tiltPulseUs>=PULSE_MIN_US && p.tiltPulseUs<=PULSE_MAX_US &&
      abs(int(p.panPulseUs)-angleToPulse(p.pan))<=3 &&
      abs(int(p.tiltPulseUs)-angleToPulse(p.tilt))<=3);
}

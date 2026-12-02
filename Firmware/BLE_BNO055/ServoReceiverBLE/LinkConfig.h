#pragma once
#include <Arduino.h>

// Match these UUIDs and motion limits in BOTH sketch folders.
constexpr char SERVICE_UUID[] = "7af70001-c0de-4b10-a91b-7170616e7469";
constexpr char COMMAND_UUID[] = "7af70002-c0de-4b10-a91b-7170616e7469";
constexpr char STATUS_UUID[] = "7af70003-c0de-4b10-a91b-7170616e7469";
constexpr uint16_t PACKET_MAGIC = 0x474D;
constexpr uint8_t PROTOCOL_VERSION = 1;
constexpr uint32_t SEND_PERIOD_MS = 20, LINK_TIMEOUT_MS = 500;
constexpr int SERVO_MIN_DEG = 45, SERVO_MAX_DEG = 135, SERVO_CENTER = 90;
constexpr uint8_t COMMAND_ENABLE = 1;
constexpr uint8_t STATUS_ACTIVE = 1, STATUS_LOCAL = 2;

struct __attribute__((packed)) ControlPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t session;
  uint32_t sequence;
  uint8_t pan;
  uint8_t tilt;
};
struct __attribute__((packed)) StatusPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t session;
  uint32_t sequence;
  uint8_t pan; // PWM command, not measured shaft position.
  uint8_t tilt;
};
struct ReceivedCommand {
  ControlPacket packet;
  uint32_t receivedAt;
  uint32_t connectionEpoch;
};
struct ReceivedStatus {
  StatusPacket packet;
  uint32_t receivedAt;
};
static_assert(sizeof(ControlPacket) == 14 && sizeof(StatusPacket) == 14,
              "BLE packets must fit the default 20-byte ATT payload");
inline int limitAngle(int value) {
  return constrain(value, SERVO_MIN_DEG, SERVO_MAX_DEG);
}
inline bool validCommand(const ControlPacket &p) {
  return p.magic == PACKET_MAGIC && p.version == PROTOCOL_VERSION &&
    !(p.flags & ~COMMAND_ENABLE) && p.pan >= SERVO_MIN_DEG &&
    p.pan <= SERVO_MAX_DEG && p.tilt >= SERVO_MIN_DEG && p.tilt <= SERVO_MAX_DEG;
}
inline bool validStatus(const StatusPacket &p) {
  return p.magic == PACKET_MAGIC && p.version == PROTOCOL_VERSION &&
    !(p.flags & ~(STATUS_ACTIVE | STATUS_LOCAL)) && p.pan >= SERVO_MIN_DEG &&
    p.pan <= SERVO_MAX_DEG && p.tilt >= SERVO_MIN_DEG && p.tilt <= SERVO_MAX_DEG;
}

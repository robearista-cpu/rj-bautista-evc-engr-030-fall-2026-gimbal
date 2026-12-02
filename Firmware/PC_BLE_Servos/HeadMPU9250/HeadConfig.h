#pragma once
#include <stdint.h>
#include <stdlib.h>

constexpr uint16_t HEAD_CONFIG_MAGIC = 0x484D;
enum HeadOperation : uint8_t { HEAD_QUERY=1, HEAD_APPLY, HEAD_CAL_BEGIN, HEAD_CAL_CAPTURE, HEAD_CAL_CANCEL };
enum HeadResult : uint8_t {
  HEAD_OK=0, HEAD_BUSY, HEAD_NO_IMU, HEAD_INVALID, HEAD_WRONG_STEP,
  HEAD_MOVED, HEAD_BAD_POSES, HEAD_SAVE_FAILED, HEAD_CANCELLED, HEAD_NO_LINK, HEAD_TIMEOUT
};

// Signed axis codes: 1=yaw/Z, 2=pitch/Y, 3=roll/X. Negative reverses motion.
// Limits are head angles in hundredths of a degree for each servo endpoint.
struct __attribute__((packed)) HeadConfigMessage {
  uint16_t magic = HEAD_CONFIG_MAGIC;
  uint8_t version = 1;
  uint8_t operation = HEAD_QUERY;
  uint32_t request = 0;
  int8_t panInput = 1, tiltInput = 2;
  uint8_t step = 0, result = HEAD_OK;
  uint16_t panPositive = 9000, panNegative = 9000;
  uint16_t tiltPositive = 18000, tiltNegative = 18000;
};
static_assert(sizeof(HeadConfigMessage)==20, "Head settings fit the default BLE payload");

inline bool validHeadEnvelope(const HeadConfigMessage &message) {
  return message.magic==HEAD_CONFIG_MAGIC && message.version==1 && message.request!=0 &&
    message.operation>=HEAD_QUERY && message.operation<=HEAD_CAL_CANCEL &&
    message.step<=6 && message.result<=HEAD_TIMEOUT;
}
inline bool validHeadMapping(const HeadConfigMessage &message) {
  return abs(message.panInput)>=1 && abs(message.panInput)<=3 &&
    abs(message.tiltInput)>=1 && abs(message.tiltInput)<=3 &&
    abs(message.panInput)!=abs(message.tiltInput) &&
    message.panPositive>=500 && message.panPositive<=36000 &&
    message.panNegative>=500 && message.panNegative<=36000 &&
    message.tiltPositive>=500 && message.tiltPositive<=36000 &&
    message.tiltNegative>=500 && message.tiltNegative<=36000;
}

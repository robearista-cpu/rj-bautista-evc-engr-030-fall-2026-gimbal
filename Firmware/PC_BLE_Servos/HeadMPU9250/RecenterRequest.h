#pragma once
#include "HeadPose.h"
#include <stdint.h>

// Remember the pose at the press, not the later Bluetooth acknowledgement.
struct RecenterRequest {
  bool active=false, sent=false;
  uint32_t started=0, firstSequence=0;
  HeadQuaternion reference{1,0,0,0};
  void begin(const HeadQuaternion &pose, uint32_t now) {
    reference=pose; started=now; active=true; sent=false;
  }
  void cancel() { active=false; sent=false; }
  void markSent(uint32_t sequence) {
    if (active && !sent) { firstSequence=sequence; sent=true; }
  }
  bool acknowledged(uint32_t sequence, bool local) const {
    return active && sent && !local && int32_t(sequence-firstSequence)>=0;
  }
  bool expired(uint32_t now, uint32_t timeout) const { return active && now-started>timeout; }
};

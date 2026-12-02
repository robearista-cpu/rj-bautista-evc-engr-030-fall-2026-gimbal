#pragma once
#include <stdint.h>
#include <stdio.h>
#include <Preferences.h>

struct MotionRequest { uint32_t id=0; int operation=0, speed=0; };
inline bool parseMotionRequest(const char *line, MotionRequest &request) {
  unsigned long id=0; int used=0;
  if (sscanf(line,"@M,%d,%lu,%d%n",&request.operation,&id,&request.speed,&used)!=3 ||
      line[used]!='\0' || !id || id>UINT32_MAX ||
      request.operation<1 || request.operation>2) return false;
  request.id=uint32_t(id);
  return true;
}

class MotionSettings {
 public:
  int speed=35;
  static bool valid(int value) { return value>=5 && value<=100; }
  void load() {
    Preferences storage;
    if (!storage.begin("gimbal-motion",true)) return;
    int32_t saved=35;
    if (storage.getBytesLength("speed")==sizeof(saved) &&
        storage.getBytes("speed",&saved,sizeof(saved))==sizeof(saved) && valid(saved)) speed=saved;
    storage.end();
  }
  // Changing a setting never changes targets, ownership, or output-enable state.
  int process(const MotionRequest &request) {
    if (request.operation==1) return 0;
    if (!valid(request.speed)) return 1;
    if (request.speed==speed) return 0; // retries do not rewrite flash
    Preferences storage;
    if (!storage.begin("gimbal-motion",false)) return 2;
    const int32_t saved=request.speed;
    const bool ok=storage.putBytes("speed",&saved,sizeof(saved))==sizeof(saved);
    storage.end();
    if (!ok) return 2;
    speed=request.speed;
    return 0;
  }
};

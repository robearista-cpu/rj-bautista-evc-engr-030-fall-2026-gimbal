#include <cassert>
#include <cstdio>
#include "../ServoReceiverBLE/MotionSettings.h"
int main() {
  MotionSettings settings;
  settings.load(); assert(settings.speed==35);
  MotionRequest request;
  assert(parseMotionRequest("@M,1,1,0",request));
  assert(settings.process(request)==0 && settings.speed==35 && Preferences::writes==0);
  assert(!parseMotionRequest("@M,2,0,20",request));
  assert(!parseMotionRequest("@M,3,2,20",request));
  assert(!parseMotionRequest("@M,2,2,20extra",request));
  assert(parseMotionRequest("@M,2,2,20",request));
  assert(settings.process(request)==0 && settings.speed==20 && Preferences::writes==1);
  assert(settings.process(request)==0 && Preferences::writes==1);
  MotionSettings rebooted; rebooted.load(); assert(rebooted.speed==20);
  for (int speed : {0,4,101,360}) {
    request.speed=speed;
    assert(settings.process(request)==1 && settings.speed==20);
  }
  request.speed=50; Preferences::failWrites=true;
  assert(settings.process(request)==2 && settings.speed==20);
  Preferences::failWrites=false;
  rebooted.load(); assert(rebooted.speed==20);
  puts("PASS: speed validation, persistence, retry and failed-save rollback");
}

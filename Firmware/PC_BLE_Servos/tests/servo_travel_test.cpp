#include <cassert>
#include <iostream>
#include "../ServoReceiverBLE/ServoTravel.h"
int main() {
  ServoSettings settings;
  assert(settings.travel.valid());
  for (int angle=-90;angle<=270;++angle) {
    assert(settings.travel.pan.map(angle,90)==settings.travel.pan.clamp(angle));
    assert(settings.travel.tilt.map(angle,180)==angle);
  }
  ServoAxisTravel adjusted{-30,100,220};
  assert(adjusted.map(0,90)==-30 && adjusted.map(90,90)==100 && adjusted.map(180,90)==220);
  assert(adjusted.map(135,90)==160 && adjusted.map(45,90)==35);
  ServoRequest request;
  assert(parseServoRequest("@S,3,1,1,5,0,0,0,0",request));
  assert(!parseServoRequest("@S,3,1,1,5,0,0,0,0extra",request));
  assert(!parseServoRequest("@S,3,0,1,5,0,0,0,0",request));
  assert(!parseServoRequest("@S,2,2,0,90,65536,-90,90,270",request));
  int pan=90,tilt=90; bool changed=false;
  parseServoRequest("@S,3,1,1,5,0,0,0,0",request);
  auto reply=settings.process(request,90,90,pan,tilt,false,false,changed);
  assert(changed && reply.result==0 && pan==95 && tilt==90);
  reply=settings.process(request,95,90,pan,tilt,true,false,changed);
  assert(!changed && pan==95 && reply.panTarget==95);
  request.id=2; request.value[1]=-5;
  settings.process(request,95,90,pan,tilt,true,false,changed);
  assert(changed && pan==90);
  request.id=3;
  reply=settings.process(request,90,90,pan,tilt,true,true,changed);
  assert(!changed && reply.result==3 && pan==90);
  parseServoRequest("@S,2,4,-30,100,220,-40,80,250",request);
  reply=settings.process(request,90,90,pan,tilt,true,false,changed);
  assert(changed && reply.result==0 && pan==90 && tilt==90);
  ServoSettings rebooted; rebooted.load();
  assert(rebooted.travel.pan.maximum==220 && rebooted.travel.tilt.center==80);
  assert(rebooted.travel.pan.map(180,90)==220 && rebooted.travel.tilt.map(-90,180)==-40);
  request.id=5; request.value[2]=95;
  reply=settings.process(request,90,90,pan,tilt,true,false,changed);
  assert(!changed && reply.result==1 && settings.travel.pan.maximum==220);
  request.id=6; request.value[2]=210; Preferences::failWrites=true;
  reply=settings.process(request,90,90,pan,tilt,true,false,changed);
  assert(!changed && reply.result==2 && settings.travel.pan.maximum==220);
  Preferences::failWrites=false;
  parseServoRequest("@S,4,7,0,0,0,0,0,0",request);
  settings.process(request,90,90,pan,tilt,true,false,changed);
  assert(pan==100 && tilt==80);
  parseServoRequest("@S,3,8,2,10,0,0,0,0",request);
  tilt=247; settings.process(request,100,247,pan,tilt,true,false,changed);
  assert(tilt==250);
  std::cout<<"Servo travel tests passed: mapping, jog deduplication, limits, persistence, rollback.\n";
}

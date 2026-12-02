#include "../HeadMPU9250/HeadTrackingFilter.h"
#include "../HeadMPU9250/HeadMapping.h"
#include <assert.h>
#include <stdio.h>
#include <initializer_list>

int main() {
  HeadTrackingFilter pan(0,180), tilt(-90,270);
  // Stationary sensor noise at a non-center position, near a rounding boundary.
  pan.reset(152,0); tilt.reset(147,0);
  for (uint32_t t=10;t<=20000;t+=10) {
    const float noise=0.9f*sinf(t*0.031f)+0.4f*sinf(t*0.073f);
    assert(pan.update(152.45f+noise,t)==152);
    assert(tilt.update(147.50f+0.2f*sinf(t*0.11f),t)==147);
  }
  // A sustained single degree and a very slow ramp must not be frozen out.
  pan.reset(90,0);
  // Briefly crossing the filtered threshold must not send a one-degree blip.
  for (uint32_t t=10;t<=500;t+=10) assert(pan.update(91,t)==90);
  for (uint32_t t=510;t<=1000;t+=10) assert(pan.update(90,t)==90);
  pan.reset(90,0);
  for (uint32_t t=10;t<=1000;t+=10) pan.update(91,t);
  assert(pan.update(91,1010)==91);
  pan.reset(90,0);
  int last=90;
  for (uint32_t t=10;t<=20000;t+=10) {
    const float target=90+t*0.0005f; // half a nominal servo degree per second
    const int result=pan.update(target,t);
    assert(result>=last && target-result<1.1f);
    last=result;
  }
  assert(last>=99);
  // Deliberate large motion responds promptly, then settles without overshoot.
  pan.reset(90,0);
  for (uint32_t t=10;t<=100;t+=10) last=pan.update(150,t);
  assert(last>=140 && last<=150);
  for (uint32_t t=110;t<=1600;t+=10) {
    const int result=pan.update(150,t);
    assert(result>=last && result<=150); last=result;
  }
  assert(last==150);
  // Reverse direction and reach both full travel endpoints, including extended tilt.
  for (auto *filter : {&pan,&tilt}) {
    const int low=filter==&pan?0:-90, high=filter==&pan?180:270;
    filter->reset(90,0);
    for (uint32_t t=10;t<=2000;t+=10) last=filter->update(high+20,t);
    assert(last==high);
    for (uint32_t t=2010;t<=4000;t+=10) {
      const int result=filter->update(low-20,t);
      assert(result<=last && result>=low); last=result;
    }
    assert(last==low);
    filter->reset(90,4000); // recenter must discard the old moving history
    assert(filter->update(90,4010)==90);
  }
  // Duplicate samples, invalid input and a stale gap cannot create a target jump.
  pan.reset(90,0);
  assert(pan.update(180,0)==90);
  assert(pan.update(NAN,10)==90);
  assert(pan.update(INFINITY,20)==90);
  assert(pan.update(180,1000)==90);
  assert(pan.update(90,1010)==90);
  // Equivalent elapsed time across millis rollover gives equivalent filtering.
  HeadTrackingFilter ordinary(0,180), rollover(0,180);
  ordinary.reset(90,0); rollover.reset(90,UINT32_MAX-49);
  for (uint32_t t=10;t<=1000;t+=10)
    assert(ordinary.update(120,t)==rollover.update(120,uint32_t(UINT32_MAX-49+t)));
  // Preserve fractional mapping; integer APIs and saved mapping remain compatible.
  HeadPose pose; pose.panDegrees=12.3f; pose.tiltDegrees=-20.4f;
  HeadMapping mapping;
  assert(fabsf(mapping.panFloat(pose)-102.3f)<0.001f);
  assert(fabsf(mapping.tiltFloat(pose)-69.6f)<0.001f);
  assert(mapping.pan(pose)==102 && mapping.tilt(pose)==70);
  puts("PASS: rest noise, boundary chatter, slow motion, step response, endpoints, reset, stale data, rollover, mapping");
}

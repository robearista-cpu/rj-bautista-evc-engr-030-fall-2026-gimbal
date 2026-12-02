#include "../HeadMPU9250/RecenterRequest.h"
#include <cassert>
#include <cstdio>

HeadQuaternion yaw(float degrees) {
  const float half=degrees*0.00872664626f;
  return {cosf(half),0,0,sinf(half)};
}

int main() {
  RecenterRequest request;
  request.begin(yaw(40),100);
  assert(!request.acknowledged(12,false)); // Must send first.
  request.markSent(12);
  request.markSent(13); // Remember the first packet even while repeating it.
  assert(!request.acknowledged(11,false));
  assert(!request.acknowledged(12,true)); // Receiver still owned by manual controls.
  assert(request.acknowledged(12,false));
  HeadPose pose;
  pose.center(request.reference);
  pose.update(yaw(45)); // Motion during BLE acknowledgement remains relative to the press.
  assert(fabsf(pose.panDegrees-5)<0.02f);
  request.cancel();
  assert(!request.acknowledged(13,false));
  request.begin(yaw(-70),500); // Second press replaces the old forward direction.
  request.markSent(30);
  assert(!request.acknowledged(29,false));
  pose.center(request.reference);
  pose.update(yaw(-70));
  assert(fabsf(pose.panDegrees)<0.02f);
  request.begin(yaw(0),0xfffffff0u);
  request.markSent(0xfffffffeu);
  assert(request.acknowledged(1,false));
  assert(!request.acknowledged(0xfffffffdu,false));
  assert(!request.expired(0x100u,500));
  assert(request.expired(0x200u,500));
  request.cancel();
  assert(!request.expired(0x500u,500));
  std::puts("Recenter tests passed");
}

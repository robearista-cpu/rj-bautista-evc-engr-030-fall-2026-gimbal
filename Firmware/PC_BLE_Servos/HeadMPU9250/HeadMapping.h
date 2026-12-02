#pragma once
#include "HeadConfig.h"
#include "HeadPose.h"

struct HeadMapping {
  uint32_t version = 1;
  int8_t panInput = 1, tiltInput = 2;
  uint16_t panPositive = 9000, panNegative = 9000;
  uint16_t tiltPositive = 18000, tiltNegative = 18000;

  void put(HeadConfigMessage &message) const {
    message.panInput=panInput; message.tiltInput=tiltInput;
    message.panPositive=panPositive; message.panNegative=panNegative;
    message.tiltPositive=tiltPositive; message.tiltNegative=tiltNegative;
  }
  void take(const HeadConfigMessage &message) {
    panInput=message.panInput; tiltInput=message.tiltInput;
    panPositive=message.panPositive; panNegative=message.panNegative;
    tiltPositive=message.tiltPositive; tiltNegative=message.tiltNegative;
  }
  bool valid() const {
    HeadConfigMessage message;
    put(message);
    return version==1 && validHeadMapping(message);
  }
  static float targetFloat(float angle, uint16_t positive, uint16_t negative, int center, int low, int high) {
    const float limit = (angle>=0 ? positive : negative)*0.01f;
    const float fraction = fmaxf(-1, fminf(1, angle/limit));
    const int span = angle>=0 ? high-center : center-low;
    return center + fraction*span;
  }
  static int target(float angle, uint16_t positive, uint16_t negative, int center, int low, int high) {
    return int(lroundf(targetFloat(angle, positive, negative, center, low, high)));
  }
  float panFloat(const HeadPose &pose) const {
    return targetFloat(pose.axis(abs(panInput)-1)*(panInput>0 ? 1 : -1), panPositive, panNegative, 90, 0, 180);
  }
  float tiltFloat(const HeadPose &pose) const {
    return targetFloat(pose.axis(abs(tiltInput)-1)*(tiltInput>0 ? 1 : -1), tiltPositive, tiltNegative, 90, -90, 270);
  }
  int pan(const HeadPose &pose) const {
    return int(lroundf(panFloat(pose)));
  }
  int tilt(const HeadPose &pose) const {
    return int(lroundf(tiltFloat(pose)));
  }
  // For HeadPose::update(current, panInput, tiltInput), the mounting transform
  // and signs are already applied. Do not select Euler axes a second time.
  float panAim(const HeadPose &pose) const {
    return targetFloat(pose.panDegrees,panPositive,panNegative,90,0,180);
  }
  float tiltAim(const HeadPose &pose) const {
    return targetFloat(pose.tiltDegrees,tiltPositive,tiltNegative,90,-90,270);
  }
};

// Learn independent axes and asymmetric comfortable limits from left/right/up/down.
inline bool learnHeadMapping(const float poses[4][3], int panHint, int tiltHint, HeadMapping &output) {
  float bestScore = -1;
  HeadMapping best;
  for (int panAxis=0; panAxis<3; ++panAxis) {
    if (panHint && panAxis!=abs(panHint)-1) continue;
    for (int tiltAxis=0; tiltAxis<3; ++tiltAxis) {
      if (panAxis==tiltAxis || (tiltHint && tiltAxis!=abs(tiltHint)-1)) continue;
      const float left=poses[0][panAxis], right=poses[1][panAxis];
      const float up=poses[2][tiltAxis], down=poses[3][tiltAxis];
      if (!isfinite(left) || !isfinite(right) || !isfinite(up) || !isfinite(down) ||
          fabsf(left)<5 || fabsf(right)<5 || fabsf(up)<5 || fabsf(down)<5 ||
          left*right>=0 || up*down>=0) continue;
      const float score=fabsf(left)+fabsf(right)+fabsf(up)+fabsf(down)-
        fabsf(poses[2][panAxis])-fabsf(poses[3][panAxis])-
        fabsf(poses[0][tiltAxis])-fabsf(poses[1][tiltAxis]);
      if (score<=bestScore) continue;
      best.panInput=(panAxis+1)*(left>0 ? 1 : -1);
      best.tiltInput=(tiltAxis+1)*(up>0 ? 1 : -1);
      best.panPositive=uint16_t(lroundf(fabsf(left)*100));
      best.panNegative=uint16_t(lroundf(fabsf(right)*100));
      best.tiltPositive=uint16_t(lroundf(fabsf(up)*100));
      best.tiltNegative=uint16_t(lroundf(fabsf(down)*100));
      if (best.valid()) { output=best; bestScore=score; }
    }
  }
  return bestScore>=0;
}

class HeadPoseCapture {
 public:
  void begin() { count=0; moved=false; sum={0,0,0,0}; }
  void add(HeadQuaternion sample) {
    if (count==0) first=sample;
    float dot=first.w*sample.w+first.x*sample.x+first.y*sample.y+first.z*sample.z;
    // Three degrees of total rotation from the first sample.
    if (fabsf(dot)<0.9996573f) moved=true;
    const float sign=dot<0 ? -1.0f : 1.0f;
    sum.w+=sign*sample.w; sum.x+=sign*sample.x;
    sum.y+=sign*sample.y; sum.z+=sign*sample.z;
    ++count;
  }
  bool finish(HeadQuaternion &result) const {
    if (moved || count<20) return false;
    result=sum;
    return result.normalize();
  }
 private:
  HeadQuaternion first{1,0,0,0}, sum{0,0,0,0};
  uint32_t count=0;
  bool moved=false;
};

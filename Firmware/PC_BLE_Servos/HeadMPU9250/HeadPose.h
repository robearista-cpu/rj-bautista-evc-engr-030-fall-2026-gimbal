#pragma once
#include <math.h>

// Quaternion convention follows MPU9250's aircraft frame (X forward, Z down).
struct HeadQuaternion {
  float w, x, y, z;

  bool normalize() {
    const float squared = w*w + x*x + y*y + z*z;
    if (!isfinite(squared) || squared < 0.000001f) return false;
    const float scale = 1.0f / sqrtf(squared);
    w *= scale; x *= scale; y *= scale; z *= scale;
    return true;
  }
};

class HeadPose {
 public:
  void center(const HeadQuaternion &orientation) {
    neutral = orientation;
    previousAzimuth = 0;
    panDegrees = 0;
    tiltDegrees = 0;
    rollDegrees = 0;
    previousRoll = 0;
  }

  void update(const HeadQuaternion &current, int panInput=1, int tiltInput=2) {
    // conjugate(neutral) * current expresses movement in the centered frame.
    const float w = neutral.w*current.w + neutral.x*current.x +
                    neutral.y*current.y + neutral.z*current.z;
    const float sensorX = neutral.w*current.x - neutral.x*current.w -
                    neutral.y*current.z + neutral.z*current.y;
    const float sensorY = neutral.w*current.y + neutral.x*current.z -
                    neutral.y*current.w - neutral.z*current.x;
    const float sensorZ = neutral.w*current.z - neutral.x*current.y +
                    neutral.y*current.x - neutral.z*current.w;
    // Rotate into the selected head mounting frame BEFORE extracting angles.
    // Wire axis labels: 1=yaw/Z, 2=pitch/Y, 3=roll/X. The unused physical
    // axis is head roll; it must not change the pointing direction.
    const int panAxis=panInput<0 ? -panInput : panInput;
    const int tiltAxis=tiltInput<0 ? -tiltInput : tiltInput;
    if (panAxis<1 || panAxis>3 || tiltAxis<1 || tiltAxis>3 || panAxis==tiltAxis) return;
    float headZ[3]={0,0,0}, headY[3]={0,0,0};
    headZ[3-panAxis]=panInput>0 ? 1.0f : -1.0f;
    headY[3-tiltAxis]=tiltInput>0 ? 1.0f : -1.0f;
    const float headX[3]={headY[1]*headZ[2]-headY[2]*headZ[1],
                         headY[2]*headZ[0]-headY[0]*headZ[2],
                         headY[0]*headZ[1]-headY[1]*headZ[0]};
    const float x=sensorX*headX[0]+sensorY*headX[1]+sensorZ*headX[2];
    const float y=sensorX*headY[0]+sensorY*headY[1]+sensorZ*headY[2];
    const float z=sensorX*headZ[0]+sensorY*headZ[1]+sensorZ*headZ[2];
    const float forward = 1.0f - 2.0f*(y*y + z*z);
    const float right = 2.0f*(x*y + w*z);
    const float down = 2.0f*(x*z - w*y);
    const float horizontal = hypotf(forward, right);
    constexpr float TO_DEGREES = 57.2957795131f;

    // Heading is undefined when looking vertically. Keep its previous value.
    if (horizontal > 0.02f) {
      const float azimuth = atan2f(right, forward) * TO_DEGREES;
      panDegrees += remainderf(azimuth - previousAzimuth, 360.0f);
      previousAzimuth = azimuth;
    }
    tiltDegrees = atan2f(-down, horizontal) * TO_DEGREES;
    const float roll=atan2f(2.0f*(w*x+y*z), 1.0f-2.0f*(x*x+y*y))*TO_DEGREES;
    if (horizontal > 0.02f) {
      rollDegrees += remainderf(roll-previousRoll, 360.0f);
      previousRoll=roll;
    }
  }

  float axis(int index) const {
    if (index==0) return panDegrees;
    if (index==1) return tiltDegrees;
    return rollDegrees;
  }

  float panDegrees = 0;
  float tiltDegrees = 0;
  float rollDegrees = 0;

 private:
  HeadQuaternion neutral{1, 0, 0, 0};
  float previousAzimuth = 0;
  float previousRoll = 0;
};

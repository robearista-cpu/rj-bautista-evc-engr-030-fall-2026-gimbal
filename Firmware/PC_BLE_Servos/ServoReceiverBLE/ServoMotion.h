#pragma once
#include <math.h>
#include <stdint.h>

// Limits the requested position trajectory; this is NOT a motor current limit.
// Units are nominal command degrees, not measured shaft degrees.
class ServoMotion {
 public:
  static constexpr float MAX_SPEED = 35.0f;       // degrees/second (was ~100)
  static constexpr float ACCELERATION = 80.0f;   // degrees/second squared

  void reset(float angle) { position=angle; velocity=0; }
  void stop() { velocity=0; } // hold/release/stale link stops without coasting
  void setMaxSpeed(float value) {
    if (isfinite(value) && value>=5 && value<=100) maximumSpeed=value;
  }
  float angle() const { return position; }
  float speed() const { return velocity; }
  int pulse() const { return int(lroundf(1000.0f+position*(1000.0f/180.0f))); }

  void advance(float target, uint32_t elapsedMs, float minimum, float maximum) {
    if (!isfinite(target) || !isfinite(minimum) || !isfinite(maximum) || minimum>=maximum) {
      stop(); return;
    }
    // Never catch up a long blocked loop with a large output jump.
    const float dt=float(elapsedMs>20 ? 20 : elapsedMs)*0.001f;
    if (dt<=0) return;
    target=fmaxf(minimum,fminf(maximum,target));
    const float distance=target-position;
    if (fabsf(distance)<0.0001f && fabsf(velocity)<=ACCELERATION*dt) {
      position=target; stop(); return;
    }
    // Leave braking reserve for discrete updates and changing head targets.
    constexpr float BRAKING=0.8f*ACCELERATION;
    const float halfStep=0.5f*BRAKING*dt;
    const float brakingSpeed=sqrtf(2.0f*BRAKING*fabsf(distance)+halfStep*halfStep)-halfStep;
    const float desired=copysignf(fminf(maximumSpeed,brakingSpeed),distance);
    const float previousVelocity=velocity;
    const float change=fmaxf(-ACCELERATION*dt,fminf(ACCELERATION*dt,desired-velocity));
    velocity+=change;
    float next=position+velocity*dt;
    if (((distance>0 && next>=target) || (distance<0 && next<=target)) &&
        fabsf(distance/dt-previousVelocity)<=ACCELERATION*dt) {
      next=target;
      velocity=distance/dt; // retain the final small step; stop on next update
    }
    // If limits were tightened around an existing position, return slowly.
    // Otherwise, inertia after a reversed target must never exceed the limits.
    const float low=fminf(minimum,position), high=fmaxf(maximum,position);
    const float bounded=fmaxf(low,fminf(high,next));
    if (bounded!=next) stop();
    position=bounded;
  }

 private:
  float position=90, velocity=0;
  float maximumSpeed=MAX_SPEED;
};

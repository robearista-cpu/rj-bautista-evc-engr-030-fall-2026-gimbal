#include "../HeadMPU9250/HeadPose.h"
#include <assert.h>
#include <stdio.h>
#include "../HeadMPU9250/HeadMapping.h"
#include <vector>

class ControllerBleTransport {
 public:
  std::vector<HeadConfigMessage> replies;
  bool sendConfig(const HeadConfigMessage &message) { replies.push_back(message); return true; }
};
#include "../HeadMPU9250/HeadSetup.h"

HeadQuaternion multiply(HeadQuaternion a, HeadQuaternion b) {
  return {a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
          a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
          a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
          a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w};
}

HeadQuaternion angles(float yaw, float pitch, float roll) {
  constexpr float HALF_RAD = 0.00872664626f;
  HeadQuaternion qz{cosf(yaw*HALF_RAD), 0, 0, sinf(yaw*HALF_RAD)};
  HeadQuaternion qy{cosf(pitch*HALF_RAD), 0, sinf(pitch*HALF_RAD), 0};
  HeadQuaternion qx{cosf(roll*HALF_RAD), sinf(roll*HALF_RAD), 0, 0};
  HeadQuaternion result = multiply(multiply(qz, qy), qx);
  assert(result.normalize());
  return result;
}

void near(float actual, float expected) { assert(fabsf(actual - expected) < 0.02f); }

int main() {
  HeadPose pose;
  pose.center(angles(0, 0, 0));
  pose.update(angles(30, 0, 0));
  near(pose.panDegrees, 30); near(pose.tiltDegrees, 0);
  pose.update(angles(-30, 0, 0));
  near(pose.panDegrees, -30);
  pose.update(angles(0, 40, 0));
  near(pose.panDegrees, 0); near(pose.tiltDegrees, 40);
  pose.update(angles(0, -40, 0));
  near(pose.tiltDegrees, -40);
  pose.update(angles(0, 0, 60));
  near(pose.panDegrees, 0); near(pose.tiltDegrees, 0);

  // A tilted/rolled neutral pose still interprets subsequent head motion locally.
  const HeadQuaternion neutral = angles(80, 15, 35);
  pose.center(neutral);
  pose.update(neutral);
  near(pose.panDegrees, 0); near(pose.tiltDegrees, 0);
  pose.update(multiply(neutral, angles(25, -20, 0)));
  near(pose.panDegrees, 25); near(pose.tiltDegrees, -20);

  // Sensor yaw wrapping through +/-180 must not reverse the pan command.
  pose.center(angles(170, 0, 0));
  pose.update(angles(179, 0, 0)); near(pose.panDegrees, 9);
  pose.update(angles(-179, 0, 0)); near(pose.panDegrees, 11);
  pose.update(angles(-160, 0, 0)); near(pose.panDegrees, 30);
  pose.center(angles(0, 0, 0));
  pose.update(angles(170, 0, 0));
  pose.update(angles(-170, 0, 0)); near(pose.panDegrees, 190);

  // Keep heading stable at the vertical singularity.
  pose.center(angles(0, 0, 0));
  pose.update(angles(35, 80, 0));
  pose.update(angles(35, 90, 0));
  near(pose.panDegrees, 35); near(pose.tiltDegrees, 90);

  // All mounting-axis permutations/signs: bank the head while looking off
  // center. Pan/tilt must depend only on the pointing direction, never roll.
  for (int p : {-3,-2,-1,1,2,3}) for (int t : {-3,-2,-1,1,2,3}) {
    if (abs(p)==abs(t)) continue;
    float z[3]={0,0,0}, y[3]={0,0,0};
    z[3-abs(p)]=p>0 ? 1.0f : -1.0f;
    y[3-abs(t)]=t>0 ? 1.0f : -1.0f;
    const float x[3]={y[1]*z[2]-y[2]*z[1],y[2]*z[0]-y[0]*z[2],y[0]*z[1]-y[1]*z[0]};
    for (float yaw : {-55.0f,0.0f,65.0f}) for (float pitch : {-40.0f,0.0f,50.0f}) {
      pose.center(neutral);
      for (float roll : {-70.0f,-25.0f,0.0f,30.0f,70.0f}) {
        const auto h=angles(yaw,pitch,roll);
        const HeadQuaternion sensor{h.w,x[0]*h.x+y[0]*h.y+z[0]*h.z,
          x[1]*h.x+y[1]*h.y+z[1]*h.z,x[2]*h.x+y[2]*h.y+z[2]*h.z};
        pose.update(multiply(neutral,sensor),p,t);
        near(pose.panDegrees,yaw); near(pose.tiltDegrees,pitch);
        HeadMapping configured; configured.panInput=p; configured.tiltInput=t;
        near(configured.panAim(pose),90+yaw);
        near(configured.tiltAim(pose),90+pitch);
      }
    }
  }

  HeadQuaternion scaled{2, 0, 0, 0};
  assert(scaled.normalize()); near(scaled.w, 1);
  HeadQuaternion invalid{0, 0, 0, 0};
  assert(!invalid.normalize());
  invalid.w = NAN;
  assert(!invalid.normalize());
  float poses[4][3]={{-30,1,0},{45,-1,0},{1,20,0},{-1,-35,0}};
  HeadMapping mapping;
  assert(learnHeadMapping(poses,0,0,mapping));
  assert(mapping.panInput==-1 && mapping.tiltInput==2);
  assert(mapping.panPositive==3000 && mapping.panNegative==4500);
  assert(mapping.tiltPositive==2000 && mapping.tiltNegative==3500);
  pose.center(angles(0,0,0)); pose.update(angles(-30,0,0)); assert(mapping.pan(pose)==180);
  pose.update(angles(45,0,0)); assert(mapping.pan(pose)==0);
  pose.update(angles(0,20,0)); assert(mapping.tilt(pose)==270);
  pose.update(angles(0,-35,0)); assert(mapping.tilt(pose)==-90);
  pose.update(angles(-60,0,0)); assert(mapping.pan(pose)==180);
  pose.update(angles(-15,0,0)); assert(mapping.pan(pose)==135);
  assert(!learnHeadMapping(poses,1,1,mapping));
  float small[4][3]{};
  assert(!learnHeadMapping(small,0,0,mapping));
  float swapped[4][3]={{0,0,30},{0,0,-35},{-20,0,0},{25,0,0}};
  assert(learnHeadMapping(swapped,0,0,mapping));
  assert(mapping.panInput==3 && mapping.tiltInput==-1);

  HeadPoseCapture average;
  average.begin();
  for (int i=0;i<30;++i) average.add(angles(20,0,0));
  HeadQuaternion captured;
  assert(average.finish(captured));
  average.begin();
  for (int i=0;i<30;++i) average.add(angles(float(i),0,0));
  assert(!average.finish(captured));

  ControllerBleTransport transport;
  HeadSetup setup(transport);
  HeadConfigMessage command;
  command.request=1; command.operation=HEAD_CAL_BEGIN;
  command.panInput=0; command.tiltInput=0;
  setup.handle(command,false,0);
  assert(transport.replies.back().result==HEAD_NO_IMU);
  command.request++;
  setup.handle(command,true,0);
  assert(setup.active() && transport.replies.back().step==1);
  const unsigned writesBefore=Preferences::writes;
  const HeadQuaternion positions[]={angles(0,0,0),angles(-30,0,0),angles(45,0,0),angles(0,20,0),angles(0,-35,0)};
  for (int step=1;step<=5;++step) {
    command.request++; command.operation=HEAD_CAL_CAPTURE; command.step=step;
    setup.handle(command,true,step*1000);
    assert(transport.replies.back().result==HEAD_BUSY);
    for (int i=0;i<40;++i) setup.sample(positions[step-1]);
    setup.poll(step*1000+650,true);
    assert(transport.replies.back().result==HEAD_OK);
    assert(transport.replies.back().step==step+1);
  }
  assert(!setup.active());
  assert(setup.mapping.panInput==-1 && setup.mapping.tiltPositive==2000);
  assert(Preferences::writes==writesBefore+1);
  setup.handle(command,true,6000); // Retried capture replays its acknowledgment.
  assert(Preferences::writes==writesBefore+1);
  HeadSetup reloaded(transport); reloaded.load();
  assert(reloaded.mapping.panNegative==4500);
  command.request++; command.operation=HEAD_APPLY; command.step=0;
  setup.mapping.put(command); command.panInput=3;
  Preferences::failWrites=true;
  setup.handle(command,true,7000);
  assert(transport.replies.back().result==HEAD_SAVE_FAILED && setup.mapping.panInput==-1);
  Preferences::failWrites=false;
  command.request++; command.operation=HEAD_CAL_BEGIN;
  setup.handle(command,true,8000);
  command.request++; command.operation=HEAD_CAL_CAPTURE; command.step=1;
  setup.handle(command,true,8100);
  setup.poll(8800,false);
  assert(transport.replies.back().result==HEAD_NO_IMU && setup.active());
  setup.poll(70000,true);
  assert(transport.replies.back().result==HEAD_CANCELLED && !setup.active());
  // Side-mounted IMU, with some natural bank in each calibration pose.
  // Learn limits from the corrected pointing frame, not coupled sensor angles.
  command.request++; command.operation=HEAD_CAL_BEGIN;
  command.panInput=0; command.tiltInput=0;
  setup.handle(command,true,80000);
  const float banked[5][3]={{0,0,0},{40,0,15},{-50,0,-12},{0,35,14},{0,-45,-16}};
  for (int step=1;step<=5;++step) {
    const auto h=angles(banked[step-1][0],banked[step-1][1],banked[step-1][2]);
    const HeadQuaternion mounted{h.w,h.y,h.x,-h.z}; // pan -Z, tilt +X
    const auto world=multiply(neutral,mounted);
    command.request++; command.operation=HEAD_CAL_CAPTURE; command.step=step;
    setup.handle(command,true,80000+step*1000);
    for (int i=0;i<40;++i) setup.sample(world);
    setup.poll(80000+step*1000+650,true);
    assert(transport.replies.back().result==HEAD_OK);
  }
  assert(setup.mapping.panInput==-1 && setup.mapping.tiltInput==3);
  assert(setup.mapping.panPositive==4000 && setup.mapping.panNegative==5000);
  assert(setup.mapping.tiltPositive==3500 && setup.mapping.tiltNegative==4500);
  HeadSetup bankedReload(transport); bankedReload.load();
  assert(bankedReload.mapping.panPositive==4000 && bankedReload.mapping.tiltNegative==4500);
  puts("Head pose tests passed (axes, neutral pose, wraparound, vertical, invalid data).");
  puts("Calibration tests passed (full travel, remapping, capture, persistence, retries, failures).");
}

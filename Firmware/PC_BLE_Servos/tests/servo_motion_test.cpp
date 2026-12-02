#include "../ServoReceiverBLE/ServoMotion.h"
#include "../ServoReceiverBLE/LinkConfig.h"
#include <assert.h>
#include <stdio.h>
#include <initializer_list>

int main() {
  ServoMotion motion;
  float prior=90, priorSpeed=0;
  for (int i=0;i<2000;++i) {
    motion.advance(270,10,-90,270);
    assert(motion.angle()>=prior && motion.angle()<=270);
    assert(motion.angle()-prior<=0.3501f);
    assert(fabsf(motion.speed())<=35.001f);
    // Acceleration-limited start, with bounded discrete settling at the end.
    if (fabsf(motion.speed()-priorSpeed)>0.801f) {
      fprintf(stderr,"settling at step %d: position %.6f -> %.6f, velocity %.6f -> %.6f\n",i,prior,motion.angle(),priorSpeed,motion.speed());
      assert(false);
    }
    StatusPacket status{PACKET_MAGIC,PROTOCOL_VERSION,0,1,1,
      int16_t(lroundf(motion.angle())),90,uint16_t(motion.pulse()),1500};
    assert(validStatus(status));
    prior=motion.angle(); priorSpeed=motion.speed();
  }
  assert(fabsf(motion.angle()-270)<0.001f && motion.pulse()==2500);
  for (int i=0;i<2000;++i) motion.advance(-90,10,-90,270);
  assert(fabsf(motion.angle()+90)<0.001f && motion.pulse()==500);
  // Abrupt direction changes may brake through the old direction, but stay
  // inside travel limits and never exceed the speed/acceleration limits.
  motion.reset(90);
  for (int i=0;i<200;++i) {
    prior=motion.angle(); priorSpeed=motion.speed();
    motion.advance(i<100 ? 180 : 0,10,0,180);
    assert(motion.angle()>=0 && motion.angle()<=180);
    assert(fabsf(motion.angle()-prior)<=0.3501f);
    assert(fabsf(motion.speed()-priorSpeed)<=0.801f);
  }
  // A delayed loop cannot dump accumulated movement into one update.
  prior=motion.angle(); motion.advance(0,2000,0,180);
  assert(fabsf(motion.angle()-prior)<=0.701f);
  // Hold is immediate and preserves the exact pulse, not a rounded degree.
  const int held=motion.pulse(); motion.stop();
  assert(motion.pulse()==held && motion.speed()==0);
  motion.reset(190);
  motion.advance(180,10,0,180); // tighten limits without a ten-degree jump
  assert(motion.angle()>189.9f && motion.angle()<190);
  for (int i=0;i<1000;++i) motion.advance(180,10,0,180);
  assert(fabsf(motion.angle()-180)<0.001f);
  motion.reset(90);
  motion.advance(NAN,10,0,180); assert(motion.angle()==90);
  StatusPacket invalid{PACKET_MAGIC,PROTOCOL_VERSION,0,1,1,90,90,1550,1500};
  assert(!validStatus(invalid));
  invalid.panPulseUs=0; invalid.tiltPulseUs=0; invalid.flags=STATUS_RELEASED;
  assert(validStatus(invalid));
  for (float maximum : {5.0f,20.0f,35.0f,100.0f}) {
    motion.reset(90); motion.setMaxSpeed(maximum);
    for (int i=0;i<10000;++i) {
      prior=motion.angle(); priorSpeed=motion.speed();
      motion.advance(270,10,-90,270);
      assert(motion.angle()>=prior && motion.angle()<=270);
      assert(motion.angle()-prior<=maximum*.01f+.001f);
      assert(fabsf(motion.speed())<=maximum+.001f);
      assert(fabsf(motion.speed()-priorSpeed)<=.801f);
    }
    assert(fabsf(motion.angle()-270)<.001f);
  }
  motion.reset(90); motion.setMaxSpeed(100);
  for (int i=0;i<120;++i) motion.advance(270,10,-90,270);
  motion.setMaxSpeed(5);
  for (int i=0;i<150;++i) {
    priorSpeed=motion.speed();
    motion.advance(270,10,-90,270);
    assert(fabsf(motion.speed()-priorSpeed)<=.801f);
  }
  assert(fabsf(motion.speed())<=5.001f);
  motion.setMaxSpeed(NAN); motion.setMaxSpeed(0); motion.setMaxSpeed(101);
  motion.advance(270,10,-90,270); assert(fabsf(motion.speed())<=5.001f);
  puts("PASS: speed, acceleration, reversal, travel, hold, stalled loop, sub-degree feedback");
}

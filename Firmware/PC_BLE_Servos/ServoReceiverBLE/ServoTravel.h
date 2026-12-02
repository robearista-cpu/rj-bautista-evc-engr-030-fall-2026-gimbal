#pragma once
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <Preferences.h>

struct ServoAxisTravel {
  int16_t minimum, center, maximum;
  bool valid() const { return minimum>=-90 && maximum<=270 && minimum<center && center<maximum; }
  int clamp(int angle) const { return angle<minimum ? minimum : angle>maximum ? maximum : angle; }
  int map(int nominal, int span) const {
    float fraction=float(nominal-90)/span;
    fraction=fmaxf(-1, fminf(1, fraction));
    return int(lroundf(center + fraction*(fraction>=0 ? maximum-center : center-minimum)));
  }
};
struct ServoTravel {
  uint32_t version=1;
  ServoAxisTravel pan{0,90,180}, tilt{-90,90,270};
  bool valid() const { return version==1 && pan.valid() && tilt.valid(); }
};
// 1=query, 2=save six limits, 3=jog(axis, delta), 4=center, 5=go(axis, angle).
struct ServoRequest { uint32_t id=0; int operation=0; int value[6]{}; };
inline bool parseServoRequest(const char *line, ServoRequest &request) {
  unsigned long id=0; int used=0;
  if (sscanf(line,"@S,%d,%lu,%d,%d,%d,%d,%d,%d%n", &request.operation,&id,
      &request.value[0],&request.value[1],&request.value[2],&request.value[3],
      &request.value[4],&request.value[5],&used)!=8 || line[used]!='\0' ||
      !id || id>UINT32_MAX || request.operation<1 || request.operation>5) return false;
  request.id=uint32_t(id);
  for (int value:request.value) if (value<-360 || value>360) return false;
  return true;
}
struct ServoReply {
  uint32_t id=0;
  int operation=0, result=0; // 0=OK, 1=invalid, 2=save failed, 3=head calibration busy
  ServoTravel travel;
  int panTarget=90, tiltTarget=90;
};
class ServoSettings {
 public:
  ServoTravel travel;
  void load() {
    Preferences storage;
    if (!storage.begin("gimbal-servo",false)) return;
    ServoTravel saved;
    if (storage.getBytesLength("travel")==sizeof(saved) &&
        storage.getBytes("travel",&saved,sizeof(saved))==sizeof(saved) && saved.valid()) travel=saved;
    storage.end();
  }
  ServoReply process(const ServoRequest &request, int pan, int tilt,
                     int &panTarget, int &tiltTarget, bool manual, bool busy, bool &changed) {
    changed=false;
    if (request.id==last.id) return last; // A retried jog must never move twice.
    int result=0;
    int nextPan=manual ? panTarget : pan, nextTilt=manual ? tiltTarget : tilt;
    ServoTravel next=travel;
    if (request.operation!=1 && busy) result=3;
    else if (request.operation==2) {
      next.pan={int16_t(request.value[0]),int16_t(request.value[1]),int16_t(request.value[2])};
      next.tilt={int16_t(request.value[3]),int16_t(request.value[4]),int16_t(request.value[5])};
      if (!next.valid()) result=1;
      else if (!save(next)) result=2;
      else { travel=next; nextPan=travel.pan.clamp(pan); nextTilt=travel.tilt.clamp(tilt); }
    } else if (request.operation==3 || request.operation==5) {
      const int axis=request.value[0], amount=request.value[1];
      if ((axis!=1 && axis!=2) || (request.operation==3 && (amount==0 || amount<-10 || amount>10))) result=1;
      else if (axis==1) nextPan=travel.pan.clamp(request.operation==3 ? nextPan+amount : amount);
      else nextTilt=travel.tilt.clamp(request.operation==3 ? nextTilt+amount : amount);
    } else if (request.operation==4) {
      nextPan=travel.pan.center; nextTilt=travel.tilt.center;
    } else if (request.operation!=1) result=1;
    if (!result && request.operation!=1) {
      panTarget=nextPan; tiltTarget=nextTilt; changed=true;
    }
    last={request.id,request.operation,result,travel,panTarget,tiltTarget};
    return last;
  }
 private:
  ServoReply last;
  bool save(const ServoTravel &next) {
    Preferences storage;
    if (!storage.begin("gimbal-servo",false)) return false;
    const bool ok=storage.putBytes("travel",&next,sizeof(next))==sizeof(next);
    storage.end(); return ok;
  }
};

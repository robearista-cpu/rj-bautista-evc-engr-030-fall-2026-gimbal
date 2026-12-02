#pragma once
#include "HeadMapping.h"
#include <Preferences.h>

class HeadSetup {
 public:
  explicit HeadSetup(ControllerBleTransport &transport) : ble(transport) {}
  HeadMapping mapping;

  bool active() const { return step>=1 && step<=5; }
  void load() {
    Preferences storage;
    if (!storage.begin("mpu-head", false)) return;
    HeadMapping saved;
    if (storage.getBytesLength("mapping")==sizeof(saved) &&
        storage.getBytes("mapping", &saved, sizeof(saved))==sizeof(saved) && saved.valid()) mapping=saved;
    storage.end();
  }
  void disconnect() { step=0; collecting=false; lastReply.request=0; }
  void cancel() {
    if (!active()) return;
    step=0; collecting=false;
    respond(lastReply, HEAD_CANCELLED);
  }

  void handle(const HeadConfigMessage &request, bool ready, uint32_t now) {
    if (request.request==lastReply.request) { ble.sendConfig(lastReply); return; }
    if (collecting && request.operation!=HEAD_CAL_CANCEL) {
      HeadConfigMessage busy=request;
      busy.result=HEAD_BUSY; busy.step=step; mapping.put(busy);
      ble.sendConfig(busy);
      return;
    }
    lastActivity=now;
    switch (request.operation) {
      case HEAD_QUERY:
        respond(request, HEAD_OK);
        break;
      case HEAD_APPLY: {
        if (active() || !validHeadMapping(request)) { respond(request, HEAD_INVALID); break; }
        HeadMapping next; next.take(request);
        if (!save(next)) { respond(request, HEAD_SAVE_FAILED); break; }
        mapping=next; step=0;
        respond(request, HEAD_OK);
        break;
      }
      case HEAD_CAL_BEGIN:
        if (!ready) { respond(request, HEAD_NO_IMU); break; }
        if (abs(request.panInput)>3 || abs(request.tiltInput)>3 ||
            (request.panInput && request.tiltInput && abs(request.panInput)==abs(request.tiltInput))) {
          respond(request, HEAD_INVALID); break;
        }
        panHint=request.panInput; tiltHint=request.tiltInput;
        step=1; collecting=false;
        respond(request, HEAD_OK);
        break;
      case HEAD_CAL_CAPTURE:
        if (!ready) { respond(request, HEAD_NO_IMU); break; }
        if (!active() || request.step!=step) { respond(request, HEAD_WRONG_STEP); break; }
        capture.begin(); collecting=true; captureStarted=now;
        captureRequest=request;
        respond(request, HEAD_BUSY);
        break;
      case HEAD_CAL_CANCEL:
        step=0; collecting=false;
        respond(request, HEAD_CANCELLED);
        break;
    }
  }

  void sample(const HeadQuaternion &orientation) {
    if (collecting) capture.add(orientation);
  }
  void poll(uint32_t now, bool fresh) {
    if (active() && now-lastActivity>60000) { cancel(); return; }
    if (!collecting || now-captureStarted<600) return;
    collecting=false;
    HeadQuaternion captured;
    if (!fresh) { respond(captureRequest, HEAD_NO_IMU); return; }
    if (!capture.finish(captured)) { respond(captureRequest, HEAD_MOVED); return; }
    if (step==1) {
      neutral=captured;
    } else {
      capturedPoses[step-2]=captured;
      HeadPose relative;
      relative.center(neutral); relative.update(captured);
      for (int axis=0; axis<3; ++axis) poses[step-2][axis]=relative.axis(axis);
    }
    if (step<5) {
      ++step;
      respond(captureRequest, HEAD_OK);
      return;
    }
    HeadMapping next;
    if (!learnHeadMapping(poses, panHint, tiltHint, next)) {
      step=1;
      respond(captureRequest, HEAD_BAD_POSES);
      return;
    }
    // Re-measure limits in the corrected mounting frame, not sensor Euler axes.
    float limits[4];
    for (int i=0;i<4;++i) {
      HeadPose aim; aim.center(neutral);
      aim.update(capturedPoses[i],next.panInput,next.tiltInput);
      limits[i]=(i<2 ? aim.panDegrees : aim.tiltDegrees)*(i%2 ? -1.0f : 1.0f);
      if (!isfinite(limits[i]) || limits[i]<5 || limits[i]>360) {
        step=1; respond(captureRequest,HEAD_BAD_POSES); return;
      }
    }
    next.panPositive=uint16_t(lroundf(limits[0]*100));
    next.panNegative=uint16_t(lroundf(limits[1]*100));
    next.tiltPositive=uint16_t(lroundf(limits[2]*100));
    next.tiltNegative=uint16_t(lroundf(limits[3]*100));
    if (!save(next)) { step=0; respond(captureRequest, HEAD_SAVE_FAILED); return; }
    mapping=next; step=6;
    respond(captureRequest, HEAD_OK);
  }

 private:
  ControllerBleTransport &ble;
  uint8_t step=0;
  int panHint=0, tiltHint=0;
  bool collecting=false;
  uint32_t captureStarted=0, lastActivity=0;
  HeadQuaternion neutral{1,0,0,0};
  HeadQuaternion capturedPoses[4]{};
  float poses[4][3]{};
  HeadPoseCapture capture;
  HeadConfigMessage lastReply, captureRequest;

  void respond(const HeadConfigMessage &request, HeadResult result) {
    lastReply=request;
    lastReply.result=result; lastReply.step=step;
    mapping.put(lastReply);
    ble.sendConfig(lastReply);
  }
  bool save(const HeadMapping &next) {
    Preferences storage;
    if (!next.valid() || !storage.begin("mpu-head", false)) return false;
    const bool success=storage.putBytes("mapping", &next, sizeof(next))==sizeof(next);
    storage.end();
    return success;
  }
};

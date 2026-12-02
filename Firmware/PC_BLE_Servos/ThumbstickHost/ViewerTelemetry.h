#pragma once
#include "LinkConfig.h"
#include <NimBLEDevice.h>

// PC subscribes to this service on the HOST. Servo control uses a different
// service on the receiver and does not depend on a viewer being connected.
constexpr char VIEW_SERVICE[] = "7af71101-c0de-4b10-a91b-7170616e7469";
constexpr char VIEW_FRAME[]   = "7af71102-c0de-4b10-a91b-7170616e7469";
struct __attribute__((packed)) ViewFrame {
  uint16_t magic;
  uint8_t version, link;       // link bits: 1=receiver connected, 2=fresh matching reply
  uint32_t hostMs;
  int16_t pan, tilt;           // receiver's last PWM commands
  uint16_t panUs, tiltUs;
  int8_t x, y;                  // signed percent, before dead zone
  uint8_t stickFlags, receiverFlags;
};
static_assert(sizeof(ViewFrame)==20, "Viewer notification must fit the default BLE MTU");

class ViewerTelemetry {
 public:
  bool begin() {
    server=NimBLEDevice::createServer();
    if (!server) return false;
    server->advertiseOnDisconnect(true);
    auto service=server->createService(VIEW_SERVICE);
    if (!service) return false;
    stream=service->createCharacteristic(VIEW_FRAME, NIMBLE_PROPERTY::NOTIFY, sizeof(ViewFrame));
    if (!stream || !service->start()) return false;
    auto advertising=NimBLEDevice::getAdvertising();
    advertising->enableScanResponse(true);
    advertising->addServiceUUID(VIEW_SERVICE);
    advertising->setName("C3-Gimbal-View");
    return advertising->start();
  }

  void publish(uint32_t now, bool linked, bool fresh, const StatusPacket &reply, const StickReading &stick) {
    if (!stream || now-lastNotify<50 || !server->getConnectedCount()) return;
    lastNotify=now;
    ViewFrame frame{};
    frame.magic=0x5654; frame.version=1; frame.hostMs=now;
    frame.link=linked ? 1 : 0;
    if (linked && fresh) {
      frame.link|=2;
      frame.pan=reply.pan; frame.tilt=reply.tilt;
      frame.panUs=reply.panPulseUs; frame.tiltUs=reply.tiltPulseUs;
      frame.receiverFlags=reply.flags;
    }
    frame.x=stick.x; frame.y=stick.y; frame.stickFlags=stick.flags;
    stream->setValue(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
    stream->notify();
  }
 private:
  NimBLEServer *server=nullptr;
  NimBLECharacteristic *stream=nullptr;
  uint32_t lastNotify=0;
};

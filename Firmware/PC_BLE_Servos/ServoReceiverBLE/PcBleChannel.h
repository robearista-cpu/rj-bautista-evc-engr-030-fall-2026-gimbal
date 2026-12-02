#pragma once
#include "BlePeers.h"
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

constexpr char PC_SERVICE_UUID[]="7af71201-c0de-4b10-a91b-7170616e7469";
constexpr char PC_NOTIFY_UUID[] ="7af71202-c0de-4b10-a91b-7170616e7469";
constexpr char PC_WRITE_UUID[]  ="7af71203-c0de-4b10-a91b-7170616e7469";

class PcBleChannel : public NimBLECharacteristicCallbacks {
 public:
  struct Chunk { uint32_t epoch, at; uint16_t length; char data[128]; };
  explicit PcBleChannel(BlePeers &p):peers(p) {}
  bool begin(NimBLEServer *server) {
    input=xQueueCreate(16,sizeof(Chunk));
    replies=xQueueCreate(8,sizeof(Line));
    telemetry=xQueueCreate(1,sizeof(Line));
    if (!input || !replies || !telemetry) return false;
    auto *service=server->createService(PC_SERVICE_UUID);
    notifyChar=service->createCharacteristic(PC_NOTIFY_UUID,NIMBLE_PROPERTY::NOTIFY,160);
    notifyChar->setCallbacks(this);
    auto *writeChar=service->createCharacteristic(PC_WRITE_UUID,NIMBLE_PROPERTY::WRITE,128);
    writeChar->setCallbacks(this);
    service->start(); return true;
  }
  void onSubscribe(NimBLECharacteristic *,NimBLEConnInfo &info,uint16_t value) override {
    if (value&1) {
      if (peers.claimPc(info.getConnHandle())) subscribed.store(true);
    } else if (peers.pc.load()==info.getConnHandle()) subscribed.store(false);
  }
  void onWrite(NimBLECharacteristic *c,NimBLEConnInfo &info) override {
    if (!subscribed.load() || peers.pc.load()!=info.getConnHandle()) return;
    const auto value=c->getValue();
    if (!value.size() || value.size()>128) return;
    Chunk chunk{peers.pcEpoch.load(),millis(),uint16_t(value.size()),{}};
    memcpy(chunk.data,value.data(),value.size());
    if (xQueueSend(input,&chunk,0)!=pdTRUE) inputFault.fetch_add(1);
  }
  void disconnected(uint16_t handle) {
    if (peers.pc.load()==handle) subscribed.store(false);
  }
  bool connected() const { return subscribed.load() && peers.pc.load()!=BlePeers::NONE; }
  uint32_t faults() const { return inputFault.load(); }
  void clearInput() { xQueueReset(input); }
  bool receive(Chunk &chunk) { return xQueueReceive(input,&chunk,0)==pdTRUE; }
  void publish(const char *data,size_t length,bool important=false) {
    if (!connected() || !length || length>sizeof(Line::data)) return;
    Line line{peers.pcEpoch.load(),uint16_t(length),{}};
    memcpy(line.data,data,length);
    if (important) xQueueSend(replies,&line,0);
    else xQueueOverwrite(telemetry,&line);
  }
  void poll(NimBLEServer *server) {
    const uint32_t epoch=peers.pcEpoch.load();
    if (!connected()) { offset=0; sending.length=0; return; }
    if (sending.epoch!=epoch) { offset=0; sending.length=0; }
    if (!sending.length) {
      // Configuration replies take priority, but never interleave line fragments.
      while (xQueueReceive(replies,&sending,0)==pdTRUE) {
        if (sending.epoch==epoch) break;
        sending.length=0;
      }
      if (!sending.length && xQueueReceive(telemetry,&sending,0)!=pdTRUE) return;
      if (sending.epoch!=epoch) { sending.length=0; return; }
      offset=0; started=millis();
    }
    const uint16_t handle=peers.pc.load();
    if (handle==BlePeers::NONE) return;
    const uint16_t mtu=server->getPeerInfo(handle).getMTU();
    const size_t maximum=mtu>3 ? mtu-3 : 20;
    const size_t remaining=sending.length-offset;
    const size_t count=remaining<maximum ? remaining : maximum;
    if (notifyChar->notify(reinterpret_cast<const uint8_t *>(sending.data+offset),count,handle)) {
      offset+=count;
      if (offset==sending.length) sending.length=0;
    } else if (millis()-started>1000) {
      // A broken partial stream must reconnect rather than splice later records.
      server->disconnect(handle); sending.length=0;
    }
  }
 private:
  struct Line { uint32_t epoch; uint16_t length; char data[160]; };
  BlePeers &peers;
  NimBLECharacteristic *notifyChar=nullptr;
  QueueHandle_t input=nullptr,replies=nullptr,telemetry=nullptr;
  std::atomic<bool> subscribed{false};
  std::atomic<uint32_t> inputFault{0};
  Line sending{};
  size_t offset=0;
  uint32_t started=0;
};

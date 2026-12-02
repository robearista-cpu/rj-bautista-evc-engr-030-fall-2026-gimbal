#pragma once
#include "LinkConfig.h"
#include "HeadConfig.h"
#include <NimBLEDevice.h> // NimBLE-Arduino 2.3.9
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// Only notification callbacks touch this queue; controller state stays in loop().
static QueueHandle_t bleStatusQueue = nullptr;
static QueueHandle_t headKeyQueue = nullptr;
static QueueHandle_t headConfigQueue = nullptr;
static void headNotification(NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
  if (length == 1 && (data[0] == 'i' || data[0] == 'x' || data[0] == 'v'))
    xQueueOverwrite(headKeyQueue, data);
  if (length == sizeof(HeadConfigMessage) && headConfigQueue) {
    HeadConfigMessage message;
    memcpy(&message, data, sizeof(message));
    if (validHeadEnvelope(message)) xQueueSend(headConfigQueue, &message, 0);
  }
}
static void statusNotification(NimBLERemoteCharacteristic *, uint8_t *data,
                               size_t length, bool) {
  if (!bleStatusQueue || length != sizeof(StatusPacket)) return;
  ReceivedStatus received = {};
  memcpy(&received.packet, data, sizeof(received.packet));
  if (!validStatus(received.packet)) return;
  received.receivedAt = millis();
  xQueueOverwrite(bleStatusQueue, &received);
}

class ControllerBleTransport {
 public:
  bool begin() {
    bleStatusQueue = xQueueCreate(1, sizeof(ReceivedStatus));
    headKeyQueue = xQueueCreate(1, sizeof(uint8_t));
    headConfigQueue = xQueueCreate(4, sizeof(HeadConfigMessage));
    if (!bleStatusQueue || !headKeyQueue || !headConfigQueue) return false;
    NimBLEDevice::init("C3-Gimbal-TX");
    NimBLEDevice::setPower(3);
    client = NimBLEDevice::createClient();
    if (!client) return false;
    client->setConnectTimeout(2000);
    client->setConnectionParams(12, 24, 0, 100); // 15-30ms, no latency, 1s supervision.
    NimBLEScan *scan = NimBLEDevice::getScan();
    scan->setActiveScan(true);
    scan->setInterval(100); scan->setWindow(80);
    scan->setMaxResults(0xFF); // Don't exclude our receiver in a busy BLE room.
    return true;
  }

  bool connected() const { return client && client->isConnected() && commands; }
  uint32_t connectionId() const { return connectionGeneration; }

  // This function may block while DISCONNECTED (750ms scan plus connection /
  // discovery). Call before sampling the IMU so the first sent reading is fresh.
  bool poll() {
    if (connected()) return true;
    commands = nullptr;
    if (!client || (haveScanned && millis() - lastScan < 2000)) return false;
    haveScanned = true; lastScan = millis();
    NimBLEScan *scan = NimBLEDevice::getScan();
    const NimBLEScanResults results = scan->getResults(750, false);
    bool found = false;
    for (int i = 0; i < results.getCount(); ++i) {
      const NimBLEAdvertisedDevice *device = results.getDevice(i);
      if (!device->isAdvertisingService(NimBLEUUID(SERVICE_UUID))) continue;
      Serial.println("Found C3 gimbal service; connecting...");
      // Refresh services on each connection, including after reflashing receiver.
      if (!client->connect(device, true)) break;
      NimBLERemoteService *service = client->getService(SERVICE_UUID);
      NimBLERemoteCharacteristic *status = nullptr;
      if (service) {
        commands = service->getCharacteristic(COMMAND_UUID);
        status = service->getCharacteristic(STATUS_UUID);
        head = service->getCharacteristic(HEAD_UUID);
      }
      xQueueReset(bleStatusQueue);
      xQueueReset(headKeyQueue);
      xQueueReset(headConfigQueue);
      if (!commands || !commands->canWriteNoResponse() || !status ||
          !status->canNotify() || !status->subscribe(true, statusNotification) ||
          !head || !head->canWriteNoResponse() || !head->canNotify() ||
          !head->subscribe(true, headNotification)) {
        commands = nullptr; client->disconnect();
        Serial.println("BLE service setup failed; will retry.");
        break;
      }
      found = true;
      ++connectionGeneration;
      Serial.println("BLE connected; command and status channels ready.");
      break;
    }
    scan->clearResults();
    return found;
  }

  bool send(const ControlPacket &packet) {
    if (!connected()) return false;
    // Success means queued locally. Returned application status proves receipt.
    if (commands->writeValue(reinterpret_cast<const uint8_t *>(&packet),
                             sizeof(packet), false)) return true;
    disconnect();
    return false;
  }
  bool receive(ReceivedStatus &received) {
    return bleStatusQueue && xQueueReceive(bleStatusQueue, &received, 0) == pdTRUE;
  }
  bool sendHead(const HeadSample &s) {
    return connected() && head && head->writeValue(reinterpret_cast<const uint8_t *>(&s), sizeof(s), false);
  }
  bool remoteKey(uint8_t &key) {
    return headKeyQueue && xQueueReceive(headKeyQueue, &key, 0) == pdTRUE;
  }
  bool receiveConfig(HeadConfigMessage &message) {
    return headConfigQueue && xQueueReceive(headConfigQueue, &message, 0)==pdTRUE;
  }
  bool sendConfig(const HeadConfigMessage &message) {
    return connected() && head && head->writeValue(reinterpret_cast<const uint8_t *>(&message), sizeof(message), false);
  }
  void disconnect() {
    commands = nullptr;
    if (client && client->isConnected()) client->disconnect();
  }

 private:
  NimBLEClient *client = nullptr;
  NimBLERemoteCharacteristic *commands = nullptr;
  NimBLERemoteCharacteristic *head = nullptr;
  uint32_t lastScan = 0;
  uint32_t connectionGeneration = 0;
  bool haveScanned = false;
};

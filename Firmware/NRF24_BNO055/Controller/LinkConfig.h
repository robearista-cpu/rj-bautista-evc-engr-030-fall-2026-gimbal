#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>

// GPIO numbers printed on the ESP32-C3 Super Mini, not header positions.
constexpr uint8_t RADIO_CE = 3, RADIO_CSN = 7;
constexpr uint8_t RADIO_SCK = 4, RADIO_MISO = 5, RADIO_MOSI = 6;
constexpr uint8_t RADIO_CHANNEL = 76; // 2476 MHz; keep identical on both boards.
constexpr uint8_t RADIO_ADDRESS[6] = "GIM01";
constexpr uint16_t PACKET_MAGIC = 0x474D;
constexpr uint8_t PROTOCOL_VERSION = 1;
constexpr uint32_t SEND_PERIOD_MS = 20, LINK_TIMEOUT_MS = 500;
constexpr int SERVO_MIN_DEG = 45, SERVO_MAX_DEG = 135, SERVO_CENTER = 90;
constexpr uint8_t COMMAND_ENABLE = 1;
constexpr uint8_t STATUS_ACTIVE = 1, STATUS_LOCAL = 2;

struct __attribute__((packed)) ControlPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t session;
  uint32_t sequence;
  uint8_t pan;
  uint8_t tilt;
};

struct __attribute__((packed)) StatusPacket {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t session;
  uint32_t sequence;
  uint8_t pan;  // Last PWM command, not measured shaft position.
  uint8_t tilt;
};
static_assert(sizeof(ControlPacket) == 14, "Unexpected command format");
static_assert(sizeof(StatusPacket) == 14, "Unexpected status format");
static_assert(sizeof(ControlPacket) <= 32 && sizeof(StatusPacket) <= 32,
              "nRF24 payload limit exceeded");

inline int limitAngle(int value) {
  return constrain(value, SERVO_MIN_DEG, SERVO_MAX_DEG);
}

inline bool startRadio(RF24 &radio) {
  SPI.begin(RADIO_SCK, RADIO_MISO, RADIO_MOSI, RADIO_CSN);
  if (!radio.begin(&SPI)) return false;
  radio.setAddressWidth(5);
  radio.setChannel(RADIO_CHANNEL);
  if (!radio.setDataRate(RF24_250KBPS)) return false;
  radio.setPALevel(RF24_PA_LOW); // Start low when testing PA/LNA radios nearby.
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);
  radio.setRetries(5, 5); // 1.5 ms retry spacing, five retries.
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.flush_rx();
  radio.flush_tx();
  return true;
}

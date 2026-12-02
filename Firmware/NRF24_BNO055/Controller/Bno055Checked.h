#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// Minimal page-0 BNO055 driver based on Bosch BST-BNO055-DS000-18.
// All transactions are checked. A missing sensor cannot stall a reset loop.
// Breakout must be configured for I2C (PS1=0, PS0=0), with 3.3V pull-ups.
struct ImuSample {
  float heading = 0, roll = 0, pitch = 0;
  float qw = 0, qx = 0, qy = 0, qz = 0;
  uint8_t systemCal = 0, gyroCal = 0, accelCal = 0, magCal = 0;
};

class Bno055Checked {
 public:
  bool begin() {
    if (!Wire.begin(0, 1, 100000)) return false; // SDA=0, SCL=1
    Wire.setTimeOut(25);
    delay(900); // Bosch specifies up to 650 ms startup; allow margin.
    address = 0;
    for (uint8_t candidate : {uint8_t(0x28), uint8_t(0x29)}) {
      address = candidate;
      uint8_t id = 0;
      if (read(0x00, &id, 1) && id == 0xA0) break;
      address = 0;
    }
    if (!address) return false;
    if (!write(0x07, 0x00) || !write(0x3D, 0x00)) return false;
    delay(30); // Enter CONFIGMODE before resetting.
    // Some boards NACK the reset write as the device resets. Poll the ID below.
    write(0x3F, 0x20);
    delay(30);
    const uint32_t started = millis();
    bool booted = false;
    while (millis() - started < 2000) {
      uint8_t id = 0;
      if (read(0x00, &id, 1) && id == 0xA0) { booted = true; break; }
      delay(10);
    }
    if (!booted) return false;
    delay(50);
    if (!write(0x07, 0x00) || !write(0x3E, 0x00)) return false;
    delay(10);
    // Degrees, m/s^2, degrees/s, Celsius, Android Euler convention.
    if (!write(0x3B, 0x80) || !write(0x3F, 0x00) ||
        !write(0x3D, 0x0C)) return false; // NDOF: all nine sensor axes.
    delay(30);
    uint8_t mode = 0;
    return read(0x3D, &mode, 1) && mode == 0x0C;
  }

  bool sample(ImuSample &out) {
    uint8_t health[6] = {}, data[14] = {}, mode = 0;
    // CALIB_STAT..SYS_ERR, and heading/roll/pitch + quaternion.
    if (!address || !read(0x35, health, sizeof(health)) ||
        !read(0x3D, &mode, 1) || mode != 0x0C ||
        health[4] != 5 || health[5] != 0 ||
        !read(0x1A, data, sizeof(data))) return false;
    ImuSample value;
    value.heading = signed16(data) / 16.0f;
    value.roll = signed16(data + 2) / 16.0f;
    value.pitch = signed16(data + 4) / 16.0f;
    value.qw = signed16(data + 6) / 16384.0f;
    value.qx = signed16(data + 8) / 16384.0f;
    value.qy = signed16(data + 10) / 16384.0f;
    value.qz = signed16(data + 12) / 16384.0f;
    const float norm = value.qw * value.qw + value.qx * value.qx +
                       value.qy * value.qy + value.qz * value.qz;
    if (value.heading < 0 || value.heading > 360 ||
        fabsf(value.roll) > 180 || fabsf(value.pitch) > 180 ||
        norm < 0.8f || norm > 1.2f) return false;
    value.systemCal = (health[0] >> 6) & 3;
    value.gyroCal = (health[0] >> 4) & 3;
    value.accelCal = (health[0] >> 2) & 3;
    value.magCal = health[0] & 3;
    out = value;
    return true;
  }

 private:
  uint8_t address = 0;
  static int16_t signed16(const uint8_t *p) {
    return int16_t(uint16_t(p[0]) | (uint16_t(p[1]) << 8));
  }
  bool write(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }
  bool read(uint8_t reg, uint8_t *buffer, size_t count) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, count, true) != count) {
      while (Wire.available()) Wire.read();
      return false;
    }
    for (size_t i = 0; i < count; ++i) buffer[i] = Wire.read();
    return true;
  }
};

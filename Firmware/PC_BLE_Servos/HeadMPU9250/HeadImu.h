#pragma once
#include <Wire.h>
#include <MPU9250.h>
#include <Preferences.h>
#include <math.h>

// MPU9250 0.4.8 assumes its requested bytes are available. Fill short reads
// with zero and reject the entire update, including earlier failed transfers.
class CheckedImuWire {
 public:
  bool failed = false;
  void beginTransmission(uint8_t address) { Wire.beginTransmission(address); }
  size_t write(uint8_t value) { return Wire.write(value); }
  uint8_t endTransmission(bool stop = true) {
    const uint8_t result = Wire.endTransmission(stop);
    if (result != 0) failed = true;
    return result;
  }
  size_t requestFrom(uint8_t address, size_t count) {
    const size_t received = Wire.requestFrom(address, count);
    remaining = count;
    if (received != count) failed = true;
    return received;
  }
  int available() { return int(remaining); }
  int read() {
    if (remaining == 0) return -1;
    --remaining;
    if (Wire.available()) return Wire.read();
    failed = true;
    return 0;
  }

 private:
  size_t remaining = 0;
};

struct HeadCalibration {
  uint32_t version = 1;
  float accel[3]{};
  float gyro[3]{};
  float mag[3]{};
  float magScale[3]{1, 1, 1};

  bool valid() const {
    if (version != 1) return false;
    for (int axis = 0; axis < 3; ++axis) {
      if (!isfinite(accel[axis]) || !isfinite(gyro[axis]) ||
          !isfinite(mag[axis]) || !isfinite(magScale[axis]) ||
          fabsf(accel[axis]) > 32768 || fabsf(gyro[axis]) > 32768 ||
          magScale[axis] <= 0) return false;
    }
    return true;
  }
};

class HeadImu {
 public:
  MPU9250_<CheckedImuWire> sensor;
  CheckedImuWire wire;
  HeadCalibration calibration;
  uint8_t address = 0;

  void loadCalibration() {
    Preferences storage;
    if (!storage.begin("mpu-head", false)) return;
    HeadCalibration saved;
    const bool loaded = storage.getBytesLength("calibration") == sizeof(saved) &&
      storage.getBytes("calibration", &saved, sizeof(saved)) == sizeof(saved) && saved.valid();
    storage.end();
    if (loaded) {
      calibration = saved;
      Serial.println("Loaded saved MPU calibration.");
    } else {
      Serial.println("MPU calibration available with c (flat/still) and m (rotate all axes).");
    }
  }

  bool begin() {
    address = 0;
    for (uint8_t candidate : {uint8_t(0x68), uint8_t(0x69)}) {
      Wire.beginTransmission(candidate);
      Wire.write(0x75);
      if (Wire.endTransmission(false) != 0 || Wire.requestFrom(candidate, uint8_t(1)) != 1) continue;
      const int identity = Wire.read();
      Serial.printf("IMU address 0x%02X, identity 0x%02X\n", candidate, identity);
      if (identity == 0x71 || identity == 0x73) {
        address = candidate;
        break;
      }
    }
    return address != 0 && initialize(true);
  }

  bool initialize(bool applySaved) {
    sensor = MPU9250_<CheckedImuWire>{};
    wire.failed = false;
    MPU9250Setting settings;
    settings.accel_fs_sel = ACCEL_FS_SEL::A4G;
    settings.gyro_fs_sel = GYRO_FS_SEL::G500DPS;
    if (!sensor.setup(address, settings, wire) || wire.failed) return false;
    sensor.setMagneticDeclination(0);
    if (applySaved) {
      sensor.setAccBias(calibration.accel[0], calibration.accel[1], calibration.accel[2]);
      sensor.setGyroBias(calibration.gyro[0], calibration.gyro[1], calibration.gyro[2]);
      sensor.setMagBias(calibration.mag[0], calibration.mag[1], calibration.mag[2]);
      sensor.setMagScale(calibration.magScale[0], calibration.magScale[1], calibration.magScale[2]);
    }
    return !wire.failed;
  }

  bool update() {
    wire.failed = false;
    const bool received = sensor.update();
    return received && !wire.failed;
  }

  // Called with tracking stopped and the BLE control connection closed.
  bool calibrate(char kind) {
    if (!initialize(false)) return false;
    HeadCalibration next = calibration;
    if (kind == 'c') {
      Serial.println("Lay the board flat, +Z up, and hold still. Starting in 3 seconds.");
      delay(3000);
      sensor.calibrateAccelGyro();
      for (int axis = 0; axis < 3; ++axis) {
        next.accel[axis] = sensor.getAccBias(axis);
        next.gyro[axis] = sensor.getGyroBias(axis);
      }
    } else {
      Serial.println("Rotate through every orientation until calibration finishes (about 25 seconds).");
      sensor.calibrateMag();
      for (int axis = 0; axis < 3; ++axis) {
        next.mag[axis] = sensor.getMagBias(axis);
        next.magScale[axis] = sensor.getMagScale(axis);
      }
    }
    if (!wire.failed && next.valid()) {
      calibration = next;
      Preferences storage;
      bool saved = false;
      if (storage.begin("mpu-head", false)) {
        saved = storage.putBytes("calibration", &calibration, sizeof(calibration)) == sizeof(calibration);
        storage.end();
      }
      Serial.println(saved ? "Calibration saved across restarts." :
                             "Calibration active. Saving failed, so repeat after restart.");
    } else {
      Serial.println("Calibration failed. Restoring previous calibration.");
    }
    return initialize(true);
  }
};

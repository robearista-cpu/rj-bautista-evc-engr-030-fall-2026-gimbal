// ESP32-C3 Super Mini + MPU-9250 breakout, using I2C.
// VCC/VDD -> 3V3, GND -> GND, SDA -> GPIO4, SCL -> GPIO5.
// CS/NCS -> 3V3, AD0/ADO -> GND (address 0x68).
// If exposed: VDDIO -> 3V3, FSYNC -> GND.
// INT, EDA/AUXDA, and ECL/AUXCL are unused by this sketch.
// SDA and SCL need pull-ups to 3V3, usually fitted on the breakout.
// Library Manager: MPU9250 by hideakitai, version 0.4.8.
// Board: ESP32C3 Dev Module. USB CDC On Boot: Enabled.
// Serial Monitor: 115200 baud. Send c or m to calibrate.

#include <Arduino.h>
#include <Wire.h>
#include <MPU9250.h>
#include <math.h>

constexpr int IMU_SDA = 4;
constexpr int IMU_SCL = 5;
constexpr uint32_t PRINT_INTERVAL_MS = 100;

MPU9250 imu;
uint32_t lastPrint = 0;
uint32_t lastData = 0;

void stopWithError(const char *message) {
  while (true) {
    Serial.println(message);
    delay(2000);
  }
}

int readChipId(uint8_t address) {
  Wire.beginTransmission(address);
  Wire.write(0x75);  // WHO_AM_I register
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(address, uint8_t(1)) != 1) return -1;
  return Wire.read();
}

void handleCalibration() {
  if (!Serial.available()) return;
  const char key = Serial.read();
  if (key == 'c') {
    Serial.println("Place the board flat, Z axis up. Hold it still. Starting in 3 seconds.");
    delay(3000);
    imu.setAccBias(0, 0, 0);
    imu.setGyroBias(0, 0, 0);
    imu.calibrateAccelGyro();
    for (uint8_t axis = 0; axis < 3; ++axis) {
      if (!isfinite(imu.getAccBias(axis)) || !isfinite(imu.getGyroBias(axis))) {
        stopWithError("Calibration failed. Check sensor power and restart.");
      }
    }
    Serial.println("Accelerometer and gyro calibration complete.");
    lastData = millis();
  } else if (key == 'm') {
    Serial.println("Rotate the board through all orientations for about 25 seconds.");
    Serial.println("Start moving now. Keep rotating until the completion message.");
    imu.calibrateMag();
    for (uint8_t axis = 0; axis < 3; ++axis) {
      if (!isfinite(imu.getMagBias(axis)) || !isfinite(imu.getMagScale(axis)) ||
          imu.getMagScale(axis) <= 0) {
        imu.setMagBias(0, 0, 0);
        imu.setMagScale(1, 1, 1);
        Serial.println("Mag calibration failed. Send m and rotate through every axis again.");
        lastData = millis();
        return;
      }
    }
    Serial.println("Magnetometer calibration complete. Allow the orientation to settle.");
    lastData = millis();
  }
}

void setup() {
  Serial.begin(115200);
  const uint32_t started = millis();
  while (!Serial && millis() - started < 3000) delay(10);

  Wire.begin(IMU_SDA, IMU_SCL, 100000);
  Wire.setTimeOut(50);
  delay(200);

  uint8_t imuAddress = 0;
  for (uint8_t address : {uint8_t(0x68), uint8_t(0x69)}) {
    const int chipId = readChipId(address);
    if (chipId < 0) continue;
    Serial.printf("I2C 0x%02X reports WHO_AM_I = 0x%02X\n", address, chipId);
    if (chipId == 0x71 || chipId == 0x73) {
      imuAddress = address;
      Serial.println(chipId == 0x71 ? "MPU-9250 detected." : "MPU-9255 detected.");
      break;
    }
  }
  if (imuAddress == 0) {
    stopWithError("MPU-9250/9255 not detected. Check 3V3, GND, SDA=4, SCL=5, CS high, and the chip label.");
  }

  imu.verbose(true);  // Also prints the AK8963 magnetometer identity.
  if (!imu.setup(imuAddress)) {
    stopWithError("IMU setup failed. The MPU and its AK8963 magnetometer must both respond.");
  }
  imu.verbose(false);
  // Zero declination keeps heading relative to magnetic north.
  imu.setMagneticDeclination(0.0f);
  Serial.println("Connected. Send c for level/stationary calibration, m for magnetic calibration.");
  Serial.println("Calibration lasts until restart. Orientation needs calibration and settling time.");
  lastData = millis();
}

void loop() {
  handleCalibration();
  const uint32_t now = millis();
  if (!imu.update()) {
    if (now - lastData >= 2000) {
      Serial.println("Waiting for IMU readings. Check power and I2C wiring.");
      lastData = now;
    }
    delay(1);
    return;
  }
  lastData = now;
  if (!Serial || now - lastPrint < PRINT_INTERVAL_MS) return;
  lastPrint = now;

  Serial.printf("ORIENTATION deg  yaw=%8.2f  pitch=%8.2f  roll=%8.2f\n",
                imu.getYaw(), imu.getPitch(), imu.getRoll());
  // Library acceleration is in g and includes gravity. Convert to m/s^2.
  Serial.printf("ACCEL m/s^2      x=%8.3f  y=%8.3f  z=%8.3f\n",
                imu.getAccX() * 9.80665f, imu.getAccY() * 9.80665f,
                imu.getAccZ() * 9.80665f);
  Serial.printf("GYRO deg/s       x=%8.3f  y=%8.3f  z=%8.3f\n",
                imu.getGyroX(), imu.getGyroY(), imu.getGyroZ());
  // Library magnetic field is in milligauss. Convert to microtesla.
  Serial.printf("MAG uT           x=%8.3f  y=%8.3f  z=%8.3f\n",
                imu.getMagX() * 0.1f, imu.getMagY() * 0.1f, imu.getMagZ() * 0.1f);
}

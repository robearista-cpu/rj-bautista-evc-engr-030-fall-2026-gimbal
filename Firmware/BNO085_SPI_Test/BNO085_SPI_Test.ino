// ESP32-C3 Super Mini + an SPI-capable BNO085 breakout.
// BNO085 wiring to ESP32-C3:
// VIN/VCC -> 3V3, GND -> GND
// SCK/SCL -> GPIO4, MISO/SDA -> GPIO5, MOSI/DI -> GPIO6
// CS -> GPIO7, INT -> GPIO1, RST -> GPIO0
// PS0/P0 and PS1/P1 -> 3V3 to select SPI before power-up.
// Use the breakout's documented 3.3 V power input, not a regulator output.
// Install Adafruit BNO08x and its dependencies through Library Manager.
// Board: ESP32C3 Dev Module. USB CDC On Boot: Enabled.
// Serial Monitor: 115200 baud.

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_BNO08x.h>
#include <math.h>

constexpr int IMU_SCK = 4;
constexpr int IMU_MISO = 5;
constexpr int IMU_MOSI = 6;
constexpr int IMU_CS = 7;
constexpr int IMU_INT = 1;
constexpr int IMU_RESET = 0;
constexpr uint32_t REPORT_INTERVAL_US = 100000;  // 10 Hz per report
constexpr float TO_DEGREES = 180.0f / PI;

Adafruit_BNO08x imu(IMU_RESET);
sh2_SensorValue_t reading;

void stopWithError(const char *message) {
  while (true) {
    Serial.println(message);
    delay(2000);
  }
}

bool enableReports() {
  const sh2_SensorId_t reports[] = {
    SH2_ROTATION_VECTOR,  // Fused orientation using accel, gyro, and magnetometer
    SH2_ACCELEROMETER,
    SH2_GYROSCOPE_CALIBRATED,
    SH2_MAGNETIC_FIELD_CALIBRATED
  };
  for (sh2_SensorId_t report : reports) {
    if (!imu.enableReport(report, REPORT_INTERVAL_US)) {
      Serial.printf("Could not enable report %u\n", unsigned(report));
      return false;
    }
  }
  return true;
}

void printOrientation() {
  const auto &rotation = reading.un.rotationVector;
  const float w = rotation.real;
  const float x = rotation.i;
  const float y = rotation.j;
  const float z = rotation.k;
  const float normSquared = w*w + x*x + y*y + z*z;
  if (!isfinite(normSquared) || normSquared < 0.000001f) return;

  // Z-Y-X Euler angles, relative to the sensor's coordinate axes.
  const float yaw = atan2f(2.0f * (w*z + x*y),
                           w*w + x*x - y*y - z*z) * TO_DEGREES;
  const float sinPitch = 2.0f * (w*y - z*x) / normSquared;
  const float pitch = asinf(constrain(sinPitch, -1.0f, 1.0f)) * TO_DEGREES;
  const float roll = atan2f(2.0f * (w*x + y*z),
                            w*w - x*x - y*y + z*z) * TO_DEGREES;

  Serial.printf("ORIENTATION deg  yaw=%8.2f  pitch=%8.2f  roll=%8.2f  accuracy=%u\n",
                yaw, pitch, roll, unsigned(reading.status & 0x03));
}

void setup() {
  Serial.begin(115200);
  const uint32_t started = millis();
  while (!Serial && millis() - started < 3000) delay(10);

  // Explicit pin assignments for the Super Mini.
  SPI.begin(IMU_SCK, IMU_MISO, IMU_MOSI, IMU_CS);
  if (!imu.begin_SPI(IMU_CS, IMU_INT, &SPI)) {
    stopWithError("BNO085 connection failed. Check power, SPI wires, INT, RST, and P0/P1 mode.");
  }
  if (!enableReports()) {
    stopWithError("BNO085 report setup failed. Check wiring and restart.");
  }
  Serial.println("BNO085 connected. Move the sensor to see its orientation and nine axes.");
}

void loop() {
  if (imu.wasReset()) {
    Serial.println("BNO085 reset. Enabling reports again.");
    if (!enableReports()) {
      stopWithError("BNO085 report setup failed after reset. Restart the board.");
    }
  }

  if (!imu.getSensorEvent(&reading)) {
    delay(1);
    return;
  }
  if (!Serial) return;

  switch (reading.sensorId) {
    case SH2_ROTATION_VECTOR:
      printOrientation();
      break;
    case SH2_ACCELEROMETER:
      // Acceleration includes gravity.
      Serial.printf("ACCEL m/s^2      x=%8.3f  y=%8.3f  z=%8.3f\n",
                    reading.un.accelerometer.x,
                    reading.un.accelerometer.y,
                    reading.un.accelerometer.z);
      break;
    case SH2_GYROSCOPE_CALIBRATED:
      Serial.printf("GYRO deg/s       x=%8.3f  y=%8.3f  z=%8.3f\n",
                    reading.un.gyroscope.x * TO_DEGREES,
                    reading.un.gyroscope.y * TO_DEGREES,
                    reading.un.gyroscope.z * TO_DEGREES);
      break;
    case SH2_MAGNETIC_FIELD_CALIBRATED:
      Serial.printf("MAG uT           x=%8.3f  y=%8.3f  z=%8.3f\n",
                    reading.un.magneticField.x,
                    reading.un.magneticField.y,
                    reading.un.magneticField.z);
      break;
    default:
      break;
  }
}

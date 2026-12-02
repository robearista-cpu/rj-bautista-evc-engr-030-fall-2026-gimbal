# ESP32-C3 Super Mini: BNO055 radio controller and servo receiver

Two ESP32-C3 Super Mini boards communicate through two nRF24L01+ PA/LNA radios:

    BNO055 -> Controller ESP32-C3 -> nRF24 ))) ((( nRF24 -> ServoReceiver ESP32-C3 -> servos
                                      <--- commanded servo angles and status ---

Assumption: the BNO055 is on the handheld/head-mounted controller. This is remote
orientation control, not closed-loop camera stabilization. If the IMU is mounted
on the camera instead, the feedback/control algorithm needs to change.

## Files

- `Controller/Controller.ino`: manual radio commands, BNO055 NDOF sensor reading,
  orientation zeroing, and selectable pan/tilt tracking.
- `Controller/Bno055Checked.h`: small BNO055 I2C driver with checked reads,
  bounded startup/reset waits, quaternion sanity checks, and calibration status.
- `ServoReceiver/ServoReceiver.ino`: receives commands, drives GPIO10/GPIO20,
  and returns status in ACK payloads.
- Each sketch has its own identical `LinkConfig.h`, so either sketch folder can
  be opened independently in Arduino IDE. Edit matching settings in BOTH copies.

The receiver reuses the Servo objects, GPIO10/GPIO20, 50 Hz, and q/w/a/s 5-degree
controls from the existing `sketch_oct19a.ino`. The original file is untouched.
For first testing, the new code uses 1000-2000 us pulses, a 45-135 degree software
range, and a 100 degree/second maximum command ramp. These are starting settings,
not verified mechanical limits for your linkage or measured shaft angles.

## Parts

- 2 ESP32-C3 Super Mini boards.
- 2 nRF24L01+ PA/LNA radio modules with attached antennas.
- 1 BNO055 breakout configured for I2C, not a bare BNO055 IC.
- Known-good positional servos and a supply rated for their voltage/current.
- Stable regulated 3.3 V radio power at each end; use a regulator with at least
  300 mA available for each radio as a conservative starting point. Confirm the
  actual PA/LNA module's requirements. Do not assume the Super Mini's regulator
  can supply its extra current.

## Radio wiring -- SAME on both boards

Use the GPIO numbers printed on the board. Follow the module's pin labels;
header orientation differs between products.

| Radio signal | ESP32-C3 connection |
| --- | --- |
| VCC | Regulated 3.3 V radio supply; NEVER 5 V on a bare module |
| GND | Supply ground and this ESP32's GND |
| CE | GPIO3 |
| CSN / CS | GPIO7 |
| SCK | GPIO4 |
| MOSI | GPIO6 |
| MISO | GPIO5 |
| IRQ | Leave unconnected |

Put a 10-100 uF capacitor and a 0.1 uF ceramic capacitor across VCC/GND right
at each radio; observe electrolytic polarity. Keep SPI and power leads short.
Attach the antenna before powering the PA/LNA module. Start with the modules
about 1-2 m apart. Code uses `RF24_PA_LOW` for initial bench testing.

The two ends do not need a ground wire between them. Grounds must be common
within each end. If the radio has its own 3.3 V regulator, connect grounds,
but do not connect its output to the ESP32's separate 3.3 V regulator output.
An adapter with a 5 V input is different from a bare radio: only feed 5 V into
an adapter input explicitly labeled/rated for it.

## BNO055 wiring -- Controller only

| BNO055 breakout signal | Connection |
| --- | --- |
| VCC / VIN | 3.3 V, provided your breakout supports it; check its board documentation |
| GND | Controller GND |
| SDA | GPIO0 |
| SCL | GPIO1 |
| ADR / COM3 | Low for 0x28; high for 0x29; code probes both |
| PS0 / PS1, if exposed | Both low for I2C mode |
| RST, if exposed | Keep high using the breakout's pull-up; do not leave floating |

I2C pull-ups must go to 3.3 V. Many breakouts already include them. The code
uses 100 kHz and a 25 ms transaction timeout. BNO055 clock stretching/timing can
still be troublesome on ESP32 hardware; compilation cannot validate this.
Do not enable an external crystal unless the breakout actually has one; this
code uses the BNO055 internal clock. Keep the sensor away from servo motors,
steel, power wires, and the radio when calibrating its magnetic heading.

GPIO2, GPIO8, and GPIO9 are deliberately unused because they are boot strapping
pins. GPIO18/19 are left for USB. GPIO20 is used for your existing servo signal,
so use native USB Serial rather than a UART adapter on GPIO20/21.

## Servo wiring -- ServoReceiver only

| Connection | Destination |
| --- | --- |
| Pan servo signal | GPIO10 |
| Tilt servo signal | GPIO20 |
| Both servo positive leads | External servo supply, typically regulated 5 V if rated for it |
| Both servo grounds | Servo supply ground AND receiver ESP32 GND |

Do not power servos from the ESP32 3.3 V pin. With USB powering the ESP32, connect
the external servo supply to the servos and common ground; do not join its 5 V
output to USB 5 V without a suitable power arrangement. Use servos known to work.

## Arduino setup and first test

1. Install **esp32 by Espressif Systems**, version 3.x, in Boards Manager.
2. Install **RF24 by TMRh20** on both boards and **ESP32Servo** for the receiver
   through Library Manager. The BNO055 code uses the built-in Wire library, so
   no Adafruit BNO055 library is required.
3. Select **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled**, and the correct
   port. Serial Monitor speed is **115200**.
4. Open `ServoReceiver/ServoReceiver.ino` and upload to the servo board. Open
   `Controller/Controller.ino` and upload to the IMU/controller board.
5. Start with servo horns/linkage disconnected so the initial 90 degree startup
   command cannot bind the mechanism. Power the receiver first, then controller.
6. On the CONTROLLER Serial Monitor, send `q`, `w`, `a`, `s`. Pan should step
   down/up and tilt down/up. Both start at 90; initial limits are 45 and 135.
   The controller should print `radio=OK` and returning `RX commanded=...` status.
7. Disconnect controller power. Within 500 ms of the last valid enabled command,
   the receiver should report HOLD and stop its ramp at its current PWM command.
   PWM remains on to hold position. Reconnection resumes valid enabled commands.
8. Test local controls on the RECEIVER if needed. They select local override;
   send `r` to the receiver afterward to hand control back to the radio.
9. Once manual radio control works, calibrate the BNO055 and start tracking.

Do not interpret a returned command angle as verified servo motion: normal
three-wire hobby servos do not send shaft position back to the ESP32.

## Controller keys

| Key | Action |
| --- | --- |
| q / w | GPIO10 pan target -5 / +5 degrees; selects enabled manual mode |
| a / s | GPIO20 tilt target -5 / +5 degrees; selects enabled manual mode |
| c | Center both targets at 90; enabled manual mode |
| i | Capture current sensor orientation as zero and enable IMU control |
| z | Re-zero at current orientation and enable IMU control |
| m | Leave IMU mode; retain current targets in manual mode |
| x | Send stop/hold; receiver stops its ramp at the current command |
| r | Enable manual commands again |
| b | Stop motion and retry BNO055; then use i to re-zero or r for manual |
| h | Print help |

The IMU prints heading/roll/pitch and `CAL=system/gyro/accel/mag` every half second,
even while manual control is selected. Each calibration level is 0-3. Keep the
sensor still for gyro calibration, place it still in several orientations for
the accelerometer, and move it slowly through different orientations for the
magnetometer. Wait for system >=1 and gyro/accel/mag >=2 (preferably all 3), hold
your desired neutral pose, then send `i`. No neutral pose is captured at boot.
Calibration offsets and zero are not saved across power cycles.

For an initial IMU-only test, upload Controller with only the BNO055 connected.
The radio error does not stop the sensor readings. Confirm H/R/P values and
calibration first, then add the radio for the manual link test.

Default mapping:

    pan target  = 90 + wrapped(heading - zero heading)
    tilt target = 90 + wrapped(pitch - zero pitch)

Both targets are clamped to 45-135. Heading differences wrap across north
(359 -> 1 degrees becomes +2, not -358). This simple Euler mapping is intended
for modest pan/tilt movement; it has Euler singularities and is not a general
3D rotation controller. Quaternions are read/validated for future development.

Adjust `TILT_USES_ROLL`, `REVERSE_PAN`, `REVERSE_TILT`, `PAN_GAIN`, and `TILT_GAIN`
in Controller.ino for mounting and direction. For example, gain 0.5 maps a 20
degree sensor movement to a 10 degree servo target change. Changing the IMU's
mounting orientation after zeroing requires re-zeroing.

Any failed sensor read, stale data, bad fusion status/quaternion, or calibration
below the threshold while tracking sends stop and disables tracking. Fix the
sensor/calibration, then press `i` to re-zero/restart. `r` selects manual mode.
The timeout and read checks detect reported faults, but cannot detect every
plausible yet incorrect orientation or magnetic disturbance.

## Two-way communication and limits

Commands are attempted every 20 ms (50 Hz). Both radios use channel 76, 250 kbps,
five-byte addresses, 16-bit CRC, auto-ACK, and dynamic payloads. Each command and
each status packet is 14 bytes. No Wi-Fi/Bluetooth connection is required.

The receiver returns its last PWM command, accepted session/sequence, and mode
flags through an ACK payload. That payload is queued ahead of the next command,
so it normally describes the previous command, not the packet just sent.
`radio=OK` means a recent hardware ACK was heard. `RX ... seq/age` separately
shows application status and its freshness. Status flags are 1=remote active,
2=local override, 0=hold; combinations use the same bits. A startup ACK with
no current controller session is ignored until a matching application reply.

Link timeout is refreshed only by valid, advancing commands; invalid/duplicate
packets do not keep motion active. A new controller boot session can restart
sequence numbers. Radio failure does not prevent receiver local key controls;
IMU failure does not prevent controller manual radio controls.

The seller's 1000 m description is not a tested range for this setup. Verify
power stability, antenna orientation, interference, and actual link behavior
before increasing PA power or distance. This code does not measure RF RSSI or
actual servo position. It does not control a DRV8833/DC motor.

## Verification

Both final sketches compiled successfully on November 7, 2026, with:

- Board: `esp32:esp32:esp32c3:CDCOnBoot=cdc` (ESP32C3 Dev Module, USB CDC enabled).
- Espressif Arduino-ESP32 3.3.10; RF24 1.6.2; receiver ESP32Servo 3.2.1.
- Controller: 333,004 bytes flash, 15,360 bytes global RAM.
- Receiver: 323,024 bytes flash, 14,920 bytes global RAM.

Both LinkConfig.h copies were verified identical. No board was detected during
the local device check. Nothing was uploaded, and physical radio communication,
I2C behavior, calibration, travel limits, and failsafe behavior remain untested.

## Sources

- [RF24 official ACK payload example](https://github.com/nRF24/RF24/blob/master/examples/AcknowledgementPayloads/AcknowledgementPayloads.ino)
- [RF24 common issues and radio power guidance](https://github.com/nRF24/RF24/blob/master/COMMON_ISSUES.md)
- [Bosch BNO055 datasheet: registers, NDOF, calibration, and units](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf)
- [Adafruit BNO055 guide, including ESP32 I2C timing limitations](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor?view=all)
- [Espressif ESP32-C3 pin restrictions](https://documentation.espressif.com/esp32-c3_datasheet_en.pdf)

The supplied AliExpress product page could not be independently opened; this
implementation assumes standard SPI nRF24L01+ PA/LNA modules with the labeled
VCC/GND/CE/CSN/SCK/MOSI/MISO/IRQ pins. Confirm your specific board labels.

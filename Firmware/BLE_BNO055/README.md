# ESP32-C3 Super Mini Bluetooth servo and BNO055 controller

This version uses the Bluetooth Low Energy (BLE) radios built into two ESP32-C3
Super Minis. No NRF24 module, radio adapter, or wires between the two ESP32s are
needed. The original NRF firmware remains in `../NRF24_BNO055/` for later use.

    BNO055 -> ControllerBLE ESP32-C3 ))) built-in BLE ((( ServoReceiverBLE ESP32-C3 -> servos
                                    <--- servo-command status ---

The servo board advertises a custom BLE service; the controller searches for
that service, connects, writes targets, and subscribes to returning status.
They reconnect automatically. Do not pair them through Windows/phone settings.
This is an automatic BLE connection, without a passkey or persistent bonding.
Use one controller/receiver pair for this initial setup. If you build another
pair nearby, give it different UUIDs in BOTH of its LinkConfig.h copies.

## Start here

1. **Disconnect the NRF24 modules** from both ESP32 boards. Leave servo and IMU
   wiring as described below. Put the boards near each other for the first test.
2. In Arduino IDE Boards Manager, install **esp32 by Espressif Systems**, 3.x.
3. In Library Manager, install **NimBLE-Arduino by h2zero**, version **2.3.9**,
   and **ESP32Servo**, version **3.2.1**. Both are already installed on this PC.
   The code targets NimBLE 2.x; 3.x changes the callback API. No RF24 library is
   needed for these sketches. No additional BNO055 library is needed.
4. Select **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled**, and the board's
   correct USB port. Use **115200 baud** for Serial Monitor.
5. Open `ServoReceiverBLE/ServoReceiverBLE.ino` and upload to the servo board.
6. Open `ControllerBLE/ControllerBLE.ino` and upload to the controller board.
   Keep each sketch's accompanying `.h` files beside its `.ino` file.
7. Power the receiver, then the controller. Both run without USB Serial open.
   Expect `BLE=CONNECTED` and returning `RX commanded=...` on the controller.
8. On the CONTROLLER Serial Monitor, send `q/w` for pan and `a/s` for tilt.
   This manual test works with the BNO055 disconnected.
9. Calibrate the IMU, hold the neutral pose, then send `i` to enable tracking.

Start with servo horns/linkage disconnected when testing initial centering.
Both outputs start at a 90 degree command. Limits are initially 45-135 degrees
and pulse endpoints are 1000-2000 us. These are software starting values, not
verified mechanical limits or measured shaft angles. Tune them to your servos
and linkage before attaching the mechanism.

## Wiring

### ServoReceiverBLE board

| Connection | ESP32-C3 / supply connection |
| --- | --- |
| Pan servo signal | GPIO10 |
| Tilt servo signal | GPIO20 |
| Servo positive leads | External regulated supply rated for your servos, typically 5 V |
| Servo grounds | External supply ground AND receiver ESP32 GND |

Use known-good positional servos. Do not power them from the ESP32's 3.3 V pin.
With USB powering the ESP32, connect the external supply to the servos and common
ground; avoid connecting that supply's 5 V output to USB 5 V without appropriate
power isolation. No ground wire is needed between the two wireless boards.
GPIO20 is a servo output, so use native USB Serial rather than a UART adapter on
GPIO20/21.

### ControllerBLE board (BNO055 breakout)

| BNO055 breakout pin | Connection |
| --- | --- |
| VIN / VCC | 3.3 V if supported by your breakout; check its board documentation |
| GND | Controller GND |
| SDA | GPIO0 |
| SCL | GPIO1 |
| ADR / COM3 | Low = 0x28, high = 0x29; code probes both |
| PS0 and PS1, if exposed | Both low for I2C mode |
| RST, if exposed | Keep high with the breakout's pull-up |

I2C pull-ups must connect to 3.3 V; many breakout boards include them. The
included Bno055Checked.h is copied unchanged from the NRF version. It uses
100 kHz I2C, bounded reset/transaction waits, NDOF fusion, checked reads, and
quaternion/calibration checks. The BNO055's I2C timing can be troublesome with
ESP32 boards; hardware verification remains necessary. It uses the BNO055's
internal clock. Keep its magnetometer away from motors, steel, and power wires.

For sensor-only development, upload ControllerBLE with only the BNO055 attached.
It will keep searching for a receiver while printing H/R/P and calibration.
Printing/key handling may pause during disconnected scan/connect attempts.

## Controller controls

| Key | Action |
| --- | --- |
| q / w | Pan target -5 / +5 degrees; enable manual mode |
| a / s | Tilt target -5 / +5 degrees; enable manual mode |
| c | Center both targets at 90; enable manual mode |
| i or z | Capture the current neutral pose and enable IMU tracking |
| m | Leave tracking; keep the current targets in manual mode |
| x | Send stop/hold: stop the receiver's ramp at its current PWM command |
| r | Enable manual control again |
| b | Send stop and retry BNO055 initialization; then i for IMU or r for manual |
| h | Print help |

Calibration prints as `CAL=system/gyro/accel/mag`, with each level 0-3. Let the
gyro calibrate while still, place the sensor still in several different
orientations for the accelerometer, and slowly move it through different
orientations for magnetometer calibration. `i` requires system >=1 and the other
three sensors >=2; all 3 is preferable. Hold your intended neutral pose before
pressing `i`. Zero and calibration offsets are not saved across power cycles.

Heading relative to neutral controls pan. Pitch relative to neutral controls
tilt. Change `TILT_USES_ROLL`, `REVERSE_PAN`, `REVERSE_TILT`, `PAN_GAIN`, and
`TILT_GAIN` near the top of ControllerBLE.ino for your mounting. The initial
mapping is one servo-command degree per sensor degree, with heading wrap handled
across north. This simple Euler mapping suits modest pan/tilt travel, not every
possible 3D orientation. This assumes the IMU is on the controller/head, not on
the moving camera; camera stabilization needs a different feedback algorithm.

## Receiver local controls and hold behavior

`q/w/a/s` on the RECEIVER still control its servos directly. They select local
override, which takes priority over BLE. `c` centers locally; `r` on the receiver
hands control back to the next fresh BLE command. Local override persists through
Bluetooth disconnects.

The receiver ramps at at most 100 command degrees/second. If valid fresh commands
stop for 500 ms, if BLE disconnection is reported, or if stop is received, it
stops the ramp at its last PWM command and keeps the outputs powered to hold.
It does not jump to center. After reconnection, fresh enabled controller commands
resume remote motion; local override still takes priority.

During IMU tracking, a failed/stale sample, bad fusion/quaternion, or inadequate
calibration sends stop and disables tracking until you fix the sensor and press
`i` again (or `r` for manual). These checks cannot detect every plausible but
incorrect orientation or magnetic disturbance.

BLE callbacks copy the latest timestamped packet into a one-element queue. The
receiver main loop validates the connection generation, session/sequence, and
arrival age before updating targets. Old queued commands cannot refresh the
timeout; servo writes happen only in the main loop.

## Returning status and reconnection

The controller attempts 14-byte commands every 20 ms while connected. The
receiver sends 14-byte status notifications about every 100 ms, containing its
accepted session/sequence and last servo PWM command. Normal three-wire servos
do not provide actual shaft-position feedback.

- `BLE=CONNECTED`: BLE command/status characteristics are connected.
- `RX commanded=...`: last commanded angles returned by the receiver.
- `seq` / `age`: accepted command sequence and age of advancing application status.
- Status flags: 1=remote active, 2=local override, 0=hold.
- If application status stops advancing for two seconds, the controller drops
  that connection and retries discovery. Receiver hold still uses 500 ms.

Disconnected scanning takes about 750 ms per attempt, and connection/discovery
can add more time. Manual keys and sensor output may pause during those attempts.
Once connected, the main loop stops scanning and handles normal controls.
Command and notification intervals are scheduling targets, not guaranteed
end-to-end latency. Verify usable range and latency on your own boards; no
long-distance rating from the NRF modules applies to this BLE link.

## First hardware checks

1. Verify manual movement in both directions on both axes and returning status.
2. Turn the controller off while a servo target is changing. Receiver should
   report HOLD and stop the ramp within 500 ms of the last fresh command.
3. Turn the controller back on. Confirm automatic reconnection and control.
4. Test receiver local override, then press receiver `r` and check remote control.
5. Calibrate and zero the BNO055. Check axes/directions before attaching linkage.
6. While tracking, disconnect the IMU. Confirm stop and manual recovery with `r`.

## Sources

- [Espressif: ESP32-C3 supports BLE; Classic Bluetooth is unsupported](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/ble/overview.html)
- [NimBLE-Arduino 2.3.9 client example](https://github.com/h2zero/NimBLE-Arduino/blob/2.3.9/examples/NimBLE_Client/NimBLE_Client.ino)
- [NimBLE-Arduino 2.3.9 server example](https://github.com/h2zero/NimBLE-Arduino/blob/2.3.9/examples/NimBLE_Server/NimBLE_Server.ino)
- [Bosch BNO055 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf)
- [Adafruit: BNO055 I2C limitations](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor?view=all)

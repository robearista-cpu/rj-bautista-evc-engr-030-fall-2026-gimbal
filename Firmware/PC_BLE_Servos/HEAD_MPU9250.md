# MPU-9250 Bluetooth head controller

The MPU-9250 measures head orientation. Its ESP32-C3 sends pan and tilt targets
over BLE directly to the gimbal's ESP32-C3 running `ServoReceiverBLE`.
Both boards can run from their own power supplies after programming.
USB status messages are dropped if the PC is not reading them, so leaving a
USB cable connected without Serial Monitor cannot stall head tracking.

## Head controller wiring

Disconnect power while wiring. Use the GPIO numbers printed on the ESP32-C3.

| MPU-9250 breakout | Head ESP32-C3 Super Mini |
| --- | --- |
| VCC / VDD | 3V3 |
| GND | GND |
| SDA | GPIO4 |
| SCL | GPIO5 |
| CS / NCS, if exposed | 3V3 |
| AD0 / ADO | GND |
| VDDIO, if exposed | 3V3 |
| FSYNC, if exposed | GND |
| INT, EDA, ECL | Unconnected |

Connect a momentary pushbutton between **GPIO3 and GND**. The switch on your
thumbstick can also serve as this button when wired to the head controller.
SDA and SCL need pull-ups to 3V3. If your breakout lacks them, use a 4.7 kΩ
resistor from each signal to 3V3.
[MPU-9250 wiring reference](https://learn.sparkfun.com/tutorials/mpu-9250-hookup-guide/all)

Secure the sensor to your head so it moves with you. The five-position
calibration identifies the sensor axes associated with turning and looking
up/down, including a rotated sensor mounting.

## Upload

1. Use this repository or extract the firmware ZIP from Releases. Keep every sketch's `.h` files in its folder.
2. Open `HeadMPU9250/HeadMPU9250.ino` and upload it to the **head controller**.
   Select **ESP32C3 Dev Module** and **USB CDC On Boot Enabled**.
   Install **MPU9250 by hideakitai 0.4.8** and **NimBLE-Arduino 2.3.9**.
3. The gimbal uses `ServoReceiverBLE/ServoReceiverBLE.ino`, with **pan on GPIO20**
   and **tilt on GPIO10**. This is the receiver from the corrected thumbstick
   package, extended to relay and acknowledge head settings from MATLAB.
   Its libraries are NimBLE-Arduino 2.3.9 and ESP32Servo 3.2.1.
   **Upload both November 30 sketches for slower motion and roll rejection.**
   The head sketch also accepts the receiver's finer pulse-width feedback.
4. Power the servos from their suitable external supply. Connect that supply's
   ground to the receiver's GND.
5. Power off another separate thumbstick host. Gimbal Desk can remain connected
   using its independent Bluetooth link.

## Calibrate and operate

Open the head controller's Serial Monitor at **115200 baud** for initial sensor
calibration. Send `c`, place the board flat with +Z upward, and keep it still.
After it finishes, send `m` and rotate through every orientation until the
completion message, about 25 seconds. Successful calibration is saved in the
head ESP32 and loaded at the next power-up. Recalibrate after changing the
sensor's mounting environment if the heading becomes inaccurate.
[MPU9250 library calibration](https://github.com/hideakitai/MPU9250#calibration)

Power both boards and wait for `IMU OK | BLE OK`. Allow about three seconds of
continuous readings for the orientation filter to settle. Face forward and
**press the GPIO3 button once**. Wherever you are looking at that instant
becomes the new forward direction. The gimbal moves to its saved pan and tilt
centers, then follows movement relative to that direction. Turn your head to
pan and look up/down to tilt. **Every press recenters and starts/resumes
tracking**, including after manual movement or released pulses. It no longer
toggles pause. Use the app's Hold button or serial `x` to pause instead.

The button is the external momentary switch between GPIO3 and GND, not the
board's BOOT or RESET button. Recenter requires fresh sensor data and a live
receiver connection. It preserves your saved axis mapping and travel limits.

The same operations are available from Serial Monitor on the head controller.

| Key | Action |
| --- | --- |
| `i` | Capture forward, center both targets, and start tracking |
| `x` | Pause and hold |
| `v` | Release servo pulses |
| `c` | Calibrate accelerometer and gyro while flat and still |
| `m` | Calibrate magnetometer while rotating the sensor |

Calibration pauses tracking and closes the control connection. Afterwards the
head reconnects, waits for readings, and lets you capture forward again.
Loss of fresh IMU data or receiver feedback pauses tracking. Press the button
after recovery to resume. The receiver holds its current PWM command when
valid control packets stop for 500 ms.

## Slower motion, restart behavior, and head roll (November 30)

Both axes default to **35 nominal degrees/second**, previously
approximately 100, and an acceleration limit of **80 degrees/second squared**.
The receiver sends intermediate pulse widths instead of jumping a whole degree
at a time. `MAX_SPEED` is the default and `ACCELERATION` is in `ServoReceiverBLE/ServoMotion.h`.
The December 1 receiver adds saved speed control from 5 to 100 degrees/second
through Gimbal Desk: Manual > Servo speed > Save speed. This newer receiver
works with the November 30 headset; no headset change is needed for speed control.
This applies to head tracking, manual jogs, and movement to saved centers.
Hold, release, stale commands, and hard travel boundaries stop the trajectory
immediately. A changed target can require braking before reversing direction.

After a receiver restart, servo pulses remain **off** until an explicit
recenter request or manual movement. A reconnect or settings query alone
cannot restart motion. The app will show released outputs. Press the headset's
GPIO3 button or **Recenter & track** when ready. Since there is no shaft-position
feedback, the first reattachment after power loss/release can still move toward
the receiver's assumed position; its initial physical speed cannot be guaranteed.

Head orientation is now converted into the selected mounting axes before pan
and tilt are calculated from the forward direction. Banking your head around
that forward direction does not command either gimbal axis, even while looking
off-center. A sensor's raw roll/X axis can still be selected for tilt when the
sensor is mounted sideways. Repeat the five-position calibration after updating
and keep the mounting fixed. The axis selection assumes the sensor is aligned
with the chosen head axes; an oblique mounting can still introduce cross-coupling.
The raw IMU plots continue to include all three sensor angles.

Slower requested movement is **not** a torque/current limit. A stalled or
mechanically obstructed servo can still draw substantial current. The battery's
mAh and C rating do not establish the converter's available 5 V output current.
With the camera, ESP32 and two servos sharing one converter, inspect its output
rating and wiring. A November 30 live tracking test captured `Brownout detector
was triggered` followed by receiver reset reason 9. The headset did not restart;
its Bluetooth link reconnected, while the receiver left pulses off. This confirms
a detected low-voltage reset for that event. It does not identify whether the
converter, USB supply, wiring, board regulator or servo load caused the voltage
drop. The receiver prints its reset reason on USB at startup; the ESP32 brownout
detector remains enabled. Pressing recenter repeatedly will not repair the supply.
If resets occur at the same angle even when moving slowly, check for mechanical
binding and reduce that endpoint rather than repeatedly driving into the stop.
Servo power should run directly from a suitable regulated supply, with shared
signal ground, rather than through the ESP32 board's power traces.
[Servo power and current](https://www.pololu.com/blog/16/electrical-characteristics-of-servos-and-introduction-to-the-servo-control-interface)
[ESP32-C3 brownout behavior](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/fatal-errors.html)

## Anti-jitter filtering

The headset smooths the mapped pan/tilt targets before rounding to whole degrees.
At rest it uses a 200 ms filter time constant and holds the last output until
the filtered target differs by 0.9 nominal servo degrees. This works at any
position, including near a rounding boundary. A one-degree correction must
remain outside that hold band for 100 ms; brief noise spikes are ignored.
Larger movements bypass this settling delay and use faster
smoothing (down to 35 ms). There is a small response delay for fine movements;
slow deliberate movement still accumulates and reaches the full saved travel.

The settings are `QUIET_TAU_MS`, `MOVING_TAU_MS`, `HOLD_DEGREES`, and
`FINE_SETTLE_MS` in
`HeadMPU9250/HeadTrackingFilter.h`. Keep `HOLD_DEGREES` between 0.5 and 1.0
(exclusive) so sustained one-degree changes and the exact endpoints remain
reachable. These are nominal command degrees; receiver travel scaling can
change their physical effect. Recenter resets the filter history. Raw IMU
plots remain unfiltered, and manual jog/endpoint controls bypass this filter.
This filtering remains active with the slower receiver trajectory. Upload both
current sketches together; the existing Gimbal Desk executable is compatible.

If a stationary gimbal still twitches, click **Hold**. The commanded angles
and pulse widths should then stay fixed. Visible movement with fixed commands
needs a power/mechanical/servo check; filtering cannot fix every source of
servo hunting. Slow heading drift is also different from rapid rounding jitter.

## Guided head-motion calibration and axis mapping

For the standalone Windows interface, double-click `GimbalDesk/GimbalDesk.exe`.
It includes the live 3D camera view, orientation/acceleration plots, axis
mapping, five-pose calibration, and manual servo/endpoint controls. No MATLAB,
Octave, Python installation, or bridge window is needed to run the executable.
Use **Demo mode** without the boards. For hardware, power both boards and
leave Receiver set to **Bluetooth**. Gimbal Desk connects directly to the
receiver while the headset maintains its own BLE connection. No USB data
cable or separate bridge is needed. **USB Auto** remains a wired backup.
The app only reads settings
on connection; press **Recenter & track** or the headset button to start motion.

In Gimbal Desk, the **Head setup** tab contains the wizard and axis mapping;
the **Manual** tab contains servo movement and travel limits. The following
instructions also describe the retained MATLAB/Octave viewer.

1. Upload both updated sketches. Connect the gimbal receiver to the PC over USB
   and close Arduino Serial Monitor for that receiver.
2. In MATLAB or the GNU Octave GUI, select the package's `octave` folder and run
   `gimbal_live('COM5')`, replacing COM5 with the receiver's actual port.
3. Select **Head calibration / axes** in the top-right menu. Wait for fresh
   head data and for the head settings to appear. Click
   **Calibrate head movement**. The gimbal holds its current position.
4. Follow the prompts in order, clicking **Capture pose** at each position.
   Look straight, look left, look right, look up, then look down. Use comfortable
   head-motion limits. Hold each pose still for the 0.6-second capture.
5. The completed calibration saves four separate head-motion limits to the
   head ESP32. With the default receiver travel, left maps to pan 180°, right
   to pan 0°, up to tilt 270°, and down to tilt −90°. Straight maps to 90° on
   both axes. If receiver travel is edited, these poses instead map to the
   saved maximum, minimum, and center for each servo. Intermediate movement is
   scaled independently in each direction and clamped at the servo limits.
6. Return to looking straight, then click **Zero + track** or press the GPIO3
   button to start. Repeat the wizard after changing how the sensor is mounted.

**Pan input** and **Tilt input** each offer yaw/Z, pitch/Y, and roll/X. The
**Reverse** checkboxes change the corresponding direction and swap its two
head limits. Edit the four positive/negative head-angle limits if desired,
then click **Apply axes and limits**. The head confirms and saves the settings
before the viewer reports success. Apply pauses tracking. Face forward and
use **Zero + track** afterwards.

The wizard normally detects axes and signs automatically. Clear
**Auto-detect axes in calibration** to use the selected pan/tilt axes during
the next wizard. It still learns direction and the four comfortable limits.
Use a clear motion of at least 5° in each direction. A moving or ambiguous
capture produces a retry prompt and preserves the previous saved mapping.

Closing the viewer during calibration sends a cancellation request. A
60-second gap between calibration steps also cancels it. Disconnects pause
tracking. The saved mapping remains available when the PC is disconnected.
Sensor calibration (`c` and `m`) and the five-position motion calibration
serve separate purposes. The motion wizard determines how head movement
maps to the gimbal's travel.

The 3D view is based on commanded servo angles. Actual shaft angle depends on
the servo and mechanical linkage. The thumbstick panel has been removed.

## Manual servo movement and adjustable endpoints

Select **Manual servos / travel limits** in the top-right menu. These controls
work through the gimbal receiver's USB connection even when the headset is off.

- Choose a 1°, 5°, or 10° jog step, then use **Pan − / +** or **Tilt − / +**.
  Each click moves the receiver target by that amount, clamped to its saved
  limits. The live values and 3D view follow receiver feedback.
- Edit the **Minimum**, **Center**, and **Maximum** values for each servo.
  Alternatively, select an endpoint below the fields and use its − / + buttons
  to adjust the field by the selected step. Click **Save travel limits** to
  apply and store the values on the receiver. Editing a field alone does not
  move a servo or change its active limit.
- To extend pan from 180° to 185°, select **Pan maximum**, choose a 5° step,
  click **+5**, then **Save travel limits**. Pan jog commands can now reach 185°.
- **Move both to saved center** moves to the two center values. Manual movement
  pauses head tracking and takes control from BLE. Face forward and click
  **Zero + track** to resume head tracking using the saved travel limits.

Use whole degrees with minimum < center < maximum. All values must remain
within −90° to 270°, the existing 500–2500 µs pulse envelope. The default pan
limits are 0°/90°/180° and tilt limits are −90°/90°/270°. Limits are retained
after restarting the receiver. Saving limits pauses head tracking and brings
an out-of-range axis back to the nearest new limit; otherwise it holds position.
Saving does not re-enable pulses that were released. A subsequent jog or center
command does re-enable them. Finish or cancel head calibration before jogging.

The head-calibration panel's positive/negative **head angles** control how far
you turn your head to reach each endpoint. The manual panel's **servo travel**
fields control the commanded servo endpoints themselves. Test small increments
and stop if the mechanism binds; the displayed angles are nominal commands.

## Viewer connection

The head controller sends orientation and acceleration to the receiver's
existing telemetry channel. Connect the receiver over USB, close Serial
Monitor, and run `gimbal_live('COM5')` from the included `octave` folder, using
the receiver's actual port. The head IMU figure opens when samples arrive.
The viewer's **Zero + track** button can also capture forward.

Gimbal Desk provides direct PC-to-receiver Bluetooth telemetry and controls.
The MATLAB/Octave viewer still uses the receiver's USB telemetry. The previous
`gimbal_live('ble')` bridge uses the separate thumbstick host telemetry service
and is not needed by Gimbal Desk.

Both updated sketches compile for ESP32-C3. Automated checks cover head
direction, full-travel mapping, calibration, saved settings, command retries,
and recenter acknowledgement. Gimbal Desk also has offline device/workflow
tests and a packaged-executable Demo test. On November 24, 2026, both verified
boards were flashed and live PC Bluetooth telemetry, settings, and reconnect
were tested with the headset connected. Saved travel limits and head mapping
were retained. This connection test did not command servo movement or press
the physical headset button.

The November 30 update compiled for both boards and passed six native C++ test
suites plus 17 desktop protocol/controller tests. Roll rejection was checked
at 1,080 poses across 24 mounting/sign combinations, and calibration was tested
with a sideways sensor and banked head poses. Speed, acceleration, reversal,
travel bounds, fine pulse feedback, hold and stalled-loop behavior were checked
offline. Both matching builds were subsequently uploaded and flash-verified on
November 30: headset COM3 and receiver COM5, identified by their USB serial/MAC
identities. Saved travel and head mapping were retained. Live IMU data and the
headset's Bluetooth link were verified; 161 receiver telemetry frames confirmed
both pulse outputs remained off after startup. No servo motion was commanded.
Actual shaft motion and current draw were not measured. A subsequent user-led
tracking test recorded a receiver brownout; see the power diagnosis above.
Runtime firmware was left unchanged after that diagnosis; automatic restart
after a power fault remains disabled.

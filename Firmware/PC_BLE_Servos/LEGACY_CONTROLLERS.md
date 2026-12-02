# ESP32-C3 gimbal

Use the [thumbstick wiring and viewer guide](THUMBSTICK.md) for the current
handheld controller. The live MATLAB/Octave view shows camera direction and
thumbstick movement together. For wireless viewing, upload the updated host,
run **Start Wireless Telemetry.cmd**, then run `gimbal_live('ble')` in the
included `octave` folder. For the offline simulation run `gimbal_live('demo')`.
The BNO085 setup below is available for later.

## Head-mounted BNO085 controller and live GNU Octave gimbal viewer

Upload **HeadBNO085** to the head-mounted ESP32-C3 Super Mini and **ServoReceiverBLE**
to the servo ESP32-C3 Super Mini. The head board steers the receiver over BLE.
For live figures, plug the **servo receiver** into the PC by USB. The head board
can run from its own power source. The Python PC controls provide an alternative
manual mode. Close their BLE connection when using the head controller.

**Normal pan is 0° to 180°. Normal tilt is −90° to 270°.** The PC tilt slider,
Set Both, Add Both, keyboard steps, and receiver USB controls use the wider tilt
limits directly. Pan retains its separate endpoint-test buttons.

## Head board and BNO085 wiring

Use a 3.3 V-compatible BNO085 breakout that supports **UART-RVC** with the
required crystal or external clock. Set the interface straps before applying
power. These labels match the Adafruit BNO085 breakout. Check the labels on
your breakout if its connector differs.

| BNO085 breakout | Head ESP32-C3 |
| --- | --- |
| VIN | 3.3 V, for a breakout rated for that input |
| GND | GND |
| SDA / UART TX | GPIO4, UART receive |
| P0 / PS0 | 3.3 V |
| P1 / PS1 | Low, via breakout default or GND |

Leave GPIO5 unconnected. The head firmware reads checksummed 115200-baud RVC
frames containing yaw, pitch, roll and XYZ acceleration. RVC yaw is relative
to sensor startup and can drift. Power-cycle the breakout after changing straps.
For operation away from the PC, an optional normally-open pushbutton between
head GPIO3 and GND toggles zero-and-track / hold. The input uses an internal pull-up.
[Adafruit breakout wiring](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/uart-rvc-for-arduino)
and [CEVA BNO08X datasheet, section 1.2.5](https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf).

Select **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled**, esp32 core 3.3.10,
and NimBLE-Arduino 2.3.9. Install ESP32Servo 3.2.1 for the receiver. Keep the
headers beside each .ino. The head sketch implements the small RVC packet decoder
and uses the ESP32 UART peripheral. Mount the sensor flat with its X axis pointing
forward and Z up. Power both boards and allow BLE to connect.

## GNU Octave live view

Open the **GNU Octave GUI**, change its current folder to the included
`octave` directory and run the following to preview the camera and thumbstick with synthetic motion:

    gimbal_live('demo')

Close the demo figures. Close Arduino Serial Monitor, look up the **receiver's**
USB COM port, then run this with the actual port:

    gimbal_live('COM5')

Live mode uses the Octave **instrument-control** package (installed on this PC).
The receiver emits G3 telemetry at about 20 Hz. The first figure draws a pan body,
tilt body, camera and lens as box meshes. The colored arrow follows the camera.
The gray arrow marks straight ahead in the gimbal base frame. X is forward, Y
is left, and Z is up. The second figure plots 12 seconds of head orientation in
degrees and accelerations in m/s² including gravity. Gaps indicate unavailable
IMU data. A stale USB stream is identified in both figures.

Face forward and press **Zero + track** in the first figure. The captured pose
becomes neutral and commands 90° pan and 90° tilt. Turn left/right to pan and nod
to tilt. **Hold** stops tracking at the current servo command. **Release pulses**
removes PWM from both servos. On the receiver's USB serial interface, i, x and v
perform those same actions. On the head USB interface, i re-zeros and tracks,
x holds and v releases. Closing the viewer ends monitoring; use Hold first if
you also want tracking to stop. With the viewer closed, the optional head button
can still start tracking. A receiver-side local override can be cleared with
receiver serial r or the viewer's Zero + track button.

The head controller uses the direction of the sensor's forward axis relative to
the captured pose. Roll about that axis alone leaves the camera direction unchanged.
Tracking starts with one nominal servo degree per degree of head movement.
`PAN_GAIN` and `TILT_GAIN` in HeadBNO085.ino control sensitivity and sign.
For example, a tilt gain of 2 maps a ±90° elevation change to the full −90° to
270° command interval around 90°. Check signs with a small movement on each axis.
A sensor gap of 150 ms or a receiver-status timeout disables tracking. Restore
the link or sensor and zero again. Receiver link-loss hold uses 500 ms.

The 3D pose uses the **ramped commands being sent to the servos**. Physical shaft
position and camera orientation require separate feedback. When pulses are released,
the moving mesh is hidden because the camera can move freely. To account for your
linkage, supply the measured neutral commands and signed physical degrees per command
degree as the third argument. The defaults are shown here:

    gimbal_live('COM5', Inf, [90 90 1 1])

The two neutral angles and two scale factors belong to pan and tilt, respectively.
Both figures continue to show receiver and IMU status during hold. If the IMU figure
stays blank, check the head BLE connection, UART TX/GPIO4 wire, mode straps and power.

## 1. Upload the receiver once over USB

1. Disconnect the NRF modules. Connect the servo ESP32-C3 to your PC by USB.
2. In Arduino IDE install **esp32 by Espressif Systems**, 3.x, through Boards
   Manager. Install **NimBLE-Arduino by h2zero 2.3.9** and **ESP32Servo 3.2.1**
   through Library Manager. These libraries are already present on this PC.
3. Select **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled**, and its USB port.
4. Open `ServoReceiverBLE/ServoReceiverBLE.ino` and upload. Keep `LinkConfig.h`
   in the same folder. Head tracking also requires the head board sketch above.
5. Serial Monitor at **115200** should say it is advertising **C3-Gimbal-RX**.
   You can close Serial Monitor afterward; it is not needed for PC BLE control.

The code targets NimBLE-Arduino 2.x; its 3.x releases change the callback API.
ESP32-C3 supports BLE, so Classic Bluetooth `BluetoothSerial` examples are not
appropriate for this board. This custom BLE service does not create a COM port.

## 2. Wire and power the servos

| Connection | Destination |
| --- | --- |
| Pan servo signal | ESP32 GPIO20 |
| Tilt servo signal | ESP32 GPIO10 |
| Both servo positive leads | External regulated supply rated for the servos, typically 5 V |
| Both servo grounds | External supply ground AND ESP32 GND |

Do not power servos from the ESP32 3.3 V pin. When USB powers the ESP32, connect
the external supply to the servos and common ground; do not tie its 5 V output
to USB 5 V without an appropriate power arrangement. Use known-good positional
servos. Start with horns/linkage disconnected while checking centering/travel.

The ESP32 starts at a nominal 90 degree command (1500 us). Normal sliders,
buttons, and combined Set/Add controls cover **pan 0–180°** (1000–2000 µs) and
**tilt −90–270°** (500–2500 µs), with a **100 nominal degree/second** maximum command ramp.
These degree labels are command-scale estimates, not measured shaft positions.
Actual physical travel depends on the servo's calibration and mechanical stops.

The receiver uses `writeMicroseconds()` and an allowed output envelope of
500-2500 us so the pan Test buttons can extend the pulse beyond the normal pan
endpoints. That envelope is a software limit, not a claim that every servo can
safely reach either end. It does not automatically sweep that envelope.

After upload, USB can remain as power, or the board can use a suitable separate
power source. Servo commands travel over Bluetooth rather than USB.

## 3. Open the PC controls

1. Turn on Bluetooth in Windows and power the ESP32. Keep it nearby for testing.
2. Double-click **Open Servo Control.cmd** in this folder.
3. Click **Connect to ESP32**. The program finds the custom gimbal BLE service
   automatically. Do not pair through Windows Settings and do not select a COM
   port. Use one gimbal receiver nearby for this initial setup.
4. Once it says **Connected**, use the buttons/sliders or these keyboard keys
   while the window is focused:

| Key | Action |
| --- | --- |
| Q / W | Pan target -5 / +5 degrees |
| A / S | Tilt target -5 / +5 degrees |
| C | Center both targets at 90 |
| X or Esc | Stop/hold the current receiver command |
| V | Release output pulses on both servos |

To change **both axes together**, enter whole numbers in the **Pan + tilt
together** fields, then click:

- **Set Both** to use exact targets, such as pan `100`, tilt `-45`.
  Pan accepts 0–180° and tilt accepts −90–270°.
- **Add Both** to add to the current targets, such as pan `+10`, tilt `-5`.
  Each resulting target is limited to its axis's normal range.

Both target values update together in the next command. The inputs do not move
anything until you click a button. Keyboard motion shortcuts are ignored while
editing these fields; Esc still holds. Controls enable after connection.

## Test beyond 180 degrees

Pan has separate endpoint-test buttons:

- **Test +5° above 180**: first click requests nominal **185°**, then **190°**,
  **195°**, etc. It starts beyond the endpoint even if the current target is 90.
- **Test −5° below 0**: first click requests nominal **−5°**, then **−10°**, etc.
- The tilt target stays in place. The target label shows the extended pan
  command and pulse width.

The existing pulse calibration is extrapolated rather than sending an invalid
angle to `Servo.write()`, which clamps angle commands at 180. For example:

| Nominal command | Requested pulse width |
| --- | --- |
| −5° | 972 us |
| 0° | 1000 us |
| 90° | 1500 us |
| 180° | 2000 us |
| 185° | 2028 us |
| 190° | 2056 us |

A 185 degree command does **not** prove 185 degrees of physical rotation. The
buttons extend the pulse by about 28 us per five nominal degrees. Measure the
shaft travel to determine the servo's real angle-to-pulse calibration.
Testing stops expanding at **−90° / 500 us** and **270° / 2500 us**. Those limits
are not mechanical safety guarantees and do not imply the servo has 360 degrees
of travel. More pulse width cannot overcome a physical stop, and a continuous
rotation servo interprets pulse width as speed/direction rather than position.

Test one axis at a time with linkage disconnected. Stop if it stalls, buzzes,
pushes against a stop, or heats up. **STOP/HOLD keeps sending its current pulse**
and can therefore keep a stalled servo pushing. Use **Release pulses (V)** to
detach both outputs; disconnect servo power if it keeps pushing. Released pulses
do not guarantee every servo model will become unpowered or free-moving.

Release remains latched through hold, disconnect, and reconnection. An explicit
motion action (arrow, slider, Set/Add, Center, or a Test button) starts pulses
again. With no shaft feedback, the program cannot know where a released servo
was moved by hand. The receiver shows zero pulse widths while released.

Connecting starts in HOLD and reads the receiver's current command before
enabling controls. Moving a slider or using an arrow/key enables target commands.
The STOP/HOLD button sends a disabled command; the receiver stops its ramp and
keeps PWM on to hold position. Disconnecting/closing sends a stop when possible.
If communication stops, the ESP32 also holds after **500 ms** without fresh valid
commands. It does not jump back to center.

The program sends a heartbeat roughly every 50 ms and displays returning status
roughly every 100 ms. Scheduling/Windows Bluetooth delays can vary; check actual
behavior on your hardware. "Receiver command" is its last PWM command, not
measured shaft position from an ordinary three-wire servo. The PC closes a BLE
session if advancing application status stops for two seconds. Click Connect to
retry after a lost connection; it starts in hold again.

For local USB debugging, the receiver still supports `q/w/a/s` in Serial Monitor.
Those select LOCAL OVERRIDE and take priority over PC commands. Send `r` in the
receiver Serial Monitor to hand control back to Bluetooth.
The receiver's `v` key releases pulses. A PC Release command also overrides local
control so it can stop the pulse outputs during a test.

## Python software

Python 3.13.12, Tk 8.6.15, and Bleak 3.0.2 were already installed on this PC when
this package was prepared. On another Windows PC with Python 3.10+ and Bluetooth
LE support, install the dependency with:

    python -m pip install -r requirements.txt

Then run the launcher or:

    python pc_servo_control.py

The program uses one background asyncio event loop for all Bluetooth operations
and leaves the window responsive during scans/connections. Windows Bluetooth
must be enabled. If the receiver is missing, confirm it has the correct firmware
and is not already connected to another controller. If needed, restart the
ESP32 and click Connect again.

Read-only discovery without sending servo commands:

    python pc_servo_control.py --scan-only

## First hardware test

1. Upload the receiver, open the PC window, and connect.
2. Test small moves on each axis and watch returning command values.
3. Select a new target, then turn off PC Bluetooth: verify the receiver stops
   its ramp and holds within 500 ms of its last valid command.
4. Re-enable PC Bluetooth and reconnect. Confirm it initially holds rather than
   moving to a stored PC target.
5. Confirm STOP/HOLD and closing/disconnecting the PC window stop the ramp.
6. Verify pan and tilt limits gradually, then try one pan +5 endpoint-test
   click. Watch physical travel, sound, and temperature.
   Verify Release pulses, and return to a known non-binding position before
   re-enabling motion.

Automated PC checks (protocol validation, safe connection startup/shutdown,
missing application status, keyboard controls, and angle limits):

    python -m unittest -v test_pc_servo_control.py

## Verification on November 8, 2026

- Final receiver compiled for `esp32:esp32:esp32c3:CDCOnBoot=cdc`, Espressif
  Arduino-ESP32 3.3.10, NimBLE-Arduino 2.3.9, ESP32Servo 3.2.1.
- The receiver with thumbstick telemetry uses 598,479 bytes flash and 24,036 bytes global RAM.
- The head firmware compiled for the same board and uses 607,661 bytes flash and
  23,740 bytes global RAM. A host check exercised the sketch's RVC decoder with
  CEVA's published packet, a damaged checksum, and recovery at the next good frame.
  Steering checks covered a rolled neutral pose, independent roll, yaw wrap,
  rear-facing pan saturation and pitch.
- GNU Octave 11.3.0 with Qt rendered both figures using synthetic telemetry. Checks
  covered split serial frames, mesh rotation, camera direction and both IMU plots.
  Physical head tracking, a live USB data stream and mechanical pointing accuracy
  still need a bench test.
- PC and head commands use 16 bytes. The thumbstick host adds four bytes for X/Y
  and button/centering flags. Receiver status uses 20 bytes and includes pulse
  widths. These packets fit the default BLE ATT payload. Protocol v2 uses separate
  UUIDs so old clients/receivers cannot silently mix packet layouts.
- All seven automated PC checks passed, including an emulated BLE session,
  constructing/exercising the Tk window, combined pan/tilt buttons, input
  validation, signed commands, independent pan and tilt ranges, pulse calibration,
  release latching, software limits, and shortcut handling while editing.
  Firmware static assertions check pulse calibration and packet lengths.
  These checks do not test a physical servo's usable travel.
- Earlier USB/Bluetooth checks found no available gimbal board/service. No
  firmware was uploaded for this update. Physical Bluetooth communication,
  shaft angles, extended travel, and mechanical endpoints remain untested.

## Sources

- [Espressif ESP32-C3 BLE support](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/ble/overview.html)
- [NimBLE-Arduino 2.3.9 server example](https://github.com/h2zero/NimBLE-Arduino/blob/2.3.9/examples/NimBLE_Server/NimBLE_Server.ino)
- [Bleak BLE client API](https://bleak.readthedocs.io/en/latest/api/client.html)
- [Bleak Windows threading guidance](https://bleak.readthedocs.io/en/latest/troubleshooting.html)
- [ESP32Servo angle clamping and microsecond output](https://github.com/madhephaestus/ESP32Servo/blob/master/src/ESP32Servo.cpp)

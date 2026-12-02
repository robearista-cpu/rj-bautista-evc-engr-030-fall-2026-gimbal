# Thumbstick host for the ESP32-C3 gimbal

Connect a standard two-axis analog thumbstick and its push switch to the host as shown below.

| Thumbstick pin | Host ESP32-C3 Super Mini |
| --- | --- |
| VCC / + | 3V3 |
| GND | GND |
| VRx / X | GPIO0 |
| VRy / Y | GPIO1 |
| SW / KEY | GPIO3 |

Follow the printed signal names on your module. Use 3.3 V for the stick supply
so its analog outputs stay within the C3 supply voltage. The switch connects
GPIO3 to ground when pressed and uses the host's internal pull-up.
[Espressif C3 ADC pin assignments](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/peripherals/adc/index.html)

**Upload and run**

1. Open `ThumbstickHost/ThumbstickHost.ino` on the **host** board. Select
   **ESP32C3 Dev Module** with **USB CDC On Boot enabled**. Install **NimBLE-Arduino
   by h2zero 2.3.9**. Keep the two .h files beside the sketch.
2. Upload the included **ServoReceiverBLE** sketch to the gimbal board (NimBLE-Arduino
   2.3.9 and ESP32Servo 3.2.1). If you already uploaded the version with live
   thumbstick X/Y telemetry, **only the thumbstick host needs another upload**
   to add wireless viewing.
   Servo signal pins are
   GPIO20 for pan and GPIO10 for tilt. Use a suitable external servo supply
   with its ground connected to receiver GND.
3. Let the stick rest in the middle while the host powers on or resets. It measures
   its center, finds the gimbal over BLE, and waits for a fresh reply and a
   centered stick. Disconnect the PC control app or another active controller
   first. The boards operate without a PC once programmed.
4. Push sideways to pan or vertically to tilt. Deflection sets speed. Let go to
   hold position. **Click the stick once to return both axes to 90°**. Centering
   takes priority until the receiver reports both commands at 90°. Return the
   stick to neutral before steering again.

Pan steers through 0–180° and tilt through −90–270°. Full deflection requests
60°/s pan and 90°/s tilt by default. These are nominal command angles.
`PAN_SPEED`, `TILT_SPEED`, `REVERSE_PAN`, `REVERSE_TILT` and `DEAD_ZONE`
are near the top of the host sketch. The initial dead zone is 10%. If the center
drifts, release the stick and reset the host to recalibrate.

At 115200 baud the host prints the calibrated center, stick deflection, motion
state and targets. If the receiver is in local USB override, send `r` in the
receiver's Serial Monitor to return control to BLE. Loss of valid commands
still triggers the receiver's 500 ms hold. On reconnect the host synchronizes
to the receiver and waits for neutral before steering.

## Live view in MATLAB or GNU Octave

In MATLAB or the GNU Octave GUI, open the included `octave` folder as your
current folder. Run `gimbal_live('demo')` for an offline preview. This works
with both boards powered off. Close the demo window before switching to live data.

**Live Bluetooth telemetry**

1. Upload the updated `ThumbstickHost.ino` once by USB. Power both boards from
   their usual supplies, with the stick centered during host startup.
2. Enable Bluetooth on the PC. Double-click **Start Wireless Telemetry.cmd** in
   the extracted package and leave its window open. The bridge looks for
   **C3-Gimbal-View** on the host and subscribes automatically. If Python
   reports that Bleak is missing, run `python -m pip install -r requirements.txt`
   from the package folder.
3. In the GNU Octave GUI, with the included `octave` folder selected, run
   `gimbal_live('ble')`. You can start the bridge or the viewer first. Move the
   stick and click it to see the direction, stick trail and centering indicator.
4. Close the figure and press Ctrl+C in the bridge window to finish. Keep
   both ESP32s powered while operating wirelessly.

The host uses one BLE connection for steering and a separate notification
service for the PC. It forwards the actual servo commands last reported by the
receiver and the host's current stick reading. Both readings are timestamped
on the host. The camera mesh hides when fresh gimbal feedback stops, and the
stick marker clears when the PC telemetry stream stops. The Bluetooth viewer
is read-only. Use the physical stick and its button to control the gimbal.

The bridge forwards readings to port 47625 on the PC's loopback address.
Octave uses the installed `instrument-control` package. MATLAB uses `udpport`
from Instrument Control Toolbox in this mode. If the bridge keeps searching,
check host power, the updated host sketch, the stick's startup calibration,
and Windows Bluetooth. If it finds the host but waits for gimbal feedback,
check receiver power and disconnect any PC app occupying the receiver.
[Bleak notification API](https://bleak.readthedocs.io/en/latest/api/client.html)
and [MATLAB udpport](https://www.mathworks.com/help/instrument/udpport.html).

**USB viewing**

Connect the **servo receiver** to the PC over USB and close Arduino Serial
Monitor. Run `gimbal_live('COM5')`, substituting the receiver's actual port.
MATLAB uses its built-in `serialport` interface. Octave uses the
`instrument-control` package and the Qt graphics toolkit. [MATLAB serial port documentation](https://www.mathworks.com/help/matlab/ref/serialport.html)

The red arrow on the 3D camera shows the estimated pointing direction from the
servo commands. Beside it, a dot shows the host's calibrated X/Y readings as
percentages of stick travel. The shaded square marks the 10% steering dead zone.
The dot can move inside it while the camera holds still. A short trail shows
the last 1.5 seconds of movement. Pressing the stick turns the dot orange;
the panel shows **Centering** while the host requests 90° on both axes.
Missing or stale readings clear the marker. In USB mode, Hold and Release act on the
receiver. Click Resume BLE and let the stick return to neutral to steer again.

The receiver publishes the existing `G3` pose line and a time-matched `J1`
stick line about 20 times per second. The stick line contains receiver time (ms),
freshness (0/1), signed X/Y percentages, and flags (1 for button down, 2 for
centering). The IMU window opens when valid head-sensor data arrives.

The head IMU firmware and its Octave viewer are saved in the previous
`PC_to_ESP32C3_Bluetooth_Servos.zip` package. To switch back later, upload
`HeadBNO085.ino` to the host. The same receiver serves both controllers.

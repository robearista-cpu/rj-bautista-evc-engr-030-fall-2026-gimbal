Gimbal Desk source and build

Runtime: Python 3.13, tkinter, NumPy, Matplotlib, pyserial, Bleak/WinRT.
Windows executable: ../GimbalDesk/GimbalDesk.exe
The executable bundles its runtime and needs no separate Python installation.

From this folder, using a Windows Python 3.13 environment:
  python -m pip install -r requirements.txt
  python -m unittest discover -s . -p "test_*.py" -v
  python GimbalDesk.py --demo
  python -m PyInstaller --noconfirm --distpath ../GimbalDesk --workpath ../.build/desktop-bundle GimbalDesk.spec

Packaged GUI smoke check (Demo only; never opens a serial port):
  ../GimbalDesk/GimbalDesk.exe --smoke-test C:/path/to/report.json
Read the report: ok must be true and frozen must be true. This exercises actual
Tk buttons, manual +5, saving an endpoint, the five-pose wizard, recentering,
tracking feedback, and release. Reports are distinct from hardware validation.

Architecture
- GimbalDesk.py: Tk interface, live 3D box meshes, angle/acceleration plots.
- geometry.py: separated solids, a raised tilt pivot, and shared face sorting.
- rendering.py: cached plot backgrounds, shared-face depth sorting, and display-only
  interpolation capped at 100 ms. Stale/released poses are hidden immediately.
- transport.py: serial worker, receiver identification, automatic reconnect.
- ble_transport.py: direct receiver Bluetooth on its own MTA/asyncio worker,
  chunked commands, notification reassembly, and automatic reconnect.
- protocol.py: strict G3/HC1/SC1 parsing, request matching, duplicate-safe retry.
- controller.py: device-confirmed settings, freshness gates, calibration state.
- demo.py: explicit offline receiver/headset simulator.
- test_desktop.py: protocol, mapping, workflow, disconnect and transport tests.
- test_geometry.py: full-travel clearance, plot bounds, and pivot checks.
- test_ble_transport.py: BLE framing, stale-command rejection, and shutdown.

Bluetooth is the default. The receiver advertises its original headset service
7af71001-c0de-4b10-a91b-7170616e7469 and exposes a separate PC service:
  Service: 7af71201-c0de-4b10-a91b-7170616e7469
  Notify:  7af71202-c0de-4b10-a91b-7170616e7469
  Write:   7af71203-c0de-4b10-a91b-7170616e7469
The PC uses newline-delimited G3/HC1/SC1/MC1 notifications and @S/@H/@M/i/x/v commands.
Writes use responses and <=20-byte chunks; notifications respect negotiated MTU.
The receiver sends PC telemetry at 10 Hz and prioritizes settings replies.
The display schedules up to 30 frames/second, fills gaps between pose samples,
and keeps numeric readouts and sensor plots on actual telemetry. It never sends
interpolated poses back to the receiver. No servo/IMU update rates are changed.
Graph x axes show the last 15 seconds relative to the newest sample (0).
Cached drawing is rebuilt after resize and 3D view changes; static labels/grid
and opaque legends are reused. Mesh topology/normals are precomputed.

Manual > Servo speed: 5-100 nominal degrees/second, default 35. Save speed
updates both axes and persists in the receiver's separate gimbal-motion namespace.
Acceleration remains 80 degrees/second squared. A lower limit decelerates gently.
Saving never enables pulses, recenters, or changes manual/head tracking ownership.
December 1 receiver firmware is required; the headset does not need updating.
Older receivers remain usable, with speed controls disabled after an unanswered
nonblocking capability query. Travel and head calibration settings are preserved.
Wire: @M,1,request,0 query; @M,2,request,speed save.
Reply: MC1,receiverMs,request,operation,result,savedSpeed (0 OK, 1 invalid, 2 save failed).

Reproducible display benchmark (10 Hz simulated telemetry, no hardware):
  python benchmark.py ../.build/performance-after.json
  ../GimbalDesk/GimbalDesk.exe --benchmark C:/path/to/performance.json
Reports include presented FPS, process CPU, draw time and a 10 ms UI heartbeat.
Use --profile on the source benchmark for diagnostics; profiling affects timings.
Only one PC and one headset own their respective channels. PC disconnection
does not reset headset state; an unfinished PC calibration requests cancellation.
The app enumerates all GATT services with use_cached_services=False to avoid
the old Windows ERROR_BAD_COMMAND service-filter problem. It opens no serial
port in Bluetooth mode. No separate bridge or pairing step is required.

USB backup: 115200 baud. Only G3 identifies the current receiver. The head-to-receiver
BLE protocol and calibration algorithms remain on the ESP32 boards. The app
does not implement magnetometer/accelerometer sensor calibration; those existing
head serial c/m operations remain documented in HEAD_MPU9250.md, as before.

The recenter update adds an explicit BLE control-request flag to BOTH firmware
copies of LinkConfig.h. The headset saves the quaternion at button press, waits
for a current receiver acknowledgement without local override, then resumes
relative tracking. The receiver clears manual ownership only on that explicit
request. Existing saved limits and calibration are preserved. Both boards were
flashed for the November 24, 2026 Bluetooth update. Live BLE telemetry, settings
replies, and reconnect were checked without issuing servo-motion commands.

Packaging references:
https://pyinstaller.org/en/stable/usage.html
https://matplotlib.org/stable/gallery/user_interfaces/embedding_in_tk_sgskip.html
https://bleak.readthedocs.io/en/latest/backends/windows.html
https://h2zero.github.io/NimBLE-Arduino/class_nim_b_l_e_characteristic.html

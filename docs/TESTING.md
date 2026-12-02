# Testing, debugging, and results

[Project README](../README.md) · [File guide](FILE_GUIDE.md) · [AI development](AI_DEVELOPMENT.md)

## Table of contents

- [Validation levels](#validation-levels)
- [Rendering comparison](#rendering-comparison)
- [Stationary command filtering](#stationary-command-filtering)
- [Speed setting and persistence](#speed-setting-and-persistence)
- [Brownout diagnosis](#brownout-diagnosis)
- [Run the desktop checks](#run-the-desktop-checks)
- [Run native firmware checks](#run-native-firmware-checks)
- [Hardware checks and remaining work](#hardware-checks-and-remaining-work)

## Validation levels

The project used sensor bring-up sketches, native C++ tests, desktop unit tests, a simulated GUI workflow, live USB/BLE settings checks, and student-observed physical operation. These establish different things. A Demo success is not a hardware test, and commanded position is not measured shaft position.

The December 1 desktop suite passed **32 tests**. The packaged application also completed its speed-save, manual-jog, endpoint-save, five-pose calibration, recenter, and release workflow in Demo mode. Reports are included in [evidence/desktop-source-test.json](evidence/desktop-source-test.json) and [evidence/desktop-exe-test.json](evidence/desktop-exe-test.json).

## Rendering comparison

Recorded on the development Windows computer, at a 1280×830 window size, for approximately eight seconds after warm-up. Demo telemetry was rate-limited to a nominal 10 Hz. The baseline was the earlier source version; the final run used the rebuilt executable. This was an application benchmark, not a controlled hardware-latency experiment.

| Metric | Before | After |
| --- | ---: | ---: |
| Presented frames/second | 7.09 | 21.46 |
| Process CPU, percent of one core | 94.50% | 21.25% |
| Full figure redraws during sample | 57 | 0 |
| Mean interval of a requested 10 ms UI heartbeat | 76.53 ms | 18.16 ms |
| 95th-percentile heartbeat interval | 128.21 ms | 24.29 ms |

Sources: [baseline report](evidence/performance-before-final.json), [final executable report](evidence/performance-after-exe.json). Operating-system scheduling, background load, window size, and drawing activity affect the result. The original baseline source itself is not recreated as a historical Git commit in this repository.

The optimized renderer reuses static axes/grid/legend pixels, precomputes mesh topology/normals, and avoids unchanged control updates. It targets up to 30 display frames/second; the received BLE telemetry rate remains about 10 Hz. The animation blends received poses for at most 100 ms and does not send interpolated values to the hardware.

## Stationary command filtering

In earlier approximately 20-second stationary-headset samples on November 24:

| Axis | Command changes before | Command changes after |
| --- | ---: | ---: |
| Pan | 215 | 4 |
| Tilt | 56 | 0 |

See [anti-jitter-test.json](evidence/anti-jitter-test.json). The changes involved low-pass filtering, 0.9 nominal-degree hysteresis, and a 100 ms dwell for fine one-degree corrections. These values describe command chatter in those samples. They are not an independent measurement of mechanical vibration, and the samples predate later mounting/roll changes.

## Speed setting and persistence

The December 1 receiver was compiled, uploaded, and flash-verified. A test saved 20°/s, restarted the receiver, read back 20°/s, rejected an invalid 4°/s request, and restored the original 35°/s default. Bluetooth query/save acknowledgements were checked separately. Twenty-one USB telemetry samples and four BLE samples confirmed released outputs during those checks. Existing travel limits were preserved.

See the [selected speed verification record](evidence/speed-update.json). Device MAC and computer-specific port identification were omitted from this public copy. The receiver implements 5–100 nominal degrees/second for both manual and head-tracking movement. No independent physical shaft-speed measurement was performed.

## Brownout diagnosis

The [recorded excerpt](evidence/brownout-log-excerpt.txt) contains:

```text
[29.307 s] RECEIVER: E BOD: Brownout detector was triggered
[30.443 s] RECEIVER: Receiver boot; reset reason 9. Servo pulses OFF until explicit recenter/manual move.
```

Headset timestamps continued across the event, and BLE subsequently reconnected. The result was a confirmed receiver low-voltage reset, rather than evidence that the headset's accelerometer itself had reset. Tracking was left disabled and the power path was investigated. No firmware change was made solely for that diagnosis.

The specific failing converter, battery, wire, regulator, or mechanical load was not identified by measurements. The student reported a shared battery/5 V converter arrangement and later compared small manual jogs with head tracking. Those motion patterns do not impose identical loads. The recommended next electrical test was independent suitable servo power with a common ground, and voltage/current observation under the intended movement.

See [dropout-diagnosis.json](evidence/dropout-diagnosis.json) and the [presentation reconstruction](images/brownout-debugging-log.png). The graphic labels its messages as reformatted and explicitly states that the power fault was not yet resolved.

## Run the desktop checks

From `Firmware/PC_BLE_Servos/desktop`, after installing `requirements.txt`:

```powershell
python -m unittest discover -s . -p "test_*.py" -v
New-Item -ItemType Directory -Force ../.build | Out-Null
python GimbalDesk.py --smoke-test ../.build/desktop-source-test.json
python benchmark.py ../.build/performance-after.json
```

The smoke test uses only Demo mode and should write `ok: true`. For a packaged build, run the same executable with `--smoke-test` and an absolute report path, wait for its window to close, then inspect the report. `frozen` should be `true`. `--benchmark` also forces Demo mode. A normal app launch without these flags can connect to hardware.

The unit suite includes mocked BLE behavior; it does not open a real Bluetooth receiver. The normal GUI checks cover manual motion, calibration, recentering, release, and speed-setting acknowledgement. Geometry/rendering checks cover mesh clearance, full-travel plot bounds, cached redraws, camera-view changes, and stale/released animation state.

## Run native firmware checks

The tests in `Firmware/PC_BLE_Servos/tests` use lightweight Arduino/Preferences substitutes. With a C++17 compiler available, an example from the repository root is:

```powershell
New-Item -ItemType Directory -Force Firmware/PC_BLE_Servos/.build | Out-Null
clang++ -std=c++17 -I Firmware/PC_BLE_Servos/tests/fakes Firmware/PC_BLE_Servos/tests/servo_motion_test.cpp -o Firmware/PC_BLE_Servos/.build/servo_motion_test.exe
& Firmware/PC_BLE_Servos/.build/servo_motion_test.exe
clang++ -std=c++17 -I Firmware/PC_BLE_Servos/tests/fakes Firmware/PC_BLE_Servos/tests/motion_settings_test.cpp -o Firmware/PC_BLE_Servos/.build/motion_settings_test.exe
& Firmware/PC_BLE_Servos/.build/motion_settings_test.exe
```

The other native test files cover travel mapping/persistence, the recenter handshake, orientation transforms, filtering, and independent BLE peer ownership. The motion suite exercises speed/acceleration limits, reversal, delayed-loop handling, bounds, and stopping. The settings suite checks persistence, invalid input, duplicate writes, and save-failure behavior. These host checks complement a real Arduino compile; they do not emulate the ESP32's power electronics.

## Hardware checks and remaining work

Verified observations include fresh IMU telemetry, receiver/headset communication, PC BLE reconnection, persisted calibration/travel settings, and the newer speed-setting replies. Physical behavior was observed by the student during development, including the reported small-jog-versus-head-tracking difference.

Not established: measured servo torque or shaft-angle accuracy, the exact power component causing brownouts, immunity to magnetic interference, or long-duration battery reliability. Further validation should measure supply behavior and physical movement under representative loads. Do not present the existing simulated results as measurements of those quantities.

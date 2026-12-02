# Complete file guide

[Project README](../README.md) · [AI development](AI_DEVELOPMENT.md) · [Testing](TESTING.md)

Every file in the initial source publication is listed below. Generated release archives, executables, dependency caches, and Git internals are excluded. Folder paths are retained to keep sketch headers and viewer imports together.

## Table of contents

- [Repository root](#group-1)
- [docs](#group-2)
- [docs/evidence](#group-3)
- [docs/images](#group-4)
- [Firmware/BLE_BNO055/ControllerBLE](#group-5)
- [Firmware/BLE_BNO055](#group-6)
- [Firmware/BLE_BNO055/ServoReceiverBLE](#group-7)
- [Firmware/BNO085_SPI_Test](#group-8)
- [Firmware/MPU9250_I2C_Test](#group-9)
- [Firmware/NRF24_BNO055/Controller](#group-10)
- [Firmware/NRF24_BNO055](#group-11)
- [Firmware/NRF24_BNO055/ServoReceiver](#group-12)
- [Firmware/PC_BLE_Servos](#group-13)
- [Firmware/PC_BLE_Servos/desktop](#group-14)
- [Firmware/PC_BLE_Servos/GimbalDesk](#group-15)
- [Firmware/PC_BLE_Servos/HeadBNO085](#group-16)
- [Firmware/PC_BLE_Servos/HeadMPU9250](#group-17)
- [Firmware/PC_BLE_Servos/octave](#group-18)
- [Firmware/PC_BLE_Servos/ServoReceiverBLE](#group-19)
- [Firmware/PC_BLE_Servos/tests](#group-20)
- [Firmware/PC_BLE_Servos/tests/fakes](#group-21)
- [Firmware/PC_BLE_Servos/ThumbstickHost](#group-22)

<a id="group-1"></a>
## Repository root

| File | Purpose |
| --- | --- |
| [.gitattributes](../.gitattributes) | Normalizes source text line endings while preserving binary images. |
| [.gitignore](../.gitignore) | Excludes generated binaries, archives, local environments, caches, and private configuration. |
| [README.md](../README.md) | Main project overview, table of contents, setup, results, and AI attribution. |

<a id="group-2"></a>
## docs

| File | Purpose |
| --- | --- |
| [AI_DEVELOPMENT.md](../docs/AI_DEVELOPMENT.md) | Vibecoding disclosure, roles, workflow, example revisions, and lessons. |
| [FILE_GUIDE.md](../docs/FILE_GUIDE.md) | This complete per-file index and navigation guide. |
| [TESTING.md](../docs/TESTING.md) | Measured results, conditions, reproduction commands, and unresolved issues. |

<a id="group-3"></a>
## docs/evidence

| File | Purpose |
| --- | --- |
| [anti-jitter-test.json](../docs/evidence/anti-jitter-test.json) | Earlier stationary-command comparison and filter parameters, not measured shaft motion. |
| [brownout-log-excerpt.txt](../docs/evidence/brownout-log-excerpt.txt) | Selected verbatim headset/receiver messages with reformatted elapsed times/source labels. |
| [desktop-exe-test.json](../docs/evidence/desktop-exe-test.json) | Recorded packaged GUI smoke-test results in Demo mode. |
| [desktop-source-test.json](../docs/evidence/desktop-source-test.json) | Recorded source GUI smoke-test results in Demo mode. |
| [dropout-diagnosis.json](../docs/evidence/dropout-diagnosis.json) | Recorded brownout diagnosis and explicit unresolved-component limitations. |
| [performance-after-exe.json](../docs/evidence/performance-after-exe.json) | Recorded optimized executable simulated rendering/CPU/heartbeat benchmark. |
| [performance-before-final.json](../docs/evidence/performance-before-final.json) | Recorded baseline simulated rendering/CPU/heartbeat benchmark. |
| [speed-update.json](../docs/evidence/speed-update.json) | Selected December 1 firmware/speed persistence and communication verification; machine identifiers omitted. |

<a id="group-4"></a>
## docs/images

| File | Purpose |
| --- | --- |
| [brownout-debugging-log-prompt.txt](../docs/images/brownout-debugging-log-prompt.txt) | Generation prompt and provenance for the presentation graphic. |
| [brownout-debugging-log.png](../docs/images/brownout-debugging-log.png) | AI-generated presentation graphic reconstructing actual messages and diagnostic follow-up. |

<a id="group-5"></a>
## Firmware/BLE_BNO055/ControllerBLE

| File | Purpose |
| --- | --- |
| [Bno055Checked.h](../Firmware/BLE_BNO055/ControllerBLE/Bno055Checked.h) | Checked BNO055 sensor access for the associated earlier firmware variant. |
| [ControllerBLE.ino](../Firmware/BLE_BNO055/ControllerBLE/ControllerBLE.ino) | Earlier BNO055 head/controller sketch using BLE. |
| [ControllerBleTransport.h](../Firmware/BLE_BNO055/ControllerBLE/ControllerBleTransport.h) | Controller-side BLE discovery, connection, command/status handling, and associated configuration traffic for this firmware variant. |
| [LinkConfig.h](../Firmware/BLE_BNO055/ControllerBLE/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |

<a id="group-6"></a>
## Firmware/BLE_BNO055

| File | Purpose |
| --- | --- |
| [README.md](../Firmware/BLE_BNO055/README.md) | Overview/setup guide for this folder and its hardware/software variant. |

<a id="group-7"></a>
## Firmware/BLE_BNO055/ServoReceiverBLE

| File | Purpose |
| --- | --- |
| [LinkConfig.h](../Firmware/BLE_BNO055/ServoReceiverBLE/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |
| [ServoReceiverBLE.ino](../Firmware/BLE_BNO055/ServoReceiverBLE/ServoReceiverBLE.ino) | BLE receiver sketch; the current PC_BLE_Servos version includes separate PC/headset ownership, USB commands, telemetry, and output control. |

<a id="group-8"></a>
## Firmware/BNO085_SPI_Test

| File | Purpose |
| --- | --- |
| [BNO085_SPI_Test.ino](../Firmware/BNO085_SPI_Test/BNO085_SPI_Test.ino) | Standalone BNO085 SPI bring-up/diagnostic sketch. |

<a id="group-9"></a>
## Firmware/MPU9250_I2C_Test

| File | Purpose |
| --- | --- |
| [MPU9250_I2C_Test.ino](../Firmware/MPU9250_I2C_Test/MPU9250_I2C_Test.ino) | Standalone MPU-9250 I2C detection and sensor bring-up sketch. |

<a id="group-10"></a>
## Firmware/NRF24_BNO055/Controller

| File | Purpose |
| --- | --- |
| [Bno055Checked.h](../Firmware/NRF24_BNO055/Controller/Bno055Checked.h) | Checked BNO055 sensor access for the associated earlier firmware variant. |
| [Controller.ino](../Firmware/NRF24_BNO055/Controller/Controller.ino) | Earlier BNO055 head/controller sketch using NRF24 radio. |
| [LinkConfig.h](../Firmware/NRF24_BNO055/Controller/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |

<a id="group-11"></a>
## Firmware/NRF24_BNO055

| File | Purpose |
| --- | --- |
| [README.md](../Firmware/NRF24_BNO055/README.md) | Overview/setup guide for this folder and its hardware/software variant. |

<a id="group-12"></a>
## Firmware/NRF24_BNO055/ServoReceiver

| File | Purpose |
| --- | --- |
| [LinkConfig.h](../Firmware/NRF24_BNO055/ServoReceiver/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |
| [ServoReceiver.ino](../Firmware/NRF24_BNO055/ServoReceiver/ServoReceiver.ino) | Earlier NRF24 radio servo receiver. |

<a id="group-13"></a>
## Firmware/PC_BLE_Servos

| File | Purpose |
| --- | --- |
| [ble_telemetry.py](../Firmware/PC_BLE_Servos/ble_telemetry.py) | Earlier thumbstick BLE-to-local-UDP bridge for the MATLAB/Octave viewer. |
| [HEAD_MPU9250.md](../Firmware/PC_BLE_Servos/HEAD_MPU9250.md) | Detailed current headset wiring, upload, calibration, operation, and historical verification notes. |
| [LEGACY_CONTROLLERS.md](../Firmware/PC_BLE_Servos/LEGACY_CONTROLLERS.md) | Preserved earlier PC/BNO085/thumbstick guide; use the main README for the current system. |
| [Open Servo Control.cmd](../Firmware/PC_BLE_Servos/Open%20Servo%20Control.cmd) | Windows launcher for the earlier Python servo-control program. |
| [pc_servo_control.py](../Firmware/PC_BLE_Servos/pc_servo_control.py) | Earlier direct PC servo-control application using the shared controller channel; not the current Gimbal Desk PC channel. |
| [README.md](../Firmware/PC_BLE_Servos/README.md) | Overview/setup guide for this folder and its hardware/software variant. |
| [requirements.txt](../Firmware/PC_BLE_Servos/requirements.txt) | BLE dependency range for the earlier PC tools. |
| [Start Wireless Telemetry.cmd](../Firmware/PC_BLE_Servos/Start%20Wireless%20Telemetry.cmd) | Windows launcher for the legacy thumbstick telemetry bridge. |
| [test_pc_servo_control.py](../Firmware/PC_BLE_Servos/test_pc_servo_control.py) | Tests for the earlier PC servo-control application and packet behavior. |
| [THUMBSTICK.md](../Firmware/PC_BLE_Servos/THUMBSTICK.md) | Earlier thumbstick wiring, operation, telemetry, and viewer instructions. |

<a id="group-14"></a>
## Firmware/PC_BLE_Servos/desktop

| File | Purpose |
| --- | --- |
| [benchmark.py](../Firmware/PC_BLE_Servos/desktop/benchmark.py) | Repeatable Demo-only rendering and UI-heartbeat benchmark with optional profiling. |
| [ble_transport.py](../Firmware/PC_BLE_Servos/desktop/ble_transport.py) | Background Windows BLE PC connection, line reassembly, command chunking, and reconnect behavior. |
| [controller.py](../Firmware/PC_BLE_Servos/desktop/controller.py) | Device-confirmed settings/state, freshness gates, command transactions, and optional speed capability detection. |
| [demo.py](../Firmware/PC_BLE_Servos/desktop/demo.py) | Offline device simulator used by Demo mode and workflow tests. |
| [geometry.py](../Firmware/PC_BLE_Servos/desktop/geometry.py) | Separated gimbal solids, pan/tilt transforms, cached face topology/normals, and shaded mesh generation. |
| [GimbalDesk.py](../Firmware/PC_BLE_Servos/desktop/GimbalDesk.py) | Current Tk application: controls, live telemetry, calibration UI, plotting, demo/smoke/benchmark entry points. |
| [GimbalDesk.spec](../Firmware/PC_BLE_Servos/desktop/GimbalDesk.spec) | PyInstaller build recipe for the standalone Windows executable. |
| [package_release.py](../Firmware/PC_BLE_Servos/desktop/package_release.py) | Builds firmware/application ZIPs and notices after checking a fresh packaged smoke-test report; public copy supports bundled-license fallback. |
| [protocol.py](../Firmware/PC_BLE_Servos/desktop/protocol.py) | Strict ASCII telemetry/settings decoder, request/reply matching, retries, and camera rotation math. |
| [README.txt](../Firmware/PC_BLE_Servos/desktop/README.txt) | Desktop architecture, protocol, dependency, build, benchmark, and compatibility documentation. |
| [rendering.py](../Firmware/PC_BLE_Servos/desktop/rendering.py) | Cached plot backgrounds and bounded display-only pose interpolation; no hardware commands. |
| [requirements.txt](../Firmware/PC_BLE_Servos/desktop/requirements.txt) | Pinned runtime and packaging versions used for the current Windows app. |
| [test_ble_transport.py](../Firmware/PC_BLE_Servos/desktop/test_ble_transport.py) | Mocked asynchronous BLE framing, shutdown, stale-command, and notification tests. |
| [test_desktop.py](../Firmware/PC_BLE_Servos/desktop/test_desktop.py) | Protocol, device workflow, settings, calibration, connection, recenter, and speed-control tests. |
| [test_geometry.py](../Firmware/PC_BLE_Servos/desktop/test_geometry.py) | Clearance, pivot behavior, plot bounds, and face/color validity tests. |
| [test_rendering.py](../Firmware/PC_BLE_Servos/desktop/test_rendering.py) | Interpolation reset/bounds and cached-versus-full image comparison through pose/view/size changes. |
| [transport.py](../Firmware/PC_BLE_Servos/desktop/transport.py) | Background USB serial worker with receiver identification and reconnect behavior. |

<a id="group-15"></a>
## Firmware/PC_BLE_Servos/GimbalDesk

| File | Purpose |
| --- | --- |
| [START HERE.txt](../Firmware/PC_BLE_Servos/GimbalDesk/START%20HERE.txt) | Packaged Windows app instructions, feature notes, and recorded validation limitations. |
| [THIRD_PARTY_NOTICES.txt](../Firmware/PC_BLE_Servos/GimbalDesk/THIRD_PARTY_NOTICES.txt) | License notices for dependencies included in the published Windows build. |

<a id="group-16"></a>
## Firmware/PC_BLE_Servos/HeadBNO085

| File | Purpose |
| --- | --- |
| [ControllerBleTransport.h](../Firmware/PC_BLE_Servos/HeadBNO085/ControllerBleTransport.h) | Controller-side BLE discovery, connection, command/status handling, and associated configuration traffic for this firmware variant. |
| [HeadBNO085.ino](../Firmware/PC_BLE_Servos/HeadBNO085/HeadBNO085.ino) | Earlier BNO085 UART-RVC head controller, retained for development history. |
| [LinkConfig.h](../Firmware/PC_BLE_Servos/HeadBNO085/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |

<a id="group-17"></a>
## Firmware/PC_BLE_Servos/HeadMPU9250

| File | Purpose |
| --- | --- |
| [ControllerBleTransport.h](../Firmware/PC_BLE_Servos/HeadMPU9250/ControllerBleTransport.h) | Controller-side BLE discovery, connection, command/status handling, and associated configuration traffic for this firmware variant. |
| [HeadConfig.h](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadConfig.h) | Head configuration messages, operations, envelope validation, and mapping constraints. |
| [HeadImu.h](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadImu.h) | Checked I2C access, sensor identity/setup, and saved accelerometer/gyro/magnetometer calibration. |
| [HeadMapping.h](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadMapping.h) | Axis selection, asymmetric head-to-travel scaling, pose capture, and mapping estimation. |
| [HeadMPU9250.ino](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadMPU9250.ino) | Current headset entry point: sensor reads, timed control/telemetry, button handling, and tracking state. |
| [HeadPose.h](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadPose.h) | Quaternion-relative orientation and mounting-aware pan/tilt pointing calculations. |
| [HeadSetup.h](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadSetup.h) | Five-position calibration state machine, replies, and persistent head mapping. |
| [HeadTrackingFilter.h](../Firmware/PC_BLE_Servos/HeadMPU9250/HeadTrackingFilter.h) | Adaptive smoothing, hysteresis, and fine-change dwell to suppress command chatter. |
| [LinkConfig.h](../Firmware/PC_BLE_Servos/HeadMPU9250/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |
| [RecenterRequest.h](../Firmware/PC_BLE_Servos/HeadMPU9250/RecenterRequest.h) | Tracks the captured reference and explicit receiver acknowledgement for recentering. |

<a id="group-18"></a>
## Firmware/PC_BLE_Servos/octave

| File | Purpose |
| --- | --- |
| [gimbal_frames.m](../Firmware/PC_BLE_Servos/octave/gimbal_frames.m) | Parses and maintains earlier viewer telemetry/state. |
| [gimbal_head_controls.m](../Firmware/PC_BLE_Servos/octave/gimbal_head_controls.m) | Earlier viewer head mapping, five-pose calibration, and recenter controls. |
| [gimbal_live.m](../Firmware/PC_BLE_Servos/octave/gimbal_live.m) | Earlier MATLAB/Octave live 3D and sensor viewer with Demo, USB, and legacy thumbstick-BLE modes. |
| [gimbal_pose.m](../Firmware/PC_BLE_Servos/octave/gimbal_pose.m) | Computes gimbal/camera geometry transforms for the .m viewer. |
| [gimbal_servo_controls.m](../Firmware/PC_BLE_Servos/octave/gimbal_servo_controls.m) | Earlier viewer manual motion and travel-limit controls. |

<a id="group-19"></a>
## Firmware/PC_BLE_Servos/ServoReceiverBLE

| File | Purpose |
| --- | --- |
| [BlePeers.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/BlePeers.h) | Tracks separate headset and PC connection ownership and epochs. |
| [HeadConfig.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/HeadConfig.h) | Head configuration messages, operations, envelope validation, and mapping constraints. |
| [LinkConfig.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |
| [MotionSettings.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/MotionSettings.h) | Parses speed queries/saves, validates the 5–100 range, and persists the receiver speed. |
| [PcBleChannel.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/PcBleChannel.h) | Independent PC BLE service, queued newline commands, priority replies, and fragmented notifications. |
| [ServoMotion.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/ServoMotion.h) | Acceleration-limited position trajectory with a configurable speed cap and fine pulse-width output. |
| [ServoReceiverBLE.ino](../Firmware/PC_BLE_Servos/ServoReceiverBLE/ServoReceiverBLE.ino) | BLE receiver sketch; the current PC_BLE_Servos version includes separate PC/headset ownership, USB commands, telemetry, and output control. |
| [ServoTravel.h](../Firmware/PC_BLE_Servos/ServoReceiverBLE/ServoTravel.h) | Travel mapping, endpoint validation, manual requests, duplicate-safe jog handling, and saved limits. |

<a id="group-20"></a>
## Firmware/PC_BLE_Servos/tests

| File | Purpose |
| --- | --- |
| [ble_peers_test.cpp](../Firmware/PC_BLE_Servos/tests/ble_peers_test.cpp) | Native tests of independent PC/headset ownership and disconnect epochs. |
| [head_pose_test.cpp](../Firmware/PC_BLE_Servos/tests/head_pose_test.cpp) | Native relative orientation, mounting-frame, calibration, and roll-rejection checks. |
| [head_tracking_filter_test.cpp](../Firmware/PC_BLE_Servos/tests/head_tracking_filter_test.cpp) | Native stationary-noise, hysteresis, dwell, slow/large movement, stale-input, and rollover checks. |
| [motion_settings_test.cpp](../Firmware/PC_BLE_Servos/tests/motion_settings_test.cpp) | Native speed-validation, persistence, retry, and failed-save checks. |
| [recenter_test.cpp](../Firmware/PC_BLE_Servos/tests/recenter_test.cpp) | Native recenter request/acknowledgement and timeout checks. |
| [servo_motion_test.cpp](../Firmware/PC_BLE_Servos/tests/servo_motion_test.cpp) | Native checks for speed/acceleration bounds, reversal, endpoints, hold, delayed loops, and configurable speed. |
| [servo_travel_test.cpp](../Firmware/PC_BLE_Servos/tests/servo_travel_test.cpp) | Native travel mapping, manual command, deduplication, persistence, and invalid-limit tests. |
| [test_head_viewer.m](../Firmware/PC_BLE_Servos/tests/test_head_viewer.m) | MATLAB/Octave checks for head configuration and viewer control behavior. |
| [test_servo_viewer.m](../Firmware/PC_BLE_Servos/tests/test_servo_viewer.m) | MATLAB/Octave checks for servo travel and viewer controls. |

<a id="group-21"></a>
## Firmware/PC_BLE_Servos/tests/fakes

| File | Purpose |
| --- | --- |
| [Arduino.h](../Firmware/PC_BLE_Servos/tests/fakes/Arduino.h) | Minimal Arduino substitute for native host-side logic tests; not hardware firmware. |
| [Preferences.h](../Firmware/PC_BLE_Servos/tests/fakes/Preferences.h) | In-memory Preferences substitute with write-failure injection for host-side tests. |

<a id="group-22"></a>
## Firmware/PC_BLE_Servos/ThumbstickHost

| File | Purpose |
| --- | --- |
| [ControllerBleTransport.h](../Firmware/PC_BLE_Servos/ThumbstickHost/ControllerBleTransport.h) | Controller-side BLE discovery, connection, command/status handling, and associated configuration traffic for this firmware variant. |
| [LinkConfig.h](../Firmware/PC_BLE_Servos/ThumbstickHost/LinkConfig.h) | This variant’s packet structures, UUID/radio settings, constants, validation, and timeout definitions; keep with its sketch. |
| [ThumbstickHost.ino](../Firmware/PC_BLE_Servos/ThumbstickHost/ThumbstickHost.ino) | Earlier analog thumbstick controller with button and BLE commands. |
| [ViewerTelemetry.h](../Firmware/PC_BLE_Servos/ThumbstickHost/ViewerTelemetry.h) | Earlier thumbstick host telemetry service for the PC-to-Octave bridge. |

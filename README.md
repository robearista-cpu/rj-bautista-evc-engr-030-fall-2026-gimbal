# Gimbal Desk — RJ Bautista EVC ENGR-030 Fall 2026

A head-controlled, two-axis camera gimbal built with two **ESP32-C3 Super Mini** boards, an **MPU-9250 IMU**, Bluetooth Low Energy, and a standalone Windows viewer. This repository documents a **vibecoded, AI-assisted engineering project**: ChatGPT/Codex generated and revised the software, while RJ Bautista supplied the requirements, hardware setup, physical observations, and testing feedback.

**Current software snapshot: December 1, 2026.** Start with the MPU-9250 firmware and Gimbal Desk. Earlier NRF24, BNO055, BNO085, and thumbstick experiments are included and clearly identified as earlier versions.

[Download the Windows app](https://github.com/robearista-cpu/rj-bautista-evc-engr-030-fall-2026-gimbal/releases/latest) · [Complete file guide](docs/FILE_GUIDE.md) · [Testing and results](docs/TESTING.md) · [Vibecoding account](docs/AI_DEVELOPMENT.md)

## Table of contents

1. [What it does](#what-it-does)
2. [System architecture](#system-architecture)
3. [Hardware and wiring](#hardware-and-wiring)
4. [Run the Windows application](#run-the-windows-application)
5. [Build and upload the firmware](#build-and-upload-the-firmware)
6. [Calibrate and operate](#calibrate-and-operate)
7. [Run or build the desktop source](#run-or-build-the-desktop-source)
8. [MATLAB and GNU Octave viewer](#matlab-and-gnu-octave-viewer)
9. [Repository and file guide](#repository-and-file-guide)
10. [Testing and measured results](#testing-and-measured-results)
11. [How this was vibecoded](#how-this-was-vibecoded)
12. [Known limitations](#known-limitations)
13. [Project evolution](#project-evolution)
14. [Credits and third-party software](#credits-and-third-party-software)

## What it does

- Turns head motion into camera pan and tilt commands over BLE.
- Uses a headset button to capture a new forward direction and resume tracking.
- Learns axis mapping and comfortable motion limits from five calibration poses.
- Filters small fluctuations and separates head roll from the two steering axes.
- Provides manual jogs, configurable endpoints, and **5–100 nominal degrees/second** speed control for both servos. Default speed is **35°/s**, with **80°/s²** acceleration limiting.
- Stores head calibration on the headset and servo travel/speed on the receiver.
- Displays a 3D gimbal and live orientation/acceleration plots in Gimbal Desk.
- Supports a separate PC BLE connection, USB telemetry/control, and an offline demo.

The 3D model shows **commanded position**, not measured servo shaft position. Software angle units do not guarantee the physical travel of an unknown servo.

## System architecture

```mermaid
flowchart LR
    IMU[MPU-9250] -->|I2C| HEAD[Headset ESP32-C3]
    BUTTON[Recenter button] --> HEAD
    HEAD -->|BLE targets and IMU data| RX[Gimbal ESP32-C3]
    RX -->|Status feedback| HEAD
    RX -->|PWM| PAN[Pan servo]
    RX -->|PWM| TILT[Tilt servo]
    PC[Gimbal Desk on Windows] <-->|Separate BLE link or USB| RX
```

The headset reads and validates sensor data, computes orientation relative to the captured forward direction, maps it to the calibrated pan/tilt range, and filters small changes. The receiver accepts fresh commands, applies saved travel limits, limits speed and acceleration, and generates 50 Hz servo pulses. Queues keep BLE callbacks separate from servo updates.

Timed loops, connection/session checks, packet sequence numbers, and tracking/hold/released states prevent stale packets from continuing movement. The PC has its own communication worker, so Bluetooth and serial operations do not run on the GUI thread. Cached plotting and precomputed mesh geometry reduce redraw cost.

## Hardware and wiring

Current hardware: two ESP32-C3 Super Mini boards, an MPU-9250 breakout, two positional servos, a momentary button, and a suitable servo power supply. The hardware model and rating of each servo and converter must be checked for the actual build.

| Connection | Pin / destination |
| --- | --- |
| MPU-9250 SDA | Headset GPIO4 |
| MPU-9250 SCL | Headset GPIO5 |
| MPU-9250 VCC / VDD | Headset 3V3, for a compatible breakout |
| MPU-9250 GND | Headset GND |
| MPU-9250 CS, if exposed | 3V3 for I2C operation |
| MPU-9250 AD0, if exposed | GND |
| Recenter button | Headset GPIO3 to GND |
| Pan servo signal | Receiver GPIO20 |
| Tilt servo signal | Receiver GPIO10 |
| Servo positive supply | Suitable external regulated supply |
| Servo ground | Supply ground and receiver GND |

See the [full MPU-9250 wiring guide](Firmware/PC_BLE_Servos/HEAD_MPU9250.md) for additional breakout pins and calibration. The external recenter switch is **not** the board's BOOT or RESET button.

**Power limitation observed during this project:** receiver brownouts occurred under servo load. Do not use the ESP32's 3V3 output to power servos. When powering the receiver from PC USB and the servos from an independent supply, share grounds but keep independent positive supply rails separate unless the power circuit provides appropriate isolation. Slower commands do not create a motor-current limit or repair an inadequate supply.

## Run the Windows application

1. Download `GimbalDesk_Package.zip` from [Releases](https://github.com/robearista-cpu/rj-bautista-evc-engr-030-fall-2026-gimbal/releases/latest) and extract it.
2. Open `GimbalDesk/GimbalDesk.exe`. It bundles its runtime; MATLAB, Octave, and a separate Python installation are not needed.
3. To inspect the interface without boards, choose **Demo mode**. It uses simulated data and sends no hardware commands.
4. For hardware, power both boards and leave **Receiver → Bluetooth** selected. Alternatively select **USB Auto** or the receiver's actual COM port.
5. Use one Gimbal Desk instance at a time. Close other programs holding the same USB port or PC BLE channel.

The headset connects directly to the receiver; the PC is not required for ongoing head tracking. Closing the app does not stop independent tracking. Use **Hold** or **Release pulses** when that is the intended action.

## Build and upload the firmware

Use Arduino IDE or Arduino CLI. Keep **all headers beside each sketch**.

| Component | Version used for the recorded build |
| --- | --- |
| Espressif Arduino ESP32 board core | 3.3.10 |
| Board | ESP32C3 Dev Module |
| USB CDC On Boot | Enabled |
| NimBLE-Arduino | 2.3.9 |
| MPU9250 by hideakitai | 0.4.8 |
| ESP32Servo | 3.2.1 |

- Headset: [HeadMPU9250.ino](Firmware/PC_BLE_Servos/HeadMPU9250/HeadMPU9250.ino).
- Receiver: [ServoReceiverBLE.ino](Firmware/PC_BLE_Servos/ServoReceiverBLE/ServoReceiverBLE.ino).

Arduino CLI example from the repository root, after installing the dependencies:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc Firmware/PC_BLE_Servos/HeadMPU9250
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc Firmware/PC_BLE_Servos/ServoReceiverBLE
```

Use `arduino-cli board list` or Arduino IDE to identify each physical board before uploading. COM numbers vary between computers. A new build needs both sketches; a headset already running the November 30 version does not need another update solely for the December 1 speed feature.

The receiver starts with servo pulses **off**. A settings query or reconnection alone does not enable them. Explicit recentering or a manual movement command is required.

## Calibrate and operate

1. Complete sensor calibration as described in the [headset guide](Firmware/PC_BLE_Servos/HEAD_MPU9250.md). Sensor calibration and the five-position movement calibration are separate operations.
2. In **Head setup**, select **Calibrate head movement** and capture straight, left, right, up, and down. Hold each pose still during capture.
3. The captured head poses define full-travel limits; motion is not necessarily one head degree to one servo-command degree.
4. Face the intended forward direction and press the headset button or **Recenter & track**.
5. In **Manual**, jog either axis, edit and save travel limits, or enter a speed and choose **Save speed**.

Manual movement pauses head tracking. Recenter to resume. **Hold** stops the commanded trajectory; **Release pulses** disables servo control pulses. After a restart or loss of fresh sensor/link data, tracking requires an explicit restart/recenter.

Factory software travel defaults are pan `0 / 90 / 180` and tilt `−90 / 90 / 270` for minimum/center/maximum. Saved user settings override these defaults. Determine physical endpoints carefully for the actual mechanism.

## Run or build the desktop source

The recorded Windows build used Python 3.13. Tkinter is included with the standard python.org Windows installation. Dependency versions are pinned in [requirements.txt](Firmware/PC_BLE_Servos/desktop/requirements.txt).

```powershell
cd Firmware/PC_BLE_Servos/desktop
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python GimbalDesk.py --demo
```

Run `python GimbalDesk.py` for normal hardware connection. To build the standalone executable:

```powershell
python -m PyInstaller --noconfirm --distpath ../GimbalDesk --workpath ../.build/desktop-bundle GimbalDesk.spec
```

See [desktop build documentation](Firmware/PC_BLE_Servos/desktop/README.txt) and [testing instructions](docs/TESTING.md) for smoke checks and benchmarks. The release includes the prebuilt Windows executable; generated binaries and build caches are not stored in Git history.

## MATLAB and GNU Octave viewer

The earlier `.m` viewer is retained in [octave/](Firmware/PC_BLE_Servos/octave). From that folder, `gimbal_live('demo')` runs a simulation; `gimbal_live('COM5')` uses a receiver USB port, replacing `COM5` with the actual port. GNU Octave requires its Qt GUI and the `instrument-control` package for hardware connections. MATLAB serial/UDP operation depends on its available instrument-control functionality.

**Legacy distinction:** `gimbal_live('ble')` and `ble_telemetry.py` use the earlier thumbstick host's telemetry service. They are not the current direct receiver-to-PC BLE path. For direct PC Bluetooth with the MPU-9250 system, use Gimbal Desk. The standalone app is the current viewer; older MATLAB/Octave controls do not expose every newer feature, including saved servo speed.

## Repository and file guide

The [complete file-by-file guide](docs/FILE_GUIDE.md) describes every published file and includes its own table of contents.

| Location | Purpose |
| --- | --- |
| [HeadMPU9250](Firmware/PC_BLE_Servos/HeadMPU9250) | Current head controller, IMU validation, orientation, filtering, mapping, calibration, and recenter handshake |
| [ServoReceiverBLE](Firmware/PC_BLE_Servos/ServoReceiverBLE) | Current servo receiver, travel/speed persistence, PC BLE service, and separate peer ownership |
| [desktop](Firmware/PC_BLE_Servos/desktop) | Current Windows app, geometry, renderer, protocols, transports, simulator, tests, and packaging |
| [octave](Firmware/PC_BLE_Servos/octave) | Earlier MATLAB/Octave visualization and controls |
| [tests](Firmware/PC_BLE_Servos/tests) | Native C++ firmware-logic tests, Arduino/Preferences fakes, and `.m` viewer tests |
| [ThumbstickHost](Firmware/PC_BLE_Servos/ThumbstickHost) | Earlier thumbstick controller and telemetry service |
| [HeadBNO085](Firmware/PC_BLE_Servos/HeadBNO085) | Earlier BNO085 UART-RVC head controller |
| [BLE_BNO055](Firmware/BLE_BNO055) | Earlier BNO055/BLE firmware pair |
| [NRF24_BNO055](Firmware/NRF24_BNO055) | Earlier NRF24 radio/BNO055 firmware pair |
| [BNO085_SPI_Test](Firmware/BNO085_SPI_Test), [MPU9250_I2C_Test](Firmware/MPU9250_I2C_Test) | Standalone sensor bring-up sketches |
| [docs](docs) | AI-development account, results, selected evidence, and presentation graphic |
| [Releases](https://github.com/robearista-cpu/rj-bautista-evc-engr-030-fall-2026-gimbal/releases) | Downloadable Windows app package and firmware ZIP |

This publication includes the gimbal software and earlier software experiments. CAD assemblies, unrelated workspace files, local credentials, dependency caches, duplicate extracted packages, and machine-specific build logs are excluded.

## Testing and measured results

| Check | Recorded result | What it establishes |
| --- | --- | --- |
| Windows display comparison | About **7.09 → 21.46 FPS** | Faster rendering in an 8-second, 1280×830 simulated benchmark; not a physical servo-rate measurement |
| Process CPU in that comparison | About **94.5% → 21.2% of one core** | Lower CPU cost under the recorded test conditions |
| Desktop test suite | **32 checks passed** on December 1 | Protocol, state transitions, transport mocks, geometry, rendering, and speed controls |
| Packaged GUI smoke check | Speed saving, jog, endpoints, five poses, recenter, and release passed | Actual executable controls worked in Demo mode |
| Receiver speed setting | Save/query over USB and BLE; value survived restart | Persistence and transport behavior, with servo pulses off during the checks |
| Earlier stationary telemetry, November 24 | Pan command changes **215 → 4**; tilt **56 → 0**, over about 20 seconds | Reduced command chatter in those samples, not a measurement of physical shaft vibration |
| Dropout investigation | Receiver reported a brownout and restarted; headset remained running | Low-voltage receiver reset identified; the particular power component was not isolated |

See [TESTING.md](docs/TESTING.md) for conditions, reproduction steps, and limitations. The display targets up to 30 FPS and blends received positions for at most 100 ms; BLE telemetry still arrives at about 10 Hz. Added display frames are not additional sensor measurements or commands.

![Reformatted actual brownout messages with diagnostic follow-up](docs/images/brownout-debugging-log.png)

The image above is an AI-generated presentation reconstruction of [recorded messages](docs/evidence/brownout-log-excerpt.txt), not an original terminal screenshot. It does not claim the power problem was fixed.

## How this was vibecoded

**This software was developed through extensive vibecoding with ChatGPT/Codex.** Natural-language requests drove the initial implementation and successive changes to firmware, Bluetooth transport, calibration, GUI controls, tests, and visualization. With authorization, the AI agent used the development computer to edit files, compile sketches, upload firmware, inspect logs, run checks, and package the executable.

RJ Bautista selected the hardware, connected and tested the physical system, specified desired behavior, corrected hardware details, and reported symptoms such as reversed axes, jitter, disconnects, and lag. The project should not be represented as entirely handwritten code or as automatically correct because AI produced it.

The process was iterative: describe a behavior → generate or revise code → compile and test → inspect observed results → revise again. AI helped identify a receiver brownout from logs, but could not measure voltage/current or determine the exact failing converter, wire, or load remotely. Read the [full account of prompts, corrections, testing, and limitations](docs/AI_DEVELOPMENT.md).

## Known limitations

- The power-related brownout was diagnosed, not conclusively repaired. Software speed limiting cannot guarantee an adequate electrical supply.
- The servo model and measured physical angle are not available to the software. The visualization is command-based.
- Saved extreme travel settings can exceed a particular servo or linkage's physical limits.
- IMU heading can be affected by calibration, magnetic interference, and mounting. Recenter and calibrate as appropriate.
- The desktop app was validated on Windows. Other operating systems are not claimed as tested release targets.
- Legacy sketches and viewers are historical experiments. Their interfaces and settings are not all interchangeable with the current system.
- Automated and simulated tests complement physical checks; they do not certify current draw, torque, range, or long-duration reliability.

## Project evolution

1. NRF24L01+PA+LNA radio and BNO055 experiments.
2. ESP32-C3 BLE communication, PC servo control, and a thumbstick controller.
3. BNO085 experiments, then correction to the actual MPU-9250 hardware.
4. Head tracking, five-position calibration, axis mapping, and recentering.
5. MATLAB/Octave visualization followed by the standalone Gimbal Desk app.
6. Separate PC BLE access, anti-jitter filtering, roll rejection, slower motion, and released startup.
7. December 1: faster display rendering and persistent user-adjustable servo speed.

This repository begins with a collected source snapshot. It does not recreate a commit-by-commit history of the earlier development sessions.

## Credits and third-party software

**Project: RJ Bautista EVC ENGR-030 Fall 2026.** AI development assistance: ChatGPT/Codex. The presentation graphic was generated with AI from the recorded log; its prompt is included.

The software uses Espressif's Arduino ESP32 core, NimBLE-Arduino, ESP32Servo, the hideakitai MPU9250 library, Python, Tcl/Tk, NumPy, Matplotlib, pyserial, Bleak/WinRT, and PyInstaller. Earlier experiments have their own dependencies in their respective guides. Third-party components retain their own licenses; bundled notices are in [THIRD_PARTY_NOTICES.txt](Firmware/PC_BLE_Servos/GimbalDesk/THIRD_PARTY_NOTICES.txt).

No separate project-wide open-source license is included in this coursework snapshot.

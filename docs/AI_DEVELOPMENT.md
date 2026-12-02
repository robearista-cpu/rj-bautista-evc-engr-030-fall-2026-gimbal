# How this project was vibecoded

[Back to the project README](../README.md) · [File guide](FILE_GUIDE.md) · [Testing](TESTING.md)

## Table of contents

- [Tools and roles](#tools-and-roles)
- [Development workflow](#development-workflow)
- [Examples of requests and revisions](#examples-of-requests-and-revisions)
- [Problems and limitations](#problems-and-limitations)
- [What was learned](#what-was-learned)
- [Disclosure for a presentation](#disclosure-for-a-presentation)

## Tools and roles

This project was extensively **vibecoded**: its software was generated and iteratively revised through natural-language interaction with **ChatGPT/Codex**, rather than being written entirely by hand. AI assistance covered Arduino C++ firmware, Python desktop applications, MATLAB/GNU Octave viewers, tests, build scripts, and documentation.

With the student's authorization, the AI agent worked directly in the Windows development environment. It inspected files, edited code, compiled firmware, uploaded to identified ESP32 boards, read diagnostic output, ran software checks, inspected the desktop interface, and built the executable. Autonomous tool execution was used within the requested task; that does not mean the agent independently selected the project's goals or verified the physical hardware.

**RJ Bautista's role:** project requirements and constraints, hardware selection and assembly, confirming actual sensor and board identities, physical testing, observations of servo behavior, and feedback directing subsequent revisions. Examples included reporting reversed axes, a broken NRF24 module, the actual MPU-9250 model, unwanted movement when the headset was still, and the difference between manual jogging and head tracking.

**AI's role:** implementation, proposed diagnoses, code revisions, automated checks, firmware builds/uploads when authorized, and analysis of recorded telemetry. The AI could not independently measure the power rails, identify an unmarked converter, or measure the servo shaft angles through software alone.

## Development workflow

1. Describe the desired behavior in ordinary language.
2. Inspect the existing code and clarify hardware details that affect implementation.
3. Generate or modify the relevant firmware/application files.
4. Compile and run focused checks, including simulated device workflows.
5. Upload the matching firmware to the identified board when requested.
6. Test physical behavior and inspect telemetry/logs.
7. Use the observations to correct assumptions and revise the implementation.

This repository is a collected snapshot, not a complete transcript or fabricated development history. It contains the code, selected evidence, and a description of the process. The original prompts are not presented as a reproducible specification for every line of code.

## Examples of requests and revisions

The request column below paraphrases the development conversation.

| Request / observation | AI-assisted work | How it was checked |
| --- | --- | --- |
| Use ESP32-C3 Bluetooth after an NRF24 module broke | Reworked communication around BLE and then separate headset/PC connections | Communication, settings replies, and reconnect checks |
| The physical sensor is an MPU-9250 | Replaced assumptions about BNO055/BNO085 with the correct sensor driver and wiring | Sensor identity/readings and live telemetry |
| Pan and tilt are connected to the opposite pins | Corrected receiver signal assignments to GPIO20 pan and GPIO10 tilt | Student's physical observations and subsequent control tests |
| Add axis selection and five head poses | Added selectable mapping, calibration state, and saved limits | Five-pose GUI workflow and mapping tests |
| Press the headset button to redefine forward | Implemented an explicit recenter handshake and reference capture | Recenter state tests and device feedback |
| Small stationary head fluctuations make the servos twitch | Added smoothing, hysteresis, and a dwell requirement for fine changes | Earlier stationary command-change comparison; no claim of measured shaft vibration |
| Head roll should not steer pan | Applied mounting-aware orientation transforms before extracting pointing direction | Native pose checks across mounting/roll combinations |
| Gimbal Desk is laggy | Cached graph backgrounds, precomputed mesh geometry, and avoided unchanged control updates | Before/after simulated rendering benchmarks and geometry/render tests |
| Add servo-speed control | Added a saved receiver speed setting and desktop controls | Validation tests, real USB/BLE acknowledgements, restart persistence, and disabled-output checks |
| Tracking stops and resumes only after a button press | Inspected board logs and uptime around the dropout | Recorded receiver brownout, headset continuity, and later BLE reconnection |

## Problems and limitations

- Hardware details changed or needed correction. Generated code for a BNO085 does not become suitable for an MPU-9250 merely by changing its name.
- Wiring, coordinate frames, and axis signs needed iteration. Compiling successfully did not establish that the gimbal moved in the desired physical direction.
- The early Windows Bluetooth path encountered a command/service-discovery error. The current PC transport uses a dedicated worker and uncached service discovery; this was checked in the Windows environment used for development.
- The visualization initially had clipping/depth-order issues and expensive full-figure redraws. The current model uses separated geometry and shared face sorting; cached rendering was compared with normal drawing.
- Slowing motion and filtering commands did not establish that the power system could support the servos. A logged low-voltage reset identified the fault category, not its exact electrical source.
- The app has no independent servo shaft feedback. Its 3D camera direction is based on the command being sent to the servo.
- Automated tests are useful but incomplete. Simulated Bluetooth/GUI checks cannot establish physical current consumption, torque, magnetic interference, or long-duration reliability.

## What was learned

The useful role of AI was rapid implementation and iteration, especially across firmware, desktop graphics, communication, and test code. The essential engineering work was defining behavior, checking assumptions, distinguishing commanded and measured quantities, and choosing evidence that could support or reject a diagnosis.

Successful compilation is one check. Correct protocol behavior, persistent settings, expected physical motion, and reliable power are separate checks. A professional account should acknowledge which ones were performed and which remain unresolved.

## Disclosure for a presentation

> I authorized ChatGPT/Codex to work directly on my computer to modify code, compile firmware, upload updates to the ESP32 boards, and run automated software tests. I handled the hardware setup and physical testing, reported observed problems, and used those observations to guide further revisions.

The [testing record](TESTING.md) supplies concrete results to accompany that disclosure. The [brownout graphic](images/brownout-debugging-log.png) was also AI-generated, using verbatim recorded messages with added formatting; its [generation prompt](images/brownout-debugging-log-prompt.txt) is included.

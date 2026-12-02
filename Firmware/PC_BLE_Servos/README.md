# Current gimbal software

The current system is **HeadMPU9250 + ServoReceiverBLE + Gimbal Desk**.
Start with the [project README](../../README.md), [complete file guide](../../docs/FILE_GUIDE.md),
and [headset wiring guide](HEAD_MPU9250.md).

- `HeadMPU9250/`: current head-mounted MPU-9250 controller.
- `ServoReceiverBLE/`: current receiver, independent PC/headset BLE connections, saved travel/speed.
- `desktop/`: current Gimbal Desk Windows application and tests.
- `octave/`: earlier MATLAB/GNU Octave viewer and calibration controls.
- `tests/`: native firmware logic tests and MATLAB/Octave tests.
- `GimbalDesk/`: user instructions and third-party notices; the executable is a GitHub release asset.

Earlier thumbstick/BNO085 wiring and the original PC controller are documented in
[LEGACY_CONTROLLERS.md](LEGACY_CONTROLLERS.md) and [THUMBSTICK.md](THUMBSTICK.md).
They are retained as development history, not the recommended starting point.
Do not run an old PC controller alongside the current headset: it uses the older
shared controller channel. Gimbal Desk has its own PC Bluetooth channel.

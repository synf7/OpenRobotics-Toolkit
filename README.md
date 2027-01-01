# OpenRobotics Toolkit

**Portable building blocks for educational and competition robotics.**

OpenRobotics Toolkit (ORT) is an early-stage C++ library for reusable robot-control
primitives. Version 1 targets Arduino-class boards and STM32 microcontrollers while
keeping the core independent of either platform.

> **Status:** pre-release scaffold. The native core and initial tests are provided;
> hardware adapters are deliberately minimal and require validation on real boards.
> APIs may change before the first stable release.

## Goals

- Keep reusable algorithms independent of vendor hardware APIs.
- Make core behavior testable on a desktop computer.
- Provide small, readable examples suitable for robotics teams and educators.
- Document assumptions, units, limitations, and hardware validation.

## Version 1 scope

| Area | Initial scope |
|---|---|
| Core | Time units, PID, moving average, differential-drive odometry |
| Arduino | `millis()`-based clock adapter |
| STM32 | HAL tick-based clock adapter |
| Native development | CMake build and dependency-free tests |

Motor drivers, encoder drivers, IMU fusion, path planning, and board-specific pin
configurations are not yet included.

## Repository layout

```text
OpenRobotics-Toolkit/
├── .github/workflows/ci.yml
├── docs/
│   ├── architecture.md
│   └── hardware-validation.md
├── examples/
│   └── native_pid_demo.cpp
├── examples-arduino/
│   └── pid_serial_demo/
│       └── pid_serial_demo.ino
├── examples-stm32/
│   └── README.md
├── include/ort/
│   ├── control/pid.hpp
│   ├── core/units.hpp
│   ├── filters/moving_average.hpp
│   ├── hardware/clock.hpp
│   └── motion/differential_drive_odometry.hpp
├── src/
├── tests/
├── CMakeLists.txt
├── library.properties
└── LICENSE
```

## Native build and tests

Requires CMake 3.16+ and a C++17 compiler.

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## Arduino

Copy `include/ort` into the Arduino library's `src/ort` directory, or install this
repository as an Arduino library once its packaging is finalized. See
`examples-arduino/pid_serial_demo`.

## STM32

The core can be used in STM32 projects without the Arduino adapter. The optional
HAL clock adapter is in `include/ort/platform/stm32_hal_clock.hpp`; include it
only in a project that already includes the STM32 HAL headers.

## Design principles

1. **Explicit units:** distances are metres, time is seconds, angles are radians.
2. **No hidden hardware state:** hardware access is behind small interfaces.
3. **Deterministic core:** algorithms accept measurements and elapsed time explicitly.
4. **Fail visibly:** invalid configuration should be documented and handled, not hidden.
5. **Small dependencies:** the core uses only the C++ standard library.

## Contributing

Please read [CONTRIBUTING.md](CONTRIBUTING.md) and open an issue before large changes.
Bug reports should include board, compiler/core version, reproduction steps, and
expected versus actual behavior.

## License

MIT. See [LICENSE](LICENSE).

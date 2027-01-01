# OpenRobotics Toolkit

**Portable building blocks for educational and competition robotics.**

OpenRobotics Toolkit (ORT) is an early-stage, header-only C++17 library for reusable
robot-control primitives. Its initial target platforms are Arduino-class boards and
STM32 microcontrollers; the algorithmic core is independent of vendor SDKs.

> **Status:** experimental pre-release (0.2.0). Native tests are configured in CI.
> Hardware adapters still require validation on physical boards. APIs may change
> before 1.0.

## Current scope

| Area | Available |
|---|---|
| Control | PID controller with output clamping and conditional-integration anti-windup |
| Filters | Dynamic sample-count and fixed-capacity, allocation-free moving averages |
| Core | Wrapping 16/32-bit hardware counter extension |
| Motion | Differential-drive odometry and absolute encoder-count conversion |
| Timing | Monotonic clock interface and platform adapters |
| Arduino | millis()-based clock adapter and serial PID example |
| STM32 | HAL tick-based clock adapter notes |
| ESP32-S3 | ESP-IDF PCNT quadrature encoder example (two wheels) |
| Native | CMake build, dependency-free tests, GitHub Actions CI |

ORT provides counter extension and encoder-count conversion utilities, not hardware-specific
encoder drivers. Motor drivers, IMU fusion, path planning, and board-specific pin
configurations are not included yet.

## Repository layout

- \`.github/workflows/ci.yml\` — native compiler matrix
- \`docs/\` — architecture, encoder calibration, and hardware-validation notes
- \`examples/\`, \`examples-arduino/\`, \`examples-stm32/\` — examples and integration notes
- \`include/ort/\` — header-only library
- \`tests/\` — native tests

## Native build and tests

Requires CMake 3.16+ and a C++17 compiler.

\`\`\`bash
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure
\`\`\`

## Encoder odometry

\`DifferentialDriveEncoderOdometry\` converts signed absolute left/right encoder
counts into wheel travel and updates a 2D differential-drive pose. Configure wheel
diameter, decoded ticks per wheel revolution, track width, and encoder direction.
Use \`CounterExtender<16>\` or \`CounterExtender<32>\` when a hardware timer wraps.
See [the encoder calibration guide](docs/encoder-odometry.md) and the native
[encoder odometry example](examples/encoder_odometry_demo.cpp).

## ESP32-S3 encoder example

An ESP-IDF 5.4 example reads two quadrature encoders using the ESP32-S3 PCNT
peripheral: [ESP32-S3 PCNT encoder example](examples-esp-idf/esp32-s3-pcnt-encoder/README.md).
It is an integration example only; compilation with ESP-IDF and physical board
validation are still outstanding.

## Hardware validation

No physical Arduino, STM32, or ESP32-S3 hardware validation is claimed yet. See
[the hardware validation log](docs/hardware-validation.md).

## Contributing

Please read [CONTRIBUTING.md](CONTRIBUTING.md) and open an issue before large changes.
Bug reports should include board, compiler/core version, reproduction steps, and
expected versus actual behavior.

## License

MIT. See [LICENSE](LICENSE).

# Architecture

## Dependency direction

`core`, `control`, `filters`, and `motion` must not include vendor SDK headers.
Platform adapters depend on the core interfaces, never the reverse.

## Units and conventions

- Distance: metres.
- Time intervals: seconds, except explicitly named millisecond clock APIs.
- Angles: radians.
- Differential-drive heading: positive counter-clockwise in an x-right/y-up plane.
- Odometry wheel deltas: signed metres since the previous update.

## Current modules

- `PID`: discrete controller with output clamping and conditional-integration anti-windup.
- `MovingAverage`: fixed sample-count window; startup average uses samples received so far.
- `DifferentialDriveOdometry`: midpoint integration for differential-drive wheel increments.
- `Clock`: monotonic millisecond clock interface.

## Known limitations

- PID derivative is taken on error; noisy measurements may require filtering or derivative-on-measurement.
- PID configuration is expected to have `min_output <= max_output`; validation will be strengthened.
- MovingAverage uses dynamic allocation (`std::deque`); embedded users with strict allocation constraints should not use it in hard real-time paths.
- Odometry accuracy depends on calibrated wheel diameter, effective track width, encoder direction, and slip.
- STM32 adapter assumes `HAL_GetTick()` is available and is millisecond-resolution.

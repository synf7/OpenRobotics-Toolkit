# Architecture

## Dependency direction

`core`, `control`, `filters`, and `motion` must not include vendor SDK headers.
Platform adapters depend on core interfaces, never the reverse.

## Units and conventions

- Distance: metres.
- Time intervals: seconds, except explicitly named millisecond clock APIs.
- Angles: radians.
- Differential-drive heading: positive counter-clockwise in an x-right/y-up plane.
- Odometry wheel deltas: signed metres since the previous update.
- Encoder counts: signed absolute decoded counts; configure counts per wheel revolution.

## Current modules

- `PID`: discrete controller with output clamping and conditional-integration anti-windup.
- `MovingAverage`: fixed sample-count window; startup average uses samples received so far.
- `DifferentialDriveOdometry`: midpoint integration for differential-drive wheel increments.
- `DifferentialDriveEncoderOdometry`: converts absolute left/right encoder counts to wheel travel, then updates differential-drive pose.
- `Clock`: monotonic millisecond clock interface.

## Encoder calibration

Set `ticks_per_revolution` to the count delivered by the actual driver per wheel revolution,
including gearbox ratio and the selected quadrature decode mode. Do not assume the encoder's
raw pulse count equals the library count. Measure effective wheel diameter under load when
possible. Set `reversed=true` for a side whose positive hardware count corresponds to
backward wheel travel. Call `reset(left_count, right_count, pose)` when initializing or
re-zeroing the encoder counters.

## Known limitations

- PID derivative is taken on error; noisy measurements may require filtering or derivative-on-measurement.
- MovingAverage uses dynamic allocation (`std::deque`); embedded users with strict allocation constraints should not use it in hard real-time paths.
- Odometry accuracy depends on calibrated wheel diameter, effective track width, encoder direction, and slip.
- Encoder count wraparound is not inferred; pass signed, extended absolute counts from the hardware adapter.
- STM32 adapter assumes `HAL_GetTick()` is available and is millisecond-resolution.

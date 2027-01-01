# Architecture

## Dependency direction

\`core\`, \`control\`, \`filters\`, and \`motion\` must not include vendor SDK headers.
Platform adapters depend on core interfaces, never the reverse.

## Units and conventions

- Distance: metres.
- Time intervals: seconds, except explicitly named millisecond clock APIs.
- Angles: radians.
- Differential-drive heading: positive counter-clockwise in an x-right/y-up plane.
- Odometry wheel deltas: signed metres since the previous update.
- Encoder counts: signed absolute decoded counts; configure counts per wheel revolution.

## Current modules

- \`PID\`: discrete controller with output clamping and conditional-integration anti-windup.
- \`MovingAverage\`: dynamic sample-count window; startup average uses samples received so far.
- \`StaticMovingAverage<Capacity>\`: compile-time fixed-capacity rolling average with no dynamic allocation.
- \`CounterExtender<CounterBits>\`: extends wrapping 2–32-bit hardware counters into signed 64-bit totals.
- \`DifferentialDriveOdometry\`: midpoint integration for differential-drive wheel increments.
- \`DifferentialDriveEncoderOdometry\`: converts absolute left/right encoder counts to wheel travel, then updates differential-drive pose.
- \`Clock\`: monotonic millisecond clock interface.

## Encoder calibration

Set \`ticks_per_revolution\` to the count delivered by the actual driver per wheel revolution,
including gearbox ratio and the selected quadrature decode mode. Do not assume the encoder's
raw pulse count equals the library count. Measure effective wheel diameter under load when
possible. Set \`reversed=true\` for a side whose positive hardware count corresponds to
backward wheel travel. Call \`reset(left_count, right_count, pose)\` when initializing or
re-zeroing the encoder counters. See [encoder odometry calibration](encoder-odometry.md).

For a wrapping hardware timer, use \`CounterExtender<16>\` or \`CounterExtender<32>\`
with the actual counter width. The counter must be sampled often enough that fewer than
half its range elapses between consecutive reads; otherwise direction is ambiguous.

## Known limitations

- PID derivative is taken on error; noisy measurements may require filtering or derivative-on-measurement.
- The dynamic \`MovingAverage\` uses \`std::deque\`; use \`StaticMovingAverage\` when dynamic allocation is unsuitable.
- Odometry accuracy depends on calibrated wheel diameter, effective track width, encoder direction, and slip.
- STM32 adapter assumes \`HAL_GetTick()\` is available and is millisecond-resolution.

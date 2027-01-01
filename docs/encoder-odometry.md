# Differential-drive encoder odometry

ORT's \`DifferentialDriveEncoderOdometry\` is a hardware-independent conversion layer.
It does not configure GPIO, interrupts, timers, encoder peripherals, or quadrature
decoding. Your board-specific code must supply signed absolute encoder counts.

## Configuration

For each wheel, provide:

- \`wheel_diameter_m\`: effective rolling diameter in metres.
- \`ticks_per_revolution\`: decoded counts per complete wheel revolution.
- \`reversed\`: \`true\` when increasing hardware counts mean backward wheel travel.

The count-per-revolution value must reflect the actual value delivered by your
driver, including gearbox ratio and x1/x2/x4 quadrature decoding. Check the encoder
and driver documentation; do not multiply by four unless your counter actually
uses x4 decoding.

The odometry constructor also needs the distance between the left and right wheel
contact lines (\`track_width_m\`).

## Example

\`\`\`cpp
#include "ort/motion/differential_drive_encoder_odometry.hpp"

const ort::EncoderGeometry left{0.065, 1440, false};
const ort::EncoderGeometry right{0.065, 1440, true};
ort::DifferentialDriveEncoderOdometry odometry(0.145, left, right);

// Seed the estimator with the current absolute hardware counts.
odometry.reset(readLeftEncoder(), readRightEncoder());

// Call periodically after reading both counters.
const ort::Pose2D& pose =
    odometry.update(readLeftEncoder(), readRightEncoder());
\`\`\`

The values above are illustrative only, not a calibration for a particular robot.
Read both counters as close together in time as practical.

## Calibration procedure

1. Measure the effective wheel diameter with the robot assembled and loaded.
2. Confirm the exact decoded counts delivered for one wheel revolution.
3. Measure track width between the effective left/right wheel contact lines.
4. Lift the robot and command a small forward movement. Confirm both count signs
   represent forward wheel travel after applying each \`reversed\` flag.
5. Place the robot on a measured straight path. Compare estimated travel with a
   tape-measure result and adjust effective wheel diameter if necessary.
6. Rotate the robot through a measured angle on the floor. Adjust effective track
   width to reduce systematic heading error.
7. Repeat in both directions and at more than one speed. Record surface, battery,
   wheel type, load, and test conditions.

## Important limitations

- Counts must be signed, extended absolute totals. The library does not infer
  hardware counter wraparound or read hardware registers.
- Wheel slip, floor compliance, wheel wear, backlash, and asynchronous sampling
  affect the estimate.
- The midpoint integration is an approximation over each update interval. Faster
  sampling generally reduces integration error, but does not remove wheel slip.
- This is dead reckoning; position error accumulates without external correction.
- No physical-board validation is claimed by this guide. Please submit measured
  results with the exact board, encoder, driver settings, and test procedure.

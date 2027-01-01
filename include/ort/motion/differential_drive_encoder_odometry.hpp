#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "ort/motion/differential_drive_odometry.hpp"

namespace ort {

// Geometry for one incremental wheel encoder.
// ticks_per_revolution is the number of decoded counts per wheel revolution,
// after accounting for the encoder's quadrature decoding mode and gearing.
struct EncoderGeometry {
    double wheel_diameter_m{0.0};
    std::int64_t ticks_per_revolution{0};
    bool reversed{false};
};

// Converts absolute encoder counts into differential-drive pose updates.
// Counts must be monotonic signed totals (they may increase or decrease).
// Call reset() with the current counts before the first update if the counters
// do not start at zero.
class DifferentialDriveEncoderOdometry {
public:
    DifferentialDriveEncoderOdometry(double track_width_m,
                                     EncoderGeometry left,
                                     EncoderGeometry right)
        : odometry_(track_width_m), left_(left), right_(right) {
        validate(left_);
        validate(right_);
    }

    void reset(std::int64_t left_count = 0,
               std::int64_t right_count = 0,
               Pose2D pose = {}) {
        previous_left_ = left_count;
        previous_right_ = right_count;
        odometry_.reset(pose);
        initialized_ = true;
    }

    const Pose2D& update(std::int64_t left_count, std::int64_t right_count) {
        if (!initialized_) {
            reset(left_count, right_count);
            return odometry_.pose();
        }

        // Convert before subtraction to avoid signed integer overflow at the
        // extreme ends of int64_t. long double also preserves more count
        // resolution on platforms where it has extended precision.
        long double left_delta = static_cast<long double>(left_count) -
                                 static_cast<long double>(previous_left_);
        long double right_delta = static_cast<long double>(right_count) -
                                  static_cast<long double>(previous_right_);

        previous_left_ = left_count;
        previous_right_ = right_count;

        if (left_.reversed) left_delta = -left_delta;
        if (right_.reversed) right_delta = -right_delta;

        constexpr long double pi = 3.141592653589793238462643383279502884L;
        const long double left_metres = left_delta *
            (pi * static_cast<long double>(left_.wheel_diameter_m) /
             static_cast<long double>(left_.ticks_per_revolution));
        const long double right_metres = right_delta *
            (pi * static_cast<long double>(right_.wheel_diameter_m) /
             static_cast<long double>(right_.ticks_per_revolution));

        return odometry_.update(static_cast<double>(left_metres),
                                static_cast<double>(right_metres));
    }

    const Pose2D& pose() const { return odometry_.pose(); }

private:
    static void validate(const EncoderGeometry& geometry) {
        if (!std::isfinite(geometry.wheel_diameter_m) ||
            !(geometry.wheel_diameter_m > 0.0) ||
            geometry.ticks_per_revolution <= 0) {
            throw std::invalid_argument(
                "encoder wheel diameter and ticks_per_revolution must be positive and finite");
        }
    }

    DifferentialDriveOdometry odometry_;
    EncoderGeometry left_;
    EncoderGeometry right_;
    std::int64_t previous_left_{0};
    std::int64_t previous_right_{0};
    bool initialized_{false};
};

}  // namespace ort

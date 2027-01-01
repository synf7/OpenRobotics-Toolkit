#pragma once

#include <cmath>
#include <stdexcept>

namespace ort {

struct Pose2D {
    double x_m{0.0};
    double y_m{0.0};
    double heading_rad{0.0};
};

// Wheel deltas are metres; track_width_m is distance between wheel contact lines.
class DifferentialDriveOdometry {
public:
    explicit DifferentialDriveOdometry(double track_width_m)
        : track_width_m_(track_width_m) {
        if (!(track_width_m_ > 0.0)) {
            throw std::invalid_argument("track width must be positive");
        }
    }

    const Pose2D& update(double left_delta_m, double right_delta_m) {
        const double center_delta = (left_delta_m + right_delta_m) * 0.5;
        const double heading_delta = (right_delta_m - left_delta_m) / track_width_m_;
        const double midpoint_heading = pose_.heading_rad + heading_delta * 0.5;

        pose_.x_m += center_delta * std::cos(midpoint_heading);
        pose_.y_m += center_delta * std::sin(midpoint_heading);
        pose_.heading_rad = normalize_angle(pose_.heading_rad + heading_delta);
        return pose_;
    }

    const Pose2D& pose() const { return pose_; }

    void reset(Pose2D pose = {}) { pose_ = pose; }

    static double normalize_angle(double angle) {
        constexpr double pi = 3.14159265358979323846;
        constexpr double two_pi = 2.0 * pi;
        angle = std::fmod(angle + pi, two_pi);
        if (angle < 0.0) angle += two_pi;
        return angle - pi;
    }

private:
    double track_width_m_;
    Pose2D pose_{};
};

}  // namespace ort

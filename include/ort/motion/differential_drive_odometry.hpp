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
        if (!std::isfinite(track_width_m_) || !(track_width_m_ > 0.0)) {
            throw std::invalid_argument("track width must be positive and finite");
        }
    }

    const Pose2D& update(double left_delta_m, double right_delta_m) {
        if (!std::isfinite(left_delta_m) || !std::isfinite(right_delta_m)) {
            return pose_;
        }
        const double center_delta = (left_delta_m + right_delta_m) * 0.5;
        const double heading_delta = (right_delta_m - left_delta_m) / track_width_m_;
        if (!std::isfinite(center_delta) || !std::isfinite(heading_delta)) return pose_;

        const double midpoint_heading = pose_.heading_rad + heading_delta * 0.5;
        const double next_x = pose_.x_m + center_delta * std::cos(midpoint_heading);
        const double next_y = pose_.y_m + center_delta * std::sin(midpoint_heading);
        const double next_heading = normalize_angle(pose_.heading_rad + heading_delta);
        if (!std::isfinite(next_x) || !std::isfinite(next_y) ||
            !std::isfinite(next_heading)) return pose_;

        pose_ = {next_x, next_y, next_heading};
        return pose_;
    }

    const Pose2D& pose() const { return pose_; }

    void reset(Pose2D pose = {}) {
        if (!std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) ||
            !std::isfinite(pose.heading_rad)) {
            throw std::invalid_argument("pose values must be finite");
        }
        pose.heading_rad = normalize_angle(pose.heading_rad);
        pose_ = pose;
    }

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

#pragma once

#include <algorithm>
#include <cmath>

namespace ort {

// Discrete PID controller. dt is seconds; output limits are inclusive.
class PID {
public:
    struct Config {
        double kp{0.0};
        double ki{0.0};
        double kd{0.0};
        double min_output{-1.0};
        double max_output{1.0};
    };

    explicit PID(Config config) : config_(config) {}

    void reset() {
        integral_ = 0.0;
        previous_error_ = 0.0;
        has_previous_ = false;
    }

    double update(double setpoint, double measurement, double dt_seconds) {
        if (!(dt_seconds > 0.0) || !std::isfinite(dt_seconds)) {
            return last_output_;
        }

        const double error = setpoint - measurement;
        const double derivative = has_previous_
            ? (error - previous_error_) / dt_seconds
            : 0.0;

        const double candidate_integral = integral_ + error * dt_seconds;
        const double raw = config_.kp * error
                         + config_.ki * candidate_integral
                         + config_.kd * derivative;
        const double output = std::clamp(raw, config_.min_output, config_.max_output);

        // Simple conditional-integration anti-windup.
        const bool pushing_high = raw > config_.max_output && error > 0.0;
        const bool pushing_low = raw < config_.min_output && error < 0.0;
        if (!pushing_high && !pushing_low) {
            integral_ = candidate_integral;
        }

        previous_error_ = error;
        has_previous_ = true;
        last_output_ = output;
        return output;
    }

    double last_output() const { return last_output_; }

private:
    Config config_;
    double integral_{0.0};
    double previous_error_{0.0};
    double last_output_{0.0};
    bool has_previous_{false};
};

}  // namespace ort

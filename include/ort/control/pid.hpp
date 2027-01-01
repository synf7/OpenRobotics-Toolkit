#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ort {

// Discrete PID controller. dt is seconds; output limits are inclusive.
class PID {
public:
    struct Config {
        double kp{0.0}, ki{0.0}, kd{0.0};
        double min_output{-1.0}, max_output{1.0};
    };

    explicit PID(Config config) : config_(config) {
        if (!std::isfinite(config_.kp) || !std::isfinite(config_.ki) ||
            !std::isfinite(config_.kd) || !std::isfinite(config_.min_output) ||
            !std::isfinite(config_.max_output) || config_.min_output > config_.max_output) {
            throw std::invalid_argument("PID gains and output limits must be finite; min_output must not exceed max_output");
        }
    }

    void reset() {
        integral_ = previous_error_ = last_output_ = 0.0;
        has_previous_ = false;
    }

    // Invalid/non-finite samples or dt leave controller state unchanged.
    double update(double setpoint, double measurement, double dt_seconds) {
        if (!std::isfinite(setpoint) || !std::isfinite(measurement) ||
            !(dt_seconds > 0.0) || !std::isfinite(dt_seconds)) return last_output_;

        const double error = setpoint - measurement;
        if (!std::isfinite(error)) return last_output_;
        const double derivative = has_previous_ ? (error - previous_error_) / dt_seconds : 0.0;
        const double candidate_integral = integral_ + error * dt_seconds;
        if (!std::isfinite(derivative) || !std::isfinite(candidate_integral)) return last_output_;

        const double raw = config_.kp * error + config_.ki * candidate_integral + config_.kd * derivative;
        if (!std::isfinite(raw)) return last_output_;
        const double output = std::clamp(raw, config_.min_output, config_.max_output);

        // Conditional integration prevents driving further into saturation.
        const bool pushing_high = raw > config_.max_output && error > 0.0;
        const bool pushing_low = raw < config_.min_output && error < 0.0;
        if (!pushing_high && !pushing_low) integral_ = candidate_integral;

        previous_error_ = error;
        has_previous_ = true;
        last_output_ = output;
        return output;
    }

    double last_output() const { return last_output_; }

private:
    Config config_;
    double integral_{0.0}, previous_error_{0.0}, last_output_{0.0};
    bool has_previous_{false};
};

}  // namespace ort

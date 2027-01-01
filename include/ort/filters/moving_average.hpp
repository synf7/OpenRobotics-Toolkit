#pragma once

#include <cstddef>
#include <deque>
#include <stdexcept>

namespace ort {

class MovingAverage {
public:
    explicit MovingAverage(std::size_t window_size) : window_size_(window_size) {
        if (window_size_ == 0) {
            throw std::invalid_argument("MovingAverage window_size must be > 0");
        }
    }

    double update(double sample) {
        samples_.push_back(sample);
        sum_ += sample;
        if (samples_.size() > window_size_) {
            sum_ -= samples_.front();
            samples_.pop_front();
        }
        return value();
    }

    double value() const {
        return samples_.empty() ? 0.0 : sum_ / static_cast<double>(samples_.size());
    }

    void reset() {
        samples_.clear();
        sum_ = 0.0;
    }

private:
    std::size_t window_size_;
    std::deque<double> samples_;
    double sum_{0.0};
};

}  // namespace ort

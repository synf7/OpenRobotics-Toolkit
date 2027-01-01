#pragma once

#include <array>
#include <cstddef>

namespace ort {

// Fixed-capacity rolling average. Uses no dynamic allocation.
// Capacity must be greater than zero.
template <std::size_t Capacity>
class StaticMovingAverage {
    static_assert(Capacity > 0, "StaticMovingAverage capacity must be greater than zero");

public:
    double update(double sample) {
        if (count_ < Capacity) {
            samples_[next_index_] = sample;
            sum_ += sample;
            ++count_;
        } else {
            sum_ -= samples_[next_index_];
            samples_[next_index_] = sample;
            sum_ += sample;
        }
        next_index_ = (next_index_ + 1) % Capacity;
        return value();
    }

    double value() const {
        return count_ == 0 ? 0.0 : sum_ / static_cast<double>(count_);
    }

    void reset() {
        count_ = 0;
        next_index_ = 0;
        sum_ = 0.0;
    }

    constexpr std::size_t capacity() const { return Capacity; }
    std::size_t size() const { return count_; }

private:
    std::array<double, Capacity> samples_{};
    std::size_t count_{0};
    std::size_t next_index_{0};
    double sum_{0.0};
};

}  // namespace ort

#pragma once

#include <cstdint>
#include <limits>

namespace ort {

// Extends a wrapping unsigned hardware counter into a signed 64-bit total.
// CounterBits must match the hardware counter width (2..32). The counter must
// be sampled often enough that fewer than half its range elapses per update.
template <unsigned CounterBits>
class CounterExtender {
    static_assert(CounterBits >= 2 && CounterBits <= 32,
                  "CounterExtender supports counter widths from 2 to 32 bits");

public:
    void reset(std::uint32_t raw_count = 0, std::int64_t absolute_count = 0) {
        previous_raw_ = mask(raw_count);
        total_ = absolute_count;
        initialized_ = true;
    }

    std::int64_t update(std::uint32_t raw_count) {
        const std::uint64_t current = mask(raw_count);
        if (!initialized_) {
            reset(static_cast<std::uint32_t>(current));
            return total_;
        }

        const std::uint64_t difference = (current - previous_raw_) & mask_value();
        previous_raw_ = current;

        const std::uint64_t half_range = modulus() / 2;
        const std::int64_t delta = difference >= half_range
            ? static_cast<std::int64_t>(difference) - static_cast<std::int64_t>(modulus())
            : static_cast<std::int64_t>(difference);

        if (delta > 0 && total_ > std::numeric_limits<std::int64_t>::max() - delta) {
            total_ = std::numeric_limits<std::int64_t>::max();
        } else if (delta < 0 && total_ < std::numeric_limits<std::int64_t>::min() - delta) {
            total_ = std::numeric_limits<std::int64_t>::min();
        } else {
            total_ += delta;
        }
        return total_;
    }

    std::int64_t value() const { return total_; }
    bool initialized() const { return initialized_; }

private:
    static constexpr std::uint64_t modulus() {
        return std::uint64_t{1} << CounterBits;
    }
    static constexpr std::uint64_t mask_value() { return modulus() - 1; }
    static constexpr std::uint64_t mask(std::uint32_t value) {
        return static_cast<std::uint64_t>(value) & mask_value();
    }

    std::uint64_t previous_raw_{0};
    std::int64_t total_{0};
    bool initialized_{false};
};

}  // namespace ort

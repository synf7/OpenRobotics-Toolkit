#pragma once

#include <cstdint>

namespace ort {

// Monotonic millisecond clock. Implementations must not move backwards.
class Clock {
public:
    virtual ~Clock() = default;
    virtual std::uint32_t millis() const = 0;
};

}  // namespace ort

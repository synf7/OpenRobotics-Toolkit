#pragma once

#include <Arduino.h>
#include "ort/hardware/clock.hpp"

namespace ort {

class ArduinoClock final : public Clock {
public:
    std::uint32_t millis() const override {
        return static_cast<std::uint32_t>(::millis());
    }
};

}  // namespace ort

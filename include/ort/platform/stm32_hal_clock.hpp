#pragma once

// Include the STM32 device HAL header (for example, main.h) before this file.
#include "ort/hardware/clock.hpp"

namespace ort {

class Stm32HalClock final : public Clock {
public:
    std::uint32_t millis() const override {
        return static_cast<std::uint32_t>(HAL_GetTick());
    }
};

}  // namespace ort

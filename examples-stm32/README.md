# STM32 example integration

The portable headers can be included in an STM32CubeIDE/CMake project.

1. Add the repository's `include/` directory to the compiler include paths.
2. Include your STM32 device HAL header (often `main.h`).
3. Include `ort/platform/stm32_hal_clock.hpp` after the HAL header.
4. Use `ort::Stm32HalClock` for millisecond timing.

The HAL clock adapter currently exposes `HAL_GetTick()` millisecond resolution.
It is not a microsecond timer and has not yet been validated across STM32 families.
A future adapter may provide a configurable high-resolution timer.

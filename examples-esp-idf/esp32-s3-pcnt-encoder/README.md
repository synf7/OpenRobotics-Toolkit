# ESP32-S3 quadrature encoder example (ESP-IDF)

This example reads two quadrature encoders using the ESP32-S3 PCNT peripheral
and prints signed, accumulated tick counts. It is a hardware adapter example:
the ORT control and odometry headers remain independent of ESP-IDF.

## Target and toolchain

- Target: ESP32-S3 (example pin labels are based on an ESP32-S3 DevKitC-1-style board).
- Framework: ESP-IDF 5.4.x.
- Peripheral: PCNT driver (`esp_driver_pcnt` component).
- Left encoder: phase A GPIO4, phase B GPIO5.
- Right encoder: phase A GPIO6, phase B GPIO7.

Check the pinout of your exact board revision before wiring. GPIO4–GPIO7 are
example assignments, not a guarantee for every ESP32-S3 carrier board.

## Electrical safety

- ESP32-S3 GPIO is **3.3 V only**. Never connect a 5 V encoder output directly.
- Join encoder ground and ESP32-S3 ground.
- Use appropriate 3.3 V level shifting or open-collector pull-ups where required.
- Confirm the encoder output type and supply voltage before powering it.
- The 1 µs PCNT glitch filter is only a starting point; tune it to the encoder
  signal and maximum edge rate. Too large a value can discard valid transitions.

## Build and flash

From this directory in an ESP-IDF terminal:

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

The example uses two PCNT units. Each unit combines two PCNT channels to decode
both edges of both quadrature phases (x4). The PCNT driver's accumulation mode
and high/low watch points extend the hardware counter across limit crossings.
The application reads signed accumulated counts; it does not use ORT's generic
`CounterExtender` because the ESP-IDF PCNT driver already performs overflow
compensation.

## Direction and calibration

Rotate each wheel by hand in the intended forward direction. If the count is
negative, swap phase A/B or invert the sign in the application. Determine the
decoded ticks per wheel revolution using the actual PCNT x4 configuration and
encoder gearbox ratio, then pass signed absolute counts into
`DifferentialDriveEncoderOdometry`.

## Validation status

This source is an integration example based on the ESP-IDF PCNT API. It has not
yet been compiled with an installed ESP-IDF toolchain or tested on physical
ESP32-S3 hardware. Do not treat the pin assignments, filter threshold, or
direction convention as hardware-validated until the board and encoder are
tested and the results are recorded.

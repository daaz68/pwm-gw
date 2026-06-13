# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

# RP2040 PWM Duty Cycle Measurement with Kalman Filter

This project implements a PWM duty cycle measurement system using the Raspberry Pi Pico (RP2040) microcontroller. The output PWM automatically tracks the input PWM duty cycle with inverted polarity and outputs the same duty cycle on GPIO 15. The input PWM is measured on GPIO 8 using an interrupt service routine, and the measurements are smoothed using a Kalman filter to reduce noise while still tracking actual changes in the duty cycle.

## Features

- **PWM Output**: Generates a 25kHz PWM signal on GPIO 15
- **PWM Input Measurement**: Measures incoming PWM duty cycle on GPIO 7 via interrupt service routine
- **Kalman Filter**: Smooths measurements to reduce noise while tracking actual changes
- **Automatic Feedback**: Output PWM duty cycle updates to match filtered input (with inverted polarity)
- **DEBUG_ENABLE**: Conditional compilation for printf statements

## Board Configuration

- Platform: `rp2040`
- Board: `waveshare_rp2040_zero`

## Build Requirements

- Pico SDK (set `PICO_SDK_PATH` environment variable)
- CMake 3.13+
- ARM GCC toolchain (`arm-none-eabi-gcc`)

## Building

```bash
mkdir build && cd build
cmake ..
make
```

The output file will be `pwm_measure.uf2`.

## Flashing

Copy the `.uf2` file to the RP2040's USB mass storage device (mounted as `RPI-RP2`):

```bash
cp pwm_measure.uf2 /run/media/daaz/RPI-RP2/
```

## Usage

After flashing, connect via UART (115200 baud) to see measurements:

```
Duty Cycle - Raw: XX.XX%, Filtered: YY.YY%
```

The output PWM on GPIO 15 automatically tracks the input PWM duty cycle with inverted polarity:
- Input 0% → Output 100%
- Input 50% → Output 50%
- Input 100% → Output 0%

The input measurement on GPIO 8 averages over 100 cycles before applying the Kalman filter.

## Configuration

- **DUTY_CYCLE**: Define before including headers to change initial duty cycle (default: 2.0f)
- **DEBUG_ENABLE**: Set to 0 to disable all debug output
- **Kalman Q**: Process noise covariance (default: 0.01) - lower = more smoothing
- **Kalman R**: Measurement noise covariance (default: 0.1) - higher = faster response

## Pinout

| Pin | Function |
|-----|----------|
| GPIO 7 | PWM input measurement |
| GPIO 15 | PWM PWM output |

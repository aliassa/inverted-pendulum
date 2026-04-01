# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Flash Commands

This is a PlatformIO project targeting the ESP32 (upesy_wroom board).

```bash
# Build
pio run

# Build and upload to connected ESP32
pio run --target upload

# Monitor serial output (115200 baud)
pio device monitor

# Build, upload, and monitor in one step
pio run --target upload && pio device monitor

# Clean build artifacts
pio run --target clean
```

There are no unit tests — this is embedded firmware intended to run on hardware.

## Architecture

The firmware implements a **cascaded PD controller** for an inverted pendulum on a DC motor cart:

- **Inner loop** (1 kHz): angle stabilization via `compute_ctrl()` — uses `Kp`/`Kd` gains on pendulum angle θ from the AS5600 sensor.
- **Outer loop** (50 Hz): cart position control via VL53L0X ToF sensor — generates a `theta_target` tilt setpoint fed into the inner loop using gain `Kx`.

### Key components

| File | Role |
|------|------|
| `src/main.cpp` | Main control loop, PD controller logic, timing |
| `include/AngleSensor.h` / `src/AngleSensor.cpp` | AS5600 magnetic encoder over I²C (0x36), returns θ in radians with `theta_offset` calibration |
| `include/DcMotor.h` / `src/DcMotor.cpp` | TB6612 or similar H-bridge driver; LEDC PWM on pin 19, direction via BIN1(5)/BIN2(18), standby on pin 17 |
| `include/PosSensor.h` / `src/PosSensor.cpp` | Adafruit VL53L0X ToF sensor for cart position (mm), continuous ranging with 5-sample moving average and a fixed `-30 mm` hardware offset |
| `include/config.h` | Disables WiFi and Bluetooth at startup to reduce noise/brownouts |

### Control signal conventions

- `u` is in `[-1.0, 1.0]` (fractional PWM duty cycle)
- `u_max = 1.0`, `deadband = 0.03` — tiny commands are suppressed
- `theta` is in radians, centered at 0 = upright; `theta_offset = 1.39 rad` compensates magnet mounting angle
- `pos_ref_mm = 200` — desired cart position; outer loop is inactive (θ_target = 0) when within ±30 mm

### Tunable parameters (top of `main.cpp`)

```cpp
float Kp = 90.0f;           // angle proportional gain
float Kd = 3.0f;            // angle derivative gain
float Kx = 0.0001f;         // position-to-angle setpoint gain
float deriv_cutoff_hz = 8.0f; // low-pass cutoff for θ̇ estimate
```

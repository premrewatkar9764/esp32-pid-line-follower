# ESP32 PID Autonomous Line-Follower Robot

Closed-loop PID control firmware for an autonomous line-following robot built on the **ESP32** microcontroller, **QTR-8A 8-channel analog IR reflectance sensor array**, and **TB6612FNG dual H-bridge motor driver** with **N20 DC gear motors**.

## System Architecture
`QTR-8A → ESP32 ADC → Line Position → Error → PID → Differential PWM → TB6612FNG → N20 Motors`

- **Sensing:** Reads 8 analog reflectance channels via `analogRead()` on ESP32 ADC-capable GPIOs.
- **Position Estimation:** Computes weighted line position across weights `0` to `7000` ($\text{Center} = 3500$):
  $$\text{Position} = \frac{\sum_{i=0}^{7} (\text{sensorValue}_i \times i \times 1000)}{\sum_{i=0}^{7} \text{sensorValue}_i}$$
- **PID Steering Correction:** Calculates $\text{Error} = \text{Position} - 3500$ and applies $\text{Correction} = K_p \cdot \text{Error} + K_i \cdot \text{Integral} + K_d \cdot \text{Derivative}$ differentially to left and right motors (`baseSpeed ± correction`, constrained to `0–255`).

## Final Hardware Pinout
| Function | ESP32 GPIO Pin(s) | Purpose |
| :--- | :--- | :--- |
| **QTR-8A Sensors (1–8)** | `34, 35, 32, 33, 25, 26, 27, 14` | Analog line sensing (`analogRead()`) |
| **AIN1 / AIN2** | `18` / `19` | Left motor direction |
| **PWMA** | `23` | Left motor PWM speed |
| **BIN1 / BIN2** | `5` / `17` | Right motor direction |
| **PWMB** | `22` | Right motor PWM speed |
| **STBY** | `21` | Driver enable (`HIGH` enables TB6612FNG) |

## Tuned Control Parameters
- **Proportional Gain ($K_p$):** `25`
- **Integral Gain ($K_i$):** `0`
- **Derivative Gain ($K_d$):** `15`
- **Base Speed / Max PWM:** `150` / `255`

## Quick Start
1. Open `esp32_pid_line_follower.ino` in **Arduino IDE** with the ESP32 board core installed.
2. Verify physical wiring matches the GPIO table above and confirm common ground between the ESP32 and LiPo/DC-DC motor rail.
3. Flash to the ESP32 and adjust `Kp`, `Kd`, and `baseSpeed` as needed for your track surface reflectivity.

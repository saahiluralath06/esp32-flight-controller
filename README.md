# ESP32 Quadcopter Flight Controller & Telemetry Stack

Custom **ESP-IDF / FreeRTOS** flight controller and two-way telemetry stack written in C++ for an X-frame quadcopter. Built from scratch around an Eigen **9-DOF quaternion Kalman filter**, a **cascaded angle/rate PID** controller, custom sensor/radio drivers, and a hand-coded **RMT-based DShot** ESC driver on a custom 2-layer KiCad PCB.

> **Flight Demo:** *[Add link to an unlisted 20–30 s outdoor hover / step-response video here]*
> 
> **Hardware Photo / PCB Render:** *[Optional: add an image from `docs/` here]*

---

## System Architecture

### 1. 9-DOF Attitude Estimation

- **4-State Quaternion Kalman Filter** implemented in **Eigen** (`500 Hz` IMU sampling, `100 Hz` sensor fusion).
- **Tilt-Compensated Magnetic Heading** computed via body-to-vehicle-1 reference frame transforms using the HMC5883L magnetometer.
- **Hover-RPM Noise Calibration:** Process and measurement noise covariances ($Q, R$) are calibrated from worst-axis gyroscope and accelerometer variance measured under active rotor vibration (see `Flight Logs/`).

### 2. Flight Control & Mixing

- **Cascaded Control Loop:** Outer-loop angle **P** controller feeding an inner-loop angular-rate **PID** controller. The D term is not active for now. So it is P angle, PI rate.
- **Vibration Rejection:** `30 Hz` derivative-on-measurement low-pass filter on the rate D-term to attenuate high-frequency rotor noise without derivative kick.
- **Actuation:** X-frame thrust/torque mixer driving A2212 brushless motors through a hand-coded **ESP32 RMT DShot300** ESC driver.

### 3. Custom Firmware & Hardware

- **MCU & RTOS:** ESP32 running **ESP-IDF** and **FreeRTOS**.
- **Custom Device Drivers:** From-scratch C++ drivers for **MPU6500** (IMU), **HMC5883L** (magnetometer), and **NRF24L01** (2.4 GHz radio). There is also a BMP280 pressure sensor, which has been completely configured in code. Will implement a kalman/complementary filter for altitude hold soon.
- **Two-Way Telemetry:** Custom transmitter firmware (`Transmitter_cascaded_with_joystick...`) for RC joystick input and live flight-data downlink.
- **PCB:** Custom 2-layer flight controller PCB designed in **KiCad**.

---

## Measured Outdoor Flight Performance

Roll/pitch step-response metrics measured during outdoor flight testing:

| Metric | Measured Value |
| --- | --- |
| **Overshoot** | `4.46%` |
| **Rise Time** | `436 ms` |
| **Settling Time** | `~0.7 s` |

---

## Repository Structure

```
esp32-flight-controller/
├── Final_Flight_FC/
│   ├── Cascaded_Joystick_with_telemetry.../   # Flight controller ESP-IDF project (estimator, PID, drivers)
│   └── Transmitter_cascaded_with_joystick.../ # Ground transmitter & telemetry receiver ESP-IDF project
├── Flight Logs/
│   ├── 1_accel_throttle0.csv                  # Static accelerometer noise baseline
│   ├── 2_gyro_throttle0.csv                   # Static gyroscope noise baseline
│   ├── 3_accel_throttle900.csv                # Hover-RPM accelerometer variance log (R calibration)
│   ├── 4_gyro_throttle900.csv                 # Hover-RPM gyroscope variance log (Q calibration)
│   └── ...                                    # Outdoor flight telemetry logs
├── .gitignore
└── LICENSE
```

---

## License

This project is licensed under the terms of the [LICENSE](LICENSE) file in this repository.

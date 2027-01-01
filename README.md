# ESP32 Quadcopter Flight Controller & Telemetry Stack

Custom **ESP-IDF / FreeRTOS** flight controller and two-way telemetry stack written in C++ for an X-frame quadcopter. Built from scratch around an Eigen **9-DOF quaternion Kalman filter**, a **cascaded angle/rate PID** controller, custom sensor/radio drivers, and a hand-coded **RMT-based DShot** ESC driver on a custom 2-layer KiCad PCB.

> **Flight Demo:** *[https://youtube.com/shorts/wAt1p7REQpA?feature=share]]*
> 
> **Hardware Photo / PCB Render:** *<img width="1280" height="960" alt="WhatsApp Image 2027-01-01 at 19 13 31" src="https://github.com/user-attachments/assets/158fa8bf-b71d-47fa-90b8-acb4a61fed47" />
<img width="1280" height="960" alt="WhatsApp Image 2027-01-01 at 19 13 30" src="https://github.com/user-attachments/assets/ceff2734-0d0f-40bd-aabd-3d82f9d79777" />
*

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

## Engineering Milestones
1. **Getting DShot300 working:** I bought my ESC's earlier in August. I had not planned to implement DShot at the time, they were BLHeli_S ESC's. Which meant they did support Dshot out of the box. But my specific ESC had a signal capacitor which I didn't know about. I used this YouTube video to find and remove that capacitor:*[https://youtu.be/8OjyuRDKZMQ?si=KCYZlweg5SR1_zNq]*. Finally I had my motors spinning.
2. **Hardware Issues and multiple failures:** The biggest problem with the progression while leading up to the final build was that I was relying on perfboards for way too long. These were soldered by hand, took a lot of time to do properly, and sometimes even a single mistake meant I either had to desolder a lot of components I soldered earlier which lead to them being damaged in the process and having to spend more on sensors. The solution to this was female header pins, but these were not reliable at all due to the vibrations on the quad, specifically during landing. I finally decided on getting **designing and getting a PCB manufactured** and relying on **JST-XH connectors**. This was the biggest upgrade in my hardware reliability while maintaining **modularity**.
3. **Getting it to Hover**: Getting the quad to hover semi-decently took a few hardware iterations as well. Even after having my (poorly tuned) Quaternion based Kalman Filter, the quad kept backflipping as soon as I got to hover RPM. This was fixed instantly as soon as I turned on the inbuilt DLPF on the MPU6500. After it got hovering, I had to fix the constant drift which I figured must be because of the poorly tuned Kalman Fiter. I logged readings for gyro and acc at hover throttle and derived the covariance matrices of Q and R from there. Effective filter time constant appx 2.14 s. This fixed a lot of the drift, which was further minimized by adding a little bit of trim to the PID loop.
4. **Roll and Pitch Control**: After implementing a proper hover, as soon as I soldered on and wired a joystick to my transmitter and began controlling the drone using that, I noticed a massive overshoot. Increasing the D term resulted in the motors jittering, ringing and getting hot. This was fixed instantly by using a cascaded outer P angle and inner PI rate loop. Here is an outdoor test flight: *[https://youtube.com/shorts/wAt1p7REQpA?feature=share]*, Achieving 4.46% overshoot, 436 ms rise time, and ~0.7 s settling time.



## License

This project is licensed under the terms of the [LICENSE](LICENSE) file in this repository.

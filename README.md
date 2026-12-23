# DASH — 152 g ESP32 ESP-NOW Micro Quadcopter

Custom 3D-printed micro quadcopter powered by an **ESP32-NOW flight controller** with a custom PID stabilization loop, **44 Hz DLPF** vibration filtering, a **dual-display ESP-NOW transmitter**, and a live **Web Serial + Three.js 3D IMU viewer**.

![DASH Drone](DASH%20Drone.jpg)

## Hardware Specs
- **All-Up Weight:** ~152 g
- **Flight Controller:** ESP32 + MPU6050 IMU
- **Motors:** 1503 brushless motors
- **Transmitter:** ESP32 with dual displays (`1.3" SH1106 OLED` + `16x2 I2C LCD`), self-centering throttle deadzone, and live `DRN`/`TX` battery telemetry

## Repository Contents
- `Dash_Receiver.ino` — Flight controller firmware (PID stabilization, 44 Hz DLPF, bidirectional ESP-NOW telemetry)
- `Dash_Transmitter2.0.ino` — Dual-display ESP-NOW transmitter firmware (smoothed self-centering throttle, OLED HUD + 16x2 LCD)
- `DASH_3D_Viewer.html` — Live browser-based 3D attitude visualizer using Web Serial + Three.js
- `DASH Drone.jpg` — Hardware build photo

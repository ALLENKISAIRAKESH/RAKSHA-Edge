<p align="center">
  <img src="raksha-edge-logo.jpg" alt="RAKSHA-Edge Logo" width="135" />
</p>

<h1 align="center">RAKSHA-Edge</h1>
<p align="center">
  <strong>Autonomous Offline Edge-AI Tracked Reconnaissance & Survivor Detection Rover</strong>
</p>

<p align="center">
  <a href="docs/RAKSHA-Edge_Enclosure_Engineering_Drawings.pdf">Enclosure CAD Packet (PDF)</a> ·
  <a href="cad/tray.3mf">3D Printable Tray (3MF)</a> ·
  <a href="https://drive.google.com/file/d/10-DJ0JOrcGgcdaPNDHZzRHL7Lp16Hqio/view?usp=sharing">Working Prototype Demo (Video)</a>
</p>

---

## Overview

**RAKSHA-Edge** is an offline, rugged tracked robotic scouting platform designed for low-visibility, smoky, and GNSS-denied indoor search-and-rescue environments. It navigates confined spaces autonomously using sweeping ultrasonic sensing, hardware-timed motor control, tilt/yaw IMU telemetry, and dual-model on-device computer vision (`YOLOv8n` + `YuNet`) to detect trapped or crouching survivors and log timestamped visual evidence without cloud dependency.

---

## System Architecture

<p align="center">
  <img src="system%20architecture.png" alt="RAKSHA-Edge System Architecture" width="49%" />
  <img src="docs/overall_architecture.png" alt="RAKSHA-Edge Full Subsystem Architecture" width="49%" />
</p>

| Subsystem | Embedded Rover Implementation (`raksha/`) | Full Field Platform Architecture (`docs/`) |
| :--- | :--- | :--- |
| **Compute & UI** | **Raspberry Pi 3B+**, `Picamera2` (`1640×1232` wide FOV, R/B channel calibration), live **Flask Light UI** (`:5000`) | **NVIDIA Jetson Orin Nano 8GB** + **STM32G474RE** dedicated safety MCU |
| **Edge AI Vision** | Offline **`YOLOv8n` (`128×128` ONNX, conf `0.48`)** + **`YuNet` (`~27 ms`, conf `0.65`)** with 2-frame lock confirmation & SQLite JPEG snapshots | Dual **RGB + FLIR Lepton 3.5 thermal** fusion & multi-frame tracking |
| **Navigation & Actuation** | `TB6612FNG` motor driver via `pigpio` DMA PWM (`GPIO 12/13`, `0.4 s` refresh), `SG90` sweep servo (`GPIO 18`), `HC-SR04` 3-ping median ultrasonic (`GPIO 24/23`), `MPU6050` IMU, `_wait_fresh_sweep()` turns (`75 cm` front / `60 cm` side) | **RPLIDAR S2** SLAM, **u-blox ZED-F9P** GNSS, **SX1262 LoRa**, `RoboClaw 2x30A` |
| **Power & Safety** | Dual-rail isolation (`5V` logic bank + `3×18650` motor rail), `3.3V` ECHO divider, `STBY` interlock & web `EMERGENCY STOP` | `25.6V` `LiFePO4` BMS, `50A` main fuse, contactor & hardware E-stop |
| **Mechanical / CAD** | Hybrid Hyper PLA tracked drivetrain (`tray.3mf`) & `240 × 100 × 90 mm` protective outer shell | `500 × 400 × 180 mm` **6061-T6 aluminum** tracked chassis |

---

## Engineering Blueprints & CAD Assets

<p align="center">
  <img src="docs/cad_orthographic_exploded.png" alt="CAD Orthographic and Exploded Assembly Views" width="49%" />
  <img src="docs/enclosure_blueprint.png" alt="Enclosure Orthographic Sectional and BOM Blueprint" width="49%" />
</p>

<p align="center">
  <img src="docs/subsystem_wiring_schematic.png" alt="Subsystem Interconnect Schematic" width="49%" />
  <img src="docs/power_distribution_diagram.png" alt="Electrical Power Distribution and Protection" width="49%" />
</p>

- [`docs/RAKSHA-Edge_Enclosure_Engineering_Drawings.pdf`](docs/RAKSHA-Edge_Enclosure_Engineering_Drawings.pdf) — Complete 20-page enclosure orthographic, sectional clearance, camera pocket, SG90 ultrasonic mount & BOM packet.
- [`cad/tray.3mf`](cad/tray.3mf) — Ready-to-slice 3D CAD file for the internal Raspberry Pi & power-bank carrier tray.

---

## Repository Structure

```text
raksha/                  # Embedded Raspberry Pi 3B+ runtime & hardware suite
  app.py                 # Entrypoint (Flask dashboard + autonomous mission loop)
  check_all.py           # Full self-check (Camera, SG90, HC-SR04, IMU, Motors, AI, DB)
  config.py              # GPIO mapping, pigpio PWM calibration, camera & AI thresholds
  motors.py              # pigpio DMA TB6612FNG driver + STBY safety interlock
  sensors.py             # SG90 sweep servo, 3-ping median HC-SR04 & MPU6050 IMU
  camera.py              # Picamera2 pipeline + R/B color fix + Smart Auto zoom
  ai_detection.py        # Offline YOLOv8n (128x128 ONNX) + YuNet survivor detector
  navigation.py          # Autonomous patrol, _wait_fresh_sweep() avoidance & target halt
  dashboard.py           # Flask Light UI routes, REST telemetry & MJPEG stream
  evidence_log.py        # Local SQLite event + timestamped JPEG evidence store
  models/                # Offline ONNX / Caffe weights (yolov8n_128, yunet, MobileNetSSD)
  tests/                 # Isolated subsystem checks (camera, servo, ultrasonic, detector, motors, mpu6050)
cad/                     # Printable 3D CAD models (tray.3mf)
docs/                    # Architecture diagrams, electrical schematics & CAD blueprints
```

---

## Quick Start (Raspberry Pi 3B+)

Refer to [`raksha/README.md`](raksha/README.md) and [`raksha/PIN_CONFIGURATION.txt`](raksha/PIN_CONFIGURATION.txt) for full GPIO pinout and dependencies:

```bash
cd raksha
python3 check_all.py      # Verify hardware, Edge AI models & SQLite DB (--mock for PC)
python3 app.py            # Launch telemetry dashboard at http://<pi-ip>:5000
```

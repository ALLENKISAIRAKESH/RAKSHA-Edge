<p align="center">
  <img src="raksha-edge-logo.jpg" alt="RAKSHA-Edge Logo" width="140" />
</p>

# RAKSHA-Edge Survivor Rover (`VK26-AU-PAI-0163`)

**Vishwakarma Awards 2026-27 | Track: Physical AI**

RAKSHA-Edge is an autonomous, 100% offline Edge AI tracked reconnaissance rover built to scout smoky, dark, GNSS-denied indoor debris environments and lock onto survivors before responders enter.

- **Working Prototype Video (2:22 HD)**: [Google Drive Demo Video](https://drive.google.com/file/d/10-DJ0JOrcGgcdaPNDHZzRHL7Lp16Hqio/view?usp=sharing) · [Compressed Local MP4](Presentation/RAKSHA-Edge_Stage3_Working_Prototype_Demo_Compressed.mp4)
- **Stage 3 Submission Deck (Final v2)**: [PPTX](Presentation/Vishwakarma%20Awards%202026-27%20Stage%203%20Submission%20-%20RAKSHA-Edge_v2.pptx) · [PDF](Presentation/Vishwakarma%20Awards%202026-27%20Stage%203%20Submission%20-%20RAKSHA-Edge_.pdf)
- **Engineering Drawings & CAD**: [20-Page Blueprint Packet (PDF)](Presentation/RAKSHA-Edge_Complete_Engineering_Drawings.pdf) · [3D Printable Tray CAD (`tray.3mf`)](cad/tray.3mf)

---

## Hardware & Edge AI Architecture

| Subsystem | Stage 3 Working Prototype | Stage 2 / Grand Finale Target |
| :--- | :--- | :--- |
| **Structure** | Hybrid **Creality Ender-3 V3 SE Hyper PLA** tracks/rollers (`284.8 g`) + **precision-cut rigid foam-sheet** upper shell (`240 × 100 × 90 mm` enclosure) | CNC/welded **6061-T6 aluminum** chassis (`500 × 400 × 180 mm`), `70 mm` tracked drive |
| **Compute** | **Raspberry Pi 3B+** running offline Linux, `Picamera2` (`1640×1232` wide FOV, `CAMERA_SWAP_RB = True`), Flask Light UI (`:5000`) | **NVIDIA Jetson Orin Nano 8GB** + **STM32G474RE** safety MCU |
| **Edge AI Vision** | Offline **`YOLOv8n` (`128×128` ONNX, conf `0.48`)** + **`YuNet` (`~27 ms`, conf `0.65`)** with 2-frame human lock (`0.65–1.10 s`) & SQLite JPEG snapshots | Dual **RGB + FLIR Lepton 3.5 thermal** fusion + multi-frame tracking |
| **Navigation & Safety** | `TB6612FNG` via `pigpio` hardware DMA PWM (`GPIO 12, 13`, `0.4 s` refresh), `SG90` pan servo (`GPIO 18`), `HC-SR04` 3-ping median (`GPIO 24/23` via `3.3V` ECHO divider), `MPU6050` IMU, `_wait_fresh_sweep()` turns (`75 cm` front / `60 cm` side), split `5V` compute + `3×18650` motor rail | **RPLIDAR S2** 2D SLAM + **u-blox ZED-F9P** GNSS + **SX1262 LoRa** + `25.6V` LiFePO4 BMS & hardware E-stop |

<p align="center">
  <img src="system%20architecture.png" alt="Stage 3 Hardware & Software Pipeline" width="48%" />
  <img src="docs/stage2_overall_architecture.png" alt="Stage 2 Overall Architecture" width="48%" />
</p>

---

## Prototype Build Gallery & CAD Blueprints

| Physical Rover (Hybrid PLA + Foam Shell) | Electronics Bench (`check_all.py`) | Ender-3 V3 SE Hyper PLA Print (`284.8 g`) |
| :---: | :---: | :---: |
| ![Prototype Rover](docs/prototype_rover.jpg) | ![Workbench Rig](docs/workbench_rig.jpg) | ![Ender-3 Print](docs/ender3_hyper_pla_print.jpg) |

- **Stage 3 Enclosure Blueprint (`240 × 100 × 90 mm`)**: [`docs/stage3_enclosure_blueprint.png`](docs/stage3_enclosure_blueprint.png)
- **Stage 2 3D CAD Orthographic & Exploded Views**: [`docs/stage2_3d_cad_views.png`](docs/stage2_3d_cad_views.png)
- **Printable Raspberry Pi / Power-Bank Tray Model**: [`cad/tray.3mf`](cad/tray.3mf)

---

## Repository Structure

```text
raksha/                  # Production Raspberry Pi 3B+ runtime & hardware suite
  app.py                 # Entrypoint (Flask dashboard + autonomous mission loop)
  check_all.py           # Full end-to-end check (Cam, SG90, HC-SR04, IMU, Motors, AI, DB)
  config.py              # GPIO pins, pigpio PWM speeds, camera R/B swap & AI thresholds
  motors.py              # pigpio DMA TB6612FNG driver + STBY safety interlock
  sensors.py             # SG90 sweep servo, 3-ping median HC-SR04 & MPU6050 IMU
  camera.py              # Picamera2 pipeline + R/B color correction + Smart Auto zoom
  ai_detection.py        # Offline YOLOv8n (128x128 ONNX) + YuNet crouching human detector
  navigation.py          # Autonomous patrol, _wait_fresh_sweep() avoidance & target halt
  dashboard.py           # Flask Light UI routes, REST status & MJPEG stream
  evidence_log.py        # Local SQLite event + timestamped JPEG evidence store
  models/                # Offline ONNX / Caffe weights (yolov8n_128, yunet, MobileNetSSD)
  tests/                 # Isolated subsystem checks (camera, servo, ultrasonic, detector, motors, mpu6050)
cad/                     # Printable 3D CAD files (tray.3mf)
docs/                    # Architecture diagrams, CAD blueprints & physical build photos
Presentation/            # Final Stage 3 deck (PPTX & PDF), 20-page CAD PDF & 2:22 demo MP4
```

---

## Quick Start on Raspberry Pi 3B+

See [`raksha/README.md`](raksha/README.md) and [`raksha/PIN_CONFIGURATION.txt`](raksha/PIN_CONFIGURATION.txt) for exact GPIO wiring and dependencies:

```bash
cd raksha
python3 check_all.py      # Full hardware + Edge AI + SQLite verification (use --mock on PC)
python3 app.py            # Start Flask Light UI at http://<pi-ip>:5000
```

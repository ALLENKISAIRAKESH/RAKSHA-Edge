# RAKSHA-Edge Survivor Rover (`VK26-AU-PAI-0163`)

**Vishwakarma Awards 2026-27 | Track: Physical AI**

RAKSHA-Edge is an autonomous offline Edge AI reconnaissance rover built for low-visibility, GNSS-denied indoor search & rescue scouting.

- **Working Prototype Video (2:22 HD)**: [Google Drive Demo Video](https://drive.google.com/file/d/10-DJ0JOrcGgcdaPNDHZzRHL7Lp16Hqio/view?usp=sharing) | [Compressed Local Copy](Presentation/RAKSHA-Edge_Stage3_Working_Prototype_Demo_Compressed.mp4)
- **Stage 3 Submission Deck**: [Vishwakarma Awards 2026-27 Stage 3 Submission - RAKSHA-Edge_v2.pptx](Presentation/Vishwakarma%20Awards%202026-27%20Stage%203%20Submission%20-%20RAKSHA-Edge_v2.pptx)
- **CAD & Engineering Drawings**: [RAKSHA-Edge_Complete_Engineering_Drawings.pdf](Presentation/RAKSHA-Edge_Complete_Engineering_Drawings.pdf)

---

## System Architecture & Hybrid Fabrication

![System Architecture](system%20architecture.png)

- **Mechanical Build**: Hybrid **Creality Ender-3 V3 SE Hyper PLA** tracks, rollers & mounts (`284.8 g`) paired with a **precision-cut rigid foam-sheet** upper protective armor shell.
- **Compute & Vision**: Raspberry Pi 3B+ (`Picamera2` `1640x1232` wide-FOV NoIR with `CAMERA_SWAP_RB = True`), Flask telemetry UI on port `5000`.
- **Edge AI Human Lock**: Offline `YOLOv8n` (`128x128` ONNX, conf `0.48`) + `YuNet` (`~27 ms`, conf `0.65`) with 2-frame confirmation (`0.65–1.10 s`) and local SQLite timestamped snapshot evidence.
- **Actuation & Sensing**:
  - `TB6612FNG` dual motor driver driven via `pigpio` hardware DMA PWM (`GPIO 12, 13`, `0.4 s` periodic refresh) over split `5V` compute + `3x18650` motor rails.
  - `SG90` pan servo (`GPIO 18`, `0.24 s` settle) + `HC-SR04` 3-ping median ultrasonic (`GPIO 24/23` via `3.3V` ECHO divider) + `MPU6050` IMU (`I2C`).
  - Sweep-gated autonomous turns (`_wait_fresh_sweep`), `75 cm` front / `60 cm` side stop thresholds, and instant web `EMERGENCY STOP`.

---

## Repository Layout

```text
raksha/                  # Production Raspberry Pi 3B+ package
  app.py                 # Entrypoint (Flask server + mission controller)
  check_all.py           # Full hardware + detector + DB end-to-end verification
  config.py              # GPIO pins, PWM speeds, camera & AI thresholds
  motors.py              # pigpio DMA TB6612FNG driver & STBY control
  sensors.py             # SG90 sweep servo, 3-ping median HC-SR04 & MPU6050
  camera.py              # Picamera2 pipeline + R/B color fix + Smart Auto zoom
  ai_detection.py        # Offline YOLOv8n (128x128 ONNX) + YuNet survivor detector
  navigation.py          # Autonomous patrol, sweep-gated avoidance & target halt
  dashboard.py           # Flask Light UI routes & live MJPEG feed
  evidence_log.py        # SQLite event & JPEG evidence logger
  models/                # Offline ONNX / Caffe models (YOLOv8n, YuNet, MobileNetSSD)
  tests/                 # Isolated hardware subsystem tests
Presentation/            # Stage 3 deck (v2), CAD PDF & compressed 2:22 demo video
```

---

## Quick Start on Raspberry Pi 3B+

See [`raksha/README.md`](raksha/README.md) and [`raksha/PIN_CONFIGURATION.txt`](raksha/PIN_CONFIGURATION.txt) for full wiring and Pi setup commands:

```bash
cd raksha
python3 check_all.py      # Verify Camera, SG90, HC-SR04, MPU6050, Motors, AI & DB
python3 app.py            # Launch Flask UI at http://<pi-ip>:5000
```

# RAKSHA (`raksha`) — Final Production Package

Clean, ready-to-run package containing:
- **Full rover + Light UI dashboard**: `app.py`
- **All-parts check**: `check_all.py`
- **Individual part checks**: `tests/camera.py`, `tests/servo.py`, `tests/ultrasonic.py`, `tests/detector.py`, `tests/motors.py`, `tests/mpu6050.py`
- **Wiring map**: `PIN_CONFIGURATION.txt`

---

## 1. Update Code on Raspberry Pi (from Windows PowerShell)

```powershell
cd r:\RAKSHA-Edge
scp -r .\raksha allen@10.118.174.232:~/
ssh allen@10.118.174.232
```

*(Replace `10.118.174.232` with your Pi IP if your hotspot assigns a new IP.)*

---

## 2. First-Time Pi Dependencies (run once on Pi)

```bash
sudo apt update
sudo apt install -y python3-flask python3-gpiozero python3-smbus2 python3-opencv opencv-data python3-picamera2 rpicam-apps i2c-tools
sudo raspi-config nonint do_i2c 0
```

---

## 3. Individual Part Test Commands (on Pi SSH)

```bash
cd ~/raksha
python3 tests/camera.py       # Test Pi Camera (full-FOV + backend)
python3 tests/servo.py        # Test SG90 Left / Center / Right sweep
python3 tests/ultrasonic.py   # Test HC-SR04 live distance (cm)
python3 tests/detector.py     # Test OpenCV Human & Object detector
python3 tests/motors.py       # Test Motors F/L/R/B (LIFT WHEELS FIRST!)
python3 tests/mpu6050.py      # Test optional MPU6050 tilt sensor
```

---

## 4. Full All-Parts Check & 5-Second Rover Test

```bash
cd ~/raksha
python3 check_all.py            # Check all sensors, camera, SG90, detector, DB & UI
python3 check_all.py --test-5s  # 5-second forward rover test (clear floor / lifted wheels)
```

*(On a PC without Pi hardware, run `python check_all.py --mock`.)*

---

## 5. Run Final Product (Rover + Web Dashboard)

```bash
cd ~/raksha
python3 app.py
```

Open in Chrome on your laptop/phone:
**`http://10.118.174.232:5000`**

Dashboard controls:
- **`5s TEST RUN`** → Safe 5-second test patrol
- **`START MISSION`** → Continuous land patrol (SG90 sweeps & avoids obstacles; locks onto person if found)
- **`STOP MISSION`** / **`EMERGENCY STOP`** → Immediate stop
- **`↻ 0°`** / **`Color Fix`** / **`Smart Auto`** → Live camera rotation, NoIR color balance, and smart zoom

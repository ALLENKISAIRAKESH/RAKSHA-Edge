"""
Diagnostic & self-test script for RAKSHA-Edge (SG90 Servo + HC-SR04 + Pi Camera).

Usage on Raspberry Pi 3B+:
    python3 hardware_check.py

Usage on a development PC without hardware:
    python hardware_check.py --mock
"""

import argparse
from html.parser import HTMLParser
import os
import shutil
import sys
import tempfile
import time

import config
from evidence_log import EvidenceLogger
from motors import MotorController
import navigation
import sensors


def check_html():
    html_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "templates", "index.html")
    with open(html_path, "r", encoding="utf-8") as f:
        HTMLParser().feed(f.read())
    print("[PASS] Light UI dashboard template parsed cleanly:", html_path)


def run_mock_check():
    print("Running RAKSHA-Edge (SG90) in --mock mode...")
    check_html()

    orig_settle = config.SERVO_SETTLE_SECONDS
    orig_interval = config.SERVO_SCAN_INTERVAL_SECONDS
    orig_watchdog = config.COMMS_WATCHDOG_SECONDS
    orig_motor_en = config.MOTOR_HARDWARE_ENABLED
    orig_auto = config.AUTO_MODE_DEFAULT
    config.SERVO_SETTLE_SECONDS = 0.02
    config.SERVO_SCAN_INTERVAL_SECONDS = 0.02
    config.COMMS_WATCHDOG_SECONDS = 0.5
    config.MOTOR_HARDWARE_ENABLED = False
    config.AUTO_MODE_DEFAULT = False

    class FakeDist:
        def __init__(self, **kw):
            self.vals = [1.2, 0.9, 1.2, 0.35]
            self.i = 0

        @property
        def distance(self):
            v = self.vals[self.i % len(self.vals)]
            self.i += 1
            return v

        def close(self):
            pass

    class FakeServo:
        def __init__(self, pin, initial_value=0.0, **kw):
            self.value = initial_value

        def detach(self):
            pass

        def close(self):
            pass

    sensors.DistanceSensor = FakeDist
    sensors.Servo = FakeServo

    tmp = tempfile.mkdtemp()
    sm = None
    nav = None
    logger = None
    motors = None
    try:
        sm = sensors.SensorManager()
        time.sleep(0.35)
        snap = sm.snapshot()
        assert snap["servo_status"] == "ONLINE", snap
        assert snap["ultrasonic_status"] == "ONLINE", snap
        assert snap["scan_distances_cm"]["center"] is not None, snap
        print("[PASS] SG90 + HC-SR04 sweep:", snap["scan_distances_cm"])

        logger = EvidenceLogger(base_dir=tmp)
        motors = MotorController()
        assert motors.get_mode() == "STOP (MOTORS DISABLED)"
        print("[PASS] MotorController safe default:", motors.get_mode())

        class FakeCam:
            def get_jpeg(self):
                return b"mock-jpeg"

            def get_annotated_jpeg_with_seq(self, boxes=None):
                return b"mock-jpeg", 1

        class FakeDet:
            def __init__(self):
                self.d = {
                    "status": "READY",
                    "human_detected": False,
                    "verified_survivor": False,
                    "human_count": 0,
                }

            def snapshot(self):
                return dict(self.d)

            def get_boxes(self):
                return []

        class FakeNavMotors:
            def __init__(self):
                self.enabled = True
                self.mode = "STOP"

            def stop(self):
                self.mode = "STOP"

            def forward(self, s):
                self.mode = "FORWARD"

            def turn_left(self, s):
                self.mode = "TURN_LEFT"

            def turn_right(self, s):
                self.mode = "TURN_RIGHT"

            def get_mode(self):
                return self.mode

        fm = FakeNavMotors()
        fd = FakeDet()
        fc = FakeCam()
        nav = navigation.NavigationController(sm, fd, fm, fc, logger=logger)
        time.sleep(0.25)
        assert nav.snapshot()["state"] == "READY", nav.snapshot()
        nav.start_mission()
        time.sleep(0.22)
        assert fm.get_mode() in ("FORWARD", "TURN_LEFT", "TURN_RIGHT"), nav.snapshot()
        fd.d = {
            "status": "READY",
            "human_detected": True,
            "verified_survivor": True,
            "human_count": 1,
        }
        time.sleep(0.22)
        assert fm.get_mode() == "STOP", nav.snapshot()
        evts = logger.recent_events(10)
        assert any(e["event_type"] == "SURVIVOR_DETECTED" for e in evts), evts
        print("[PASS] Navigation state machine & SQLite event log verified.")
    finally:
        if nav:
            nav.close()
        if motors:
            motors.close()
        if sm:
            sm.close()
        if logger:
            logger.close()
        shutil.rmtree(tmp, ignore_errors=True)
        config.SERVO_SETTLE_SECONDS = orig_settle
        config.SERVO_SCAN_INTERVAL_SECONDS = orig_interval
        config.COMMS_WATCHDOG_SECONDS = orig_watchdog
        config.MOTOR_HARDWARE_ENABLED = orig_motor_en
        config.AUTO_MODE_DEFAULT = orig_auto


def run_hardware_check():
    print("Running RAKSHA-Edge (SG90) Raspberry Pi hardware check...")
    check_html()

    from camera import CameraManager
    from ai_detection import HumanDetector

    cam = CameraManager()
    det = HumanDetector()
    det.start(cam)
    sm = sensors.SensorManager()
    motors = MotorController()
    tmp = tempfile.mkdtemp()
    logger = EvidenceLogger(base_dir=tmp)

    all_ok = True
    try:
        print("Warming up Pi Camera and sweeping SG90 servo (3.5 seconds)...")
        seen_positions = []
        for _ in range(14):
            time.sleep(0.25)
            pos = sm.snapshot().get("servo_position")
            if pos and (not seen_positions or seen_positions[-1] != pos):
                seen_positions.append(pos)

        jpg = cam.get_jpeg()
        if jpg:
            print(f"[PASS] Pi Camera ({cam.backend}): captured {len(jpg)} byte JPEG frame.")
        else:
            print(f"[FAIL] Pi Camera offline: {cam.error}")
            all_ok = False

        snap = sm.snapshot()
        if snap["servo_status"] == "ONLINE":
            print(f"[PASS] SG90 Servo online (GPIO{config.SERVO_PIN}, sweep={seen_positions}).")
        else:
            print(f"[FAIL] SG90 Servo offline: {snap['errors'].get('servo')}")
            all_ok = False

        if snap["ultrasonic_status"] == "ONLINE":
            print(f"[PASS] HC-SR04 Ultrasonic online: scan={snap['scan_distances_cm']}")
        else:
            print(f"[FAIL] HC-SR04 Ultrasonic offline: {snap['errors'].get('ultrasonic')}")
            all_ok = False

        if snap["mpu6050_status"] == "ONLINE":
            print(f"[PASS] MPU6050 online: tilt={snap['tilt_degrees']} deg")
        else:
            tag = "[FAIL]" if getattr(config, "MPU6050_REQUIRED", False) else "[INFO]"
            print(f"{tag} MPU6050 not detected (optional={not getattr(config, 'MPU6050_REQUIRED', False)}): {snap['errors'].get('mpu6050')}")
            if getattr(config, "MPU6050_REQUIRED", False):
                all_ok = False

        dsnap = det.snapshot()
        if dsnap["status"] == "READY":
            print(f"[PASS] OpenCV HOG detector ready (detected={dsnap['human_detected']}, count={dsnap['human_count']}).")
        else:
            print(f"[FAIL] OpenCV HOG detector unavailable: {dsnap.get('error')}")
            all_ok = False

        print(f"[INFO] Motors: enabled={motors.enabled}, mode={motors.get_mode()}")
        logger.log_event("SELF_TEST", "Hardware check complete", snap["distance_cm"], snap["tilt_degrees"], dsnap["human_count"], jpg)
        print(f"[PASS] SQLite event logger working ({len(logger.recent_events(5))} test event logged).")
    finally:
        det.close()
        sm.close()
        motors.close()
        cam.close()
        logger.close()
        shutil.rmtree(tmp, ignore_errors=True)

    if not all_ok:
        sys.exit(1)
    print("All required Pi 3B+ components passed!")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mock", action="store_true", help="Run offline mock verification without Pi hardware")
    parser.add_argument("--test-motors", action="store_true", help="Pulse motors briefly (LIFT WHEELS FIRST)")
    parser.add_argument("--test-5s", action="store_true", help="Drive rover forward for 5 seconds then stop")
    args = parser.parse_args()
    if args.mock:
        run_mock_check()
    elif args.test_5s:
        config.MOTOR_HARDWARE_ENABLED = True
        m = MotorController()
        print("5-second rover test:", "enabled=" + str(m.enabled), "error=" + str(m.error))
        if m.enabled:
            try:
                m.forward(config.AUTO_SPEED)
                for sec in range(5, 0, -1):
                    print(f"Running forward... {sec}s left", flush=True)
                    time.sleep(1.0)
            finally:
                m.close()
            print("5-second rover test complete (STOP).")
        else:
            sys.exit(1)
    elif args.test_motors:
        config.MOTOR_HARDWARE_ENABLED = True
        m = MotorController()
        print("Motor init:", "enabled=" + str(m.enabled), "error=" + str(m.error))
        if m.enabled:
            try:
                print("Spinning FORWARD for 1.2s (wheels should be lifted)...")
                m.forward(config.AUTO_SPEED)
                time.sleep(1.2)
                print("Turning LEFT for 0.8s...")
                m.turn_left(config.TURN_SPEED)
                time.sleep(0.8)
            finally:
                m.close()
            print("Motor bench test complete.")
        else:
            sys.exit(1)
    else:
        run_hardware_check()

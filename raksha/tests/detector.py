"""Individual Camera + OpenCV Object/Human Detector test (~5 seconds)."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ai_detection import HumanDetector
from camera import CameraManager


def main():
    print("Testing Camera + Object/Human Detector (stand in front of camera)...")
    cam = CameraManager()
    det = HumanDetector()
    det.start(cam)
    try:
        time.sleep(1.5)
        for i in range(1, 6):
            time.sleep(0.8)
            snap = det.snapshot()
            print(
                f"  [{i}/5] status={snap['status']} | detectors={snap.get('detectors')} "
                f"| person={snap['human_detected']} (count={snap['human_count']}) "
                f"| object={snap.get('object_detected')}"
            )
        if det.snapshot()["status"] == "READY":
            print("[PASS] Detector running cleanly.")
        else:
            print("[FAIL] Detector unavailable:", det.snapshot().get("error"))
            sys.exit(1)
    finally:
        det.close()
        cam.close()


if __name__ == "__main__":
    main()

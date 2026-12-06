"""Individual Pi Camera test: captures frames and checks backend + FOV."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from camera import CameraManager


def main():
    print("Testing Pi Camera...")
    cam = CameraManager()
    try:
        time.sleep(2.0)
        snap = cam.snapshot()
        jpg = cam.get_jpeg()
        if jpg:
            print(f"[PASS] Camera {snap['backend']} ONLINE | FOV={snap['fov_mode']} | {len(jpg)} bytes")
        else:
            print(f"[FAIL] Camera offline: {snap.get('error')}")
            sys.exit(1)
    finally:
        cam.close()


if __name__ == "__main__":
    main()

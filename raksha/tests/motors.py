"""Individual TB6612FNG Motor test (LIFT ROVER WHEELS OFF THE GROUND FIRST!)."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config
from motors import MotorController


def main():
    print("Testing TB6612FNG Motors (MAKE SURE WHEELS ARE LIFTED!)...")
    config.MOTOR_HARDWARE_ENABLED = True
    m = MotorController()
    if not m.enabled:
        print("[FAIL] Motor init error:", m.error)
        sys.exit(1)
    try:
        actions = [
            ("FORWARD", lambda: m.forward(config.AUTO_SPEED), 1.2),
            ("TURN_LEFT", lambda: m.turn_left(config.TURN_SPEED), 0.8),
            ("TURN_RIGHT", lambda: m.turn_right(config.TURN_SPEED), 0.8),
            ("REVERSE", lambda: m.backward(config.AUTO_SPEED), 0.8),
        ]
        for name, fn, dur in actions:
            print(f" -> {name} ({dur}s)")
            fn()
            time.sleep(dur)
            m.stop()
            time.sleep(0.3)
        print("[PASS] Motor test complete.")
    finally:
        m.close()


if __name__ == "__main__":
    main()

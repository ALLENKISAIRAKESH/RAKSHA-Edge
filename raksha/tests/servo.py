"""Individual SG90 Servo sweep test: sweeps center -> left -> center -> right -> center."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config


def main():
    print(f"Testing SG90 Servo on GPIO{config.SERVO_PIN}...")
    from gpiozero import Servo

    min_pw = float(getattr(config, "SERVO_MIN_PULSE_MS", 0.6)) / 1000.0
    max_pw = float(getattr(config, "SERVO_MAX_PULSE_MS", 2.4)) / 1000.0
    servo = Servo(
        config.SERVO_PIN,
        initial_value=config.SERVO_CENTER_VALUE,
        min_pulse_width=min_pw,
        max_pulse_width=max_pw,
    )
    try:
        steps = [
            ("CENTER", config.SERVO_CENTER_VALUE),
            ("LEFT", config.SERVO_LEFT_VALUE),
            ("CENTER", config.SERVO_CENTER_VALUE),
            ("RIGHT", config.SERVO_RIGHT_VALUE),
            ("CENTER", config.SERVO_CENTER_VALUE),
        ]
        for label, val in steps:
            print(f" -> Moving SG90 to {label} ({val})")
            servo.value = val
            time.sleep(0.75)
        print("[PASS] SG90 servo sweep complete.")
    finally:
        try:
            servo.value = config.SERVO_CENTER_VALUE
            time.sleep(0.2)
            servo.detach()
        except Exception:
            pass
        servo.close()


if __name__ == "__main__":
    main()

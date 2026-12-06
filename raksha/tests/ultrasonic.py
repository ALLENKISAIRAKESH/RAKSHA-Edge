"""Individual HC-SR04 Ultrasonic test: reads 10 live distance samples in cm."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config
from sensors import _PulseUltrasonic


def probe_pair(trig, echo, tries=3):
    us = _PulseUltrasonic(trig, echo, max_distance_cm=300.0)
    try:
        for _ in range(tries):
            dist, err = us.read_cm()
            if dist is not None:
                return dist
            time.sleep(0.08)
        return None
    finally:
        us.close()


def main():
    print(f"Testing HC-SR04 Ultrasonic (TRIG=GPIO{config.ULTRASONIC_TRIGGER}, ECHO=GPIO{config.ULTRASONIC_ECHO})...")
    us = _PulseUltrasonic(config.ULTRASONIC_TRIGGER, config.ULTRASONIC_ECHO, max_distance_cm=300.0)
    ok_count = 0
    try:
        print(f"  ECHO idle state: {int(us._echo.is_active)} (should be 0)")
        for i in range(1, 11):
            dist, err = us.read_cm()
            if dist is not None:
                ok_count += 1
                print(f"  [{i}/10] Distance: {dist} cm")
            else:
                print(f"  [{i}/10] Read error: {err}")
            time.sleep(0.3)
    finally:
        us.close()

    if ok_count > 0:
        print(f"[PASS] Ultrasonic working ({ok_count}/10 valid readings).")
        return

    print("\nScanning nearby GPIO pin pairs in case TRIG/ECHO are on different pins...")
    safe_pins = [23, 24, 14, 15, 17, 27, 22]
    pin_names = {
        14: "Pin 8", 15: "Pin 10", 17: "Pin 11",
        27: "Pin 13", 22: "Pin 15", 23: "Pin 16", 24: "Pin 18",
    }
    for t in safe_pins:
        for e in safe_pins:
            if t == e:
                continue
            d = probe_pair(t, e, tries=2)
            if d is not None:
                print(f"[FOUND] Ultrasonic responded on TRIG=GPIO{t} ({pin_names[t]}), ECHO=GPIO{e} ({pin_names[e]}) -> {d} cm!")
                print("Update ULTRASONIC_TRIGGER / ULTRASONIC_ECHO in config.py or move wires to GPIO23 (Pin 16) & GPIO24 (Pin 18).")
                sys.exit(1)

    print("[FAIL] No valid ultrasonic readings on GPIO23/24 or nearby pins.")
    print("Check: VCC -> Pin 2/4 (5V), GND -> Pin 6 (GND), TRIG -> Pin 16 (GPIO23), ECHO -> Pin 18 (GPIO24, via divider if used).")
    sys.exit(1)


if __name__ == "__main__":
    main()

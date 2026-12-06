"""Individual MPU6050 I2C tilt sensor test (optional hardware)."""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config


def main():
    print(f"Testing MPU6050 on I2C bus 1 (addr=0x{config.MPU6050_ADDRESS:02x})...")
    try:
        from smbus2 import SMBus
    except Exception as e:
        print("[FAIL] smbus2 unavailable:", e)
        sys.exit(1)

    bus = None
    try:
        bus = SMBus(1)
        bus.write_byte_data(config.MPU6050_ADDRESS, 0x6B, 0)
        time.sleep(0.1)

        def signed(h, l):
            v = (h << 8) | l
            return v - 65536 if v > 32767 else v

        for i in range(1, 6):
            data = bus.read_i2c_block_data(config.MPU6050_ADDRESS, 0x3B, 14)
            ax, ay, az = signed(data[0], data[1]), signed(data[2], data[3]), signed(data[4], data[5])
            roll = math.degrees(math.atan2(ay, az))
            pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
            tilt = round(max(abs(roll), abs(pitch)), 1)
            print(f"  [{i}/5] Tilt: {tilt} deg (roll={roll:.1f}, pitch={pitch:.1f})")
            time.sleep(0.4)
        print("[PASS] MPU6050 working cleanly.")
    except Exception as e:
        print("[INFO] MPU6050 not detected:", e)
        sys.exit(1)
    finally:
        if bus is not None:
            bus.close()


if __name__ == "__main__":
    main()

import math
import threading
import time

try:
    from gpiozero import DistanceSensor, DigitalOutputDevice, DigitalInputDevice, Servo
except Exception:
    DistanceSensor = None
    DigitalOutputDevice = None
    DigitalInputDevice = None
    Servo = None

try:
    from smbus2 import SMBus
except Exception:
    SMBus = None

import config


class _PulseUltrasonic:
    """
    Direct HC-SR04 trigger/echo pulse timer using gpiozero DigitalOutputDevice
    and DigitalInputDevice. Avoids pigpio/queue_len blocking on Pi 3B+.
    """

    def __init__(self, trigger_pin, echo_pin, max_distance_cm=300.0):
        self._trig = DigitalOutputDevice(trigger_pin, initial_value=False)
        self._echo = DigitalInputDevice(echo_pin, pull_up=False)
        self._max_cm = float(max_distance_cm)
        self._timeout_s = max(0.025, (self._max_cm * 2.0) / 34300.0 + 0.008)

    def read_cm(self):
        self._trig.off()
        time.sleep(0.000005)
        self._trig.on()
        time.sleep(0.000012)
        self._trig.off()

        deadline = time.perf_counter() + 0.025
        while not self._echo.is_active:
            if time.perf_counter() > deadline:
                return None, "No echo start (check HC-SR04 5V/GND/TRIG/ECHO)"

        t_start = time.perf_counter()
        end_deadline = t_start + self._timeout_s
        while self._echo.is_active:
            if time.perf_counter() > end_deadline:
                # Echo started and lasted past max_cm -> open clear space (>3m)
                return self._max_cm, None

        elapsed = time.perf_counter() - t_start
        dist_cm = round((elapsed * 34300.0) / 2.0, 1)
        if dist_cm < 1.5:
            return 2.0, None
        if dist_cm > self._max_cm:
            return self._max_cm, None
        return dist_cm, None

    def close(self):
        try:
            self._trig.off()
            self._trig.close()
        except Exception:
            pass
        try:
            self._echo.close()
        except Exception:
            pass


class SensorManager:
    """
    Manages the HC-SR04 ultrasonic sensor mounted on an SG90 pan servo,
    together with the optional MPU6050 IMU over I2C.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.distance = None
        self.scan_distances = {"left": None, "center": None, "right": None}
        self.scan_times = {"left": 0.0, "center": 0.0, "right": 0.0}
        self.servo_position = None
        self.tilt = None
        self.accel = None
        self.gyro = None
        self.ultrasonic_ok = False
        self.servo_ok = False
        self.mpu_ok = False
        self.last_update = None
        self.errors = {}

        self._distance_sensor = None
        self._pulse_sensor = None
        self._servo = None
        self._pwm_factory = None
        self._bus = None
        self._us_busy = False
        self._us_miss_count = 0
        self._person_locked = False
        self._person_cx = 0.5
        self._person_seen_ts = 0.0
        self._last_locked_servo_val = None
        self._center_focus = False
        self._stop = threading.Event()

        try:
            # If tests monkeypatched DistanceSensor to a custom fake, honor it;
            # on real hardware prefer direct _PulseUltrasonic for reliable Pi 3B+ reads.
            if DistanceSensor is not None and getattr(DistanceSensor, "__module__", "").startswith("gpiozero") is False:
                self._distance_sensor = DistanceSensor(
                    echo=config.ULTRASONIC_ECHO,
                    trigger=config.ULTRASONIC_TRIGGER,
                    max_distance=3.0,
                    queue_len=1,
                    partial=True,
                )
                self.ultrasonic_ok = True
            elif DigitalOutputDevice is not None and DigitalInputDevice is not None:
                self._pulse_sensor = _PulseUltrasonic(
                    config.ULTRASONIC_TRIGGER,
                    config.ULTRASONIC_ECHO,
                    max_distance_cm=300.0,
                )
                self.ultrasonic_ok = True
            elif DistanceSensor is not None:
                self._distance_sensor = DistanceSensor(
                    echo=config.ULTRASONIC_ECHO,
                    trigger=config.ULTRASONIC_TRIGGER,
                    max_distance=3.0,
                    queue_len=1,
                    partial=True,
                )
                self.ultrasonic_ok = True
            else:
                raise RuntimeError("gpiozero unavailable")
        except Exception as e:
            self.errors["ultrasonic"] = str(e)

        try:
            if Servo is None:
                raise RuntimeError("gpiozero Servo unavailable")
            min_pw = float(getattr(config, "SERVO_MIN_PULSE_MS", 0.6)) / 1000.0
            max_pw = float(getattr(config, "SERVO_MAX_PULSE_MS", 2.4)) / 1000.0
            if getattr(Servo, "__module__", "").startswith("gpiozero") and hasattr(config, "get_pwm_pin_factory"):
                self._pwm_factory = config.get_pwm_pin_factory()
            servo_kw = {"pin_factory": self._pwm_factory} if self._pwm_factory is not None else {}
            self._servo = Servo(
                config.SERVO_PIN,
                initial_value=config.SERVO_CENTER_VALUE,
                min_pulse_width=min_pw,
                max_pulse_width=max_pw,
                **servo_kw,
            )
            self.servo_position = "center"
            self.servo_ok = True
        except Exception as e:
            self.errors["servo"] = str(e)

        try:
            if SMBus is None:
                raise RuntimeError("smbus2 unavailable")
            self._bus = SMBus(1)
            self._bus.write_byte_data(config.MPU6050_ADDRESS, 0x6B, 0)
            time.sleep(0.1)
            self.mpu_ok = True
        except Exception as e:
            self.errors["mpu6050"] = str(e)

        self._scan_thread = threading.Thread(target=self._scan_loop, daemon=True)
        self._mpu_thread = threading.Thread(target=self._mpu_loop, daemon=True)
        self._scan_thread.start()
        self._mpu_thread.start()

    def _read_mpu(self):
        addr = config.MPU6050_ADDRESS
        data = self._bus.read_i2c_block_data(addr, 0x3B, 14)

        def signed(h, l):
            v = (h << 8) | l
            return v - 65536 if v > 32767 else v

        ax, ay, az = signed(data[0], data[1]), signed(data[2], data[3]), signed(data[4], data[5])
        gx, gy, gz = signed(data[8], data[9]), signed(data[10], data[11]), signed(data[12], data[13])
        roll = math.degrees(math.atan2(ay, az))
        pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
        return {"x": ax, "y": ay, "z": az}, {"x": gx, "y": gy, "z": gz}, max(abs(roll), abs(pitch))

    def _mpu_loop(self):
        while not self._stop.is_set():
            if self._bus is not None:
                try:
                    accel, gyro, tilt = self._read_mpu()
                    with self.lock:
                        self.accel = accel
                        self.gyro = gyro
                        if self.tilt is None:
                            self.tilt = tilt
                        else:
                            self.tilt = round(0.25 * tilt + 0.75 * self.tilt, 2)
                        self.mpu_ok = True
                        self.last_update = time.time()
                        self.errors.pop("mpu6050", None)
                except Exception as e:
                    with self.lock:
                        self.accel = None
                        self.gyro = None
                        self.tilt = None
                        self.mpu_ok = False
                        self.last_update = time.time()
                        self.errors["mpu6050"] = str(e)
            self._stop.wait(0.15)

    def _read_distance_cm(self):
        if self._pulse_sensor is not None:
            # Take median of 3 spaced samples (min if 2) to reject ringing/outliers
            samples = []
            last_err = None
            for i in range(3):
                d, err = self._pulse_sensor.read_cm()
                if d is not None:
                    samples.append(d)
                elif err:
                    last_err = err
                if i < 2:
                    if self._stop.wait(0.032):
                        break
            if samples:
                samples.sort()
                mid = samples[1] if len(samples) >= 3 else samples[0]
                return mid, True, None
            return None, False, last_err or "No echo reading"

        if self._distance_sensor is None:
            return None, False, None
        if self._us_busy:
            return None, False, "Ultrasonic sensor busy (check ECHO/TRIG wiring)"
        result = [None, False, None]
        self._us_busy = True

        def _worker():
            try:
                time.sleep(0.03)
                samples = []
                for k in range(3):
                    raw = self._distance_sensor.distance
                    if raw is not None:
                        samples.append(round(raw * 100, 1))
                    if k < 2:
                        time.sleep(0.035)
                if not samples:
                    result[2] = "No echo reading"
                else:
                    samples.sort()
                    result[0] = samples[1] if len(samples) >= 3 else samples[0]
                    result[1] = True
            except Exception as e:
                result[2] = str(e)
            finally:
                self._us_busy = False

        t = threading.Thread(target=_worker, daemon=True)
        t.start()
        t.join(timeout=0.55)
        if t.is_alive():
            return None, False, "Ultrasonic read timed out (check ECHO/TRIG wiring)"
        return result[0], result[1], result[2]

    def set_person_target(self, detected, cx_norm=None):
        """
        When a person is detected, stop periodic sweeping and lock the SG90
        servo onto the person's horizontal direction. Resumes sweeping after
        SERVO_LOCK_HOLD_SECONDS with no person detected.
        """
        now = time.time()
        hold_sec = float(getattr(config, "SERVO_LOCK_HOLD_SECONDS", 1.5))
        with self.lock:
            if detected:
                self._person_locked = True
                self._person_seen_ts = now
                if cx_norm is not None:
                    self._person_cx = max(0.0, min(1.0, float(cx_norm)))
            elif self._person_locked and (now - self._person_seen_ts) > hold_sec:
                self._person_locked = False
                self._last_locked_servo_val = None

    def set_center_focus(self, enabled):
        """Point SG90 forward while rotating to find an open route quickly."""
        with self.lock:
            self._center_focus = bool(enabled)

    def clear_side_scans(self):
        """Clear old left/right distances after a turn or U-turn."""
        with self.lock:
            self.scan_distances["left"] = None
            self.scan_distances["right"] = None
            self.scan_times["left"] = 0.0
            self.scan_times["right"] = 0.0

    def _angle_for_person(self, cx_norm):
        offset = (float(cx_norm) - 0.5) * 2.0
        gain = float(getattr(config, "SERVO_TRACK_GAIN", 0.85))
        c = float(config.SERVO_CENTER_VALUE)
        l = float(config.SERVO_LEFT_VALUE)
        r = float(config.SERVO_RIGHT_VALUE)
        if offset < 0:
            val = c + abs(offset) * gain * (l - c)
            pos = "left" if abs(offset) > 0.25 else "center"
        else:
            val = c + abs(offset) * gain * (r - c)
            pos = "right" if abs(offset) > 0.25 else "center"
        return max(-1.0, min(1.0, val)), pos

    def _scan_loop(self):
        sweep = [
            ("center", config.SERVO_CENTER_VALUE),
            ("left", config.SERVO_LEFT_VALUE),
            ("center", config.SERVO_CENTER_VALUE),
            ("right", config.SERVO_RIGHT_VALUE),
        ]
        idx = 0
        while not self._stop.is_set():
            with self.lock:
                locked = self._person_locked
                pcx = self._person_cx
                center_focus = self._center_focus

            if locked:
                target, pos = self._angle_for_person(pcx)
                if self._servo is not None:
                    try:
                        moved = (
                            self._last_locked_servo_val is None
                            or abs(target - self._last_locked_servo_val) > 0.04
                        )
                        if moved:
                            self._servo.value = target
                            self._last_locked_servo_val = target
                            with self.lock:
                                self.servo_position = pos
                                self.servo_ok = True
                                self.errors.pop("servo", None)
                            if self._stop.wait(0.25):
                                break
                            if getattr(config, "SERVO_DETACH_ON_HOLD", True):
                                self._servo.value = None
                        else:
                            with self.lock:
                                self.servo_position = pos
                                self.servo_ok = True
                                self.errors.pop("servo", None)
                    except Exception as e:
                        with self.lock:
                            self.servo_ok = False
                            self.errors["servo"] = str(e)
                else:
                    pos = "center"
            else:
                self._last_locked_servo_val = None
                if center_focus:
                    pos, target = ("center", config.SERVO_CENTER_VALUE)
                else:
                    pos, target = sweep[idx % len(sweep)]
                    idx += 1

                if self._servo is not None:
                    try:
                        need_move = (not center_focus) or (self.servo_position != "center")
                        if need_move:
                            self._servo.value = max(-1.0, min(1.0, float(target)))
                        with self.lock:
                            self.servo_position = pos
                            self.servo_ok = True
                            self.errors.pop("servo", None)
                        if need_move:
                            if self._stop.wait(config.SERVO_SETTLE_SECONDS):
                                break
                            if getattr(config, "SERVO_DETACH_ON_HOLD", True):
                                self._servo.value = None
                            if self._stop.wait(0.025):
                                break
                    except Exception as e:
                        with self.lock:
                            self.servo_ok = False
                            self.errors["servo"] = str(e)
                else:
                    pos = "center"

            dist, ok, err = self._read_distance_cm()
            with self.lock:
                self.last_update = time.time()
                if self._pulse_sensor is not None or self._distance_sensor is not None:
                    if ok:
                        self._us_miss_count = 0
                        self.ultrasonic_ok = True
                        self.scan_distances[pos] = dist
                        self.scan_times[pos] = self.last_update
                        if locked or pos == "center":
                            self.distance = dist
                        self.errors.pop("ultrasonic", None)
                    else:
                        self._us_miss_count += 1
                        if self._us_miss_count >= 10:
                            self.ultrasonic_ok = False
                            self.scan_distances[pos] = None
                            if locked or pos == "center":
                                self.distance = None
                            if err:
                                self.errors["ultrasonic"] = err

            wait_sec = 0.15 if locked else config.SERVO_SCAN_INTERVAL_SECONDS
            if self._stop.wait(wait_sec):
                break

    def snapshot(self):
        with self.lock:
            return {
                "distance_cm": self.distance,
                "scan_distances_cm": dict(self.scan_distances),
                "scan_times": dict(self.scan_times),
                "tilt_degrees": round(self.tilt, 1) if self.tilt is not None else None,
                "accelerometer": self.accel,
                "gyroscope_raw": self.gyro,
                "ultrasonic_status": "ONLINE" if self.ultrasonic_ok else "OFFLINE",
                "servo_status": "ONLINE" if self.servo_ok else "OFFLINE",
                "servo_position": self.servo_position,
                "servo_locked": self._person_locked,
                "mpu6050_status": "ONLINE" if self.mpu_ok else "OFFLINE",
                "last_update": self.last_update,
                "errors": dict(self.errors),
            }

    def close(self):
        self._stop.set()
        for t in (self._scan_thread, self._mpu_thread):
            if t and t.is_alive():
                t.join(timeout=1.5)
        if self._servo is not None:
            try:
                self._servo.value = config.SERVO_CENTER_VALUE
                time.sleep(0.1)
                self._servo.detach()
            except Exception:
                pass
            try:
                self._servo.close()
            except Exception:
                pass
        if self._pulse_sensor is not None:
            self._pulse_sensor.close()
        if self._distance_sensor is not None:
            self._distance_sensor.close()
        if self._bus is not None:
            self._bus.close()
        if self._pwm_factory is not None:
            try:
                self._pwm_factory.close()
            except Exception:
                pass

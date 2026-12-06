import threading
import time
import config


class MotorController:
    """
    TB6612FNG differential motor controller with conservative speed cap.
    Motors remain disabled until MOTOR_HARDWARE_ENABLED = True in config.py.
    """

    def __init__(self):
        self.enabled = False
        self.error = None
        self.mode = "STOP"
        self._last_cmd = None
        self._last_cmd_ts = 0.0
        self._pwm_factory = None
        self._lock = threading.Lock()
        if not config.MOTOR_HARDWARE_ENABLED:
            self.mode = "STOP (MOTORS DISABLED)"
            self.error = "Motor hardware disabled in config.py. Verify wiring before enabling."
            return
        try:
            from gpiozero import Motor, PWMOutputDevice, DigitalOutputDevice
            self._stby = DigitalOutputDevice(config.MOTOR_STBY, initial_value=False)
            self._left = Motor(forward=config.MOTOR_AIN1, backward=config.MOTOR_AIN2, pwm=False)
            self._right = Motor(forward=config.MOTOR_BIN1, backward=config.MOTOR_BIN2, pwm=False)
            if hasattr(config, "get_pwm_pin_factory"):
                self._pwm_factory = config.get_pwm_pin_factory()
            pwm_kw = {"pin_factory": self._pwm_factory} if self._pwm_factory is not None else {}
            self._pwa = PWMOutputDevice(config.MOTOR_PWMA, initial_value=0, **pwm_kw)
            self._pwb = PWMOutputDevice(config.MOTOR_PWMB, initial_value=0, **pwm_kw)
            self.enabled = True
        except Exception as e:
            self.error = str(e)
            self.stop()

    def _drive(self, left_dir, right_dir, speed, mode_label):
        with self._lock:
            if not self.enabled:
                self.mode = "STOP (MOTORS DISABLED)"
                return False
            max_spd = float(getattr(config, "MAX_MOTOR_SPEED", 0.85))
            speed = max(0.0, min(max_spd, float(speed)))
            cmd = (left_dir, right_dir, speed, mode_label)
            now = time.time()
            if cmd == self._last_cmd and self.mode == mode_label and (now - self._last_cmd_ts) < 0.4:
                return True
            self._stby.on()
            if left_dir > 0:
                self._left.forward()
            elif left_dir < 0:
                self._left.backward()
            else:
                self._left.stop()

            if right_dir > 0:
                self._right.forward()
            elif right_dir < 0:
                self._right.backward()
            else:
                self._right.stop()

            self._pwa.value = speed if left_dir != 0 else 0
            self._pwb.value = speed if right_dir != 0 else 0
            self._last_cmd = cmd
            self._last_cmd_ts = now
            self.mode = mode_label
        return True

    def stop(self):
        with self._lock:
            self._last_cmd = None
            if self.enabled:
                self._pwa.value = 0
                self._pwb.value = 0
                self._left.stop()
                self._right.stop()
                self._stby.off()
            self.mode = "STOP" if self.enabled else "STOP (MOTORS DISABLED)"

    def forward(self, speed=0.25):
        return self._drive(1, 1, speed, "FORWARD")

    def backward(self, speed=0.22):
        return self._drive(-1, -1, speed, "REVERSE")

    def turn_left(self, speed=0.25):
        return self._drive(-1, 1, speed, "TURN_LEFT")

    def turn_right(self, speed=0.25):
        return self._drive(1, -1, speed, "TURN_RIGHT")

    def get_mode(self):
        with self._lock:
            return self.mode

    def close(self):
        self.stop()
        if self.enabled:
            self._stby.off()
            self._left.close()
            self._right.close()
            self._pwa.close()
            self._pwb.close()
            self._stby.close()
        if self._pwm_factory is not None:
            try:
                self._pwm_factory.close()
            except Exception:
                pass

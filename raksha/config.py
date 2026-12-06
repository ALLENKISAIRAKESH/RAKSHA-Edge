# RAKSHA-Edge hardware configuration (BCM GPIO numbering)
# VERIFY every pin against your actual wiring before powering motors.

HOST = "0.0.0.0"
PORT = 5000

# HC-SR04: ECHO MUST use a resistor voltage divider (5V -> about 3.3V).
ULTRASONIC_TRIGGER = 24
ULTRASONIC_ECHO = 23
OBSTACLE_STOP_CM = 75.0
SIDE_OBSTACLE_CM = 60.0

# SG90 servo that pans the HC-SR04 left / centre / right.
# gpiozero Servo values range from -1.0 (one end) to +1.0 (other end).
# If left/right are reversed on your robot, swap SERVO_LEFT_VALUE and
# SERVO_RIGHT_VALUE below.
SERVO_PIN = 18                 # BCM GPIO18, physical pin 12
SERVO_LEFT_VALUE = 0.60
SERVO_CENTER_VALUE = 0.0
SERVO_RIGHT_VALUE = -0.60
SERVO_MIN_PULSE_MS = 0.6
SERVO_MAX_PULSE_MS = 2.4
SERVO_DETACH_ON_HOLD = True
SERVO_SETTLE_SECONDS = 0.24
SERVO_SCAN_INTERVAL_SECONDS = 0.02
SERVO_TRACK_GAIN = 0.85        # Scales camera X offset to servo angle
SERVO_LOCK_HOLD_SECONDS = 1.5  # Hold person angle briefly before resuming sweep

# MPU6050 uses I2C: SDA=GPIO2 (physical pin 3), SCL=GPIO3 (physical pin 5).
# Set MPU6050_REQUIRED = True if tilt sensor is mandatory before starting mission.
MPU6050_ADDRESS = 0x68
MPU6050_REQUIRED = False
TILT_STOP_ENABLED = False      # Prevents centrifugal/vibration false stops during U-turns
TILT_STOP_DEGREES = 55.0

# TB6612FNG example BCM pin assignment. Change to match your wiring.
# STBY must be HIGH to enable driver; program keeps it LOW until motor init.
MOTOR_STBY = 25
MOTOR_PWMA = 12
MOTOR_AIN1 = 5
MOTOR_AIN2 = 6
MOTOR_PWMB = 13
MOTOR_BIN1 = 16
MOTOR_BIN2 = 20

# Set True only after checking wiring, motor current, battery and wheel direction.
MOTOR_HARDWARE_ENABLED = True

# Camera capture resolution. Lower values reduce Pi 3B CPU load.
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 10
CAMERA_ROTATE_DEG = 0          # 0, 90, 180, or 270
CAMERA_SWAP_RB = True
CAMERA_COLOR_FIX = True        # Gray-World white balance (fixes NoIR pink/magenta cast)
CAMERA_ZOOM_MIN = 1.0
CAMERA_ZOOM_MAX = 3.0
SMART_ZOOM_DEFAULT = True
SMART_ZOOM_MAX = 2.0

# Human detection uses OpenCV's built-in HOG people detector.
# It is CPU-heavy and is not a safety-certified detector.
HUMAN_DETECTION_ENABLED = True
DETECTION_WIDTH = 320
DETECTION_HEIGHT = 240
DETECTION_INTERVAL_SECONDS = 0.08
DETECTION_CONFIRM_FRAMES = 2

# Mission / safety defaults (auto-starts roaming patrol when app.py runs).
AUTO_MODE_DEFAULT = True
AUTO_SPEED = 0.68  # 0.0 to 1.0 (balanced torque and stopping margin)
TURN_SPEED = 0.78
MAX_MOTOR_SPEED = 0.95
PATROL_TURN_INTERVAL_SECONDS = 2.0
PATROL_TURN_90_SECONDS = 0.45
PATROL_SCAN_TURN_SECONDS = 0.40
PATROL_BACK_SECONDS = 0.40
OBSTACLE_STEP_TURN_SECONDS = 0.42
PATROL_UTURN_SECONDS = 0.85
COMMS_WATCHDOG_SECONDS = 0.0


def get_pwm_pin_factory():
    """Return a pigpio PiGPIOFactory when pigpiod is active for DMA-timed PWM."""
    try:
        from gpiozero.pins.pigpio import PiGPIOFactory
        return PiGPIOFactory()
    except Exception:
        return None

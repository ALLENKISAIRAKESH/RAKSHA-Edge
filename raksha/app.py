from camera import CameraManager
from sensors import SensorManager
from ai_detection import HumanDetector
from motors import MotorController
from navigation import NavigationController
from evidence_log import EvidenceLogger
from dashboard import create_app
import config


def main():
    print("Starting RAKSHA-Edge (SG90 Pan Ultrasonic)...")
    logger = EvidenceLogger()
    camera = CameraManager()
    sensors = SensorManager()
    detector = HumanDetector()
    detector.start(camera)
    motors = MotorController()
    navigation = NavigationController(sensors, detector, motors, camera, logger=logger)
    app = create_app(camera, sensors, detector, motors, navigation, logger=logger)

    print(f"Dashboard: http://<PI-IP>:{config.PORT}")
    print("Auto-search patrol ENABLED on startup (press Ctrl+C or Emergency Stop to halt).")
    print("Motor hardware enabled:", motors.enabled)
    try:
        app.run(host=config.HOST, port=config.PORT, threaded=True, debug=False)
    finally:
        navigation.close()
        motors.close()
        detector.close()
        sensors.close()
        camera.close()
        logger.close()


if __name__ == "__main__":
    main()

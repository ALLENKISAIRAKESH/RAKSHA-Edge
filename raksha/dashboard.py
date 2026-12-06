from flask import Flask, Response, jsonify, render_template, request, send_from_directory
import time
import config


def create_app(camera, sensors, detector, motors, navigation, logger=None):
    app = Flask(__name__, template_folder="templates")

    def _validate_mission_start():
        s = sensors.snapshot()
        d = detector.snapshot()
        if not motors.enabled:
            return "Motors are disabled in config.py"
        if not camera.get_jpeg():
            return "Camera feed is offline"
        if s["ultrasonic_status"] != "ONLINE" or s["distance_cm"] is None:
            return "Ultrasonic centre reading is not ready"
        if bool(getattr(config, "MPU6050_REQUIRED", False)) and (s["mpu6050_status"] != "ONLINE" or s["tilt_degrees"] is None):
            return "MPU6050 tilt sensor is not ready"
        if d["status"] != "READY":
            return "Human detector is unavailable"
        return None

    @app.route("/")
    def index():
        return render_template("index.html")

    @app.route("/video")
    def video():
        def frames():
            last_seq = -1
            while True:
                boxes = detector.get_boxes()
                dist_cm = sensors.snapshot().get("distance_cm")
                jpg, seq = camera.get_annotated_jpeg_with_seq(boxes, distance_cm=dist_cm)
                if jpg and seq != last_seq:
                    last_seq = seq
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                else:
                    time.sleep(0.03)
        return Response(frames(), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/api/status")
    def status():
        navigation.heartbeat()
        return jsonify({
            "sensors": sensors.snapshot(),
            "camera": camera.snapshot() if hasattr(camera, "snapshot") else {
                "status": "ONLINE" if camera.get_jpeg() else "OFFLINE",
                "backend": getattr(camera, "backend", None),
                "error": camera.error,
                "last_frame_time": camera.last_frame_time,
            },
            "detection": detector.snapshot(),
            "navigation": navigation.snapshot(),
            "motor_error": motors.error,
            "motors": {
                "enabled": motors.enabled,
                "mode": motors.get_mode(),
                "error": motors.error,
            },
            "config": {
                "obstacle_stop_cm": config.OBSTACLE_STOP_CM,
                "tilt_stop_degrees": config.TILT_STOP_DEGREES,
                "auto_speed": config.AUTO_SPEED,
                "motor_hardware_enabled": config.MOTOR_HARDWARE_ENABLED,
                "camera_fps": config.CAMERA_FPS,
                "servo_pin": config.SERVO_PIN,
                "mpu6050_required": bool(getattr(config, "MPU6050_REQUIRED", False)),
                "comms_watchdog_seconds": getattr(config, "COMMS_WATCHDOG_SECONDS", 5.0),
            },
            "events": logger.recent_events(12) if logger else [],
            "server_time": time.time(),
        })

    @app.route("/api/mission/start", methods=["POST"])
    def mission_start():
        err = _validate_mission_start()
        if err:
            return jsonify({"ok": False, "error": err}), 400
        body = request.get_json(silent=True) or {}
        dur = body.get("duration_seconds")
        navigation.start_mission(duration_seconds=dur)
        return jsonify({"ok": True, "state": navigation.snapshot()["state"]})

    @app.route("/api/mission/stop", methods=["POST"])
    def mission_stop():
        navigation.stop_mission("MISSION STOPPED BY OPERATOR", safe_stop=False)
        return jsonify({"ok": True, "state": navigation.snapshot()["state"]})

    @app.route("/api/reset", methods=["POST"])
    def reset_safe_stop():
        navigation.reset_safe_stop()
        return jsonify({"ok": True, "state": navigation.snapshot()["state"]})

    @app.route("/api/auto/<state>", methods=["POST"])
    def auto(state):
        if state not in ("on", "off"):
            return jsonify({"ok": False, "error": "Use on or off"}), 400
        if state == "on":
            err = _validate_mission_start()
            if err:
                return jsonify({"ok": False, "error": err}), 400
        enabled = navigation.set_auto(state == "on")
        return jsonify({"ok": True, "auto_enabled": enabled})

    @app.route("/api/stop", methods=["POST"])
    def stop():
        navigation.stop_mission("SAFE STOP - EMERGENCY BUTTON", safe_stop=True)
        motors.stop()
        return jsonify({
            "ok": True,
            "auto_enabled": False,
            "state": "SAFE_STOP",
            "motor_mode": motors.get_mode(),
        })

    @app.route("/api/camera/zoom", methods=["POST"])
    def camera_zoom():
        data = request.get_json(silent=True) or {}
        zoom = data.get("zoom")
        smart = data.get("smart_zoom")
        if hasattr(camera, "set_zoom"):
            state = camera.set_zoom(zoom=zoom, smart_zoom=smart)
            return jsonify({"ok": True, **state})
        return jsonify({"ok": False, "error": "Zoom unsupported"}), 400

    @app.route("/api/camera/transform", methods=["POST"])
    def camera_transform():
        data = request.get_json(silent=True) or {}
        if hasattr(camera, "set_transform"):
            state = camera.set_transform(
                rotate_deg=data.get("rotate_deg"),
                swap_rb=data.get("swap_rb"),
                color_fix=data.get("color_fix"),
            )
            return jsonify({"ok": True, **state})
        return jsonify({"ok": False, "error": "Transform unsupported"}), 400

    @app.route("/api/events")
    def events():
        return jsonify({"events": logger.recent_events(25) if logger else []})

    @app.route("/snapshots/<path:filename>")
    def snapshots(filename):
        if not logger:
            return jsonify({"error": "Logging disabled"}), 404
        return send_from_directory(logger.snap_dir, filename)

    return app

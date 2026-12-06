import threading
import time
import config


class NavigationController:
    """
    Object- and obstacle-driven navigation with SG90 Left/Center/Right steering
    and Safety State Machine: SELF_TEST -> READY -> MISSION -> SAFE_STOP.
    No manual driving controls; movement is driven strictly by detected objects/obstacles.
    """

    def __init__(self, sensors, detector, motors, camera, logger=None):
        self.sensors = sensors
        self.detector = detector
        self.motors = motors
        self.camera = camera
        self.logger = logger
        self.auto_enabled = bool(config.AUTO_MODE_DEFAULT)
        self.state = "SELF_TEST"
        self.reason = "SELF TEST IN PROGRESS"
        self._last_heartbeat = None
        self._mission_end_ts = None
        self._warmed_up = False
        self._forward_since = None
        self._patrol_dir = 1
        self._avoid_dir = None
        self._avoid_streak = 0
        self._tilt_streak = 0
        self._target_found = False
        self._last_logged_key = None
        self._last_logged_ts = 0.0
        self._last_printed_status = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def heartbeat(self):
        with self._lock:
            self._last_heartbeat = time.time()

    def start_mission(self, duration_seconds=None):
        with self._lock:
            self._last_heartbeat = time.time()
            dur = float(duration_seconds) if duration_seconds else None
            self._mission_end_ts = (time.time() + dur) if (dur and dur > 0) else None
            self._target_found = False
            self.auto_enabled = True
            self.state = "MISSION"
            self.reason = (
                "5s TEST RUN ACTIVE"
                if (dur and dur <= 5.5)
                else "MISSION ARMED - OBJECT/OBSTACLE NAVIGATION"
            )
        label = "Started {}s test run".format(int(dur)) if dur else "Mission started"
        self._record_event("MISSION_START", label, None, None, 0, attach_frame=False)
        return True

    def stop_mission(self, reason="SAFE STOP - OPERATOR", safe_stop=True):
        with self._lock:
            self.auto_enabled = False
            self._mission_end_ts = None
            if safe_stop:
                self._target_found = False
            self.state = "SAFE_STOP" if safe_stop else "READY"
            self.reason = reason
            self.motors.stop()
        self._record_event("SAFE_STOP" if safe_stop else "MISSION_STOP", reason, None, None, 0, attach_frame=False)
        return False

    def reset_safe_stop(self):
        with self._lock:
            self._target_found = False
            self.auto_enabled = False
            self.motors.stop()
            self.state = "SELF_TEST"
            self.reason = "RE-CHECKING SUBSYSTEMS"

    def set_auto(self, enabled):
        if enabled:
            return self.start_mission()
        return self.stop_mission("MISSION STOPPED", safe_stop=False)

    def _record_event(self, event_type, decision, dist, tilt, count, attach_frame=False):
        if not self.logger:
            return
        now = time.time()
        key = (event_type, decision)
        if key == self._last_logged_key and (now - self._last_logged_ts) < 5.0:
            return
        self._last_logged_key = key
        self._last_logged_ts = now
        jpg = None
        if attach_frame and self.camera:
            boxes = self.detector.get_boxes() if self.detector else None
            jpg, _ = self.camera.get_annotated_jpeg_with_seq(boxes)
        try:
            self.logger.log_event(event_type, decision, dist, tilt, count, jpg)
        except Exception:
            pass

    def _subsystems_ready(self, s, d):
        mpu_req = bool(getattr(config, "MPU6050_REQUIRED", False))
        mpu_ok = (s["tilt_degrees"] is not None and s["mpu6050_status"] == "ONLINE") if mpu_req else True
        return (
            self.camera.get_jpeg() is not None
            and s["distance_cm"] is not None
            and s["ultrasonic_status"] == "ONLINE"
            and mpu_ok
            and d["status"] == "READY"
            and self.motors.enabled
        )

    def _log_console(self, state, reason, s):
        base = reason.split("(")[0].strip() if reason else state
        sig = (state, base, self.motors.get_mode())
        if sig != self._last_printed_status:
            self._last_printed_status = sig
            scan = s.get("scan_distances_cm") or {}
            dist = s.get("distance_cm")
            print(
                f"[NAV] {state}: {reason} | motor={self.motors.get_mode()} | C={dist} L={scan.get('left')} R={scan.get('right')}",
                flush=True,
            )

    def _choose_avoidance(self, s):
        scan = s.get("scan_distances_cm") or {}
        left = scan.get("left")
        right = scan.get("right")
        if left is not None and (right is None or left >= right):
            return "left"
        if right is not None:
            return "right"
        return "left" if self._patrol_dir > 0 else "right"

    def _obstacle_hit(self, s):
        c_cm = s.get("distance_cm")
        if c_cm is not None and c_cm < config.OBSTACLE_STOP_CM:
            return c_cm, "CENTER"
        scan = s.get("scan_distances_cm") or {}
        side_thresh = float(getattr(config, "SIDE_OBSTACLE_CM", 42.0))
        l_cm = scan.get("left")
        r_cm = scan.get("right")
        if l_cm is not None and l_cm < side_thresh and (r_cm is None or l_cm <= r_cm):
            return l_cm, "LEFT"
        if r_cm is not None and r_cm < side_thresh:
            return r_cm, "RIGHT"
        return None, None

    def _run_step(self, reason, motor_call, duration, allow_obstacle_abort=False):
        with self._lock:
            if not self.auto_enabled:
                return False
            self.reason = reason
            self.state = "MISSION"
        motor_call()
        s = self.sensors.snapshot()
        self._log_console("MISSION", reason, s)
        deadline = time.time() + float(duration)
        while time.time() < deadline:
            if self._stop.wait(0.1):
                return False
            with self._lock:
                if not self.auto_enabled:
                    return False
            d = self.detector.snapshot()
            if d.get("human_detected") and d.get("verified_survivor", True):
                return False
            if allow_obstacle_abort:
                cur_s = self.sensors.snapshot()
                dist = cur_s.get("distance_cm")
                if dist is not None and dist < config.OBSTACLE_STOP_CM:
                    return False
        return True

    def _wait_fresh_sweep(self, reason, since_ts, max_wait=1.8, allow_blocked_abort=False):
        """Stop motors and wait until fresh ultrasonic readings arrive after a turn."""
        with self._lock:
            if not self.auto_enabled:
                return False
            self.reason = reason
            self.state = "MISSION"
        self.motors.stop()
        s = self.sensors.snapshot()
        self._log_console("MISSION", reason, s)
        fresh_cutoff = float(since_ts) + 0.08
        deadline = time.time() + float(max_wait)
        while time.time() < deadline:
            if self._stop.wait(0.05):
                return False
            with self._lock:
                if not self.auto_enabled:
                    return False
            d = self.detector.snapshot()
            if d.get("human_detected") and d.get("verified_survivor", True):
                return False
            cur_s = self.sensors.snapshot()
            st = cur_s.get("scan_times")
            if st:
                c_fresh = st.get("center", 0.0) >= fresh_cutoff
                l_fresh = st.get("left", 0.0) >= fresh_cutoff
                r_fresh = st.get("right", 0.0) >= fresh_cutoff
                if allow_blocked_abort and c_fresh:
                    c_val = cur_s.get("distance_cm")
                    if c_val is not None and c_val < config.OBSTACLE_STOP_CM:
                        return True
                if c_fresh and l_fresh and r_fresh:
                    return True
        return True

    def _loop(self):
        turn_speed = float(getattr(config, "TURN_SPEED", config.AUTO_SPEED))
        while not self._stop.is_set():
            s = self.sensors.snapshot()
            d = self.detector.snapshot()
            if hasattr(self.camera, "update_smart_zoom"):
                self.camera.update_smart_zoom(d.get("boxes"), s.get("distance_cm"))
            person_confirmed = bool(d.get("human_detected") and d.get("verified_survivor", True))
            if hasattr(self.sensors, "set_person_target"):
                if person_confirmed:
                    hboxes = d.get("human_boxes") or d.get("boxes") or []
                    cx_full = None
                    if hboxes:
                        bx, by, bw, bh = max(hboxes, key=lambda b: b[2] * b[3])
                        frame_cx = (bx + bw / 2.0) / float(max(1, config.CAMERA_WIDTH))
                        cx_full = self.camera.get_full_fov_x(frame_cx) if hasattr(self.camera, "get_full_fov_x") else frame_cx
                    self.sensors.set_person_target(True, cx_full)
                elif self._target_found:
                    self.sensors.set_person_target(True, None)
                else:
                    self.sensors.set_person_target(False)
            with self._lock:
                auto_on = self.auto_enabled
                cur_state = self.state
                hb = self._last_heartbeat
                end_ts = self._mission_end_ts

            if auto_on and end_ts is not None and time.time() >= end_ts:
                self.stop_mission("5s TEST RUN COMPLETE - STOP", safe_stop=False)
                self._stop.wait(0.2)
                continue

            if not auto_on:
                self._forward_since = None
                if self.motors.get_mode() not in ("STOP", "STOP (MOTORS DISABLED)"):
                    self.motors.stop()
                if cur_state not in ("SAFE_STOP", "TARGET_FOUND"):
                    ready = self._subsystems_ready(s, d)
                    with self._lock:
                        if not self.auto_enabled and self.state not in ("SAFE_STOP", "TARGET_FOUND"):
                            self.state = "READY" if ready else "SELF_TEST"
                            self.reason = "READY FOR MISSION" if ready else "AWAITING SENSOR / MOTOR INTERLOCKS"
                self._stop.wait(0.2)
                continue

            if not self._warmed_up:
                if self._subsystems_ready(s, d):
                    self._warmed_up = True
                    self._record_event("MISSION_START", "Auto patrol started", s["distance_cm"], s["tilt_degrees"], d["human_count"])
                else:
                    self.motors.stop()
                    wait_reason = "WARMING UP CAMERA & ULTRASONIC..."
                    if not self.motors.enabled:
                        wait_reason = "MOTORS DISABLED IN CONFIG"
                    elif self.camera.get_jpeg() is None:
                        wait_reason = "WAITING FOR CAMERA FEED..."
                    elif s["distance_cm"] is None or s["ultrasonic_status"] != "ONLINE":
                        wait_reason = "WAITING FOR ULTRASONIC ECHO (TRIG={} ECHO={})".format(
                            config.ULTRASONIC_TRIGGER, config.ULTRASONIC_ECHO
                        )
                    elif d["status"] != "READY":
                        wait_reason = "WAITING FOR DETECTOR..."
                    with self._lock:
                        self.state = "SELF_TEST"
                        self.reason = wait_reason
                    self._log_console("SELF_TEST", wait_reason, s)
                    self._stop.wait(0.2)
                    continue

            watchdog_sec = float(getattr(config, "COMMS_WATCHDOG_SECONDS", 5.0))
            if watchdog_sec > 0 and hb is not None and (time.time() - hb) > watchdog_sec:
                self.stop_mission("COMMS LOST - SAFE STOP", safe_stop=True)
                self._stop.wait(0.2)
                continue

            if s["tilt_degrees"] is None or s["tilt_degrees"] <= config.TILT_STOP_DEGREES:
                self._tilt_streak = 0
            hit_cm, hit_side = self._obstacle_hit(s)
            if self.camera.get_jpeg() is None:
                reason = "CAMERA NOT READY - SAFE STOP"
                self.motors.stop()
                self._record_event("FAULT", reason, s["distance_cm"], s["tilt_degrees"], d["human_count"])
                new_state = "SAFE_STOP"
            elif s["distance_cm"] is None or s["ultrasonic_status"] != "ONLINE":
                reason = "PAUSED - WAITING FOR ULTRASONIC ECHO"
                self.motors.stop()
                self._record_event("FAULT", reason, s["distance_cm"], s["tilt_degrees"], d["human_count"])
                new_state = "SELF_TEST"
            elif bool(getattr(config, "MPU6050_REQUIRED", False)) and (s["tilt_degrees"] is None or s["mpu6050_status"] != "ONLINE"):
                reason = "MPU6050 UNAVAILABLE - SAFE STOP"
                self.motors.stop()
                self._record_event("FAULT", reason, s["distance_cm"], s["tilt_degrees"], d["human_count"])
                new_state = "SAFE_STOP"
            elif bool(getattr(config, "TILT_STOP_ENABLED", False)) and s["tilt_degrees"] is not None and s["tilt_degrees"] > config.TILT_STOP_DEGREES:
                self._tilt_streak += 1
                if self._tilt_streak >= 8:
                    reason = "EXCESSIVE TILT - SAFE STOP"
                    self.motors.stop()
                    self._record_event("TILT_HAZARD", reason, s["distance_cm"], s["tilt_degrees"], d["human_count"], attach_frame=True)
                    new_state = "SAFE_STOP"
                else:
                    reason = "TILT SPIKE CHECK ({:.1f}deg)".format(s["tilt_degrees"])
                    new_state = "MISSION"
            elif d["status"] != "READY":
                reason = "DETECTOR UNAVAILABLE - SAFE STOP"
                self.motors.stop()
                self._record_event("FAULT", reason, s["distance_cm"], s["tilt_degrees"], d["human_count"])
                new_state = "SAFE_STOP"
            elif person_confirmed:
                self._forward_since = None
                self._avoid_streak = 0
                self._avoid_dir = None
                self._target_found = True
                if hasattr(self.sensors, "set_center_focus"):
                    self.sensors.set_center_focus(False)
                dist_txt = "{:.0f}cm".format(s["distance_cm"]) if s["distance_cm"] is not None else "--cm"
                reason = "PERSON FOUND ({}) - SEARCH COMPLETE (STOPPED)".format(dist_txt)
                self.motors.stop()
                self._record_event("SURVIVOR_DETECTED", reason, s["distance_cm"], s["tilt_degrees"], d["human_count"], attach_frame=True)
                new_state = "TARGET_FOUND"
            elif hit_cm is not None:
                c_cm = hit_cm
                self.motors.stop()
                if hasattr(self.sensors, "set_center_focus"):
                    self.sensors.set_center_focus(False)
                scan = s.get("scan_distances_cm") or {}
                l_cm = scan.get("left")
                r_cm = scan.get("right")
                if self._avoid_dir is None:
                    if hit_side == "LEFT":
                        self._avoid_dir = "right"
                    elif hit_side == "RIGHT":
                        self._avoid_dir = "left"
                    else:
                        self._avoid_dir = self._choose_avoidance(s)
                action = self._avoid_dir
                u_label = "LEFT" if action == "left" else "RIGHT"
                avoid_reason = "OBSTACLE {:.0f}cm ({}) - CHANGING DIRECTION {}".format(c_cm, hit_side, u_label)
                self._record_event("OBSTACLE_STOP", avoid_reason, c_cm, s["tilt_degrees"], d["human_count"], attach_frame=True)

                ok = True
                if c_cm < 60.0 and hasattr(self.motors, "backward"):
                    back_dur = float(getattr(config, "PATROL_BACK_SECONDS", 0.40))
                    ok = self._run_step(
                        "OBSTACLE {:.0f}cm ({}) - MOVING BACK".format(c_cm, hit_side),
                        lambda: self.motors.backward(config.AUTO_SPEED),
                        back_dur,
                    )
                    if ok:
                        self.motors.stop()

                if ok and (l_cm is None or r_cm is None):
                    ok = self._wait_fresh_sweep(
                        "OBSTACLE {:.0f}cm - SCANNING CLEAR SIDE".format(c_cm),
                        time.time() - 0.1,
                        max_wait=1.2,
                    )
                    s_fresh = self.sensors.snapshot()
                    self._avoid_dir = self._choose_avoidance(s_fresh)
                    action = self._avoid_dir

                step_dur = float(getattr(config, "OBSTACLE_STEP_TURN_SECONDS", 0.42))
                start_center = s.get("distance_cm") or c_cm
                steps = 0
                while ok and steps < 8:
                    steps += 1
                    u_label = "LEFT" if action == "left" else "RIGHT"
                    turn_fn = (
                        (lambda: self.motors.turn_left(turn_speed))
                        if action == "left"
                        else (lambda: self.motors.turn_right(turn_speed))
                    )
                    ok = self._run_step(
                        "OBSTACLE {:.0f}cm ({}) - TURNING {} STEP {}".format(c_cm, hit_side, u_label, steps),
                        turn_fn,
                        step_dur,
                    )
                    if not ok:
                        break
                    turn_done_ts = time.time()
                    if hasattr(self.sensors, "clear_side_scans"):
                        self.sensors.clear_side_scans()
                    ok = self._wait_fresh_sweep(
                        "OBSTACLE - SWEEPING CLEARANCE",
                        turn_done_ts,
                        max_wait=1.8,
                        allow_blocked_abort=True,
                    )
                    if not ok:
                        break
                    cur_s = self.sensors.snapshot()
                    cur_hit, _ = self._obstacle_hit(cur_s)
                    cur_c = cur_s.get("distance_cm")
                    if cur_hit is None:
                        break
                    if steps == 2 and cur_c is not None and cur_c + 10.0 < start_center:
                        action = "right" if action == "left" else "left"
                        self._avoid_dir = action

                self._forward_since = time.time()
                self._avoid_dir = None
                continue
            else:
                self._avoid_streak = 0
                self._avoid_dir = None
                if hasattr(self.sensors, "set_center_focus"):
                    self.sensors.set_center_focus(False)
                now = time.time()
                if self._forward_since is None:
                    self._forward_since = now
                elapsed = now - self._forward_since
                patrol_iv = float(getattr(config, "PATROL_TURN_INTERVAL_SECONDS", 2.0))
                turn90_dur = float(getattr(config, "PATROL_TURN_90_SECONDS", 0.70))
                scan = s.get("scan_distances_cm") or {}
                l_cm = scan.get("left")
                r_cm = scan.get("right")
                c_cm = s.get("distance_cm") or 0.0
                best_side = max(l_cm or 0.0, r_cm or 0.0)
                wider_side_open = elapsed >= 1.5 and best_side >= 100.0 and best_side > (c_cm + 25.0)
                if wider_side_open or (patrol_iv > 0 and elapsed >= patrol_iv):
                    if (r_cm is not None or l_cm is not None) and abs((r_cm or 0.0) - (l_cm or 0.0)) >= 15.0:
                        turn_right = (r_cm or 0.0) >= (l_cm or 0.0)
                    else:
                        turn_right = self._patrol_dir < 0
                        self._patrol_dir *= -1
                    if turn_right:
                        t_reason = "PATROL SCAN - TURNING RIGHT 90 DEG (R:{:.0f}cm)".format(r_cm or 0)
                        t_fn = lambda: self.motors.turn_right(turn_speed)
                    else:
                        t_reason = "PATROL SCAN - TURNING LEFT 90 DEG (L:{:.0f}cm)".format(l_cm or 0)
                        t_fn = lambda: self.motors.turn_left(turn_speed)
                    ok = self._run_step(t_reason, t_fn, turn90_dur)
                    turn_done_ts = time.time()
                    if hasattr(self.sensors, "clear_side_scans"):
                        self.sensors.clear_side_scans()
                    if ok:
                        self._wait_fresh_sweep(
                            "PATROL SCAN - CHECKING CLEARANCE",
                            turn_done_ts,
                            max_wait=1.5,
                            allow_blocked_abort=True,
                        )
                    self._forward_since = time.time()
                    continue
                reason = "SEARCHING - MOVING FORWARD ({:.0f}cm)".format(s["distance_cm"])
                self.motors.forward(config.AUTO_SPEED)
                new_state = "MISSION"

            with self._lock:
                if self.auto_enabled:
                    self.reason = reason
                    self.state = new_state
                    if new_state in ("SAFE_STOP", "TARGET_FOUND"):
                        self.auto_enabled = False
            self._log_console(new_state, reason, s)
            self._stop.wait(0.06)

    def snapshot(self):
        sensor_data = self.sensors.snapshot()
        with self._lock:
            return {
                "auto_enabled": self.auto_enabled,
                "state": self.state,
                "decision": self.reason,
                "motor_mode": self.motors.get_mode(),
                "ultrasonic_scan_cm": sensor_data["scan_distances_cm"],
                "servo_status": sensor_data["servo_status"],
                "servo_position": sensor_data["servo_position"],
                "servo_locked": sensor_data.get("servo_locked", False),
            }

    def close(self):
        self._stop.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.5)
        self.motors.stop()

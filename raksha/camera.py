import threading
import time
import cv2
import config


class CameraManager:
    """
    Captures frames from Raspberry Pi CSI camera via Picamera2 (selecting a
    full-FOV wide sensor mode by default), with OpenCV V4L2 fallback and a
    Smart Zoom In / Out system via ISP ScalerCrop (or ROI crop fallback).
    """

    def __init__(self):
        self.camera = None
        self._cap = None
        self.backend = None
        self.fov_mode = "full"
        self.error = None
        self.lock = threading.Lock()
        self.latest_jpeg = None
        self.latest_frame = None
        self.frame_seq = 0
        self.last_frame_time = None
        self.stop_event = threading.Event()
        self.thread = None

        self._max_crop = None
        self._smart_zoom = bool(getattr(config, "SMART_ZOOM_DEFAULT", True))
        self._zoom_min = float(getattr(config, "CAMERA_ZOOM_MIN", 1.0))
        self._zoom_max = float(getattr(config, "CAMERA_ZOOM_MAX", 3.0))
        self._smart_zoom_max = min(self._zoom_max, float(getattr(config, "SMART_ZOOM_MAX", 2.0)))
        self._current_zoom = 1.0
        self._target_zoom = 1.0
        self._cur_cx = 0.5
        self._cur_cy = 0.5
        self._target_cx = 0.5
        self._target_cy = 0.5
        self._last_target_seen = 0.0
        self._last_applied_crop = None
        self._rotate_deg = int(getattr(config, "CAMERA_ROTATE_DEG", 0)) % 360
        self._swap_rb = bool(getattr(config, "CAMERA_SWAP_RB", False))
        self._color_fix = bool(getattr(config, "CAMERA_COLOR_FIX", True))

        picam_err = None
        try:
            from picamera2 import Picamera2
            self.camera = Picamera2()
            cfg = self._build_picamera_config(self.camera)
            self.camera.configure(cfg)
            self.camera.start()
            time.sleep(1.5)
            try:
                max_crop = self.camera.camera_properties.get("ScalerCropMaximum")
                if max_crop and len(max_crop) == 4:
                    self._max_crop = tuple(int(v) for v in max_crop)
                    self._apply_scaler_crop_locked(1.0, 0.5, 0.5)
            except Exception:
                pass
            self.backend = "picamera2"
        except Exception as e:
            picam_err = str(e)
            self.camera = None

        if self.backend is None:
            try:
                cap = cv2.VideoCapture(0)
                if cap is not None and cap.isOpened():
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
                    cap.set(cv2.CAP_PROP_FPS, config.CAMERA_FPS)
                    self._cap = cap
                    self.backend = "opencv_v4l2"
                else:
                    if cap is not None:
                        cap.release()
                    self.error = picam_err or "Camera device unavailable"
            except Exception as e:
                self.error = picam_err or str(e)

        if self.backend is not None:
            self.thread = threading.Thread(target=self._capture_loop, daemon=True)
            self.thread.start()

    def _build_picamera_config(self, cam):
        main_cfg = {"size": (config.CAMERA_WIDTH, config.CAMERA_HEIGHT), "format": "RGB888"}
        try:
            modes = list(getattr(cam, "sensor_modes", []) or [])
            if modes:
                # Prefer the full-FOV sensor mode (largest crop_limits area), breaking
                # ties toward smaller readout resolutions to keep Pi 3B+ CPU/FPS fast.
                def mode_key(m):
                    cl = m.get("crop_limits")
                    area = (cl[2] * cl[3]) if (cl and len(cl) == 4) else 0
                    sz = m.get("size", (9999, 9999))
                    fps = m.get("fps", 0)
                    fps_ok = 1 if fps >= config.CAMERA_FPS else 0
                    return (fps_ok, area, -(sz[0] * sz[1]))

                best = max(modes, key=mode_key)
                sensor_opts = {"output_size": best["size"]}
                if "bit_depth" in best:
                    sensor_opts["bit_depth"] = best["bit_depth"]
                self.fov_mode = "{}x{}".format(best["size"][0], best["size"][1])
                return cam.create_video_configuration(main=main_cfg, sensor=sensor_opts)
        except Exception:
            pass
        self.fov_mode = "default"
        return cam.create_video_configuration(main=main_cfg)

    def _compute_crop_rect(self, zoom, cx, cy, bounds_w, bounds_h, origin_x=0, origin_y=0):
        zoom = max(self._zoom_min, min(self._zoom_max, float(zoom)))
        aspect = float(config.CAMERA_WIDTH) / max(1.0, float(config.CAMERA_HEIGHT))
        # Fit largest aspect-matched base box inside full sensor bounds (1.0x wide)
        if (bounds_w / float(max(1, bounds_h))) >= aspect:
            base_h = float(bounds_h)
            base_w = base_h * aspect
        else:
            base_w = float(bounds_w)
            base_h = base_w / aspect

        crop_w = max(64, int(round(base_w / zoom)))
        crop_h = max(48, int(round(base_h / zoom)))
        crop_w = min(int(bounds_w), crop_w)
        crop_h = min(int(bounds_h), crop_h)

        center_px = origin_x + cx * bounds_w
        center_py = origin_y + cy * bounds_h
        x = int(round(center_px - crop_w / 2.0))
        y = int(round(center_py - crop_h / 2.0))
        x = max(origin_x, min(origin_x + int(bounds_w) - crop_w, x))
        y = max(origin_y, min(origin_y + int(bounds_h) - crop_h, y))
        return (x, y, crop_w, crop_h)

    def _apply_scaler_crop_locked(self, zoom, cx, cy):
        if self.camera is None or self._max_crop is None:
            return
        ox, oy, mw, mh = self._max_crop
        rect = self._compute_crop_rect(zoom, cx, cy, mw, mh, ox, oy)
        if rect != self._last_applied_crop:
            try:
                self.camera.set_controls({"ScalerCrop": rect})
                self._last_applied_crop = rect
            except Exception:
                pass

    def _apply_digital_zoom(self, frame, zoom, cx, cy):
        if zoom <= 1.01:
            return frame
        fh, fw = frame.shape[:2]
        x, y, cw, ch = self._compute_crop_rect(zoom, cx, cy, fw, fh, 0, 0)
        roi = frame[y:y + ch, x:x + cw]
        return cv2.resize(roi, (fw, fh), interpolation=cv2.INTER_LINEAR)

    def get_full_fov_x(self, frame_x_norm):
        with self.lock:
            z = max(1.0, self._current_zoom)
            return max(0.0, min(1.0, self._cur_cx + (float(frame_x_norm) - 0.5) / z))

    def set_zoom(self, zoom=None, smart_zoom=None):
        with self.lock:
            if smart_zoom is not None:
                self._smart_zoom = bool(smart_zoom)
                if self._smart_zoom and zoom is None:
                    self._target_zoom = 1.0
                    self._target_cx = 0.5
                    self._target_cy = 0.5
            if zoom is not None:
                z = max(self._zoom_min, min(self._zoom_max, float(zoom)))
                self._target_zoom = z
                if smart_zoom is None:
                    self._smart_zoom = False
                if z <= 1.01:
                    self._target_cx = 0.5
                    self._target_cy = 0.5
            return self._zoom_snapshot_locked()

    def update_smart_zoom(self, boxes, obstacle_cm=None):
        """
        Smart Zoom In/Out:
        - Stays zoomed out (1.0x wide) for broad reconnaissance.
        - Smoothly zooms in toward a detected person/target (up to SMART_ZOOM_MAX).
        - Smoothly zooms back out to 1.0x when no target is seen for 2s or an
          obstacle is close.
        """
        with self.lock:
            if not self._smart_zoom:
                return
            now = time.time()
            close_obstacle = obstacle_cm is not None and obstacle_cm < config.OBSTACLE_STOP_CM
            if boxes and not close_obstacle:
                # Pick largest detected box
                bx, by, bw, bh = max(boxes, key=lambda b: b[2] * b[3])
                fw = float(max(1, config.CAMERA_WIDTH))
                fh = float(max(1, config.CAMERA_HEIGHT))
                bx_norm = (bx + bw / 2.0) / fw
                by_norm = (by + bh / 2.0) / fh
                bh_norm = max(0.08, bh / fh)
                cur_z = max(1.0, self._current_zoom)
                # Map current-frame detection coordinates back into full-FOV coordinates
                self._target_cx = max(0.15, min(0.85, self._cur_cx + (bx_norm - 0.5) / cur_z))
                self._target_cy = max(0.15, min(0.85, self._cur_cy + (by_norm - 0.5) / cur_z))
                full_bh = bh_norm / cur_z
                desired = 0.55 / max(0.15, full_bh)
                self._target_zoom = max(1.0, min(self._smart_zoom_max, desired))
                self._last_target_seen = now
            elif (now - self._last_target_seen) > 2.0 or close_obstacle:
                self._target_zoom = 1.0
                self._target_cx = 0.5
                self._target_cy = 0.5

    def _step_zoom_locked(self):
        alpha = 0.25
        self._current_zoom += (self._target_zoom - self._current_zoom) * alpha
        self._cur_cx += (self._target_cx - self._cur_cx) * alpha
        self._cur_cy += (self._target_cy - self._cur_cy) * alpha
        if abs(self._target_zoom - self._current_zoom) < 0.02:
            self._current_zoom = self._target_zoom
        if abs(self._target_cx - self._cur_cx) < 0.005:
            self._cur_cx = self._target_cx
        if abs(self._target_cy - self._cur_cy) < 0.005:
            self._cur_cy = self._target_cy

        if self.backend == "picamera2" and self._max_crop is not None:
            self._apply_scaler_crop_locked(self._current_zoom, self._cur_cx, self._cur_cy)

    def set_transform(self, rotate_deg=None, swap_rb=None, color_fix=None):
        with self.lock:
            if rotate_deg is not None:
                deg = int(rotate_deg) % 360
                if deg in (0, 90, 180, 270):
                    self._rotate_deg = deg
            if swap_rb is not None:
                self._swap_rb = bool(swap_rb)
            if color_fix is not None:
                self._color_fix = bool(color_fix)
            return self._zoom_snapshot_locked()

    def _apply_frame_transform(self, frame, rotate_deg, swap_rb, color_fix=False):
        if swap_rb:
            frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        if color_fix:
            try:
                import numpy as np
                means = frame.mean(axis=(0, 1))
                avg = float(means.mean())
                if avg > 1.0:
                    gains = np.clip(avg / np.maximum(means, 1.0), 0.35, 3.0)
                    frame = np.clip(frame.astype(np.float32) * gains, 0, 255).astype(np.uint8)
            except Exception:
                pass
        if rotate_deg == 180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        elif rotate_deg == 90:
            frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        elif rotate_deg == 270:
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        return frame

    def _zoom_snapshot_locked(self):
        return {
            "zoom": round(self._current_zoom, 2),
            "target_zoom": round(self._target_zoom, 2),
            "smart_zoom": self._smart_zoom,
            "zoom_min": self._zoom_min,
            "zoom_max": self._zoom_max,
            "fov_mode": self.fov_mode,
            "rotate_deg": self._rotate_deg,
            "swap_rb": self._swap_rb,
            "color_fix": self._color_fix,
        }

    def snapshot(self):
        with self.lock:
            data = self._zoom_snapshot_locked()
            data.update({
                "status": "ONLINE" if self.latest_jpeg else "OFFLINE",
                "backend": self.backend,
                "error": self.error,
                "last_frame_time": self.last_frame_time,
            })
            return data

    def _capture_loop(self):
        delay = 1.0 / max(1, config.CAMERA_FPS)
        while not self.stop_event.is_set():
            try:
                with self.lock:
                    self._step_zoom_locked()
                    z = self._current_zoom
                    cx = self._cur_cx
                    cy = self._cur_cy
                    rot = self._rotate_deg
                    swap_rb = self._swap_rb
                    color_fix = self._color_fix
                    use_digital = (self.backend == "opencv_v4l2") or (self._max_crop is None)

                frame = None
                if self.backend == "picamera2":
                    raw = self.camera.capture_array()
                    frame = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
                    if use_digital:
                        frame = self._apply_digital_zoom(frame, z, cx, cy)
                elif self.backend == "opencv_v4l2":
                    ok_read, raw = self._cap.read()
                    if ok_read:
                        frame = self._apply_digital_zoom(raw, z, cx, cy)

                if frame is not None:
                    frame = self._apply_frame_transform(frame, rot, swap_rb, color_fix)
                    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    if ok:
                        with self.lock:
                            self.latest_frame = frame
                            self.latest_jpeg = jpg.tobytes()
                            self.frame_seq += 1
                            self.last_frame_time = time.time()
                            self.error = None
            except Exception as e:
                with self.lock:
                    self.error = str(e)
            self.stop_event.wait(delay)

    def get_jpeg(self):
        with self.lock:
            return self.latest_jpeg

    def get_jpeg_with_seq(self):
        with self.lock:
            return self.latest_jpeg, self.frame_seq

    def get_annotated_jpeg_with_seq(self, boxes=None, distance_cm=None):
        with self.lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
            jpg = self.latest_jpeg
            seq = self.frame_seq
        if frame is None or (not boxes and distance_cm is None):
            return jpg, seq
        dist_suffix = " ({:.1f} cm)".format(distance_cm) if distance_cm is not None else ""
        for box in (boxes or []):
            x, y, w, h = box[0], box[1], box[2], box[3]
            label = str(box[4]) if len(box) > 4 else "PERSON"
            color = (199, 132, 2) if label == "OBJECT" else (22, 163, 74)
            cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
            cv2.putText(
                frame,
                label + dist_suffix,
                (x, max(18, y - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                color,
                2,
            )
        if distance_cm is not None:
            hud = "OBJ DIST: {:.1f} cm".format(distance_cm)
            cv2.rectangle(frame, (8, 8), (210, 34), (255, 255, 255), -1)
            cv2.putText(frame, hud, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (15, 23, 42), 2)
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            return encoded.tobytes(), seq
        return jpg, seq

    def get_frame_copy(self):
        with self.lock:
            return None if self.latest_frame is None else self.latest_frame.copy()

    def close(self):
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.5)
        if self.camera:
            try:
                self.camera.stop()
            except Exception:
                pass
        if self._cap:
            try:
                self._cap.release()
            except Exception:
                pass

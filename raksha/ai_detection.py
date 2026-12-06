import os
import threading
import time
import cv2
import numpy as np
import config


def _find_cascade(filename):
    search_dirs = []
    cv_data = getattr(cv2, "data", None)
    if cv_data and getattr(cv_data, "haarcascades", None):
        search_dirs.append(cv_data.haarcascades)
    search_dirs.extend([
        "/usr/share/opencv4/haarcascades",
        "/usr/share/opencv/haarcascades",
        "/usr/local/share/opencv4/haarcascades",
    ])
    for d in search_dirs:
        if not d:
            continue
        candidate = os.path.join(d, filename)
        if os.path.isfile(candidate):
            clf = cv2.CascadeClassifier(candidate)
            if not clf.empty():
                return clf
    return None


class HumanDetector:
    """
    Detects humans using MobileNet-SSD (full/crouching/sitting person) and
    YuNet CNN face detection when models/ weights are present, with OpenCV
    HOG + Haar cascades as fallback, plus foreground contour object boxes.
    """

    def __init__(self):
        self.enabled = bool(config.HUMAN_DETECTION_ENABLED)
        self.available = False
        self.human_detected = False
        self.object_detected = False
        self.verified = False
        self.count = 0
        self.consecutive_hits = 0
        self.boxes = []
        self.last_update = None
        self.error = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._yolo_net = None
        self._ssd_net = None
        self._yunet = None
        self._hog = None
        self._face_cascade = None
        self._upper_cascade = None
        if self.enabled:
            try:
                if hasattr(cv2, "setNumThreads"):
                    cv2.setNumThreads(3)
                models_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models")
                yolo_path = os.path.join(models_dir, "yolov8n_128.onnx")
                if os.path.isfile(yolo_path):
                    self._yolo_net = cv2.dnn.readNetFromONNX(yolo_path)
                if self._yolo_net is None:
                    proto = os.path.join(models_dir, "MobileNetSSD_deploy.prototxt")
                    caffe = os.path.join(models_dir, "MobileNetSSD_deploy.caffemodel")
                    if os.path.isfile(proto) and os.path.isfile(caffe):
                        self._ssd_net = cv2.dnn.readNetFromCaffe(proto, caffe)
                yunet_path = os.path.join(models_dir, "yunet.onnx")
                if os.path.isfile(yunet_path) and hasattr(cv2, "FaceDetectorYN"):
                    dw = max(1, int(config.DETECTION_WIDTH))
                    dh = max(1, int(config.DETECTION_HEIGHT))
                    self._yunet = cv2.FaceDetectorYN.create(
                        yunet_path, "", (dw, dh), score_threshold=0.65, nms_threshold=0.3, top_k=5
                    )
                if self._yolo_net is None and self._ssd_net is None:
                    self._hog = cv2.HOGDescriptor()
                    self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
                if self._yunet is None:
                    self._face_cascade = _find_cascade("haarcascade_frontalface_default.xml")
                    self._upper_cascade = _find_cascade("haarcascade_upperbody.xml")
                self.available = True
            except Exception as e:
                self.error = str(e)
        self.thread = None

    def start(self, camera):
        if self.available:
            self.thread = threading.Thread(target=self._loop, args=(camera,), daemon=True)
            self.thread.start()

    def _detect_foreground_object(self, gray, sx, sy):
        gh, gw = gray.shape[:2]
        rx0, ry0 = int(gw * 0.15), int(gh * 0.12)
        rx1, ry1 = int(gw * 0.85), int(gh * 0.88)
        roi = gray[ry0:ry1, rx0:rx1]
        if roi.size == 0:
            return []
        blur = cv2.GaussianBlur(roi, (7, 7), 0)
        edges = cv2.Canny(blur, 45, 130)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))
        closed = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel)
        cnts_info = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = cnts_info[0] if len(cnts_info) == 2 else cnts_info[1]
        if not contours:
            return []
        roi_area = float(roi.shape[0] * roi.shape[1])
        best = max(contours, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(best)
        box_area = float(w * h)
        if box_area < roi_area * 0.08 or box_area > roi_area * 0.82:
            return []
        return [(int((rx0 + x) * sx), int((ry0 + y) * sy), int(w * sx), int(h * sy), "OBJECT")]

    def _detect_yolo_persons(self, frame, fw, fh, conf_th=0.48):
        if self._yolo_net is None:
            return [], 0.0
        blob = cv2.dnn.blobFromImage(frame, 1.0 / 255.0, (128, 128), swapRB=True, crop=False)
        self._yolo_net.setInput(blob)
        out = self._yolo_net.forward()[0]
        scores = out[4, :]
        mask = scores >= conf_th
        if not np.any(mask):
            return [], 0.0
        sub = out[:4, mask].T
        sc = scores[mask]
        sx_y = fw / 128.0
        sy_y = fh / 128.0
        boxes = []
        confs = []
        for (cx, cy, bw, bh), c in zip(sub, sc):
            x = max(0, int((cx - bw / 2.0) * sx_y))
            y = max(0, int((cy - bh / 2.0) * sy_y))
            w = min(fw - x, max(1, int(bw * sx_y)))
            h = min(fh - y, max(1, int(bh * sy_y)))
            if w >= 18 and h >= 24:
                boxes.append([x, y, w, h])
                confs.append(float(c))
        if not boxes:
            return [], 0.0
        idxs = cv2.dnn.NMSBoxes(boxes, confs, conf_th, 0.45)
        res = []
        max_c = 0.0
        if len(idxs) > 0:
            for idx in np.array(idxs).flatten():
                bx, by, bw, bh = boxes[idx]
                res.append((bx, by, bw, bh, "PERSON"))
                if confs[idx] > max_c:
                    max_c = confs[idx]
        return res, max_c

    def _loop(self, camera):
        if hasattr(cv2, "setNumThreads"):
            cv2.setNumThreads(3)
        confirm_frames = max(1, int(getattr(config, "DETECTION_CONFIRM_FRAMES", 2)))
        while not self._stop.is_set():
            frame = camera.get_frame_copy()
            if frame is not None:
                try:
                    fh, fw = frame.shape[:2]
                    dw = max(1, int(config.DETECTION_WIDTH))
                    dh = max(1, int(config.DETECTION_HEIGHT))
                    small = cv2.resize(frame, (dw, dh))
                    sx = fw / float(dw)
                    sy = fh / float(dh)

                    human_boxes = []
                    if self._ssd_net is not None:
                        ssd_in = cv2.resize(frame, (300, 300))
                        blob = cv2.dnn.blobFromImage(ssd_in, 0.007843, (300, 300), 127.5)
                        self._ssd_net.setInput(blob)
                        dets = self._ssd_net.forward()
                        for i in range(dets.shape[2]):
                            cls_id = int(dets[0, 0, i, 1])
                            conf = float(dets[0, 0, i, 2])
                            if cls_id != 15 or conf < 0.55:
                                continue
                            x1 = max(0, int(dets[0, 0, i, 3] * fw))
                            y1 = max(0, int(dets[0, 0, i, 4] * fh))
                            x2 = min(fw, int(dets[0, 0, i, 5] * fw))
                            y2 = min(fh, int(dets[0, 0, i, 6] * fh))
                            if (x2 - x1) >= 18 and (y2 - y1) >= 24:
                                human_boxes.append((x1, y1, x2 - x1, y2 - y1, "PERSON"))
                    elif self._hog is not None:
                        raw_hog, weights = self._hog.detectMultiScale(
                            small, hitThreshold=0.55, winStride=(8, 8), padding=(4, 4), scale=1.05
                        )
                        for idx, (x, y, w, h) in enumerate(raw_hog):
                            wt = float(weights[idx]) if idx < len(weights) else 1.0
                            if wt < 0.65 or h < int(dh * 0.28) or h < int(w * 1.15):
                                continue
                            human_boxes.append((int(x * sx), int(y * sy), int(w * sx), int(h * sy), "PERSON"))

                    if self._yunet is not None:
                        self._yunet.setInputSize((dw, dh))
                        _, faces = self._yunet.detect(small)
                        if faces is not None:
                            for f in faces:
                                fx, fy, fbw, fbh = [float(v) for v in f[:4]]
                                x1 = max(0, int(fx * sx))
                                y1 = max(0, int(fy * sy))
                                bw = max(1, int(fbw * sx))
                                bh = max(1, int(fbh * sy))
                                human_boxes.append((x1, y1, bw, bh, "FACE"))

                    yolo_max_conf = 0.0
                    if not human_boxes and self._yolo_net is not None:
                        y_boxes, yolo_max_conf = self._detect_yolo_persons(frame, fw, fh, conf_th=0.48)
                        human_boxes.extend(y_boxes)

                    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
                    if self._yunet is None:
                        eq = cv2.equalizeHist(gray)
                        if self._face_cascade is not None:
                            faces = self._face_cascade.detectMultiScale(
                                eq, scaleFactor=1.15, minNeighbors=7, minSize=(30, 30)
                            )
                            for (x, y, w, h) in faces:
                                human_boxes.append((int(x * sx), int(y * sy), int(w * sx), int(h * sy), "FACE"))
                        if self._upper_cascade is not None:
                            uppers = self._upper_cascade.detectMultiScale(
                                eq, scaleFactor=1.18, minNeighbors=7, minSize=(56, 56)
                            )
                            for (x, y, w, h) in uppers:
                                human_boxes.append((int(x * sx), int(y * sy), int(w * sx), int(h * sy), "BODY"))

                    obj_boxes = [] if human_boxes else self._detect_foreground_object(gray, sx, sy)
                    all_boxes = human_boxes + obj_boxes

                    with self._lock:
                        self.boxes = all_boxes
                        person_boxes = [b for b in human_boxes if b[4] == "PERSON"]
                        self.count = len(person_boxes) if person_boxes else len(human_boxes)
                        self.human_detected = len(human_boxes) > 0
                        self.object_detected = len(all_boxes) > 0
                        if self.human_detected:
                            self.consecutive_hits += 1
                            if yolo_max_conf >= 0.62:
                                self.consecutive_hits = max(self.consecutive_hits, confirm_frames)
                        else:
                            self.consecutive_hits = 0
                        self.verified = self.consecutive_hits >= confirm_frames
                        self.last_update = time.time()
                        self.error = None
                except Exception as e:
                    with self._lock:
                        self.error = str(e)
            self._stop.wait(config.DETECTION_INTERVAL_SECONDS)

    def get_boxes(self):
        with self._lock:
            return list(self.boxes)

    def snapshot(self):
        with self._lock:
            active = ["OBJ"]
            if self._ssd_net is not None:
                active.insert(0, "SSD")
            elif self._hog is not None:
                active.insert(0, "HOG")
            if self._yolo_net is not None:
                active.insert(0, "YOLOV8")
            if self._yunet is not None:
                active.append("YUNET")
            else:
                if self._face_cascade is not None:
                    active.append("FACE")
                if self._upper_cascade is not None:
                    active.append("BODY")
            return {
                "status": "READY" if self.available else "UNAVAILABLE",
                "detectors": active,
                "human_detected": self.human_detected,
                "object_detected": self.object_detected,
                "verified_survivor": self.verified,
                "human_count": self.count,
                "object_count": len(self.boxes),
                "boxes": [b[:4] for b in self.boxes],
                "human_boxes": [b[:4] for b in self.boxes if len(b) > 4 and b[4] != "OBJECT"],
                "last_update": self.last_update,
                "error": self.error,
                "warning": "Basic OpenCV detector; may miss people or produce false detections."
            }

    def close(self):
        self._stop.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.5)

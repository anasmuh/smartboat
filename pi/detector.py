"""Camera capture + object detection (plastic / human / boat) + annotated MJPEG frames."""
import threading
import time

import cv2
import numpy as np

import config

BOX_COLORS = {"plastic": (0, 200, 0), "human": (0, 0, 255), "boat": (255, 128, 0)}  # BGR


def _load_interpreter_class():
    """tflite_runtime, its renamed successor, or full TensorFlow - whichever is installed."""
    try:
        from tflite_runtime.interpreter import Interpreter
    except ImportError:
        try:
            from ai_edge_litert.interpreter import Interpreter
        except ImportError:
            from tensorflow.lite.python.interpreter import Interpreter
    return Interpreter


class PiCam:
    """Ribbon-cable Pi Camera Module via picamera2 (the old cv2.VideoCapture route does not see it)."""

    def __init__(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        cfg = self.cam.create_video_configuration(
            main={"size": (config.FRAME_W, config.FRAME_H), "format": "RGB888"})
        self.cam.configure(cfg)
        self.cam.start()

    def read(self):
        try:
            # "RGB888" in picamera2 is stored B,G,R in memory - exactly what OpenCV expects
            return True, self.cam.capture_array()
        except Exception:
            return False, None

    def release(self):
        try:
            self.cam.stop()
            self.cam.close()
        except Exception:
            pass


class Detector:
    def __init__(self):
        self.backend = config.DETECT_BACKEND
        self.error = None
        self.fps = 0.0
        self._jpeg = None
        self._dets = []
        self._lock = threading.Lock()
        self.interp = None

    # ---------- public ----------
    def start(self):
        if self.backend == "tflite":
            try:
                self._init_tflite()
            except Exception as e:  # model or runtime missing -> fall back so the boat still works
                self.error = f"AI model not loaded ({e}); using colour test mode"
                self.backend = "color"
        threading.Thread(target=self._loop, daemon=True).start()

    def get_jpeg(self):
        with self._lock:
            return self._jpeg

    def get_detections(self):
        with self._lock:
            return list(self._dets)

    # ---------- setup ----------
    def _init_tflite(self):
        Interpreter = _load_interpreter_class()
        self.interp = Interpreter(model_path=config.MODEL_PATH, num_threads=3)
        self.interp.allocate_tensors()
        inp = self.interp.get_input_details()[0]
        self.in_idx = inp["index"]
        self.in_h, self.in_w = inp["shape"][1], inp["shape"][2]
        self.float_model = inp["dtype"] == np.float32
        self.out = self.interp.get_output_details()
        with open(config.LABELS_PATH) as f:
            labels = [ln.strip() for ln in f if ln.strip()]
        if labels and labels[0] == "???":  # classic COCO labelmap quirk
            labels = labels[1:]
        self.labels = labels

    # ---------- detection backends ----------
    @staticmethod
    def _make(cat, label, conf, x1, y1, x2, y2, w, h):
        return {"cat": cat, "label": label, "conf": float(conf),
                "box": (int(x1), int(y1), int(x2), int(y2)),
                "cx": ((x1 + x2) / 2.0) / w,
                "area": max(0, (x2 - x1)) * max(0, (y2 - y1)) / float(w * h)}

    def _detect_tflite(self, frame):
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        inp = np.expand_dims(cv2.resize(rgb, (self.in_w, self.in_h)), 0)
        if self.float_model:
            inp = (np.float32(inp) - 127.5) / 127.5
        self.interp.set_tensor(self.in_idx, inp)
        self.interp.invoke()
        bi, ci, si = config.OUTPUT_ORDER
        boxes = self.interp.get_tensor(self.out[bi]["index"])[0]
        classes = self.interp.get_tensor(self.out[ci]["index"])[0]
        scores = self.interp.get_tensor(self.out[si]["index"])[0]

        dets = []
        for i in range(len(scores)):
            if scores[i] < config.MIN_CONF:
                continue
            idx = int(classes[i])
            if not 0 <= idx < len(self.labels):
                continue
            label = self.labels[idx]
            cat = config.CLASS_MAP.get(label)
            if cat is None:
                continue
            ymin, xmin, ymax, xmax = boxes[i]
            dets.append(self._make(cat, label, scores[i],
                                   max(0, xmin * w), max(0, ymin * h),
                                   min(w, xmax * w), min(h, ymax * h), w, h))
        return dets

    def _detect_color(self, frame):
        """Tabletop test: green = plastic, red = human, blue = boat."""
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        a = np.array
        masks = {
            "plastic": cv2.inRange(hsv, a([40, 80, 60]), a([85, 255, 255])),
            "boat": cv2.inRange(hsv, a([100, 120, 60]), a([130, 255, 255])),
            "human": cv2.inRange(hsv, a([0, 120, 70]), a([10, 255, 255]))
                     | cv2.inRange(hsv, a([170, 120, 70]), a([180, 255, 255])),
        }
        kernel = np.ones((5, 5), np.uint8)
        dets = []
        for cat, mask in masks.items():
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            c = max(contours, key=cv2.contourArea)
            x, y, bw, bh = cv2.boundingRect(c)
            if cv2.contourArea(c) / float(w * h) >= 0.01:
                dets.append(self._make(cat, "colour-" + cat, 1.0, x, y, x + bw, y + bh, w, h))
        return dets

    # ---------- main loop ----------
    def _open_cam(self):
        """Returns an object with read() / release(), or None (and sets self.error) on failure."""
        try:
            if config.CAMERA_TYPE == "picamera":
                return PiCam()
            cap = cv2.VideoCapture(config.CAM_INDEX)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.FRAME_W)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.FRAME_H)
            return cap
        except Exception as e:
            self.error = f"camera not available ({e})"
            return None

    def _loop(self):
        cap = self._open_cam()
        last = time.time()
        while True:
            if cap is None:
                time.sleep(2.0)
                cap = self._open_cam()
                continue
            ok, frame = cap.read()
            if not ok or frame is None:
                self.error = "camera not reading - check the ribbon cable / CAMERA_TYPE"
                try:
                    cap.release()
                except Exception:
                    pass
                time.sleep(1.0)
                cap = self._open_cam()
                continue
            if self.error and self.error.startswith("camera"):
                self.error = None

            try:
                dets = self._detect_tflite(frame) if self.backend == "tflite" else self._detect_color(frame)
            except Exception as e:
                self.error = f"detection error: {e}"
                dets = []

            for d in dets:
                x1, y1, x2, y2 = d["box"]
                col = BOX_COLORS.get(d["cat"], (255, 255, 255))
                cv2.rectangle(frame, (x1, y1), (x2, y2), col, 2)
                cv2.putText(frame, f'{d["cat"]} {d["conf"]:.0%}', (x1, max(12, y1 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

            ok2, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            now = time.time()
            self.fps = 0.8 * self.fps + 0.2 * (1.0 / max(now - last, 1e-3))
            last = now
            if ok2:
                with self._lock:
                    self._jpeg = buf.tobytes()
                    self._dets = dets

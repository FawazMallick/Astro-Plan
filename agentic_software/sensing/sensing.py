import threading
import time
from collections import deque

import numpy as np
from ultralytics import YOLO

from common.data_types import state, detection, view


class Sensing:

    def __init__(self, fx, fy, cx, cy, rate=30, history_len=300):
        self.model = YOLO("yolov8n.pt")  # weights download automatically on first run
        self.rate = rate                 # Hz, background loop speed
        self.running = False

        # Camera intrinsics (pixels), from the camera's specs
        self.fx = fx  # focal length, horizontal
        self.fy = fy  # focal length, vertical
        self.cx = cx  # image center, u
        self.cy = cy  # image center, v

        # Memory (deque drops the oldest entry once full, so memory stays capped)
        self.objects = []                               # objects in the latest view
        self.view_history = deque(maxlen=history_len)   # recent views (300 at 30 Hz = last 10 s)
        self.state_history = deque(maxlen=history_len)  # recent states

    # Hardware (sim / real subclasses replace these)

    def get_image(self):
        return rgb, depth

    def read_state(self):
        return state

    # Vision

    def find_objects(self, rgb):
        # track() instead of model(): same object keeps the same id between frames
        result = self.model.track(rgb, persist=True, verbose=False)[0]  # rgb: numpy image, BGR order like OpenCV
        boxes = []
        for box in result.boxes:
            u_min, v_min, u_max, v_max = box.xyxy[0].int().tolist()
            boxes.append({
                "label": result.names[int(box.cls)],
                "confidence": float(box.conf),
                "track_id": int(box.id) if box.id is not None else -1,
                "u_min": u_min,
                "v_min": v_min,
                "u_max": u_max,
                "v_max": v_max,
            })
        return boxes

    def add_depth(self, boxes, depth):  # depth: numpy image, meters per pixel
        detections = []
        for b in boxes:
            u_c = (b["u_min"] + b["u_max"]) // 2
            v_c = (b["v_min"] + b["v_max"]) // 2

            # Median depth in a small patch around the center, ignoring 0 (no reading)
            patch = depth[max(v_c - 2, 0):v_c + 3, max(u_c - 2, 0):u_c + 3]
            patch = patch[patch > 0]
            if patch.size == 0:
                continue
            d = float(np.median(patch))

            # Pixels -> meters in drone frame (x forward, y left, z up)
            x = d
            y = -(u_c - self.cx) * d / self.fx
            z = -(v_c - self.cy) * d / self.fy

            detections.append(detection(
                **b,
                x=x,
                y=y,
                z=z,
                distance=(x**2 + y**2 + z**2) ** 0.5,
                width=(b["u_max"] - b["u_min"]) * d / self.fx,
                height=(b["v_max"] - b["v_min"]) * d / self.fy,
            ))
        return detections

    # Capture (called by the background loop)

    def get_view(self):
        rgb, depth = self.get_image()
        height, width = rgb.shape[:2]
        boxes = self.find_objects(rgb)
        objects = self.add_depth(boxes, depth)

        # Nearest clump of pixels: 1st percentile of valid depth, so one noisy pixel doesn't count
        valid = depth[depth > 0]
        closest = float(np.percentile(valid, 1)) if valid.size else float("inf")

        v = view(width, height, objects, closest, time.time())
        self.objects = objects
        self.view_history.append(v)
        return v

    def get_state(self):
        s = self.read_state()
        self.state_history.append(s)
        return s

    # Background loop: capture at camera speed so safety always has fresh data

    def loop(self):
        while self.running:
            start = time.time()
            self.get_view()
            self.get_state()
            time.sleep(max(0.0, 1 / self.rate - (time.time() - start)))  # YOLO time counts toward the period

    def start(self):
        self.running = True
        threading.Thread(target=self.loop, daemon=True).start()

    def stop(self):
        self.running = False

    # What the tools call (read the latest capture, never grab a new frame)

    def latest_view(self):
        return self.view_history[-1] if self.view_history else None

    def latest_state(self):
        return self.state_history[-1] if self.state_history else None

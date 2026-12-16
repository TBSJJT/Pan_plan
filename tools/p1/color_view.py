"""Rectify the original MJPG in the same pixel coordinates as image_rect."""
from collections import deque
import time

import cv2 as cv
import numpy as np


def stamp(msg):
    t = msg.header.stamp
    return t.sec, t.nanosec


class ColorView:
    def __init__(self):
        self.frames = deque(maxlen=12)
        self.results = deque(maxlen=12)
        self.depths = deque(maxlen=12)
        self.calibration = self.maps = None

    def camera_info(self, info):
        key = (info.width, info.height, info.distortion_model, tuple(info.k),
               tuple(info.d), tuple(info.r), tuple(info.p))
        if key == self.calibration:
            return
        if info.distortion_model != 'plumb_bob':
            raise ValueError('Expected DCXW100 plumb_bob calibration')
        self.maps = cv.initUndistortRectifyMap(
            np.asarray(info.k).reshape(3, 3), np.asarray(info.d),
            np.asarray(info.r).reshape(3, 3), np.asarray(info.p).reshape(3, 4)[:, :3],
            (info.width, info.height), cv.CV_16SC2)
        self.calibration = key

    def color(self, msg):
        self.frames.append((time.monotonic(), stamp(msg), msg))

    def detections(self, msg):
        tag = next((d for d in msg.detections if d.id == 0), None)
        self.results.append((stamp(msg), tag))

    def tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == 'robot_tag_0':
                self.depths.append((stamp(t), t.transform.translation.z))

    def select(self, now):
        # An empty detection is a valid result and clears any previous box.
        if self.maps is None or not self.frames or now - self.frames[-1][0] > .25:
            return None, None, None
        results = dict(self.results)
        for arrival, key, msg in reversed(self.frames):
            if now - arrival > .15:
                break
            if key in results:
                return msg, results[key], dict(self.depths).get(key)
        return self.frames[-1][2], None, None

    def decode(self, frame):
        bgr = cv.imdecode(np.frombuffer(frame.data, np.uint8), cv.IMREAD_COLOR)
        if bgr is None or bgr.shape[:2] != self.maps[0].shape[:2]:
            raise RuntimeError('Unexpected JPEG size or invalid camera frame')
        return cv.remap(bgr, *self.maps, cv.INTER_LINEAR)


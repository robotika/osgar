"""Generate one JPEG and print a timestamped AprilTag detection."""

import cv2
import numpy as np

from osgar.node import Node


class TagImage(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        bus.register('jpeg')

    def run(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)
        tag = cv2.aruco.generateImageMarker(dictionary, 7, 160)
        frame = np.full((240, 240), 255, dtype=np.uint8)
        frame[40:200, 40:200] = tag
        ok, jpeg = cv2.imencode('.jpg', frame)
        if not ok:
            raise RuntimeError('Could not encode the AprilTag demo image')
        self.publish('jpeg', jpeg.tobytes())


class ResultPrinter(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        # The ZMQ router waits for every node to register, including input-only nodes.
        bus.register()

    def on_result(self, data):
        print(f"AprilTag IDs {data['detections'][0]}, image time {data['image_time_us']} us, "
              f"result time {self.time}", flush=True)
        self.bus.request_stop()

"""
  AprilTag processing Node
"""

import math
from datetime import timedelta

import av
import cv2
import numpy as np

from osgar.node import Node


class AprilTag(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        apriltag_type = config.get('type', '25h9')
        self.dict_apriltag = {
            '16h5': cv2.aruco.DICT_APRILTAG_16h5,
            '25h9': cv2.aruco.DICT_APRILTAG_25h9,
            '36h11': cv2.aruco.DICT_APRILTAG_36h11,
        }[apriltag_type]
        self.latest_only = config.get('latest_only', False)
        if not isinstance(self.latest_only, bool):
            raise ValueError('latest_only must be boolean')
        self.bundle_results = config.get('bundle_results', False)
        if not isinstance(self.bundle_results, bool):
            raise ValueError('bundle_results must be boolean')
        if self.bundle_results:
            bus.register('apriltags', 'targets', 'image_time_us',
                         bundles={'result': ['apriltags', 'image_time_us']})
        else:
            bus.register('apriltags', 'targets')
        self.images_dropped = 0
        self.processed_until = None
        if self.latest_only:
            bus.register('images_dropped')
        self.codec = av.CodecContext.create('hevc', 'r')  # h265

    def detect_april_tags(self, image):
        dictionary = cv2.aruco.getPredefinedDictionary(self.dict_apriltag)
        parameters = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        markerCorners, markerIds, rejectedCandidates = detector.detectMarkers(image)
        if markerCorners is None or markerIds is None:
            return [[], []]
        assert len(markerCorners) == len(markerIds), (markerCorners, markerIds)
        return [[int(x) for x in markerIds.reshape(-1)],
                [[[int(a), int(b)] for a, b in x.reshape(-1, 2)] for x in markerCorners]]

    def corners_to_dist(self, corners):
        center_x = sum([x for x, _ in corners])/4.0
        center_y = sum([y for _, y in corners])/4.0
        size = sum([math.hypot(x - center_x, y - center_y) for x, y in corners])/4.0
        return 1.3 * 35.0/size  # GG factor

    def corners_to_angle(self, corners):
        center_x = sum([x for x, _ in corners])/4.0
        width = 1920
        return math.radians(69/2)*(width/2 - center_x)/(width/2)

    def process_and_publish(self, img):
        tags = self.detect_april_tags(img)
        if self.verbose and tags[0]:
            print(self.time, tags, [self.corners_to_dist(c) for c in tags[1]])
        if self.bundle_results:
            image_time_us = self.time // timedelta(microseconds=1)
            self.publish_bundle('result', {'apriltags': tags, 'image_time_us': image_time_us})
        else:
            self.publish('apriltags', tags)
        targets = [[self.corners_to_dist(c), self.corners_to_angle(c)] for c in tags[1]]
        self.publish('targets', targets)
        if self.latest_only:
            # Use the logged completion timestamp so replay can reproduce drops.
            self.processed_until = self.publish('images_dropped', self.images_dropped)

    def is_stale(self):
        return self.processed_until is not None and self.time <= self.processed_until

    def drop_image(self):
        self.images_dropped += 1
        self.publish('images_dropped', self.images_dropped)

    def on_jpeg(self, data):
        if self.is_stale():
            self.drop_image()
            return
        nparr = np.frombuffer(data, np.uint8)
        img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        self.process_and_publish(img)

    def on_video(self, data):
        if self.bundle_results:
            raise ValueError('AprilTag bundle_results requires JPEG input')
        stale = self.is_stale()
        try:
            packets = self.codec.parse(data)
            for packet in packets:
                try:
                    frames = self.codec.decode(packet)
                    for frame in frames:
                        # Keep feeding the decoder for inter-frame references.
                        if stale:
                            self.drop_image()
                            continue
                        img = frame.to_ndarray(format='bgr24')
                        if img is not None:
                            self.process_and_publish(img)
                except av.error.FFmpegError:
                    # Ignore decoding errors from incomplete packets/keyframes at startup
                    pass
        except av.error.FFmpegError:
            # Ignore parsing errors from incomplete streams
            pass

# vim: expandtab sw=4 ts=4

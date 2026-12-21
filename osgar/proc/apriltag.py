"""
  AprilTag processing Node
"""

import math
from collections import OrderedDict
from datetime import timedelta

import av
import cv2
import numpy as np

from osgar.node import Node


MICROSECOND = timedelta(microseconds=1)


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
        members = ['apriltags', 'image_time_us']
        self.capture_timestamps = config.get('capture_timestamps', False)
        if self.capture_timestamps:
            members += ['capture_time_us', 'capture_sequence']
        if self.capture_timestamps == 'recording':
            members.append('depthai_time_us')
        outputs = ['targets', *members]
        if self.latest_only:
            outputs.append('images_dropped')
        bus.register(*outputs, bundles={'result': members})
        self.pending_video = OrderedDict()
        self.video_packet_id = 0
        self.images_dropped = 0
        self.processed_until = None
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

    def process_and_publish(self, img, image_time_us, capture_time_us=None, capture_sequence=None,
                            depthai_time_us=None):
        tags = self.detect_april_tags(img)
        if self.verbose and tags[0]:
            print(self.time, tags, [self.corners_to_dist(c) for c in tags[1]])
        result = {'apriltags': tags, 'image_time_us': image_time_us}
        if self.capture_timestamps:
            result.update(capture_time_us=capture_time_us, capture_sequence=capture_sequence)
        if self.capture_timestamps == 'recording':
            result['depthai_time_us'] = depthai_time_us
        self.publish_bundle('result', result)
        targets = [[self.corners_to_dist(c), self.corners_to_angle(c)] for c in tags[1]]
        self.publish('targets', targets)
        if self.latest_only:
            # Use the logged completion timestamp so replay can reproduce drops.
            self.processed_until = self.publish('images_dropped', self.images_dropped)

    def is_stale(self, image_time_us):
        return self.processed_until is not None and image_time_us <= self.processed_until // MICROSECOND

    def drop_image(self):
        self.images_dropped += 1
        self.publish('images_dropped', self.images_dropped)

    def on_jpeg(self, data):
        image_time_us = self.time // MICROSECOND
        if self.is_stale(image_time_us):
            self.drop_image()
            return
        nparr = np.frombuffer(data, np.uint8)
        img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        self.process_and_publish(img, image_time_us)

    def on_timed_video(self, data):
        """Decode one complete HEVC access unit with its camera sequence and time."""
        if not self.capture_timestamps:
            raise ValueError('timed_video requires capture_timestamps')
        depthai_time_us = None
        if 'sequence_time' in data:
            # Earlier experiment logs delivered the sequence and timestamp as a pair.
            sequence, capture_time_us = data['sequence_time']
            if self.capture_timestamps == 'recording':
                depthai_time_us = capture_time_us
                capture_time_us = data['capture_time_us']
        else:
            sequence = data['sequence']
            capture_time_us = data['capture_time_us']
        packet = av.Packet(data['video'])
        self.video_packet_id += 1
        packet.pts = self.video_packet_id
        self.pending_video[packet.pts] = (self.time // MICROSECOND, capture_time_us, sequence, depthai_time_us)
        # Corrupt packets may never yield a decoded frame.
        if len(self.pending_video) > 256:
            self.pending_video.popitem(last=False)
        try:
            frames = self.codec.decode(packet)
        except av.error.FFmpegError:
            self.pending_video.pop(packet.pts, None)
            return
        for frame in frames:
            timing = self.pending_video.pop(frame.pts, None)
            if timing is None:
                continue
            if self.is_stale(timing[0]):
                self.drop_image()
                continue
            self.process_and_publish(frame.to_ndarray(format='bgr24'), *timing)

    def on_video(self, data):
        input_time_us = self.time // MICROSECOND
        try:
            packets = self.codec.parse(data)
        except av.error.FFmpegError:
            # Ignore parsing errors from incomplete streams.
            return
        for packet in packets:
            # The input stream carries bytes without timestamps. The parser can
            # assemble a packet across messages, so use the time it became available.
            packet.pts = input_time_us
            try:
                frames = self.codec.decode(packet)
            except av.error.FFmpegError:
                # The stream may begin partway through a group of pictures.
                continue
            for frame in frames:
                # Preserve the packet's input time across decoder delay and reordering.
                image_time_us = input_time_us if frame.pts is None else frame.pts
                if self.is_stale(image_time_us):
                    self.drop_image()
                    continue
                img = frame.to_ndarray(format='bgr24')
                if img is not None:
                    self.process_and_publish(img, image_time_us)

# vim: expandtab sw=4 ts=4

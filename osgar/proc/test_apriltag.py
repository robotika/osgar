import unittest
from datetime import timedelta
from unittest.mock import MagicMock, call, patch
from pathlib import Path

import cv2

from osgar.proc.apriltag import AprilTag


class AprilTagTest(unittest.TestCase):
    def test_latest_skips_backlogged_images_without_moving_cutoff(self):
        bus = MagicMock()
        node = AprilTag({'latest_only': True}, bus)
        bus.register.assert_called_once_with(
            'targets', 'apriltags', 'image_time_us', 'images_dropped',
            bundles={'result': ['apriltags', 'image_time_us']})
        node.detect_april_tags = MagicMock(return_value=[[], []])
        node.codec = MagicMock()
        frame = MagicMock()
        frame.pts = None
        packet = MagicMock()
        node.codec.parse.return_value = [packet]
        node.codec.decode.return_value = [frame]

        with patch('osgar.proc.apriltag.cv2.imdecode') as imdecode:
            node.time = timedelta(seconds=1)
            bus.publish.return_value = timedelta(seconds=2)
            node.on_jpeg(b'first')

            node.time = timedelta(seconds=2)
            bus.publish.return_value = timedelta(seconds=4)
            node.on_jpeg(b'queued jpeg')
            node.on_video(b'queued video')
            imdecode.assert_called_once()
            node.codec.decode.assert_called_once_with(packet)
            frame.to_ndarray.assert_not_called()
            node.detect_april_tags.assert_called_once()

            node.time = timedelta(seconds=3)
            node.on_video(b'fresh video')
            frame.to_ndarray.assert_called_once_with(format='bgr24')
            self.assertEqual(node.detect_april_tags.call_count, 2)

        self.assertEqual(
            [entry for entry in bus.publish.call_args_list if entry.args[0] == 'images_dropped'],
            [call('images_dropped', count) for count in (0, 1, 2, 2)],
        )

    def test_video_bundle_preserves_packet_time_across_decoder_delay(self):
        bus = MagicMock()
        node = AprilTag({}, bus)
        node.detect_april_tags = MagicMock(return_value=[[], []])
        first_packet, next_packet, frame = MagicMock(), MagicMock(), MagicMock()
        node.codec = MagicMock()
        node.codec.parse.side_effect = [[first_packet], [next_packet]]

        def decode(packet):
            if packet is first_packet:
                return []
            frame.pts = first_packet.pts
            return [frame]

        node.codec.decode.side_effect = decode
        node.time = timedelta(seconds=1, microseconds=123)
        node.on_video(b'first')
        bus.publish_bundle.assert_not_called()
        node.time = timedelta(seconds=2)
        node.on_video(b'next')
        bus.publish_bundle.assert_called_once_with(
            'result', {'apriltags': [[], []], 'image_time_us': 1_000_123}, input_derived=True)

    def test_capture_timestamps_requires_boolean(self):
        for value in ('recording', 'recording_only', 1):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'capture_timestamps must be boolean'):
                AprilTag({'capture_timestamps': value}, MagicMock())

    def test_timed_video_matches_reordered_frames_to_camera_metadata(self):
        bus = MagicMock()
        node = AprilTag({'capture_timestamps': True}, bus)
        node.detect_april_tags = MagicMock(return_value=[[], []])
        node.codec = MagicMock()
        first_frame, second_frame = MagicMock(pts=1), MagicMock(pts=2)
        node.codec.decode.side_effect = [[], [second_frame, first_frame]]
        for i in (1, 2):
            node.time = timedelta(seconds=i)
            node.on_timed_video({'video': b'access unit', 'sequence': i + 10,
                                 'capture_time_us': i * 1_000_000 - 10})
        results = [entry.args[1] for entry in bus.publish_bundle.call_args_list]
        self.assertEqual([(r['image_time_us'], r['capture_time_us'], r['capture_sequence'])
                          for r in results], [(2_000_000, 1_999_990, 12), (1_000_000, 999_990, 11)])
        node.codec.parse.assert_not_called()

    def test_timed_video_accepts_individual_sequence_and_capture_fields(self):
        bus = MagicMock()
        node = AprilTag({'capture_timestamps': True}, bus)
        node.detect_april_tags = MagicMock(return_value=[[], []])
        node.codec = MagicMock()
        node.codec.decode.return_value = [MagicMock(pts=1)]
        node.time = timedelta(seconds=2)
        node.on_timed_video({'video': b'access unit', 'sequence': 7, 'capture_time_us': 1_900_000})
        bus.publish_bundle.assert_called_once_with('result', {
            'apriltags': [[], []], 'image_time_us': 2_000_000,
            'capture_time_us': 1_900_000, 'capture_sequence': 7,
        }, input_derived=True)

    def test_detect_april_tags(self):
        config = {}
        bus = MagicMock()
        node = AprilTag(config, bus)

        image = cv2.imread(str(Path(__file__).parent / "april-tags.jpg"), 0)
        tags = node.detect_april_tags(image)
        self.assertEqual(tags[0], [3, 4, 1, 2])
        self.assertEqual(len(tags[1][0]), 4)
        self.assertEqual(tags[1][0][0], [664, 684])

    def test_corners_to_dist(self):
        config = {}
        bus = MagicMock()
        node = AprilTag(config, bus)

        tags = [[5], [[[1392, 879], [1340, 878], [1338, 827], [1389, 827]]]]  # 0:00:11.570785
        self.assertAlmostEqual(node.corners_to_dist(tags[1][0]), 1.249184833037426)
        tags = [[5], [[[1903, 1001], [1795, 997], [1789, 898], [1891, 901]]]]  # 0:00:12.870132
        self.assertAlmostEqual(node.corners_to_dist(tags[1][0]), 0.6288112907630552)

    def test_corners_to_angle(self):
        config = {}
        bus = MagicMock()
        node = AprilTag(config, bus)

        tags = [[5], [[[1392, 879], [1340, 878], [1338, 827], [1389, 827]]]]  # 0:00:11.570785
        self.assertAlmostEqual(node.corners_to_angle(tags[1][0]), -0.2538704115488783)


if __name__ == '__main__':
    unittest.main()

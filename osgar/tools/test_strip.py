import os
import tempfile
import unittest
from unittest.mock import patch

from osgar.bundle_replay import BundleReplay, read_header
from osgar.bus import Bus
from osgar.lib.serialize import serialize
from osgar.logger import LogReader, LogWriter, lookup_stream_names
from osgar.tools.strip import main


class StripTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.src = os.path.join(directory.name, 'src.log')
        self.dst = os.path.join(directory.name, 'dst.log')

    def check_strip(self, args, expected):
        with patch('sys.argv', ['strip', self.src, *args, '--out', self.dst]):
            main()
        names = lookup_stream_names(self.dst)
        self.assertEqual(names, lookup_stream_names(self.src))
        with LogReader(self.dst) as reader:
            manifests = read_header(reader)
        self.assertEqual(set(manifests), {'oak.video'})
        links = [('oak.video', 'app.video'), ('oak.seq', 'app.seq')]
        plan = BundleReplay(names, manifests, 'app', links, strict=False)
        with LogReader(self.dst) as reader:
            self.assertEqual([(plan.inputs[key], value) for _, key, value in plan.events(reader)], expected)

    def test_strip(self):
        with LogWriter(filename=self.src) as writer:
            oak = Bus(writer).handle('oak')
            oak.register('depth', 'seq', 'color', bundles={'frame': ['depth', 'seq'], 'video': ['color']})
            oak.publish_bundle('frame', {'depth': b'depth', 'seq': 3})
            oak.publish_bundle('video', {'color': b'color'})
        video = ('video', {'color': b'color'})
        self.check_strip(['--remove', 'oak.depth'], [('seq', 3), video])
        self.check_strip(['--remove', '1', '2'], [video])
        self.check_strip(['--keep', 'oak.video'], [video])

    def test_legacy_markers(self):
        with LogWriter(filename=self.src) as writer:
            writer.register('oak.depth')
            writer.register('oak.seq')
            writer.register('oak.color')
            writer.write(0, b"{'bundles': {'oak.frame': ['oak.depth', 'oak.seq'], 'oak.video': ['oak.color']}}")
            dt = writer.write(0, b"{'bundle': 'oak.frame', 'null': []}")
            writer.write(1, serialize(b'depth'), dt=dt)
            writer.write(2, serialize(3), dt=dt)
            dt = writer.write(0, b"{'bundle': 'oak.video', 'null': []}")
            writer.write(3, serialize(b'color'), dt=dt)
        self.check_strip(['--remove', 'oak.depth'], [('seq', 3), ('video', {'color': b'color'})])

import os
import tempfile
import unittest
from datetime import timedelta
from types import SimpleNamespace
from unittest.mock import patch

from osgar.bus import Bus, LogBusHandler
from osgar.bundle_replay import BundleReplay, read_header
from osgar.lib.serialize import deserialize
from osgar.logger import LogReader, LogWriter, lookup_stream_names
from osgar.replay import replay


class BundleProducer:
    def __init__(self, config, bus):
        self.bus = bus
        bus.register('a', 'b:gz', 'c', bundles={'triplet': ['a', 'b', 'c']})


class BundleConsumer:
    def __init__(self, config, bus):
        self.bus = bus


class BundleTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.logfile = os.path.join(directory.name, 'bundle.log')
        self.regenerated = os.path.join(directory.name, 'regenerated.log')
        self.links = [
            ['oak.a', 'stereo.raw'],
            ['oak.triplet[c,a]', 'stereo.pair[right,left]'],
            ['oak.triplet[b,c]', 'stereo.other[left,right]'],
        ]
        self.config = {'version': 2, 'robot': {
            'modules': {
                'oak': {'driver': 'osgar.test_bundle:BundleProducer'},
                'stereo': {'driver': 'osgar.test_bundle:BundleConsumer'},
            },
            'links': self.links,
        }}
        self.values = {'c': b'C', 'a': b'A', 'b': b'B'}
        self.time = timedelta(seconds=1)

    def replay(self, module, *, force=False, output=None):
        instance = replay(SimpleNamespace(logfile=self.logfile, config=None, params=None,
                                          module=module, debug=False, ignore=None,
                                          force=force, duration=None, output=output))
        self.addCleanup(instance.bus.reader.close)
        return instance.bus

    def test_round_trip_with_equal_timestamps(self):
        with LogWriter(filename=self.logfile, note='bundle test') as writer:
            writer.write(0, repr(self.config).encode('ascii'))
            bus = Bus(writer)
            oak = bus.handle('oak')
            BundleProducer({}, oak)
            stereo = bus.handle('stereo')
            for link in self.links:
                bus.connect(*link)
            with self.assertRaises(ValueError):
                bus.connect('oak.triplet[a,c]', 'stereo.invalid[left,left]')
            real_write = writer.write

            def fixed_write(stream_id, data, dt=None):
                return real_write(stream_id, data, dt=self.time if dt is None else dt)

            with patch.object(writer, 'write', side_effect=fixed_write):
                oak.publish_bundle('triplet', self.values)
                oak.publish('a', b'alone')
                oak.publish_bundle('triplet', self.values)

            expected_batch = [(self.time, 'raw', b'A'),
                              (self.time, 'pair', {'right': b'C', 'left': b'A'}),
                              (self.time, 'other', {'left': b'B', 'right': b'C'})]
            expected = expected_batch + [(self.time, 'raw', b'alone')] + expected_batch
            self.assertEqual([stereo.listen() for _ in expected], expected)
        with LogReader(self.logfile, only_stream_id=2) as reader:
            self.assertEqual([deserialize(raw) for _, _, raw in reader], [b'B', b'B'])
        for force in (False, True):
            receiver = self.replay('stereo', force=force)
            self.assertEqual([receiver.listen() for _ in expected], expected)
        producer = self.replay('oak')
        self.assertEqual(producer.publish_bundle('triplet', self.values), self.time)
        self.assertEqual(producer.publish('a', b'alone'), self.time)
        self.assertEqual(producer.publish_bundle('triplet', self.values), self.time)

        producer = self.replay('oak', force=True, output=self.regenerated)
        producer.publish_bundle('triplet', self.values)
        producer.writer.close()
        names = lookup_stream_names(self.regenerated)
        with LogReader(self.regenerated) as reader:
            manifests = read_header(reader)
        plan = BundleReplay(names, manifests, 'stereo', self.links, strict=True)
        with LogReader(self.regenerated) as reader:
            inputs = LogBusHandler(reader, plan.inputs, plan.outputs, events=plan.events(reader))
            self.assertEqual(inputs.listen()[1:], expected_batch[0][1:])
            self.assertEqual(inputs.listen()[1:], expected_batch[1][1:])

    def test_null_member_and_truncation(self):
        with LogWriter(filename=self.logfile, note='null bundle') as writer:
            writer.write(0, repr(self.config).encode('ascii'))
            bus = Bus(writer)
            oak = bus.handle('oak')
            oak.config_out = ['c:null']
            BundleProducer({}, oak)
            oak.publish_bundle('triplet', self.values)
        producer = self.replay('oak')
        producer.publish_bundle('triplet', dict(self.values, c=b'different'))
        receiver = self.replay('stereo')
        self.assertEqual(receiver.listen()[1:], ('raw', b'A'))
        with self.assertRaisesRegex(ValueError, 'selected :null'):
            receiver.listen()

        with open(self.logfile, 'r+b') as handle:
            handle.truncate(os.path.getsize(self.logfile) - 1)
        receiver = self.replay('stereo', force=True)
        with self.assertRaises(SystemExit):
            receiver.listen()

    def test_serialization_failure_does_not_log_or_deliver_partial_batch(self):
        with LogWriter(filename=self.logfile, note='serialization test') as writer:
            writer.write(0, repr(self.config).encode('ascii'))
            bus = Bus(writer)
            oak = bus.handle('oak')
            BundleProducer({}, oak)
            stereo = bus.handle('stereo')
            for link in self.links:
                bus.connect(*link)
            with self.assertRaises(TypeError):
                oak.publish_bundle('triplet', dict(self.values, c=object()))
            self.assertTrue(stereo.queue.empty())
            oak.publish_bundle('triplet', self.values)
        receiver = self.replay('stereo')
        self.assertEqual(receiver.listen()[1:], ('raw', b'A'))
        self.assertEqual(receiver.listen()[1:], ('pair', {'right': b'C', 'left': b'A'}))
        self.assertEqual(receiver.listen()[1:], ('other', {'left': b'B', 'right': b'C'}))
        with self.assertRaises(SystemExit):
            receiver.listen()

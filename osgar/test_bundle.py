import os
import tempfile
import unittest
from datetime import timedelta
from types import SimpleNamespace
from unittest.mock import patch

from osgar.bus import Bus, LogBusHandler
from osgar.bundle_replay import BundleReplay, read_header
from osgar.lib.serialize import deserialize
from osgar.logger import LogReader, LogReaderEx, LogWriter, lookup_stream_bundles, lookup_stream_names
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

    def test_frozen_v0_log(self):
        # Independent little-endian fixture. Keep these bytes fixed across writer changes.
        from datetime import datetime, timezone
        from pathlib import Path
        import sys

        if sys.byteorder != 'little':
            self.skipTest('OSGAR container uses native byte order for stream IDs and lengths')
        header = (
            b'Pyr\x00\xea\x07\x01\x02\x03\x04\x05\x00\x00\x00\x00\x00'
            b"\x00\x00\x00\x00\x00\x00\x12\x00{'names': ['p.a']}"
            b"\x00\x00\x00\x00\x00\x00\x19\x00{'names': ['p.a', 'p.b']}"
        )
        legacy = header + b"\x00\x00\x00\x00\x00\x00\x25\x00{'bundles': {'p.ab': ['p.a', 'p.b']}}"
        header += b"\x00\x00\x00\x00\x00\x00\x21\x00{'names': ['p.a', 'p.b', 'p.ab']}"
        manifests = [
            b"\x00\x00\x00\x00\x00\x00\x31\x00{'bundles': {'p.ab': ['p.a', 'p.b']}, 'null': []}",
            b"\x00\x00\x00\x00\x00\x00\x34\x00{'bundles': {'p.ab': ['p.a', 'p.b']}, 'null': ['b']}",
        ]
        marker_v0 = b'\x04\x03\x02\x01\x03\x00\x01\x00\xc0'
        dt = timedelta(microseconds=0x01020304)
        for suppressed, marker in [
            (False, b"\x04\x03\x02\x01\x00\x00\x1e\x00{'bundle': 'p.ab', 'null': []}"),
            (True, b"\x04\x03\x02\x01\x00\x00\x21\x00{'bundle': 'p.ab', 'null': ['b']}"),
        ]:
            with self.subTest(suppressed=suppressed):
                payload = (
                    b'\x04\x03\x02\x01\x01\x00\x01\x00\x07'
                    b'\x04\x03\x02\x01\x02\x00\x01\x00\xc0'
                    b'\x04\x03\x02\x01\x01\x00\x01\x00\x08'
                )
                fixture = header + manifests[suppressed] + marker_v0 + payload
                for recording in (legacy + marker + payload, fixture):
                    Path(self.logfile).write_bytes(recording)
                    with LogReaderEx(self.logfile, names=['p.ab[a]']) as reader:
                        self.assertEqual(list(reader), [(dt, 'p.ab', {'a': 7})])
                    with LogReader(self.logfile) as reader:
                        definitions = read_header(reader)
                    plan = BundleReplay(lookup_stream_names(self.logfile), definitions, 'p', [], strict=True)
                    with LogReader(self.logfile) as reader:
                        expected = {'a': 7} if suppressed else {'a': 7, 'b': None}
                        self.assertEqual(list(plan.events(reader)), [(dt, 'p.ab', expected), (dt, 1, 8)])

                start = datetime(2026, 1, 2, 3, 4, 5, tzinfo=timezone.utc)
                with LogWriter(filename=self.regenerated, start_time=start) as writer:
                    write = writer.write

                    def fixed_write(stream_id, data, dt=None):
                        return write(stream_id, data, dt=now if dt is None else dt)

                    now = timedelta()
                    with patch.object(writer, 'write', side_effect=fixed_write):
                        producer = Bus(writer).handle('p')
                        producer.register('a', 'b:null' if suppressed else 'b', bundles={'ab': ['a', 'b']})
                        now = dt
                        producer.publish_bundle('ab', {'b': 9 if suppressed else None, 'a': 7})
                        producer.publish('a', 8)
                self.assertEqual(Path(self.regenerated).read_bytes(), fixture)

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
        self.assertEqual(lookup_stream_bundles(self.logfile), {'oak.triplet': ['oak.a', 'oak.b', 'oak.c']})
        with LogReaderEx(self.logfile, names=['oak.triplet', 'oak.a']) as reader:
            pair = [(self.time, 'oak.a', b'A'), (self.time, 'oak.triplet', self.values)]
            self.assertEqual(list(reader), pair + [(self.time, 'oak.a', b'alone')] + pair)
        with LogReaderEx(self.logfile) as reader:
            self.assertEqual(next(reader), (self.time, 'oak.triplet', None))
            self.assertEqual(next(reader), (self.time, 'oak.a', b'A'))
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
            self.assertEqual(inputs.listen(), (timedelta(), 'raw', b'A'))
            self.assertEqual(inputs.listen()[1:], expected_batch[1][1:])

    def test_metadata_only_replay_skips_compressed_image(self):
        with LogWriter(filename=self.logfile) as writer:
            oak = Bus(writer).handle('oak')
            oak.register('depth:gz', 'seq', 'time', bundles={'frame': ['depth', 'seq', 'time']})
            dt = oak.publish_bundle('frame', {'depth': b'image', 'seq': 3, 'time': 100})
        with LogReaderEx(self.logfile, names=['oak.frame[time, seq]', 'oak.seq']) as reader:
            with patch('osgar.bundle_replay.deserialize', wraps=deserialize) as decode:
                self.assertEqual(list(reader), [(dt, 'oak.seq', 3), (dt, 'oak.frame', {'time': 100, 'seq': 3})])
                self.assertEqual(decode.call_count, 2)
        for selection in [['oak.frame[missing]'], ['oak.seq[time]'], ['oak.frame[time]', 'oak.frame[seq]']]:
            with self.subTest(selection=selection), self.assertRaises(ValueError):
                LogReaderEx(self.logfile, names=selection)
        names = lookup_stream_names(self.logfile)
        with LogReader(self.logfile) as reader:
            manifests = read_header(reader)
        links = [('oak.seq', 'app.seq'), ('oak.frame[time,seq]', 'app.meta[t,s]')]
        for strict in (True, False):
            plan = BundleReplay(names, manifests, 'app', links, strict=strict)
            with LogReader(self.logfile) as reader, patch('osgar.bundle_replay.deserialize', wraps=deserialize) as decode:
                events = [(ts, plan.inputs[key], value) for ts, key, value in plan.events(reader)]
            self.assertEqual(events, [(dt, 'seq', 3), (dt, 'meta', {'t': 100, 's': 3})])
            self.assertEqual(decode.call_count, 2)

    def test_null_member_and_truncation(self):
        with LogWriter(filename=self.logfile, note='null bundle') as writer:
            writer.write(0, repr(self.config).encode('ascii'))
            bus = Bus(writer)
            oak = bus.handle('oak')
            oak.config_out = ['c:null']
            BundleProducer({}, oak)
            oak.publish_bundle('triplet', self.values)
        with LogReaderEx(self.logfile, names=['oak.triplet']) as reader:
            with self.assertRaisesRegex(ValueError, 'selected :null'):
                next(reader)
        producer = self.replay('oak')
        producer.publish_bundle('triplet', dict(self.values, c=b'different'))
        receiver = self.replay('stereo')
        self.assertEqual(receiver.listen()[1:], ('raw', b'A'))
        with self.assertRaisesRegex(ValueError, 'selected :null'):
            receiver.listen()

        with open(self.logfile, 'r+b') as handle:
            handle.truncate(os.path.getsize(self.logfile) - 1)
        with LogReaderEx(self.logfile, names=['oak.triplet[a]']) as reader:
            self.assertEqual(list(reader), [])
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

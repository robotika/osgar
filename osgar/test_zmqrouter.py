import ast
import datetime
import logging
import os
import pathlib
import shutil
import tempfile
import time
import unittest

from unittest.mock import MagicMock

from threading import Thread

import osgar.logger

from osgar.zmqrouter import _Router, _Bus, record


class Noop:
    def __init__(self, config, bus):
        self.bus = bus
        self.bus.register("output")

    def start(self):
        pass

    def join(self, timeout=None):
        pass


class Publisher:
    def __init__(self, config, bus):
        self.bus = bus
        self.output_name = config["output"].split(":")[0] # drop any possible suffix
        self.bus.register(config["output"])

    def start(self):
        self.thread = Thread(target=self.run)
        self.thread.start()

    def join(self, timeout=None):
        self.thread.join(timeout)

    def run(self):
        count = 10
        for i in range(count):
            dt = self.bus.publish(self.output_name, i)
            time.sleep(0.01)
            #print("  published", i, dt)


class Sleeper:
    def __init__(self, config, bus):
        self.bus = bus
        self.bus.register()

    def start(self):
        self.bus.sleep(0.001)

    def join(self, timeout=None):
        pass


class BundlePublisher(Noop):
    def __init__(self, config, bus):
        self.bus = bus
        bus.register('a', 'b:gz', 'c', bundles={'triplet': ['a', 'b', 'c']})

    def start(self):
        source_time = datetime.timedelta(microseconds=time.monotonic_ns() // 1000)
        reference = self.bus.to_recording_time(source_time)
        if self.bus.to_recording_time(source_time + datetime.timedelta(seconds=1)) != reference + datetime.timedelta(seconds=1):
            raise AssertionError('Clock conversion did not preserve the source interval')
        published = self.bus.publish_bundle('triplet', {'a': b'A', 'b': b'B', 'c': b'C'})
        if not datetime.timedelta(0) <= reference <= published:
            raise AssertionError((reference, published))


class BundleSubscriber(Noop):
    def start(self):
        timestamp, channel, data = self.bus.listen()
        assert channel == 'pair', channel
        self.bus.publish('output', [data['left'], data['right']])


class Listener:
    def __init__(self, config, bus):
        self.bus = bus
        self.bus.register()

    def start(self):
        self.thread = Thread(target=self.run)
        self.thread.start()

    def run(self):
        while True:
            self.bus.listen()

    def join(self, timeout=None):
        self.thread.join(timeout)


class PublisherListener:
    def __init__(self, config, bus):
        self.bus = bus
        self.output_name = config["output"].split(":")[0] # drop any possible suffix
        self.bus.register(config["output"])

    def start(self):
        self.thread = Thread(target=self.run)
        self.thread.start()

    def join(self, timeout=None):
        self.thread.join(timeout)

    def run(self):
        count = 10
        for i in range(count):
            dt, channel, value = self.bus.listen()
            assert value == i
            time.sleep(0.15)
            dt = self.bus.publish(self.output_name, i)
            #print(self.bus.name, dt, channel, value)


class ThreadedPublisher:
    def __init__(self, config, bus):
        self.bus = bus
        self.bus.register('raw')
        self.input_thread = None
        self.output_thread = None

    def start(self):
        self.input_thread = Thread(target=self.run_input)
        self.output_thread = Thread(target=self.run_output)
        self.input_thread.start()
        self.output_thread.start()

    def join(self, timeout=None):
        self.input_thread.join(timeout)
        self.output_thread.join(timeout)

    def run_input(self):
        for i in range(10):
            self.bus.publish('raw', b'data from outside')
            if not self.bus.is_alive():
                return

    def run_output(self):
        while True:
            dt, channel, data = self.bus.listen()


class NoQuit:
    def __init__(self, config, bus):
        self.bus = bus
        self.bus.register()

    def start(self):
        self.thread = Thread(target=self.run)
        self.thread.start()

    def join(self, timeout=None):
        self.thread.join(timeout)

    def run(self):
        while True:
            time.sleep(1)


class Test(unittest.TestCase):
    def setUp(self):
        self.tempdir = pathlib.Path(tempfile.mkdtemp(dir=pathlib.Path.cwd()))
        os.environ['OSGAR_LOGS'] = str(self.tempdir)

    def tearDown(self):
        shutil.rmtree(self.tempdir)

    def test_threads(self):
        main()

    def test_bundle_projection(self):
        config = {'version': 2, 'robot': {
            'modules': {
                'oak': {'driver': 'osgar.test_zmqrouter:BundlePublisher'},
                'stereo': {'driver': 'osgar.test_zmqrouter:BundleSubscriber'},
            },
            'links': [['oak.triplet[c,a]', 'stereo.pair[left,right]']],
        }}
        filename = self.tempdir / 'bundle.log'
        record(config, log_filename=str(filename), duration_sec=2)
        stream_id = osgar.logger.lookup_stream_id(filename, 'stereo.output')
        with osgar.logger.LogReader(filename, only_stream_id=stream_id) as reader:
            data = [osgar.lib.serialize.deserialize(raw) for _, _, raw in reader]
        self.assertEqual(data, [[b'C', b'A']])
        marker_id = osgar.logger.lookup_stream_id(filename, 'oak.triplet')
        with osgar.logger.LogReader(filename) as reader:
            records = list(reader)
        self.assertEqual([raw for _, sid, raw in records if sid == marker_id], [b'\xc0'])
        self.assertFalse(any(raw.startswith(b"{'bundle':") for _, sid, raw in records if sid == 0))

    def test_noop(self):
        config = {
            'version': 2,
            'robot': {
                'modules': {
                    "noop": {
                        "driver": "osgar.test_zmqrouter:Noop",
                        "init": {}
                    },
                }, 'links':[]
            }
        }
        record(config, log_filename='noop.log')

    def test_publisher_single(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Publisher",
            "init": { "output": "count"}
        }
        record(config, log_filename='publisher.log')
        with osgar.logger.LogReader(self.tempdir/"publisher.log", only_stream_id=1) as log:
            last_dt = datetime.timedelta()
            count = 0
            for dt, channel, data in log:
                self.assertGreater(dt, last_dt)
                self.assertEqual(int.from_bytes(data, 'little'), count)
                last_dt = dt
                count += 1

    def test_publisher_multi(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        for i in range(3):
            config['robot']['modules'][f'publisher{i}'] = {
                "driver": "osgar.test_zmqrouter:Publisher",
                "init": { "output": f"count{i}" }
            }
        record(config, log_filename='publisher.log')

    def test_publisher_threaded(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher-threaded'] = {
            "driver": "osgar.test_zmqrouter:ThreadedPublisher",
        }
        record(config, log_filename='publisher-threaded.log', duration_sec=3)
        with osgar.logger.LogReader(self.tempdir/"publisher-threaded.log", only_stream_id=1) as log:
            count = sum(1 for _ in log)
            self.assertEqual(count, 10)

    def test_compress(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Publisher",
            "init": { "output": "count:gz"}
        }
        record(config, log_filename='compressed-publisher.log')

    def test_config_overrides(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Publisher",
            "init": { "output": "count" },
            "out": ["count:gz"]
        }
        record(config, log_filename='overridden-publisher.log')
        
        import msgpack
        from osgar.lib.serialize import deserialize
        
        with osgar.logger.LogReader(self.tempdir/"overridden-publisher.log", only_stream_id=1) as log:
            last_dt = datetime.timedelta()
            count = 0
            for dt, channel, data in log:
                self.assertGreater(dt, last_dt)
                
                # Verify that the raw data in the log is indeed compressed (it should be an ExtType with code 42)
                unpacked = msgpack.unpackb(data, raw=False)
                self.assertIsInstance(unpacked, msgpack.ExtType)
                self.assertEqual(unpacked.code, 42)
                
                # Verify that we can successfully deserialize it back to the original count
                self.assertEqual(deserialize(data), count)
                
                last_dt = dt
                count += 1

    def test_null(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Publisher",
            "init": { "output": "count:null"}
        }
        record(config, log_filename='null-publisher.log')

    def test_delays(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher-listener'] = {
            "driver": "osgar.test_zmqrouter:PublisherListener",
            "init": { "output": "count"}
        }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Publisher",
            "init": { "output": "count"}
        }
        config['robot']['links'] = [
            ['publisher.count', 'publisher-listener.count'],
        ]
        record(config, log_filename='delays.log')
        with osgar.logger.LogReader(self.tempdir/"delays.log", only_stream_id=0) as log:
            count = 0
            for dt, channel, data in log:
                data = ast.literal_eval(str(data, 'ascii'))
                if hasattr(data, 'keys') and 'delay' in data.keys():
                    count += 1
                    self.assertGreater(data['delay'], 0.15)
            self.assertEqual(count, 10)

    def test_sleep(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['sleeper'] = {
            "driver": "osgar.test_zmqrouter:Sleeper",
        }
        record(config, log_filename='sleeps.log')

    def test_duration(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['listener'] = {
            "driver": "osgar.test_zmqrouter:Listener",
        }
        record(config, log_filename='duration.log', duration_sec=0.3)

    @unittest.skip("until we figure out what to do with the timeout")
    def test_fail_to_register(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Nonexisting",
            "init": { "output": "count:null"}
        }
        record(config, log_filename='null-publisher.log')

    def test_fail_to_quit(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['publisher'] = {
            "driver": "osgar.test_zmqrouter:Publisher",
            "init": { "output": "count:null"}
        }
        config['robot']['modules']['noquit'] = {
            "driver": "osgar.test_zmqrouter:NoQuit",
        }
        record(config, log_filename='noquit.log')

    def test_fail_to_quit_duration(self):
        config = { 'version': 2, 'robot': { 'modules': {}, 'links': [] } }
        config['robot']['modules']['noquit'] = {
            "driver": "osgar.test_zmqrouter:NoQuit",
        }
        record(config, log_filename='duration-no-quit.log', duration_sec=0.3)


def main():
    nodes = ["listener0", "listener1", "publisher"]
    links = [
        ["publisher.count", "listener0.count"],
        ["publisher.count", "listener1.count"],
    ]

    logger = MagicMock()
    logger.start_time = datetime.datetime.now(datetime.timezone.utc)
    with _Router(logger) as router:
        Thread(target=node_listener, args=("listener0",)).start()
        Thread(target=node_listener, args=("listener1",)).start()
        Thread(target=node_publisher, args=("publisher", "count", 10)).start()

        router.register_nodes(nodes)
        for link_from, link_to in links:
            router.connect(link_from, link_to)
        router.run()
    #print(logger.mock_calls)


def node_listener(name):
    bus = _Bus(name)
    bus.register()
    try:
        expected = 0
        while True:
            dt, channel, data = bus.listen()
            assert data == expected
            expected += 1
            #print(f"  {name}", dt, channel, data)
    except SystemExit:
        bus.request_stop()


def node_publisher(name, channel, count):
    bus = _Bus(name)
    bus.register(channel)
    for i in range(count):
        dt = bus.publish(channel, i)
        #print("  published", i, dt)
    bus.request_stop()


if __name__ == "__main__":
    import sys
    logging.basicConfig(
        stream=sys.stdout,
        level=logging.DEBUG,
        format='%(asctime)s %(name)-16s %(levelname)-8s %(message)s',
    )
    unittest.main()

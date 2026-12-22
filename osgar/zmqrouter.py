import collections
import datetime
import logging
import signal
import subprocess
import sys
import threading
import time


import zmq

import osgar.lib.serialize
import osgar.lib.config
import osgar.logger
from osgar.bundle import endpoint, projection, register_bundles, bundle_values, write_manifest, write_batch
from osgar.lib.serialize import serialize, deserialize, compress

ENDPOINT = "tcp://127.0.0.1:8882"
ASSERT_QUEUE_DELAY = datetime.timedelta(seconds=.1)
STOPPING_TIMEOUT = datetime.timedelta(seconds=2)

g_logger = logging.getLogger(sys.modules[__name__].__spec__.name)


def child(name, module_config, log_level):
    # todo how to inherit logging setup from parent process?
    # a proper way is probably using a config file
    import logging, sys
    #print(logging.getLevelName(log_level))
    logging.basicConfig(
        stream=sys.stdout,
        level=log_level,
        format='%(asctime)s %(name)-16s %(levelname)-8s %(message)s',
    )
    # todo end
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    klass = osgar.lib.config.get_class_by_name(module_config['driver'])
    bus = _Bus(name)
    instance = klass(config=module_config.get('init', {}), bus=bus)
    instance.start()
    g_logger.info(f"{name} running")
    instance.join()
    g_logger.info(f"{name} finished")
    bus.request_stop()
    g_logger.debug(f"{name} stop confirmed")


def record(config, log_prefix=None, log_filename=None, duration_sec=None):
    g_logger.info("recording...")
    with osgar.logger.LogWriter(prefix=log_prefix, filename=log_filename, note=str(sys.argv)) as log:
        log.write(0, bytes(str(config), 'ascii'))
        g_logger.info(log.filename)
        with _Router(log, config=config['robot']['modules']) as router:
            modules = {}
            s = sys.modules[__name__].__spec__
            for module_name, module_config in config['robot']['modules'].items():
                program = f"import {s.name}; {s.name}.child('{module_name}', {module_config}, {logging.root.level})"
                modules[module_name] = subprocess.Popen([sys.executable, "-c", program])

            try:
                router.register_nodes(modules.keys(), timeout=datetime.timedelta(seconds=20))
                links =  config['robot']['links']
                for link_from, link_to in links:
                    router.connect(link_from, link_to)
                duration = datetime.timedelta(seconds=duration_sec) if duration_sec else datetime.timedelta.max
                router.run(duration=duration)
            except Exception as e:
                (etype, evalue, tb) = sys.exc_info()
                import traceback
                traceback.print_tb(tb)
                g_logger.error(str(e))
                router.request_stop(b"exception")

            for module in modules.values():
                try:
                    # always stop within 1s
                    timeout = 1 - (router.now() - router.stopping).total_seconds()
                    if timeout < 0:
                        timeout = 0
                    module.wait(timeout)
                except subprocess.TimeoutExpired:
                    module.kill()
                    module.wait()


class _Router:
    def __init__(self, logger, config=None):
        self.logger = logger
        self.config = config
        self.start_time = self.logger.start_time
        self._context = zmq.Context()
        self.socket = self._context.socket(zmq.ROUTER)
        self.nodes = dict()
        self.delays = dict()
        self.last_listen = dict()
        self.stopped = set()
        self.subscriptions = dict()
        self.stream_id = dict()
        self.bundles = {}
        self.bundle_subscriptions = {}
        self.bundle_ids = {}
        self.listening = set()
        self.stopping = datetime.timedelta()
        self.no_output = set()
        self.compressed_output = set()
        self._saved_sigint = None

    def __enter__(self):
        self.socket.bind(ENDPOINT)
        self._saved_sigint = signal.signal(signal.SIGINT, self.sigint)
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        signal.signal(signal.SIGINT, self._saved_sigint)
        self.socket.close()
        self._context.term()

    def sigint(self, signum, frame):
        # TODO se pipe-to-self trick to tell receive loop it is time to quit
        g_logger.error("ctrl-c")
        self.request_stop(b'ctrl-c')

    def register_nodes(self, nodes, timeout=datetime.timedelta.max):
        # wait for all nodes to "register" their outputs
        nodes = set(bytes(node_name, "ascii") for node_name in nodes)
        for packet in self.receive(timeout=timeout):
            sender, action, *args = packet
            assert action in (b"register", b"register_bundles"), (sender, action, args)
            assert sender not in self.nodes             # we have not registered the node yet
            assert sender in nodes, (sender, nodes)     # it is one of the nodes we expect
            self.nodes[sender] = collections.deque()    # receiving queue
            self.delays[sender] = datetime.timedelta()
            
            node_name = str(sender, 'ascii')
            module_config = self.config.get(node_name, {}) if self.config else {}
            config_out = module_config.get('out', [])

            definitions = {}
            if action == b'register_bundles':
                definitions = deserialize(args[0])
                args = args[1:]
            outputs = []
            for name_and_type in args:
                o, *suffix = name_and_type.split(b':')
                suffix = suffix[0] if suffix else b''
                
                # Resolve overrides from configuration
                o_str = str(o, 'ascii')
                outputs.append(o_str)
                config_suffix = None
                for item in config_out:
                    if item == o_str:
                        # Plain name (no colon modifier) - preserve driver default suffix
                        break
                    elif item.startswith(o_str + ':'):
                        # Overridden with a specific suffix or a trailing empty colon (e.g. 'depth:')
                        config_suffix = bytes(item.split(':', 1)[1], 'ascii')
                        break
                if config_suffix is not None:
                    suffix = config_suffix

                link_from = sender + b"." + o
                idx = self.logger.register(str(link_from, 'ascii'))
                self.stream_id[link_from] = idx
                if suffix == b'null':
                    self.no_output.add(idx)
                    self.compressed_output.discard(idx)
                elif suffix == b'gz':
                    self.compressed_output.add(idx)
                    self.no_output.discard(idx)
                else:
                    self.no_output.discard(idx)
                    self.compressed_output.discard(idx)
            registry = {}
            for name, members in register_bundles(outputs, registry, definitions):
                full_name = f'{node_name}.{name}'
                source = full_name.encode('ascii')
                self.bundles[source] = members
                fields = [f'{node_name}.{m}' for m in members]
                suppressed = [m for m, field in zip(members, fields)
                              if self.stream_id[field.encode('ascii')] in self.no_output]
                self.bundle_ids[source] = write_manifest(self.logger, full_name, fields, suppressed)
            if self.nodes.keys() == nodes:
                return
        raise RuntimeError("unexpected stop")

    def connect(self, link_from, link_to):
        source, selected = endpoint(link_from)
        target, fields = endpoint(link_to)
        source = source.encode('ascii')
        receiver, channel = target.encode('ascii').split(b'.')
        if source in self.bundles:
            indexes, fields = projection(self.bundles[source], selected, fields)
            self.bundle_subscriptions.setdefault(source, []).append(
                (receiver, channel, indexes, [field.encode('ascii') for field in fields]))
        elif selected is not None or fields is not None:
            raise ValueError(f'Selectors require a bundle output: {link_from}')
        else:
            assert source in self.stream_id, (source, self.stream_id.keys())
            self.subscriptions.setdefault(source, []).append((receiver, channel))
        g_logger.info(f"connect {link_from} -> {link_to}")

    def run(self, *, duration=datetime.timedelta.max):
        # answer all connected nodes that it is ok to run now (connections are set up)
        for node_name in self.nodes:
            self.socket.send_multipart([node_name, b"", b"start"])

        for packet in self.receive(duration=duration):
            sender, action, *args = packet
            getattr(self, str(action, 'ascii'))(sender, *args)

        for sender, delay in self.delays.items():
            if delay > ASSERT_QUEUE_DELAY:
                g_logger.error(f"{str(sender, 'ascii')} max delay: {delay}")
            else:
                g_logger.info(f"{str(sender, 'ascii')} max delay: {delay}")

    def receive(self, *, hz=10, timeout=datetime.timedelta.max, duration=datetime.timedelta.max):
        socket = self.socket
        poller = zmq.Poller()
        poller.register(socket, zmq.POLLIN)
        start_time = self.now()
        while True:
            now = self.now()
            running_time = now - start_time
            if running_time > timeout:
                raise RuntimeError("timeout")
            if not self.stopping and running_time > duration:
                self.request_stop(b"duration")
            if self.stopping and now - self.stopping > STOPPING_TIMEOUT:
                g_logger.error(f'failed to stop within timeout of {STOPPING_TIMEOUT}, exiting anyway')
                for name, q in self.nodes.items():
                    if len(q) > 0:
                        g_logger.error(f"{name} queue: {len(q)}")
                g_logger.error(f"still running: {self.nodes.keys() - self.stopped}")
                return
            if self.stopping and len(self.nodes.keys() - self.stopped) == 0:
                g_logger.info('all done, stopping')
                return
            obj = dict(poller.poll(1000//hz))
            if socket in obj and obj[socket] == zmq.POLLIN:
                packet = socket.recv_multipart()
                yield (packet[0], *packet[2:]) # drop frame separator from REQ socket

    def listen(self, sender):
        assert sender.endswith(b'-listen')
        node_name = sender[:-len(b'-listen')]
        queue = self.nodes[node_name]
        if len(queue) == 0:
            self.listening.add(node_name)
        else:
            packet = queue.popleft()[1]
            assert packet[0] == sender, (packet[0], sender)
            self.socket.send_multipart(packet)
            self.last_listen[node_name] = self.now()

    def publish(self, sender, channel, data):
        dt = self.now()
        dt_uint32 = osgar.logger.format_timedelta(dt)
        self.socket.send_multipart([sender, b"", b"publish", dt_uint32])
        link_from = sender + b"." + channel
        for node_name, input_channel in self.subscriptions.get(link_from, []):
            self.send(node_name, b'listen', dt, input_channel, data)
        stream_id = self.stream_id[link_from]
        if stream_id in self.no_output:
            data = osgar.lib.serialize.serialize(None)
        elif stream_id in self.compressed_output:
            data = osgar.lib.serialize.compress(data)
        self.logger.write(stream_id, data, dt)

        self._report_delay(sender, channel, dt)

    def publish_bundle(self, sender, name, input_derived, *values):
        source = sender + b'.' + name
        members = self.bundles[source]
        if len(values) != len(members):
            raise ValueError(f'Wrong number of members for {source}')
        sources = [sender + b'.' + member.encode('ascii') for member in members]
        packets = []
        for link, raw in zip(sources, values):
            stream_id = self.stream_id[link]
            if stream_id in self.no_output:
                raw = serialize(None)
            elif stream_id in self.compressed_output:
                raw = compress(raw)
            packets.append((stream_id, raw))
        dt = write_batch(self.logger, self.bundle_ids[source], packets, dt=self.now())
        for link, raw in zip(sources, values):
            for receiver, channel in self.subscriptions.get(link, ()):
                self.send(receiver, b'listen', dt, channel, raw)
        for receiver, channel, indexes, fields in self.bundle_subscriptions.get(source, ()):
            payload = [part for field, index in zip(fields, indexes) for part in (field, values[index])]
            self.send(receiver, b'bundle', dt, channel, *payload)
        self.socket.send_multipart([sender, b'', b'publish', osgar.logger.format_timedelta(dt)])
        if input_derived == b'1':
            self._report_delay(sender, name, dt)

    def _report_delay(self, sender, channel, dt):
        delay = dt - self.last_listen.get(sender, dt)
        if self.delays.get(sender, datetime.timedelta()) < delay:
            self.delays[sender] = delay
        if delay > ASSERT_QUEUE_DELAY:
            self.report_error(name=sender, delay=delay.total_seconds(), channel=channel)

    def request_stop(self, sender):
        # confirm
        dt_uint32 = osgar.logger.format_timedelta(self.now())
        packet = [sender, b"", b"quit", dt_uint32]
        self.socket.send_multipart(packet)
        assert sender not in self.stopped
        self.stopped.add(sender)
        if self.stopping:
            return
        g_logger.info(f"{str(sender, 'ascii')} requested stop")
        self.stopping = self.now()
        for node_name in self.nodes:
            if node_name != sender:
                self.send(node_name, b"quit", self.stopping)

    def is_alive(self, sender):
        dt_uint32 = osgar.logger.format_timedelta(self.now())
        self.socket.send_multipart([sender, b"", b"quit" if self.stopping else b"is_alive", dt_uint32])

    def monotonic_start(self, sender):
        microseconds = self.logger.monotonic_start // datetime.timedelta(microseconds=1)
        self.socket.send_multipart([sender, b'', serialize(microseconds)])

    def send(self, node_name, action, dt, *args):
        dt_uint32 = osgar.logger.format_timedelta(dt)
        packet = [node_name+b'-listen', b"", action, dt_uint32, *args]
        if node_name in self.listening:
            self.listening.remove(node_name)
            self.socket.send_multipart(packet)
            self.last_listen[node_name] = dt
        else:
            self.nodes[node_name].append((dt, packet))

    def now(self):
        return datetime.datetime.now(datetime.timezone.utc) - self.start_time

    def report_error(self, **err):
        self.logger.write(0, bytes(str(err), encoding='ascii'))
        g_logger.error(str(err))


class _Bus:
    def __init__(self, name):
        self.lock_publish = threading.Lock()
        self.lock_listen = threading.Lock()
        self.name = name
        context = zmq.Context()
        self.sock_publish = context.socket(zmq.REQ)
        self.sock_publish.setsockopt_string(zmq.IDENTITY, name)
        self.sock_publish.connect(ENDPOINT)
        self.sock_listen = context.socket(zmq.REQ)
        self.sock_listen.setsockopt_string(zmq.IDENTITY, name+'-listen')
        self.sock_listen.connect(ENDPOINT)
        self.parse_listen_dt = osgar.logger.timedelta_parser()
        self.parse_publish_dt = osgar.logger.timedelta_parser()
        self._monotonic_start = None

    def register(self, *outputs, bundles=None):
        self.bundles = {}
        register_bundles([out.split(':')[0] for out in outputs], self.bundles, bundles)
        bytes_outputs = list(bytes(o, 'ascii') for o in outputs)
        with self.lock_publish:
            if self.bundles:
                self.sock_publish.send_multipart([b'register_bundles', serialize(self.bundles), *bytes_outputs])
            else:
                self.sock_publish.send_multipart([b'register', *bytes_outputs])
            resp = self.sock_publish.recv()
        assert resp == b'start'

    def listen(self):
        with self.lock_listen:
            self.sock_listen.send(b"listen")
            action, dt, *args = self.sock_listen.recv_multipart()
        if action == b"quit":
            raise self._quit()
        assert action in (b'listen', b'bundle')
        dt = self.parse_listen_dt(dt)
        channel = args[0].decode('ascii')
        if action == b'bundle':
            data = {field.decode('ascii'): deserialize(raw) for field, raw in zip(args[1::2], args[2::2])}
        else:
            data = deserialize(args[1])
        return dt, channel, data

    def publish(self, channel, data):
        raw = osgar.lib.serialize.serialize(data)
        with self.lock_publish:
            self.sock_publish.send_multipart([b"publish", bytes(channel, 'ascii'), raw])
            resp, timestamp = self.sock_publish.recv_multipart()
        assert resp == b"publish"
        dt = self.parse_publish_dt(timestamp)
        return dt

    def to_recording_time(self, timestamp):
        with self.lock_publish:
            if self._monotonic_start is None:
                self.sock_publish.send(b'monotonic_start')
                self._monotonic_start = datetime.timedelta(microseconds=deserialize(self.sock_publish.recv()))
        return timestamp - self._monotonic_start

    def publish_bundle(self, name, data, *, input_derived=True):
        values = [serialize(value) for value in bundle_values(self.bundles[name], data)]
        with self.lock_publish:
            self.sock_publish.send_multipart(
                [b'publish_bundle', name.encode('ascii'), b'1' if input_derived else b'0', *values])
            response, timestamp = self.sock_publish.recv_multipart()
        assert response == b'publish'
        return self.parse_publish_dt(timestamp)

    def request_stop(self):
        with self.lock_publish:
            self.sock_publish.send_multipart([b"request_stop"])
            action, dt, *args = self.sock_publish.recv_multipart()

    def is_alive(self):
        with self.lock_publish:
            self.sock_publish.send_multipart([b"is_alive"])
            resp, timestamp = self.sock_publish.recv_multipart()
        assert resp in [b"is_alive", b"quit"], resp
        if resp == b"quit":
            self._quit()
            return False
        return True

    def sleep(self, duration):
        time.sleep(duration)

    def _quit(self):
        g_logger.info(f"{self.name} received quit")
        return SystemExit()


if __name__ == "__main__":
    from .record import main
    main(record)

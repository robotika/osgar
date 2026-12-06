"""
  Internal bus for communication among modules
"""
import inspect
import threading  # Event

from queue import Queue
from datetime import timedelta
from collections import deque

from osgar.bundle import endpoint, projection, register_bundles, bundle_values, write_manifest, write_batch
from osgar.lib.serialize import serialize, deserialize, compress


# restrict replay time from given input
ASSERT_QUEUE_DELAY = timedelta(seconds=.1)
DELAY_REPORT_INTERVAL = timedelta(seconds=1)

def almost_equal(data, ref_data):
    if isinstance(data, float) and isinstance(ref_data, float):
        if data == ref_data:
            return True  # handling float('inf')
        return abs(data - ref_data) < 1e-6
    if isinstance(data, list) and isinstance(ref_data, list):
        if len(data) != len(ref_data):
            return False
        for a, b in zip(data, ref_data):
            if not(almost_equal(a, b)):
                return False
        return True
    # default - use exact match
    return data == ref_data


def replay_equal(data, reference):
    if hasattr(data, 'shape') and hasattr(reference, 'shape'):
        return data.shape == reference.shape and bool((data == reference).all())
    return almost_equal(data, reference)


class BusShutdownException(Exception):
    pass


class Bus:
    def __init__(self, logger):
        self.logger = logger
        self.handles = {}
        self.stop_requested = threading.Event()

    def handle(self, name):
        return self.handles.setdefault(name, _BusHandler(self.logger, name, self.stop_requested))

    def connect(self, sender, receiver, modules=None):
        sender, output = sender.split('.')
        receiver, input = receiver.split('.')
        self.handles[sender].connect(output, self.handles[receiver], input, modules)

    def delays(self):
        for name, handle in self.handles.items():
            if handle.max_delay > ASSERT_QUEUE_DELAY:
                yield name, handle.max_delay, handle.max_delay_timestamp

    def enable_shutdown(self, name):
        """Install a logged system input without requiring configuration links."""
        system = self.handle('_system')
        system.register('shutdown_' + name)
        self.connect('_system.shutdown_' + name, name + '.shutdown')

    def send_shutdown(self, name, data):
        self.handle('_system').publish('shutdown_' + name, data)

    def close(self):
        """Prevent late publishers from writing to a closed log after a timeout."""
        with self.logger.lock:
            for handle in self.handles.values():
                handle.closed = True
                handle.shutdown()


class _BusHandler:
    def __init__(self, logger, name, stop_requested=None):
        self.logger = logger
        self.queue = Queue()
        self.name = name
        self.out = {}
        self.slots = {}
        self.stream_id = {}
        self.bundles = {}
        self.bundle_links = {}
        self.finished = threading.Event()
        self.closed = False
        self.stop_requested = stop_requested if stop_requested is not None else threading.Event()
        self.no_output = set()
        self.compressed_output = set()
        self._time = None
        self.max_delay = timedelta()
        self.max_delay_timestamp = timedelta()
        self._last_delay_report = None
        self._delay_count = 0
        self._delay_peak = None

    def register(self, *outputs, bundles=None):
        for name_and_type in outputs:
            o = name_and_type.split(':')[0]  # keep only prefixes
            if o in self.bundles:
                raise ValueError(f'Stream collides with bundle: {o}')
            if o in self.stream_id:
                continue
            idx = self.logger.register(f'{self.name}.{o}')
            self.stream_id[o] = idx
            
            # Resolve configuration overrides if provided
            config_name_and_type = name_and_type
            if hasattr(self, 'config_out') and self.config_out:
                for item in self.config_out:
                    if item == o or item.startswith(o + ':'):
                        # ONLY override if the item in config explicitly specifies a modifier/suffix (contains a colon)
                        if ':' in item:
                            config_name_and_type = item
                        break

            if config_name_and_type.endswith(':null'):
                self.no_output.add(idx)
                self.compressed_output.discard(idx)
            elif config_name_and_type.endswith(':gz'):
                self.compressed_output.add(idx)
                self.no_output.discard(idx)
            else:
                self.no_output.discard(idx)
                self.compressed_output.discard(idx)
            self.out[o] = []
            self.slots[o] = []

        for name, members in register_bundles(self.stream_id, self.bundles, bundles):
            self.bundle_links[name] = []
            write_manifest(self.logger, f'{self.name}.{name}',
                           [f'{self.name}.{member}' for member in members])

    def connect(self, output, receiver, input, modules):
        output, selected = endpoint(output)
        input, names = endpoint(input)
        slot = None
        if input.startswith('slot_') and (output in self.bundles or output in self.out):
            slot = getattr(modules[receiver.name], input)
        if output in self.bundles:
            indexes, names = projection(self.bundles[output], selected, names)
            self.bundle_links[output].append((receiver.queue, input, slot, indexes, names))
        elif selected is not None or names is not None:
            raise ValueError(f'Selectors require a bundle output: {self.name}.{output}')
        elif output not in self.out:
            print(f"'{self.name}' does not have '{output}' as output.")
        elif slot is not None:
            self.slots[output].append(slot)
        else:
            self.out[output].append((receiver.queue, input))

    def _encode(self, channel, data):
        stream_id = self.stream_id[channel]  # local maping of indexes
        if stream_id in self.no_output:
            to_write = serialize(None)  # i.e. at least there will be timestamp record
        else:
            to_write = serialize(data)
            if stream_id in self.compressed_output:
                to_write = compress(to_write)

        return to_write

    def _dispatch(self, timestamp, channel, data):
        for queue, input_channel in self.out[channel]:
            queue.put((timestamp, input_channel, data))
        for slot in self.slots[channel]:
            slot(timestamp, data)

    def _report_delay(self, timestamp, channel, input_derived):
        input_time = self._time if input_derived else None
        if input_time is not None:
            delay = timestamp - input_time
            if delay > self.max_delay:
                self.max_delay = delay
                self.max_delay_timestamp = timestamp
            if delay > ASSERT_QUEUE_DELAY:
                self._delay_count += 1
                if self._delay_peak is None or delay > self._delay_peak[0]:
                    caller = inspect.currentframe().f_back.f_back.f_code.co_name
                    self._delay_peak = delay, channel, caller
                if (self._last_delay_report is None or
                        timestamp - self._last_delay_report >= DELAY_REPORT_INTERVAL):
                    peak, peak_channel, peak_caller = self._delay_peak
                    self.report_error(delay=peak.total_seconds(), channel=peak_channel,
                                      caller=peak_caller, count=self._delay_count)
                    self._last_delay_report = timestamp
                    self._delay_count = 0
                    self._delay_peak = None

    def publish(self, channel, data, *, input_derived=True):
        """Publish data. Use input_derived=False for independent acquisitions."""
        encoded = self._encode(channel, data)
        with self.logger.lock:
            if self.closed:
                raise BusShutdownException()
            timestamp = self.logger.write(self.stream_id[channel], encoded)
            self._report_delay(timestamp, channel, input_derived)
            self._dispatch(timestamp, channel, data)
        return timestamp

    def _prepare_bundle(self, name, data):
        members = self.bundles[name]
        values = bundle_values(members, data)
        packets = [(self.stream_id[m], self._encode(m, value))
                   for m, value in zip(members, values)]
        suppressed = [m for m in members if self.stream_id[m] in self.no_output]
        return members, values, packets, suppressed

    def publish_bundle(self, name, data, *, input_derived=True):
        members, values, packets, suppressed = self._prepare_bundle(name, data)
        with self.logger.lock:
            if self.closed:
                raise BusShutdownException()
            timestamp = write_batch(self.logger, f'{self.name}.{name}', packets, suppressed)
            self._report_delay(timestamp, name, input_derived)
            for member, value in zip(members, values):
                self._dispatch(timestamp, member, value)
            for queue, channel, slot, indexes, names in self.bundle_links[name]:
                payload = {field: values[i] for field, i in zip(names, indexes)}
                if slot is None:
                    queue.put((timestamp, channel, payload))
                else:
                    slot(timestamp, payload)
        return timestamp

    def listen(self):
        packet = self.queue.get()
        if packet is None:
            raise BusShutdownException()
        self._time, channel, data = packet
        return self._time, channel, data

    def sleep(self, secs):
        self.finished.wait(secs)

    def is_alive(self):
        return not self.finished.is_set()

    def shutdown(self):
        self.finished.set()
        self.queue.put(None)

    def request_stop(self):
        """Ask the recorder to stop the run; keep this handle available for cleanup."""
        self.stop_requested.set()

    def report_error(self, **err):
        data = dict(name=self.name)
        err.pop('name', None)
        data.update(err)
        with self.logger.lock:
            if not self.closed:
                self.logger.write(0, bytes(str(data), encoding='ascii'))


class LogBusHandler:
    def __init__(self, log, inputs, outputs, ignore_streams=None, *, events=None, recorded_bundles=None):
        self.reader = log
        self.events = log if events is None else events
        self.decode = deserialize if events is None else lambda data: data
        self.bundles = {}
        self.recorded_bundles = recorded_bundles or {}
        self.inputs = inputs
        self.outputs = outputs
        self.ignore_streams = ignore_streams
        self.buffer_queue = deque()
        self.max_delay = timedelta()
        self.max_delay_timestamp = timedelta()
        self.finished = threading.Event()

    def _read_next(self):
        try:
            return next(self.events)
        except StopIteration:
            raise SystemExit()

    def register(self, *outputs, bundles=None):
        for o in outputs:
            # ignore :gz and :null modifiers
            assert o.split(':')[0] in self.outputs.values(), (o, self.outputs)

        streams = set(self.outputs.values()) - self.recorded_bundles.keys()
        for name, members in register_bundles(streams, self.bundles, bundles):
            recorded = self.recorded_bundles.get(name)
            if recorded is None:
                raise ValueError(f'No recorded bundle: {name}')
            if members != recorded:
                raise ValueError(f'Bundle {name} has members {members}, recorded {recorded}')

    def is_alive(self):
        return not self.finished.is_set()

    def listen(self):
        while True:
            if self.finished.is_set():
                raise BusShutdownException
            if len(self.buffer_queue) == 0:
                dt, stream_id, bytes_data = self._read_next()
            else:
                dt, stream_id, bytes_data = self.buffer_queue.popleft()
            if stream_id not in self.inputs:
                error = f"unexpected input (stream {stream_id}, known inputs {list(self.inputs.keys())})"
                raise RuntimeError(error)
            channel = self.inputs[stream_id]
            data = self.decode(bytes_data)
            if channel.startswith("slot_"):
                getattr(self.node, channel)(dt, data)
            else:
                break
        return dt, channel, data

    def publish(self, channel, data, *, input_derived=True):
        assert channel in self.outputs.values(), (channel, tuple(self.outputs.values()))
        dt, stream_id, bytes_data = self._read_next()
        while stream_id not in self.outputs:
            input_name = self.inputs[stream_id]
            if input_name.startswith("slot_"):
                data = self.decode(bytes_data)
                getattr(self.node, input_name)(dt, data)
            else:
                self.buffer_queue.append((dt, stream_id, bytes_data))
            dt, stream_id, bytes_data = self._read_next()
        assert channel == self.outputs[stream_id], (channel, self.outputs[stream_id], dt)  # wrong channel
        if len(self.buffer_queue) > 0:
            delay = dt - self.buffer_queue[0][0]
            if delay > self.max_delay:
                self.max_delay = delay
                self.max_delay_timestamp = dt
            if delay > ASSERT_QUEUE_DELAY:
                print(dt, "maximum delay overshot:", delay)
        ref_data = self.decode(bytes_data)
        if self.ignore_streams is not None and channel in self.ignore_streams:
            return dt
        if channel in self.bundles:
            for member, value in ref_data.items():
                if self.ignore_streams is None or member not in self.ignore_streams:
                    assert replay_equal(data[member], value), (member, data[member], value, dt)
        else:
            assert almost_equal(data, ref_data), (data, ref_data, dt)
        return dt

    def publish_bundle(self, name, data, *, input_derived=True):
        bundle_values(self.bundles[name], data)
        return self.publish(name, data, input_derived=input_derived)

    def sleep(self, secs):
        pass

    def shutdown(self):
        raise SystemExit()

    def request_stop(self):
        """Keep replaying until recorded shutdown messages or end of log."""
        pass

    def report_error(self, err):
        print(self.time, err)


class LogBusHandlerInputsOnly:
    def __init__(self, log, inputs, *, events=None):
        self.reader = log
        self.events = log if events is None else events
        self.decode = deserialize if events is None else lambda data: data
        self.inputs = inputs
        self.time = timedelta(0)

    def register(self, *outputs, bundles=None):
        pass

    def is_alive(self):
        return True

    def listen(self):
        try:
            dt, stream_id, bytes_data = next(self.events)
        except StopIteration:
            raise SystemExit()
        self.time = dt
        channel = self.inputs[stream_id]
        data = self.decode(bytes_data)
        if channel.startswith("slot_"):
            channel = channel[len('slot_'):]  # workaround for non-slot run
        return dt, channel, data

    def publish(self, channel, data, *, input_derived=True):
        return self.time

    def publish_bundle(self, name, data, *, input_derived=True):
        return self.time

    def sleep(self, secs):
        pass

    def shutdown(self):
        raise SystemExit()

    def request_stop(self):
        """Keep replaying until recorded shutdown messages or end of log."""
        pass

    def report_error(self, err):
        print(self.time, err)


class LogBusHandlerInputsReaderOutputsWriter(LogBusHandlerInputsOnly):
    """
    Integrated reprocessing of given module and writing outputs into new log file
    """
    def __init__(self, log, inputs, writer, outputs, module_name, *, events=None):
        super().__init__(log, inputs, events=events)
        self.writer = writer
        self.outputs = outputs
        self.output_bus = _BusHandler(writer, module_name)

    def register(self, *outputs, bundles=None):
        for output in outputs:
            if output.split(':', 1)[0] not in self.outputs.values():
                print('Warning - not defined output times for new stream:', (output, self.outputs))
        self.output_bus.register(*outputs, bundles=bundles)

    def publish(self, channel, data, *, input_derived=True):
        self.writer.write(self.output_bus.stream_id[channel],
                          self.output_bus._encode(channel, data), dt=self.time)
        return self.time

    def publish_bundle(self, name, data, *, input_derived=True):
        _, _, packets, suppressed = self.output_bus._prepare_bundle(name, data)
        return write_batch(self.writer, f'{self.output_bus.name}.{name}', packets, suppressed, dt=self.time)


if __name__ == "__main__":
    pass

# vim: expandtab sw=4 ts=4

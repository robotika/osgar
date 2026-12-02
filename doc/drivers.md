# Drivers

The "drivers" directory contains implementation of all drivers for various
devices. Sensors, effectors as well as the mobile platforms are included.
The driver takes care of a single device, or better to say a single
communication stream (serial.Serial for example). The data are collected,
logged and parsed for further processing.

## Logging

There is at least one stream logged per driver - the input for sensors and
the output for effectors. If bidirectional communication is required then
both streams are logged. The "stream ID" is part of the driver configuration.

## Use cases

There are two basic use cases: real run and replay. In real run real port
is opened and dedicated Thread::run() takes care of reading data with timeout
and the processing.

In the "replay" mode the module receives bus data from a log file.
This mode is mainly designed for debugging,
development of parsers and also verification of identical outputs on
different platforms (robot PC vs. notebook for example).

Replay does not automatically replace device connections opened by a driver.
A driver that connects to an external server in its startup code still needs
that server, or an explicit mock or replay implementation.

## Drivers using async libraries

Inherit from `osgar.asyncnode.AsyncNode` when using a device library with an
`asyncio` API. Each instance runs an event loop in its own node thread.
Override `main()` to open the connection, then await `listen_loop()` to
process bus messages. For example, a TCP client can use:

```python
import asyncio
from osgar.asyncnode import AsyncNode


class AsyncTCPWriter(AsyncNode):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        self.host = config['host']
        self.port = config['port']

    async def main(self):
        reader, self.writer = await asyncio.open_connection(self.host, self.port)
        try:
            await self.listen_loop()
        finally:
            self.writer.close()
            await self.writer.wait_closed()

    async def on_raw(self, data):
        self.writer.write(data)
        await self.writer.drain()
```

Handlers can be synchronous or async. The listen loop finishes each handler
before dispatching the next message; awaiting I/O allows other event-loop
tasks to run but does not dispatch another bus message. Avoid blocking calls
inside handlers. Use `await self.sleep_async(seconds)` for an elapsed real-time
delay, and `self.time` for the timestamp of the current bus message.

Register outputs in `__init__` as usual and call `self.publish()` without
`await`. Configuration and links use the same format as synchronous drivers.
During a live run, `request_stop()` queues a shutdown sentinel. The bus loop
drains earlier messages and returns. Custom `main()` implementations should
then finish connection cleanup, including awaited context managers or
`finally` blocks, and handle their background tasks. After a shutdown
timeout, the recorder cancels blocked async work. Allow cancellation to
propagate so cleanup can finish. See [Graceful shutdown](shutdown.md) for
module ordering and deadlines.

The [AsyncEcho example](https://github.com/robotika/osgar/tree/master/examples/asyncecho)
demonstrates a TCP server and an async application communicating over the bus.

## RPLidar

Set `"shutdown_after": ["lidar"]` on the serial module so it can write the
LiDAR's final STOP and motor PWM commands. Use the configured LiDAR module
name in the list.

Link a timer's `tick` output to the LiDAR's `tick` input to enable startup
retries. If there is no scan descriptor or completed scan after the SCAN
command, the driver retries SCAN at five-second intervals up to twice.
Recorded ticks drive the same retries during replay. See
`config/test-rplidar.json` for the wiring.

## Record and play MIDI on Linux

The [sample configuration](https://raw.githubusercontent.com/robotika/osgar/master/config/test-midi.json) uses the
Yamaha UX16. For another adapter, set `card` in the configuration to the ALSA
card ID shown in `/proc/asound/cards` and pass the same ID to playback with
`--card`.

Connect the adapter's MIDI IN to the piano's MIDI OUT for recording, and its
MIDI OUT to the piano's MIDI IN for playback. Run these commands from the
repository root:

```sh
python -m osgar.record config/test-midi.json --log piano.log
# Play a phrase, release the keys and pedals, then press Ctrl+C.
python -m osgar.drivers.midi piano.log
```

The logger timestamps each chunk of raw MIDI bytes on `midi.midi_data`.
Playback starts at the first recorded chunk and keeps the gaps between chunks.

## Record Logitech Heavy Equipment Bundle controls on Linux

The [sample configuration](https://raw.githubusercontent.com/robotika/osgar/8c51f6fa2734058b52180fa302339d8f5117473c/config/test-logitech-heavy-equipment.json)
finds the wheel and pedals (USB ID `0738:2217`) and the side panel
(`0738:2218`) by USB ID. Linux may list them as Mad Catz Saitek devices.
The driver needs read access to both `/dev/input/js*` devices. To select a
specific joystick, set `device` in the module's `init` configuration to its
joystick device path.

From the repository root, start a recording and move the controls. Stop the
recording with Ctrl+C, then inspect the events.

```sh
python -m osgar.record config/test-logitech-heavy-equipment.json --log controls.log
python -m osgar.logger controls.log --stream-format name --stream wheel.axis wheel.button side_panel.axis side_panel.button
```

Each event is `[index, value, initial]`, with a zero-based control index and
the value reported by Linux. Axis values are signed integers in the range
−32767 to 32767, and buttons report 1 for pressed and 0 for released.
`initial` is true for initial state events. Move one physical control at a
time to identify its index, direction and resting value. The sample
configuration records input for inspection and replay.

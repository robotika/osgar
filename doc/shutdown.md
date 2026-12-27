# Graceful shutdown in the threaded recorder

Call `self.bus.request_stop()` to request shutdown of the whole run. This
wakes the recorder and keeps module communication available for cleanup.
SIGINT, application completion, and `--duration` start the same sequence.
Use `self.request_stop()` in a node to stop that node. The underlying
`bus.shutdown()` stops a single bus handle.

The recorder moves through three stages:

1. `RUNNING` runs the modules normally.
2. `STOPPING` stops modules in dependency order. The logger stays available
   for final commands and responses.
3. `CLOSED` seals the bus against late publications and closes the log.

## Order module shutdown

By default, modules stop concurrently. Add `shutdown_after` to a module
that must stay available while other modules finish. The list names the
modules that must finish first.

```json
{
  "version": 2,
  "robot": {
    "modules": {
      "controller": {"driver": "myrobot.controller:Controller"},
      "serial": {
        "driver": "serial",
        "shutdown_after": ["controller"],
        "init": {"port": "/dev/ttyUSB0", "speed": 115200}
      }
    },
    "links": [["controller.raw", "serial.raw"]]
  }
}
```

Here `serial` stays available while `controller` sends a final command
and processes any acknowledgement. Queue-based transports process commands
queued before their shutdown sentinel. A module starts stopping as soon as
all its listed dependencies finish, even if unrelated modules are still
stopping. Returning from `join()` must mean all of the module's threads have
finished. Unknown names and cycles are rejected before modules start.

## Add shutdown behavior to a module

Define `on_shutdown(self, data)` to receive one queued shutdown message.
Modules without this callback use their existing `request_stop()` method.
The standard `Node` and `AsyncNode` loops dispatch the callback. If you
write your own loop, dispatch the reserved `shutdown` input yourself or
call `update()` or `update_async()`. The recorder wires the input
automatically. The `_system` module name is reserved.

For a controller that only needs to send a final command:

```python
def on_shutdown(self, data):
    self.publish('raw', b'STOP\n')
    self.request_stop()
```

If the controller needs a device acknowledgement, send the command and
return from the callback so the normal input handler can receive the reply.
Stop issuing ordinary commands once shutdown starts.

```python
def on_shutdown(self, data):
    self.stopping = True
    self.publish('raw', make_stop_command())

def on_raw(self, data):
    if self.stopping and is_ack_for_pending_stop(data):
        self.request_stop()
```

Framing and acknowledgement correlation belong to the device protocol
driver. A transport write alone provides no confirmation that a device
applied the command.

The message includes `reason`, `timeout`, and `deadline`. Reasons are
`requested`, `duration`, `sigint`, and `exception`. The timeout is
the remaining module budget in seconds. The deadline is in seconds from the
start of the log, on the same timeline as `self.time.total_seconds()`.
The recorder enforces the budget with a monotonic clock.

Messages are logged as `_system.shutdown_<module>`. Replay uses that
stream as the module's shutdown input. During replay, a global stop request
allows playback to continue to the recorded message or the end of the log.
Local shutdown ends replay immediately.

## Deadlines and async cleanup

Each module gets up to five seconds once its own shutdown starts. If it
times out, the recorder logs the failure and shuts down the local bus
handle. For async modules it also requests task cancellation and waits up
to one additional second. Let cancellation propagate so cleanup can
finish. Once the recorder has handled a failure or timeout, dependent
modules can begin shutdown. Time spent waiting for dependencies is outside
a module's own deadline, so longer dependency chains can take more time.

A normal `AsyncNode.request_stop()` drains queued inputs and lets
`listen_loop()` return. Custom `main()` implementations should finish
when that loop returns and handle their background tasks during cleanup.

Use finite device I/O timeouts. Python cannot forcibly terminate a stuck
thread, and a surviving non-daemon thread can keep the process alive.
Bus links deliver messages through the receiving module's queue. In older
configurations, replace destination names such as `serial.slot_raw` with
`serial.raw`. Replay translates these destination names from old logs.
When a CANopen bridge sends its final command through a serial driver,
configure the serial driver's `shutdown_after` to include the bridge so
the serial driver can drain the command before stopping.

These stages apply to the threaded recorder.

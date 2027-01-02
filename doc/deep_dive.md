# Deep Dive for OSGAR Developers

This document explains the internal workings of the OSGAR system, specifically focusing on how modules are initialized, how they communicate, and how data is recorded.

## Architecture Overview

OSGAR uses a log-centric, hub-and-spoke architecture where all communication passes through a central Bus and is immediately recorded.

```mermaid
graph TD
    subgraph "OSGAR Runtime"
        BUS(Central Bus / LogWriter)
        IO[I/O Driver<br/>e.g. LogSerial]
        PROC[Processing Module<br/>e.g. GPS]
        APP[Application Logic]
    end

    HW((Hardware)) <-->|Raw Bytes| IO
    IO -->|publish 'raw'| BUS
    BUS -.->|listen 'raw'| PROC
    PROC -->|publish 'position'| BUS
    BUS -.->|listen 'position'| APP
    APP -->|publish 'desired_speed'| BUS
    BUS -.->|listen| IO
    
    BUS ===> LOG[(.log file)]
    
    classDef module fill:#f9f,stroke:#333,stroke-width:1px;
    class IO,PROC,APP module;
    style BUS fill:#bbf,stroke:#333,stroke-width:2px;
    style LOG fill:#fff,stroke:#333,stroke-dasharray: 5 5;
```

This architecture ensures that the state of the entire system is captured in the log file, enabling perfect replay and deterministic simulation.

## 1. System Starting Modules (`osgar.record`)

The entry point for recording data in OSGAR is `osgar.record`. When you run `python -m osgar.record config.json`, the following sequence occurs:

1.  **Configuration Loading**: The system loads the JSON configuration file using `osgar.lib.config.config_load`. This merges any included configurations and handles parameter overrides.
2.  **LogWriter Initialization**: A `LogWriter` is created to handle the output log file. Stream 0 records the command line followed by the configuration.
3.  **Recorder Creation**: The `Recorder` class is instantiated with the configuration and the logger.
4.  **Bus and Handlers**: The `Recorder` creates a central `Bus` object. For each module defined in the configuration, a `_BusHandler` is created. This handler is the module's interface to the rest of the system.
5.  **Module Instantiation**: For each module, the driver class is located (using `get_class_by_name`) and instantiated. The module is passed its specific `init` configuration and its dedicated `bus` handle.
6.  **Connecting Modules**: After all modules are created, the `Bus.connect` method is called for each link in the configuration to establish communication paths.
7.  **Starting Threads**: Finally, `module.start()` is called for each module, which, for `Node`-based modules, starts a new Python thread.

### Repeated runs with a STOP button

Run `./osgar/tools/run_loop.sh WAIT_CONFIG APP_CONFIG [ARGS...]` from the
repository root to alternate between waiting for a start signal and running
an application. Each phase starts a separate `osgar.record` process and log.

The first argument selects the waiting configuration. The script forwards
all remaining arguments to the application recording, including additional
configuration files, `--params` and `--duration`. If the wait command exits
with a nonzero status, the script exits with that status. When the application
exits, the loop returns to waiting.

For Matty, `matty-wait-for-start.json` uses `Terminator` with
`change_required` enabled. If STOP is already released when waiting begins,
press and release it to start the application.

The following example starts a driving application on release. Both
configurations use `/dev/esp32`. Before running it, verify that this device
name points to Matty's ESP32 controller.

```bash
./osgar/tools/run_loop.sh \
    config/matty-wait-for-start.json \
    config/matty-go.json \
    --params app.max_speed=0.1 app.dist=0.5 \
    --duration 30
```

The 30-second limit applies to each application run. The wait phase has
no time limit.

## 2. Module Parameters in Config JSON

The configuration file defines the structure of the OSGAR application. Each module entry typically contains:

-   `driver`: The Python class name or alias (e.g., `osgar.drivers.gps:GPS`).
-   `init`: A dictionary of parameters passed to the module's `__init__` method.
-   `in`: (Optional) List of input channel names (primarily used for documentation and by visualizers).
-   `out`: (Optional) List of output channel names, which also supports **functional channel overrides** (see below).

### Config-Driven Channel Overrides
While `in` and plain names in `out` are used primarily for documentation and visualization mapping, the `"out"` configuration list also supports functional suffix modifiers to dynamically override how channels log or handle data. These modifiers apply to both standard single-process runs (via `_BusHandler`) and multi-process runs (via `_Router` under ZMQ).

Supported channel modifiers:

-   `:gz` (zlib compression): Compresses the output data stream to save log space (e.g., `"depth:gz"`).
-   `:null` (Suppress logged payload): Live receivers get the original data. The log stores `None` with the publication timestamp (e.g., `"status:null"`).
-   `:` (Cancel Modifiers): An empty colon suffix cancels any hardcoded default modifier implemented inside the driver's Python code, reverting the channel to standard, uncompressed output (e.g., `"depth:"` overrides and disables a default `"depth:gz"` modifier).

If an output channel is specified in the `"out"` configuration list without a colon suffix (e.g., `"depth"`), any hardcoded driver default modifier is preserved.

**Note on `in` and `links`**: The actual communication paths and connections between modules are defined in the `links` section.

Example:
```json
"modules": {
  "serial": {
    "driver": "osgar.drivers.logserial:LogSerial",
    "init": { "port": "/dev/ttyUSB0", "speed": 4800 }
  },
  "gps": {
    "driver": "osgar.drivers.gps:GPS",
    "init": {}
  },
  "app": {
    "driver": "application",
    "init": {}
  }
},
"links": [
  ["serial.raw", "gps.raw"],
  ["gps.position", "app.position"]
]
```
In this setup, the `serial` module handles physical I/O, the `gps` module parses the raw stream, and the `app` module (using the special `"application"` driver placeholder) receives the high-level coordinates.

## 3. Python Threads and Communication

OSGAR's standard implementation uses Python's `threading.Thread`. Each module runs in its own thread, allowing for concurrent execution.

-   **Standard Version**: Modules inherit from `osgar.node.Node`, which is a `threading.Thread`. They spend most of their time in a `listen()` loop, waiting for data on their input queue.
-   **Async Libraries**: Modules can inherit from `osgar.asyncnode.AsyncNode` to use libraries with an `asyncio` API, such as an OPC UA client. Each node still runs in its own thread, with its own event loop. See [AsyncNode and async I/O](#asyncnode-and-async-io).
-   **ZMQ Option**: While threads are the default, OSGAR also supports an alternative architecture using processes and communication via a **ZMQ router** (`osgar/zmqrouter.py`). This is useful for multi-language support or better process isolation, but the core principles of the bus remain the same.

### Mandatory Stream Registration
Every module MUST register its output channels in its `__init__` method using `self.bus.register()`.
```python
def __init__(self, config, bus):
    super().__init__(config, bus)
    bus.register('raw', 'status')
```
Failure to register a stream will result in an error when attempting to `publish()` to it, as the `LogWriter` needs to assign a unique stream ID for the log file at startup.

## 4. Time Handling in OSGAR

A critical rule in OSGAR is: **Never use system time (`time.time()`, `datetime.now()`) inside a module.**

### Why Not System Time?
1.  **Replayability**: OSGAR is designed so that a log file can be replayed exactly as it happened. If a module uses system time, the replay will use the "current" time during replay, breaking deterministic behavior.
2.  **Simulation**: When running in a simulator, time might run faster or slower than real-time. Modules must stay synchronized with the simulator's clock.

### Using the Bus Time
Modules receive a timestamp with every message they `listen()` to. This timestamp should be stored in `self.time` and used for all time-based logic (e.g., timeouts, integration).
```python
def update(self):
    timestamp, channel, data = self.bus.listen()
    self.time = timestamp  # Update internal clock
```

### Simulation and Replay Mode
The "no system time" rule is what makes OSGAR powerful for both simulation and debugging:
-   **In Replay**: `LogReader` reads the original timestamps from the log file. When a module calls `listen()`, it receives the exact same `timedelta` that was recorded during the real run. The module "thinks" it is running in real-time, even if the replay is running much faster.
-   **In Simulation**: A simulator driver can publish its own time (e.g., via a `sim_time_sec` channel). Other modules then synchronize their internal state to this published simulation time rather than the wall clock. This allows the simulation to run at any speed (or even pause) without affecting the robot's control logic.

### Estimating Delay
There are two ways to monitor delay in OSGAR:
1.  **Module Processing Delay**: The `publish(channel, data)` function returns the timestamp assigned to the message by the logger. By comparing this returned timestamp with `self.time` (the timestamp of the triggering input message), a module can measure its own internal processing time.
    ```python
    def on_scan(self, data):
        # ... heavy computation ...
        publish_time = self.publish('processed_data', result)
        delay = publish_time - self.time
    ```
2.  **Bus Queue Delay** measures the time from the last input consumed by `listen()` to publication. It includes time spent waiting in the input queue and processing the input. The bus tracks the maximum delay and writes a stream 0 warning on the first delay over 100 ms. Further warnings are limited to one per second per module and include the count and peak delay since the previous report.

## 5. Serialization with Msgpack

OSGAR uses `msgpack` for efficient binary serialization of messages.

-   **Msgpack Extension**: OSGAR extends msgpack to support `numpy` arrays and transparent `zlib` compression for large data packets (like camera frames or lidar scans).
-   **Lists vs. Tuples**: In Python, `list` and `tuple` are distinct types. However, `msgpack` serializes both into the same "array" structure. To avoid ambiguity and ensure consistency during replay, the convention in OSGAR is to **always use lists** for message payloads.

## 6. External I/O Nodes (Hardware Interfacing)

Nodes that interact with the real world (via Serial, Ethernet, CAN, etc.) are special because they often need to bridge the synchronous world of OSGAR with the asynchronous nature of hardware I/O.

### The Two-Thread Pattern
While standard `Node`s have one thread for the `listen()`/`update()` loop, complex I/O drivers like `LogSerial` or `LogSocket` often use **two threads**:

1.  **Input Thread**: Constantly reads from the hardware (e.g., `com.read()`) and publishes `raw` data to the OSGAR bus as soon as it arrives.
2.  **Output Thread**: Listens to the OSGAR bus for outgoing commands and writes them to the hardware (e.g., `com.write()`).

This separation ensures that receiving data from a sensor is not blocked by waiting for a command to be published, and vice-versa.

For data acquired independently of bus inputs, call `bus.publish(channel, data, input_derived=False)`. For example, `LogSerial` and `PeakCAN` use this for hardware reads because the last outgoing command's timestamp cannot measure the delay of an incoming read.

### AsyncNode and async I/O

Use `osgar.asyncnode.AsyncNode` when a device library provides coroutines for connecting, reading, or writing. For example, an OPC UA client can keep its connection open while bus handlers await writes to PLC variables. Ordinary synchronous processing can continue to use `Node`.

`AsyncNode.run()` creates an event loop in the node's thread and executes `main()`. The default `main()` awaits `listen_loop()`, which receives bus messages through `listen_async()` and dispatches them with `update_async()`. The blocking bus read runs in an executor worker so it does not block the event loop.

Handlers may be `async def on_<channel>(self, data)` or ordinary synchronous methods. Before dispatch, `self.time` is set to the input message's bus timestamp. The listen loop awaits each async handler before receiving the next message, preserving sequential processing. An `await` lets other event-loop tasks run; it does not make bus handlers run concurrently. A slow network operation can therefore cause bus messages to queue up.

Override `main()` to establish a connection before processing messages. Keep connection setup and use on the same event loop, and use an async context manager or `try`/`finally` for cleanup. For example, with the optional `asyncua` library:

```python
from asyncua import Client
from osgar.asyncnode import AsyncNode


class PLCWriter(AsyncNode):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        bus.register('written')
        self.server_url = config['server_url']
        self.node_id = config['node_id']

    async def main(self):
        async with Client(url=self.server_url) as client:
            self.target = client.get_node(self.node_id)
            await self.listen_loop()

    async def on_value(self, data):
        await self.target.write_value(data)
        self.publish('written', data)
```

Output registration, channel names, and JSON links work as for `Node`. `publish()` remains synchronous and is called without `await`. No special configuration flag enables async execution; choosing an `AsyncNode` subclass is sufficient.

Inside coroutines, use async I/O and `await self.sleep_async(seconds)` rather than blocking calls such as `self.listen()`, `self.sleep()`, or `time.sleep()`. `sleep_async()` uses `asyncio.sleep()`, so it waits for elapsed real time; it does not advance or wait on the recorded bus time in `self.time`. Use bus timestamps for application logic that must follow recorded time.

During a live run, `request_stop()` queues a shutdown sentinel without cancelling `main()`. The bus loop drains earlier messages, then returns so context managers and awaited `finally` blocks can release resources. Custom `main()` implementations must finish when `listen_loop()` returns and arrange for their background tasks to finish. The base class cancels remaining tasks and closes the event loop after `main()` completes. If graceful shutdown exceeds its deadline, the recorder cancels blocked async work; allow that cancellation to propagate. See [Graceful Shutdown](shutdown.md) for lifecycle messages, transport ordering, and timeouts.

See the runnable [AsyncEcho example](https://github.com/robotika/osgar/tree/master/examples/asyncecho) for a TCP server and an application connected through the bus. Replay considerations are described in [Replay and Visualization](#11-replay-and-visualization-osgarreplay).

## 7. Module Linking and I/O Names

Links in the configuration define how data flows between modules:

```json
"links": [
  ["encoders.pose2d", "app.encoder_pose"],
  ["lidar.pose2d", "app.lidar_pose"]
]
```

Each link is a pair of `[sender.output_channel, receiver.input_channel]`. When a module calls `self.publish('channel', data)`, the `_BusHandler` identifies all connected receivers and puts the data into their respective input queues using the mapped input channel name.

Use [message bundles](message_bundle.md) to deliver several outputs together or select and rename fields for a receiver.

### Disambiguation and Handlers
A key feature of OSGAR is that **output names and input names do not have to match**. This is essential for disambiguation when a module receives the same type of data from multiple sources.

For example, an application might receive `pose2d` from both wheel encoders and a SLAM algorithm. By mapping these to unique input names (`encoder_pose` and `lidar_pose`), the receiving `Node` can trigger different handlers:

-   **Output**: The sender uses its generic internal output name, e.g., `self.publish('pose2d', data)`.
-   **Input**: The receiver (e.g., `Node`-based) uses the mapped input name to trigger the correct handler:
    -   `on_encoder_pose(self, data)`
    -   `on_lidar_pose(self, data)`

Without this mapping, the `app` module would receive both streams on the same channel and would be unable to distinguish the source of the data.

## 8. Storage in the Logfile

Everything that passes through the bus is recorded in the logfile via `LogWriter`.

-   **Stream Registration**: Each output channel (e.g., `gps.position`) is registered as a unique "stream" with an ID.
-   **Record Format**: Each log entry consists of:
    -   `stream_id`: Identifying the source.
    -   `timestamp`: The time the data was published.
    -   `data`: Serialized (and optionally compressed) payload.
-   **Replayability**: Because the configuration and all bus messages are logged, the exact state and behavior of the system can be reproduced by "replaying" the log.

## 9. Input Queue Implementation

Each module's `_BusHandler` contains a `queue.Queue()` (a thread-safe FIFO queue).

1.  **Publishing**: When `publish(channel, data)` is called:
    -   The data is serialized and written to the log.
    -   The data (wrapped with its timestamp and target input channel name) is `put()` into the `queue` of every connected module.
2.  **Listening**: When a module calls `listen()` (or `update()`):
    -   It calls `self.queue.get()`, which blocks until data is available.
    -   The module then processes the message, typically by calling a handler method (e.g., `on_position`).

This architecture ensures that modules are decoupled and that data is processed in the order it was received, with the system log serving as a perfect record of all interactions.

## 10. Reading OSGAR Logfiles

There are two primary ways to interact with OSGAR logfiles: programmatically using the Python API or via the command-line utility.

### Programmatic Reading (Python API)
The most convenient way to read OSGAR logfiles is using `osgar.logger.LogReaderEx`. This class handles stream name lookup and data deserialization automatically.

```python
from osgar.logger import LogReaderEx

logfile = 'myrobot-260310_123456.log'

# Extract all streams
with LogReaderEx(logfile) as log:
    for timestamp, channel_name, data in log:
        print(f"{timestamp} | {channel_name} | {data}")

# Extract only specific streams by name
with LogReaderEx(logfile, names=['gps.position', 'encoders.pose2d']) as log:
    for timestamp, channel_name, data in log:
        # data is already deserialized (e.g., a list of coordinates)
        print(f"{timestamp} | {channel_name} | {data}")
```

### Advanced Log Reading (LogReader)
For more granular control (e.g., clipping by time or following a growing log), you can use the base `osgar.logger.LogReader`. Note that it returns raw bytes and numeric stream IDs, which must be handled manually.

```python
from osgar.logger import LogReader, lookup_stream_id
from osgar.lib.serialize import deserialize

logfile = 'my_run.log'
gps_id = lookup_stream_id(logfile, 'gps.position')

# Parameters: only_stream_id, clip_start_time_sec, clip_end_time_sec, follow
with LogReader(logfile, only_stream_id=gps_id, clip_start_time_sec=10.0) as log:
    for timestamp, stream_id, raw_data in log:
        data = deserialize(raw_data)
        # Processes only GPS data starting from 10s into the log
        pass
```

### Command-Line Utility (`osgar.logger`)
The `osgar.logger` module can be executed directly to inspect logfiles. It is particularly useful for extracting specific streams or generating formatted text output.

-   **List Streams**: `python -m osgar.logger --list-names <logfile>`
-   **Extract Data**: `python -m osgar.logger --stream gps.position <logfile>`
-   **Formatted Output**: Use the `--format` flag to create custom text representations. Available fields include `sec`, `timestamp`, `stream_id`, and `data`.

```bash
# Example: Print time and position in a CSV-like format
python -m osgar.logger --stream gps.position --format "{sec}, {data[0]}, {data[1]}" my_run.log
```

This utility is invaluable for quick data verification and for exporting data to other tools (like Excel or MATLAB) for further analysis.

## 11. Replay and Visualization (`osgar.replay`)

The `osgar.replay` tool is used to rerun a specific module from a log file. This is useful for debugging driver logic or testing changes to processing modules without needing the physical robot.

Replay replaces the module's bus with a log-backed handler; it does not replace external connections created by the module. An `AsyncNode` whose `main()` connects to an OPC UA server still needs that server, or an explicit mock or replay implementation. For offline processing, keep logic that consumes recorded bus data separate from live I/O where practical. Inheriting from `AsyncNode` alone does not make network interactions replayable.

```bash
python -m osgar.replay --module <module_name> <logfile>
```

### Debug Visualization (`--draw`)

Many modules support visual debugging using the `--draw` flag. This typically opens a `matplotlib` window showing internal state (e.g., sensor data, odometry, or filter status).

Starting with recent versions, you can select specific graphs if a module supports multiple visualizations:

-   **Default Draw**: `python -m osgar.replay --module matty --draw <logfile>`
-   **Specific Selection**: `python -m osgar.replay --module matty --draw enc <logfile>`
-   **List Options**: `python -m osgar.replay --module matty --draw help <logfile>`

If a module supports multiple graphs, it is a convention to implement a `draw(selection)` method and document the available options in its Python docstring. The `osgar.replay` tool will automatically display this docstring when `--draw help` is used.

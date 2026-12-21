# OSGAR Message Bundle: Architectural Overview, Analysis & Implementation Handover

> **TL;DR (Too Long; Didn't Read)**
>
> * **The Problem**: Sensors produce correlated data simultaneously (e.g. RGB + Depth, Image + Camera Orientation, IMU Acc + Gyro). Currently, publishing them as separate channels forces downstream nodes to guess if frames belong together using fragile timestamp windows or custom buffer logic. But bundling them into custom monolithic payloads breaks existing single-stream tools (`osgar.logger --stream`) and single-stream listeners (e.g. video streamers).
> * **The Solution**: Native **Message Bundles** in the OSGAR Bus:
>   * **Producers**: Register a bundle and emit atomically:
>     ```python
>     self.bus.register('color', 'depth:gz', bundles={'rgbd': ['color', 'depth']})
>     self.publish_bundle('rgbd', {'color': img, 'depth': depth})
>     ```
>   * **Subscribers**: Choose what they want in `config.json`:
>     * Standard/legacy nodes link to single channels: `["camera.color", "viewer.image"]` $\rightarrow$ receives only `img`.
>     * Bundle-aware nodes link to the bundle: `["camera.rgbd", "detector.rgbd"]` $\rightarrow$ receives atomic `{'color': img, 'depth': depth}`.
>   * **Zero Log Redundancy**: Data is logged once under individual streams with identical microsecond timestamps; Stream 0 stores the manifest once. Each publication adds a 9-byte marker on the bundle stream. Existing single-stream readers still see the individual payloads.
>   * **Camera Pose Example**: For fixed cameras, publish constant `mount_pose` per frame in the bundle. Storage overhead is small relative to typical image payloads, but guarantees all vision nodes (fixed or steered PTZ) use the same `image` and `pose` dictionary fields without code changes.
>   * **Consumer Contract**: Standard bundles use documented dictionary keys shared by producers. Section 8 retains alternative mappings for future discussion.

## 1. Executive Summary & Problem Analysis

### 1.1 The Synchronized Multi-Stream Dilemma
In robotics applications, sensor drivers and processing nodes frequently produce **multiple outputs that are intrinsically synchronized and available at the exact same physical moment** on the source side:
* **RGB-D Cameras** (e.g., RealSense, Luxonis OAK): Color frame + corresponding Depth map + Infrared.
* **Camera with Orientation**: Video frame + Camera heading / IMU orientation quaternion.
* **6-DOF IMU**: 3-axis Accelerometer + 3-axis Gyroscope.
* **Synchronized Encoders & Joints**: Joint angles + odometry ticks + bumper states.

### 1.2 Current OSGAR Implementation & Pain Points
OSGAR’s architecture relies on a log-centric, hub-and-spoke message bus (`osgar.bus.Bus`, `osgar.node.Node`, `osgar.logger.LogWriter`). Today, communication is strictly channel-by-channel:

```
Source Node                         Bus & Logger                       Receivers
------------------------------------------------------------------------------------------------------
publish('color', img)   --->  writes log (timestamp t1)   --->  puts to queue: (t1, 'image', img)
publish('depth', depth) --->  writes log (timestamp t2)   --->  puts to queue: (t2, 'depth', depth)
```

This leads to several critical issues:

1. **Timestamp Jitter & Desynchronization**:
   Because `serialize()` and log locking occur sequentially for each channel, `t1` and `t2` differ by milliseconds. Even if they arrive close in time, their recorded timestamps are not identical.
2. **Boilerplate & Fragile Matching in Consumers**:
   Any module requiring both streams (e.g., an RGB-D object detector or 3D point cloud mapper) cannot receive them together. Instead, it must:
   - Buffer incoming frames across separate `update()` iterations.
   - Guess or heuristically match frames using time windows (`abs(t_color - t_depth) < threshold`).
   - Suffer a 1-tick latency waiting for the partner stream.
   - Deal with edge cases like dropped frames, queue backpressure, or clock skew.
3. **Historical Workarounds in the Codebase**:
   - **Standalone Bundler Node (`_deprecated/subt/bundle_rgbd.py`)**: An intermediate node sat between camera and detector solely to collect `img`, `depth`, `camera_pose`, and `robot_pose`, dropping frames when desynchronized and outputting an `rgbd` tuple. This introduced thread overhead, extra queue hops, and configuration bloat.
   - **Sequence Sync Streams (`osgar/drivers/oak_camera_v3.py`)**: The driver registers side-channel sequence streams (`depth_seq`, `color_seq`, `detections_seq`) transmitting `[seq_num, timestamp_us]` before payload data to assist downstream synchronizers.
4. **The Monolithic Dilemma (The Anti-Pattern)**:
   If a driver packs data into a custom tuple/dict channel (e.g., `publish('rgbd', {'color': ..., 'depth': ...})`):
   - **Existing single-channel receivers break** (e.g., a simple video streamer expecting `color` cannot link directly to `camera.color`).
   - **Log inspection & tooling break** (`python -m osgar.logger --stream camera.color`, `LogReaderEx`, `tools/lidarview.py` cannot access individual streams).
   - **Compression is compromised**: Depth benefits from `:gz` (zlib compression) while Color is already compressed JPEG bytes. Bundling them into one monolithic msgpack payload forces all-or-nothing compression.
   - **Duplicating streams** (publishing both individual streams and a bundle stream) doubles log file size and memory bandwidth.

---

## 2. Core Architectural Requirements

| Requirement | Description |
| :--- | :--- |
| **R1. Strict Zero-Guessing Guarantee** | When published together, bundle elements share the exact same timestamp $t$ and are grouped deterministically without consumer heuristics. |
| **R2. Dual Consumption ("Slice vs. Whole")** | A consumer can subscribe to the **entire bundle** as an atomic unit, or to **individual components** without knowing a bundle was involved. |
| **R3. Log Storage Efficiency (Zero Duplication)** | Large payloads (e.g. RGB + Depth) MUST NOT be logged twice. Log files must store data once while preserving channel accessibility for standard log tools. |
| **R4. Channel-Specific Modifiers** | Modifiers like `:gz` and `:null` must continue to apply per individual stream (e.g., compressing depth while leaving JPEG color raw). |
| **R5. 100% Backward Compatibility** | Existing nodes calling `publish(channel, data)` and `on_<channel>(self, data)` require zero modifications. Configuration files with standard links continue to work. |
| **R6. Replay Determinism** | Replay via `osgar.replay` and `LogBusHandler` must reconstruct bundles with the exact same atomic delivery as the real-time runtime. |
| **R7. Multi-Runtime Parity** | Must function identically across standard threads (`_BusHandler`), ZMQ multi-process (`_Router` / `_Bus`), and replay (`LogBusHandler`). |

---

## 3. Design Space & Trade-Off Analysis

We evaluated three potential architectural paradigms:

```
Approach A: Composite Channel (Bundle-First)
  Source publishes 'rgbd' -> Bus slices into 'color' and 'depth' if requested.

Approach B: Receiver-Side Auto-Sync (Bus-Level Time Synchronizer)
  Source publishes separately -> Bus buffers and matches on arrival.

Approach C: First-Class Bundle Manifest with Atomic Multiplexing (Recommended)
  Source registers bundle association -> Atomic publish -> Multiplexed bus delivery.
```

### Approach Comparison Matrix

| Evaluation Criteria | Approach A: Composite Channel | Approach B: Bus-Level Auto-Sync | Approach C: First-Class Manifest (Recommended) |
| :--- | :--- | :--- | :--- |
| **Publishing Ergonomics** | `publish('rgbd', dict)` | Standard `publish()` calls | `publish_bundle('rgbd', dict)` |
| **Single-Channel Consumption** | Requires virtual slicing in Bus | Native | Native (direct queue routing) |
| **Bundle Consumption** | Native | Requires buffering & matching in Bus | Native (atomic queue item) |
| **Log Storage & Duplication** | Monolithic stream (no dup, but breaks stream tools) | Separate streams (no dup, but timestamps differ) | **Zero duplication**: Component streams logged atomically with identical $t$; bundle metadata in Stream 0 |
| **Channel Compression (:gz)** | Difficult (applied to entire blob) | Native per channel | **Native per channel** (preserved) |
| **Replay Compatibility** | Easy for bundle, hard for legacy | Complex (requires fuzzy window matching in replay) | **Deterministic**: A publication marker identifies the exact constituent records |
| **Tooling Impact (`osgar.logger`)** | ❌ Cannot view `camera.color` directly | ✔ Works | **✔ Works directly out of the box** |

**Conclusion:** **Approach C** is selected. It avoids data duplication, preserves per-channel compression modifiers, preserves single-stream log access, and delivers the whole bundle in one queue item. Bundle-aware replay requires the publication markers described below.

---

## 4. Technical Architecture: First-Class Bundle with Atomic Multiplexing

### 4.1 System Diagram

```mermaid
graph TD
    subgraph "Producer Node (e.g. RealSense / OAK)"
        P["Driver Logic"] -->|"publish_bundle('rgbd', {color, depth})"| BH["_BusHandler"]
    end

    subgraph "OSGAR Bus (_BusHandler)"
        BH -->|"Atomic dt generation"| SYNC["Sync & Logger Lock"]
        SYNC -->|"Stream 1: color @ dt"| LW[("LogWriter")]
        SYNC -->|"Stream 2: depth:gz @ dt"| LW
        SYNC -->|"Direct delivery @ dt"| Q1["Viewer Queue: 'image', color"]
        SYNC -->|"Direct delivery @ dt"| Q2["SLAM Queue: 'depth', depth"]
        SYNC -->|"Bundled delivery @ dt"| Q3["Detector Queue: 'rgbd', {color, depth}"]
    end

    subgraph "Consumers"
        Q1 --> C1["Viewer Node<br/>on_image(color)"]
        Q2 --> C2["SLAM Node<br/>on_depth(depth)"]
        Q3 --> C3["RGB-D Detector Node<br/>on_rgbd(bundle)"]
    end
```

---

### 4.2 Producer API Specification

#### Registration
A node registers its constituent output streams as usual, along with the bundle definition:

```python
class RealSense(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        # Register standard streams, including compression/null modifiers,
        # plus the bundle definition linking them:
        self.bus.register('color', 'depth:gz', 'infra',
                          bundles={'rgbd': ['color', 'depth']})
```
#### Publishing
To emit bundled data atomically:

```python
# RealSense depth_callback:
self.publish_bundle('rgbd', {
    'color': color_jpeg_bytes,
    'depth': depth_numpy_array
})
```
`publish_bundle` returns the assigned `timestamp` (`timedelta`).

---

### 4.3 Configuration & Linking Specification (`config.json`)

Links in `config.json` remain standard two-element string arrays `[sender.output, receiver.input]`:

```json
{
  "robot": {
    "modules": {
      "camera": {
        "driver": "osgar.drivers.realsense:RealSense",
        "init": { "device": "D400" }
      },
      "viewer": {
        "driver": "osgar.drivers.opencv:LogOpenCVCamera",
        "init": {}
      },
      "obstacle_detector": {
        "driver": "osgar.obstdet3d:ObstacleDetector3D",
        "init": {}
      },
      "ai_detector": {
        "driver": "subt.detector:Detector",
        "init": {}
      }
    },
    "links": [
      ["camera.color", "viewer.image"],
      ["camera.depth", "obstacle_detector.depth"],
      ["camera.rgbd", "ai_detector.rgbd"]
    ]
  }
}
```

* **Viewer** links to `camera.color` $\rightarrow$ receives only `color_jpeg_bytes`.
* **ObstacleDetector** links to `camera.depth` $\rightarrow$ receives only `depth_numpy_array`.
* **AIDetector** links to `camera.rgbd` $\rightarrow$ receives the dictionary `{'color': ..., 'depth': ...}`.

#### Version 0 bundle selection

The producer registers an ordered list of output topics for each bundle. A link can select and rename members using bracketed lists on its two endpoints:

```json
["oak.camtripple[cameraA,cameraC]", "stereo.pair[left_image,right_image]"]
```

The source list selects fields in delivery order. The destination list names the matching fields by position. A bare bundle source selects all members in registration order. A bare destination keeps the selected source names. Existing individual stream links retain their current behavior.

Resolve each link once during setup. For a bundle registered as `[cameraA, cameraB, cameraC]`, this link stores source indexes `(0, 2)` and destination names `("left_image", "right_image")`. Reject unknown or empty selections, mismatched list lengths, duplicate destination names, and selectors on ordinary stream sources. Allow whitespace around names and commas.

At delivery time, select the values from the same publication by index and construct one dictionary with the destination names. The receiver's `on_pair(data)` can read `data['left_image']` and `data['right_image']`. The projection preserves the publication timestamp and reuses the payload values. Live routing and replay use the same mapping, and the log retains the original member streams.

---

### 4.4 Consumer Node Handling

In the receiving node (`osgar.node.Node`), handler dispatch is unmodified:

```python
class Detector(Node):
    def on_rgbd(self, data):
        # 'data' is the dictionary published in the bundle:
        color = data['color']
        depth = data['depth']

        # Immediate processing with guaranteed temporal alignment:
        detections = self.model.predict(color, depth)
        self.publish('detections', detections)
```

For legacy nodes receiving individual channels, their handlers (`on_image`, `on_depth`) receive the payload directly as they do today.

---

### 4.5 Frozen bundle log format (v0)

**Compatibility commitment.** The existing on-disk bundle encoding is v0.
There is no version byte or extra file header. Readers must continue to accept
these recordings. An incompatible successor needs a distinct discriminator and
a v0 read path. This commitment covers log framing across threaded recording,
ZMQ recording and regenerated logs. It leaves the live transport and individual
driver schemas free to evolve.

#### Container and records

Bundles use the existing OSGAR `Pyr\x00` container. The file header, command
line, configuration and stream-name records retain their existing formats.
On the usual little-endian hosts, each physical record starts with an 8-byte
header (`<IHH` in Python struct notation) followed by the indicated payload.

| Field | Encoding |
| --- | --- |
| Time | Four little-endian bytes, elapsed microseconds modulo 2³² |
| Stream ID | Two native-endian bytes, 0 for metadata and 1-based indexes into the names list for data |
| Payload length | Two native-endian bytes, excluding the header |

A length of 65535 means another chunk follows with the same time and stream ID.
The final chunk is shorter, including a zero-length terminator for exact
multiples of 65535. Count **logical records** after reassembly.

#### Manifest in Stream 0

Register a dedicated stream for the bundle after registering its members.
Write one manifest per bundle before the first data record. For example,
the following two Stream 0 records assign stream ID 3 to `camera.rgbd`
and define its member order.

```python
{'names': ['camera.color', 'camera.depth', 'camera.rgbd']}
{'bundles': {'camera.rgbd': ['camera.color', 'camera.depth']}, 'null': []}
```

The manifest uses an ASCII Python dictionary literal with the key order
shown above and no trailing newline. Accumulate manifests across the header.
The bundle and member names are fully qualified. The `null` list contains
local member names in manifest order after applying configuration overrides.
For example, `depth:null` gives `'null': ['depth']`. Suppression is fixed at
registration. A suppressed member still occupies its position and contains
MessagePack nil. A genuine `None` has the same payload and is absent from
the suppression list.

#### Publication on the bundle stream

Write one ordinary record on the bundle's own stream with a one-byte
MessagePack nil payload (hex `c0`). This costs **9 bytes per publication**.
For stream ID 3 at 1,000,000 microseconds on a little-endian host the full
marker is `40 42 0f 00 03 00 01 00 c0`. Identify markers by the stream ID
declared through the manifest and names table. A nil value on an ordinary
stream is just data.

Immediately follow the marker with exactly one logical record per member
in manifest order. The marker and all members share one publication timestamp.
No other records may intervene. Member payloads retain the ordinary OSGAR
serialization and per-stream compression rules. Link selections and aliases
never change the recorded order. Stream 0 receives no per-publication record.

#### Publication boundaries and migration

A producer may publish any member independently. An unmarked data record
outside a batch is a standalone publication, even at the same timestamp as
a batch. Never infer a bundle from timestamps. For example, a 30 Hz color
stream can include 10 RGB-D publications and 20 standalone color publications
per second. An RGB-D subscriber receives only the 10 marked publications.

Check member IDs and times before delivering a batch. Never deliver a partial
batch. Tools that remove streams must also account for their markers and
manifests. Copying all metadata while deleting member records breaks framing.

Replay also reads experimental logs with no dedicated bundle ID. They use
a Stream 0 marker such as `{'bundle': 'camera.rgbd', 'null': []}` with
per-publication suppression. No conversion is needed for these recordings.
Older readers can still extract ordinary member streams from v0 logs.
Reconstructing whole bundles requires a reader that understands v0.

Read each recording's manifest
to determine its fields. For example, earlier OAK logs contain `oak.color_seq`
and `oak.color_received_us`, while newer ones contain `oak.color_sequence`
and `oak.color_capture_time_us`. Consumers may need different links or a
payload adapter. A host receipt time cannot substitute for a capture time.
Older unmarked logs remain readable as individual streams.

The fixed byte examples in `osgar/test_bundle.py` guard both reading and
writing v0. Preserve these examples when adding future formats.

---

### 4.6 Replay Engine Architecture (`osgar.bus.LogBusHandler` & `osgar.replay`)

Read bundle definitions from the log header and recognize publication markers before applying stream filtering. Consume each marked batch as a unit and validate the member IDs, order, and timestamp. Standalone packets remain standalone events. Drop an incomplete batch with a diagnostic when the file ends or a duration limit cuts it short. In strict replay, treat corruption in a relevant batch as a verification failure. Older unmarked logs support constituent replay, and a requested bundle link on such a log should produce a clear diagnostic.

A single source stream can feed several input destinations. Replay must project a completed batch onto every selected constituent and bundle link, including a node that subscribes to both. Preserve the live dispatch order: constituent deliveries in manifest order, then bundle deliveries. Keep input events encountered during strict output verification available to subsequent listens.

Strict replay must also verify the producer's `publish_bundle()` against the next recorded output batch, including bundle identity, member values, and timestamp. `--force` needs the same input reconstruction. With an output file, it also needs to write the regenerated manifest and marked output batches.

For `:null`, the live runtime delivers the original value and the log stores `None`. Preserve that behavior for constituent streams and allow live bundle delivery. Reject bundle-input replay with a clear diagnostic if a required member was logged as `:null`. Strict producer replay can verify the identity and order of those members and compare values for members with recorded payloads.

---

### 4.7 Multi-Process Architecture (`osgar/zmqrouter.py`)

For multi-process execution via ZMQ:
1. **Registration Protocol**:
   `_Bus.register` transmits bundle manifests during initial handshake:
   A bundle-aware worker sends `register_bundles`, a serialized manifest, and the ordinary output declarations in one multipart request.
2. **Publication Protocol**:
   `_Bus.publish_bundle` serializes components and sends a single multi-part frame:
   `[b"publish_bundle", b"rgbd", b"1", raw_color, raw_depth]`. The flag indicates input-derived publishing. Member payloads follow manifest order.
3. **Router Routing**:
   `_Router.publish_bundle`:
   - Computes single timestamp `dt`.
   - Writes individual streams to `LogWriter` with `dt`.
   - Delivers component messages to single-channel subscribers.
   - Delivers composite multipart frame to bundle subscribers.

---

## 5. Case Study: Camera with Pose (Fixed vs. Steered / Servo Cameras)

A primary use case for message bundling is associating an image with the spatial orientation or 6-DOF pose of the camera at the moment of exposure.

### 5.1 The Dilemma: Fixed vs. Steered Cameras
1. **Fixed Camera**: Rigidly mounted to the robot chassis (e.g. front camera, rear camera, multi-camera surround). The orientation and translation relative to the robot base are static.
2. **Steered Camera**: Mounted on a pan-tilt servo, gimbal, or rotating mast (like surveillance PTZ cameras). The orientation changes continuously as the camera scans or tracks targets.

### 5.2 Architectural Decision: Publishing Constant Pose with Every Frame
For fixed cameras, should the driver publish a constant orientation/pose with every frame? **Yes, absolutely.**

#### Technical Rationale:
1. **Uniform Consumer Interface (Zero Branching)**:
   Downstream nodes (e.g. 3D object detectors, semantic segmentation, point cloud reprojectors) consume the bundle uniformly:
   ```python
   def on_camera(self, data):
       img = data['image']
       camera_pose = data['pose']
   ```
   Consumer modules do not need conditional logic or configuration flags to check whether the robot has a fixed camera (reading a static parameter) or a steered camera (listening to a servo stream).
2. **Storage Overhead**:
   - A 3D pose `[[x, y, z], [qx, qy, qz, qw]]` takes tens of bytes in MessagePack. The exact size depends on the numeric types.
   - A single JPEG frame is **50,000 to 200,000 bytes**; a depth frame is **500,000+ bytes**.
   - Account for the pose packet header and bundle marker when estimating per-frame overhead.
3. **Single Source of Truth for Calibration**:
   In legacy configurations, because raw cameras did not emit their pose, the camera mount pose had to be duplicated into every consumer's `init` parameters (e.g. duplicated across `detector`, `obstacle_detector`, etc.). If physical calibration shifted, multiple configuration entries had to be maintained. Emitting `pose` in the camera bundle centralizes calibration into the camera driver.

### 5.3 Implementation Patterns

#### Pattern A: Fixed Camera (Static Mount Pose)
The camera driver accepts `mount_pose` in its `init` parameters and emits it alongside each captured frame:
```json
"camera_front": {
  "driver": "osgar.drivers.opencv:OpenCVCamera",
  "init": {
    "device": 0,
    "mount_pose": [[0.25, 0.0, 0.15], [0, 0, 0, 1]]
  }
}
```
Driver implementation:
```python
class OpenCVCamera(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        self.mount_pose = config.get('mount_pose', [[0, 0, 0], [0, 0, 0, 1]])
        self.bus.register('image', 'pose', bundles={'camera': ['image', 'pose']})

    def process_frame(self, frame):
        self.publish_bundle('camera', {
            'image': frame,
            'pose': self.mount_pose
        })
```

#### Pattern B: Integrated Steered Camera (PTZ / Gimbal / Servo Feedback)
When the camera and pan-tilt mechanism are handled by the same hardware/SDK, the driver queries the current angle and computes the dynamic transform for each frame:
```python
def on_frame_received(self, frame):
    current_angle = self.read_servo_angle()
    current_pose = self.compute_camera_pose(current_angle)
    self.publish_bundle('camera', {
        'image': frame,
        'pose': current_pose
    })
```

Use feedback timestamped at exposure or interpolate timestamped feedback onto the exposure time. The callback-time angle in this example is suitable only when the hardware guarantees that it corresponds to the frame.

#### Pattern C: Decoupled Steered Camera (Separate Camera & Servo Drivers)
When the camera is a standard USB camera (Driver A) and the servo is driven via CAN/Serial (Driver B):
* An intermediate **`CameraRig`** node subscribes to `camera.image` and `servo.angle`. Upon receiving each image, it pairs it with the latest interpolated servo angle and outputs the unified bundle `camera_rig.camera`.
* Both fixed and steered cameras present the exact same `['image', 'pose']` bundle interface downstream.

### 5.4 Coordinate Frame Conventions
It is critical to distinguish between coordinate frames:
1. **`camera_to_robot` (Camera Extrinsic Pose)**:
   * **Included in the camera bundle**: Represents the position and orientation of the optical frame relative to the robot's base body center.
   * Constant for fixed cameras; dynamic for steered cameras.
   * Enables consumers to project camera detections directly into the robot's body coordinates.
2. **`robot_to_world` (Global Odometry / SLAM Pose)**:
   * **NOT included in the camera bundle**: Originates from platform odometry/wheel encoders/IMU at its own update rate.
   * Consumers requiring global coordinates (e.g. artifact mapping) subscribe to both `camera.camera` (for `camera_to_robot`) and `platform.pose3d` (for `robot_to_world`).

### 5.5 Synchronized OAK Cameras with Three Stereo Baselines

A Luxonis OAK rig has three cameras mounted along a line. The driver publishes their synchronized images once as a single capture bundle with the fields `cameraA`, `cameraB`, and `cameraC`, ordered from left to right. Cameras A and B are 5 cm apart, cameras B and C are 10 cm apart, and the two outer cameras form a 15 cm baseline.

Run three instances of the same stereo processor, each configured for a different pair. Every instance receives one atomic dictionary with the fields `left_image` and `right_image`. These names refer to the positions within the selected pair.

| Stereo baseline | Source field for `left_image` | Source field for `right_image` |
| --- | --- | --- |
| 5 cm | `cameraA` | `cameraB` |
| 10 cm | `cameraB` | `cameraC` |
| 15 cm | `cameraA` | `cameraC` |

Each processor uses the calibration for its selected pair. All three pair deliveries derive from the same capture and retain its bundle timestamp during live operation and replay. Log each source image once, even though each image is used by two processors.

With the version 0 link syntax in section 4.3, the config selects the pair for each processor:

```json
[
  ["oak.camtripple[cameraA,cameraB]", "stereo_5cm.pair[left_image,right_image]"],
  ["oak.camtripple[cameraB,cameraC]", "stereo_10cm.pair[left_image,right_image]"],
  ["oak.camtripple[cameraA,cameraC]", "stereo_15cm.pair[left_image,right_image]"]
]
```

### 5.6 AprilTag Results with the Source Image Timestamp

For version 0, the AprilTag detector copies the timestamp delivered by the bus with the image it accepts for processing. If the detector skips queued images, it keeps the timestamp of the image it actually processes. This timestamp comes from the input event in both live operation and replay. A camera hardware exposure timestamp would require separate support.

The detector publishes a `result` bundle with `apriltags` and `image_time_us`. A bundle link can rename `apriltags` to `detections` for the consumer. The latter carries the input timestamp as integer microseconds from the start of the log. The bus assigns the result bundle its own publication timestamp when detection finishes. A consumer can use `image_time_us` to associate the detections with the robot pose at the time of the input image.

The AprilTag demo in `examples/apriltag_bundle/` uses JPEG inputs, which have one complete image per bus message. The detector also bundles results for HEVC. It timestamps each parsed packet with the bus time at which the parser emits it and carries that time through decoder buffering and reordering. If the decoder supplies no packet timestamp, it uses the current input message's timestamp.

**Design question.** Must every bundle field also be an independently subscribable stream? The current design does this for all members. For AprilTags, `detections` can map to the existing `apriltags` stream, while `image_time_us` is useful chiefly with its detections. One option is to keep version 0 uniform and register both fields as streams. Another is to let bundles carry small payload fields alongside stream-backed members. In that design, replay could restore `image_time_us` from the per-publication marker, and only stream-backed members would be independently subscribable. That would change R2 and the manifest schema.

---

## 6. Detailed Implementation Handover Specification

### Phase 1: Core Bus & Logger (`osgar/bus.py`, `osgar/logger.py`)

#### 1.1 `osgar/bus.py`: `_BusHandler`
* Add bundle registry tracking in `_BusHandler.__init__`:
  ```python
  self.bundles = {}        # bundle_name -> [channel_1, channel_2, ...]
  self.bundle_subscribers = {} # bundle_name -> [(queue, input_channel), ...]
  ```
* Update `register()`:
  - Support the keyword argument `bundles=None`.
  - Validate that all channels listed in the bundle exist in `self.stream_id`.
  - Record the bundle in `self.logger` (if logger supports bundle registration).
* Update `connect()`:
  - If `output in self.bundles`: store subscriber in `self.bundle_subscribers[output]`.
* Implement `publish_bundle(bundle_name, data_dict, *, input_derived=True)`:
  - Validate the bundle name and exact member set before logging. Reject duplicate members and stream/bundle name collisions at registration.
  - Prepare all serialized member payloads in manifest order before taking the logger lock. Apply the same `:gz`, `:null`, and configuration override rules as ordinary publishes.
  - Under the logger lock, check shutdown state. Write the marker first using the timestamp returned by `LogWriter.write()`, then write every member with that timestamp. On a write error, propagate the failure before notifying subscribers.
  - Preserve delay accounting for input-derived publications and support `input_derived=False` for independent acquisitions. Write any diagnostic records outside the marked batch.
  - Complete the log batch, then enqueue constituent deliveries in manifest order. Enqueue the complete bundle as one event per bundle subscriber and return the timestamp.
  - Atomic delivery refers to a whole bundle in one event for a bundle subscriber. Constituent subscribers receive separate events, and the log reader may encounter a partial final batch after interruption.

#### 1.2 `osgar/bundle.py` and `osgar/bundle_replay.py`
* Register the dedicated marker stream and write the Stream 0 manifest once as specified in Section 4.5.
* Resolve marker IDs from the names table and manifests. Keep the experimental Stream 0 marker reader for older logs.


---

### Phase 2: Node Layer (`osgar/node.py`)

* Add delegation method to `Node`:
  ```python
  def publish_bundle(self, bundle_name, data, *, input_derived=True):
      return self.bus.publish_bundle(bundle_name, data, input_derived=input_derived)
  ```

---

### Phase 3: Replay Engine (`osgar/bus.py`, `osgar/replay.py`)

Use the batch decoder in strict replay and both `--force` paths. Resolve recording definitions from Stream 0 before building the input and output maps. Test that the producer can verify a marked batch and that regenerated output logs preserve the manifest and markers. Apply the same dictionary contract to synchronous and asynchronous handlers.

---

### Phase 4: Multi-Process ZMQ Router (`osgar/zmqrouter.py`)

* Extend the registration handshake to validate manifests and register them before workers start publishing.
* Send each publication as one multipart request and acknowledge it with the assigned timestamp. The router writes the same marked log batch as the threaded runtime, then routes constituent and bundle events through the existing subscription queues.
* Extend the receive path to decode a whole bundle as one event and preserve the same local input names and payload shape. Verify that legacy registration, publication and listening still work.

---

### Phase 5: Driver Migration & Verification

* Start with `RealSense.depth_callback` and its RGB-enabled framesets. Preserve depth-only configurations and keep optional infrared available on its constituent stream.
* For OAK, match the independently published outputs by acquisition sequence or sensor timestamp before calling `publish_bundle()`. Keep `*_seq` streams until existing consumers have migrated. Apply the same acquisition check to any future IMU bundle.
* The deprecated RGB-D bundler also reprojects depth and attaches pose. Retain those operations wherever its consumers depend on them.

---

## 7. Verification & Test Plan

1. **Unit Tests (`osgar/test_bus.py`)**:
   - `test_publish_bundle_individual_subscribers`: Verify that subscribing to `camera.color` receives individual payloads when `publish_bundle` is called.
   - `test_publish_bundle_bundle_subscriber`: Verify that subscribing to `camera.rgbd` receives the combined dictionary.
   - `test_publish_bundle_shared_timestamp`: Verify that individual and bundle subscribers receive the exact same microsecond timestamp.
   - `test_publish_bundle_compression`: Verify that `:gz` compression works on individual streams within a bundle.
2. **Replay Tests (`osgar/test_replay.py`)**:
   - Record a test log containing a bundle publish.
   - Replay a mock node subscribed to the bundle and verify that `on_bundle` receives the assembled dictionary.
   - Replay a mock node subscribed only to a constituent stream and verify it receives only that stream.
   - Cover equal timestamps across distinct batches and standalone publishes, a truncated batch, overlapping subscriptions, strict producer verification, both `--force` paths, and `:null` replay diagnostics.
   - Confirm a serialization failure leaves the log and receiver queues free of partial bundles. Check that legacy stream readers can still extract compressed and uncompressed constituents.
3. **Integration Test with Mock Drivers**:
   - Create a test pipeline with 1 camera emitting RGB-D bundles, 1 legacy viewer, 1 legacy depth processor, and 1 RGB-D detector running concurrently. Verify zero dropped frames and matching timestamps across all modules. Run the same pipeline through the threaded bus and ZMQ router, then replay each log.

---

## 8. Consumer Payload Contract & Alternatives

Version 0 uses ordered producer topics and bracketed field selection and renaming within the existing two-element link syntax. Receivers get dictionaries keyed by the destination names. See section 4.3 for the selected syntax and section 5.5 for the three stereo links.

The AprilTag use case leaves one payload question open. Should a future version allow fields such as `image_time_us` to exist only inside the bundle? Version 0 keeps all members stream-backed. Section 5.6 describes the effect of bundle-only fields on logging and replay.

### 8.1 Producer-Consumer Decoupling vs. Dictionary Key Naming
In traditional single-channel OSGAR links:
```json
["camera.color", "app.image"]
```
The link handles renaming: the producer calls its output `color`, but the consumer expects `image` and defines `on_image(data)`. The consumer is completely agnostic to how the producer named the stream.

With bundles, if the payload is passed as a raw dictionary `data = {'color': img, 'depth': d}`, a consumer accessing `data['color']` becomes tightly coupled to the producer's chosen dictionary keys. If another driver names its output `{'image': img, 'depth': d}` or `{'rgb': img, 'depth': d}`, the consumer breaks with a `KeyError`.

#### Other approaches considered

1. **Option A: Positional Unpacking via `Bundle` Container (Pythonic & Decoupled)**
   The bus delivers a lightweight `Bundle` object that inherits from `tuple` (ordered according to the bundle's registration order) while still allowing dictionary/attribute access:
   ```python
   # Producer registers order: ['color', 'depth']
   self.bus.register_bundle('rgbd', ['color', 'depth'])
   ```
   The consumer can unpack positionally without caring about key names:
   ```python
   def on_rgbd(self, data):
       img, depth = data  # 100% decoupled from key names
   ```
   *Pros:* Extremely clean, backward compatible with tuple-style APIs, requires zero configuration changes.
   *Cons:* Depends on consistent element ordering across different drivers.

2. **Option B: Link-Level Key Remapping in `config.json`**
   The configuration link syntax is extended to optionally define key translations:
   ```json
   ["camera.rgbd", "app.rgbd", {"color": "image", "depth": "depth_map"}]
   ```
   When delivering to `app`, the bus remaps the dictionary keys so `app` receives `{'image': ..., 'depth_map': ...}`.
   *Pros:* Explicit, declarative, keeps consumer logic strictly isolated from driver variations.
   *Cons:* Modifies link syntax from 2-element tuples to optional 3-element tuples.

3. **Option C: Sub-Channel Link Mapping**
   Instead of linking the bundle name directly, links connect individual producer outputs into sub-keys of the consumer's input channel:
   ```json
   "links": [
     ["camera.color", "app.rgbd.image"],
     ["camera.depth", "app.rgbd.depth"]
   ]
   ```
   The bus handler groups incoming bundled channels into `app.rgbd` with the mapped keys `{'image': ..., 'depth': ...}`.
   *Pros:* Reuses the familiar channel naming pattern; supports combining outputs into customized target bundles.
   *Cons:* More verbose configuration files; bus handler must manage multi-link grouping.

4. **Option D: Standardized Core Schemas (Conventions)**
   Establish strict OSGAR naming conventions for canonical bundles:
   * `rgbd`: keys must always be `{'color', 'depth'}`
   * `imu`: keys must always be `{'acc', 'gyro'}`
   * `cam_pose`: keys must always be `{'image', 'pose'}`
   *Pros:* Zero runtime overhead, predictable across drivers.
   *Cons:* Less flexible for custom multi-sensor combinations.

---

## 9. Recommended Next Steps

1. **PR 1 — Threaded record/replay round trip**. Implement explicit registration, publication markers, threaded routing, and replay for inputs and outputs. Verify legacy stream extraction.
2. **PR 2 — ZMQ parity**. Extend registration, publication acknowledgement, and receive paths. Test live delivery and replay of router-produced logs.

3. **PR 3 — RealSense migration**. Adopt the RGB-D schema for RGB-enabled framesets. Follow with OAK once acquisition matching and sequence-stream compatibility are resolved.

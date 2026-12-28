# Message bundles

A bundle lets a producer publish several related outputs together. A subscriber
can receive the whole publication as one dictionary, select and rename fields,
or keep listening to an individual stream. The log stores each payload once.

Use a bundle when the producer knows which values belong together. For example,
a camera driver can pair a frame with its sequence number and capture time.
The bus preserves that association. It cannot synchronize independent sensors
or infer which frames belong together from similar timestamps.

## Try it without hardware

Run these commands from the repository root. The example in
`examples/apriltag_bundle/` generates a JPEG of AprilTag 7, detects it, and
prints the result.

```sh
uv run --extra apriltag python -m osgar.record examples/apriltag_bundle/demo.json --log /tmp/apriltag-bundle.log --duration 5
uv run --extra apriltag python -m osgar.replay /tmp/apriltag-bundle.log --module tag
uv run --extra apriltag python -m osgar.replay /tmp/apriltag-bundle.log --module printer
```

The live printer and the replayed printer should both report `AprilTag IDs [7]`
with the same image and result times. Replaying `tag` runs the detector again
and checks its outputs. Replaying `printer` reconstructs the recorded result
without running the detector.

The demo uses this link in `robot.links`.

```json
["tag.result[apriltags,image_time_us]", "printer.result[detections,image_time_us]"]
```

The printer's `on_result(self, data)` receives `data['detections']` and
`data['image_time_us']`. The renaming affects only this link.

## Publish a bundle

Here is an example of a driver that receives synchronized color and depth
frames from its hardware.

```python
from osgar.node import Node


class Camera(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        bus.register('color', 'depth:gz', bundles={'rgbd': ['color', 'depth']})

    def publish_frame(self, color, depth):
        return self.publish_bundle('rgbd', {'color': color, 'depth': depth},
                                   input_derived=False)
```

Register the outputs and bundles during initialization. Each bundle needs a
unique name and a nonempty, ordered list of distinct registered outputs.
Use the base name (`depth`) in the list even when the stream has a logging
modifier (`depth:gz`). A stream may appear in several bundles.

Pass a mapping with exactly the registered keys to `publish_bundle()`.
Registration order determines the order in the log. The call returns the
publication time as a `datetime.timedelta` relative to the recording start.
A driver that uses the bus directly can call `bus.publish_bundle()`.

Use `input_derived=False` for independent acquisitions. The default `True`
lets the bus measure processing delay from the most recent input, as for
the AprilTag detector.

For compatibility with the ZMQ router, make **one** `bus.register()` call
per module, including an empty call in an input-only module. The router
waits for all modules to register before it starts delivery.

### Publish a member independently

A camera might produce color at 30 Hz and synchronized RGB-D pairs at 10 Hz.
Publish each pair once with `publish_bundle()` and the other 20 color frames
per second with `self.publish('color', color)`.

| Publication | `camera.color` | `camera.depth` | `camera.rgbd` |
| --- | --- | --- | --- |
| `publish_bundle('rgbd', ...)` | Color image | Depth image | One dictionary |
| `publish('color', ...)` | Color image | No event | No event |
| `publish('depth', ...)` | No event | Depth image | No event |

Publishing the color image again after publishing its pair would deliver it
twice to individual color subscribers.

## Connect consumers

These links illustrate three ways to consume the same publication.

```json
[
  ["camera.color", "viewer.image"],
  ["camera.rgbd", "detector.rgbd"],
  ["camera.rgbd[depth,color]", "mapper.frame[range_image,image]"]
]
```

The viewer receives an image. The detector receives a dictionary with
`color` and `depth`. The mapper can implement this handler.

```python
def on_frame(self, data):
    self.update_map(data['image'], data['range_image'], self.time)
```

- A bare bundle source selects all members in registration order.
- A source selector chooses members in the listed order. A bare destination
  keeps those names. Even a one-field bundle selection delivers a dictionary.
- Destination names correspond by position. They must be unique and match
  the number of selected fields. Whitespace around field names is ignored.
- Empty selections, unknown members and selectors on ordinary streams are invalid.

Each link delivers a separate queue item. Individual streams are delivered
in member order, followed by bundle links in connection order. A node linked
to both a member and the bundle receives both events with the same timestamp.
Treat received payloads as read-only because the threaded bus shares objects.

### Three stereo baselines from one capture

Suppose a three-camera rig provides synchronized images named `cameraA`,
`cameraB` and `cameraC`, ordered left to right. A and B are 5 cm apart,
B and C are 10 cm apart, and A and C are 15 cm apart. A driver could register
a bundle called `camtripple` and feed three instances of the same stereo
processor.

```json
[
  ["oak.camtripple[cameraA,cameraB]", "stereo_5cm.pair[left_image,right_image]"],
  ["oak.camtripple[cameraB,cameraC]", "stereo_10cm.pair[left_image,right_image]"],
  ["oak.camtripple[cameraA,cameraC]", "stereo_15cm.pair[left_image,right_image]"]
]
```

Each processor uses its own calibration and the same `on_pair` handler.
The log contains just three images per capture. This example illustrates
link selection. The OAK v3 driver's actual outputs are listed below.

### Fixed and steered cameras

A camera can publish `image` and `camera_to_robot` together so the same
consumer works with a fixed mount and a steered mount. For the fixed mount,
include the calibrated pose with each image. For a moving mount, use the pose
at exposure time. If a separate driver reports servo feedback, a processing
node can interpolate timestamped feedback to the capture time before
publishing the pair. A world-frame consumer also needs the robot's pose
at the corresponding time.

## OAK v3 and AprilTag timestamps

The OAK v3 driver publishes a separate bundle for each enabled image stream.
Color and depth can have different acquisition times.

| Bundle | Image | Sequence number | Capture time in µs |
| --- | --- | --- | --- |
| `color_frame` | `color` | `color_sequence` | `color_capture_time_us` |
| `depth_frame` | `depth` | `depth_sequence` | `depth_capture_time_us` |
| `left_im_frame` | `left_im` | `left_im_sequence` | `left_im_capture_time_us` |
| `right_im_frame` | `right_im` | `right_im_sequence` | `right_im_capture_time_us` |

The example in `examples/oak_capture_timestamp/` sets
`"capture_timestamps": true` on AprilTag and connects the color frame as follows.

```json
["oak.color_frame[color,color_sequence,color_capture_time_us]", "tag.timed_video[video,sequence,capture_time_us]"]
```

Each `timed_video` input supplies a complete HEVC access unit. The decoder
can buffer or reorder frames. AprilTag matches each decoded frame to its
original packet before publishing `tag.result`.

| Value | Meaning |
| --- | --- |
| `capture_time_us` | Camera acquisition time converted from the host monotonic clock to microseconds since recording started |
| `capture_sequence` | Sequence number of the decoded camera frame |
| `image_time_us` | Bus publication time of the encoded input packet, in microseconds since recording started |
| Result event timestamp | Bus publication time of the detections, available as `self.time` in the receiver |

With the default `"capture_timestamps": false`, the result contains only
`apriltags` and `image_time_us`. For `jpeg`, the image time is the JPEG input
timestamp. For ordinary `video`, it is the input time when the parser produced
the packet, with the current input time as fallback if the decoder loses
the timestamp. The separate `targets` output remains available.

### OAK v3 IMU batches

Set `is_imu_enabled` to `true` for IMU output. The driver enables fused
orientation by default. Set `imu_raw_data` to `true` for accelerometer and
gyroscope reports and `imu_orientation` to `false` for raw data only.
In visual odometry mode the IMU feeds the onboard estimator instead.

| Bundle | Existing sample list | Recording-relative times (list of integer µs) |
| --- | --- | --- |
| `orientation_batch` | `orientation_list` | `orientation_capture_time_us` |
| `acc_raw_batch` | `acc_raw_list` | `acc_raw_capture_time_us` |
| `gyro_raw_batch` | `gyro_raw_list` | `gyro_raw_capture_time_us` |

For each sensor, timestamp `i` belongs to sample `i` in the same bundle.
The driver converts each report's host-synchronized `getTimestamp()` with
`bus.to_recording_time()`. Sensors in the same packet can have different
acquisition times. Use these times to align samples with camera captures
or platform odometry. The batch publication time includes buffering delay.

```json
["oak.orientation_batch[orientation_list,orientation_capture_time_us]", "pose.imu[samples,times_us]"]
```

```python
def on_imu(self, data):
    for sample, time_us in zip(data['samples'], data['times_us']):
        device_seconds, accuracy, x, y, z, w = sample
        self.add_orientation(time_us, [x, y, z, w])
```

Existing links to the individual sample lists still receive device seconds
as the first value of each sample. Older recordings replay through those
links. They lack the new timestamp lists, so use the original links when
replaying them.

## Inspect, replay and filter logs

```sh
uv run python -m osgar.logger /tmp/apriltag-bundle.log --stream tag.result tag.image_time_us
uv run python -m osgar.tools.strip /tmp/apriltag-bundle.log --keep tag.result --out /tmp/results.log
uv run --extra apriltag python -m osgar.replay /tmp/results.log --module printer
```

The logger shows `None` on `tag.result`. This is the publication marker.
Read the member streams for payloads. Replay checks the complete batch before
delivery and decodes only the values required by the consumer. Strict producer
replay checks the recorded bundle definition and output values. Use `--force`
to skip output verification, optionally with `--output` to record regenerated
outputs. Input reconstruction still requires the selected members.

- `:gz` compresses the individual logged member.
- `:null` delivers the original value live and records `None`. A direct
  replay subscriber receives `None`. Replay rejects a bundle selection that
  requires a suppressed field. Other fields remain usable.
- In v0, `--keep tag.result` includes the marker and all members. Keeping only
  individual members preserves their ordinary records. Removing a member
  drops the affected bundle's markers and manifest. Retained streams keep
  their original IDs, so the names table can still list removed streams.

## Frozen bundle log format (v0)

**Compatibility commitment.** The existing on-disk bundle encoding is v0.
There is no version byte or extra file header. Readers must continue to accept
these recordings. An incompatible successor needs a distinct discriminator and
a v0 read path. This commitment covers log framing across threaded recording,
ZMQ recording and regenerated logs. It leaves the live transport and individual
driver schemas free to evolve.

### Container and records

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

### Manifest in Stream 0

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

### Publication on the bundle stream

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

### Publication boundaries and migration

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

Read each recording's manifest to determine its fields. For example, earlier OAK logs contain `oak.color_seq`
and `oak.color_received_us`, while newer ones contain `oak.color_sequence`
and `oak.color_capture_time_us`. Consumers may need different links or a
payload adapter. A host receipt time cannot substitute for a capture time.
Older unmarked logs remain readable as individual streams.

The fixed byte examples in `osgar/test_bundle.py` guard both reading and
writing v0. Preserve these examples when adding future formats.

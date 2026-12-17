# OAK-D HEVC capture timestamp experiment

Run from the repository root with an OAK-D Pro available to DepthAI.

```sh
uv run --extra oak --extra apriltag python -m osgar.record examples/oak_capture_timestamp/oak-apriltag.json --duration 12 --log /tmp/oak-capture.log
uv run --extra apriltag python -m osgar.replay /tmp/oak-capture.log --module tag
uv run python -m osgar.logger /tmp/oak-capture.log --stream oak.color_sequence oak.color_capture_time_us tag.capture_time_us tag.capture_sequence
```

The logger establishes the host monotonic clock origin at the start of the run.
The driver passes each frame's DepthAI timestamp, which uses that host clock,
to `bus.to_recording_time(timestamp)` and publishes the converted value as
`oak.color_capture_time_us`. The conversion uses a fixed reference. A host
wall-clock adjustment during recording can affect alignment with bus timestamps.

Each OAK frame bundle contains the image, its sequence number, and its
capture time in microseconds from the start of the log. For example,
`oak.color_frame` contains `color`, `color_sequence`, and
`color_capture_time_us`. Depth and the two stereo image streams use the
same field layout with their respective stream names.

Each AprilTag result carries `capture_time_us` and `capture_sequence`.
The original encoded packet's bus timestamp is `image_time_us`. Subtract
`image_time_us` from the result's log timestamp to measure the combined
decoder buffering, queueing, and detector delay. Replay uses the recorded
timestamps directly. The example uses `capture_timestamps: "recording_only"`.
Older experiment logs keep their original interpretation during replay.
With `capture_timestamps: true`, the result's capture timestamp is the raw
DepthAI time. With `capture_timestamps: "recording"`, the result keeps
both the mapped capture time and the raw `depthai_time_us`.

Enabled OAK video and depth streams always publish capture timestamps. Use a link such as
`["oak.depth_frame[depth,depth_capture_time_us]", "consumer.depth_frame[depth,capture_time_us]"]`
to receive a depth image together with its own acquisition timestamp on the
recording timeline. Individual subscriptions to `oak.depth`,
`oak.depth_sequence`, and `oak.depth_capture_time_us` are also available. Color
and depth retain their own capture times.

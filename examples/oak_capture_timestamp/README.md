# OAK-D HEVC capture timestamp experiment

Run from the repository root with an OAK-D Pro available to DepthAI.

```sh
uv run --extra oak --extra apriltag python -m osgar.record examples/oak_capture_timestamp/oak-apriltag.json --duration 12 --log /tmp/oak-capture.log
uv run --extra apriltag python -m osgar.replay /tmp/oak-capture.log --module tag
uv run python -m osgar.logger /tmp/oak-capture.log --stream oak.color_seq oak.color_capture_time_us tag.capture_time_us tag.capture_sequence tag.depthai_time_us
```

The driver samples DepthAI's host-synchronized monotonic clock and the recorder
clock before streaming. It uses their offset to put each frame's
`oak.color_capture_time_us` on the same timeline as bus timestamps. The offset
is fixed for the run, so a host wall-clock adjustment during recording can
change the alignment with bus timestamps.

The existing `oak.color_seq` payload remains
`[sequence, depthai_time_us]`. Subtract the raw DepthAI timestamp from
`oak.color_received_us` to measure capture-to-driver latency on that clock.

Each AprilTag result carries `capture_time_us` in microseconds from the start
of the log, along with `capture_sequence` and the raw `depthai_time_us`.
The original encoded packet's bus timestamp is `image_time_us`. Subtract
`image_time_us` from the result's log timestamp to measure the combined
decoder buffering, queueing, and detector delay. Replay uses the recorded
timestamps directly. Older experiment logs with `capture_timestamps: true`
keep their original result schema, where `capture_time_us` contains the raw
DepthAI timestamp.

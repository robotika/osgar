# OAK-D HEVC capture timestamp experiment

Run from the repository root with an OAK-D Pro available to DepthAI.

```sh
uv run --extra oak --extra apriltag python -m osgar.record examples/oak_capture_timestamp/oak-apriltag.json --duration 12 --log /tmp/oak-capture.log
uv run --extra apriltag python -m osgar.replay /tmp/oak-capture.log --module tag
uv run python -m osgar.logger /tmp/oak-capture.log --stream oak.color_seq tag.capture_time_us tag.capture_sequence
```

The driver delivers each camera-encoded access unit with its existing
`color_seq` payload, `[sequence, capture_time_us]`. The capture timestamp is
DepthAI's host-synchronized frame timestamp in microseconds on the DepthAI
monotonic clock. The `oak.color_received_us` stream uses the same clock, so
subtracting the capture timestamp gives capture-to-driver latency.

Each detection reports the originating `capture_sequence` and
`capture_time_us`. It also reports `image_time_us`, the log-relative bus
timestamp of the encoded packet. The log timestamp of the detection result
is its publication time. Subtracting `image_time_us` from that publication
time measures the combined decoder buffering, queueing, and detector delay.
Replay uses the original recorded metadata.

# AprilTag result bundle

Run from the repository root. The example generates a JPEG of AprilTag 7
and runs it through the regular AprilTag detector.

```sh
uv run --extra apriltag python -m osgar.record examples/apriltag_bundle/demo.json --log /tmp/apriltag-bundle.log --duration 5
uv run --extra apriltag python -m osgar.replay /tmp/apriltag-bundle.log --module tag
uv run --extra apriltag python -m osgar.replay /tmp/apriltag-bundle.log --module printer
uv run --extra apriltag python -m osgar.logger /tmp/apriltag-bundle.log --stream tag.image_time_us
```

The printer reports tag ID 7, the input JPEG's bus timestamp in microseconds
from the start of the log, and the result's publication timestamp. The link
renames `apriltags` to `detections` for the printer. Existing consumers can
still subscribe to `tag.apriltags` directly.

Enable this output with `bundle_results: true` on an AprilTag node that
receives JPEGs. JPEG messages each carry one complete image. The HEVC decoder
can buffer input across bus messages, so the timestamped bundle mode currently
requires JPEG input.

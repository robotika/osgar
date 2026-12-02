# local_map – local traversability map

The node `osgar.proc.local_map:LocalMap` computes a square grid map of the surroundings, centered on the robot,
from a 2D lidar scan, the robot pose and the bumpers. The map is intended for planning and obstacle avoidance.

## Overview

| | |
|---|---|
| Inputs | `scan`, `pose3d`, `bumpers` |
| Output | `gridmap` |
| Cell values | `0` traversable, `1` obstacle, `-1` unknown |
| Dependencies | `numpy` (`matplotlib` only for `draw`) |

## Inputs

- **`scan`** – a 2D lidar scan (e.g. from a 2D lidar driver, or a 3D lidar reduced to 2D): a list of distances
  in mm, one value per column. `0` = no obstacle / invalid measurement (treated as free space up to `lidar_range`).
- **`pose3d`** – `[[x, y, z], [qx, qy, qz, qw]]`, position in **meters**. The x, y and yaw are used.
  Nothing is published without `pose3d`.
- **`bumpers`** – a list of 0/1 flags, one for each segment in the `bumpers` configuration (e.g. `[left, right]`). A message of a different length is ignored (one warning is logged).

## Output `gridmap`

A list of lists `gridmap[i][j]` of size `n × n`, `n = size / resolution`. The robot is in the cell
`[n//2][n//2]`. Index `i` grows along the x axis, `j` along the y axis (to the left). The map is aligned
with the world: the x axis of the map is the x axis of the `pose3d` coordinates, and the map does not rotate
with the robot (the robot is always in the middle). The robot heading has to be taken separately from
`pose3d`. The map is published after every `scan`.

## Configuration (`init`)

All lengths in the configuration are in **meters**, angles in **degrees**, times in **seconds**.

### Map geometry

| parameter | default | meaning |
|---|---|---|
| `size` | 20 | Side of the square map in meters. The map covers the area ±`size`/2 around the robot. A larger map means a longer computation and a larger output message. |
| `resolution` | 0.2 | Size of one cell in meters. The number of cells per side is `n = size / resolution` (default 100 × 100). A finer map is more precise but slower. Thin obstacles should not be narrower than a cell. |
| `lidar_range` | 15 | Maximum lidar range in meters. Obstacles farther away are ignored and the value `0` in the scan (no obstacle) is treated as free space up to exactly this distance. It should match the real range of the lidar (or of the node producing the scan). |

### Scan orientation

| parameter | default | meaning |
|---|---|---|
| `angle_offset` | 0 | Angle of the first scan column relative to the forward direction (positive = left, counter-clockwise). If column 0 points backwards, use `-180`. |
| `fov` | 360 | Angle covered by the whole scan. Column `i` of `N` lies at the angle `angle_offset + i * fov / N`, so the number of columns is taken from the scan (any scan resolution works). |
| `flip_scan` | false | Set to `true` if the scan columns go clockwise (the angles are negated). Usually `false` when the scan is already counter-clockwise. |

With a wrong orientation the obstacles appear mirrored or half a turn away. It is best to verify it on a log
replay (`--draw`). The orientation has to be set for the particular lidar, e.g. if column 0 points backwards use
`angle_offset: -180`, `flip_scan: false`.

### Accumulation

| parameter | default | meaning |
|---|---|---|
| `accumulate` | false | `false`: the map is built only from the last scan (the area outside the current view is unknown). `true`: the robot remembers what it has already seen. An obstacle that the lidar stops seeing (occluded, out of range) stays in the map until the lidar confirms free space there. Requires `pose3d`. |

### Bumpers

| parameter | default | meaning |
|---|---|---|
| `bumpers` | [] | A list of segments `[x1, y1, x2, y2]` in meters relative to the robot center (x forward, y left), one per bumper. The order must match the order of the flags in the `bumpers` message (e.g. `[left, right]`). A pressed bumper creates an obstacle along its segment at the current robot position and heading; it lasts forever. Example: `[[1, 0, 1, 0.9], [1, -0.9, 1, 0]]` are two bumpers 1 m in front of the center, left and right. |

### Detection of stable obstacles from the lidar

Disabled unless `detect_permanent: true`. An obstacle is promoted to permanent only if it meets **all** the criteria.

| parameter | default | meaning |
|---|---|---|
| `detect_permanent` | false | Enables promotion of stable lidar obstacles to the permanent layer. Permanent obstacles survive the shift of the map and stay even outside the lidar range. Requires `pose3d`. |
| `min_hits` | 30 | How many times the lidar must have seen the cell as an obstacle. At a scan rate of ~10 Hz, 30 is about 3 s of observation. |
| `min_ratio` | 0.8 | Minimum share of hits `hits / (hits + misses)`. Filters out obstacles that appear in the cell only occasionally (noise, moving objects). `1` = always seen. |
| `min_cells` | 5 | Minimum size of a connected group of candidate cells (including the diagonal neighborhood). Small clusters (noise, thin poles) are not promoted. The size depends on `resolution`. |
| `analysis_period` | 1.0 | How often (s) the analysis runs. The counters are updated with every scan, but the promotion and removal only run this often, which saves computing time. |
| `clear_misses` | 20 | Number of consecutive free observations of a cell after which its history is forgotten and a lidar permanent obstacle is removed. A hit interrupts the series. Obstacles from bumpers are never removed. A higher value = more stable, but a slower reaction to a removed obstacle. |

### Tuning

- Moving obstacles get promoted? Increase `min_ratio` or `min_hits`.
- Real obstacles are not promoted? Decrease `min_hits` or `min_cells`.
- A removed obstacle stays? Decrease `clear_misses`.

## How it works

1. For every scan column the angle is computed (`angle_offset + i * fov / number_of_columns`, plus yaw).
   The ray is sampled with a half-cell step: points before the measured distance are free, the end point is an
   obstacle (an obstacle wins over free space), and what the ray did not reach is unknown.
2. **Current layer**
   - *Snapshot* (`accumulate: false`): the map comes only from the last scan.
   - *Accumulation* (`accumulate: true`): a world-aligned memory moves with the robot. New known measurements
     overwrite the memory, unknown cells do not change it. An obstacle therefore stays in the map even when
     the lidar stops seeing it (e.g. behind a corner), and disappears only when the lidar confirms free space.
3. **Permanent layer** – obstacles stored in world coordinates (independent of the window around the robot),
   so they survive the shift of the window and are visible again after a return. Sources:
   - **`bumper`** – a pressed bumper adds its segment (at the robot position and heading) and it lasts forever.
   - **`lidar`** – a stable obstacle detected from the lidar (see below).
4. **Merge** – in the resulting `gridmap` the value is `1` wherever there is an obstacle in any layer; otherwise
   the current layer applies. The permanent layer never changes free space in any other way than to an obstacle.

### Detection of stable obstacles (`detect_permanent`)

For every cell in world coordinates the node counts how many times the lidar saw it as an obstacle (`hits`),
as free (`misses`), and how many free observations in a row there were. Once per `analysis_period` a cell
becomes a candidate if it is an obstacle in the current scan and at the same time `hits ≥ min_hits` and the
ratio is `≥ min_ratio`. The candidates are joined into connected groups (8-neighborhood) and groups smaller
than `min_cells` are discarded; the rest is added as `lidar`. Moving objects (people, vehicles) are thus not
promoted.

A `lidar` cell is removed from the permanent layer when the lidar sees it as free `clear_misses` times in a
row. Cells hidden behind another obstacle or outside the window stay. The `bumper` source is never removed.

## Usage with LocalPlanner

`osgar.lib.local_planner.LocalPlannerNumpy` (`LocalPlanner`) can accept a `gridmap` instead of a scan:

```python
planner.update_gridmap(gridmap, resolution, yaw)   # yaw from pose3d (osgar.lib.quaternion.heading)
good, direction = planner.recommend(desired_dir)   # direction in the robot frame
```

Cells with the value `1` (including obstacles from bumpers) are converted to points, rotated by `-yaw` to the
robot frame and processed the same way as points from a scan; `0` and `-1` are ignored. Only obstacles within
`max_obstacle_distance` are considered.

## Configuration example

Example of the module configuration (the other modules of the robot are omitted):

```json
{
  "version": 2,
  "robot": {
    "modules": {
      "local_map": {
        "driver": "osgar.proc.local_map:LocalMap",
        "in": ["scan", "pose3d", "bumpers"],
        "out": ["gridmap"],
        "init": {
          "size": 20, "resolution": 0.2, "lidar_range": 15,
          "angle_offset": -180, "flip_scan": false,
          "accumulate": true,
          "detect_permanent": true,
          "bumpers": [[1, 0, 1, 0.9], [1, -0.9, 1, 0]]
        }
      }
    },
    "links": [
      ["scan.scan", "local_map.scan"],
      ["lsqr.pose3d", "local_map.pose3d"],
      ["receiver.bumpers", "local_map.bumpers"]
    ]
  }
}
```

The order of the segments in `bumpers` must match the order of the values in the message (e.g. `[left, right]`,
so the first segment is the left bumper, y > 0).

## Running and debugging

Replay of a log with visualization (`-v` collects the history for `draw`, `--draw` displays it):

```
python -m osgar.replay <log> --config <config with local_map> --module local_map -F -v --draw
```

Visualization: gray = unknown, white = free, black = obstacle, red dot = robot, arrow = its heading.
On a machine without a display use `MPLBACKEND=Agg`.

Tests (from the osgar root directory):

```
python -m unittest osgar.proc.test_local_map
```

## Limitations and warnings

- The value `0` in the scan means "free", so invalid measurements can erase a remembered obstacle.
- An obstacle behind which the lidar never sees a free cell cannot be disproved (the space behind it is unknown).
- The position is rounded to cells, with an error of up to half a cell; the heading from `pose3d` is often
  unreliable at the beginning of a drive.
- Time is taken only from `self.time` (compatible with `osgar.replay`).
- Units: the scan in mm, `pose3d` and the configuration in meters.

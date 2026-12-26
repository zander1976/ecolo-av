# aav_radar_ti

The driver for the TI IWR6843AOP mmWave radar, in Rust (rclrs). It sends the radar a
`.cfg` over the command port, reads its binary frames from the data port, and publishes a
`PointCloud2`. Ported on 17 Dec 2026 from the 2025-26 team's Python
(`AAV-2025-2026/Nav_Radar`), with its node name, parameters, topics, fields and QoS:
[PROVENANCE.md](./PROVENANCE.md) has the commit, every change, and where the Rust differs.
The Python is in git at the tag `save/radar-ti-py-2026-12-17`.

On the car, `aav_sensors`' `sensors.launch.py radar:=true` starts `pcl_pub` as node
`radar`, with `cfg/base.cfg`, on `/sensors/radar/points`.

## Overview

```
cfg/<name>.cfg ─command port (115200)─> IWR6843AOP ─data port (921600)─> FrameSplitter
                                                     parse_frame ─> pcl_pub ─> PointCloud2
```

| Crate | What | ROS? |
|---|---|---|
| `crates/ti-mmwave` | the cfg, the frames, both parsers, the ROI, the cloud bytes, the pretend clusters | no |
| `crates/radar-node` | `pcl_pub` and `mock_radar_publisher`, the ROS processes | yes |

| Mode | Picked by | `<topic>` fields | Axes |
|---|---|---|---|
| out-of-box | a cfg path with no "tracking" before its first `.` (`base.cfg`) | x, y, z, intensity, velocity | x forward, y left |
| 3D tracking | "tracking" before the path's first `.`: `3d_tracking_*.cfg`, `AOP_6m_tracking_default.cfg` | the same 5 | TI's: x right, y forward |

In tracking mode, `<topic>_target` (with `publish_target_tracker`) carries the tracked
targets: x, y, z, velocity_x/y/z, acceleration_x/y/z.

## Interface

### `pcl_pub` (node `iwr6843aop`, renamed `radar` by launch)

| Publishes | Type | QoS |
|---|---|---|
| `<topic>` | `sensor_msgs/PointCloud2`, `f32` fields, 20 bytes a point | best effort, keep last one per CPU |
| `<topic>_target` | `sensor_msgs/PointCloud2`, 36 bytes a target | the same; tracking mode only |

A frame with no points is an empty cloud.

| Parameter | Default |
|---|---|
| `cfg_path` | the installed `cfg/base.cfg` |
| `command_port`, `data_port` | `/dev/aav/radar_cmd`, `/dev/aav/radar_data` |
| `command_baud`, `data_baud` | 115200, 921600 (0 leaves the speed alone: a pseudo-terminal) |
| `topic` | `ti_mmwave_0` (`aav_sensors` sets `/sensors/radar/points`) |
| `frame_id` | `radar_link` |
| `roi` | '' or `xl_xu;yl_yu;zl_zu` (m, in the published axes) |
| `publish_target_tracker` | false |
| `output_RA_heatmap`, `output_RD_heatmap`, `debug_mode` | false: the Python's, not in the Rust; warn if set |

### `mock_radar_publisher`

A pretend cloud, three clusters of 10, 12 and 14 points, best effort, keep last 10.
Parameters: `topic` (`/ti_radar_0/ti_mmwave_0`), `frame_id` (`radar_link`),
`publish_rate_hz` (10.0), `mode` (`moving`, or `static`). `aav_radar_clusters`'
`radar_clusters.launch.py mock:=true` starts it.

### Configs

- `cfg/*.cfg`: TI's radar configs. `base.cfg` gives 8.4 m at 10 Hz (indoor demo
  settings). `cfg/rules.txt`: TI's notes on the commands.

## Invariants

- Only out-of-box mode gives REP-103 axes. Use it (`base.cfg`) for anything that feeds a
  costmap.
- The cloud is best effort: subscribers must match it.
- A frame is as long as its header says, and goes out when its last byte is in, stamped
  when its first bytes came (26 Dec). A length that can't be right: up to the next frame.
- The radar's fields (x, y, z, intensity, velocity) are what `aav_bench`'s `mock_radar`
  and `aav_sim_models`'s `sim_radar` copy.
- The driver never changes port permissions: a port it can't open is an error that points
  at `tools/udev/99-aav.rules`.

## Side Effects

- Opens two serial ports and writes the cfg to the radar, 10 ms a line; sends
  `sensorStop` on the way out.
- Exits with an error when no whole frame comes for 5 s, or more than 20 frames in a row
  fail, so a launch `respawn` can bring it back.

## Verification

```sh
(cd ros/sensors/aav_radar_ti && cargo test -p ti-mmwave)     # also in tools/test.sh
colcon build --packages-select aav_radar_ti
colcon test --packages-select aav_radar_ti                    # + both processes, on ptys
```

Untested on the car. Without the radar:
`ros2 launch aav_radar_clusters radar_clusters.launch.py mock:=true minimum_points:=5`.

## Known gaps

- `pcl_pub`'s and `mock_radar_publisher`'s default topics are still the old names
  (`ti_mmwave_0`, `/ti_radar_0/ti_mmwave_0`); their launchers set `/sensors/radar/points`.
- The cfg files are indoor demos (`base.cfg`: 8.4 m range, 10 Hz).
- No heat maps (the Python drew them in a matplotlib window).

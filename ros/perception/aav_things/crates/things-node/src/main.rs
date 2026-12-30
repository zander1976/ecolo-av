//! things: the lidar's cubes as things with an id, a speed and a memory, in Rust. A
//! drop-in for aav_things' Python node: the same name, topics, QoS, frames, parameters
//! and answers.
//!
//! Subscribes  /perception/voxels/cubes    sensor_msgs/PointCloud2 (aav_voxels), base_link:
//!                                         every 0.25 m cube over the road; reliable, the
//!                                         newest only. With cubes_from:=voxel_map instead
//!                                         /perception/voxel_map/new: the cubes not on the
//!                                         baked map (aav_voxel_map with a background)
//!             /perception/radar/clusters  sensor_msgs/PointCloud2 (aav_radar_clusters), the
//!                                         radar's frame: x y velocity cluster; each
//!                                         cluster's mean radial speed, the car's own taken
//!                                         off, gives the nearest thing its speed along the
//!                                         ray (radar:=true only, best effort)
//!             /localization/odom/local    nav_msgs/Odometry: the car's speed (for the radar)
//!             /perception/detections      vision_msgs/Detection2DArray (names or
//!                                         camera_people true only): a thing whose box
//!                                         overlaps one takes its label (names); a person
//!                                         the lidar doesn't have is a thing of their own,
//!                                         their distance guessed (camera_people)
//!             camera_info_topics          sensor_msgs/CameraInfo (as the detections): each lens
//!             /map                        nav_msgs/OccupancyGrid, transient local (background
//!                                         true, no background_chunks): cubes on its walls
//!                                         (grown background_slack m) are dropped before
//!                                         grouping; with background_below, only lower ones.
//!                                         With background_chunks (a folder of the NDT map's
//!                                         chunks) the 3 x 3 chunks round the car instead
//! Reads       background_scene            a baked scene's file (scene-core, the Lab page's
//!                                         BAKE; empty: none): cubes on its still cells, or a
//!                                         cell beside one, are dropped first, in the cubes'
//!                                         own frame (base_link: the car on stands). Read
//!                                         again within 2 s of a new bake
//!             /tf, /tf_static             odom <- base_link at each cloud's stamp; odom <-
//!                                         the radar; map <- base_link (background); base_link
//!                                         <- each camera (names, camera_people)
//! Publishes   /world/things               aav_interfaces/Things, odom, at `rate` (10 Hz):
//!                                         every confirmed thing, moved on its speed to the
//!                                         stamp, and where it will be 0.5, 1, 2, 3 s on
//!                                         (`ahead`: the doubt growing)
//!             /world/things/markers       visualization_msgs/MarkerArray, odom: a box in its
//!                                         kind's colour, a speed arrow, and its words
//!             /system/things/health       diagnostic_msgs/DiagnosticArray, 1 Hz, only with
//!                                         watch:=true (aav_watch; trace:=true writes a trace)
//! Parameters  aav_things' (config/things.yaml): size, gap, min_cubes, max_size,
//!             beam_step, graze, max_reach (the gap along the line of sight); the
//!             tracker's (gate ... small_slack, moving_chi2, mover_keep_ratio,
//!             grow_slack); radar,
//!             rate, background, background_slack,
//!             background_chunks, background_min_z, background_below, background_scene;
//!             cubes_from (voxels or voxel_map); names, name_min_iou,
//!             name_hold, name_min_side, name_ceiling, name_min_score,
//!             name_still_vehicle_score (0.3: a vehicle box names a still thing from
//!             this score; the detector must send that low), name_vehicle_side (0.9 m:
//!             a thing narrower never takes a vehicle's name), camera_info_topics;
//!             camera_people (false), camera_people_range (15 m), camera_people_confirm
//!             (3 pictures), camera_people_keep (2 s unseen), camera_people_keep_near
//!             (10 s, their feet below the picture), camera_people_doubt (0.1 m per m).
//!
//! A cloud newer than /tf waits for it (things_core::tf_wait), never blocking. No serving,
//! no calls. The maths is the `things-core` crate, with no ROS.

use std::sync::Arc;

use anyhow::Result;
use rclrs::*;
use things_node::{build, Sources};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("things")?;
    let _things = build(&node, Sources::TOPICS)?;
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

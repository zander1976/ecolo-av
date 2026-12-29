//! voxels: the roof lidar's cloud as coarse cubes around base_link, in Rust. A drop-in
//! for aav_voxels_py's Python node: the same name, topics, QoS, frames, fields and status.
//!
//! Subscribes  /sensors/lidar/points       sensor_msgs/PointCloud2 (the lidar's driver; the
//!                                         simulator's), reliable, keep last 1: a cloud that
//!                                         comes while one is cut replaces the one waiting
//!             /localization/odom/local    nav_msgs/Odometry, only with steps:=true: where
//!                                         base_link is in odom, to keep the kerbs
//! Publishes   /perception/voxels/cubes    sensor_msgs/PointCloud2, base_link, x y z
//!                                         float32, reliable, depth 1: for every cube (size,
//!                                         0.25 m) holding a point between min_height and
//!                                         max_height above the fitted road, its point
//!                                         nearest base_link; the cloud's stamp
//!             /perception/voxels/ground   sensor_msgs/PointCloud2, base_link, the same QoS:
//!                                         the centre of every flat square where the lidar
//!                                         saw the road (free space: the costmap clears with it)
//!             /perception/voxels/steps    sensor_msgs/PointCloud2, base_link, the same QoS,
//!                                         only with steps:=true: the high side of every
//!                                         sudden step in the ground (a kerb), 0.1 m squares
//!                                         (voxels::steps, TODO 119), not the foot of
//!                                         anything taller than a kerb (voxels::kerbs_only,
//!                                         TODO 189), and those of the last
//!                                         step_keep s, kept in odom (voxels::StepMemory);
//!                                         those under every beam (nearer the lidar than
//!                                         its height / tan 15 degrees) while they stay
//!                                         there, however long (TODO 219), until the
//!                                         lidar sees through their spot (TODO 319)
//!             /perception/voxels/status   diagnostic_msgs/DiagnosticStatus, every cloud: ms,
//!                                         cubes, ground_cubes, points, fitted, roll_deg,
//!                                         pitch_deg, clouds_dropped (and steps, with
//!                                         steps:=true)
//! Parameters  size (m), min_height, max_height (m above the road), range_max (m from
//!             base_link): nav2.yaml's voxels: block, as the Python reads it. lidar_xyz (m),
//!             lidar_rpy (rad): vehicle.yaml's lidar_link; body ([x from, x to, half the
//!             width], m): aav_lidar scan.body_box. navigation.launch.py passes all
//!             three; they have no defaults, so a missing one stops the node.
//!             steps (bool, false), step_min (m, 0.10), step_radius (m, 0.3), step_range
//!             (m, 12), step_keep (s, 10): the kerbs' step finder and how long it keeps
//!             each kerb (navigation.launch.py kerbs:=true).
//!
//! No serving, no calls, never TF. The maths is the `voxels` crate, with no ROS.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/voxels/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::PointCloud2;
use voxels_node::{cloud_options, odom_options, Voxels};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("voxels")?;
    let watch = Watch::new(&node)?;
    let voxels = Voxels::new(&node)?;
    let kerbs = voxels.has_kerbs();
    let worker = node.create_worker(voxels);
    let _cloud = worker.create_subscription(
        cloud_options(),
        watch.worker_sub(
            "/sensors/lidar/points",
            |s: &mut Voxels, msg: PointCloud2| {
                s.on_cloud(&msg);
            },
        ),
    )?;
    // Where the car is in odom, to keep the kerbs where they are as it drives.
    let _odom = if kerbs {
        Some(worker.create_subscription(
            odom_options(),
            watch.worker_sub(
                "/localization/odom/local",
                |s: &mut Voxels, msg: Odometry| s.on_odom(&msg),
            ),
        )?)
    } else {
        None
    };

    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

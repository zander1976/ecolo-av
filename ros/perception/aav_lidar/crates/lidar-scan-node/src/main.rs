//! lidar_scan: the roof lidar's cloud as a 2D scan around base_link, in Rust. A drop-in
//! for aav_lidar's Python node: the same name, topics, QoS, frame and ranges.
//!
//! Subscribes  /sensors/lidar/points  sensor_msgs/PointCloud2 (the lidar's driver; the
//!                                    simulator's), reliable, keep last 1: the newest only
//! Publishes   /sensors/lidar/scan    sensor_msgs/LaserScan, best effort (sensor data), in
//!                                    base_link, the cloud's stamp: for each direction, the
//!                                    nearest point between min_height and max_height above
//!                                    the road, inf where none
//! Parameters  min_height, max_height (m above the road), angle_min, angle_max,
//!             angle_increment (rad), range_min, range_max (m from base_link), scan_time
//!             (s): nav2.yaml's lidar_scan: block, as the Python reads it. lidar_xyz (m),
//!             lidar_rpy (rad): vehicle.yaml's lidar_link; body ([x from, x to, half the
//!             width], m): the car's own outline (lidar_scan::body_box).
//!             navigation.launch.py passes all three; they have no
//!             defaults, so a missing one stops the node.
//!
//! No serving, no calls, never TF. The maths is the `lidar-scan` crate, with no ROS.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/lidar_scan/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use lidar_scan_node::{cloud_options, LidarScan};
use rclrs::*;
use ros_env::sensor_msgs::msg::PointCloud2;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("lidar_scan")?;
    let watch = Watch::new(&node)?;
    let worker = node.create_worker(LidarScan::new(&node)?);
    let _cloud = worker.create_subscription(
        cloud_options(),
        watch.worker_sub(
            "/sensors/lidar/points",
            |s: &mut LidarScan, msg: PointCloud2| {
                s.on_cloud(&msg);
            },
        ),
    )?;

    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

//! mock_radar_publisher: a pretend TI radar cloud, three clusters, in Rust. The Python
//! node's port (`mock_radar_publisher.py`), with its name, parameters, topic and QoS.
//!
//! Publishes   <topic>  sensor_msgs/PointCloud2  x, y, z, intensity, velocity (f32),
//!                      best effort, keep last 10
//! Parameters  topic (/ti_radar_0/ti_mmwave_0), frame_id (radar_link),
//!             publish_rate_hz (10.0), mode (moving, or static)
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/mock_radar_publisher/health (DiagnosticArray, 1 Hz).

use std::{
    sync::Arc,
    time::{Duration, Instant},
};

use anyhow::Result;
use car_timer::CarTime;
use rclrs::*;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use ti_mmwave::{mock_points, points_bytes, MockMode, POINT_FIELDS};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("mock_radar_publisher")?;
    let topic: ReadOnlyParameter<Arc<str>> = node
        .declare_parameter("topic")
        .default("/ti_radar_0/ti_mmwave_0".into())
        .read_only()?;
    let frame_id: ReadOnlyParameter<Arc<str>> = node
        .declare_parameter("frame_id")
        .default("radar_link".into())
        .read_only()?;
    let rate: ReadOnlyParameter<f64> = node
        .declare_parameter("publish_rate_hz")
        .default(10.0)
        .read_only()?;
    let mode: ReadOnlyParameter<Arc<str>> = node
        .declare_parameter("mode")
        .default("moving".into())
        .read_only()?;

    let name = topic.get();
    let publisher: Publisher<PointCloud2> =
        node.create_publisher(name.as_ref().keep_last(10).best_effort())?;
    let (frame_id, kind) = (frame_id.get().to_string(), MockMode::from_name(&mode.get()));
    log_info!(
        node.logger(),
        "Publishing mock radar points on {} at {:.1} Hz (mode={})",
        topic.get(),
        rate.get(),
        mode.get()
    );
    let watch = Watch::new(&node)?;
    let start = Instant::now();
    let period = Duration::from_secs_f64(1.0 / rate.get().max(0.1));
    let clock_node = Arc::clone(&node);
    let _timer = node.create_timer_repeating(
        period.car_time(&node),
        watch.timer("publish", period, move || {
            let points = mock_points(kind, start.elapsed().as_secs_f64());
            let mut msg = PointCloud2::default();
            msg.header.stamp = clock_node
                .get_clock()
                .now()
                .to_ros_msg()
                .unwrap_or_default();
            msg.header.frame_id.clone_from(&frame_id);
            msg.height = 1;
            msg.width = u32::try_from(points.len()).unwrap_or(u32::MAX);
            msg.fields = (0u32..)
                .zip(POINT_FIELDS)
                .map(|(i, name)| PointField {
                    name: name.to_owned(),
                    offset: 4 * i,
                    datatype: PointField::FLOAT32,
                    count: 1,
                })
                .collect();
            msg.point_step = 20;
            msg.row_step = msg.point_step * msg.width;
            msg.is_dense = true;
            msg.data = points_bytes(&points);
            if let Err(e) = publisher.publish(msg) {
                log_error!(clock_node.logger(), "{e}");
            }
        }),
    )?;

    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

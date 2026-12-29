//! sensor_link: a real camera or lidar on another computer, for this virtual car (the
//! Garage, step 6; `docs/designs/2026-12-28_the-garage.md`).
//!
//! ```text
//! the driver on any computer ─/world/sensors/<computer>/...─> [domain 101] ─> sensor_link
//!        ─/vehicle/sim/real/...─> real_camera, real_lidar ─> as a sensor on this computer
//! ```
//!
//! Two contexts, as `pad_link`: the car's own domain, and the world domain
//! (`world_domain`, `world_range`, `world_peers`).
//!
//! Subscribes  world domain, best effort, the newest only:
//!             /world/sensors/<camera_from>/camera/image_raw/compressed
//!             (sensor_msgs/CompressedImage)
//!             /world/sensors/<lidar_from>/lidar/points (sensor_msgs/PointCloud2)
//! Publishes   /vehicle/sim/real/camera/front_left/image_raw/compressed, and
//!             /vehicle/sim/real/lidar/points: each message as it came
//! Parameters  camera_from, lidar_from: a computer's name; empty: not that one
//!
//! **A virtual car only**: it refuses to start on the real car's domain. It makes no
//! message of its own: a sensor that goes quiet is quiet here, and the car stops for it.

use std::{sync::Arc, thread};

use anyhow::{anyhow, Result};
use peer_core::pads::{sensor_topic, Sensor};
use peer_node::{discovery, list, refuse_the_real_cars_domain, world_plan};
use rclrs::*;
use ros_env::sensor_msgs::msg::{CompressedImage, PointCloud2};

fn main() -> Result<()> {
    refuse_the_real_cars_domain("no sensor from the network feeds it")?;
    let context = Context::default_from_env()?;
    let mut private = context.create_basic_executor();
    let node = private.create_node("sensor_link")?;
    // Each handle kept to the end: dropped, `ros2 param` no longer sees it.
    let text = |name: &str, default: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
        let p = node
            .declare_parameter(name)
            .default(Arc::<str>::from(default));
        Ok(p.read_only()?)
    };
    let (range, peers) = (text("world_range", "LOCALHOST")?, text("world_peers", "")?);
    let domain = node
        .declare_parameter::<i64>("world_domain")
        .default(101)
        .read_only()?;
    let plan = world_plan(
        u8::try_from(domain.get()).map_err(|_| anyhow!("world_domain"))?,
        discovery(&range.get())?,
        list(&peers.get()),
    )?;
    let (camera_from, lidar_from) = (text("camera_from", "")?, text("lidar_from", "")?);
    let from = |computer: &str, sensor: Sensor| -> Result<Option<String>> {
        if computer.is_empty() {
            return Ok(None);
        }
        let topic = sensor_topic(computer, sensor)
            .ok_or_else(|| anyhow!("{computer:?} is no computer's name"))?;
        log_info!(node.logger(), "{topic} feeds this car");
        Ok(Some(topic))
    };
    let camera = from(&camera_from.get(), Sensor::Camera)?;
    let lidar = from(&lidar_from.get(), Sensor::Lidar)?;
    if camera.is_none() && lidar.is_none() {
        return Err(anyhow!("camera_from or lidar_from: name a computer"));
    }

    let world_context = world_ros::open_context(&plan)?;
    let mut world = world_context.create_basic_executor();
    let world_node = world_ros::plan_node(&world, &plan, "sensor_link")?;
    let _camera = camera
        .map(|topic| {
            let on: Publisher<CompressedImage> = node.create_publisher(
                "/vehicle/sim/real/camera/front_left/image_raw/compressed"
                    .keep_last(1)
                    .reliable(),
            )?;
            world_node.create_subscription(
                topic.as_str().keep_last(1).best_effort(),
                move |m: CompressedImage| {
                    let _ = on.publish(m);
                },
            )
        })
        .transpose()?;
    let _lidar = lidar
        .map(|topic| {
            let on: Publisher<PointCloud2> =
                node.create_publisher("/vehicle/sim/real/lidar/points".keep_last(1).reliable())?;
            world_node.create_subscription(
                topic.as_str().keep_last(1).best_effort(),
                move |m: PointCloud2| {
                    let _ = on.publish(m);
                },
            )
        })
        .transpose()?;

    let world_commands = Arc::clone(world.commands());
    let world_thread = thread::Builder::new().name("world".into()).spawn(move || {
        let _context = world_context;
        for e in world.spin(SpinOptions::default()) {
            eprintln!("sensor_link: world domain: {e}");
        }
    })?;
    let commands = Arc::clone(private.commands());
    let world_halt = Arc::clone(&world_commands);
    ctrlc::set_handler(move || {
        commands.halt_spinning();
        world_halt.halt_spinning();
    })?;
    private.spin(SpinOptions::default()).first_error()?;
    world_commands.halt_spinning();
    let _ = world_thread.join();
    Ok(())
}

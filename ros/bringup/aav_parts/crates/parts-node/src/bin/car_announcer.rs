//! car_announcer: says who this car is, latched, and again every 2 s
//! (docs/designs/2026-12-03_digital-twin.md, section 3: who's who). The repeat is for the
//! world sim on the real car's domain: its subscriptions there are best-effort, and a
//! best-effort reader never gets a latched message kept from before it joined (measured
//! 3 Dec, Cyclone DDS: DQ5).
//!
//! car.launch.py and sim.launch.py start it only with car_file:= (empty, the default: not
//! started, today's behaviour). The launch has already checked the domain for the car's
//! kind and that no other car is on it; two cars starting at the same moment can both
//! pass, so it also listens: another car's announcement on this domain is logged as an
//! error, every time one arrives.
//!
//! Subscribes  /system/car    aav_interfaces/CarInfo, latched: another car on this domain
//! Publishes   /system/car    aav_interfaces/CarInfo, latched (reliable, transient local,
//!                            depth 1), at start and every 2 s: name, colour, kind
//!                            (REAL_CAR, VIRTUAL_CAR), domain (ROS_DOMAIN_ID), car_file
//!             /system/parts  aav_interfaces/Parts, latched, at start and every 2 s, with parts:=
//!                            true: each slot of the car file LIVE with its part, allowed
//!                            empty (nothing swaps; step 3). Read only
//! Parameters  car_file (string, required: the car file's path)
//!             parts (bool, true): publish /system/parts. sim.launch.py keeper:=true sets
//!                            false: the parts keeper publishes it then (one publisher)
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/car_announcer/health (DiagnosticArray, 1 Hz).

use std::{sync::Arc, time::Duration};

use anyhow::{bail, Context as _, Result};
use kept_param::Keep as _;
use parts_core::{domain_from_env, slots_from_yaml, Car, SlotView};
use parts_node::{parts_msg, wall_now, PARTS_TOPIC};
use rclrs::IntoTimerOptions;
use rclrs::*;
use ros_env::aav_interfaces::msg::{CarInfo, Parts};
use ros_env::std_msgs::msg::Header;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("car_announcer")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// How often both messages are said again.
const REPEAT: Duration = Duration::from_secs(2);

type Keep = (Subscription<CarInfo>, Timer, Watch);

fn start(node: &Node) -> Result<Keep> {
    let path = node
        .declare_parameter::<Arc<str>>("car_file")
        .default("".into())
        .read_only()?
        .keep()
        .to_string();
    if path.is_empty() {
        bail!("car_file is empty: give the car file's path (car_file:= in the launch)");
    }
    let text = std::fs::read_to_string(&path).with_context(|| format!("reading {path}"))?;
    let car = Car::from_yaml(&text).with_context(|| format!("in {path}"))?;
    let slots = slots_from_yaml(&text).with_context(|| format!("in {path}"))?;
    let say_parts = node
        .declare_parameter::<bool>("parts")
        .default(true)
        .read_only()?
        .keep();
    let domain = domain_from_env(std::env::var("ROS_DOMAIN_ID").ok().as_deref())?;

    let latched = || "/system/car".keep_last(1).reliable().transient_local();
    let out = node.create_publisher::<CarInfo>(latched())?;
    let info = CarInfo {
        header: Header {
            stamp: node.get_clock().now().to_ros_msg().unwrap_or_default(),
            frame_id: String::new(),
        },
        name: car.name.clone(),
        colour: car.colour.clone(),
        kind: car.kind.code(),
        domain,
        car_file: path.clone(),
    };
    out.publish(info.clone())?;
    let parts = if say_parts {
        let parts_out =
            node.create_publisher::<Parts>(PARTS_TOPIC.keep_last(1).reliable().transient_local())?;
        let message = parts_msg(&SlotView::from_car_file(&slots, car.kind), wall_now());
        parts_out.publish(message.clone())?;
        Some((parts_out, message))
    } else {
        None
    };
    let logger = node.logger().clone();
    let watch = Watch::new(node)?;
    log_info!(
        &logger,
        "car '{}' ({}, {}) on domain {domain}, from {path}",
        car.name,
        car.kind,
        car.colour
    );
    let heard = node.create_subscription(
        latched(),
        watch.sub("/system/car", move |m: CarInfo| {
            if let Some(why) = car.clash(domain, &m.name) {
                log_error!(&logger, "{why}");
            }
        }),
    )?;
    let repeat = node.create_timer_repeating(
        REPEAT.steady_time(),
        watch.timer("repeat", REPEAT, move || {
            // A failed repeat is said again in 2 s.
            let _ = out.publish(info.clone());
            if let Some((parts_out, message)) = &parts {
                let _ = parts_out.publish(message.clone());
            }
        }),
    )?;
    Ok((heard, repeat, watch))
}

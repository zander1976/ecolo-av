//! run_info, in Rust: which algorithms this run uses, as the launch chose them, for the
//! screens. The same node as the Python run_info.py it replaced (15 Dec), topic for topic.
//!
//! Subscribes  nothing
//! Publishes   system/algorithms   diagnostic_msgs/DiagnosticStatus, reliable, transient local
//!                                 (latched), depth 1: name algorithms, level OK, message one
//!                                 short line (own, mpc, voxels...), hardware_id the run
//!                                 (sim world:=road, car), values one row each - run, planner,
//!                                 path follower, obstacles, local EKF, global EKF, NDT,
//!                                 AMCL; virtual things, when on. Again every period seconds,
//!                                 so a screen that joins late sees it at once.
//! Serves      nothing
//! Calls       nothing
//!
//! Parameters  profile, nav, planner, tracker, lidar, radar, voxels, amcl, ndt, ndt_ekf,
//!             virtual_things: the launch's own choices, already checked (sim.launch.py,
//!             car.launch.py fill them); period (2.0 s); watch, trace, trace_dir (aav_watch:
//!             with watch:=true it also publishes system/run_info/health, 1 Hz).
//!
//! It says what the launch asked for, not what is alive (/drivers/nav/track/status says
//! which follower runs). The words are the run-info-core crate (no ROS).

use std::sync::Arc;
use std::time::Duration;

use anyhow::{bail, Result};
use car_timer::CarTime;
use kept_param::Keep as _;
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use run_info_core::{Choices, Switches};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("run_info")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// A read-only true or false.
fn flag(node: &Node, name: &str, default: bool) -> Result<bool> {
    Ok(node
        .declare_parameter::<bool>(name)
        .default(default)
        .read_only()?
        .keep())
}

/// A read-only word.
fn word(node: &Node, name: &str, default: &str) -> Result<String> {
    Ok(node
        .declare_parameter::<Arc<str>>(name)
        .default(default.into())
        .read_only()?
        .keep()
        .to_string())
}

/// The message, then the publisher and its timer, kept alive while the node spins.
fn start(node: &Node) -> Result<Vec<Box<dyn std::any::Any>>> {
    let d = Switches::default();
    let switches = Switches {
        profile: word(node, "profile", &d.profile)?,
        nav: flag(node, "nav", d.nav)?,
        planner: word(node, "planner", &d.planner)?,
        tracker: word(node, "tracker", &d.tracker)?,
        lidar: flag(node, "lidar", d.lidar)?,
        radar: flag(node, "radar", d.radar)?,
        voxels: flag(node, "voxels", d.voxels)?,
        amcl: flag(node, "amcl", d.amcl)?,
        ndt: flag(node, "ndt", d.ndt)?,
        ndt_ekf: flag(node, "ndt_ekf", d.ndt_ekf)?,
        virtual_things: flag(node, "virtual_things", d.virtual_things)?,
    };
    let period = node
        .declare_parameter::<f64>("period")
        .default(2.0)
        .read_only()?
        .keep();
    if period.is_nan() || period <= 0.0 {
        bail!("period:={period}: seconds above 0");
    }
    let choices = Choices::try_from(switches)?;
    let watch = Watch::new(node)?;
    let msg = DiagnosticStatus {
        level: DiagnosticStatus::OK,
        name: "algorithms".to_owned(),
        message: choices.summary(),
        hardware_id: choices.profile.clone(),
        values: choices
            .rows()
            .into_iter()
            .map(|(key, value)| KeyValue {
                key: key.to_owned(),
                value,
            })
            .collect(),
    };
    let publisher: Publisher<DiagnosticStatus> = node.create_publisher(
        "system/algorithms"
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    publisher.publish(msg.clone())?;
    watch.published("system/algorithms");
    log_info!(node.logger(), "run_info: {}", msg.message);
    let again = Arc::clone(&publisher);
    let logger = node.logger().clone();
    let every = Duration::from_secs_f64(period);
    let sent = watch.clone();
    let timer = node.create_timer_repeating(
        every.car_time(node),
        watch.timer("republish", every, move || {
            match again.publish(msg.clone()) {
                Ok(()) => sent.published("system/algorithms"),
                Err(e) => log_warn!(&logger, "run_info: could not publish: {e}"),
            }
        }),
    )?;
    Ok(vec![Box::new(publisher), Box::new(timer), Box::new(watch)])
}

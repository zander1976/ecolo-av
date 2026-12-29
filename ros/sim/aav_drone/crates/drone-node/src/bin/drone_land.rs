//! drone_land: lands the virtual drone on the marker `drone_eyes` sees (drone-core's
//! landing: over it, down only while it is in view, up again if it is lost).
//!
//! Under the drone's own name (`/drone_1/...`), but for the command, on its own ROS domain.
//!
//! Subscribes  vehicle/sim/truth (nav_msgs/Odometry, map): where it is, from the simulator.
//!                 Each one is a beat: it runs on the simulator's clock
//!             sensors/camera/down/camera_info (sensor_msgs/CameraInfo): it stays where it is
//!                 until its camera sends (the cameras start slower than the simulator)
//!             perception/marker (geometry_msgs/PoseWithCovarianceStamped, map)
//! Publishes   /control/sim/cmd_vel (geometry_msgs/TwistStamped, base_link): the velocity
//!                 for the drone's autopilot. The drone hovers 0.2 s after the last one
//!             drivers/land/state (diagnostic_msgs/DiagnosticStatus), 5 a second: what it
//!                 is doing, in words; WARN once it gave up
//! Parameters  near_x, near_y (m, map: where the marker is, roughly; NaN, the default:
//!             right here), seek_height (8 m: where it looks from), ceiling (12 m: the
//!             highest it climbs to find it), turn (true: stand as the marker does)
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/drone_land/health (DiagnosticArray, 1 Hz).
//!
//! It refuses to start on the real car's domain. Nothing here can move the car: that takes
//! /control/<target>/actuator_cmd.

use std::sync::{Arc, Mutex, PoisonError};

use anyhow::{anyhow, Result};
use drone_core::landing::{Landing, Own, Seen, Settings, Stage};
use drone_node::{nanoseconds, number, pose_of, refuse_the_real_cars_domain, run};
use rclrs::*;
use ros_env::{
    diagnostic_msgs::msg::{DiagnosticStatus, KeyValue},
    geometry_msgs::msg::{PoseWithCovarianceStamped, TwistStamped},
    nav_msgs::msg::Odometry,
    sensor_msgs::msg::CameraInfo,
};
use sim_core::math::Vec3;
use watch_rclrs::Watch;

/// s: a gap this long between two truths is a pause, not flying.
const PAUSE: f64 = 0.5;
/// m and m/s: this low and this slow, it stands.
const STANDS: (f64, f64) = (0.02, 0.05);
/// Every how many truths (50 Hz) it says what it does.
const SAY: u32 = 10;

struct Flight {
    /// Its camera has sent something.
    sees: bool,
    landing: Landing,
    before: Option<(i64, Vec3)>,
    velocity: Vec3,
    beats: u32,
    was: Stage,
}

fn main() -> Result<()> {
    refuse_the_real_cars_domain()?;
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("drone_land")?;
    let watch = Watch::new(&node)?;
    let d = Settings::default();
    let near = [
        number(&node, "near_x", f64::NAN)?,
        number(&node, "near_y", f64::NAN)?,
    ];
    let heights = [
        number(&node, "seek_height", d.seek_height)?,
        number(&node, "ceiling", d.ceiling)?,
    ];
    let turn = node.declare_parameter("turn").default(d.turn).read_only()?;
    let settings = Settings {
        seek_height: heights[0].get(),
        ceiling: heights[1].get(),
        turn: turn.get(),
        ..d
    };
    if !(settings.seek_height > settings.touch && settings.ceiling >= settings.seek_height) {
        return Err(anyhow!(
            "seek_height over {} m, and ceiling no lower",
            settings.touch
        ));
    }
    let rough = Vec3::new(near[0].get(), near[1].get(), 0.0);
    let rough = (rough.x.is_finite() && rough.y.is_finite()).then_some(rough);

    let flight = Arc::new(Mutex::new(Flight {
        sees: false,
        landing: Landing::new(settings, rough),
        before: None,
        velocity: Vec3::ZERO,
        beats: 0,
        was: Stage::Seek,
    }));
    let f = Arc::clone(&flight);
    let _camera = node.create_subscription(
        "sensors/camera/down/camera_info",
        watch.sub("sensors/camera/down/camera_info", move |_: CameraInfo| {
            f.lock().unwrap_or_else(PoisonError::into_inner).sees = true;
        }),
    )?;
    let f = Arc::clone(&flight);
    let _marker = node.create_subscription(
        "perception/marker",
        watch.sub("perception/marker", move |m: PoseWithCovarianceStamped| {
            let (p, q) = (&m.pose.pose.position, &m.pose.pose.orientation);
            f.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .landing
                .see(&Seen {
                    from_drone: Vec3::ZERO,
                    yaw: 2.0 * q.z.atan2(q.w),
                    taken_at: Vec3::new(p.x, p.y, p.z),
                });
        }),
    )?;
    let fly: Publisher<TwistStamped> = node.create_publisher("/control/sim/cmd_vel")?;
    let says: Publisher<DiagnosticStatus> = node.create_publisher("drivers/land/state")?;
    let logger = node.logger().clone();
    let _truth = node.create_subscription(
        "vehicle/sim/truth",
        watch.sub("vehicle/sim/truth", move |m: Odometry| {
            let mut f = flight.lock().unwrap_or_else(PoisonError::into_inner);
            let (at, pose) = (nanoseconds(&m.header.stamp), pose_of(&m));
            let before = f.before.replace((at, pose.position));
            let Some((then, place)) = before else {
                return;
            };
            let dt = (at - then) as f64 * 1e-9;
            if !(f.sees && dt > 0.0 && dt < PAUSE) {
                return;
            }
            // Half of each new difference: the truth is exact, but only every 20 ms.
            f.velocity = f.velocity * 0.5 + (pose.position - place) * (0.5 / dt);
            let own = Own {
                position: pose.position,
                velocity: f.velocity,
                yaw: pose.rotation.rpy().2,
                landed: pose.position.z < STANDS.0 && f.velocity.length() < STANDS.1,
            };
            let want = f.landing.fly(&own, dt);
            let stage = f.landing.stage();
            let mut twist = TwistStamped {
                header: m.header.clone(),
                ..Default::default()
            };
            twist.header.frame_id = "base_link".into();
            let v = &mut twist.twist.linear;
            (v.x, v.y, v.z) = (want.velocity.x, want.velocity.y, want.velocity.z);
            twist.twist.angular.z = want.yaw_rate;
            let _ = fly.publish(twist);
            if stage != f.was {
                log_info!(&logger, "{} at {:.1} m", stage.words(), pose.position.z);
            }
            f.beats += 1;
            if stage != f.was || f.beats >= SAY {
                f.beats = 0;
                let aside = f
                    .landing
                    .aside(&own)
                    .map_or_else(|| "none".into(), |a| format!("{a:.3}"));
                let value = |key: &str, value: String| KeyValue {
                    key: key.into(),
                    value,
                };
                let _ = says.publish(DiagnosticStatus {
                    level: if stage == Stage::GaveUp {
                        DiagnosticStatus::WARN
                    } else {
                        DiagnosticStatus::OK
                    },
                    name: "drone_land".into(),
                    message: stage.words().into(),
                    hardware_id: String::new(),
                    values: vec![
                        value("stage", format!("{stage:?}")),
                        value("over", stage.is_over().to_string()),
                        value("height", format!("{:.2}", pose.position.z)),
                        value("aside", aside),
                    ],
                });
            }
            f.was = stage;
        }),
    )?;
    log_info!(
        node.logger(),
        "drone_land: looking from {} m, {}",
        settings.seek_height,
        rough.map_or_else(
            || "right here".into(),
            |r| format!("round x {:.1} y {:.1}", r.x, r.y)
        )
    );
    let _keep = (near, heights, turn);
    run(executor)
}

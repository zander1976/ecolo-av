//! level_body: the body's tilt from the IMU, taken out of the lidar's picture
//! (`docs/designs/2026-12-18_level-body.md`). The maths is the `level-core` crate, with no
//! ROS. Only with `level_body:=true` (off by default).
//!
//! Subscribes  /sensors/imu/data             sensor_msgs/Imu, best effort: the IMU, in
//!                                           imu_link (each new value; repeats skipped)
//!             /vehicle/odom                 nav_msgs/Odometry: the wheels' speed, the push
//!                                           taken out of the accelerometer
//!             /localization/odom/local      nav_msgs/Odometry: the yaw rate and the yaw (the
//!                                           EKF's, not the raw gyro); its speed only while
//!                                           the wheels are silent (it runs ahead of them
//!                                           when the car is told to stop: its control term)
//! Publishes   /tf                           tf2_msgs/TFMessage: base_link -> body (the
//!                                           body's sway about its pivots) and body ->
//!                                           body_lidar (the lidar's mast), each new IMU value
//!                                           (about 50 Hz), stamped with the IMU's stamp
//!                                           less its lag; stale, eased to level and
//!                                           stamped now, 50 Hz
//!             /localization/level_body/status  diagnostic_msgs/DiagnosticStatus, 5 Hz:
//!                                           OK; WARN for a self-check's warning or a stale
//!                                           input (the watchdog shows it, never stops)
//! Parameters  vehicle_yaml (''), imu_model (''): aav_description's vehicle.yaml and
//!             config/sensors/imu_yahboom.yaml, found on AMENT_PREFIX_PATH when empty;
//!             model_checks (true): the self-check against the IMU's model file too (off
//!             in the simulator, whose IMU is another); imu_lag (-1: vehicle.yaml's);
//!             odom_lag (-1: level-core's 0.08 s, the EKF's speed behind its stamp);
//!             wheels_lag (-1: level-core's 0 s, the wheels' speed behind its stamp)
//!
//! Serves nothing; calls nothing. Stops cleanly on SIGINT, SIGTERM or SIGHUP.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/level_body/health (DiagnosticArray, 1 Hz).

use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use car_timer::CarTime;
use level_core::body::{ImuSample, LevelBody, OdomSample, WheelSample};
use level_core::frame::{quaternion, Frame, Rigid};
use level_core::settings::Settings;
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::geometry_msgs::msg::{Quaternion, Transform, TransformStamped, Vector3};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::Imu;
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("level_body")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn seconds(t: &Time) -> f64 {
    f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
}

fn time(s: f64) -> Time {
    let sec = s.floor();
    Time {
        sec: sec as i32,
        nanosec: ((s - sec) * 1e9).round().min(999_999_999.0) as u32,
    }
}

/// aav_description's file `rel`, found on AMENT_PREFIX_PATH (as ament_index does).
fn installed(rel: &str) -> Option<PathBuf> {
    std::env::var("AMENT_PREFIX_PATH")
        .ok()?
        .split(':')
        .map(|prefix| {
            PathBuf::from(prefix)
                .join("share/aav_description")
                .join(rel)
        })
        .find(|p| p.is_file())
}

fn path_param(
    node: &Node,
    keep: &mut Vec<Box<dyn std::any::Any>>,
    name: &str,
    rel: &str,
) -> Result<String> {
    let p = node
        .declare_parameter::<ParameterValue>(name)
        .default(ParameterValue::String("".into()))
        .read_only()?;
    let value = match p.get() {
        ParameterValue::String(s) => s.to_string(),
        other => bail!("{name}:={other:?}: not a path"),
    };
    keep.push(Box::new(p));
    if !value.is_empty() {
        return Ok(value);
    }
    installed(rel)
        .map(|p| p.display().to_string())
        .with_context(|| format!("{name} is empty and aav_description's {rel} isn't installed"))
}

struct Level {
    body: LevelBody,
    tf: Publisher<TFMessage>,
    logger: Logger,
}

fn lock(l: &Mutex<Level>) -> MutexGuard<'_, Level> {
    l.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

impl Level {
    fn publish(&self, frame: &Frame) {
        let s = self.body.settings();
        let lidar = s.lidar.xyz;
        let length = s
            .springs
            .mounts
            .iter()
            .find(|m| m.link == "lidar_link")
            .map(|m| m.length);
        let stamp = time(frame.stamp);
        let one = |parent: &str, child: &str, t: Rigid| {
            let [x, y, z, w] = quaternion(&t.rotation);
            TransformStamped {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: parent.into(),
                },
                child_frame_id: child.into(),
                transform: Transform {
                    translation: Vector3 {
                        x: t.translation[0],
                        y: t.translation[1],
                        z: t.translation[2],
                    },
                    rotation: Quaternion { x, y, z, w },
                },
            }
        };
        let msg = TFMessage {
            transforms: vec![
                one(
                    "base_link",
                    "body",
                    frame.body_transform(&s.springs.pivots()),
                ),
                one("body", "body_lidar", frame.mast_transform(lidar, length)),
            ],
        };
        if let Err(e) = self.tf.publish(msg) {
            log_warn!(self.logger.throttle(Duration::from_secs(2)), "/tf: {e}");
        }
    }
}

fn start(node: &Node) -> Result<Vec<Box<dyn std::any::Any>>> {
    let mut keep: Vec<Box<dyn std::any::Any>> = Vec::new();
    let vehicle = path_param(node, &mut keep, "vehicle_yaml", "config/vehicle.yaml")?;
    let imu_model = path_param(
        node,
        &mut keep,
        "imu_model",
        "config/sensors/imu_yahboom.yaml",
    )?;
    let checks = node
        .declare_parameter::<bool>("model_checks")
        .default(true)
        .read_only()?;
    let lag = node
        .declare_parameter::<f64>("imu_lag")
        .default(-1.0)
        .read_only()?;
    let odom_lag = node
        .declare_parameter::<f64>("odom_lag")
        .default(-1.0)
        .read_only()?;
    let wheels_lag = node
        .declare_parameter::<f64>("wheels_lag")
        .default(-1.0)
        .read_only()?;
    let mut settings = Settings::from_files(&vehicle, &imu_model)?;
    if lag.get() >= 0.0 {
        settings.springs.imu_lag = lag.get();
    }
    if odom_lag.get() >= 0.0 {
        settings.odom_lag = odom_lag.get();
    }
    if wheels_lag.get() >= 0.0 {
        settings.wheels_lag = wheels_lag.get();
    }
    log_info!(
        node.logger(),
        "level_body: the IMU at {:?}, its lag {:.3} s, the wheels' {:.3} s (the odometry's {:.3} s); pivots {:?}; the lidar's mast on body_lidar; \
         self-check against the model: {}",
        settings.imu.xyz,
        settings.springs.imu_lag,
        settings.wheels_lag,
        settings.odom_lag,
        settings.springs.pivots(),
        checks.get()
    );
    let me = Arc::new(Mutex::new(Level {
        body: LevelBody::new(settings, checks.get()),
        tf: node.create_publisher("/tf".keep_last(100).reliable())?,
        logger: node.logger().clone(),
    }));
    keep.push(Box::new(checks));
    keep.push(Box::new(lag));
    keep.push(Box::new(odom_lag));
    keep.push(Box::new(wheels_lag));
    let status: Publisher<DiagnosticStatus> =
        node.create_publisher("/localization/level_body/status".keep_last(10).reliable())?;
    let watch = Watch::new(node)?;

    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/vehicle/odom".keep_last(10),
        move |msg: Odometry| {
            lock(&m).body.on_wheels(WheelSample {
                stamp: seconds(&msg.header.stamp),
                speed: msg.twist.twist.linear.x,
            });
        },
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/localization/odom/local".keep_last(10),
        watch.sub("/localization/odom/local", move |msg: Odometry| {
            let q = &msg.pose.pose.orientation;
            let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            lock(&m).body.on_odom(OdomSample {
                stamp: seconds(&msg.header.stamp),
                speed: msg.twist.twist.linear.x,
                yaw_rate: msg.twist.twist.angular.z,
                yaw,
            });
        }),
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/sensors/imu/data".keep_last(50).best_effort(),
        watch.sub("/sensors/imu/data", move |msg: Imu| {
            let mut l = lock(&m);
            let stamp = seconds(&msg.header.stamp);
            let newest = l.body.newest_frame().map(|f| f.stamp);
            let (g, a) = (&msg.angular_velocity, &msg.linear_acceleration);
            if let Some(v) = l.body.on_imu(ImuSample {
                stamp,
                gyro: [g.x, g.y, g.z],
                accel: [a.x, a.y, a.z],
            }) {
                if !v.warnings.is_empty() {
                    log_warn!(&l.logger, "the IMU's self-check: {:?}", v.warnings);
                }
            }
            // A new value: its frames, now.
            if let Some(f) = l.body.newest_frame().filter(|f| Some(f.stamp) != newest) {
                l.publish(&f);
            }
        }),
    )?));

    // Stale or waiting: the frames still come, eased to level, stamped now.
    let m = Arc::clone(&me);
    let clock = node.get_clock();
    keep.push(Box::new(node.create_timer_repeating(
        Duration::from_millis(20).car_time(node),
        watch.timer("frames", Duration::from_millis(20), move || {
            let l = lock(&m);
            let now = clock.now().nsec as f64 * 1e-9;
            let (frame, state) = l.body.frame(now);
            if state != level_core::body::State::Level {
                l.publish(&frame);
            }
        }),
    )?));
    let m = Arc::clone(&me);
    let clock = node.get_clock();
    keep.push(Box::new(node.create_timer_repeating(
        Duration::from_millis(200).car_time(node),
        watch.timer("status", Duration::from_millis(200), move || {
            let l = lock(&m);
            let now = clock.now().nsec as f64 * 1e-9;
            let (level, message, values) = l.body.status_values(now);
            let msg = DiagnosticStatus {
                level: if level == 0 {
                    DiagnosticStatus::OK
                } else {
                    DiagnosticStatus::WARN
                },
                name: "level_body".into(),
                message,
                hardware_id: String::new(),
                values: values
                    .into_iter()
                    .map(|(key, value)| KeyValue { key, value })
                    .collect(),
            };
            if let Err(e) = status.publish(msg) {
                log_warn!(l.logger.throttle(Duration::from_secs(2)), "status: {e}");
            }
        }),
    )?));
    keep.push(Box::new(me));
    keep.push(Box::new(watch));
    Ok(keep)
}

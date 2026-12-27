//! gps_guard: navsat_transform's GPS positions on to the global EKF, its placeholders
//! held back (gps-guard-core: navsat puts out the map's origin when it can't find the car
//! in TF, and the EKF, still unsure at start, took it whole).
//!
//! Subscribes  localization/navsat/odom   nav_msgs/Odometry: navsat_transform's position
//!                                        of base_link for each fix, map frame
//! Publishes   localization/gps/odom      nav_msgs/Odometry: the same messages, unchanged,
//!                                        but for navsat's placeholder (the identity),
//!                                        which is dropped and logged: for the checks
//!                                        (the geofence, pose_check)
//!             localization/gps/odom_ekf  nav_msgs/Odometry: the same again for ekf_global,
//!                                        each pose's covariance times cov_scale squared
//!
//! Parameters  cov_scale (1.0: the covariance as navsat says, bit for bit; 3: the EKF
//!             trusts the GPS 3 times less in sigma, the launch files' default since
//!             26 Dec; at least 1, read once; `gps_cov_scale:=`); watch,
//!             trace, trace_dir: aav_watch's (all off by default; with watch:=true it also
//!             publishes system/gps_guard/health, 1 Hz)
//!
//! Every topic reliable, depth 10, as navsat_transform's and the EKF's.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Result;
use gps_guard_core::{check, CovScale, Verdict};
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("gps_guard")?;
    let scale_param = node
        .declare_parameter::<f64>("cov_scale")
        .default(1.0)
        .read_only()?;
    let scale = CovScale::new(scale_param.get())?;
    let out: Publisher<Odometry> = node.create_publisher("localization/gps/odom")?;
    let to_ekf: Publisher<Odometry> = node.create_publisher("localization/gps/odom_ekf")?;
    let logger = node.logger().clone();
    let held = Arc::new(Mutex::new(0_u64));
    let watch = Watch::new(&node)?;
    let sent = watch.clone();
    let _sub = node.create_subscription(
        "localization/navsat/odom",
        watch.sub("localization/navsat/odom", move |mut msg: Odometry| {
            let p = &msg.pose.pose.position;
            let q = &msg.pose.pose.orientation;
            match check((p.x, p.y), (q.x, q.y, q.z, q.w)) {
                Verdict::Pass => {
                    let tell = |topic: &str, result: Result<(), RclrsError>| match result {
                        Ok(()) => sent.published(topic),
                        Err(e) => {
                            log_warn!(logger.throttle(Duration::from_secs(2)), "{topic}: {e}");
                        }
                    };
                    tell("localization/gps/odom", out.publish(&msg));
                    scale.apply(&mut msg.pose.covariance);
                    tell("localization/gps/odom_ekf", to_ekf.publish(msg));
                }
                Verdict::Placeholder => {
                    let mut n = held
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner);
                    *n += 1;
                    log_warn!(
                        logger.throttle(Duration::from_secs(5)),
                        "held back navsat_transform's placeholder (the map's origin: it had no \
                     map -> base_link yet), {} so far",
                        *n
                    );
                }
            }
        }),
    )?;
    log_info!(
        node.logger(),
        "gps_guard: localization/navsat/odom -> localization/gps/odom, navsat's placeholders \
         held back; for the EKF (odom_ekf) covariance x {}^2",
        scale.get()
    );
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

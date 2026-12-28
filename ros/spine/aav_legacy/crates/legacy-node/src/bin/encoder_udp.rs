//! encoder_udp: the 2025-26 wheel encoder (Pico 2 + W5500) as /vehicle/odom, in Rust. The
//! Python node's port (`aav_legacy_py`'s `encoder_udp.py`, tag `save/legacy-py-2026-12-17`),
//! with its node name, parameters, topic, QoS and covariances.
//!
//! Receives    UDP packets on `port`: big-endian i32 spoke counts (legacy-bridge `encoder`)
//! Publishes   vehicle/odom  nav_msgs/Odometry, forward speed only, frame odom, child
//!                           base_link, 10 Hz (reliable, depth 10)
//! Parameters  port (10111), bind_address (0.0.0.0), wheel_diameter (0.30 m),
//!             counts_per_rev (8), window_s (0.5), timeout_s (0.3), speed_variance (0.05)
//!
//! At 8 counts a turn one count is about 0.12 m, so the speed is averaged over `window_s`.
//! The yaw rate is left unmeasured (a huge covariance): ekf_local takes it from the IMU.
//! When packets stop for `timeout_s`, nothing is published rather than 0 m/s, so the EKF
//! doesn't think the car is parked. Standing still, the twist is nearly certain (TODO 191).
//! The Pico sends only to the Motor Pi (192.168.1.193): run it there.

use std::{
    io::ErrorKind,
    net::UdpSocket,
    sync::{Arc, Mutex},
    time::Duration,
};

use anyhow::{Context as _, Result};
use car_timer::CarTime;
use legacy_bridge::encoder::{pose_covariance, twist_covariance};
use legacy_bridge::{encoder_counts, metres_per_count, EncoderSpeed};
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;

/// Seconds on the node's clock (sim time when use_sim_time).
fn seconds(node: &Node) -> f64 {
    node.get_clock().now().nsec as f64 * 1e-9
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("encoder_udp")?;

    fn param<T: ParameterVariant + 'static>(
        node: &Node,
        name: &str,
        default: T,
    ) -> Result<ReadOnlyParameter<T>> {
        Ok(node.declare_parameter(name).default(default).read_only()?)
    }
    let port = param(&node, "port", 10_111)?;
    let bind = param::<Arc<str>>(&node, "bind_address", "0.0.0.0".into())?;
    let diameter = param(&node, "wheel_diameter", 0.30)?; // TODO: measure
    let cpr = param(&node, "counts_per_rev", 8)?;
    let window = param(&node, "window_s", 0.5)?;
    let timeout = param(&node, "timeout_s", 0.3)?;
    let speed_variance = param(&node, "speed_variance", 0.05)?.get();

    let counts_per_rev = u32::try_from(cpr.get())
        .ok()
        .filter(|&c| c > 0)
        .with_context(|| format!("counts_per_rev {} must be above 0", cpr.get()))?;
    let mpc = metres_per_count(diameter.get(), counts_per_rev);
    let speed = Arc::new(Mutex::new(EncoderSpeed::new(
        mpc,
        window.get(),
        timeout.get(),
    )));
    let address = format!("{}:{}", bind.get(), port.get());
    let socket = UdpSocket::bind(&address).with_context(|| format!("binding udp {address}"))?;
    socket.set_nonblocking(true)?;
    let publisher: Publisher<Odometry> = node.create_publisher("vehicle/odom")?;
    log_info!(
        node.logger(),
        "listening on udp {address}, {mpc:.3} m per count"
    );

    // Every 20 ms: take every packet waiting.
    let _poll = {
        let (node, speed) = (Arc::clone(&node), Arc::clone(&speed));
        node.clone().create_timer_repeating(
            Duration::from_millis(20).car_time(&node),
            move || {
                let now = seconds(&node);
                let mut buf = [0u8; 64];
                loop {
                    let n = match socket.recv_from(&mut buf) {
                        Ok((n, _)) => n,
                        Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                        Err(e) => {
                            log_warn!(node.logger().throttle(Duration::from_secs(5)), "{e}");
                            break;
                        }
                    };
                    match encoder_counts(&buf[..n]) {
                        Ok(counts) => {
                            if let Ok(mut s) = speed.lock() {
                                s.add(now, counts);
                            }
                        }
                        Err(e) => {
                            log_warn!(node.logger().throttle(Duration::from_secs(5)), "{e}")
                        }
                    }
                }
            },
        )?
    };

    // Every 100 ms: the speed, if the packets are fresh.
    let _publish = {
        let node2 = Arc::clone(&node);
        node.create_timer_repeating(Duration::from_millis(100).car_time(&node), move || {
            let now = node2.get_clock().now();
            let t = now.nsec as f64 * 1e-9;
            let Some(v) = speed.lock().ok().and_then(|mut s| s.speed(t)) else {
                log_warn!(
                    node2.logger().throttle(Duration::from_secs(5)),
                    "no encoder packets: not publishing vehicle/odom"
                );
                return;
            };
            let mut odom = Odometry::default();
            odom.header.stamp = now.to_ros_msg().unwrap_or_default();
            odom.header.frame_id = "odom".into();
            odom.child_frame_id = "base_link".into();
            odom.twist.twist.linear.x = v;
            odom.twist.covariance = twist_covariance(v, speed_variance);
            odom.pose.covariance = pose_covariance();
            if let Err(e) = publisher.publish(odom) {
                log_error!(node2.logger(), "{e}");
            }
        })?
    };

    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

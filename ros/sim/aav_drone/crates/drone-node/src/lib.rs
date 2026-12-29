//! What the drone's two nodes share: the real car's domain refused, ROS's messages as plain
//! poses, and where the drone was when a picture was taken.

use std::{collections::VecDeque, sync::Arc};

use anyhow::{anyhow, Result};
use rclrs::*;
use ros_env::{builtin_interfaces::msg::Time, nav_msgs::msg::Odometry};
use sim_core::math::{Pose, Rot3, Vec3};

/// `Err` on the real car's domain: a virtual drone has nothing to do there.
///
/// # Errors
///
/// `ROS_DOMAIN_ID` is the real car's.
pub fn refuse_the_real_cars_domain() -> Result<()> {
    let own = std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|d| d.trim().parse().ok())
        .unwrap_or(0);
    if world_core::cars::Kind::of_domain(own) == Some(world_core::cars::Kind::Real) {
        return Err(anyhow!(
            "domain {own} is the real car's: this is a virtual drone's node"
        ));
    }
    Ok(())
}

/// A stamp in nanoseconds.
#[must_use]
pub fn nanoseconds(t: &Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

/// An odometry's pose.
#[must_use]
pub fn pose_of(m: &Odometry) -> Pose {
    let (p, q) = (&m.pose.pose.position, &m.pose.pose.orientation);
    let (x, y, z, w) = (q.x, q.y, q.z, q.w);
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    Pose::new(Vec3::new(p.x, p.y, p.z), Rot3::from_rpy(roll, pitch, yaw))
}

/// ns: how long poses are kept, and how far from a picture's moment one may be.
const KEPT: i64 = 1_000_000_000;
const NEAR: i64 = 25_000_000;

/// The drone's last second of poses.
#[derive(Debug, Default)]
pub struct Poses(VecDeque<(i64, Pose)>);

impl Poses {
    /// Where it was at `at`.
    pub fn push(&mut self, at: i64, pose: Pose) {
        // The simulator's clock began again: what was kept is another run's.
        if self.0.back().is_some_and(|(last, _)| *last > at) {
            self.0.clear();
        }
        self.0.push_back((at, pose));
        while self.0.front().is_some_and(|(t, _)| at - t > KEPT) {
            self.0.pop_front();
        }
    }

    /// Where it was nearest to `at`; `None` if that isn't within 25 ms.
    #[must_use]
    pub fn at(&self, at: i64) -> Option<Pose> {
        self.0
            .iter()
            .min_by_key(|(t, _)| (t - at).abs())
            .filter(|(t, _)| (t - at).abs() <= NEAR)
            .map(|(_, p)| *p)
    }
}

/// A number parameter, kept by its handle (dropped, `ros2 param` no longer sees it).
///
/// # Errors
///
/// rclrs refused it.
pub fn number(node: &Node, name: &str, default: f64) -> Result<ReadOnlyParameter<f64>> {
    Ok(node.declare_parameter(name).default(default).read_only()?)
}

/// Spins until Ctrl-C.
///
/// # Errors
///
/// rclrs's own.
pub fn run(mut executor: Executor) -> Result<()> {
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_remembers_where_it_was_a_moment_ago_and_no_further() {
        let mut poses = Poses::default();
        for k in 0..100 {
            let at = Vec3::new(f64::from(k), 0.0, 3.0);
            poses.push(i64::from(k) * 20_000_000, Pose::new(at, Rot3::IDENTITY));
        }
        let x = |at| poses.at(at).map(|p| p.position.x);
        assert_eq!(x(1_980_000_000), Some(99.0));
        assert_eq!(x(1_509_000_000), Some(75.0));
        assert_eq!(x(100_000_000), None, "over a second ago");
        assert_eq!(x(2_100_000_000), None, "not yet");
        // The clock starts again.
        poses.push(0, Pose::IDENTITY);
        assert_eq!(poses.at(1_980_000_000), None);
    }
}

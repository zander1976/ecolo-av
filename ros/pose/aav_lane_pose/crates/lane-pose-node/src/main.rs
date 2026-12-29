//! lane_pose, in Rust: the lane finder as a pose sensor, for the global EKF. The same node
//! as aav_lane_pose_py's lane_pose.py, topic for topic.
//!
//! Subscribes  /perception/lane/geometry   aav_lane_geometry/LaneGeometry: the painted
//!                                         lines in base_link, one per camera picture
//!                                         (lane_finder)
//!             /tf, /tf_static             where the filter has base_link in the map at
//!                                         the picture's time (else the newest)
//! Publishes   /localization/lane/pose     geometry_msgs/PoseWithCovarianceStamped, map
//!                                         frame, the picture's stamp: the car's place
//!                                         across its lane (sure), along it the filter's
//!                                         own (50 m unsure)
//! Parameters  lane_map (a lanes.yaml), or lanemap (a tiles folder whose lane layer it
//!             reads instead, loaded whole and validated; one of the two needed), and
//!             every field of lane_fix::Settings by the same name: the gates and the
//!             covariance.
//!
//! Every 10 s (the node's clock) it logs how many pictures each gate refused.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/lane_pose/health (DiagnosticArray, 1 Hz).

use std::any::Any;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use behaviour_core::ego_core::frames::Transform;
use behaviour_core::tf::Buffer;
use car_timer::CarTime;
use lane_fix::{lanes, seen_from, LanePose, Line, Pose, Settings};
use rclrs::*;
use ros_env::aav_lane_geometry::msg::LaneGeometry;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::geometry_msgs::msg::PoseWithCovarianceStamped;
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use watch_rclrs::Watch;

/// s between the logs of the gates' counts.
const REPORT: f64 = 10.0;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("lane_pose")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

struct LanePoseNode {
    gates: LanePose,
    tf: Buffer,
    out: Publisher<PoseWithCovarianceStamped>,
    logger: Logger,
}

fn ns(t: &Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

/// The line, if the finder detected it.
fn line(detected: bool, a: f32, b: f32, c: f32) -> Option<Line> {
    detected.then(|| Line {
        a: f64::from(a),
        b: f64::from(b),
        c: f64::from(c),
    })
}

impl LanePoseNode {
    fn on_tf(&mut self, msg: &TFMessage, fixed: bool) {
        for t in &msg.transforms {
            let r = &t.transform;
            self.tf.set(
                &t.header.frame_id,
                &t.child_frame_id,
                ns(&t.header.stamp),
                Transform {
                    translation: [r.translation.x, r.translation.y, r.translation.z],
                    rotation: [r.rotation.x, r.rotation.y, r.rotation.z, r.rotation.w],
                },
                fixed,
            );
        }
    }

    /// The filter's base_link in the map at `stamp`, else the newest; `None` without TF.
    fn pose_at(&self, stamp: &Time) -> Option<Pose> {
        let t = self
            .tf
            .lookup("map", "base_link", Some(ns(stamp)))
            .or_else(|_| self.tf.lookup("map", "base_link", None))
            .ok()?;
        Some(Pose {
            x: t.translation[0],
            y: t.translation[1],
            yaw: t.yaw(),
        })
    }

    fn on_lane(&mut self, msg: &LaneGeometry) {
        let Some(pose) = self.pose_at(&msg.header.stamp) else {
            return;
        };
        let left = line(
            msg.left_lane_detected,
            msg.left_poly_a,
            msg.left_poly_b,
            msg.left_poly_c,
        );
        let right = line(
            msg.right_lane_detected,
            msg.right_poly_a,
            msg.right_poly_b,
            msg.right_poly_c,
        );
        let seen = seen_from(
            left.as_ref(),
            right.as_ref(),
            f64::from(msg.lane_width_m),
            f64::from(msg.left_confidence),
            f64::from(msg.right_confidence),
        );
        let stamp = &msg.header.stamp;
        let t = f64::from(stamp.sec) + 1e-9 * f64::from(stamp.nanosec);
        let Ok(fix) = self.gates.update(t, pose, seen.as_ref()) else {
            return;
        };
        let mut out = PoseWithCovarianceStamped {
            header: Header {
                stamp: stamp.clone(),
                frame_id: "map".to_string(),
            },
            ..PoseWithCovarianceStamped::default()
        };
        let p = &mut out.pose.pose;
        p.position.x = fix.x;
        p.position.y = fix.y;
        p.orientation.z = (fix.yaw / 2.0).sin();
        p.orientation.w = (fix.yaw / 2.0).cos();
        out.pose.covariance = fix.covariance;
        if let Err(e) = self.out.publish(out) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(2)),
                "/localization/lane/pose: {e}"
            );
        }
    }

    fn report(&mut self) {
        log_info!(&self.logger, "pictures in 10 s: {}", self.gates.summary());
    }
}

fn lock(h: &Mutex<LanePoseNode>) -> MutexGuard<'_, LanePoseNode> {
    h.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn number(node: &Node, keep: &mut Vec<Box<dyn Any>>, name: &str, default: f64) -> Result<f64> {
    let p = node
        .declare_parameter::<ParameterValue>(name)
        .default(ParameterValue::Double(default))
        .read_only()
        .with_context(|| format!("parameter {name}"))?;
    let value = match p.get() {
        ParameterValue::Double(v) => v,
        ParameterValue::Integer(v) => v as f64,
        other => bail!("{name}:={other:?}: not a number"),
    };
    keep.push(Box::new(p));
    Ok(value)
}

fn settings(node: &Node, keep: &mut Vec<Box<dyn Any>>) -> Result<Settings> {
    let d = Settings::default();
    let mut n = |name: &str, v: f64| number(node, keep, name, v);
    let s = Settings {
        min_confidence: n("min_confidence", d.min_confidence)?,
        max_heading: n("max_heading", d.max_heading)?,
        max_heading_gap: n("max_heading_gap", d.max_heading_gap)?,
        max_bend_gap: n("max_bend_gap", d.max_bend_gap)?,
        width_tolerance: n("width_tolerance", d.width_tolerance)?,
        max_jump: n("max_jump", d.max_jump)?,
        jump_window: n("jump_window", d.jump_window)?,
        max_innovation: n("max_innovation", d.max_innovation)?,
        behind: n("behind", d.behind)?,
        ahead: n("ahead", d.ahead)?,
        step: n("step", d.step)?,
        sigma_both: n("sigma_both", d.sigma_both)?,
        sigma_one: n("sigma_one", d.sigma_one)?,
        sigma_along: n("sigma_along", d.sigma_along)?,
        sigma_yaw: n("sigma_yaw", d.sigma_yaw)?,
    };
    Ok(s.checked()?)
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut keep: Vec<Box<dyn Any>> = Vec::new();
    let p = node
        .declare_parameter::<ParameterValue>("lane_map")
        .default(ParameterValue::String("".into()))
        .read_only()?;
    let path = match p.get() {
        ParameterValue::String(s) => s.to_string(),
        other => bail!("lane_map:={other:?}: not a path"),
    };
    keep.push(Box::new(p));
    // Or a tiles folder whose lane layer it reads instead (the lane layer plan, step 6).
    let p = node
        .declare_parameter::<ParameterValue>("lanemap")
        .default(ParameterValue::String("".into()))
        .read_only()?;
    let lanemap = match p.get() {
        ParameterValue::String(s) => s.to_string(),
        other => bail!("lanemap:={other:?}: not a path"),
    };
    keep.push(Box::new(p));
    if path.is_empty() && lanemap.is_empty() {
        bail!("lane_pose needs lane_map:= (a lanes.yaml) or lanemap:= (a tiles folder)");
    }
    let settings = settings(node, &mut keep)?;
    let (map, from) = if lanemap.is_empty() {
        (lanes::load(&path).with_context(|| path.clone())?, path)
    } else {
        let (map, _, _) = lanes::load_lanemap(&lanemap).with_context(|| lanemap.clone())?;
        (map, lanemap)
    };
    log_info!(node.logger(), "lane_pose: {} from {from}", map.describe());
    keep.push(Box::new(map_loaded::say(
        node,
        map_loaded::Kind::Lanes,
        &from,
        &map.describe(),
    )?));
    let me = Arc::new(Mutex::new(LanePoseNode {
        gates: LanePose::new(map, settings),
        tf: Buffer::new(),
        out: node.create_publisher("/localization/lane/pose")?,
        logger: node.logger().clone(),
    }));
    let watch = Watch::new(node)?;
    // As tf2's listener: /tf keep last 100; /tf_static latched.
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/tf".keep_last(100).reliable(),
        watch.sub("/tf", move |msg: TFMessage| lock(&m).on_tf(&msg, false)),
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/tf_static".keep_last(100).reliable().transient_local(),
        watch.sub("/tf_static", move |msg: TFMessage| {
            lock(&m).on_tf(&msg, true)
        }),
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/perception/lane/geometry".keep_last(10),
        watch.sub("/perception/lane/geometry", move |msg: LaneGeometry| {
            lock(&m).on_lane(&msg)
        }),
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_timer_repeating(
        Duration::from_secs_f64(REPORT).car_time(node),
        watch.timer("report", Duration::from_secs_f64(REPORT), move || {
            lock(&m).report()
        }),
    )?));
    keep.push(Box::new(me));
    keep.push(Box::new(watch));
    Ok(keep)
}

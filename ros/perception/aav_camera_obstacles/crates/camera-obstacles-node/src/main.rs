//! camera_obstacles, in Rust: the detectors' boxes as points on the road, for the local
//! costmap. The Python node's port (aav_detector_py's camera_obstacles.py, removed 17 Dec:
//! tag save/camera-stream-detector-py-2026-12-17): the same name, topics and parameters.
//!
//! Subscribes  /perception/detections        vision_msgs/Detection2DArray, from every
//!                                           detector; each message's header.frame_id
//!                                           names its camera
//!             camera_info_topics            sensor_msgs/CameraInfo, one topic per camera
//!                                           (default /sensors/camera/front_left/
//!                                           camera_info): each lens, kept by its frame
//!             /tf, /tf_static               base_link -> each camera's frame
//! Publishes   /perception/camera_obstacles  sensor_msgs/PointCloud2 in base_link: where
//!                                           each counted box's bottom edge meets the road,
//!                                           from every camera heard in the last max_age s
//!             /perception/camera_obstacles/rear  sensor_msgs/PointCloud2 in base_link: the
//!                                           rear camera's points alone, one cloud for each
//!                                           of its pictures, empty ones too: the stop
//!                                           zone's own source for behind the car
//!             /perception/camera_view       sensor_msgs/PointCloud2 in base_link: the far
//!                                           edge of what those cameras see, on the road.
//!                                           The costmap clears its camera layer out to it
//! Parameters  classes (ground-core's ROAD_USERS), min_score (0.5), max_range (12 m),
//!             step (0.1 m), view_range (12 m), max_age (1 s), base_frame (base_link),
//!             camera_info_topics, rear_frame (camera_rear_link)
//!
//! No serving, no calls. Every camera's newest points go out together, each time
//! (ground-core's Recent): so a person behind the car doesn't vanish with every front
//! picture. Only the listed classes count, and stop signs never do: they lock twist_mux
//! instead (stop_sign_watcher). The maths is ground-core: a pinhole camera over a flat
//! road. Off by default until the cameras are calibrated (Q22).
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/camera_obstacles/health (DiagnosticArray, 1 Hz).

use std::any::Any;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use ego_core::frames::{Transform, Tree};
use ground_core::{
    box_points, counts, normal_label, view_edge, xyz32, Lens, Mount, PixelBox, Point, Recent,
    NEVER, POINT_STEP, ROAD_USERS,
};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::sensor_msgs::msg::{CameraInfo, PointCloud2, PointField};
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::vision_msgs::msg::Detection2DArray;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("camera_obstacles")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// The node's parameters, declared read-only; their handles kept alive.
struct Params<'a> {
    node: &'a Node,
    keep: Vec<Box<dyn Any>>,
}

impl Params<'_> {
    fn value(&mut self, name: &str, default: ParameterValue) -> Result<ParameterValue> {
        let p = self
            .node
            .declare_parameter::<ParameterValue>(name)
            .default(default)
            .read_only()
            .with_context(|| format!("parameter {name}"))?;
        let value = p.get();
        self.keep.push(Box::new(p));
        Ok(value)
    }

    fn number(&mut self, name: &str, default: f64) -> Result<f64> {
        match self.value(name, ParameterValue::Double(default))? {
            ParameterValue::Double(v) => Ok(v),
            ParameterValue::Integer(v) => Ok(v as f64),
            other => bail!("{name}:={other:?}: not a number"),
        }
    }

    fn text(&mut self, name: &str, default: &str) -> Result<String> {
        match self.value(name, ParameterValue::String(default.into()))? {
            ParameterValue::String(v) => Ok(v.to_string()),
            other => bail!("{name}:={other:?}: not text"),
        }
    }

    fn words(&mut self, name: &str, default: &[&str]) -> Result<Vec<String>> {
        let list: Arc<[Arc<str>]> = default.iter().map(|s| Arc::from(*s)).collect();
        match self.value(name, ParameterValue::StringArray(list))? {
            ParameterValue::StringArray(v) => Ok(v.iter().map(|s| s.to_string()).collect()),
            ParameterValue::ByteArray(b) if b.is_empty() => Ok(Vec::new()),
            other => bail!("{name}:={other:?}: not a list of words"),
        }
    }
}

fn seconds(t: &Time) -> f64 {
    f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
}

fn lock(o: &Mutex<Obstacles>) -> MutexGuard<'_, Obstacles> {
    o.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

struct Obstacles {
    classes: Vec<String>,
    min_score: f64,
    max_range: f64,
    step: f64,
    view_range: f64,
    base: String,
    rear_frame: String,
    recent: Recent,
    /// frame_id -> its lens, from each camera's CameraInfo.
    lenses: HashMap<String, Lens>,
    tf: Tree,
    logger: Logger,
    obstacles: Publisher<PointCloud2>,
    rear: Publisher<PointCloud2>,
    view: Publisher<PointCloud2>,
}

impl Obstacles {
    fn on_camera_info(&mut self, msg: &CameraInfo) {
        match Lens::from_k(&msg.k, msg.width, msg.height) {
            Some(lens) => {
                self.lenses.insert(msg.header.frame_id.clone(), lens);
            }
            None => log_warn!(
                self.logger.throttle(Duration::from_secs(30)),
                "{}: its CameraInfo has no lens (K is 0): calibrate it",
                msg.header.frame_id
            ),
        }
    }

    fn on_tf(&mut self, msg: &TFMessage) {
        for t in &msg.transforms {
            let r = &t.transform;
            self.tf.set(
                &t.header.frame_id,
                &t.child_frame_id,
                Transform {
                    translation: [r.translation.x, r.translation.y, r.translation.z],
                    rotation: [r.rotation.x, r.rotation.y, r.rotation.z, r.rotation.w],
                },
            );
        }
    }

    fn on_detections(&mut self, msg: &Detection2DArray) -> Result<(), RclrsError> {
        let frame = &msg.header.frame_id;
        let Some(lens) = self.lenses.get(frame).copied() else {
            log_warn!(
                self.logger.throttle(Duration::from_secs(10)),
                "no CameraInfo yet for camera '{frame}': add its topic to camera_info_topics"
            );
            return Ok(());
        };
        let Some(t) = self.tf.lookup(&self.base, frame) else {
            log_warn!(
                self.logger.throttle(Duration::from_secs(10)),
                "no TF from {} to '{frame}'",
                self.base
            );
            return Ok(());
        };
        let mount = Mount::from_tf(t.translation, t.rotation, frame);
        let mut points: Vec<Point> = Vec::new();
        for d in &msg.detections {
            let Some(best) = d
                .results
                .iter()
                .map(|r| &r.hypothesis)
                .max_by(|a, b| a.score.total_cmp(&b.score))
            else {
                continue;
            };
            if best.score < self.min_score || !counts(&best.class_id, &self.classes) {
                continue;
            }
            let b = PixelBox {
                cx: d.bbox.center.position.x,
                cy: d.bbox.center.position.y,
                width: d.bbox.size_x,
                height: d.bbox.size_y,
            };
            points.extend(box_points(&lens, &mount, b, self.step, self.max_range));
        }
        // The picture's time, so the costmap places the points where the car was then.
        let now = seconds(&msg.header.stamp);
        let edge = view_edge(&lens, &mount, self.view_range, self.step);
        let header = Header {
            stamp: msg.header.stamp.clone(),
            frame_id: self.base.clone(),
        };
        // Its own cloud: in the shared one a dead rear camera looked like an empty road, as
        // the front ones kept its stamp fresh (the audit of 23 Dec, 9 pose 1).
        if *frame == self.rear_frame {
            self.rear.publish(cloud(&header, &points))?;
        }
        self.recent.update(frame, now, points, edge);
        self.obstacles
            .publish(cloud(&header, &self.recent.obstacles(now)))?;
        self.view.publish(cloud(&header, &self.recent.view(now)))
    }
}

/// Points on the road as an x, y, z float32 cloud, one row.
fn cloud(header: &Header, points: &[Point]) -> PointCloud2 {
    let width = u32::try_from(points.len()).unwrap_or(u32::MAX);
    let field = |name: &str, offset| PointField {
        name: name.into(),
        offset,
        datatype: PointField::FLOAT32,
        count: 1,
    };
    PointCloud2 {
        header: header.clone(),
        height: 1,
        width,
        fields: vec![field("x", 0), field("y", 4), field("z", 8)],
        is_bigendian: false,
        point_step: POINT_STEP,
        row_step: POINT_STEP.saturating_mul(width),
        data: xyz32(points),
        is_dense: true,
    }
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut p = Params {
        node,
        keep: Vec::new(),
    };
    let classes = p.words("classes", &ROAD_USERS)?;
    let min_score = p.number("min_score", 0.5)?;
    let max_range = p.number("max_range", 12.0)?;
    let step = p.number("step", 0.1)?;
    let view_range = p.number("view_range", 12.0)?;
    let base = p.text("base_frame", "base_link")?;
    let rear_frame = p.text("rear_frame", "camera_rear_link")?;
    let max_age = p.number("max_age", 1.0)?;
    let topics = p.words(
        "camera_info_topics",
        &["/sensors/camera/front_left/camera_info"],
    )?;
    if step <= 0.0 {
        bail!("step:={step}: must be more than 0 m");
    }
    let mut keep = p.keep;
    let logger = node.logger().clone();
    let dropped: Vec<String> = classes
        .iter()
        .map(|c| normal_label(c))
        .filter(|c| NEVER.contains(&c.as_str()))
        .collect();
    log_info!(
        &logger,
        "counting {} within {max_range} m{}",
        classes.join(", "),
        if dropped.is_empty() {
            String::new()
        } else {
            format!("; never {}", dropped.join(", "))
        }
    );
    let state = Arc::new(Mutex::new(Obstacles {
        classes,
        min_score,
        max_range,
        step,
        view_range,
        base,
        rear_frame,
        recent: Recent::new(max_age),
        lenses: HashMap::new(),
        tf: Tree::new(),
        logger,
        obstacles: node.create_publisher("/perception/camera_obstacles".keep_last(10))?,
        rear: node.create_publisher("/perception/camera_obstacles/rear".keep_last(10))?,
        view: node.create_publisher("/perception/camera_view".keep_last(10))?,
    }));
    let watch = Watch::new(node)?;
    for topic in &topics {
        let s = Arc::clone(&state);
        keep.push(Box::new(node.create_subscription(
            topic.as_str().keep_last(10),
            watch.sub(topic, move |msg: CameraInfo| lock(&s).on_camera_info(&msg)),
        )?));
    }
    // As tf2's listener: /tf keep last 100; /tf_static latched.
    let s = Arc::clone(&state);
    keep.push(Box::new(node.create_subscription(
        "/tf".keep_last(100).reliable(),
        watch.sub("/tf", move |msg: TFMessage| lock(&s).on_tf(&msg)),
    )?));
    let s = Arc::clone(&state);
    keep.push(Box::new(node.create_subscription(
        "/tf_static".keep_last(100).reliable().transient_local(),
        watch.sub("/tf_static", move |msg: TFMessage| lock(&s).on_tf(&msg)),
    )?));
    let s = Arc::clone(&state);
    keep.push(Box::new(node.create_subscription(
        "/perception/detections".keep_last(10),
        watch.sub("/perception/detections", move |msg: Detection2DArray| {
            let mut o = lock(&s);
            if let Err(e) = o.on_detections(&msg) {
                log_error!(&o.logger, "publish: {e}");
            }
        }),
    )?));
    keep.push(Box::new(state));
    keep.push(Box::new(watch));
    Ok(keep)
}

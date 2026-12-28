//! ghost_obstacle, in Rust: a pretend person in navigation's view, to test stopping with
//! nothing real to hit. Ported from the Python ghost_obstacle.py, topic for topic and
//! parameter for parameter (removed 22 Dec; tag `save/ghost-obstacle-py-2026-12-22`).
//!
//! Subscribes  /tf, /tf_static      frame -> base_link: where the car is (as tf2's
//!                                  listener: keep last 100; /tf_static latched)
//! Publishes   safety/ghost/scan    sensor_msgs/LaserScan, in base_link, at rate_hz: what
//!                                  a perfect 2D lidar at base_link would see of the ghost
//!                                  (its near side), inf in every other direction; all inf
//!                                  with no ghost. Read by the local costmap's ghost_layer
//!                                  and the stop zone's ghost source (navigation.launch.py
//!                                  ghost:=true): their own layer and source, so the ghost
//!                                  only ever adds an obstacle, never clears or hides a
//!                                  real one. Stamped with TF's newest frame -> base_link
//!                                  (else odom -> base_link, else now)
//!             safety/ghost/marker  visualization_msgs/Marker: the ghost as a purple
//!                                  cylinder in frame, stamp zero; DELETE when it goes
//! Serves      the parameter services (rclrs's own): `pixi run ghost` and sim-check call
//!             set_parameters_atomically
//! Calls       nothing
//!
//! Parameters (aav_ghost's config/ghost_obstacle.yaml; change them live, or with
//! `pixi run ghost`):
//!   enabled  false: no ghost (the default). true: place it, as below
//!   ahead    m. 0 or more: the ghost's near edge this far in front of the car's front
//!            bumper, where the car is when the ghost is placed; then it stays there.
//!            Negative: at x, y
//!   x, y     m in frame, when ahead is negative
//!   frame    the fixed frame the ghost stands still in: map
//!   width, height   m: a person 0.5 x 1.7 (the default); a post 0.3 x 1.2
//!   rate_hz  how often the scan goes out (read only). Keep it well inside the stop
//!            zone's source_timeout (1 s): a silent ghost stops the car, like a silent radar
//!
//! Setting enabled, ahead, x, y or frame places the ghost again; a new size keeps it
//! where it stands. The bumper's distance is vehicle.yaml's (body.length -
//! body.rear_overhang), aav_description's installed one. The maths is ghost-core's.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/ghost_obstacle/health (DiagnosticArray, 1 Hz).

use std::any::Any;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use behaviour_core::tf::Buffer;
use car_timer::CarTime;
use ego_core::frames::Transform;
use ghost_core::{front_from_vehicle_yaml, ranges, yaw_of, Placer, Pose, ScanShape, Settings};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::visualization_msgs::msg::Marker;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("ghost_obstacle")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// The live parameters, read each tick.
struct Params {
    enabled: MandatoryParameter<bool>,
    ahead: MandatoryParameter<f64>,
    x: MandatoryParameter<f64>,
    y: MandatoryParameter<f64>,
    frame: MandatoryParameter<Arc<str>>,
    width: MandatoryParameter<f64>,
    height: MandatoryParameter<f64>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let number = |name: &str, default: f64, positive: bool| {
            node.declare_parameter::<f64>(name)
                .default(default)
                .validate(move |v: &f64| {
                    if !v.is_finite() {
                        Err("must be a number".to_string())
                    } else if positive && *v <= 0.0 {
                        Err("must be above 0".to_string())
                    } else {
                        Ok(())
                    }
                })
                .mandatory()
                .with_context(|| format!("parameter {name} (a number)"))
        };
        Ok(Params {
            enabled: node
                .declare_parameter("enabled")
                .default(false)
                .mandatory()
                .context("parameter enabled (true or false)")?,
            ahead: number("ahead", 10.0, false)?,
            x: number("x", 0.0, false)?,
            y: number("y", 0.0, false)?,
            frame: node
                .declare_parameter::<Arc<str>>("frame")
                .default("map".into())
                .validate(|v: &Arc<str>| {
                    if v.trim().is_empty() {
                        Err("a frame's name".to_string())
                    } else {
                        Ok(())
                    }
                })
                .mandatory()
                .context("parameter frame (a frame's name)")?,
            width: number("width", 0.5, true)?,
            height: number("height", 1.7, true)?,
        })
    }

    /// Set `placing` whenever enabled, ahead, x, y or frame is set (even to the value it had: the
    /// same `ghost ahead 10` again puts the ghost in front of the car where it is now).
    fn watch(&self, placing: &Arc<AtomicBool>) {
        let flag = |p: &Arc<AtomicBool>| {
            let p = Arc::clone(p);
            move || p.store(true, Ordering::SeqCst)
        };
        let f = flag(placing);
        self.enabled.on_change(move |_| f());
        for p in [&self.ahead, &self.x, &self.y] {
            let f = flag(placing);
            p.on_change(move |_| f());
        }
        let f = flag(placing);
        self.frame.on_change(move |_| f());
    }

    fn settings(&self) -> Settings {
        Settings {
            enabled: self.enabled.get(),
            ahead: self.ahead.get(),
            x: self.x.get(),
            y: self.y.get(),
            width: self.width.get(),
            height: self.height.get(),
        }
    }
}

/// aav_description's vehicle.yaml, found on AMENT_PREFIX_PATH (as ament_index does).
fn installed_vehicle_yaml() -> Option<PathBuf> {
    std::env::var("AMENT_PREFIX_PATH")
        .ok()?
        .split(':')
        .map(|prefix| PathBuf::from(prefix).join("share/aav_description/config/vehicle.yaml"))
        .find(|p| p.is_file())
}

/// m: base_link to the front bumper, from the installed vehicle.yaml.
fn front() -> Result<f64> {
    let path =
        installed_vehicle_yaml().context("aav_description's vehicle.yaml isn't installed")?;
    let text = std::fs::read_to_string(&path).with_context(|| path.display().to_string())?;
    front_from_vehicle_yaml(&text).with_context(|| path.display().to_string())
}

struct Ghosting {
    params: Params,
    placing: Arc<AtomicBool>,
    placer: Placer,
    shape: ScanShape,
    rate_hz: f64,
    tf: Buffer,
    clock: Clock,
    logger: Logger,
    scan: Publisher<LaserScan>,
    marker: Publisher<Marker>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn ns(t: &Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

fn stamp(ns: i64) -> Time {
    Time {
        sec: i32::try_from(ns.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
        nanosec: u32::try_from(ns.rem_euclid(1_000_000_000)).unwrap_or(0),
    }
}

impl Ghosting {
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

    /// The car in `frame` and the stamp for the scan: TF's newest frame -> base_link;
    /// with no fixed frame yet, no pose and odom -> base_link's newest stamp (an empty
    /// scan still needs a time the costmap can use), else now.
    fn car(&self, frame: &str) -> (Option<Pose>, i64) {
        let now = self.clock.now().nsec;
        if let Ok(t) = self.tf.lookup(frame, "base_link", None) {
            let at = self.tf.newest(frame, "base_link").ok().flatten();
            let pose = Pose {
                x: t.translation[0],
                y: t.translation[1],
                yaw: yaw_of(t.rotation),
            };
            return (Some(pose), at.unwrap_or(now));
        }
        let odom = self.tf.newest("odom", "base_link").ok().flatten();
        (None, odom.unwrap_or(now))
    }

    fn tick(&mut self) {
        if self.placing.swap(false, Ordering::SeqCst) {
            self.placer.place_again();
        }
        let frame = self.params.frame.get();
        let (pose, at) = self.car(&frame);
        if let Some(change) = self.placer.tick(&self.params.settings(), pose) {
            log_info!(&self.logger, "{change} (in {frame})");
        }
        self.publish_scan(pose, at);
        self.publish_marker(&frame);
    }

    fn publish_scan(&self, pose: Option<Pose>, at: i64) {
        let s = &self.shape;
        let mut scan = LaserScan::default();
        scan.header.stamp = stamp(at);
        scan.header.frame_id = "base_link".into();
        scan.angle_min = s.angle_min as f32;
        scan.angle_increment = s.angle_increment as f32;
        scan.angle_max = s.angle_max() as f32;
        scan.scan_time = (1.0 / self.rate_hz) as f32;
        scan.range_min = s.range_min as f32;
        scan.range_max = s.range_max as f32;
        scan.ranges = match (self.placer.ghost(), pose) {
            (Some(g), Some(p)) => ranges(g, p, s).into_iter().map(|r| r as f32).collect(),
            _ => vec![f32::INFINITY; s.count],
        };
        if let Err(e) = self.scan.publish(scan) {
            log_warn!(&self.logger, "the ghost's scan: {e}");
        }
    }

    fn publish_marker(&self, frame: &str) {
        let mut m = Marker::default();
        m.header.frame_id = frame.into(); // stamp zero: RViz draws it with the newest TF
        m.ns = "ghost".into();
        m.id = 0;
        match self.placer.ghost() {
            None => m.action = Marker::DELETE,
            Some(g) => {
                m.type_ = Marker::CYLINDER;
                m.action = Marker::ADD;
                m.pose.position.x = g.x;
                m.pose.position.y = g.y;
                m.pose.position.z = g.height / 2.0;
                m.pose.orientation.w = 1.0;
                m.scale.x = g.width;
                m.scale.y = g.width;
                m.scale.z = g.height;
                m.color.r = 0.7;
                m.color.g = 0.3;
                m.color.b = 1.0;
                m.color.a = 0.6;
            }
        }
        if let Err(e) = self.marker.publish(m) {
            log_warn!(&self.logger, "the ghost's marker: {e}");
        }
    }
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let params = Params::declare(node)?;
    let rate_p: ReadOnlyParameter<f64> = node
        .declare_parameter("rate_hz")
        .default(10.0)
        .read_only()
        .context("parameter rate_hz (Hz)")?;
    let rate_hz = rate_p.get();
    if !(rate_hz.is_finite() && rate_hz > 0.0) {
        bail!("rate_hz:={rate_hz}: must be above 0");
    }
    let placing = Arc::new(AtomicBool::new(false));
    params.watch(&placing);
    let logger = node.logger().clone();
    log_info!(
        &logger,
        "{}",
        if params.enabled.get() {
            "ghost_obstacle: a ghost, from the parameters"
        } else {
            "ghost_obstacle: no ghost until enabled (pixi run ghost ahead 10)"
        }
    );
    let ghosting = Arc::new(Mutex::new(Ghosting {
        params,
        placing,
        placer: Placer::new(front()?),
        shape: ScanShape::default(),
        rate_hz,
        tf: Buffer::new(),
        clock: node.get_clock(),
        logger,
        scan: node.create_publisher("safety/ghost/scan")?,
        marker: node.create_publisher("safety/ghost/marker")?,
    }));
    let watch = Watch::new(node)?;
    let mut keep: Vec<Box<dyn Any>> = vec![Box::new(rate_p)];
    // As tf2's listener: /tf keep last 100; /tf_static latched.
    let g = Arc::clone(&ghosting);
    keep.push(Box::new(node.create_subscription(
        "/tf".keep_last(100).reliable(),
        watch.sub("/tf", move |msg: TFMessage| lock(&g).on_tf(&msg, false)),
    )?));
    let g = Arc::clone(&ghosting);
    keep.push(Box::new(node.create_subscription(
        "/tf_static".keep_last(100).reliable().transient_local(),
        watch.sub("/tf_static", move |msg: TFMessage| {
            lock(&g).on_tf(&msg, true)
        }),
    )?));
    let g = Arc::clone(&ghosting);
    keep.push(Box::new(node.create_timer_repeating(
        Duration::from_secs_f64(1.0 / rate_hz).car_time(node),
        watch.timer("tick", Duration::from_secs_f64(1.0 / rate_hz), move || {
            lock(&g).tick()
        }),
    )?));
    keep.push(Box::new(ghosting));
    keep.push(Box::new(watch));
    Ok(keep)
}

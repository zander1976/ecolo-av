//! real_lidar: a real lidar on a virtual car. What stands in front of it, a person, stands
//! in front of the car in Ravensim.
//!
//! At each of Ravensim's scans: its points, less those behind a real thing, and the newest
//! real scan's points in the box in front of the real lidar (sim-parts real.rs). The stamp
//! is Ravensim's, so the car's simulated clock never meets the real one.
//!
//! Subscribes  vehicle/sim/lidar/points       sensor_msgs/PointCloud2, reliable, 10 deep:
//!                                            Ravensim's scan (remapped here)
//!             vehicle/sim/real/lidar/points  sensor_msgs/PointCloud2, reliable, keep last
//!                                            1: the real lidar (the stock velodyne driver)
//! Publishes   sensors/lidar/points           sensor_msgs/PointCloud2, reliable, 10 deep:
//!                                            both, unorganised, Ravensim's layout
//! Parameters  lidar_xyz, lidar_rpy (vehicle.yaml's lidar_link), height (m, the real
//!             lidar above the floor, 1.0), from, to (m ahead of it, 0.8 and 6.0), width
//!             (m across, 3.0), max_age (s, 0.5)
//! No services, no calls. Only with lidar:=real (sim.launch.py).
//!
//! The real lidar silent for max_age: nothing is published, so the sensor watchdog stops
//! the car, as for the car's own lidar. It never carries on with half its eyes.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/real_lidar/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Context as _, Result};
use cloud_view::{CloudError, CloudView, Datatype, Field};
use rclrs::*;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use sim_core::lidar::{FIELDS, POINT_STEP};
use sim_core::math::Pose;
use sim_node::spin;
use sim_parts::real::{Bench, Shadow, Window};
use watch_rclrs::Watch;

const WARN_EVERY: Duration = Duration::from_secs(5);

struct State {
    bench: Bench,
    max_age: Duration,
    /// The newest real scan's points in the box, and when it came.
    real: Option<(Instant, Vec<Point>)>,
    publisher: Publisher<PointCloud2>,
    logger: Logger,
}

#[derive(Clone, Copy)]
struct Point {
    at: [f64; 3],
    intensity: f32,
    ring: u16,
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("real_lidar")?;
    let watch = Watch::new(&node)?;
    let number = |name: &str, default: f64| -> Result<f64> {
        let p: ReadOnlyParameter<f64> =
            node.declare_parameter(name).default(default).read_only()?;
        Ok(p.get())
    };
    let three = |name: &str| -> Result<[f64; 3]> {
        let p: ReadOnlyParameter<Arc<[f64]>> = node
            .declare_parameter(name)
            .default(Arc::from([0.0; 3]))
            .read_only()?;
        p.get()
            .as_ref()
            .try_into()
            .with_context(|| format!("{name}: three numbers"))
    };
    let window = Window {
        from: number("from", 0.8)?,
        to: number("to", 6.0)?,
        width: number("width", 3.0)?,
    };
    let height = number("height", 1.0)?;
    let mount = Pose::from_xyz_rpy(three("lidar_xyz")?, three("lidar_rpy")?);
    let max_age = Duration::try_from_secs_f64(number("max_age", 0.5)?)?;
    log_info!(
        node.logger(),
        "a real lidar {height} m up on this virtual car: what is {} to {} m ahead of it, {} m \
         across, counts",
        window.from,
        window.to,
        window.width
    );
    let state = State {
        bench: Bench::new(window, height, mount)?,
        max_age,
        real: None,
        publisher: node.create_publisher::<PointCloud2>("sensors/lidar/points")?,
        logger: node.logger().clone(),
    };
    let worker = node.create_worker(state);
    let _real = worker.create_subscription(
        "vehicle/sim/real/lidar/points".keep_last(1).reliable(),
        watch.worker_sub(
            "vehicle/sim/real/lidar/points",
            |s: &mut State, msg: PointCloud2| s.on_real(&msg),
        ),
    )?;
    let _sim = worker.create_subscription(
        "vehicle/sim/lidar/points",
        watch.worker_sub(
            "vehicle/sim/lidar/points",
            |s: &mut State, msg: PointCloud2| s.on_sim(msg),
        ),
    )?;
    spin(executor)
}

impl State {
    fn on_real(&mut self, msg: &PointCloud2) {
        match read(msg) {
            Ok(points) => {
                let placed = points
                    .into_iter()
                    .filter_map(|p| self.bench.place(p.at).map(|at| Point { at, ..p }))
                    .collect();
                self.real = Some((Instant::now(), placed));
            }
            Err(e) => log_warn!(self.logger.throttle(WARN_EVERY), "the real lidar: {e}"),
        }
    }

    fn on_sim(&mut self, msg: PointCloud2) {
        let Some((_, real)) = self
            .real
            .as_ref()
            .filter(|(came, _)| came.elapsed() <= self.max_age)
        else {
            log_warn!(
                self.logger.throttle(WARN_EVERY),
                "no real lidar: nothing goes on, so the car stands"
            );
            return;
        };
        let shadow = Shadow::of(&real.iter().map(|p| p.at).collect::<Vec<_>>());
        let sim = match read(&msg) {
            Ok(points) => points,
            Err(e) => {
                log_warn!(self.logger.throttle(WARN_EVERY), "Ravensim's lidar: {e}");
                return;
            }
        };
        let points: Vec<Point> = sim
            .into_iter()
            .filter(|p| !shadow.hides(p.at))
            .chain(real.iter().copied())
            .collect();
        if let Err(e) = self.publisher.publish(cloud(msg, &points)) {
            log_warn!(self.logger.throttle(WARN_EVERY), "the lidar: {e}");
        }
    }
}

/// A cloud's points: x, y, z, and intensity and ring where it has them; those that hit
/// something.
fn read(msg: &PointCloud2) -> Result<Vec<Point>, CloudError> {
    let view = CloudView {
        fields: msg
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: msg.width,
        height: msg.height,
        point_step: msg.point_step,
        row_step: msg.row_step,
        is_bigendian: msg.is_bigendian,
        data: &msg.data,
    };
    let x = view.column("x", &Datatype::FLOATS)?;
    let y = view.column("y", &Datatype::FLOATS)?;
    let z = view.column("z", &Datatype::FLOATS)?;
    let intensity = view.optional_column("intensity", &Datatype::ALL)?;
    let ring = view.optional_column("ring", &Datatype::ALL)?;
    Ok(view
        .points()?
        .map(|b| Point {
            at: [x.read(b), y.read(b), z.read(b)],
            intensity: intensity.map_or(0.0, |c| c.read(b) as f32),
            ring: ring.map_or(0, |c| c.read(b) as u16),
        })
        .filter(|p| p.at.iter().all(|v| v.is_finite()))
        .collect())
}

/// The points as a cloud in Ravensim's layout, with this scan's stamp and frame.
fn cloud(scan: PointCloud2, points: &[Point]) -> PointCloud2 {
    let mut data = vec![0u8; points.len() * POINT_STEP];
    for (b, p) in data.as_chunks_mut::<POINT_STEP>().0.iter_mut().zip(points) {
        let [x, y, z] = p.at.map(|v| v as f32);
        for (at, v) in [(0, x), (4, y), (8, z), (16, p.intensity)] {
            b[at..at + 4].copy_from_slice(&v.to_le_bytes());
        }
        b[24..26].copy_from_slice(&p.ring.to_le_bytes());
    }
    let width = points.len() as u32;
    PointCloud2 {
        header: scan.header,
        height: 1,
        width,
        fields: FIELDS
            .iter()
            .map(|&(name, offset, datatype)| PointField {
                name: name.into(),
                offset,
                datatype,
                count: 1,
            })
            .collect(),
        is_bigendian: false,
        point_step: POINT_STEP as u32,
        row_step: POINT_STEP as u32 * width,
        data,
        is_dense: true,
    }
}

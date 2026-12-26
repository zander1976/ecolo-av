//! lidar_scan's node, as a library: the `lidar_scan` program (`main.rs`) and the lidar
//! group (`aav_lidar_group`, the four lidar and radar nodes in one program) both build it
//! from here, so the two answer the same. The program's own docstring (`main.rs`) says
//! what the node subscribes, publishes and declares.

use std::{sync::Arc, time::Duration};

use anyhow::{bail, Context as _, Result};
use lidar_scan::{
    cloud::{self, CloudView, Field},
    flatten, tops, Body, Mount, Point, ScanShape,
};
use rclrs::*;
use ros_env::sensor_msgs::msg::{LaserScan, PointCloud2};
use ros_env::std_msgs::msg::Header;

/// How often a repeated warning may be logged.
const WARN_EVERY: Duration = Duration::from_secs(2);

/// The lidar's cloud: the topic, reliable (best effort loses whole clouds where they
/// travel by UDP, docs/mac.md), depth 1 (a late cloud is dropped for the newest).
#[must_use]
pub fn cloud_options() -> PrimitiveOptions<'static> {
    "/sensors/lidar/points".keep_last(1).reliable()
}

/// The node's state: its settings, its publisher, its parameters (kept alive with it).
pub struct LidarScan {
    shape: ScanShape,
    mount: Mount,
    scan_time: f64,
    logger: Logger,
    scan: Publisher<LaserScan>,
    _params: Params,
}

impl LidarScan {
    /// Declares the node's parameters, says its settings in the log, and makes its
    /// publisher.
    ///
    /// # Errors
    ///
    /// A missing or bad parameter, or a publisher that can't be made.
    pub fn new(node: &Node) -> Result<Self> {
        let params = Params::declare(node)?;
        let (shape, mount, lidar_xyz) = params.read()?;
        let scan_time = params.scan_time.get();
        log_info!(
            node.logger(),
            "lidar_scan (Rust): {} directions, obstacles from {:.2} to {:.2} m above the road, \
             the lidar at {lidar_xyz:?} in base_link",
            shape.count(),
            shape.min_height,
            shape.max_height
        );
        Ok(Self {
            shape,
            mount,
            scan_time,
            logger: node.logger().clone(),
            scan: node.create_publisher("/sensors/lidar/scan".sensor_data_qos())?,
            _params: params,
        })
    }

    /// Flattens one cloud into a scan and publishes it; a cloud that can't be read is
    /// logged (at most every 2 s) and dropped.
    pub fn on_cloud(&mut self, msg: &PointCloud2) {
        let points = match read(msg) {
            Ok(points) => points,
            Err(e) => {
                log_warn!(
                    self.logger.throttle(WARN_EVERY),
                    "/sensors/lidar/points: {e}"
                );
                return;
            }
        };
        let base: Vec<Point> = points.iter().map(|p| self.mount.to_base(p)).collect();
        let s = &self.shape;
        let ranges = flatten(&base, s);
        // How high each direction's thing stands (m), in the field a laser has no use for here.
        let heights = tops(&base, s, &ranges);
        // LaserScan's numbers are float32, as the Python's message makes them.
        let scan = LaserScan {
            header: Header {
                stamp: msg.header.stamp.clone(),
                frame_id: "base_link".into(),
            },
            angle_min: s.angle_min as f32,
            angle_max: (s.angle_min + (s.count() as f64 - 1.0) * s.angle_increment) as f32,
            angle_increment: s.angle_increment as f32,
            time_increment: 0.0,
            scan_time: self.scan_time as f32,
            range_min: s.range_min as f32,
            range_max: s.range_max as f32,
            ranges: ranges.into_iter().map(|r| r as f32).collect(),
            intensities: heights.into_iter().map(|h| h as f32).collect(),
        };
        if let Err(e) = self.scan.publish(scan) {
            log_warn!(self.logger.throttle(WARN_EVERY), "/sensors/lidar/scan: {e}");
        }
    }
}

/// The cloud's x, y, z, in the lidar's frame.
fn read(msg: &PointCloud2) -> Result<Vec<Point>, cloud::CloudError> {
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
    cloud::read_xyz(&view)
}

/// The node's parameters.
///
/// Keep this alive as long as the node: rclrs undeclares a parameter when its handle is
/// dropped. Read-only, because they are read once.
struct Params {
    min_height: ReadOnlyParameter<f64>,
    max_height: ReadOnlyParameter<f64>,
    angle_min: ReadOnlyParameter<f64>,
    angle_max: ReadOnlyParameter<f64>,
    angle_increment: ReadOnlyParameter<f64>,
    range_min: ReadOnlyParameter<f64>,
    range_max: ReadOnlyParameter<f64>,
    scan_time: ReadOnlyParameter<f64>,
    lidar_xyz: MandatoryParameter<Arc<[f64]>>,
    lidar_rpy: MandatoryParameter<Arc<[f64]>>,
    body: MandatoryParameter<Arc<[f64]>>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let d = ScanShape::default();
        let number = |name: &str, default: f64| {
            node.declare_parameter(name)
                .default(default)
                .read_only()
                .with_context(|| format!("parameter {name}"))
        };
        let list = |name: &str| {
            node.declare_parameter::<Arc<[f64]>>(name)
                .mandatory()
                .with_context(|| {
                    format!("parameter {name}: a list of 3 numbers (navigation.launch.py sets it)")
                })
        };
        Ok(Self {
            min_height: number("min_height", d.min_height)?,
            max_height: number("max_height", d.max_height)?,
            angle_min: number("angle_min", d.angle_min)?,
            angle_max: number("angle_max", d.angle_max)?,
            angle_increment: number("angle_increment", d.angle_increment)?,
            range_min: number("range_min", d.range_min)?,
            range_max: number("range_max", d.range_max)?,
            scan_time: number("scan_time", 0.1)?,
            lidar_xyz: list("lidar_xyz")?,
            lidar_rpy: list("lidar_rpy")?,
            body: list("body")?,
        })
    }

    /// The shape, the lidar's mount, and where the lidar is (for the log).
    fn read(&self) -> Result<(ScanShape, Mount, [f64; 3])> {
        let [back, front, half_width] = three("body", self.body.get())?;
        let shape = ScanShape {
            min_height: self.min_height.get(),
            max_height: self.max_height.get(),
            angle_min: self.angle_min.get(),
            angle_max: self.angle_max.get(),
            angle_increment: self.angle_increment.get(),
            range_min: self.range_min.get(),
            range_max: self.range_max.get(),
            body: Body {
                back,
                front,
                half_width,
            },
        }
        .checked()?;
        let xyz = three("lidar_xyz", self.lidar_xyz.get())?;
        let rpy = three("lidar_rpy", self.lidar_rpy.get())?;
        Ok((shape, Mount::new(xyz, rpy), xyz))
    }
}

fn three(name: &str, value: Arc<[f64]>) -> Result<[f64; 3]> {
    match *value {
        [a, b, c] if [a, b, c].iter().all(|v| v.is_finite()) => Ok([a, b, c]),
        _ => bail!("{name}:={value:?}: needs 3 numbers"),
    }
}

//! The Places tab's ROS (`--lab DIR`, `--places REPO`): a node of its own, `web_lab`, on a
//! thread of its own. It listens: the lidar's cubes (to record the room), the voxel map
//! (the Monitor's level-of-detail squares), the things and the
//! car's pose (the Monitor), the behaviour's state (the "doing" line), and for the Hall
//! NDT's status and AMCL's pose. It publishes two things, and only with `--places`: AMCL's
//! start from NDT's pose when a person presses AMCL FROM NDT, and the record strip's MARKs
//! (words only, never a command). The pages' other writes (the
//! pedals, the hall's held moves, the steering calibration) go out through panel-feed's
//! node `web`, under its heartbeat.
//!
//! | Direction | Topic | Type |
//! |---|---|---|
//! | sub | `/perception/voxels/cubes` (reliable, depth 1, base_link) | sensor_msgs/PointCloud2 |
//! | sub | `/perception/voxel_map/lod` (reliable, depth 1, base_link: x y z size level; the Monitor's voxel map) | sensor_msgs/PointCloud2 |
//! | sub | `/world/things` (odom) | aav_interfaces/Things |
//! | sub | `/localization/odom/local` | nav_msgs/Odometry |
//! | sub | `/world/road_ahead` (its state and reason only) | aav_interfaces/RoadAhead |
//! | sub | `/localization/ndt/status` (the Hall: level, message, score_per_point, x, y, yaw, stamp) | diagnostic_msgs/DiagnosticStatus |
//! | sub | `/localization/amcl/pose` (the Hall's check) | geometry_msgs/PoseWithCovarianceStamped |
//! | sub | `/control/car/link_frame` (its armed bit) | aav_interfaces/LinkFrame |
//! | calls | `/spine/arm` (`--lab` only: ARM, DISARM) | std_srvs/SetBool |
//! | pub | `/localization/amcl/initial_pose` (`--places` only: AMCL FROM NDT) | geometry_msgs/PoseWithCovarianceStamped |
//! | sub | `--places` only, for ② Watch: `/localization/level_body/status` (the Body panel), `/control/cmd_vel` (the speed asked), `/ego/actuator_cmd` (the steering and acceleration asked), `/vehicle/steering` (the steering measured); the speed and turn rate from `/localization/odom/local` | DiagnosticStatus, TwistStamped, AckermannDriveStamped, ActuatorState |
//! | pub | `/system/record/mark` (`--places` only: the record strip's MARK, its words) | std_msgs/String |

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{Receiver, SyncSender},
        Arc, Mutex, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::Result;
use cloud_view::{CloudView, Field};
use rclrs::*;
use ros_env::{
    aav_interfaces::msg::{ActuatorState, LinkFrame, RoadAhead, Things},
    ackermann_msgs::msg::AckermannDriveStamped,
    diagnostic_msgs::msg::DiagnosticStatus,
    geometry_msgs::msg::PoseWithCovarianceStamped,
    geometry_msgs::msg::TwistStamped,
    nav_msgs::msg::Odometry,
    sensor_msgs::msg::PointCloud2,
    std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response},
};

use crate::{
    lab::{Monitor, MonitorThing},
    places::{self, Ndt, Pose},
    watch::{BodyStatus, Watch},
};

/// NDT's status, as the Hall reads it: level OK and TRACKING is a good fit.
fn ndt_of(m: &DiagnosticStatus) -> Ndt {
    let value = |key: &str| {
        m.values
            .iter()
            .find(|kv| kv.key == key)
            .and_then(|kv| kv.value.trim().parse::<f64>().ok())
    };
    // diagnostic_msgs' OK is 0.
    let good = m.level == 0 && m.message.starts_with("TRACKING");
    let pose = match (value("x"), value("y"), value("yaw"), value("stamp")) {
        (Some(x), Some(y), Some(yaw), Some(stamp)) => Some(Pose { x, y, yaw, stamp }),
        _ => None,
    };
    Ndt {
        good,
        message: m.message.clone(),
        score_per_point: value("score_per_point"),
        pose,
    }
}

/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);

/// One cloud of cubes: its frame and its points.
pub type Cloud = (String, Vec<[f64; 3]>);

fn yaw(q: &ros_env::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

fn view_of(m: &PointCloud2) -> CloudView<'_> {
    CloudView {
        fields: m
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: m.width,
        height: m.height,
        point_step: m.point_step,
        row_step: m.row_step,
        is_bigendian: m.is_bigendian,
        data: &m.data,
    }
}

fn xyz(m: &PointCloud2) -> Vec<[f64; 3]> {
    cloud_view::xyz(&view_of(m))
        .map(|points| points.filter(|p| p.iter().all(|v| v.is_finite())).collect())
        .unwrap_or_default()
}

/// What the page asks the thread to send, each where its page is on.
pub struct Asks {
    /// AMCL's start pose, from NDT.
    pub amcl_starts: Option<Receiver<Pose>>,
    /// The recording's marks.
    pub marks: Option<Receiver<String>>,
    /// The Lab's ARM and DISARM.
    pub arms: Option<Receiver<bool>>,
}

/// Starts the thread: each cloud of cubes to `clouds` (dropped when the feed is behind),
/// the Monitor's news into `monitor`.
pub fn start(
    clouds: SyncSender<Cloud>,
    monitor: Arc<Mutex<Monitor>>,
    news: Arc<Mutex<places::News>>,
    asks: Asks,
    watch: Option<Arc<Mutex<Watch>>>,
    stop: Arc<AtomicBool>,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_lab")?;
    let seen = Arc::clone(&monitor);
    let cubes = node.create_subscription(
        "/perception/voxels/cubes".qos(QoSProfile::topics_default().reliable().keep_last(1)),
        move |m: PointCloud2| {
            let points = xyz(&m);
            if let Ok(mut s) = seen.lock() {
                s.cubes = crate::lab::cubes_from_above(&points);
            }
            let _ = clouds.try_send((m.header.frame_id.clone(), points));
        },
    )?;
    let m = Arc::clone(&monitor);
    let voxel_map = node.create_subscription(
        "/perception/voxel_map/lod".qos(QoSProfile::topics_default().reliable().keep_last(1)),
        move |msg: PointCloud2| {
            let rows: Vec<[f64; 5]> =
                cloud_view::read_columns(&view_of(&msg), &["x", "y", "z", "size", "level"])
                    .unwrap_or_default()
                    .into_iter()
                    .filter_map(|r| r.try_into().ok())
                    .collect();
            m.lock().unwrap_or_else(PoisonError::into_inner).voxel_map =
                crate::lab::voxel_map_from_above(&rows);
        },
    )?;
    let m = Arc::clone(&monitor);
    let things = node.create_subscription(
        "/world/things".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: Things| {
            let list = msg
                .things
                .iter()
                .map(|t| MonitorThing {
                    id: t.id,
                    kind: t.kind.clone(),
                    x: f64::from(t.x),
                    y: f64::from(t.y),
                    vx: f64::from(t.vx),
                    vy: f64::from(t.vy),
                    length: f64::from(t.length),
                    width: f64::from(t.width),
                })
                .collect();
            m.lock().unwrap_or_else(PoisonError::into_inner).things = list;
        },
    )?;
    let m = Arc::clone(&monitor);
    let n = Arc::clone(&news);
    let w = watch.clone();
    let odom = node.create_subscription(
        "/localization/odom/local".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: Odometry| {
            if let Some(w) = &w {
                let mut w = w.lock().unwrap_or_else(PoisonError::into_inner);
                let now = Instant::now();
                w.push("speed", msg.twist.twist.linear.x, now);
                w.push("yaw_rate", msg.twist.twist.angular.z, now);
            }
            let p = &msg.pose.pose;
            m.lock().unwrap_or_else(PoisonError::into_inner).car =
                Some((p.position.x, p.position.y, yaw(&p.orientation)));
            n.lock().unwrap_or_else(PoisonError::into_inner).odom_speed =
                Some((msg.twist.twist.linear.x, Instant::now()));
        },
    )?;
    let n = Arc::clone(&news);
    let ndt = node.create_subscription(
        "/localization/ndt/status".qos(QoSProfile::topics_default().keep_last(5)),
        move |msg: DiagnosticStatus| {
            n.lock().unwrap_or_else(PoisonError::into_inner).ndt =
                Some((ndt_of(&msg), Instant::now()));
        },
    )?;
    let n = Arc::clone(&news);
    let amcl = node.create_subscription(
        "/localization/amcl/pose".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: PoseWithCovarianceStamped| {
            let p = &msg.pose.pose;
            let stamp =
                f64::from(msg.header.stamp.sec) + f64::from(msg.header.stamp.nanosec) * 1e-9;
            n.lock().unwrap_or_else(PoisonError::into_inner).amcl = Some((
                Pose {
                    x: p.position.x,
                    y: p.position.y,
                    yaw: yaw(&p.orientation),
                    stamp,
                },
                Instant::now(),
            ));
        },
    )?;
    // Only with --places: AMCL's start, from NDT's pose, when a person asks.
    let amcl_start = match &asks.amcl_starts {
        Some(_) => Some(node.create_publisher::<PoseWithCovarianceStamped>(
            "/localization/amcl/initial_pose".qos(QoSProfile::topics_default().reliable()),
        )?),
        None => None,
    };
    // Only with --places: ② Watch's lines and the Body panel.
    let watch_subs = match &watch {
        Some(w) => {
            let wb = Arc::clone(w);
            let body = node.create_subscription(
                "/localization/level_body/status".qos(QoSProfile::topics_default().keep_last(5)),
                move |m: DiagnosticStatus| {
                    let status = BodyStatus {
                        level: m.level,
                        message: m.message.clone(),
                        values: m
                            .values
                            .iter()
                            .map(|kv| (kv.key.clone(), kv.value.clone()))
                            .collect(),
                    };
                    wb.lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .body(status, Instant::now());
                },
            )?;
            let wc = Arc::clone(w);
            let asked = node.create_subscription(
                "/control/cmd_vel".qos(QoSProfile::topics_default().keep_last(5)),
                move |m: TwistStamped| {
                    wc.lock().unwrap_or_else(PoisonError::into_inner).push(
                        "speed_asked",
                        m.twist.linear.x,
                        Instant::now(),
                    );
                },
            )?;
            let we = Arc::clone(w);
            let ego = node.create_subscription(
                "/ego/actuator_cmd".qos(QoSProfile::topics_default().keep_last(5)),
                move |m: AckermannDriveStamped| {
                    let mut w = we.lock().unwrap_or_else(PoisonError::into_inner);
                    let now = Instant::now();
                    w.push("steer_asked", f64::from(m.drive.steering_angle), now);
                    w.push("accel_asked", f64::from(m.drive.acceleration), now);
                },
            )?;
            let ws = Arc::clone(w);
            let steer = node.create_subscription(
                "/vehicle/steering".qos(QoSProfile::topics_default().keep_last(5)),
                move |m: ActuatorState| {
                    ws.lock().unwrap_or_else(PoisonError::into_inner).push(
                        "steer",
                        f64::from(m.measured),
                        Instant::now(),
                    );
                },
            )?;
            Some((body, asked, ego, steer))
        }
        None => None,
    };
    // Only with --places: the record strip's MARKs, reliable, kept for a late recorder.
    let mark_out = match &asks.marks {
        Some(_) => Some(node.create_publisher::<ros_env::std_msgs::msg::String>(
            "/system/record/mark".qos(QoSProfile::topics_default().reliable().keep_last(10)),
        )?),
        None => None,
    };
    // Only with --lab: ARM and DISARM, a person's press, and what the bridge then sends.
    let arm = match &asks.arms {
        Some(_) => Some(node.create_client::<SetBool>("/spine/arm")?),
        None => None,
    };
    let m = Arc::clone(&monitor);
    let link = node.create_subscription(
        "/control/car/link_frame".qos(QoSProfile::sensor_data_default()),
        move |msg: LinkFrame| {
            m.lock().unwrap_or_else(PoisonError::into_inner).armed =
                Some((msg.armed, Instant::now()));
        },
    )?;
    let m = Arc::clone(&monitor);
    let road = node.create_subscription(
        "/world/road_ahead".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: RoadAhead| {
            m.lock().unwrap_or_else(PoisonError::into_inner).behaviour =
                Some((msg.state.clone(), msg.reason.clone()));
        },
    )?;
    Ok(thread::Builder::new().name("lab".into()).spawn(move || {
        let _keep = (
            cubes, voxel_map, things, odom, road, ndt, amcl, watch_subs, link,
        );
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            if let (Some(rx), Some(publisher)) = (&asks.marks, &mark_out) {
                for text in rx.try_iter() {
                    let _ = publisher.publish(ros_env::std_msgs::msg::String { data: text });
                }
            }
            if let (Some(rx), Some(arm)) = (&asks.arms, &arm) {
                for on in rx.try_iter() {
                    ask_arm(arm, on, &monitor);
                }
            }
            let (Some(rx), Some(publisher)) = (&asks.amcl_starts, &amcl_start) else {
                continue;
            };
            for p in rx.try_iter() {
                let mut msg = PoseWithCovarianceStamped::default();
                msg.header.frame_id = "map".into();
                msg.pose.pose.position.x = p.x;
                msg.pose.pose.position.y = p.y;
                msg.pose.pose.orientation.z = (p.yaw / 2.0).sin();
                msg.pose.pose.orientation.w = (p.yaw / 2.0).cos();
                // x, y and yaw: 0.25 m and 0.1 rad, as a pose tool's.
                msg.pose.covariance[0] = 0.0625;
                msg.pose.covariance[7] = 0.0625;
                msg.pose.covariance[35] = 0.01;
                let _ = publisher.publish(&msg);
            }
        }
    })?)
}

/// ARM or DISARM: asks the bridge, its answer into the Monitor.
fn ask_arm(arm: &Client<SetBool>, on: bool, monitor: &Arc<Mutex<Monitor>>) {
    let said = |line: String| {
        monitor
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .arm_said = Some(line);
    };
    if !arm.service_is_ready().unwrap_or(false) {
        said("NOT SENT: no bridge answers on /spine/arm".into());
        return;
    }
    let m = Arc::clone(monitor);
    let sent = arm.call_then(&SetBool_Request { data: on }, move |r: SetBool_Response| {
        let word = if r.success { "done" } else { "REFUSED" };
        m.lock().unwrap_or_else(PoisonError::into_inner).arm_said =
            Some(format!("{word}: {}", r.message));
    });
    if let Err(e) = sent {
        said(format!("NOT SENT: {e}"));
    }
}

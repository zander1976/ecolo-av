//! drone_eyes: what the virtual drone sees under it: the landing marker, and people.
//!
//! Every name is under the drone's own (`/drone_1/...`), on the drone's own ROS domain.
//!
//! Subscribes  vehicle/sim/truth (nav_msgs/Odometry, map): where it is and how it tilts,
//!                 from the simulator. A real drone would give its own estimate here
//!             sensors/camera/down/camera_info (sensor_msgs/CameraInfo): the lens
//!             sensors/camera/down/image_raw (sensor_msgs/Image, rgb8, bgr8 or mono8)
//!             perception/detections (vision_msgs/Detection2DArray): the detector's boxes,
//!                 if one runs
//! Publishes   perception/marker (geometry_msgs/PoseWithCovarianceStamped, map): the marker,
//!                 with the picture's stamp, only for a picture it is in
//!             world/people (aav_interfaces/Things, map): the people in one picture
//! Parameters  marker (0), marker_side (0.8 m: the black square), least_score (0.5),
//!             pixel_sigma (2 px), tilt_sigma (0.017 rad), place_sigma (0.3 m), height_sigma
//!             (0.1 m): how unsure the drone is, for the covariance
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/drone_eyes/health (DiagnosticArray, 1 Hz).
//!
//! It refuses to start on the real car's domain.

use std::{
    sync::{Arc, Mutex, PoisonError},
    time::Duration,
};

use anyhow::Result;
use drone_core::{
    eye::{Doubt, Eye, Pixel},
    people::{people, Boxed},
    tag::Picture,
};
use drone_node::{nanoseconds, number, pose_of, refuse_the_real_cars_domain, run, Poses};
use rclrs::*;
use ros_env::{
    aav_interfaces::msg::{Thing, Things},
    geometry_msgs::msg::PoseWithCovarianceStamped,
    nav_msgs::msg::Odometry,
    sensor_msgs::msg::{CameraInfo, Image},
    std_msgs::msg::Header,
    vision_msgs::msg::Detection2DArray,
};
use sim_core::math::Rot3;
use watch_rclrs::Watch;

/// How the drone was, and its lens as last said.
struct Now {
    poses: Poses,
    eye: Option<Eye>,
}

/// A square turned further than this from a flat one isn't our pad, or the tilt is wrong.
const MISFIT: f64 = 0.15;

fn main() -> Result<()> {
    refuse_the_real_cars_domain()?;
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("drone_eyes")?;
    let watch = Watch::new(&node)?;
    let marker = node
        .declare_parameter::<i64>("marker")
        .default(0)
        .read_only()?;
    let side = number(&node, "marker_side", 0.8)?;
    let least = number(&node, "least_score", 0.5)?;
    let d = Doubt::default();
    let sigmas = [
        number(&node, "pixel_sigma", d.pixel)?,
        number(&node, "tilt_sigma", d.tilt)?,
        number(&node, "place_sigma", d.place)?,
        number(&node, "height_sigma", d.height)?,
    ];
    let [pixel, tilt, place, height] = sigmas.each_ref().map(|s| s.get());
    let doubt = Doubt {
        pixel,
        tilt,
        place,
        height,
    };

    let now = Arc::new(Mutex::new(Now {
        poses: Poses::default(),
        eye: None,
    }));
    let at = Arc::clone(&now);
    let _truth = node.create_subscription(
        "vehicle/sim/truth",
        watch.sub("vehicle/sim/truth", move |m: Odometry| {
            let mut n = at.lock().unwrap_or_else(PoisonError::into_inner);
            n.poses.push(nanoseconds(&m.header.stamp), pose_of(&m));
        }),
    )?;
    let at = Arc::clone(&now);
    let _lens = node.create_subscription(
        "sensors/camera/down/camera_info",
        watch.sub("sensors/camera/down/camera_info", move |m: CameraInfo| {
            at.lock().unwrap_or_else(PoisonError::into_inner).eye = Some(Eye {
                width: m.width as usize,
                height: m.height as usize,
                focal: m.k[0],
                cx: m.k[2],
                cy: m.k[5],
                ..Eye::under_the_quad()
            });
        }),
    )?;

    let says: Publisher<PoseWithCovarianceStamped> = node.create_publisher("perception/marker")?;
    let (at, logger) = (Arc::clone(&now), node.logger().clone());
    let (id, side_m) = (usize::try_from(marker.get()).unwrap_or(0), side.get());
    let _pictures = node.create_subscription(
        "sensors/camera/down/image_raw".keep_last(1).reliable(),
        watch.sub("sensors/camera/down/image_raw", move |m: Image| {
            let stamp = nanoseconds(&m.header.stamp);
            let (pose, eye) = {
                let n = at.lock().unwrap_or_else(PoisonError::into_inner);
                (n.poses.at(stamp), n.eye)
            };
            let (Some(pose), Some(eye)) = (pose, eye) else {
                return;
            };
            let Some(grey) = grey(&m) else {
                log_warn!(
                    logger.throttle(Duration::from_secs(5)),
                    "a picture as {}: rgb8, bgr8 or mono8 only",
                    m.encoding
                );
                return;
            };
            let Some(picture) = Picture::new(m.width as usize, m.height as usize, &grey) else {
                return;
            };
            let Some(seen) = picture.markers().into_iter().find(|s| s.id == id) else {
                return;
            };
            let Some(s) = eye.flat_square(&pose.rotation, &seen.corners, side_m) else {
                return;
            };
            if s.misfit > MISFIT {
                return;
            }
            let place = pose.position + s.from_drone;
            let mut out = PoseWithCovarianceStamped {
                header: Header {
                    stamp: m.header.stamp.clone(),
                    frame_id: "map".into(),
                },
                ..Default::default()
            };
            let p = &mut out.pose.pose;
            (p.position.x, p.position.y, p.position.z) = (place.x, place.y, place.z);
            let [x, y, z, w] = Rot3::from_yaw(s.yaw).quaternion();
            let q = &mut p.orientation;
            (q.x, q.y, q.z, q.w) = (x, y, z, w);
            // The marker gives its own distance: a third of a pixel on its side; the tilt
            // and the drone's place move it as they do anything on the ground.
            let far = s.from_drone.length();
            let range = far * 0.3 / seen.side();
            let level = (far * doubt.tilt).hypot(doubt.place).powi(2);
            out.pose.covariance[0] = level;
            out.pose.covariance[7] = level;
            out.pose.covariance[14] = range.hypot(doubt.height).powi(2);
            out.pose.covariance[35] = (0.3 / seen.side() * 2.0).powi(2);
            let _ = says.publish(out);
        }),
    )?;

    let list: Publisher<Things> = node.create_publisher("world/people")?;
    let (at, least_score) = (Arc::clone(&now), least.get());
    let _boxes = node.create_subscription(
        "perception/detections",
        watch.sub("perception/detections", move |m: Detection2DArray| {
            let (pose, eye) = {
                let n = at.lock().unwrap_or_else(PoisonError::into_inner);
                (n.poses.at(nanoseconds(&m.header.stamp)), n.eye)
            };
            let (Some(pose), Some(eye)) = (pose, eye) else {
                return;
            };
            let boxes: Vec<Boxed> = m
                .detections
                .iter()
                .filter_map(|d| {
                    let r = &d.results.first()?.hypothesis;
                    Some(Boxed {
                        name: r.class_id.clone(),
                        score: r.score,
                        middle: Pixel::new(d.bbox.center.position.x, d.bbox.center.position.y),
                        size: [d.bbox.size_x, d.bbox.size_y],
                    })
                })
                .collect();
            let things = people(&eye, &pose, &boxes, least_score, &doubt)
                .iter()
                .zip(1..)
                .map(|(p, id)| Thing {
                    id,
                    kind: "person".into(),
                    named: "person".into(),
                    x: p.ground.at.x as f32,
                    y: p.ground.at.y as f32,
                    length: 0.6,
                    width: 0.6,
                    height: 1.7,
                    position_sigma: p.ground.sigma() as f32,
                    confidence: p.score as f32,
                    last_seen: m.header.stamp.clone(),
                    seen: 1,
                    moved_x: f32::NAN,
                    moved_y: f32::NAN,
                    ..Default::default()
                })
                .collect();
            let _ = list.publish(Things {
                header: Header {
                    stamp: m.header.stamp.clone(),
                    frame_id: "map".into(),
                },
                things,
            });
        }),
    )?;
    log_info!(
        node.logger(),
        "drone_eyes: looking for marker {id}, {side_m} m across"
    );
    let _keep = (marker, side, least, sigmas);
    run(executor)
}

/// A picture's greys, row by row; `None` for an encoding it doesn't know, or cut short.
fn grey(m: &Image) -> Option<Vec<u8>> {
    let (width, step) = (m.width as usize, m.step as usize);
    let (each, weights) = match m.encoding.as_str() {
        "rgb8" => (3, [77u32, 150, 29]),
        "bgr8" => (3, [29, 150, 77]),
        "mono8" => (1, [256, 0, 0]),
        _ => return None,
    };
    if step < width * each || step == 0 || m.data.len() < step * m.height as usize {
        return None;
    }
    Some(
        m.data
            .chunks_exact(step)
            .take(m.height as usize)
            .flat_map(|row| {
                row[..width * each].chunks_exact(each).map(|p| {
                    let sum: u32 = p.iter().zip(weights).map(|(&c, w)| u32::from(c) * w).sum();
                    (sum >> 8) as u8
                })
            })
            .collect(),
    )
}

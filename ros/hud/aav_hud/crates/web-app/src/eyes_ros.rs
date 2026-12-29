//! The Eyes tab's ROS (the Garage, step 3): its own node, `web_eyes`, subscribed only while
//! a browser has the tab open ([`crate::eyes::Eyes::wanted`]).
//!
//! | When | Direction | Topic | Type |
//! |---|---|---|---|
//! | open | sub | `/perception/detections`, `/world/things`, `/world/virtual/things`, `/safety/ghost/marker`, `/sensors/radar/points`, `/localization/odom/local`, `/localization/odom/global`, `/rosout` | `feed_ros::subscribe_eyes` |
//! | open | sub | `/sensors/camera/front_left/camera_info` (its size and focal length) | CameraInfo |
//! | open | sub | a virtual car's `/sensors/camera/front_left/image_raw` (a 320 px JPEG, 5 a second), the real car's `/perception/camera/front_left/preview/compressed` (passed through) | Image, CompressedImage |
//! | open | sub | `/sensors/lidar/points` (5 a second read, thinned) | PointCloud2 |
//!
//! It publishes nothing and calls nothing. Best effort, but a virtual car's pictures.

use std::{
    any::Any,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::Result;
use rclrs::*;
use ros_env::sensor_msgs::msg::{CameraInfo, CompressedImage, Image, PointCloud2};

use crate::{
    eyes::{News, Shared},
    views,
    views_ros::{self, Cameras},
};

/// Its node.
pub const NODE: &str = "web_eyes";
/// The camera the detector looks through.
const CAMERA: &str = "front_left";
/// How often the keeper looks whether anybody asks.
const EVERY: Duration = Duration::from_millis(200);
/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);

type Held = Vec<Box<dyn Any + Send + Sync>>;

fn tell(eyes: &Shared, news: News) {
    eyes.lock()
        .unwrap_or_else(PoisonError::into_inner)
        .hear(news, Instant::now());
}

fn newest() -> QoSProfile {
    QoSProfile::topics_default().best_effort().keep_last(1)
}

/// Every subscription.
fn subscribe(node: &Node, eyes: &Shared, cameras: Cameras) -> Result<Held> {
    let topics = feed_ros::Topics::builtin().map_err(anyhow::Error::msg)?;
    let rules = feed_ros::Rules::WatchOnly {
        reliable_latched: cameras == Cameras::Raw,
    };
    let sink: feed_ros::Sink = {
        let eyes = Arc::clone(eyes);
        Arc::new(move |update| tell(&eyes, News::Feed(update)))
    };
    let mut held: Held = vec![Box::new(feed_ros::subscribe_eyes(
        node, &topics, rules, &sink,
    )?)];
    let e = Arc::clone(eyes);
    held.push(Box::new(
        node.create_subscription(
            format!("/sensors/camera/{CAMERA}/camera_info")
                .as_str()
                .qos(newest()),
            move |m: CameraInfo| {
                let size = [f64::from(m.width), f64::from(m.height)];
                tell(
                    &e,
                    News::Camera {
                        size,
                        focal: m.k[0],
                    },
                );
            },
        )?,
    ));
    let e = Arc::clone(eyes);
    held.push(match cameras {
        Cameras::Preview => Box::new(
            node.create_subscription(
                format!("/perception/camera/{CAMERA}/preview/compressed")
                    .as_str()
                    .qos(newest()),
                move |m: CompressedImage| tell(&e, News::Picture(m.data)),
            )?,
        ),
        Cameras::Raw => Box::new(
            node.create_subscription(
                format!("/sensors/camera/{CAMERA}/image_raw")
                    .as_str()
                    .qos(QoSProfile::topics_default().reliable().keep_last(1)),
                move |m: Box<Image>| {
                    let due = e
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .picture_due(Instant::now());
                    if !due {
                        return;
                    }
                    // Made outside the lock: about 2 ms.
                    if let Ok((jpeg, ..)) =
                        views::preview(&m.encoding, m.width, m.height, m.step, &m.data)
                    {
                        tell(&e, News::Picture(jpeg));
                    }
                },
            )?,
        ),
    });
    let (e, mount) = (
        Arc::clone(eyes),
        world_view::feed::lidar_mount().map_err(anyhow::Error::msg)?,
    );
    held.push(Box::new(node.create_subscription(
        world_core::guard::LIDAR.qos(newest()),
        move |m: PointCloud2| {
            let due = e
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .lidar_due(Instant::now());
            if due {
                tell(&e, News::Lidar(views_ros::in_base(&m, mount)));
            }
        },
    )?));
    Ok(held)
}

/// Its own context and node, spun on a thread; a second one makes and drops the
/// subscriptions as browsers come and go. Stops with `stop`.
///
/// # Errors
///
/// rclrs couldn't make the context or the node.
pub fn start_own(eyes: Shared, stop: &Arc<AtomicBool>, domain: u8) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE)?;
    let cameras = views_ros::own_cameras(domain);
    let (keeper_stop, keeper_node) = (Arc::clone(stop), node.clone());
    thread::Builder::new().name("eyes".into()).spawn(move || {
        let mut held: Option<Held> = None;
        while !keeper_stop.load(Ordering::SeqCst) {
            let wanted = eyes
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .wanted(Instant::now());
            if !wanted && held.take().is_some() {
                eyes.lock().unwrap_or_else(PoisonError::into_inner).reset();
            } else if wanted && held.is_none() {
                match subscribe(&keeper_node, &eyes, cameras) {
                    Ok(subs) => held = Some(subs),
                    Err(e) => eprintln!("aav_web: the Eyes tab's subscriptions: {e:#}"),
                }
            }
            thread::sleep(EVERY);
        }
    })?;
    let stop = Arc::clone(stop);
    Ok(thread::Builder::new()
        .name("eyes-ros".into())
        .spawn(move || {
            let _keep = node;
            while !stop.load(Ordering::SeqCst) {
                let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            }
        })?)
}

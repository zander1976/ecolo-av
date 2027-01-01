//! virtual_things: other peers' people and cones into this car's stack, so they **only
//! add caution** (`docs/designs/2026-12-14_p2p-world.md` section 6; `virtual_things:=true`,
//! off by default, with `world_peer:=true`).
//!
//! Subscribes  /world/virtual/bodies        aav_interfaces/Bodies (map): from world_link
//!             /localization/odom/global    nav_msgs/Odometry (map): where the car is
//!             /localization/odom/local     nav_msgs/Odometry (odom): its speed, odom's place
//! Publishes   /safety/virtual/scan         sensor_msgs/LaserScan, base_link, 10 Hz, stamped
//!                                          with the car's own now; 1,440 rays; all inf with
//!                                          nothing; **nothing** while the global pose is over
//!                                          0.5 s old (the stop zone's silence stops the car)
//!             /world/virtual/things        aav_interfaces/Things (odom), 10 Hz, ids from
//!                                          1,000,000; empty with nothing
//!             /world/virtual/markers       visualization_msgs/MarkerArray (map), 10 Hz,
//!                                          purple, each kind over it
//!             /system/virtual_things       diagnostic_msgs/DiagnosticStatus, latched, on
//!                                          every change and every 1 s: on/off, counts, link
//!                                          lost, each refusal and why
//! Serves      /world/virtual/switch        std_srvs/SetBool: on only while standing, off
//!                                          any time
//! Calls nothing. The logic is `peer-core` `things`.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/virtual_things/health (DiagnosticArray, 1 Hz).

use std::{sync::Arc, time::Duration};

use anyhow::Result;
use car_timer::CarTime;
use kept_param::Keep as _;
use peer_core::body::{Body, Size};
use peer_core::link::CarShape;
use peer_core::things::{count_words, kind_word, scan, Car, CarNow, Inside, VirtualThings, RAYS};
use peer_node::{body_from, pose, seconds, yaw_of};
use rclrs::*;
use ros_env::aav_interfaces::msg::{Bodies, Thing, Things};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::geometry_msgs::msg::Vector3;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::std_msgs::msg::{ColorRGBA, Header};
use ros_env::std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response};
use ros_env::visualization_msgs::msg::{Marker, MarkerArray};
use watch_rclrs::Watch;

/// s: the bodies kept after world_link goes quiet, then the list empties ("link lost").
const LINK_LOST: f64 = 2.0;
const PURPLE: ColorRGBA = ColorRGBA {
    r: 0.57,
    g: 0.12,
    b: 0.71,
    a: 0.85,
};

struct State {
    things: VirtualThings,
    bodies: Vec<Body>,
    /// s (the car's clock): when the bodies came.
    bodies_time: f64,
    /// The car in map, and when that pose was true.
    global: Option<(f64, f64, f64, f64)>,
    /// odom's (x, y, yaw) of the car, and its speed.
    local: Option<(f64, f64, f64)>,
    speed: f64,
    /// The last refusal said on the switch.
    said: String,
    /// The status text last sent, to send again only on a change (and every 1 s).
    last_status: String,
    status_tick: u32,
    clock: Clock,
    scan: Publisher<LaserScan>,
    list: Publisher<Things>,
    markers: Publisher<MarkerArray>,
    status: Publisher<DiagnosticStatus>,
    logger: Logger,
}

fn time(t: f64) -> Time {
    let whole = t.floor();
    Time {
        sec: whole as i32,
        nanosec: ((t - whole) * 1e9) as u32,
    }
}

impl State {
    fn now(&self) -> f64 {
        self.clock.now().nsec as f64 * 1e-9
    }

    fn car(&self, now: f64) -> Option<CarNow> {
        let (x, y, yaw, stamp) = self.global?;
        Some(CarNow {
            x,
            y,
            yaw,
            speed: self.speed,
            age: now - stamp,
        })
    }

    /// Every 0.1 s: the scan, the list, the markers; the status on a change or each 1 s.
    fn tick(&mut self) {
        let now = self.now();
        let lost = now - self.bodies_time > LINK_LOST;
        let bodies = if lost {
            Vec::new()
        } else {
            self.bodies.clone()
        };
        let car = self.car(now);
        let inside = match car {
            Some(car) => self.things.update(&bodies, &car),
            None => Vec::new(),
        };
        let stamp = time(now);
        // The scan: only with a fresh pose. Silent otherwise: the stop zone stops the car.
        if let Some(ranges) = car.as_ref().and_then(|car| scan(&inside, car)) {
            let step = std::f64::consts::TAU / RAYS as f64;
            let _ = self.scan.publish(LaserScan {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: "base_link".into(),
                },
                angle_min: (-std::f64::consts::PI) as f32,
                angle_max: (-std::f64::consts::PI + step * (RAYS as f64 - 1.0)) as f32,
                angle_increment: step as f32,
                time_increment: 0.0,
                scan_time: 0.1,
                range_min: 0.0,
                range_max: peer_core::things::RANGE_MAX as f32,
                ranges,
                intensities: Vec::new(),
            });
        }
        self.publish_list(&inside, &stamp);
        self.publish_markers(&inside, &stamp);
        let words = if !self.things.is_on() {
            "off".to_owned()
        } else if lost {
            "link lost".to_owned()
        } else {
            count_words(&inside)
        };
        let mut values = vec![
            KeyValue {
                key: "on".into(),
                value: self.things.is_on().to_string(),
            },
            KeyValue {
                key: "inside".into(),
                value: inside.len().to_string(),
            },
        ];
        for (id, why) in self.things.waiting() {
            values.push(KeyValue {
                key: id.clone(),
                value: why.to_string(),
            });
        }
        if !self.said.is_empty() {
            values.push(KeyValue {
                key: "switch".into(),
                value: self.said.clone(),
            });
        }
        let text = format!("{words} {values:?}");
        self.status_tick += 1;
        if text != self.last_status || self.status_tick >= 10 {
            self.status_tick = 0;
            self.last_status = text;
            let level = if self.things.is_on() && lost {
                DiagnosticStatus::WARN
            } else {
                DiagnosticStatus::OK
            };
            let _ = self.status.publish(DiagnosticStatus {
                level,
                name: "virtual_things".into(),
                message: format!("VIRTUAL: {words}"),
                hardware_id: String::new(),
                values,
            });
        }
    }

    /// `/world/virtual/things`: in odom, by the local pose.
    fn publish_list(&self, inside: &[Inside], stamp: &Time) {
        let Some((ox, oy, oyaw)) = self.local else {
            return;
        };
        let (s, c) = oyaw.sin_cos();
        let things = inside
            .iter()
            .map(|i| Thing {
                id: i.number,
                kind: kind_word(i.body.kind).into(),
                x: (ox + c * i.x - s * i.y) as f32,
                y: (oy + s * i.x + c * i.y) as f32,
                vx: (c * i.vx - s * i.vy) as f32,
                vy: (s * i.vx + c * i.vy) as f32,
                length: i.body.size.length as f32,
                width: i.body.size.width as f32,
                height: i.body.size.height as f32,
                position_sigma: 0.0,
                confidence: 1.0,
                last_seen: stamp.clone(),
                seen: 1,
                ..Default::default()
            })
            .collect();
        let _ = self.list.publish(Things {
            header: Header {
                stamp: stamp.clone(),
                frame_id: "odom".into(),
            },
            things,
        });
    }

    /// `/world/virtual/markers`: a DELETEALL, then each thing in purple with its kind.
    fn publish_markers(&self, inside: &[Inside], stamp: &Time) {
        let header = Header {
            stamp: stamp.clone(),
            frame_id: "map".into(),
        };
        let mut markers = vec![Marker {
            action: Marker::DELETEALL,
            ..Default::default()
        }];
        for (k, i) in inside.iter().enumerate() {
            let b = &i.body;
            let st = &b.state;
            let id = i32::try_from(k).unwrap_or(i32::MAX);
            let shape = match b.shape {
                peer_core::body::Shape::Cylinder => Marker::CYLINDER,
                peer_core::body::Shape::Box => Marker::CUBE,
            };
            markers.push(Marker {
                header: header.clone(),
                ns: "virtual".into(),
                id,
                type_: shape,
                action: Marker::ADD,
                pose: pose(st.x, st.y, st.z + b.size.height / 2.0, st.yaw),
                scale: Vector3 {
                    x: b.size.length,
                    y: b.size.width,
                    z: b.size.height,
                },
                color: PURPLE,
                ..Default::default()
            });
            markers.push(Marker {
                header: header.clone(),
                ns: "virtual_words".into(),
                id,
                type_: Marker::TEXT_VIEW_FACING,
                action: Marker::ADD,
                pose: pose(st.x, st.y, st.z + b.size.height + 0.4, 0.0),
                scale: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.4,
                },
                color: PURPLE,
                text: format!("VIRTUAL {}", kind_word(b.kind)),
                ..Default::default()
            });
        }
        let _ = self.markers.publish(MarkerArray { markers });
    }
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("virtual_things")?;
    let watch = Watch::new(&node)?;
    let number = |name: &str, default: f64| -> Result<f64> {
        Ok(node
            .declare_parameter(name)
            .default(default)
            .read_only()?
            .keep())
    };
    let car = Car {
        shape: CarShape {
            size: Size {
                length: number("length", 2.121)?,
                width: number("width", 1.015)?,
                height: number("height", 1.72)?,
            },
            rear_overhang: number("rear_overhang", 0.40)?,
        },
        braking: number("braking", 2.0)?,
    };
    let start_on: bool = node
        .declare_parameter("start_on")
        .default(true)
        .read_only()?
        .keep();
    let state = State {
        things: VirtualThings::new(car, start_on),
        bodies: Vec::new(),
        bodies_time: f64::NEG_INFINITY,
        global: None,
        local: None,
        speed: 0.0,
        said: String::new(),
        last_status: String::new(),
        status_tick: 0,
        clock: node.get_clock(),
        scan: node.create_publisher("/safety/virtual/scan")?,
        list: node.create_publisher("/world/virtual/things")?,
        markers: node.create_publisher("/world/virtual/markers")?,
        status: node.create_publisher(
            "/system/virtual_things"
                .keep_last(1)
                .reliable()
                .transient_local(),
        )?,
        logger: node.logger().clone(),
    };
    let worker = node.create_worker(state);
    let _bodies = worker.create_subscription(
        "/world/virtual/bodies",
        watch.worker_sub("/world/virtual/bodies", |s: &mut State, m: Bodies| {
            s.bodies = m.bodies.iter().map(body_from).collect();
            s.bodies_time = s.now();
        }),
    )?;
    let _global = worker.create_subscription(
        "/localization/odom/global",
        watch.worker_sub("/localization/odom/global", |s: &mut State, m: Odometry| {
            let p = &m.pose.pose;
            s.global = Some((
                p.position.x,
                p.position.y,
                yaw_of(&p.orientation),
                seconds(&m.header.stamp).0,
            ));
        }),
    )?;
    let _local = worker.create_subscription(
        "/localization/odom/local",
        watch.worker_sub("/localization/odom/local", |s: &mut State, m: Odometry| {
            let p = &m.pose.pose;
            s.local = Some((p.position.x, p.position.y, yaw_of(&p.orientation)));
            s.speed = m.twist.twist.linear.x;
        }),
    )?;
    let _switch = worker.create_service::<SetBool, _>(
        "/world/virtual/switch",
        |s: &mut State, request: SetBool_Request| {
            let (success, message) = match s.things.switch(request.data, s.speed) {
                Ok(()) => {
                    let words = if request.data { "on" } else { "off" };
                    log_info!(&s.logger, "virtual things {words}");
                    (true, format!("virtual things {words}"))
                }
                Err(refused) => {
                    log_warn!(&s.logger, "virtual things on refused: {refused}");
                    (false, refused.to_string())
                }
            };
            s.said = message.clone();
            SetBool_Response { success, message }
        },
    )?;
    let _tick = worker.create_timer_repeating(
        Duration::from_millis(100).car_time(&node),
        watch.worker_timer("tick", Duration::from_millis(100), |s: &mut State| {
            s.tick();
        }),
    )?;
    log_info!(
        node.logger(),
        "virtual_things: {} (they only add caution)",
        if start_on { "on" } else { "off" }
    );
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

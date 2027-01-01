//! world_hints: tells the other vehicles what this one sees, and shows it what they see
//! (`docs/designs/2026-12-28_hints-between-vehicles.md`; `hints:=true`, off by default).
//!
//! **A hint is shown. It never moves or stops the car.** This node publishes nothing that
//! plans, steers or stops, and silence never means "clear".
//!
//! | Degree | Who saw it | Here |
//! |---|---|---|
//! | 1st | my own sensors | told to the others, never shown as a warning |
//! | 2nd | somebody I hear | a warning; passed on once |
//! | 3rd | somebody they heard | a fainter warning; passed on no further |
//!
//! Two ROS contexts in one process, as `world_link`, which must run beside it: that one says
//! who we are on `/world/peers` (the same `peer`), so the others know our map and clock.
//!
//! Private context, node `world_hints`:
//!
//! Subscribes  `things_topic` (aav_interfaces/Things): /world/things; a drone: world/people
//!             `global_topic` (nav_msgs/Odometry): the car on the map. Empty: the things are
//!             on the map already (a drone's), and neither place is read
//!             `local_topic` (nav_msgs/Odometry): the car in the things' frame (odom)
//!             /world/virtual/bodies (aav_interfaces/Bodies): the others' own places
//!             /clock (rosgraph_msgs/Clock), with `sim_time`
//!             `lidar_topic` (sensor_msgs/PointCloud2, lidar_link): where it sees past a
//!             warning's place, the warning fades; it never goes. Empty: none does
//! Publishes   /world/warnings (aav_interfaces/Warnings), 5 Hz, map: what others see and I don't
//!             /system/world_hints (diagnostic_msgs/DiagnosticStatus), 1 Hz
//!
//! World context, node `world_hints`:
//!
//! Subscribes  /world/hints (aav_interfaces/Hints), /world/peers (aav_interfaces/PeerInfo)
//! Publishes   /world/hints: what I see, and what I was told first-hand, 5 Hz, wall stamps
//!
//! Serves nothing. Calls nothing. The logic is `peer-core` (`hints`, `telling`, `table`).
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/world_hints/health (DiagnosticArray, 1 Hz).

use std::{
    collections::VecDeque,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, MutexGuard, PoisonError,
    },
    thread,
    time::Duration,
};

use anyhow::{anyhow, Result};
use cloud_view::{CloudView, Field};
use peer_core::body::{BodyKind, Seconds, Size};
use peer_core::hints::{HintBook, Warning};
use peer_core::link::{wall_stamp, OwnKind};
use peer_core::looking::{Look, Looking, Mount, Sweep};
use peer_core::map_id::{Datum, MapId};
use peer_core::table::{Accept, Refusal, Rules, Table};
use peer_core::telling::{to_show, view, OntoMap, Planar, Sighting, View};
use peer_node::{
    bodies_qos, discovery, hint_from, hint_msg, list, note_from, peers_qos, seconds, time, wall,
    warning_msg, world_plan, yaw_of, WORLD_HINTS, WORLD_PEERS,
};
use rclrs::*;
use ros_env::aav_interfaces::msg::{Bodies, Hints, PeerInfo, Things, Warnings};
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::rosgraph_msgs::msg::Clock;
use ros_env::sensor_msgs::msg::PointCloud2;
use ros_env::std_msgs::msg::Header;
use watch_rclrs::Watch;

/// `/world/hints` and `/world/warnings` at 5 Hz.
const TICK: Duration = Duration::from_millis(200);
/// Every how many ticks the status goes out.
const STATUS_EVERY: u64 = 5;
/// s: our own place older than this is not known: nothing is told, for it would be put in
/// the wrong place.
const OWN_STALE: f64 = 0.5;
/// s: the others' bodies older than this are not counted.
const BODIES_STALE: f64 = 1.0;
/// s: how long our own places are kept, for the lidar's turn that comes after them.
const PLACES_KEPT: f64 = 1.0;
/// s: a place this near the lidar's turn is where it was made.
const SAME_MOMENT: f64 = 0.06;

struct Params {
    peer: ReadOnlyParameter<Arc<str>>,
    car_kind: ReadOnlyParameter<Arc<str>>,
    sim_time: ReadOnlyParameter<bool>,
    things_topic: ReadOnlyParameter<Arc<str>>,
    global_topic: ReadOnlyParameter<Arc<str>>,
    local_topic: ReadOnlyParameter<Arc<str>>,
    lidar_topic: ReadOnlyParameter<Arc<str>>,
    lidar_xyz: ReadOnlyParameter<Arc<[f64]>>,
    lidar_rpy: ReadOnlyParameter<Arc<[f64]>>,
    length: ReadOnlyParameter<f64>,
    rear_overhang: ReadOnlyParameter<f64>,
    datum_lat: ReadOnlyParameter<f64>,
    datum_lon: ReadOnlyParameter<f64>,
    map_id: ReadOnlyParameter<Arc<str>>,
    world_domain: ReadOnlyParameter<i64>,
    world_range: ReadOnlyParameter<Arc<str>>,
    world_peers: ReadOnlyParameter<Arc<str>>,
    accept: ReadOnlyParameter<Arc<str>>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let text = |name: &str, default: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(default))
                .read_only()?)
        };
        let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        };
        let three = |name: &str| -> Result<ReadOnlyParameter<Arc<[f64]>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from([0.0; 3]))
                .read_only()?)
        };
        Ok(Self {
            peer: text("peer", "")?,
            car_kind: text("car_kind", "virtual")?,
            sim_time: node
                .declare_parameter("sim_time")
                .default(true)
                .read_only()?,
            things_topic: text("things_topic", "/world/things")?,
            global_topic: text("global_topic", "/localization/odom/global")?,
            local_topic: text("local_topic", "/localization/odom/local")?,
            lidar_topic: text("lidar_topic", "")?,
            lidar_xyz: three("lidar_xyz")?,
            lidar_rpy: three("lidar_rpy")?,
            length: number("length", 2.121)?,
            rear_overhang: number("rear_overhang", 0.40)?,
            datum_lat: number("datum_lat", 0.0)?,
            datum_lon: number("datum_lon", 0.0)?,
            map_id: text("map_id", "")?,
            world_domain: node
                .declare_parameter("world_domain")
                .default(101)
                .read_only()?,
            world_range: text("world_range", "SUBNET")?,
            world_peers: text("world_peers", "")?,
            accept: text("accept", "")?,
        })
    }
}

/// Three numbers of a parameter, or why not.
fn xyz(name: &str, values: &[f64]) -> Result<[f64; 3]> {
    values
        .try_into()
        .map_err(|_| anyhow!("{name}: three numbers, not {values:?}"))
}

/// Something heard, and when (our wall clock).
type Heard<T> = Option<(T, Seconds)>;

struct Shared {
    table: Table,
    book: HintBook,
    /// What this vehicle sees, stamped with the wall clock.
    things: Vec<Sighting>,
    /// Where we are in the things' frame.
    own: Heard<Planar>,
    /// Where we are on the map, how unsure (m, rad).
    map: Heard<(Planar, f64, f64)>,
    /// The same of the last second, each with its own stamp.
    places: VecDeque<(Seconds, (Planar, f64, f64))>,
    /// The lidar's newest turn and its stamp, until it is looked through.
    sweep: Option<(Seconds, Sweep)>,
    looking: Looking,
    /// The other vehicles of the world (x, y).
    vehicles: Heard<Vec<(f64, f64)>>,
    /// The sim's clock: (sim now, wall when heard).
    sim_now: Heard<Seconds>,
    refused: u64,
    why: String,
}

impl Shared {
    fn refuse(&mut self, sender: &str, why: String) {
        self.refused += 1;
        self.why = format!("{sender}: {why}");
    }

    /// The way onto the map, while our own place is known.
    fn onto_map(&self, things_on_map: bool, now: Seconds) -> Option<OntoMap> {
        if things_on_map {
            // The list has the vehicle's own doubt in it already.
            return Some(OntoMap::SAME);
        }
        let fresh = |at: Seconds| now.0 - at.0 <= OWN_STALE;
        let (map, sigma, heading_sigma) = self.map.filter(|(_, at)| fresh(*at))?.0;
        let own = self.own.filter(|(_, at)| fresh(*at))?.0;
        Some(OntoMap {
            own,
            map,
            sigma,
            heading_sigma,
        })
    }

    /// Fade what my own lidar sees past. A turn is looked through once, from where the car
    /// was when it was made; until that place is known it waits. A place that comes with no
    /// doubt at all doesn't say how sure it is: then nothing fades.
    fn fade(&mut self, warnings: &mut [Warning], now: Seconds) {
        let from = self.sweep.as_ref().and_then(|(at, _)| {
            let off = |t: &Seconds| (t.0 - at.0).abs();
            self.places
                .iter()
                .min_by(|a, b| off(&a.0).total_cmp(&off(&b.0)))
                .filter(|(t, (_, sigma, _))| off(t) <= SAME_MOMENT && *sigma > 0.0)
                .map(|(_, place)| *place)
        });
        let from = from.and_then(|place| self.sweep.take().map(|(_, sweep)| (sweep, place)));
        let look = from.map(|(sweep, (car, sigma, heading))| {
            move |w: &Warning| -> Look { sweep.look(w, &car, sigma, heading) }
        });
        self.looking.fade(warnings, look, now);
    }

    /// Every vehicle of the world: the others, and this one (its middle `ahead` of its axle).
    fn vehicles(&self, ahead: f64, now: Seconds) -> Vec<(f64, f64)> {
        let mut all = self
            .vehicles
            .as_ref()
            .filter(|(_, at)| now.0 - at.0 <= BODIES_STALE)
            .map(|(v, _)| v.clone())
            .unwrap_or_default();
        if let Some(((p, ..), _)) = self.map {
            let (s, c) = p.yaw.sin_cos();
            all.push((p.x + ahead * c, p.y + ahead * s));
        }
        all
    }
}

fn lock(shared: &Mutex<Shared>) -> MutexGuard<'_, Shared> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Who we are and how we work, for the loop.
struct Me {
    peer: String,
    sim_time: bool,
    things_on_map: bool,
    ahead: f64,
}

struct Out {
    hints: Publisher<Hints>,
    warnings: Publisher<Warnings>,
    status: Publisher<DiagnosticStatus>,
}

fn planar(m: &Odometry) -> Planar {
    let p = &m.pose.pose;
    Planar {
        x: p.position.x,
        y: p.position.y,
        yaw: yaw_of(&p.orientation),
    }
}

/// A variance as one sigma; one that makes no sense is none.
fn sigma(variance: f64) -> f64 {
    if variance.is_finite() {
        variance.max(0.0).sqrt()
    } else {
        0.0
    }
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut private = context.create_basic_executor();
    let node = private.create_node("world_hints")?;
    // Kept while the node spins, so `ros2 param` sees them (issue 720).
    let p = Params::declare(&node)?;
    let peer = p.peer.get().to_string();
    let own: OwnKind = p.car_kind.get().parse()?;
    let sim_time = p.sim_time.get();
    let things_topic = p.things_topic.get();
    let global_topic = p.global_topic.get();
    let local_topic = p.local_topic.get();
    let lidar_topic = p.lidar_topic.get();
    let mount = Mount::new(
        xyz("lidar_xyz", &p.lidar_xyz.get())?,
        xyz("lidar_rpy", &p.lidar_rpy.get())?,
    );
    let ahead = p.length.get() / 2.0 - p.rear_overhang.get();
    let datum = Datum {
        lat: p.datum_lat.get(),
        lon: p.datum_lon.get(),
    };
    let watch = Watch::new(&node)?;
    if !peer.contains('/') {
        return Err(anyhow!(
            "peer:={peer:?}: '<computer>/<name>', the same as world_link's"
        ));
    }
    // As world_link (DQ3): the real car hears only its allow-list; a virtual one, everyone.
    let accept = if own.is_real() {
        Accept::Only(list(&p.accept.get()))
    } else {
        Accept::Everyone
    };
    let shared = Arc::new(Mutex::new(Shared {
        table: Table::new(Rules {
            own_peer: peer.clone(),
            datum,
            map_id: MapId::parse(&p.map_id.get()),
            accept,
        }),
        book: HintBook::new(&peer),
        things: Vec::new(),
        own: None,
        map: None,
        places: VecDeque::new(),
        sweep: None,
        looking: Looking::default(),
        vehicles: None,
        sim_now: None,
        refused: 0,
        why: String::new(),
    }));
    let me = Me {
        peer: peer.clone(),
        sim_time,
        things_on_map: global_topic.is_empty(),
        ahead,
    };

    let domain = u8::try_from(p.world_domain.get()).map_err(|_| anyhow!("world_domain"))?;
    let plan = world_plan(
        domain,
        discovery(&p.world_range.get())?,
        list(&p.world_peers.get()),
    )?;
    let world_context = world_ros::open_context(&plan)?;
    let mut world = world_context.create_basic_executor();
    let world_node = world_ros::plan_node(&world, &plan, "world_hints")?;

    // Private side.
    let s = Arc::clone(&shared);
    let _things = node.create_subscription(
        things_topic.as_ref().best_effort(),
        watch.sub(&things_topic, move |m: Things| {
            let now = wall();
            let mut s = lock(&s);
            let clock = s.sim_now;
            let when = |stamp: Seconds| match (sim_time, clock) {
                (false, _) => Some(stamp),
                (true, Some((sim, heard))) => {
                    let sim = Seconds(sim.0 + (now.0 - heard.0).min(0.1));
                    Some(wall_stamp(stamp, sim, now))
                }
                (true, None) => None,
            };
            s.things = m
                .things
                .iter()
                .filter_map(|t| {
                    let name = if t.kind == "unknown" {
                        &t.named
                    } else {
                        &t.kind
                    };
                    Some(Sighting {
                        number: t.id,
                        name: name.clone(),
                        x: f64::from(t.x),
                        y: f64::from(t.y),
                        vx: f64::from(t.vx),
                        vy: f64::from(t.vy),
                        size: Size {
                            length: f64::from(t.length),
                            width: f64::from(t.width),
                            height: f64::from(t.height),
                        },
                        sigma: f64::from(t.position_sigma),
                        confidence: f64::from(t.confidence),
                        last_seen: when(seconds(&t.last_seen))?,
                        moved: t.moved,
                    })
                })
                .collect();
        }),
    )?;
    let s = Arc::clone(&shared);
    let _global = if global_topic.is_empty() {
        None
    } else {
        Some(node.create_subscription(
            global_topic.as_ref().best_effort(),
            watch.sub(&global_topic, move |m: Odometry| {
                let c = &m.pose.covariance;
                let place = sigma(c[0].max(c[7]));
                let here = (planar(&m), place, sigma(c[35]));
                let stamp = seconds(&m.header.stamp);
                let mut s = lock(&s);
                s.map = Some((here, wall()));
                s.places
                    .retain(|(t, _)| (0.0..PLACES_KEPT).contains(&(stamp.0 - t.0)));
                s.places.push_back((stamp, here));
            }),
        )?)
    };
    let s = Arc::clone(&shared);
    let _local = if global_topic.is_empty() {
        None
    } else {
        Some(node.create_subscription(
            local_topic.as_ref().best_effort(),
            watch.sub(&local_topic, move |m: Odometry| {
                lock(&s).own = Some((planar(&m), wall()));
            }),
        )?)
    };
    let s = Arc::clone(&shared);
    let _lidar = if lidar_topic.is_empty() {
        None
    } else {
        Some(node.create_subscription(
            lidar_topic.as_ref().keep_last(1).best_effort(),
            watch.sub(&lidar_topic, move |m: PointCloud2| {
                // Nobody told us anything: nothing to look at.
                if lock(&s).book.is_empty() {
                    return;
                }
                let sweep = match xyz_of(&m) {
                    Ok(points) => Sweep::new(&mount, points.into_iter()),
                    Err(why) => return lock(&s).refuse("the lidar", why.to_string()),
                };
                lock(&s).sweep = Some((seconds(&m.header.stamp), sweep));
            }),
        )?)
    };
    let s = Arc::clone(&shared);
    let _bodies = node.create_subscription(
        "/world/virtual/bodies",
        watch.sub("/world/virtual/bodies", move |m: Bodies| {
            let vehicles = m
                .bodies
                .iter()
                .filter(|b| matches!(BodyKind::from_code(b.kind), BodyKind::Car | BodyKind::Drone))
                .map(|b| (b.pose.position.x, b.pose.position.y))
                .collect();
            lock(&s).vehicles = Some((vehicles, wall()));
        }),
    )?;
    let s = Arc::clone(&shared);
    let _clock = if sim_time {
        Some(node.create_subscription(
            "/clock".best_effort(),
            watch.sub("/clock", move |m: Clock| {
                lock(&s).sim_now = Some((seconds(&m.clock), wall()));
            }),
        )?)
    } else {
        None
    };

    // World side.
    let s = Arc::clone(&shared);
    let _notes_in = world_node.create_subscription(
        peers_qos(WORLD_PEERS),
        watch.sub(WORLD_PEERS, move |m: PeerInfo| {
            // Why a peer is refused, world_link says.
            let _ = lock(&s).table.hear_note(note_from(&m), wall());
        }),
    )?;
    let s = Arc::clone(&shared);
    let _hints_in = world_node.create_subscription(
        bodies_qos(WORLD_HINTS),
        watch.sub(WORLD_HINTS, move |m: Hints| hear(&mut lock(&s), &m)),
    )?;
    let out = Out {
        hints: world_node.create_publisher(bodies_qos(WORLD_HINTS))?,
        warnings: node.create_publisher("/world/warnings")?,
        status: node.create_publisher("/system/world_hints")?,
    };
    log_info!(
        node.logger(),
        "world_hints: {peer} tells what it sees on {things_topic}, on the world domain \
         {domain} ({:?}). What it hears is shown, never driven on",
        plan.discovery
    );

    let stop = Arc::new(AtomicBool::new(false));
    let world_commands = Arc::clone(world.commands());
    let world_thread = thread::Builder::new().name("world".into()).spawn(move || {
        let _context = world_context;
        let _node = world_node;
        for e in world.spin(SpinOptions::default()) {
            eprintln!("world_hints: world domain: {e}");
        }
    })?;
    let looping = {
        let (shared, stop) = (Arc::clone(&shared), Arc::clone(&stop));
        thread::Builder::new()
            .name("world_hints".into())
            .spawn(move || run(&me, &shared, &out, &stop))?
    };
    let commands = Arc::clone(private.commands());
    let (halting, world_halt) = (Arc::clone(&stop), Arc::clone(&world_commands));
    ctrlc::set_handler(move || {
        halting.store(true, Ordering::Relaxed);
        commands.halt_spinning();
        world_halt.halt_spinning();
    })?;
    private.spin(SpinOptions::default()).first_error()?;
    stop.store(true, Ordering::Relaxed);
    let looped = looping.join();
    world_commands.halt_spinning();
    let _ = world_thread.join();
    looped.map_err(|_| anyhow!("the loop panicked"))
}

/// One peer's hints: the peer judged as `world_link` judges it, then each hint by the book.
fn hear(s: &mut Shared, m: &Hints) {
    let now = wall();
    let ahead = match s.table.admit(&m.peer, seconds(&m.stamp), now) {
        Ok(ahead) => ahead,
        Err(Refusal::OwnPeer) => return,
        Err(why) => return s.refuse(&m.peer, why.to_string()),
    };
    for hint in &m.hints {
        let Some(hint) = hint_from(hint, ahead) else {
            s.refuse(&m.peer, "passed on too often".into());
            continue;
        };
        match s.book.hear(&m.peer, hint, now) {
            // What I saw, told back to me: expected, not a fault.
            Ok(()) | Err(peer_core::hints::Refusal::MyOwn) => {}
            Err(why) => s.refuse(&m.peer, format!("{why:?}")),
        }
    }
}

/// The loop, 5 times a second: tell, show, and once a second say how it goes.
fn run(me: &Me, shared: &Mutex<Shared>, out: &Out, stop: &AtomicBool) {
    let mut tick: u64 = 0;
    while !stop.load(Ordering::Relaxed) {
        let now = wall();
        let (hints, warnings, stamp, status) = {
            let mut s = lock(shared);
            s.table.forget(now);
            s.book.forget(now);
            let vehicles = s.vehicles(me.ahead, now);
            let onto_map = s.onto_map(me.things_on_map, now);
            let seen = onto_map.map_or_else(View::default, |onto| {
                view(&me.peer, &onto, &s.things, &vehicles, now)
            });
            let mut shown = to_show(&s.book, &seen.mine, &vehicles, now);
            s.fade(&mut shown, now);
            let told = seen.told.len();
            let mut hints = seen.told;
            hints.extend(s.book.pass_on(now));
            let stamp = if me.sim_time {
                s.sim_now
                    .map(|(sim, heard)| Seconds(sim.0 + (now.0 - heard.0).min(0.1)))
            } else {
                Some(now)
            };
            let status = tick.is_multiple_of(STATUS_EVERY).then(|| {
                status(
                    &s,
                    onto_map.is_some(),
                    told,
                    hints.len() - told,
                    shown.len(),
                )
            });
            (hints, shown, stamp, status)
        };
        let _ = out.hints.publish(Hints {
            stamp: time(now),
            peer: me.peer.clone(),
            hints: hints.iter().map(hint_msg).collect(),
        });
        // No sim clock yet: nothing to stamp with, so nothing shown.
        if let Some(stamp) = stamp {
            let _ = out.warnings.publish(Warnings {
                header: Header {
                    stamp: time(stamp),
                    frame_id: "map".into(),
                },
                warnings: warnings.iter().map(warning_msg).collect(),
            });
        }
        if let Some(status) = status {
            let _ = out.status.publish(status);
        }
        tick += 1;
        thread::sleep(TICK);
    }
}

/// A cloud's points.
fn xyz_of(m: &PointCloud2) -> Result<Vec<[f64; 3]>> {
    let cloud = CloudView {
        fields: m
            .fields
            .iter()
            .map(|f| Field {
                name: f.name.as_str(),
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
    };
    Ok(cloud_view::xyz(&cloud)?.collect())
}

fn status(s: &Shared, placed: bool, told: usize, passed: usize, shown: usize) -> DiagnosticStatus {
    let pair = |key: &str, value: String| KeyValue {
        key: key.into(),
        value,
    };
    DiagnosticStatus {
        level: if placed {
            DiagnosticStatus::OK
        } else {
            DiagnosticStatus::WARN
        },
        name: "world_hints".into(),
        message: if placed {
            format!("telling {told}, passing on {passed}, showing {shown}")
        } else {
            "my own place isn't known: telling nothing".into()
        },
        hardware_id: String::new(),
        values: vec![
            pair("telling", told.to_string()),
            pair("passing on", passed.to_string()),
            pair("showing", shown.to_string()),
            pair("refused", s.refused.to_string()),
            pair("last refused", s.why.clone()),
        ],
    }
}

//! What the page shows, as one JSON snapshot: built from the panel's state (panel-core,
//! the same rules as `hw_panel`'s GRAPHS page) and the ROS tab's rows. No ROS here.
//!
//! Times are seconds before now (0 = now, -60 = a minute ago), so the page needs no clock.

use std::{collections::HashMap, time::Instant};

use hud_core::{gps::FixKind, health::Health};
use panel_core::{
    config::{PanelConfig, Topic},
    easter_egg,
    graphs::{Channel, Esp32Line, Hop, Line, Point},
    state::{Esp32Link, PanelState, Row as PanelRow},
};
use serde::Serialize;

use crate::{
    contract,
    nodes::{self, FixFacts, Heard, LinkFacts, TopicFacts},
};

/// Points in a line, at most: the page draws 60 s, so one point per 0.1 s is plenty.
const MAX_POINTS: usize = 600;

/// Everything the page shows.
#[derive(Debug, Clone, Serialize)]
pub struct Snapshot {
    /// What `/system/source` says: REAL, SIM, BENCH, REPLAY, STANDS, UNKNOWN.
    pub source: String,
    /// The e-stop: `/safety/estop`, or the stop `/vehicle/status` reports (a button on the
    /// car, the watchdog). `None` until either is heard.
    pub estop: Option<bool>,
    /// The car stands and nothing warns: the little robot may show (`web/robot.js`).
    pub calm: bool,
    /// The Car tab: each sensor and actuator.
    pub rows: Vec<CarRow>,
    /// The Hops tab: each hop's verdict.
    pub hops: Vec<HopRow>,
    /// The Hops tab: the three channels' graphs.
    pub graphs: Vec<Graph>,
    /// The counts that prove the wire.
    pub counts: Counts,
    /// The delays between hops, where commands pair one to one.
    pub delays: Delays,
    /// The ESP32's WebSocket: off, connecting, connected or lost.
    pub esp32: String,
    /// The ROS tab.
    pub ros: Ros,
    /// The NODES view.
    pub nodes: nodes::Nodes,
}

/// The snapshot and the Drive tab, as the page reads them.
#[derive(Debug, Clone, Serialize)]
pub struct WithDrive {
    /// Everything the read-only tabs show.
    #[serde(flatten)]
    pub snapshot: Snapshot,
    /// The Drive tab.
    pub drive: crate::drive::DriveView,
    /// The Parts tab.
    pub parts: crate::parts::PartsView,
    /// Which car this is (the car picker; the screens in the browser, step 2).
    pub car: PageCar,
    /// The Places tab's Lab page (`--lab`), else null.
    pub lab: Option<crate::lab::LabView>,
    /// Its Monitor: the things as pills, what the car would do.
    pub monitor: Option<crate::lab::MonitorView>,
    /// The Places tab's Hall, Lot and Campus (`--places`), else null.
    pub places: Option<crate::places::PlacesView>,
}

/// Which car a snapshot is of.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct PageCar {
    /// Its id (`61`).
    pub id: String,
    /// Its domain.
    pub domain: u8,
    /// The page's own car: Drive and the Parts swaps only there.
    pub own: bool,
}

/// One sensor or actuator.
#[derive(Debug, Clone, Serialize)]
pub struct CarRow {
    /// Its name.
    pub name: &'static str,
    /// OK, STALE or NEVER.
    pub health: &'static str,
    /// Seconds since it was heard.
    pub age_s: Option<f64>,
    /// Messages a second.
    pub rate_hz: Option<f64>,
    /// Its numbers, as hw_panel writes them.
    pub detail: String,
}

/// One hop.
#[derive(Debug, Clone, Serialize)]
pub struct HopRow {
    /// ego, mux, Pi wrote, ESP32 got.
    pub hop: &'static str,
    /// OK, DIFFERENT, STALE, NO DATA, NOT TESTED.
    pub verdict: &'static str,
    /// Why, in words.
    pub why: String,
}

/// One channel: what ROS asked (its units), and what went on the wire (the frame's -1..1).
#[derive(Debug, Clone, Serialize)]
pub struct Graph {
    /// steering, brake, throttle.
    pub channel: &'static str,
    /// rad or m/s.
    pub asked_unit: &'static str,
    /// ego's command: [seconds, value, gap before].
    pub ego: Vec<(f64, f64, bool)>,
    /// The mux's.
    pub mux: Vec<(f64, f64, bool)>,
    /// What the Pi (CORTEX) wrote.
    pub pi: Vec<(f64, f64, bool)>,
    /// What the ESP32 got (or drives, without its status lines: see `esp32_from`).
    pub esp32: Vec<(f64, f64, bool)>,
    /// "received", "uplink output" or none.
    pub esp32_from: Option<&'static str>,
}

/// A delay between two hops, ms, as this computer heard both.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Delay {
    /// The median.
    pub median_ms: f64,
    /// The least.
    pub low_ms: f64,
    /// The most.
    pub high_ms: f64,
    /// How many commands were paired.
    pub count: usize,
}

/// The delays the page shows.
#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct Delays {
    /// ego to the output mux (by stamp).
    pub ego_to_mux: Option<Delay>,
    /// What CORTEX wrote to what the ESP32 got (by counter and check; version 2 frames).
    pub pi_to_esp32: Option<Delay>,
}

/// The status strip's counts.
#[derive(Debug, Clone, Default, Serialize)]
pub struct Counts {
    /// The Pi's frames written since its bridge started.
    pub pi_written: Option<u32>,
    /// The Pi's failed writes.
    pub pi_failed: Option<u32>,
    /// The ESP32's frames counted, bad, skipped, repeated (since boot).
    pub esp32_frames: Option<u32>,
    pub esp32_bad: Option<u32>,
    pub esp32_skipped: Option<u32>,
    pub esp32_repeats: Option<u32>,
    /// The uplink's frames, lost, bad, and whether fresh.
    pub uplink_frames: Option<u32>,
    pub uplink_lost: Option<u32>,
    pub uplink_bad: Option<u32>,
    pub uplink_fresh: Option<bool>,
    /// Status lines that never came.
    pub lines_lost: u64,
    /// The board restarted in the last minute.
    pub restarted: bool,
}

/// The ROS tab.
#[derive(Debug, Clone, Default, Serialize)]
pub struct Ros {
    /// The profile judged against.
    pub profile: String,
    /// Whether the graph has been read yet.
    pub read: bool,
    /// Every row, the problems first.
    pub rows: Vec<contract::Row>,
    /// How many are problems.
    pub problems: usize,
    /// How many the profile needs live, and how many are.
    pub needed: usize,
    pub needed_live: usize,
}

impl Ros {
    /// The rows for `profile`; `seen` None: not read yet.
    #[cfg_attr(not(feature = "ros"), allow(dead_code))]
    #[must_use]
    pub fn judge(
        contract: &contract::Contract,
        profile: &str,
        seen: Option<&[contract::Seen]>,
    ) -> Self {
        let Some(seen) = seen else {
            return Self {
                profile: profile.to_owned(),
                ..Self::default()
            };
        };
        let rows = contract.judge(profile, seen);
        Self {
            profile: profile.to_owned(),
            read: true,
            problems: rows.iter().filter(|r| r.verdict.is_problem()).count(),
            needed: rows.iter().filter(|r| r.needed).count(),
            needed_live: rows
                .iter()
                .filter(|r| r.needed && r.verdict == contract::Verdict::Live)
                .count(),
            rows,
        }
    }
}

/// The rows of the Car tab, top to bottom.
const CAR_ROWS: [PanelRow; 12] = [
    PanelRow::Imu,
    PanelRow::Wheels,
    PanelRow::Gps,
    PanelRow::Lidar,
    PanelRow::Radar,
    PanelRow::Camera,
    PanelRow::Battery,
    PanelRow::Vehicle,
    PanelRow::Steering,
    PanelRow::Throttle,
    PanelRow::Brake,
    PanelRow::Mux,
];

/// The panel's rows and the topic each listens to: the streams. Not the mux's command,
/// which is quiet while nobody drives (never heard is no trouble there).
const ROW_TOPICS: [(PanelRow, Topic); 11] = [
    (PanelRow::Imu, Topic::Imu),
    (PanelRow::Wheels, Topic::Wheels),
    (PanelRow::Gps, Topic::Gps),
    (PanelRow::Lidar, Topic::Lidar),
    (PanelRow::Radar, Topic::Radar),
    (PanelRow::Camera, Topic::Camera),
    (PanelRow::Battery, Topic::Battery),
    (PanelRow::Vehicle, Topic::VehicleStatus),
    (PanelRow::Steering, Topic::Steering),
    (PanelRow::Throttle, Topic::Throttle),
    (PanelRow::Brake, Topic::Brake),
];

/// What the page heard, by topic, for the NODES view's "why": the panel's rows (with the
/// GPS fix and the ESP32 uplink's counts) and the watched topics' arrivals
/// (`watched`: each name, and whether latched).
#[must_use]
pub fn facts(
    state: &PanelState,
    config: &PanelConfig,
    watched: &[(String, bool)],
    arrivals: &HashMap<String, Vec<Instant>>,
    now: Instant,
) -> nodes::Facts {
    let mut out: nodes::Facts = ROW_TOPICS
        .iter()
        .map(|&(row, topic)| {
            let heard = match state.health(row, now) {
                Health::Ok(_) => Heard::Ok,
                Health::Stale(_) => Heard::Stale,
                Health::Never => Heard::Never,
            };
            let fix = (row == PanelRow::Gps)
                .then_some(state.gps.as_ref())
                .flatten()
                .map(|f| FixFacts {
                    has_fix: f.kind != FixKind::NoFix,
                    sigma_m: f.horizontal_sigma,
                });
            let facts = TopicFacts {
                heard: Some(heard),
                rate_hz: state.rate(row, now),
                fix,
                link: None,
                no_camera: false,
            };
            (config.topic(topic).to_owned(), facts)
        })
        .collect();
    let uplink = state.graphs.counts(now).uplink;
    out.insert(
        config.topic(Topic::UplinkHealth).to_owned(),
        TopicFacts {
            heard: Some(if uplink.is_some() {
                Heard::Ok
            } else {
                Heard::Never
            }),
            link: uplink.map(|u| LinkFacts {
                fresh: u.fresh,
                frames: u.frames,
                lost: u.lost,
                bad: u.bad,
            }),
            ..TopicFacts::default()
        },
    );
    // The cameras' latched status, once heard: NO CAMERA makes a red row in NODES.
    if state.cameras.heard() {
        out.insert(
            config.topic(Topic::CameraStatus).to_owned(),
            TopicFacts {
                heard: Some(Heard::Ok),
                no_camera: state.cameras.missing().is_some(),
                ..TopicFacts::default()
            },
        );
    }
    for (topic, latched) in watched {
        let times = arrivals.get(topic).map_or(&[][..], Vec::as_slice);
        out.insert(topic.clone(), nodes::timed(times, *latched, now));
    }
    out
}

/// The snapshot at `now`.
#[must_use]
pub fn build(state: &PanelState, ros: Ros, nodes: nodes::Nodes, now: Instant) -> Snapshot {
    let rows = CAR_ROWS
        .iter()
        .map(|&row| {
            // panel-core's rule, the same as hw_panel's: a quiet twist_mux is IDLE.
            let status = state.status(row, now);
            CarRow {
                name: row.label(),
                health: status.word(),
                age_s: state.health(row, now).age().map(|d| d.as_secs_f64()),
                rate_hz: state.rate(row, now),
                detail: status
                    .why()
                    .map_or_else(|| state.detail(row, now, None), str::to_owned),
            }
        })
        .collect();
    let g = &state.graphs;
    let hops = g
        .hops(now, state.stale_after())
        .into_iter()
        .map(|r| HopRow {
            hop: r.hop.label(),
            verdict: r.verdict.word(),
            why: r.verdict.why().to_owned(),
        })
        .collect();
    let line = |points: Vec<Point>| thin(&points, now);
    let esp32_from = g.esp32_line(now).map(|l| match l {
        Esp32Line::Received => "received",
        Esp32Line::UplinkOutput => "uplink output",
    });
    let graphs = [Channel::Steering, Channel::Brake, Channel::Throttle]
        .into_iter()
        .map(|c| Graph {
            channel: c.label(),
            asked_unit: match c {
                Channel::Steering => "rad",
                Channel::Brake | Channel::Throttle => "m/s",
            },
            ego: line(g.drive_line(c, Hop::Ego, now)),
            mux: line(g.drive_line(c, Hop::Mux, now)),
            pi: line(g.line(c, Line::PiWrote, now)),
            esp32: line(g.line(c, Line::Esp32, now)),
            esp32_from,
        })
        .collect();
    let c = g.counts(now);
    let counts = Counts {
        pi_written: c.pi.map(|p| p.0),
        pi_failed: c.pi.map(|p| p.1),
        esp32_frames: c.esp32.map(|e| e.0.frames),
        esp32_bad: c.esp32.map(|e| e.0.bad),
        esp32_skipped: c.esp32.map(|e| e.0.skipped),
        esp32_repeats: c.esp32.map(|e| e.0.repeats),
        uplink_frames: c.uplink.map(|u| u.frames),
        uplink_lost: c.uplink.map(|u| u.lost),
        uplink_bad: c.uplink.map(|u| u.bad),
        uplink_fresh: c.uplink.map(|u| u.fresh),
        lines_lost: c.lines_lost,
        restarted: c.restarted,
    };
    let d = g.delays(now);
    let delay = |d: Option<panel_core::graphs::Delay>| {
        d.map(|d| Delay {
            median_ms: d.median_ms,
            low_ms: d.low_ms,
            high_ms: d.high_ms,
            count: d.count,
        })
    };
    let delays = Delays {
        ego_to_mux: delay(d.ego_to_mux),
        pi_to_esp32: delay(d.pi_to_esp32),
    };
    let esp32 = match state.esp32.as_ref().map(|e| &e.link) {
        None => "off".to_owned(),
        Some(Esp32Link::Connecting(to)) => format!("connecting to {to}"),
        Some(Esp32Link::Connected) => "connected".to_owned(),
        Some(Esp32Link::Lost(why)) => format!("lost: {why}"),
    };
    Snapshot {
        source: format!("{:?}", state.kind()).to_uppercase(),
        estop: estop(state, now),
        calm: calm(state, now),
        rows,
        hops,
        graphs,
        counts,
        delays,
        esp32,
        ros,
        nodes,
    }
}

/// On if either place says so. Off needs a live `/vehicle/status`, or `/safety/estop` false.
fn estop(state: &PanelState, now: Instant) -> Option<bool> {
    if state.estop_on() {
        Some(true)
    } else if matches!(state.health(PanelRow::Vehicle, now), Health::Ok(_)) {
        Some(false)
    } else {
        state.estop
    }
}

/// The hardware panel's own rule for the little robot (`panel_core::easter_egg`), and the
/// stop the car itself reports.
fn calm(state: &PanelState, now: Instant) -> bool {
    easter_egg::stands(state, now)
        && !easter_egg::warns(state, now)
        && estop(state, now) != Some(true)
}

/// A line's times are sent to the 10 ms (60 s across a graph: about 0.06 s a pixel):
/// steps a second.
const TIME_STEPS: f64 = 100.0;
/// Its values to the 0.0001 (rad, m/s or the frame's -1..1): far under a pixel.
const VALUE_STEPS: f64 = 10_000.0;

/// `v` to the nearest 1 / `steps`: the JSON then carries a few digits, not seventeen
/// (a whole number over a power of ten prints as its short decimal).
fn round_to(v: f64, steps: f64) -> f64 {
    (v * steps).round() / steps
}

/// A line as [seconds before now, value, gap before], at most [`MAX_POINTS`]: every
/// n-th point, the last always kept, and a gap kept where any skipped point had one.
/// Rounded to [`TIME_STEPS`] and [`VALUE_STEPS`].
fn thin(points: &[Point], now: Instant) -> Vec<(f64, f64, bool)> {
    let step = points.len().div_ceil(MAX_POINTS).max(1);
    let at = |p: &Point| -(now.saturating_duration_since(p.at).as_secs_f64());
    let mut out: Vec<(f64, f64, bool)> = points
        .chunks(step)
        .map(|chunk| {
            let last = chunk[chunk.len() - 1];
            (at(&last), last.value, chunk.iter().any(|p| p.gap_before))
        })
        .collect();
    if let (Some(last), Some(kept)) = (points.last(), out.last_mut()) {
        kept.0 = at(last);
        kept.1 = last.value;
    }
    for p in &mut out {
        p.0 = round_to(p.0, TIME_STEPS);
        p.1 = round_to(p.1, VALUE_STEPS);
    }
    out
}

/// The page's tab, as `/api/snapshot?tab=<tab>` names it. The snapshot's heavy parts go
/// only to the tabs that draw them; the rest get them empty.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    /// Places (the home): the Lab, Hall, Campus pages and their monitor.
    Places,
    /// Drive.
    Drive,
    /// Eyes: its own `/api/eyes`; nothing heavy of the snapshot's.
    Eyes,
    /// Car: the Monitor and the inputs graph.
    Car,
    /// Tests: the Lab's and Places' panels too.
    Tests,
    /// System's Nodes.
    Nodes,
    /// System's ROS.
    Ros,
    /// System's Hops.
    Hops,
    /// System's Parts.
    Parts,
    /// System's Views: the inputs graph beside them.
    Views,
}

/// The parts of a snapshot that make it big.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Heavy {
    /// `graphs`: 12 lines of up to 600 points.
    Graphs,
    /// `ros.rows`: every topic of the contract.
    RosRows,
    /// `nodes.rows` and `nodes.others`: every node and its topics.
    NodeRows,
    /// `monitor.cubes` and `monitor.voxel_map`: the Places pages' view from above.
    Cloud,
}

impl Tab {
    /// Every tab, with its name in the address.
    const NAMES: [(&'static str, Tab); 10] = [
        ("places", Tab::Places),
        ("drive", Tab::Drive),
        ("eyes", Tab::Eyes),
        ("car", Tab::Car),
        ("tests", Tab::Tests),
        ("nodes", Tab::Nodes),
        ("ros", Tab::Ros),
        ("hops", Tab::Hops),
        ("parts", Tab::Parts),
        ("views", Tab::Views),
    ];

    /// The tab a query names (`tab=hops`); None: none or unknown (the whole snapshot).
    #[must_use]
    pub fn from_query(query: Option<&str>) -> Option<Self> {
        let name = query?.split('&').find_map(|p| p.strip_prefix("tab="))?;
        Self::NAMES
            .iter()
            .find_map(|&(n, tab)| (n == name).then_some(tab))
    }

    /// Its name in the address.
    #[must_use]
    pub fn name(self) -> &'static str {
        Self::NAMES
            .iter()
            .find_map(|&(n, tab)| (tab == self).then_some(n))
            .unwrap_or("places")
    }

    /// Whether it draws `part` (index.html's `draw`, `inputs`, `labTab`, `placesTab`).
    fn draws(self, part: Heavy) -> bool {
        match part {
            Heavy::Graphs => matches!(self, Tab::Hops | Tab::Car | Tab::Views),
            Heavy::RosRows => self == Tab::Ros,
            Heavy::NodeRows => self == Tab::Nodes,
            Heavy::Cloud => matches!(self, Tab::Places | Tab::Tests),
        }
    }
}

/// Whether the page asks to keep the heavy parts it has (`heavy=0`): it asks for them
/// fresh once a second and polls four times a second.
#[must_use]
pub fn heavy_held(query: Option<&str>) -> bool {
    query.is_some_and(|q| q.split('&').any(|p| p == "heavy=0"))
}

/// The snapshot's JSON for `tab`: the heavy parts it doesn't draw sent empty, and
/// `trimmed_for` naming the tab (the page draws a tab only from a snapshot made for it).
/// `held`: the page keeps its last heavy parts, so all of them go empty and `held` says
/// so. Anything else (`{"waiting": ...}`, an error) comes back as it was.
#[must_use]
pub fn for_tab(json: &str, tab: Tab, held: bool) -> String {
    let Ok(mut v) = serde_json::from_str::<serde_json::Value>(json) else {
        return json.to_owned();
    };
    if v.get("rows").is_none() {
        return json.to_owned();
    }
    let parts: [(Heavy, &[&str]); 4] = [
        (Heavy::Graphs, &["/graphs"]),
        (Heavy::RosRows, &["/ros/rows"]),
        (Heavy::NodeRows, &["/nodes/rows", "/nodes/others"]),
        (Heavy::Cloud, &["/monitor/cubes", "/monitor/voxel_map"]),
    ];
    for (part, pointers) in parts {
        if tab.draws(part) && !held {
            continue;
        }
        for p in pointers {
            if let Some(x) = v.pointer_mut(p) {
                *x = serde_json::Value::Array(Vec::new());
            }
        }
    }
    v["trimmed_for"] = tab.name().into();
    if held {
        v["held"] = true.into();
    }
    v.to_string()
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use panel_core::{graphs::Drive, state::Update};

    use super::*;

    #[test]
    fn a_quiet_car_says_never_and_no_data() {
        let now = Instant::now();
        let state = PanelState::new(Duration::from_secs(1));
        let s = build(&state, Ros::default(), nodes::Nodes::default(), now);
        assert_eq!(s.source, "UNKNOWN");
        assert_eq!(s.rows.len(), CAR_ROWS.len());
        // Nobody driving: twist_mux is quiet by design.
        assert!(s.rows.iter().all(|r| r.health
            == if r.name == "twist_mux" {
                "IDLE"
            } else {
                "NEVER"
            }));
        assert_eq!(s.hops.len(), Hop::ALL.len());
        assert!(
            s.hops.iter().all(|h| h.verdict == "NO DATA"),
            "{:?}",
            s.hops
        );
        assert_eq!(s.esp32, "off");
        let json = serde_json::to_string(&s).expect("serialises");
        assert!(json.contains("\"graphs\""));
        assert!(json.contains("\"delays\":{\"ego_to_mux\":null,\"pi_to_esp32\":null}"));
    }

    #[test]
    fn calm_is_a_car_that_stands_with_nothing_wrong() {
        use hud_core::{
            units::{Fraction, MetresPerSecond, Radians},
            vehicle::{Faults, Mode, VehicleStatus},
        };
        let now = Instant::now();
        let status = |speed, estop_active| {
            Update::Vehicle(VehicleStatus {
                mode: Mode::from(2),
                armed: true,
                estop_active,
                speed: MetresPerSecond(speed),
                steering_angle: Radians(0.0),
                throttle: Fraction::new(0.0),
                brake: Fraction::new(0.0),
                faults: Faults(0),
            })
        };
        let mut state = PanelState::new(Duration::from_secs(1));
        assert!(
            calm(&state, now),
            "nothing heard yet: no news, nothing wrong"
        );
        for (speed, stop, expected) in [
            (0.0, false, true),
            (0.5, false, false),
            (-0.5, false, false),
            (f32::NAN, false, false),
            (0.0, true, false),
        ] {
            state.apply(status(speed, stop), now);
            assert_eq!(calm(&state, now), expected, "{speed} m/s, stop {stop}");
        }
        state.apply(status(0.0, false), now);
        assert!(!calm(&state, now + Duration::from_secs(5)), "gone quiet");
    }

    #[test]
    fn the_cars_own_stop_shows_in_the_header() {
        use hud_core::{
            units::{Fraction, MetresPerSecond, Radians},
            vehicle::{Faults, Mode, VehicleStatus},
        };
        let now = Instant::now();
        let status = |estop_active| {
            Update::Vehicle(VehicleStatus {
                mode: Mode::from(2),
                armed: true,
                estop_active,
                speed: MetresPerSecond(0.0),
                steering_angle: Radians(0.0),
                throttle: Fraction::new(0.0),
                brake: Fraction::new(1.0),
                faults: Faults(0),
            })
        };
        let mut state = PanelState::new(Duration::from_secs(1));
        assert_eq!(estop(&state, now), None);
        state.apply(status(false), now);
        assert_eq!(estop(&state, now), Some(false));
        // A status gone quiet proves nothing.
        assert_eq!(estop(&state, now + Duration::from_secs(60)), None);
        // `/safety/estop` false never hides the button on the car.
        state.apply(Update::Estop(false), now);
        state.apply(status(true), now);
        assert_eq!(estop(&state, now), Some(true));
    }

    #[test]
    fn the_facts_name_the_configs_topics() {
        let now = Instant::now();
        let state = PanelState::new(Duration::from_secs(1));
        let config = PanelConfig::default();
        let watched = vec![("/localization/odom/local".to_owned(), false)];
        let f = facts(&state, &config, &watched, &HashMap::new(), now);
        let gps = f.get(config.topic(Topic::Gps)).expect("the GPS");
        assert_eq!((gps.heard, gps.fix), (Some(Heard::Never), None));
        assert_eq!(
            f.get("/localization/odom/local").and_then(|t| t.heard),
            Some(Heard::Never)
        );
        assert!(f.contains_key(config.topic(Topic::UplinkHealth)));
        assert_eq!(f.len(), ROW_TOPICS.len() + 2);
    }

    #[test]
    fn egos_command_shows_in_seconds_before_now() {
        let t = Instant::now();
        let mut state = PanelState::new(Duration::from_secs(1));
        for i in 0..20u32 {
            let d = Drive {
                stamp_ns: u64::from(i) + 1,
                speed: 0.05 * f64::from(i),
                steering: 0.0,
            };
            state
                .graphs
                .record_ego(t + Duration::from_millis(50 * u64::from(i)), d);
        }
        let now = t + Duration::from_millis(950);
        let s = build(&state, Ros::default(), nodes::Nodes::default(), now);
        let throttle = s
            .graphs
            .iter()
            .find(|g| g.channel == "THROTTLE")
            .expect("throttle");
        assert_eq!(throttle.ego.len(), 20);
        let (at, value, _) = throttle.ego[19];
        assert!(at.abs() < 1e-9 && (value - 0.95).abs() < 1e-9);
        assert!((throttle.ego[0].0 + 0.95).abs() < 1e-6);
        assert!(throttle.pi.is_empty());
    }

    #[test]
    fn a_long_line_is_thinned_and_keeps_its_last_point_and_gaps() {
        let now = Instant::now();
        let points: Vec<Point> = (0..3000u32)
            .map(|i| Point {
                at: now - Duration::from_millis(u64::from(3000 - i) * 20),
                value: f64::from(i),
                gap_before: i == 1001,
            })
            .collect();
        let out = thin(&points, now);
        assert!(out.len() <= MAX_POINTS);
        assert_eq!(out.last().map(|p| p.1), Some(2999.0));
        assert_eq!(out.iter().filter(|p| p.2).count(), 1);
    }

    #[test]
    fn a_lines_numbers_are_short() {
        let now = Instant::now();
        let points = [Point {
            at: now - Duration::from_nanos(1_234_567_891),
            value: 0.123_456_789,
            gap_before: false,
        }];
        let out = thin(&points, now);
        assert_eq!(out, vec![(-1.23, 0.1235, false)]);
        let json = serde_json::to_string(&out).expect("serialises");
        assert_eq!(json, "[[-1.23,0.1235,false]]");
    }
}

#[cfg(test)]
mod size {
    //! What makes `/api/snapshot` big: `cargo test -p web-app --no-default-features
    //! snapshot_size -- --ignored --nocapture`.
    use std::time::Duration;

    use panel_core::{graphs::Drive, state::Update};

    use super::*;
    use crate::contract::{Contract, Seen};

    const CONTRACT: &str = include_str!("../../../../../../docs/interfaces.yaml");

    /// A healthy run: every contract topic live, 60 s of ego (and on the car, the mux
    /// and the Pi) at 50 Hz.
    pub(super) fn busy(profile: &str, car: bool) -> (PanelState, Ros, nodes::Nodes, Instant) {
        let contract = Contract::from_yaml(CONTRACT).expect("the contract");
        let t = Instant::now();
        let mut state = PanelState::new(Duration::from_secs(1));
        let mut now = t;
        for i in 0..3000u32 {
            now = t + Duration::from_millis(20 * u64::from(i));
            let x = f64::from(i) * 0.013;
            let d = Drive {
                stamp_ns: u64::from(i) + 1,
                speed: 1.0 + 0.3 * x.sin(),
                steering: 0.2 * (x * 0.7).cos(),
            };
            state.apply(Update::EgoCommand(d), now);
            if car {
                state.apply(Update::CarCommand(d), now);
                state.apply(
                    Update::LinkFrame(panel_core::graphs::PiFrame {
                        version: 2,
                        counter: (i % 256) as u8,
                        check: 0,
                        armed: true,
                        estop: false,
                        steering: d.steering / 0.4,
                        speed: d.speed / 3.0,
                        accel: 0.0,
                        written: i,
                        write_errors: 0,
                    }),
                    now,
                );
            }
            state.apply(Update::Counted(PanelRow::Lidar), now);
        }
        let seen: Vec<Seen> = contract
            .rules()
            .map(|r| Seen {
                name: r.name.clone(),
                types: vec![r.kind.clone()],
                publishers: r.publishers.len().max(1),
                publisher_nodes: r.publishers.clone(),
            })
            .collect();
        let mut on_graph: Vec<String> = seen
            .iter()
            .flat_map(|s| s.publisher_nodes.iter().cloned())
            .collect();
        on_graph.sort();
        on_graph.dedup();
        let ros = Ros::judge(&contract, profile, Some(&seen));
        let config = PanelConfig::default();
        let f = facts(&state, &config, &[], &HashMap::new(), now);
        let graph = nodes::Graph {
            topics: &seen,
            nodes: &on_graph,
        };
        let n = nodes::judge(&contract, profile, Some(graph), &f);
        (state, ros, n, now)
    }

    /// The page's JSON as `tabs_json` makes it: the snapshot, and the Places monitor.
    fn page_json(profile: &str, car: bool) -> String {
        let (state, ros, n, now) = busy(profile, car);
        let mut v = serde_json::to_value(build(&state, ros, n, now)).expect("a value");
        // As the page gets it: f32s printed short, not widened to f64.
        let m = serde_json::to_string(&monitor()).expect("serialises");
        v["monitor"] = serde_json::from_str(&m).expect("a value");
        v.to_string()
    }

    #[test]
    fn each_tab_gets_only_the_heavy_parts_it_draws() {
        let json = page_json("car", true);
        let size = |tab| for_tab(&json, tab, false).len();
        // Every tab's snapshot is smaller than the whole; Places keeps its cloud.
        for &(_, tab) in &Tab::NAMES {
            assert!(size(tab) < json.len(), "{tab:?}");
        }
        let hops: serde_json::Value =
            serde_json::from_str(&for_tab(&json, Tab::Hops, false)).expect("json");
        assert_eq!(hops["trimmed_for"], "hops");
        assert!(hops["graphs"].as_array().is_some_and(|g| g.len() == 3));
        assert!(hops["ros"]["rows"].as_array().is_some_and(Vec::is_empty));
        assert!(hops["monitor"]["cubes"]
            .as_array()
            .is_some_and(Vec::is_empty));
        // The header's numbers stay on every tab.
        assert!(hops["ros"]["needed"].as_u64().is_some_and(|n| n > 0));
        assert!(hops["nodes"]["expected"].as_u64().is_some_and(|n| n > 0));
        let places: serde_json::Value =
            serde_json::from_str(&for_tab(&json, Tab::Places, false)).expect("json");
        assert!(places["graphs"].as_array().is_some_and(Vec::is_empty));
        assert!(places["monitor"]["voxel_map"]
            .as_array()
            .is_some_and(|v| !v.is_empty()));
        // A waiting car's answer and garbage come back as they were.
        let waiting = r#"{"waiting":"starting the watch"}"#;
        assert_eq!(for_tab(waiting, Tab::Ros, false), waiting);
        assert_eq!(for_tab("{}x", Tab::Ros, true), "{}x");
        // Held: the page keeps its last heavy parts; the rest still comes.
        let held: serde_json::Value =
            serde_json::from_str(&for_tab(&json, Tab::Places, true)).expect("json");
        assert_eq!(held["held"], true);
        assert!(held["monitor"]["voxel_map"]
            .as_array()
            .is_some_and(Vec::is_empty));
        assert!(held["monitor"]["pills"].is_array());
        assert!(held["rows"].as_array().is_some_and(|r| !r.is_empty()));
        assert!(places.get("held").is_none());
    }

    #[test]
    fn the_tab_comes_from_the_query() {
        assert_eq!(Tab::from_query(Some("car=61&tab=hops")), Some(Tab::Hops));
        assert_eq!(Tab::from_query(Some("tab=ros")), Some(Tab::Ros));
        assert_eq!(Tab::from_query(Some("tab=nope")), None);
        assert_eq!(Tab::from_query(Some("car=61")), None);
        assert_eq!(Tab::from_query(None), None);
        assert!(heavy_held(Some("tab=hops&heavy=0")));
        assert!(!heavy_held(Some("tab=hops&heavy=1")));
        assert!(!heavy_held(Some("tab=hops")));
        assert!(!heavy_held(None));
        for &(name, tab) in &Tab::NAMES {
            assert_eq!(tab.name(), name);
        }
    }

    #[test]
    #[ignore = "a measurement: run it by name"]
    fn snapshot_size() {
        for (profile, car) in [("sim", false), ("car", true)] {
            let json = page_json(profile, car);
            println!("{profile} with the Places monitor: {} bytes", json.len());
            for &(name, tab) in &Tab::NAMES {
                println!(
                    "  ?tab={name:7} {:7} bytes, held {:6} bytes",
                    for_tab(&json, tab, false).len(),
                    for_tab(&json, tab, true).len()
                );
            }
            let (state, ros, n, now) = busy(profile, car);
            let s = build(&state, ros, n, now);
            let json = serde_json::to_string(&s).expect("serialises");
            println!("{profile}: the snapshot {} bytes", json.len());
            let v = serde_json::to_value(&s).expect("a value");
            if let Some(o) = v.as_object() {
                for (k, v) in o {
                    println!("  {k:8} {:7} bytes", v.to_string().len());
                }
            }
        }
        let m = monitor();
        let json = serde_json::to_string(&m).expect("serialises");
        println!(
            "the Places monitor: {} bytes ({} cubes, {} voxel squares)",
            json.len(),
            m.cubes.len(),
            m.voxel_map.len()
        );
        let cubes = serde_json::to_string(&m.cubes).expect("serialises").len();
        let voxels = serde_json::to_string(&m.voxel_map)
            .expect("serialises")
            .len();
        println!("  cubes     {cubes:7} bytes\n  voxel_map {voxels:7} bytes");
    }

    /// The Places pages' monitor on a busy lot: the lidar's cubes within 16 m (the walls
    /// and cars round a lot) and a voxel map at its cap.
    pub(super) fn monitor() -> crate::lab::MonitorView {
        let points: Vec<[f64; 3]> = (0..20_000u32)
            .map(|i| {
                let a = f64::from(i) * 0.000_314;
                let r = 4.0 + f64::from(i % 12);
                [r * a.cos() + 0.013, r * a.sin() - 0.007, 0.5]
            })
            .collect();
        let voxels: Vec<[f64; 5]> = (0..80u32)
            .flat_map(|i| {
                (0..80u32).map(move |j| {
                    let x = f64::from(i) * 0.5 - 20.0 + 0.25;
                    let y = f64::from(j) * 0.5 - 20.0 + 0.25;
                    [x, y, 0.123_456 * f64::from(i % 7), 0.5, 1.0]
                })
            })
            .collect();
        crate::lab::Monitor {
            cubes: crate::lab::cubes_from_above(&points),
            voxel_map: crate::lab::voxel_map_from_above(&voxels),
            ..Default::default()
        }
        .view()
    }
}

//! behaviour in Rust: why the car should slow, and a speed cap on Nav2 that slows it. A
//! drop-in for aav_behaviour's behaviour_node.py: the same node name, topics, QoS,
//! parameters and answers. The maths is the `behaviour-core` crate, with no ROS.
//!
//! Subscribes  /perception/stop_sign/distance  geometry_msgs/PointStamped: a sign, in its
//!                                  camera's frame at the picture's stamp (kept in odom
//!                                  through /tf at that stamp; no TF then: dropped)
//!             /perception/stop_sign, /safety/stop_hold/lock, /safety/geofence/lock,
//!             /safety/sensor_watchdog/lock, /safety/estop/state   std_msgs/Bool: the locks
//!             /safety/geofence/state   std_msgs/String: NEAR and why
//!             /safety/geofence/fence   geometry_msgs/PolygonStamped (map, transient local)
//!             /plan                    nav_msgs/Path (map): the goal's and the fence's distance
//!             /drivers/nav/planner/status  diagnostic_msgs/DiagnosticStatus: our planner's
//!                                      how; pass: with lane_map the road ahead follows it
//!             /drivers/point/plan      nav_msgs/Path (map, latched): a drive to a point's line
//!             /drivers/nav/planner/route_stops  geometry_msgs/PoseArray (map): the route's
//!                                      stop lines; each on the plan is a stop (stop_line):
//!                                      stand there 2 s, then go (TODO 220)
//!             /localization/odom/local   nav_msgs/Odometry: the speed, and its age
//!             /localization/odom/global  nav_msgs/Odometry: where the car is on /plan
//!             /sensors/lidar/scan      sensor_msgs/LaserScan (base_link, best effort), with
//!                                      obstacles true: the lane
//!             /perception/voxels/steps  sensor_msgs/PointCloud2 (base_link), with kerbs
//!                                      true: the kerbs; one on the road ahead's line is an
//!                                      obstacle stop, so the car slows for it before the
//!                                      stop zone acts (kerb_ahead, TODO 219)
//!             /world/virtual/things    aav_interfaces/Things (odom), with virtual_things
//!                                      true: the virtual things (the peer-to-peer world),
//!                                      a tracker of their own; only their stop and hold
//!                                      join; silent over virtual_things_timeout s holds
//!                                      the car (WAIT, virtual silent)
//!             /world/things            aav_interfaces/Things (odom), with things true: an
//!                                      obstacle stop only for a thing that moves; with
//!                                      moving_hold, a moving thing within moving_radius m
//!                                      or on the road ahead within moving_within s holds
//!                                      the car (WAIT, reason moving; a person only on
//!                                      the road's first person_hold_ahead m, or coming
//!                                      onto it person_hold_across rad or more across
//!                                      it); with people, a
//!                                      person (named person or bicycle, or anything
//!                                      unnamed that moves) whose reachable circle meets
//!                                      the car's path before it could stop is a person
//!                                      speed limit (APPROACH, reason person: Mobileye
//!                                      RSS's worst case): the fastest speed at which
//!                                      nobody could, or a stop short of them if even
//!                                      the floor is too fast; the 10 m hold is then for
//!                                      named vehicles only; with oncoming_hold, while
//!                                      the planner passes (its status's how: pass) and
//!                                      the road ahead goes into a two-way road's other
//!                                      lane, something coming the other way that would
//!                                      meet the pass holds the car before it pulls out
//!                                      (WAIT, reason oncoming lane); with traffic_hold,
//!                                      what stands in the car's lane (the lane map's
//!                                      centre, else the plan) is gone round if never seen
//!                                      moving, and waited behind if it moved then stopped
//!                                      (traffic), is a person or animal, is not yet
//!                                      known, or queues at a stop line or junction:
//!                                      a stop behind it (reason traffic or standing),
//!                                      and with go_round false (the real car) behind
//!                                      anything in a lane, never gone round,
//!                                      never past where the planner's pass pulls out
//!                                      beside it; going round a long-still person, or
//!                                      anything without a lane map, slowly (reason
//!                                      going round); over traffic_long_wait s behind
//!                                      it, a warning (TODO 0.8 5e, docs/stopping.md)
//!             goal_status_topics       action_msgs/GoalStatusArray: a goal running, or aborted
//!             /tf, /tf_static          the sign's camera in odom
//! Publishes   /drivers/nav/behaviour/state   diagnostic_msgs/DiagnosticStatus, state_rate_hz:
//!                                      state, reason, cap_mps, left_m, warnings,
//!                                      wait_behind (m to what the car waits behind,
//!                                      why and its thing's id; '-' none: the planner
//!                                      holds the lane), round_person (the thing's id
//!                                      while going round a person, '-' none: the
//!                                      planner's pass goes wider)
//!             /world/road_ahead        aav_interfaces/RoadAhead (map), road_rate_hz: the
//!                                      plan's next road_length m from the car, its stops,
//!                                      its end, the speed limit by the stopping law; with
//!                                      lane_map, the lane's centre and its edges; while
//!                                      something moving holds the car, a moving stop at
//!                                      0 m (the road ends at the car)
//!             /world/trajectory        aav_interfaces/Trajectory (map; reliable, depth 1),
//!                                      with trajectory true: with each road ahead and its
//!                                      stamp, the line with a planned speed, acceleration
//!                                      and time at each point (behaviour_core::trajectory,
//!                                      the trajectories design's step 1); none until the
//!                                      local odometry gives a speed. The acceleration
//!                                      changes at most max_jerk (2 Dec), each plan carrying
//!                                      on the last one's push; a cusp is a stop; backing up
//!                                      along the line (a reverse leg) sends an empty one
//!                                      (the message is forward only)
//!             /system/behaviour/health  diagnostic_msgs/DiagnosticArray, 1 Hz, only with
//!             watch:=true (aav_watch: each topic's rate, age and lost; each callback's
//!             time); trace:=true also writes a trace. Both off by default.
//! Parameters  behaviour_node.py's, the same names and defaults (README). vehicle_yaml '':
//!             aav_description's vehicle.yaml, found on AMENT_PREFIX_PATH. map_stops '':
//!             a lanes.yaml whose `stops` (the map's stop lines, each with its way) are
//!             stops on the plan too, as the route's are (the campus's OpenStreetMap signs).
//!             lanemap '': a tiles folder whose lane layer gives the lane line, its edges
//!             and the map's stop lines instead of lane_map and map_stops (the lane layer
//!             plan's step 4); loaded whole and validated at the start, a bad one: no start.
//!
//! Serves nothing; calls nothing. It only ever asks Nav2 to go slower; it never clears a
//! lock. A clean exit sends nothing (0.0 mid-approach would jump to cruise). Stops cleanly
//! on SIGINT, SIGTERM or SIGHUP.

mod params;

use std::any::Any;
use std::collections::{BTreeSet, HashMap, HashSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use behaviour_core::ego_core::car_model::{ActuatorConfig, SpeedLoopProfile};
use behaviour_core::ego_core::dynamics::Body;
use behaviour_core::ego_core::fmt_g;
use behaviour_core::ego_core::frames::Transform;
use behaviour_core::ego_core::stop_law::{StopCurve, INPUT_DELAY};
use behaviour_core::fence::Polygon;
use behaviour_core::hypot;
use behaviour_core::lanes::{self, LaneMap, SMOOTH};
use behaviour_core::machine::{
    diagnostic, Behaviour, Decision, Lock, Reason, Settings, State, Stop, StopReason, World,
};
use behaviour_core::paths::{
    active_plan, along_until, as_oncoming, kerb_ahead, lane_ahead, moving_ahead, moving_near,
    oncoming_near, path_left, road_heading, Car, Coming, Crossing, CrossingGap, HoldPatience, Lane,
    MovingFor, Nearby, Oncoming, PassUnderWay, Point, Seen, Whose, MOVING, ONCOMING_KEEP, REACH,
    SETTLED_CLOUDS,
};
use behaviour_core::people::{self, Braking, Person, Reach, SafeSpeed, Seconds, Speed, Who};
use behaviour_core::py_min;
use behaviour_core::road::{build, capped, resample, BuildOptions, Strip};
use behaviour_core::stop_lines::{sign_left, StopLineSettings, StopLines};
use behaviour_core::tf::Buffer;
use behaviour_core::traffic::{self as traffic, Answer, Kind, Patience, People, TrafficSettings};
use behaviour_core::trajectory::{self, Direction, Limits, Start, Trajectory as Profile};
use behaviour_core::virtual_things::{join, Around, JoinSettings, VirtualTracker};
use car_timer::CarTime;
use rclrs::*;
use ros_env::aav_interfaces::msg::{RoadAhead, StopPoint, Things, Trajectory};
use ros_env::action_msgs::msg::{GoalStatus, GoalStatusArray};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::geometry_msgs::msg::{PointStamped, PolygonStamped, PoseArray};
use ros_env::nav_msgs::msg::{Odometry, Path};
use ros_env::sensor_msgs::msg::{LaserScan, PointCloud2, PointField};
use ros_env::std_msgs::msg::{Bool, Header, String as Text};
use ros_env::tf2_msgs::msg::TFMessage;

use crate::params::Declarer;
use watch_rclrs::Watch;

/// s a sign point counts for.
const SIGN_FRESH: f64 = 5.0;
/// Clouds: a thing seen in fewer and then lost is no reason to wait in the lane: a bit of a
/// parked car's roof, seen for 0.3 s, slowed the car (26 Dec, Ravensim). Only for pass or
/// wait: the people stop, the moving hold and the stop zone still count it.
const GLIMPSED: u32 = 5;
/// m: a wait behind something the planner's pass would go beside ends this far short of
/// where the pass leaves the lane (TODO 0.8 5e): no pull-out.
const PASS_BACK: f64 = 1.0;
/// m: a kept lane line shorter than this gives the walk on the car's heading, not its own.
const WAY_AFTER: f64 = 5.0;
/// Each things message moves the smoothed map heading this share of the way (10 Hz: about
/// 2 s).
const MAP_YAW_GAIN: f64 = 0.05;
/// m from its lane's centre the plan is out of the lane (TODO 0.8 5e).
const OUT_OF_LANE: f64 = 0.3;

/// m of the plan ahead that must be on no road, with the car, for a lot (22 Dec).
const LOT_AHEAD: f64 = 10.0;
/// A goal running: accepted, executing or cancelling.
const RUNNING: [i8; 3] = [
    GoalStatus::STATUS_ACCEPTED,
    GoalStatus::STATUS_EXECUTING,
    GoalStatus::STATUS_CANCELING,
];

/// The parameters the ticks read.
struct Params {
    base_speed: f64,
    stop_distance: f64,
    front: f64,
    half_width: f64,
    stop_gap: f64,
    near_depth: f64,
    plan_timeout: f64,
    things: bool,
    things_timeout: f64,
    /// With things: something moving near holds the car.
    moving_hold: bool,
    /// With things: a pass waits for a gap in the oncoming lane.
    oncoming_hold: bool,
    nearby: Nearby,
    road_length: f64,
    road_spacing: f64,
    /// s: a kerb older than this is none (TODO 219).
    kerbs_timeout: f64,
    /// With things: the stop for people (29 Nov), or `None`.
    people: Option<Reach>,
    /// m: the person stop this far short of where their circle meets the path.
    person_gap: f64,
    /// m along the road from the car: a person's path must enter this much of it to hold
    /// the car (further on, the person stop slows it).
    person_hold_ahead: f64,
    /// rad: further on, a person whose path comes onto the road at least this steeply
    /// across it still holds the car (`Nearby::across`).
    person_hold_across: f64,
    /// Virtual things (the peer-to-peer world): s before their silence holds the car, or
    /// `None` (off).
    virtual_timeout: Option<f64>,
    /// With things: pass something in the way, wait behind traffic (TODO 0.8 5e), or
    /// `None` (`traffic_hold:=false`: everything standing is the planner's to go round).
    traffic: Option<TrafficSettings>,
}

struct BehaviourNode {
    p: Params,
    curve: StopCurve,
    lanes: Option<LaneMap>,
    machine: Behaviour,
    tf: Buffer,
    locks: HashMap<Lock, bool>,
    near: bool,
    fence: Option<Polygon>,
    plan: Vec<Point>,
    /// s.
    plan_time: f64,
    passing: bool,
    point_plan: Vec<Point>,
    /// The route's stop lines (TODO 220), and the `left`s of those not yet stopped at.
    stop_lines: StopLines,
    line_lefts: Vec<f64>,
    speed: Option<f64>,
    odom_time: f64,
    pose: Option<Point>,
    /// rad, map: the global pose's heading.
    pose_yaw: f64,
    /// The last road ahead's line, (x, y) in map.
    road_line: Vec<Point>,
    /// m to the nearest moving thing that holds the car (infinity: none).
    near_moving: f64,
    /// m to the nearest oncoming thing a pass ahead would meet (infinity: none).
    near_oncoming: f64,
    /// When each thing last counted as oncoming by itself (`as_oncoming`'s `recent`).
    oncoming_seen: std::collections::HashMap<u32, f64>,
    /// m `left` of the person stop (infinity: nobody could reach the path in time).
    person: f64,
    /// The things that have moved long enough to count.
    moving_for: MovingFor,
    /// Pass or wait behind (TODO 0.8 5e): the last answer, and how long the car has waited.
    traffic: Answer,
    /// m along the plan from the car where it leaves the lane, and where it is back.
    departure: Option<(f64, f64)>,
    patience: Patience,
    /// The things once taken as people by their shape (TODO 0.8 5e).
    people: People,
    /// rad: the map's heading less odom's, smoothed (TODO 0.8 5e).
    map_yaw: Option<f64>,
    /// Nothing seen would be on the crossing before the car is off it (`CrossingGap`).
    crossing_free: bool,
    /// m along the plan where it runs in the oncoming lane (from, to), any planner.
    plan_pass: Option<(f64, f64)>,
    /// The plan ahead of the car (map), never cut at a stop: the oncoming check's line.
    plan_ahead: Vec<Point>,
    /// m: the most the plan ahead moves left along itself.
    plan_outward: f64,
    /// A pass begun, until the car is back in its lane.
    under_way: PassUnderWay,
    /// An episode of holds by something moving: the gap rule once it has lasted.
    hold_patience: HoldPatience,
    /// The gap rule applied last tick (said once each time it starts).
    gap_rule: bool,
    /// The virtual things' own tracker (never the real one's; `virtual_things`).
    virtual_tracker: VirtualTracker,
    /// The nearest scan point in the lane, x in base_link (m).
    ahead: f64,
    /// The nearest kerb on the road ahead, m along it, and when (TODO 219).
    kerb: f64,
    kerb_time: f64,
    /// (x, y, yaw) in odom, from the local odometry.
    odom_pose: Option<Car>,
    moving: f64,
    things_time: f64,
    /// (x, y) in odom, and the camera's frame.
    sign: Option<(f64, f64, String)>,
    sign_time: f64,
    goal_active: bool,
    aborted: bool,
    seen_aborted: HashSet<[u8; 16]>,
    running: HashMap<String, bool>,
    decision: Option<Decision>,
    said: HashSet<String>,
    pub_state: Publisher<DiagnosticStatus>,
    pub_road: Publisher<RoadAhead>,
    /// With `trajectory`: the trajectory's publisher and the limits it keeps to.
    trajectory: Option<(Publisher<Trajectory>, Limits)>,
    /// The last trajectory made (map) and when (s): the next one starts from its push now.
    last_plan: Option<(Profile, f64)>,
    clock: Clock,
    logger: Logger,
}

/// aav_description's vehicle.yaml, found on AMENT_PREFIX_PATH (as ament_index does).
fn installed_vehicle_yaml() -> Option<PathBuf> {
    std::env::var("AMENT_PREFIX_PATH")
        .ok()?
        .split(':')
        .map(|prefix| PathBuf::from(prefix).join("share/aav_description/config/vehicle.yaml"))
        .find(|p| p.is_file())
}

fn stamp(ns: i64) -> Time {
    Time {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}

fn ns(t: &Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

fn path_points(msg: &Path) -> Vec<Point> {
    msg.poses
        .iter()
        .map(|s| (s.pose.position.x, s.pose.position.y))
        .collect()
}

/// m ahead of base_link and to the left of it.
fn from_car(t: &Seen, (cx, cy, yaw): Car) -> (f64, f64) {
    let (dx, dy) = (t.x - cx, t.y - cy);
    let (s, c) = yaw.sin_cos();
    (c * dx + s * dy, -s * dx + c * dy)
}

/// What may be coming, for the log: the two best fitting what was found `near` m on.
fn coming_words(things: &[Coming], car: Car, near: f64) -> String {
    let mut by_fit: Vec<_> = things
        .iter()
        .map(|thing| {
            let (t, sure) = match thing {
                Coming::Sure(t) => (t, "surely"),
                Coming::Unsure(t) => (t, "unsure"),
            };
            (from_car(t, car), t, sure)
        })
        .collect();
    let miss = |&(ahead, left): &(f64, f64)| (ahead - near).hypot(left);
    by_fit.sort_by(|a, b| miss(&a.0).total_cmp(&miss(&b.0)));
    let words: Vec<String> = by_fit
        .into_iter()
        .take(2)
        .map(|((ahead, left), t, sure)| {
            format!(
                "{ahead:.1} m ahead {left:+.1} m left, {:.1} x {:.1} m, {:.1} m/s, {sure}",
                t.length,
                t.width,
                t.vx.hypot(t.vy)
            )
        })
        .collect();
    words.join("; ")
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("behaviour")?;
    let _running = start(&node)?;
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly (sending nothing).
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut d = Declarer::new(node);
    // plan_timeout 25 s: within 8 m of the goal the to-pose tree keeps its path for up to
    // 20 s without replanning, so /plan goes quiet there.
    let base_speed = d.number("base_speed", 1.0)?;
    let floor = d.number("floor", 0.3)?;
    let accel = d.number("accel", 0.5)?;
    let fall = d.number("fall", 2.0)?;
    let ask_after = d.number("ask_after", 30.0)?;
    let release_hold = d.number("release_hold", 1.0)?;
    let max_deceleration = d.number("max_deceleration", 2.0)?;
    let max_jerk = d.number("max_jerk", 2.0)?;
    // The trajectory (1 Dec; on by default since 3 Dec): ego's other limits and the body's numbers
    // for the sideways one (vehicle.behaviour_params passes ego.yaml's and vehicle.yaml's).
    let trajectory_on = d.flag("trajectory", true)?;
    let max_acceleration = d.number("max_acceleration", 1.0)?;
    let max_reverse_speed = d.number("max_reverse_speed", 0.5)?;
    let b = Body::default();
    let body = Body {
        track: d.number("track", b.track)?,
        cg_height: d.number("cg_height", b.cg_height)?,
        tyre_grip: d.number("tyre_grip", b.tyre_grip)?,
        max_lateral_accel: d.number("max_lateral_accel", b.max_lateral_accel)?,
        ..b
    };
    let vehicle_yaml = d.text("vehicle_yaml", "")?;
    let speed_loop = d.text("speed_loop", "default")?;
    let stop_distance = d.number("stop_distance_m", 4.7)?;
    let front = d.number("front", 2.0)?;
    let half_width = d.number("half_width", 0.6)?;
    let stop_gap = d.number("stop_gap", 1.0)?;
    let near_depth = d.number("near_depth", 2.5)?;
    let plan_timeout = d.number("plan_timeout", 25.0)?;
    let rate_hz = d.number("rate_hz", 20.0)?;
    let state_rate_hz = d.number("state_rate_hz", 5.0)?;
    let obstacles = d.flag("obstacles", true)?;
    let road_rate_hz = d.number("road_rate_hz", 10.0)?;
    let road_length = d.number("road_length", 40.0)?;
    let road_spacing = d.number("road_spacing", 0.5)?;
    // A lanes.yaml: the road ahead's line on the lane's centre. Empty: the plan's.
    let lane_map = d.text("lane_map", "")?;
    // A lanes.yaml whose stops (the map's stop lines) are stops too. Empty: none.
    let map_stops = d.text("map_stops", "")?;
    // A tiles folder whose lane layer (lanemap/) gives both instead: the road ahead's
    // line and edges from its lanes, its stop lines as stops. Empty: lane_map, map_stops.
    let lanemap = d.text("lanemap", "")?;
    // /world/things: wait only for what moves, leave a parked thing to the planner.
    let things = d.flag("things", false)?;
    let things_timeout = d.number("things_timeout", 1.0)?;
    // /perception/voxels/steps (kerbs:=true): a kerb on the road ahead slows the car as an
    // obstacle does (TODO 219).
    let kerbs = d.flag("kerbs", false)?;
    let kerbs_timeout = d.number("kerbs_timeout", 1.0)?;
    // With things: something moving near holds the car (Ben, 16 Nov: "if we see a car
    // people or stuff moving around us we should likely just stop"). m, s, m/s.
    let moving_hold = d.flag("moving_hold", true)?;
    // With things: a pass waits for a gap in the oncoming lane (Ben, 14 Dec).
    let oncoming_hold = d.flag("oncoming_hold", true)?;
    let nearby = Nearby {
        radius: d.number("moving_radius", 10.0)?,
        within: d.number("moving_within", 3.0)?,
        moving: d.number("moving_speed", MOVING)?,
        ..Nearby::default()
    };
    let moving_settle = d.number("moving_settle", 1.5)?;
    // A long hold by something moving (a person pacing across the road): after
    // moving_patience s, only what will be on the road's first moving_gap_ahead m within
    // moving_gap_within s holds the car; back to the full rule once nothing has held it for
    // moving_forget s (17 Dec). 0: never.
    let patience = d.number("moving_patience", 10.0)?;
    let hold_patience = HoldPatience::new(
        if patience > 0.0 {
            patience
        } else {
            f64::INFINITY
        },
        d.number("moving_forget", 10.0)?,
        d.number("moving_gap_within", 1.0)?,
        d.number("moving_gap_ahead", 8.0)?,
    );
    // With things: the stop for people (Ben, 29 Nov: "a max distance they can travel ...
    // make sure we stop"): Mobileye RSS's reachable set, behaviour_core::people.
    let people_on = d.flag("people", true)?;
    let walker = d.number("people_walker", 2.5)?;
    let cyclist = d.number("people_cyclist", 7.0)?;
    let reaction = d.number("people_reaction", 0.5)?;
    // 0: the softer of vehicle.yaml's max_brake and ego's max_deceleration.
    let people_braking = d.number("people_braking", 0.0)?;
    let person_gap = d.number("person_gap", 0.5)?;
    // A walker alongside far up the road is the person stop's, not a hold (15 Dec: rung
    // 7's walker 21 m out held the car when a skewed road ahead swung across it).
    let person_hold_ahead = d.number("person_hold_ahead", 10.0)?;
    // Further on, one crossing the road still holds it (19 Dec: sim-check --movers' cross
    // traffic, an unnamed box and so a person, never held the car from 15 Dec).
    let person_hold_across = d.number("person_hold_across", std::f64::consts::FRAC_PI_4)?;
    // /world/virtual/things (virtual_things:=true; the peer-to-peer world): a second,
    // separate tracker; only its stops and holds join, and its silence holds the car.
    let virtual_on = d.flag("virtual_things", false)?;
    let virtual_timeout = d.number("virtual_things_timeout", 1.0)?;
    // With things: go round something in the way, wait behind traffic (Ben, 19 Dec: "if
    // the car is moving and stopps then we don't want to [pass]"; TODO 0.8 5e).
    let traffic_on = d.flag("traffic_hold", true)?;
    let t = TrafficSettings::default();
    let traffic = TrafficSettings {
        settle: d.number("traffic_settle", t.settle)?,
        person_patience: d.number("person_patience", t.person_patience)?,
        long_wait: d.number("traffic_long_wait", t.long_wait)?,
        slow: d.number("traffic_slow", t.slow)?,
        lot_slow: d.number("traffic_lot_slow", t.lot_slow)?,
        // go_round false (the real car, car.launch.py): wait behind what stands in a lane.
        go_round: d.flag("go_round", t.go_round)?,
        ..t
    };
    let p = Params {
        base_speed,
        stop_distance,
        front,
        half_width,
        stop_gap,
        near_depth,
        plan_timeout,
        things,
        things_timeout,
        moving_hold,
        oncoming_hold,
        nearby,
        road_length,
        road_spacing,
        kerbs_timeout,
        virtual_timeout: virtual_on.then_some(virtual_timeout),
        people: None,
        person_gap,
        person_hold_ahead,
        person_hold_across,
        traffic: traffic_on.then_some(traffic),
    };
    let goal_topics = d.names("goal_status_topics", &["/navigate_to_pose/_action/status"])?;
    for (name, hz) in [
        ("rate_hz", rate_hz),
        ("state_rate_hz", state_rate_hz),
        ("road_rate_hz", road_rate_hz),
    ] {
        if hz.is_nan() || hz <= 0.0 {
            bail!("{name}:={hz}: must be above 0");
        }
    }

    let path = if vehicle_yaml.is_empty() {
        installed_vehicle_yaml()
            .context("vehicle_yaml is empty and aav_description's vehicle.yaml isn't installed")?
    } else {
        PathBuf::from(&vehicle_yaml)
    };
    let car = ActuatorConfig::from_vehicle_yaml(&path)
        .with_context(|| format!("vehicle_yaml {}", path.display()))?;
    let braking = if people_braking > 0.0 {
        people_braking
    } else {
        car.max_brake.min(max_deceleration)
    };
    let mut p = p;
    if people_on {
        p.people = Some(Reach {
            walker: Speed(walker),
            cyclist: Speed(cyclist),
            reaction: Seconds(reaction),
            braking: Braking(braking),
            floor: Speed(floor),
        });
    }
    let profile: SpeedLoopProfile = speed_loop
        .parse()
        .map_err(|e| anyhow::anyhow!("speed_loop:={speed_loop}: {e}"))?;
    let curve = StopCurve::from_car_model(
        &car,
        max_deceleration,
        max_jerk,
        INPUT_DELAY,
        Some(&profile.config()),
    )?;
    let logger = node.logger().clone();
    let trajectory = if trajectory_on {
        // The softer of ego's and the car model's: what the car can do and ego allows.
        // The jerk ego ramps by (2 Dec), and the reverse speed for a reverse leg.
        let limits = Limits::new(
            max_acceleration.min(car.max_accel),
            max_deceleration.min(car.max_brake),
            body.lateral_limit(),
        )?
        .with_jerk(max_jerk)?
        .with_reverse_speed(max_reverse_speed)?;
        log_info!(
            &logger,
            "trajectory on /world/trajectory: {} m/s^2 up, {} m/s^2 down, {} m/s^2 sideways, \
             {} m/s^3",
            fmt_g(limits.max_acceleration()),
            fmt_g(limits.max_deceleration()),
            fmt_g(limits.max_lateral_accel()),
            fmt_g(max_jerk)
        );
        Some((
            node.create_publisher("/world/trajectory".keep_last(1).reliable())?,
            limits,
        ))
    } else {
        None
    };
    let mut stop_lines = StopLines::new(StopLineSettings::default());
    let lanes = if !lanemap.is_empty() {
        // The lane layer, whole and validated: a bad one stops the node from starting.
        let (map, stops, report) =
            lanes::load_lanemap(&lanemap).with_context(|| format!("lanemap {lanemap}"))?;
        log_info!(
            &logger,
            "lane layer {lanemap}: {}, {} stop lines ({}); the road ahead follows the lane \
             centre, each stop line on the plan, its own way, is a stop",
            map.describe(),
            stops.len(),
            report.summary()
        );
        stop_lines.set_map_stops(stops);
        Some(map)
    } else if lane_map.is_empty() {
        None
    } else {
        let map = lanes::load(&lane_map).with_context(|| format!("lane_map {lane_map}"))?;
        log_info!(
            &logger,
            "lane map {lane_map}: {} roads; the road ahead follows the lane centre",
            map.roads().len()
        );
        Some(map)
    };
    // Which lanes it really read, for the web page's Places tab.
    let lanes_loaded = lanes
        .as_ref()
        .map(|map| {
            let from = if lanemap.is_empty() {
                &lane_map
            } else {
                &lanemap
            };
            map_loaded::say(node, map_loaded::Kind::Lanes, from, &map.describe())
        })
        .transpose()?;
    if lanemap.is_empty() && !map_stops.is_empty() {
        let stops =
            lanes::load_stops(&map_stops).with_context(|| format!("map_stops {map_stops}"))?;
        log_info!(
            &logger,
            "map stops {map_stops}: {} stop lines; each on the plan, its own way, is a stop",
            stops.len()
        );
        stop_lines.set_map_stops(stops);
    }
    let machine = Behaviour::new(
        curve,
        Settings {
            base: base_speed,
            floor,
            accel,
            fall,
            ask_after,
            release_hold,
            ..Settings::default()
        },
    )?;
    log_info!(
        &logger,
        "{}; cap {}-{} m/s on the road ahead",
        curve.describe(),
        fmt_g(floor),
        fmt_g(base_speed)
    );

    if let Some(r) = &p.people {
        log_info!(
            &logger,
            "people: a walker {} m/s, a cyclist {} m/s, reaction {} s, braking {} m/s^2: \
             the car slows until nobody could reach its path before it stops",
            fmt_g(r.walker.0),
            fmt_g(r.cyclist.0),
            fmt_g(r.reaction.0),
            fmt_g(r.braking.0)
        );
    }
    let state = BehaviourNode {
        p,
        curve,
        lanes,
        machine,
        tf: Buffer::new(),
        locks: HashMap::new(),
        near: false,
        fence: None,
        plan: Vec::new(),
        plan_time: f64::NEG_INFINITY,
        passing: false,
        point_plan: Vec::new(),
        stop_lines,
        line_lefts: Vec::new(),
        speed: None,
        odom_time: f64::NEG_INFINITY,
        pose: None,
        pose_yaw: 0.0,
        road_line: Vec::new(),
        near_moving: f64::INFINITY,
        near_oncoming: f64::INFINITY,
        crossing_free: false,
        oncoming_seen: std::collections::HashMap::new(),
        person: f64::INFINITY,
        moving_for: MovingFor::new(moving_settle, nearby.moving),
        traffic: Answer::default(),
        departure: None,
        patience: Patience::new(),
        people: People::new(),
        map_yaw: None,
        plan_pass: None,
        plan_ahead: Vec::new(),
        plan_outward: 0.0,
        under_way: PassUnderWay::default(),
        hold_patience,
        gap_rule: false,
        virtual_tracker: VirtualTracker::new(moving_settle),
        ahead: f64::INFINITY,
        kerb: f64::INFINITY,
        kerb_time: f64::NEG_INFINITY,
        odom_pose: None,
        moving: f64::INFINITY,
        things_time: f64::NEG_INFINITY,
        sign: None,
        sign_time: f64::NEG_INFINITY,
        goal_active: false,
        aborted: false,
        seen_aborted: HashSet::new(),
        running: HashMap::new(),
        decision: None,
        said: HashSet::new(),
        pub_state: node.create_publisher("/drivers/nav/behaviour/state")?,
        pub_road: node.create_publisher("/world/road_ahead")?,
        trajectory,
        last_plan: None,
        clock: node.get_clock(),
        logger,
    };
    let watch = Watch::new(node)?;
    let worker = node.create_worker(state);
    let mut keep: Vec<Box<dyn Any>> = vec![Box::new(lanes_loaded)];

    for lock in Lock::ALL {
        keep.push(Box::new(worker.create_subscription(
            lock.topic().keep_last(10),
            watch.worker_sub(lock.topic(), move |s: &mut BehaviourNode, m: Bool| {
                s.locks.insert(lock, m.data);
            }),
        )?));
    }
    keep.push(Box::new(worker.create_subscription(
        "/safety/geofence/state".keep_last(10),
        watch.worker_sub(
            "/safety/geofence/state",
            |s: &mut BehaviourNode, m: Text| s.near = m.data.starts_with("NEAR"),
        ),
    )?));
    keep.push(Box::new(
        worker.create_subscription(
            "/safety/geofence/fence"
                .keep_last(1)
                .reliable()
                .transient_local(),
            watch.worker_sub(
                "/safety/geofence/fence",
                |s: &mut BehaviourNode, m: PolygonStamped| s.on_fence(&m),
            ),
        )?,
    ));
    keep.push(Box::new(worker.create_subscription(
        "/plan".keep_last(10),
        watch.worker_sub("/plan", |s: &mut BehaviourNode, m: Path| {
            s.plan = path_points(&m);
            s.plan_time = s.now();
        }),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "/drivers/nav/planner/status".keep_last(10),
        watch.worker_sub(
            "/drivers/nav/planner/status",
            |s: &mut BehaviourNode, m: DiagnosticStatus| {
                if let Some(how) = m.values.iter().find(|v| v.key == "how") {
                    s.passing = how.value == "pass";
                }
            },
        ),
    )?));
    keep.push(Box::new(
        worker.create_subscription(
            "/drivers/point/plan"
                .keep_last(1)
                .reliable()
                .transient_local(),
            watch.worker_sub("/drivers/point/plan", |s: &mut BehaviourNode, m: Path| {
                s.point_plan = path_points(&m)
            }),
        )?,
    ));
    keep.push(Box::new(worker.create_subscription(
        "/drivers/nav/planner/route_stops".keep_last(1),
        watch.worker_sub(
            "/drivers/nav/planner/route_stops",
            |s: &mut BehaviourNode, m: PoseArray| {
                s.stop_lines.set_lines(
                    m.poses
                        .iter()
                        .map(|p| (p.position.x, p.position.y))
                        .collect(),
                );
            },
        ),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "/localization/odom/local".keep_last(10),
        watch.worker_sub(
            "/localization/odom/local",
            |s: &mut BehaviourNode, m: Odometry| s.on_local(&m),
        ),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "/localization/odom/global".keep_last(10),
        watch.worker_sub(
            "/localization/odom/global",
            |s: &mut BehaviourNode, m: Odometry| {
                s.pose = Some((m.pose.pose.position.x, m.pose.pose.position.y));
                let q = &m.pose.pose.orientation;
                s.pose_yaw =
                    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            },
        ),
    )?));
    if things {
        keep.push(Box::new(worker.create_subscription(
            "/world/things".keep_last(10),
            watch.worker_sub("/world/things", |s: &mut BehaviourNode, m: Things| {
                s.on_things(&m)
            }),
        )?));
    }
    if virtual_on {
        keep.push(Box::new(worker.create_subscription(
            "/world/virtual/things".keep_last(10),
            watch.worker_sub(
                "/world/virtual/things",
                |s: &mut BehaviourNode, m: Things| s.on_virtual_things(&m),
            ),
        )?));
    }
    if kerbs {
        keep.push(Box::new(worker.create_subscription(
            "/perception/voxels/steps".sensor_data_qos(),
            watch.worker_sub(
                "/perception/voxels/steps",
                |s: &mut BehaviourNode, m: PointCloud2| s.on_steps(&m),
            ),
        )?));
    }
    if obstacles {
        keep.push(Box::new(worker.create_subscription(
            "/sensors/lidar/scan".sensor_data_qos(),
            watch.worker_sub(
                "/sensors/lidar/scan",
                |s: &mut BehaviourNode, m: LaserScan| {
                    let ranges: Vec<f64> = m.ranges.iter().map(|&r| f64::from(r)).collect();
                    s.ahead = lane_ahead(
                        &ranges,
                        f64::from(m.angle_min),
                        f64::from(m.angle_increment),
                        s.p.front,
                        s.p.half_width,
                        REACH,
                    );
                },
            ),
        )?));
    }
    keep.push(Box::new(worker.create_subscription(
        "/perception/stop_sign/distance".keep_last(10),
        watch.worker_sub(
            "/perception/stop_sign/distance",
            |s: &mut BehaviourNode, m: PointStamped| s.on_sign(&m),
        ),
    )?));
    for topic in goal_topics {
        let key = topic.clone();
        keep.push(Box::new(worker.create_subscription(
            topic.as_str().keep_last(10),
            watch.worker_sub(
                topic.as_str(),
                move |s: &mut BehaviourNode, m: GoalStatusArray| s.on_status(&m, &key),
            ),
        )?));
    }
    // As tf2's listener: /tf keep last 100; /tf_static latched.
    keep.push(Box::new(worker.create_subscription(
        "/tf".keep_last(100).reliable(),
        watch.worker_sub("/tf", |s: &mut BehaviourNode, m: TFMessage| {
            s.on_tf(&m, false)
        }),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "/tf_static".keep_last(100).reliable().transient_local(),
        watch.worker_sub("/tf_static", |s: &mut BehaviourNode, m: TFMessage| {
            s.on_tf(&m, true)
        }),
    )?));

    keep.push(Box::new(worker.create_timer_repeating(
        Duration::from_secs_f64(1.0 / rate_hz).car_time(node),
        watch.worker_timer(
            "tick",
            Duration::from_secs_f64(1.0 / rate_hz),
            |s: &mut BehaviourNode| s.tick(),
        ),
    )?));
    keep.push(Box::new(worker.create_timer_repeating(
        Duration::from_secs_f64(1.0 / state_rate_hz).car_time(node),
        watch.worker_timer(
            "publish_state",
            Duration::from_secs_f64(1.0 / state_rate_hz),
            |s: &mut BehaviourNode| s.publish_state(),
        ),
    )?));
    keep.push(Box::new(worker.create_timer_repeating(
        Duration::from_secs_f64(1.0 / road_rate_hz).car_time(node),
        watch.worker_timer(
            "publish_road",
            Duration::from_secs_f64(1.0 / road_rate_hz),
            |s: &mut BehaviourNode| s.publish_road(),
        ),
    )?));
    keep.push(Box::new(worker));
    keep.push(Box::new(watch));
    keep.extend(d.finish());
    Ok(keep)
}

impl BehaviourNode {
    /// s, this node's clock (the simulator's with use_sim_time).
    fn now(&self) -> f64 {
        self.clock.now().nsec as f64 * 1e-9
    }

    fn header(&self, frame: &str) -> Header {
        Header {
            stamp: stamp(self.clock.now().nsec),
            frame_id: frame.to_string(),
        }
    }

    // --- inputs ------------------------------------------------------------------------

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

    fn on_fence(&mut self, msg: &PolygonStamped) {
        let corners: Vec<Point> = msg
            .polygon
            .points
            .iter()
            .map(|p| (f64::from(p.x), f64::from(p.y)))
            .collect();
        self.fence = if corners.len() >= 3 {
            match Polygon::new(corners) {
                Ok(fence) => Some(fence),
                Err(e) => {
                    log_error!(&self.logger, "the fence is ignored: {e}");
                    None
                }
            }
        } else {
            None
        };
    }

    fn on_local(&mut self, msg: &Odometry) {
        self.speed = Some(msg.twist.twist.linear.x);
        self.odom_time = self.now();
        let (q, at) = (&msg.pose.pose.orientation, &msg.pose.pose.position);
        let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        self.odom_pose = Some((at.x, at.y, yaw));
    }

    fn on_things(&mut self, msg: &Things) {
        let Some(car) = self.odom_pose else {
            return;
        };
        let seen: Vec<Seen> = msg
            .things
            .iter()
            .map(|t| Seen {
                x: f64::from(t.x),
                y: f64::from(t.y),
                vx: f64::from(t.vx),
                vy: f64::from(t.vy),
                length: f64::from(t.length),
                width: f64::from(t.width),
            })
            .collect();
        // The car's speed: a person walking in counts if they are in the lane by the time
        // the car would reach them (TODO 194).
        let speed = self.speed.map_or(0.0, |v| v.max(0.0));
        // Only what has moved long enough (MovingFor): the parked box flickered into an
        // obstacle stop as the car passed it (17 Nov).
        let now = self.now();
        let tracked: Vec<(u32, bool, Seen)> = msg
            .things
            .iter()
            .zip(&seen)
            .map(|(t, s)| (t.id, t.coasting, *s))
            .collect();
        let sure = self.moving_for.update(now, &tracked);
        let road = self.road_here();
        let oncoming_line = self.oncoming_line();
        // The oncoming check also counts what it is unsure of: a thing starting towards the
        // car, or one seen too briefly for its speed (Ben: "unsure = wait"; 21 Dec).
        let for_oncoming: Vec<Coming> = msg
            .things
            .iter()
            .zip(&seen)
            .filter_map(|(t, s)| {
                let heading = road_heading(&oncoming_line, car, s.x, s.y);
                let recent = self
                    .oncoming_seen
                    .get(&t.id)
                    .is_some_and(|&at| now - at < ONCOMING_KEEP);
                // Counted for itself (not only kept): its time starts again.
                if as_oncoming(s, false, t.seen, false, heading).is_some() {
                    self.oncoming_seen.insert(t.id, now);
                }
                as_oncoming(s, self.moving_for.is_sure(t.id), t.seen, recent, heading)
            })
            .collect();
        self.crossing_free = CrossingGap::default().free(
            &sure,
            car,
            self.p.front,
            &road,
            self.p.half_width,
            self.p.base_speed,
        );
        self.oncoming_seen.retain(|_, at| now - *at < ONCOMING_KEEP);
        self.moving = moving_ahead(
            &sure,
            car,
            Lane {
                front: self.p.front,
                half_width: self.p.half_width,
                reach: REACH,
            },
            MOVING,
            speed,
            Some(Crossing::default()),
        );
        (self.traffic, self.departure) = self.traffic_answer(msg, car);
        // Who is a person (29 Nov): named so, or unnamed and moving long enough; or a
        // person's shape, unnamed, until it is known to stand (26 Dec).
        let shape = self.p.traffic.unwrap_or_default();
        let who: Vec<Option<Who>> = msg
            .things
            .iter()
            .zip(&seen)
            .map(|(t, s)| {
                let unsettled = t.seen < SETTLED_CLOUDS || s.vx.hypot(s.vy) > MOVING;
                let person_shaped = shape.person_shaped(s.length, s.width, t.height.into());
                Who::of(
                    &t.kind,
                    self.moving_for.is_sure(t.id) || (unsettled && person_shaped),
                )
            })
            .collect();
        let free = self.person.is_infinite();
        self.person = match &self.p.people {
            Some(reach) => {
                let people: Vec<Person> = msg
                    .things
                    .iter()
                    .zip(&who)
                    .filter_map(|(t, w)| {
                        w.map(|who| Person {
                            x: f64::from(t.x),
                            y: f64::from(t.y),
                            size: f64::from(t.length.max(t.width)) / 2.0
                                + f64::from(t.position_sigma),
                            who,
                        })
                    })
                    .collect();
                // RSS's proper response: the fastest speed at which nobody could reach the
                // path before the car could stop, as a stop that far on (the stopping
                // law's S(v): its cap is that speed); a stop short of them if even the
                // floor is too fast.
                match people::safe_speed(
                    &people,
                    car,
                    &road,
                    self.p.front,
                    self.p.half_width,
                    self.p.base_speed,
                    reach,
                ) {
                    SafeSpeed::Free => f64::INFINITY,
                    SafeSpeed::Slow(v) => self.curve.distance(v.0),
                    SafeSpeed::Stop(m) => m.along - self.p.front - self.p.person_gap,
                }
            }
            None => f64::INFINITY,
        };
        if free && self.person.is_finite() {
            log_info!(
                &self.logger,
                "slowing for a person: {}",
                self.who_words(msg, &seen, &who, car)
            );
        }
        self.near_moving = if self.p.moving_hold {
            // With people on, their 10 m hold is the person stop's: only what moves onto
            // the road's first person_hold_ahead m holds the car for them (Nearby's
            // radius 0); further on, the person stop slows the car for them.
            let (persons, others): (Vec<Seen>, Vec<Seen>) = if self.p.people.is_some() {
                let mut persons = Vec::new();
                let mut others = Vec::new();
                for ((t, s), w) in msg.things.iter().zip(&seen).zip(&who) {
                    if !self.moving_for.is_sure(t.id) {
                        continue;
                    }
                    if w.is_some() {
                        persons.push(*s);
                    } else {
                        others.push(*s);
                    }
                }
                (persons, others)
            } else {
                (Vec::new(), sure.clone())
            };
            let near = |things: &[Seen], nearby: Nearby| {
                moving_near(things, car, self.p.front, &road, self.p.half_width, nearby)
            };
            let person_rule = Nearby {
                radius: 0.0,
                ahead: self.p.person_hold_ahead,
                across: self.p.person_hold_across,
                ..self.p.nearby
            };
            let full = py_min(near(&others, self.p.nearby), near(&persons, person_rule));
            let gap = self.hold_patience.update(now, full.is_finite());
            if gap && !self.gap_rule {
                log_info!(
                    &self.logger,
                    "held {} s by something moving: now only what will be on the road's first \
                     {} m within {} s holds the car",
                    fmt_g(self.hold_patience.patience),
                    fmt_g(self.hold_patience.ahead),
                    fmt_g(self.hold_patience.within)
                );
            }
            self.gap_rule = gap;
            if gap {
                let rule = &self.hold_patience;
                py_min(
                    near(&others, rule.gap_rule(self.p.nearby)),
                    near(&persons, rule.gap_rule(person_rule)),
                )
            } else {
                full
            }
        } else {
            f64::INFINITY
        };
        // A pass not yet begun waits for a gap in the oncoming lane; once the car is out
        // there, it carries on until it is back in its lane (stopping in the other lane is
        // worse), with the moving hold.
        // The planner's pass, or any plan into the oncoming lane (19 Dec: the lattice round
        // two parked cars pulled out with a car coming; TODO 0.8 5e).
        self.near_oncoming = match (&self.lanes, self.pose, self.p.oncoming_hold) {
            (Some(lanes), Some((x, y)), true) => {
                let out = lanes::left_of_lane(lanes, x, y, self.pose_yaw).unwrap_or(0.0);
                let passing = lanes::pass_stretch(lanes, &self.road_line).filter(|_| self.passing);
                let outward = match passing {
                    Some(_) => lanes::pulls_out(lanes, &self.road_line),
                    None => self.plan_outward,
                };
                let begun = self.under_way.update(out, outward);
                let stretch = passing.or(self.plan_pass);
                let held = self.near_oncoming.is_finite();
                let near = match stretch {
                    Some(stretch) if !begun => oncoming_near(
                        &for_oncoming,
                        car,
                        &oncoming_line,
                        stretch,
                        speed,
                        // Never quicker through the pass than the car may drive: at the
                        // real car's 0.3 m/s it takes three times as long as at 1.
                        Oncoming {
                            pass_speed: Oncoming::default().pass_speed.min(self.p.base_speed),
                            ..Oncoming::default()
                        },
                    ),
                    _ => f64::INFINITY,
                };
                if let (Some((from, to)), true, false) = (stretch, near.is_finite(), held) {
                    log_info!(
                        &self.logger,
                        "the pass waits for the oncoming lane: something {near:.0} m along; the car {out:.1} m out, the line {outward:.1} m further out ahead, in that lane from {from:.0} to {to:.0} m on; may be coming: {}",
                        coming_words(&for_oncoming, car, near)
                    );
                }
                near
            }
            _ => f64::INFINITY,
        };
        self.things_time = self.now();
    }

    /// Who may be a person, the nearest first, for the log: a false stop is found by it.
    fn who_words(&self, msg: &Things, seen: &[Seen], who: &[Option<Who>], car: Car) -> String {
        let mut near: Vec<(f64, String)> = msg
            .things
            .iter()
            .zip(seen)
            .zip(who)
            .filter(|(_, w)| w.is_some())
            .map(|((t, s), _)| {
                let (ahead, left) = from_car(s, car);
                let words = format!(
                    "{} {} {ahead:.1} m ahead {left:+.1} m left, {:.1} x {:.1} x {:.1} m, {:.1} m/s{}, seen {}",
                    t.kind,
                    t.id,
                    s.length,
                    s.width,
                    t.height,
                    s.vx.hypot(s.vy),
                    if self.moving_for.is_sure(t.id) { " surely" } else { "" },
                    t.seen
                );
                (ahead.hypot(left), words)
            })
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let words: Vec<String> = near.into_iter().take(3).map(|(_, w)| w).collect();
        words.join("; ")
    }

    /// The virtual things (`/world/virtual/things`): their own tracker only.
    fn on_virtual_things(&mut self, msg: &Things) {
        let Some(car) = self.odom_pose else {
            return;
        };
        let tracked: Vec<(u32, bool, Seen)> = msg
            .things
            .iter()
            .map(|t| {
                (
                    t.id,
                    t.coasting,
                    Seen {
                        x: f64::from(t.x),
                        y: f64::from(t.y),
                        vx: f64::from(t.vx),
                        vy: f64::from(t.vy),
                        length: f64::from(t.length),
                        width: f64::from(t.width),
                    },
                )
            })
            .collect();
        let now = self.now();
        let road = self.road_here();
        let at = Around {
            car,
            speed: self.speed.unwrap_or(0.0),
            lane: Lane {
                front: self.p.front,
                half_width: self.p.half_width,
                reach: REACH,
            },
            road: &road,
            nearby: self.p.nearby,
        };
        self.virtual_tracker.update(now, &tracked, at);
    }

    /// The virtual things' answer joined into an empty world at `now` (`join`: only adds),
    /// or `None` when they are off.
    fn virtual_joined(&self, now: f64) -> Option<World> {
        let timeout = self.p.virtual_timeout?;
        let mut w = World::at(now);
        join(
            &mut w,
            &self.virtual_tracker.answer(),
            JoinSettings {
                front: self.p.front,
                stop_gap: self.p.stop_gap,
                timeout,
            },
        );
        Some(w)
    }

    /// Pass or wait behind (TODO 0.8 5e): every thing (what moves long enough is the
    /// moving stop's to follow: only the pass beside it is stopped) on the car's own lane line (the lane map's, the pass left
    /// out; without one, the plan), in base_link.
    fn traffic_answer(&mut self, msg: &Things, car: Car) -> (Answer, Option<(f64, f64)>) {
        let (Some(settings), Some((gx, gy))) = (self.p.traffic, self.pose) else {
            return (Answer::default(), None);
        };
        let (cx, cy, yaw) = car;
        let (c, s) = (yaw.cos(), yaw.sin());
        let mut standing: Vec<traffic::Standing> = msg
            .things
            .iter()
            .filter(|t| !(t.coasting && t.seen < GLIMPSED))
            .map(|t| {
                let (dx, dy) = (f64::from(t.x) - cx, f64::from(t.y) - cy);
                let name = if Kind::of(&t.kind) == Kind::Unknown {
                    &t.named
                } else {
                    &t.kind
                };
                traffic::Standing {
                    id: t.id,
                    kind: Kind::of(name),
                    at: (c * dx + s * dy, -s * dx + c * dy),
                    length: f64::from(t.length),
                    width: f64::from(t.width),
                    height: f64::from(t.height),
                    yaw: -yaw,
                    moved: t.moved,
                    still_for: f64::from(t.still_for),
                    // Moving long enough: the moving stop follows it; never passed.
                    moving: self.moving_for.is_sure(t.id),
                    waited: self.traffic.wait.is_some_and(|w| w.id == t.id),
                }
            })
            .collect();
        self.people.keep(&mut standing, &settings);
        // The lane's own centre, the pass left out: what is in the lane is in the way. Where
        // the plan leaves the lane (the pass, or the lattice off the road), the lane walked
        // on along the map instead: what stands there is still in the lane.
        let now = self.now();
        let plan = self.driving(now).0;
        let (spacing, length) = (self.p.road_spacing, self.p.road_length);
        let ahead: Vec<Point> = resample(plan, gx, gy, spacing, length)
            .map(|a| a.iter().map(|p| (p.0, p.1)).collect())
            .unwrap_or_default();
        let departure = self
            .lanes
            .as_ref()
            .and_then(|lanes| lanes::leaves_lane(lanes, &ahead, OUT_OF_LANE));
        let plan_pass = self
            .lanes
            .as_ref()
            .and_then(|lanes| lanes::pass_stretch(lanes, &ahead));
        // In a lot: the car on no road of the lane map, nor its plan for LOT_AHEAD m. There
        // the lot's rules, as without a lane map (22 Dec: with the lane layer the default,
        // a lot read as out of the lane, so a walker not yet known was gone round, not
        // waited for, and walked into the car's side on s-course-walker).
        let in_lot = self.lanes.as_ref().is_some_and(|lanes| {
            lanes::left_of_lane(lanes, gx, gy, self.pose_yaw).is_none()
                && lanes::off_every_road(lanes, &ahead, LOT_AHEAD)
        });
        // Out of its lane now (going round): `left_of_lane` either way, or on no road.
        let out = !in_lot
            && self.lanes.as_ref().is_some_and(|lanes| {
                lanes::left_of_lane(lanes, gx, gy, self.pose_yaw)
                    .is_none_or(|off| off.abs() > OUT_OF_LANE)
            });
        // Where the lane's line stops following the plan: where the plan leaves the lane;
        // or at once, while the car is still in its lane but the plan already runs out of
        // it (the pull-out begun: `leaves_lane` skips a stretch that starts out).
        let starts_out = self.lanes.as_ref().is_some_and(|lanes| {
            ahead.windows(2).next().is_some_and(|w| {
                let heading = (w[1].1 - w[0].1).atan2(w[1].0 - w[0].0);
                lanes::left_of_lane(lanes, w[1].0, w[1].1, heading)
                    .is_none_or(|off| off.abs() > OUT_OF_LANE)
            })
        });
        let cut = departure
            .map(|(from, _)| from)
            .or_else(|| (starts_out && !out).then_some(0.0));
        let lane = self.lanes.as_ref().map(|lanes| {
            let mut line = lanes::lane_line(lanes, plan, (gx, gy), spacing, length, SMOOTH, false)
                .unwrap_or_default();
            if let Some(out) = cut {
                let mut walked = 0.0;
                let keep = line
                    .windows(2)
                    .take_while(|w| {
                        walked += hypot(w[1].0 - w[0].0, w[1].1 - w[0].1);
                        walked <= out
                    })
                    .count()
                    + 1;
                line.truncate(keep.min(line.len()));
            }
            let walked = (line.len().saturating_sub(1)) as f64 * spacing;
            // The lane's way there: the last stretch's, or near the car (a stretch too short
            // to trust: it once walked 33 m back) the car's own.
            let (from, way) = match line.as_slice() {
                [.., a, b] if walked >= WAY_AFTER => (*b, (b.1 - a.1).atan2(b.0 - a.0)),
                [.., b] => (*b, self.pose_yaw),
                [] => ((gx, gy), self.pose_yaw),
            };
            let on = lanes::follow_lane(lanes, from, way, spacing, length - walked);
            line.extend(on.into_iter().skip(1));
            line
        });
        let line_map: Vec<Point> = match &lane {
            Some(line) => line.clone(),
            None => self.road_line.clone(),
        };
        // The stop lines (their `left` puts the bumper on them) and the junctions on it.
        let mut marks: Vec<f64> = self.line_lefts.iter().map(|l| l + self.p.front).collect();
        if let Some(lanes) = &self.lanes {
            let mut walked = 0.0;
            for (i, &(x, y)) in line_map.iter().enumerate() {
                if i > 0 {
                    let (px, py) = line_map[i - 1];
                    walked += hypot(x - px, y - py);
                }
                let mut names = lanes.road_names_at(x, y);
                names.sort();
                names.dedup();
                if names.len() >= 2 {
                    marks.push(walked);
                }
            }
        }
        // The map's heading against odom's, smoothed (about 2 s): the global pose's yaw
        // wanders a few degrees from one tick to the next, which turned the lane's line
        // under the things (odom's, steady) by a metre 20 m on (19 Dec, Ravensim).
        let offset = (self.pose_yaw - yaw)
            .sin()
            .atan2((self.pose_yaw - yaw).cos());
        let smoothed = match self.map_yaw {
            Some(old) => {
                let step = (offset - old).sin().atan2((offset - old).cos());
                old + MAP_YAW_GAIN * step
            }
            None => offset,
        };
        self.map_yaw = Some(smoothed);
        let line_yaw = yaw + smoothed;
        let (gc, gs) = (line_yaw.cos(), line_yaw.sin());
        let line: Vec<Point> = line_map
            .iter()
            .map(|&(x, y)| {
                (
                    gc * (x - gx) + gs * (y - gy),
                    -gs * (x - gx) + gc * (y - gy),
                )
            })
            .collect();
        let road = traffic::Road {
            line: &line,
            marks: &marks,
            lanes: lane.is_some() && !in_lot,
            out,
        };
        let body = traffic::Body {
            front: self.p.front,
            half_width: self.p.half_width,
            gap: self.p.stop_gap,
        };
        let answer = traffic::decide(&standing, &road, &body, &settings).kept_slow(
            self.traffic.slow_for,
            &standing,
            &settings,
        );
        self.plan_pass = plan_pass;
        self.plan_outward = self
            .lanes
            .as_ref()
            .map_or(0.0, |lanes| lanes::pulls_out(lanes, &ahead));
        self.plan_ahead = ahead;
        (answer, departure)
    }

    /// The traffic answer's stops: behind what the car waits for (never past where the
    /// planner's pass pulls out beside it), and the slow speed going round.
    fn traffic_stops(&self) -> Vec<Stop> {
        let mut found = Vec::new();
        if let Some(wait) = &self.traffic.wait {
            // Where the plan leaves the lane, whichever way it goes round (the pass or the
            // lattice): the MPC follows the plan, so the stop comes before it.
            let pass = self.departure;
            let reason = if wait.why.is_traffic() {
                StopReason::Traffic
            } else {
                StopReason::Standing
            };
            let left = traffic::before_the_pass(wait, pass, PASS_BACK);
            if left.is_finite() {
                found.push(Stop::new(reason, left));
            }
        }
        if let Some((v, from)) = self.traffic.slow {
            found.push(Stop::new(
                StopReason::Round,
                from.max(0.0) + self.curve.distance(v),
            ));
        }
        found
    }

    /// The last road ahead's line in base_link (by the global pose), or none.
    fn road_here(&self) -> Vec<Point> {
        self.in_base_link(&self.road_line)
    }

    /// The line the oncoming check looks along, in base_link: the whole plan. The road ahead
    /// ends at a held car: its last 2 m, run on straight, pointed across the verge, where
    /// nothing comes and a car in the other lane is missed (30 Dec, Ravensim).
    fn oncoming_line(&self) -> Vec<Point> {
        let plan = self.in_base_link(&self.plan_ahead);
        if plan.len() < 2 {
            self.road_here()
        } else {
            plan
        }
    }

    /// A line in the map, in base_link (by the global pose), or none.
    fn in_base_link(&self, line: &[Point]) -> Vec<Point> {
        let Some((gx, gy)) = self.pose else {
            return Vec::new();
        };
        let (c, s) = (self.pose_yaw.cos(), self.pose_yaw.sin());
        line.iter()
            .map(|&(x, y)| (c * (x - gx) + s * (y - gy), -s * (x - gx) + c * (y - gy)))
            .collect()
    }

    /// Whether a moving thing near holds the car (fresh things only).
    fn moving_holds(&self, now: f64) -> bool {
        self.p.things
            && now - self.things_time <= self.p.things_timeout
            && self.near_moving.is_finite()
    }

    /// Whether a pass ahead waits for the oncoming lane (fresh things only).
    fn oncoming_holds(&self, now: f64) -> bool {
        self.p.things
            && now - self.things_time <= self.p.things_timeout
            && self.near_oncoming.is_finite()
    }

    /// x (base_link) of what the car slows for: a moving thing, or the scan's; and a kerb
    /// on the road ahead (TODO 219), whichever is nearer: a kerb counts with the things
    /// too (it never moves, and the stop zone stops for it).
    fn obstacle_ahead(&self, now: f64) -> f64 {
        let ahead = if self.p.things && now - self.things_time <= self.p.things_timeout {
            self.moving
        } else {
            self.ahead
        };
        if now - self.kerb_time <= self.p.kerbs_timeout {
            py_min(ahead, self.kerb)
        } else {
            ahead
        }
    }

    /// The kerbs (base_link): the nearest on the road ahead, m along it.
    fn on_steps(&mut self, msg: &PointCloud2) {
        let steps = cloud_xy(msg);
        self.kerb = kerb_ahead(
            &steps,
            &self.road_here(),
            self.p.front,
            self.p.half_width,
            REACH,
        );
        self.kerb_time = self.now();
    }

    /// Keep the sign in odom, at the picture's stamp: a GPS jump moves map, and mustn't
    /// move the sign.
    fn on_sign(&mut self, msg: &PointStamped) {
        let frame = &msg.header.frame_id;
        // A stamp of 0: the newest (tf2's Time()).
        let at = Some(ns(&msg.header.stamp)).filter(|&t| t != 0);
        match self.tf.lookup("odom", frame, at) {
            Ok(t) => {
                let p = t.then(&Transform {
                    translation: [msg.point.x, msg.point.y, msg.point.z],
                    rotation: Transform::IDENTITY.rotation,
                });
                self.sign = Some((p.translation[0], p.translation[1], frame.clone()));
                self.sign_time = self.now();
            }
            Err(e) => {
                // No TF at the picture's stamp: drop the picture, and say why.
                log_warn!(
                    self.logger.throttle(Duration::from_secs(5)),
                    "stop sign dropped: {e}"
                );
            }
        }
    }

    fn on_status(&mut self, msg: &GoalStatusArray, topic: &str) {
        let running = msg.status_list.iter().any(|s| RUNNING.contains(&s.status));
        self.running.insert(topic.to_string(), running);
        self.goal_active = self.running.values().any(|&r| r);
        for s in &msg.status_list {
            if s.status == GoalStatus::STATUS_ABORTED
                && self.seen_aborted.insert(s.goal_info.goal_id.uuid)
            {
                self.aborted = true;
            }
        }
    }

    // --- each tick ---------------------------------------------------------------------

    /// m to the sign's stop: from its camera now to the sign, less the stop distance, and on
    /// past the watcher's line (`stop_lines::SIGN_PAST`).
    fn sign_left(&self) -> Option<f64> {
        let (sx, sy, frame) = self.sign.as_ref()?;
        let t = self.tf.lookup("odom", frame, None).ok()?;
        let range = hypot(sx - t.translation[0], sy - t.translation[1]);
        Some(sign_left(range, self.p.stop_distance))
    }

    /// The plan the car drives, and whose: the point driver's line, or /plan.
    fn driving(&self, now: f64) -> (&[Point], Whose) {
        let fresh = !self.plan.is_empty() && now - self.plan_time < self.p.plan_timeout;
        active_plan(&self.point_plan, &self.plan, fresh)
    }

    fn stops(&self, now: f64) -> Vec<Stop> {
        let mut found = Vec::new();
        if let Some(left) = self.sign_left() {
            if now - self.sign_time < SIGN_FRESH {
                found.push(Stop::new(StopReason::Sign, left));
            }
        }
        let ahead = self.obstacle_ahead(now);
        if ahead.is_finite() {
            found.push(Stop::new(
                StopReason::Obstacle,
                ahead - self.p.front - self.p.stop_gap,
            ));
        }
        if self.person.is_finite()
            && self.p.things
            && now - self.things_time <= self.p.things_timeout
        {
            found.push(Stop::new(StopReason::Person, self.person));
        }
        found.extend(
            self.line_lefts
                .iter()
                .map(|&left| Stop::new(StopReason::StopLine, left)),
        );
        let (plan, whose) = self.driving(now);
        if let (false, Some((gx, gy))) = (plan.is_empty(), self.pose) {
            if self.goal_active || whose == Whose::Point {
                found.push(Stop::new(StopReason::Goal, path_left(plan, gx, gy).0));
            }
            if let Some(fence) = &self.fence {
                let depth = self.p.near_depth;
                let along = along_until(plan, gx, gy, |x, y| fence.depth(x, y) < depth);
                if along.is_finite() {
                    found.push(Stop::new(StopReason::Fence, along));
                }
            }
        }
        // Pass or wait behind (TODO 0.8 5e): fresh things only.
        if self.p.things && now - self.things_time <= self.p.things_timeout {
            found.extend(self.traffic_stops());
        }
        // The virtual things' obstacle, one more stop: it only adds.
        if let Some(w) = self.virtual_joined(now) {
            found.extend(w.stops);
        }
        found
    }

    fn tick(&mut self) {
        let now = self.now();
        let plan = self.driving(now).0.to_vec();
        // Until the way across is free, a line isn't served: the car stands at it. Things gone
        // quiet are not a free way.
        let free = !self.p.things
            || (now - self.things_time <= self.p.things_timeout && self.crossing_free);
        // Standing for the seen sign: its line (the map's) is served too, one stop not two.
        if let (Some(car), true, true) = (
            self.pose,
            self.locks.get(&Lock::StopSign).copied().unwrap_or(false),
            free && self.speed.is_some_and(|v| v.abs() < 0.05),
        ) {
            self.stop_lines.serve_near(&plan, car, self.p.front);
        }
        self.line_lefts =
            self.stop_lines
                .update(now, &plan, self.pose, self.speed, self.p.front, free);
        let world = World {
            now,
            speed: self.speed,
            odom_age: now - self.odom_time,
            locks: self
                .locks
                .iter()
                .filter(|(_, &on)| on)
                .map(|(&l, _)| l)
                .collect::<BTreeSet<_>>(),
            near: self.near,
            stops: self.stops(now),
            sign_age: now - self.sign_time,
            // A drive to a point is a goal too: its line is there while it runs.
            goal_active: self.goal_active || self.point_plan.len() >= 2,
            goal_aborted: self.aborted,
            moving: self.moving_holds(now),
            oncoming: self.oncoming_holds(now),
            virtual_silent: false,
            // The things on but quiet: a hold, never "nothing there" (audit 23 Dec).
            things_silent: self.p.things && {
                // NaN (never heard) counts as silent.
                let age = now - self.things_time;
                age.is_nan() || age > self.p.things_timeout
            },
        };
        // The virtual things' hold OR'd in, their silence a hold of its own.
        let mut world = world;
        if let Some(w) = self.virtual_joined(now) {
            world.moving |= w.moving;
            world.virtual_silent = w.virtual_silent;
        }
        self.aborted = false;
        let mut d = self.machine.step(&world);
        // A long wait behind something: said, never guessed past (TODO 0.8 5e).
        let fresh = self.p.things && now - self.things_time <= self.p.things_timeout;
        let waiting = self.traffic.wait.filter(|w| fresh && !w.follow);
        let long_wait = self.p.traffic.map_or(f64::INFINITY, |t| t.long_wait);
        if let Some(said) = self.patience.update(now, waiting.as_ref(), long_wait) {
            d.warnings.push(said);
        }
        let changed = self
            .decision
            .as_ref()
            .is_none_or(|old| (old.state, &old.reason) != (d.state, &d.reason));
        if changed {
            let why = if d.reason.is_empty() {
                String::new()
            } else {
                format!(": {}", d.reason)
            };
            log_info!(
                &self.logger,
                "{}{why} (cap {:.2} m/s, left {:.1} m)",
                d.state,
                d.cap,
                d.left
            );
        }
        for warning in &d.warnings {
            if !self.said.contains(warning) {
                log_warn!(&self.logger, "{warning}");
            }
        }
        self.said = d.warnings.iter().cloned().collect();
        self.decision = Some(d);
    }

    /// The road ahead: the plan (or its lane's centre) from the car, cut at the end.
    fn publish_road(&mut self) {
        let now = self.now();
        let (plan, _) = self.driving(now);
        let mut plan = plan.to_vec();
        if let (Some(lanes), false, Some(pose)) = (&self.lanes, plan.is_empty(), self.pose) {
            match lanes::lane_line(
                lanes,
                &plan,
                pose,
                self.p.road_spacing,
                self.p.road_length,
                SMOOTH,
                self.passing,
            ) {
                Ok(line) => plan = line,
                Err(e) => log_error!(&self.logger, "the lane line: {e}"),
            }
        }
        let (state, reason) = self.decision.as_ref().map_or_else(
            || (String::new(), String::new()),
            |d| (d.state.to_string(), d.reason.to_string()),
        );
        let options = BuildOptions {
            state: &state,
            reason: &reason,
            spacing: self.p.road_spacing,
            length: self.p.road_length,
        };
        // Going round slowly is a speed, not a place to stop: the machine's cap carries it
        // into the limits (below); as a stop the trajectory crawled at 0.2 m/s towards it.
        let mut stops: Vec<Stop> = self
            .stops(now)
            .into_iter()
            .filter(|s| s.reason != StopReason::Round)
            .collect();
        if self.machine.holding() {
            // Held for something moving: the road ends at the car, so ego holds it at 0.
            stops.push(Stop::new(StopReason::Moving, 0.0));
        }
        let strip = match build(
            &plan,
            self.pose,
            &stops,
            &self.curve,
            self.p.base_speed,
            &options,
        ) {
            Ok(strip) => strip,
            Err(e) => {
                log_error!(&self.logger, "the road ahead: {e}");
                return;
            }
        };
        let strip = match &self.lanes {
            Some(lanes) => lanes::with_edges(strip, lanes, self.passing),
            None => strip,
        };
        // The machine's cap, into the road ahead: ego caps by it (TODO 233).
        let strip = capped(strip, self.decision.as_ref().map_or(0.0, |d| d.cap));
        self.road_line = strip
            .x
            .iter()
            .copied()
            .zip(strip.y.iter().copied())
            .collect();
        let header = self.header("map");
        // The trajectory, with the same stamp: once the odometry has given a speed.
        if let (Some((publisher, limits)), Some(speed)) = (&self.trajectory, self.speed) {
            // From the car's speed and heading, and the last plan's push now (by the time
            // since it was made, not at the point nearest the car: 2 Dec). A plan over 1 s
            // old (or from a clock that went back) says nothing: from 0.
            let accel = self
                .last_plan
                .as_ref()
                .map(|(last, made)| (last, now - made))
                .filter(|(_, since)| (0.0..=1.0).contains(since))
                .map_or(0.0, |(last, since)| last.accel_at(since));
            let start = Start {
                speed,
                accel,
                heading: self.pose.map(|_| self.pose_yaw),
            };
            let plan = trajectory::profile_from(&strip, &start, limits);
            // The message is forward only: none for a reverse leg (the followers then
            // keep their own speed, as with no trajectory).
            let msg = match plan.direction {
                Direction::Forward => trajectory_msg(&plan, header.clone()),
                Direction::Backward => trajectory_msg(&Profile::default(), header.clone()),
            };
            if let Err(e) = publisher.publish(msg) {
                log_error!(&self.logger, "trajectory: {e}");
            }
            self.last_plan = Some((plan, now));
        }
        let msg = road_msg(&strip, header);
        if let Err(e) = self.pub_road.publish(msg) {
            log_error!(&self.logger, "road_ahead: {e}");
        }
    }

    fn publish_state(&mut self) {
        // What the car waits behind (TODO 0.8 5e), '-' for nothing: the planner holds the
        // lane while it says so (no pass, no lattice round it).
        let now = self.now();
        let fresh = self.p.things && now - self.things_time <= self.p.things_timeout;
        // Held for something moving near (WAIT(moving): cross traffic, a person walking
        // across), the car waits too: the planner holds the lane, never plans round a thing
        // that moves (20 Dec: its plans swung wide round a car crossing ahead).
        let moving = self
            .decision
            .as_ref()
            .is_some_and(|d| d.state == State::Wait && d.reason == Reason::Moving);
        let behind = match self.traffic.wait.filter(|_| fresh) {
            Some(w) => format!(
                "{:.1} m, {}, thing {}",
                w.near - self.p.front,
                w.why.as_str(),
                w.id
            ),
            None if moving => "0.0 m, moving".to_string(),
            None => "-".to_string(),
        };
        // Going round a person (20 Dec): the planner's pass is wider than a box's.
        let person = match self
            .traffic
            .slow_for
            .filter(|_| fresh && self.traffic.round_person)
        {
            Some(id) => format!("thing {id}"),
            None => "-".to_string(),
        };
        let Some(d) = &self.decision else {
            return;
        };
        let level = if !d.warnings.is_empty() || d.state == State::Ask {
            DiagnosticStatus::WARN
        } else {
            DiagnosticStatus::OK
        };
        let why = if d.reason.is_empty() {
            String::new()
        } else {
            format!(": {}", d.reason)
        };
        let msg = DiagnosticStatus {
            level,
            name: "behaviour".into(),
            message: format!("{}{why}", d.state),
            values: diagnostic(d)
                .into_iter()
                .chain([("wait_behind", behind), ("round_person", person)])
                .map(|(key, value)| KeyValue {
                    key: key.into(),
                    value,
                })
                .collect(),
            ..Default::default()
        };
        if let Err(e) = self.pub_state.publish(msg) {
            log_error!(&self.logger, "behaviour/state: {e}");
        }
    }
}

/// A cloud's (x, y) points (float32 fields x and y); none without them.
fn cloud_xy(msg: &PointCloud2) -> Vec<Point> {
    let offset = |name: &str| {
        msg.fields
            .iter()
            .find(|f| f.name == name && f.datatype == PointField::FLOAT32)
            .map(|f| f.offset as usize)
    };
    let (Some(ox), Some(oy)) = (offset("x"), offset("y")) else {
        return Vec::new();
    };
    let step = msg.point_step as usize;
    if step == 0 {
        return Vec::new();
    }
    let read = |at: usize| {
        msg.data.get(at..at + 4).map(|b| {
            let bytes = [b[0], b[1], b[2], b[3]];
            f64::from(if msg.is_bigendian {
                f32::from_be_bytes(bytes)
            } else {
                f32::from_le_bytes(bytes)
            })
        })
    };
    (0..(msg.width as usize) * (msg.height as usize))
        .map_while(|i| Some((read(i * step + ox)?, read(i * step + oy)?)))
        .collect()
}

/// The message for a strip (road_ahead_ros.py's `to_msg`).
fn road_msg(strip: &Strip, header: Header) -> RoadAhead {
    let narrow = |v: &[f64]| v.iter().map(|&x| x as f32).collect::<Vec<f32>>();
    RoadAhead {
        header,
        spacing: strip.spacing as f32,
        x: narrow(&strip.x),
        y: narrow(&strip.y),
        heading: narrow(&strip.heading),
        speed_limit: narrow(&strip.speed_limit),
        left_hard: narrow(&strip.left_hard),
        right_hard: narrow(&strip.right_hard),
        left_soft: narrow(&strip.left_soft),
        right_soft: narrow(&strip.right_soft),
        stops: strip
            .stops
            .iter()
            .map(|s| StopPoint {
                along: s.along as f32,
                reason: s.reason.to_string(),
                kind: s.kind.code(),
            })
            .collect(),
        end: strip.end as f32,
        state: strip.state.clone(),
        reason: strip.reason.clone(),
    }
}

/// The message for a trajectory.
fn trajectory_msg(plan: &Profile, header: Header) -> Trajectory {
    let narrow = |v: &[f64]| v.iter().map(|&x| x as f32).collect::<Vec<f32>>();
    Trajectory {
        header,
        spacing: plan.spacing as f32,
        x: narrow(&plan.x),
        y: narrow(&plan.y),
        heading: narrow(&plan.heading),
        speed: narrow(&plan.speed),
        accel: narrow(&plan.accel),
        time: narrow(&plan.time),
        curvature: narrow(&plan.curvature),
        source: "behaviour".into(),
    }
}

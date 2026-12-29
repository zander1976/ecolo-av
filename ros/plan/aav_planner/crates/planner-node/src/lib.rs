//! `planner`'s node, as a library: its own program (`main.rs`, binary `planner`) and the
//! navigation group (`aav_nav_group`, every navigation node in one program) both run it
//! from here, so the two answer the same. The program's own docstring (`main.rs`) says
//! what the node subscribes, publishes, serves and calls.
use std::any::Any;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context as _, Result};
use costmap::{Arrival, Grid, Patience};
use futures::channel::oneshot;
use lattice_planner::join::SmoothJoin;
use lattice_planner::lane::{
    roads_from_json, How, JoinedBy, LaneRouter, LaneSettings, CLOTHOID_TRANSITION,
};
use lattice_planner::steps;
use lattice_planner::{cusps, length, planner_from_json, Plan, PlanError, Pose};
use rclrs::*;
use ros_env::builtin_interfaces::msg::{Duration as DurationMsg, Time};
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::geometry_msgs::msg::{Point, Pose as PoseMsg, PoseArray, PoseStamped, Quaternion};
use ros_env::nav2_msgs::action::{
    ComputePathThroughPoses, ComputePathThroughPoses_Result as ThroughAnswer, ComputePathToPose,
    ComputePathToPose_Result as Answer,
};
use ros_env::nav2_msgs::msg::{Costmap as CostmapMsg, CostmapUpdate};
use ros_env::nav2_msgs::srv::{IsPathValid, IsPathValid_Request, IsPathValid_Response};
use ros_env::nav_msgs::msg::Path;
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use serde_json::Value;
use watch_rclrs::Watch;

/// s: a /tf transform older than this is no pose (robot_localization sends at 30 Hz).
const TRANSFORM_TIMEOUT: f64 = 1.0;
/// s a goal waits for a current costmap and pose before it fails (node clock): Nav2's
/// planner waits its `costmap_update_timeout` (1 s) instead of failing at once. Without the
/// wait, one late costmap (2.0x s against 2.0) or one slow transform (1.2 s against 1.0)
/// failed the goal, and a TF error is one the navigator drops the goal on (17 Dec).
const INPUT_WAIT: f64 = 1.0;
/// The same wait at most in wall time, whatever the node's clock does (a paused sim).
const INPUT_WAIT_WALL: Duration = Duration::from_secs(5);
/// Between tries.
const INPUT_RETRY: Duration = Duration::from_millis(50);

const ACTION: &str = "/drivers/nav/planner/compute_path_to_pose";
const THROUGH_ACTION: &str = "/drivers/nav/planner/compute_path_through_poses";
const PLAN_TOPIC: &str = "/plan";
const STATUS_TOPIC: &str = "/drivers/nav/planner/status";
const ROUTE_TOPIC: &str = "/drivers/nav/planner/route";
const STOPS_TOPIC: &str = "/drivers/nav/planner/route_stops";
const BEHAVIOUR_TOPIC: &str = "/drivers/nav/behaviour/state";
/// s: the behaviour's word that it waits behind something holds the lane this long (it
/// says so at 5 Hz).
const HOLD_FOR: f64 = 1.0;

/// How a plan takes the lane, by the behaviour's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LaneMode {
    /// As planned: a pass round what is parked in it.
    Free,
    /// Waiting behind something: the lane held, nothing gone round (TODO 0.8 5e).
    Hold,
    /// Going round a person: the pass wider than a box's (20 Dec).
    RoundPerson,
}

impl LaneMode {
    fn apply(self, lanes: Arc<LaneRouter>) -> Arc<LaneRouter> {
        match self {
            Self::Free => lanes,
            Self::Hold => Arc::new(lanes.holding()),
            Self::RoundPerson => Arc::new(lanes.round_person()),
        }
    }
}

/// Builds the node `planner` on `executor` and spins it until the executor is halted
/// (Ctrl-C in its own program; the group halts every part's).
///
/// # Errors
///
/// A missing or bad parameter, a topic, service or action that can't be made, or a
/// failure while spinning.
pub fn run(executor: &mut Executor) -> Result<()> {
    let node = executor.create_node("planner")?;

    let mut handles: Vec<Box<dyn Any>> = Vec::new();
    let mut text_param = |name: &str, default: &str| -> Result<String> {
        let p = node
            .declare_parameter::<Arc<str>>(name)
            .default(default.into())
            .read_only()
            .with_context(|| format!("parameter {name} (text)"))?;
        let value = p.get().to_string();
        handles.push(Box::new(p));
        Ok(value)
    };
    let settings_json = text_param("settings", "")?;
    let costmap_topic = text_param("costmap_topic", "/global_costmap/costmap_raw")?;
    let updates_topic = text_param("costmap_updates_topic", "")?;
    let latched = text_param("costmap_latched", "true")? == "true";
    let valid_service = text_param("is_path_valid_service", "")?;
    let frames = Frames {
        map: text_param("map_frame", "map")?,
        odom: text_param("odom_frame", "odom")?,
        base: text_param("base_frame", "base_link")?,
    };
    if settings_json.trim().is_empty() {
        bail!("the settings parameter is empty: navigation.launch.py planner:=own sets it");
    }
    let spec: Value = serde_json::from_str(&settings_json).context("settings: JSON")?;
    let planner = Arc::new(planner_from_json(&spec)?);
    // s: a costmap older than this is not planned on (planner_server's
    // costmap_update_timeout, plus the global costmap's publish period).
    let costmap_timeout = match &spec["costmap_timeout"] {
        Value::Null => 2.0,
        v => v
            .as_f64()
            .ok_or_else(|| anyhow!("costmap_timeout: a number is needed"))?,
    };
    let planner_through = Arc::clone(&planner);
    // path:=lane: the lane-centre planner, the lattice joining its ends.
    let lanes = match &spec["lanes"] {
        Value::Null => None,
        block => {
            // lane_pass:=false: a blocked lane line is the lattice's, as before 16 Nov.
            let settings = LaneSettings {
                pass: if block["pass"].as_bool().unwrap_or(true) {
                    LaneSettings::default().pass
                } else {
                    None
                },
                // lane_corners:=clothoid: clothoid, arc, clothoid (TODO 211, a
                // challenger); else circle arcs.
                transition: if block["corners"].as_str() == Some("clothoid") {
                    CLOTHOID_TRANSITION
                } else {
                    0.0
                },
                // The smooth join (1 Dec; the only one since 3 Dec): a quintic ease onto
                // the line over about 3 s at the planned speed.
                smooth_join: SmoothJoin {
                    speed: block["join_speed"].as_f64().unwrap_or(1.0),
                    ..SmoothJoin::default()
                },
                ..LaneSettings::default()
            };
            // lane_graph:=lanemap: {"lanemap": "<tiles folder>"}, the lane layer loaded
            // whole; a folder without it, a missing tile or a validator error: no start.
            // Else lanes.yaml's roads. A Lanelet2 .osm is never read here: lanemap-import
            // makes the lane layer from one (the lane layer plan's step 10).
            Some(Arc::new(match block["lanemap"].as_str() {
                Some(dir) => LaneRouter::from_lanemap(std::path::Path::new(dir), settings)
                    .map_err(|e| anyhow!("lanes: lane_graph:=lanemap: {e}"))?,
                None => LaneRouter::new(
                    roads_from_json(block).map_err(|e| anyhow!("lanes: {e}"))?,
                    settings,
                ),
            }))
        }
    };
    let lanes_through = lanes.clone();
    log_info!(
        node.logger(),
        "{} (ours){}; costmap {costmap_topic}",
        planner.describe(),
        lanes.as_ref().map_or(String::new(), |l| format!(
            "; along the lane map's lanes ({}), the lattice off it",
            l.describe()
        ))
    );

    let core = Core {
        frames,
        grid: None,
        costmap_heard: Arrival::new(),
        costmap_timeout,
        map_odom: None,
        odom_base: None,
        plan_pub: node.create_publisher(PLAN_TOPIC)?,
        route_pub: node.create_publisher(ROUTE_TOPIC)?,
        stops_pub: node.create_publisher(STOPS_TOPIC)?,
        status: node.create_publisher(STATUS_TOPIC)?,
        clock: node.get_clock(),
        logger: node.logger().clone(),
        plans: 0,
        failures: 0,
        behind_heard: None,
        held: false,
        person_heard: None,
        wide: false,
    };
    let watch = Watch::new(&node)?;
    let worker = node.create_worker(core);
    let full = if latched {
        costmap_topic
            .as_str()
            .keep_last(1)
            .reliable()
            .transient_local()
    } else {
        costmap_topic.as_str().keep_last(1).reliable()
    };
    let mut keep: Vec<Box<dyn Any>> = vec![
        Box::new(worker.create_subscription(
            full,
            watch.worker_sub(&costmap_topic, |s: &mut Core, msg: CostmapMsg| {
                s.on_costmap(&msg)
            }),
        )?),
        Box::new(worker.create_subscription(
            "/tf",
            watch.worker_sub("/tf", |s: &mut Core, msg: TFMessage| s.on_tf(&msg)),
        )?),
        // The behaviour's word: it waits behind something in the lane (TODO 0.8 5e).
        Box::new(worker.create_subscription(
            BEHAVIOUR_TOPIC,
            watch.worker_sub(BEHAVIOUR_TOPIC, |s: &mut Core, msg: DiagnosticStatus| {
                s.on_behaviour(&msg)
            }),
        )?),
    ];
    if !valid_service.is_empty() {
        keep.push(Box::new(worker.create_service::<IsPathValid, _>(
            valid_service.as_str(),
            |s: &mut Core, req: IsPathValid_Request| s.is_path_valid(&req.path),
        )?));
    }
    if !updates_topic.is_empty() {
        keep.push(Box::new(
            worker.create_subscription(
                updates_topic
                    .as_str()
                    .keep_last(10)
                    .reliable()
                    .transient_local(),
                watch.worker_sub(&updates_topic, |s: &mut Core, msg: CostmapUpdate| {
                    s.on_update(&msg)
                }),
            )?,
        ));
    }

    let goals = worker.clone();
    let _server = node.create_action_server::<ComputePathToPose, _>(
        ACTION,
        move |requested: RequestedGoal<ComputePathToPose>| {
            let worker = goals.clone();
            let planner = Arc::clone(&planner);
            let lanes = lanes.clone();
            async move {
                let goal = requested.accept().execute();
                let asked = goal.goal().clone();
                // The newest costmap and the car's pose, from the worker.
                let inputs = current_inputs(
                    &worker,
                    vec![asked.goal.clone()],
                    asked.use_start,
                    asked.start.clone(),
                )
                .await;
                let (grid, start, goal_poses, stamp) = match inputs {
                    Ok(i) => i,
                    Err((code, why)) => {
                        let _ = worker.run(move |s: &mut Core| s.failed(code, &why)).await;
                        return goal.aborted_with(answer_error(code, "see the status"));
                    }
                };
                // Waiting behind something in the lane: hold it, go round nothing.
                let mode = worker
                    .run(|s: &mut Core| s.lane_mode())
                    .await
                    .unwrap_or(LaneMode::Free);
                let lanes = lanes.map(|l| mode.apply(l));
                let stop = Arc::new(AtomicBool::new(false));
                let stop_thread = Arc::clone(&stop);
                let (done, finished) = oneshot::channel();
                std::thread::spawn(move || {
                    let stop = || stop_thread.load(Ordering::Relaxed);
                    let goal = goal_poses[0];
                    // On an error, how it was planned: the lane map's fallback, and where
                    // the goal was (the campus's far goals, 15 Dec).
                    let far = steps::describe(&grid, &start, &goal, planner.settings().far_step);
                    let r = match &lanes {
                        Some(l) => l
                            .plan_explained(&planner, &grid, &start, &goal, &stop)
                            .map(|p| (p.plan, Some((p.how, p.joins)), p.cut, (p.route, p.stops)))
                            .map_err(|(e, how)| (e, format!("{}; {far}", how_words(how)))),
                        None => steps::plan_toward(&planner, &grid, &start, &goal, &stop)
                            .map(|(p, cut)| (p, None, cut, (vec![start, goal], Vec::new())))
                            .map_err(|e| (e, format!("no lane map; {far}"))),
                    };
                    let _ = done.send(r);
                });
                match goal.until_cancel_requested(finished).await {
                    Ok(Ok(Ok((plan, how, cut, route)))) => {
                        let reply = worker
                            .run(move |s: &mut Core| {
                                s.succeeded(&plan, how, cut, &route.0, &route.1, stamp)
                            })
                            .await;
                        match reply {
                            Ok(a) => goal.succeeded_with(a),
                            Err(_) => goal.aborted_with(answer_error(Answer::UNKNOWN, "stopping")),
                        }
                    }
                    Ok(Ok(Err((e, how)))) => {
                        let code = error_code(e);
                        let text = format!("{e} (planned as: {how})");
                        let _ = worker.run(move |s: &mut Core| s.failed(code, &text)).await;
                        goal.aborted_with(answer_error(code, &e.to_string()))
                    }
                    Ok(Err(_)) => goal.aborted_with(answer_error(Answer::UNKNOWN, "lost")),
                    Err(_) => {
                        stop.store(true, Ordering::Relaxed);
                        goal.begin_cancelling()
                            .cancelled_with(answer_error(Answer::NONE, "cancelled"))
                    }
                }
            }
        },
    )?;

    let goals = worker.clone();
    let _through = node.create_action_server::<ComputePathThroughPoses, _>(
        THROUGH_ACTION,
        move |requested: RequestedGoal<ComputePathThroughPoses>| {
            let worker = goals.clone();
            let planner = Arc::clone(&planner_through);
            let lanes = lanes_through.clone();
            async move {
                let goal = requested.accept().execute();
                let asked = goal.goal().clone();
                if asked.goals.is_empty() {
                    return goal.aborted_with(through_error(
                        ThroughAnswer::NO_VIAPOINTS_GIVEN,
                        "no goals given",
                    ));
                }
                let inputs = current_inputs(
                    &worker,
                    asked.goals.clone(),
                    asked.use_start,
                    asked.start.clone(),
                )
                .await;
                let (grid, start, goal_poses, stamp) = match inputs {
                    Ok(i) => i,
                    Err((code, why)) => {
                        let _ = worker.run(move |s: &mut Core| s.failed(code, &why)).await;
                        return goal.aborted_with(through_error(code + 100, "see the status"));
                    }
                };
                let mode = worker
                    .run(|s: &mut Core| s.lane_mode())
                    .await
                    .unwrap_or(LaneMode::Free);
                let lanes = lanes.map(|l| mode.apply(l));
                let stop = Arc::new(AtomicBool::new(false));
                let stop_thread = Arc::clone(&stop);
                let (done, finished) = oneshot::channel();
                std::thread::spawn(move || {
                    let stop = || stop_thread.load(Ordering::Relaxed);
                    let r = match &lanes {
                        Some(l) => l
                            .plan_through(&planner, &grid, &start, &goal_poses, &stop)
                            .map(|p| (p.plan, Some((p.how, p.joins)), p.cut, (p.route, p.stops))),
                        None => planner
                            .plan_through(&grid, &start, &goal_poses, &stop)
                            .map(|p| {
                                let route = std::iter::once(start).chain(goal_poses).collect();
                                (p, None, false, (route, Vec::new()))
                            }),
                    };
                    let _ = done.send(r);
                });
                match goal.until_cancel_requested(finished).await {
                    Ok(Ok(Ok((plan, how, cut, route)))) => {
                        let reply = worker
                            .run(move |s: &mut Core| {
                                s.succeeded(&plan, how, cut, &route.0, &route.1, stamp)
                            })
                            .await;
                        match reply {
                            Ok(a) => goal.succeeded_with(ThroughAnswer {
                                path: a.path,
                                planning_time: a.planning_time,
                                error_code: ThroughAnswer::NONE,
                                error_msg: String::new(),
                            }),
                            Err(_) => {
                                goal.aborted_with(through_error(ThroughAnswer::UNKNOWN, "stopping"))
                            }
                        }
                    }
                    Ok(Ok(Err((leg, e)))) => {
                        // Nav2's through-poses codes are its to-pose ones plus 100.
                        let code = error_code(e);
                        let text = format!("leg {}: {e}", leg + 1);
                        let reply = text.clone();
                        let _ = worker.run(move |s: &mut Core| s.failed(code, &text)).await;
                        let through = if code == Answer::NONE {
                            code
                        } else {
                            code + 100
                        };
                        goal.aborted_with(through_error(through, &reply))
                    }
                    Ok(Err(_)) => goal.aborted_with(through_error(ThroughAnswer::UNKNOWN, "lost")),
                    Err(_) => {
                        stop.store(true, Ordering::Relaxed);
                        goal.begin_cancelling()
                            .cancelled_with(through_error(ThroughAnswer::NONE, "cancelled"))
                    }
                }
            }
        },
    )?;

    executor.spin(SpinOptions::default()).first_error()?;
    drop((keep, handles));
    Ok(())
}

fn error_code(e: PlanError) -> u16 {
    match e {
        PlanError::StartOutsideMap => Answer::START_OUTSIDE_MAP,
        PlanError::GoalOutsideMap => Answer::GOAL_OUTSIDE_MAP,
        PlanError::StartOccupied => Answer::START_OCCUPIED,
        PlanError::GoalOccupied => Answer::GOAL_OCCUPIED,
        PlanError::Timeout => Answer::TIMEOUT,
        PlanError::NoValidPath => Answer::NO_VALID_PATH,
        PlanError::Cancelled => Answer::NONE,
        PlanError::WrongResolution => Answer::UNKNOWN,
    }
}

fn through_error(code: u16, why: &str) -> ThroughAnswer {
    ThroughAnswer {
        error_code: code,
        error_msg: why.into(),
        ..Default::default()
    }
}

/// How a lane plan was made, in words, for a log.
fn how_words(how: How) -> String {
    match how {
        How::Lane(m) => format!("lane, {m:.0} m of it"),
        How::Pass(m, d) => format!("lane, {m:.0} m, passing {d:.2} m left"),
        How::Lattice(why) => format!("lattice ({})", why.word()),
    }
}

fn answer_error(code: u16, why: &str) -> Answer {
    Answer {
        error_code: code,
        error_msg: why.into(),
        ..Default::default()
    }
}

struct Frames {
    map: String,
    odom: String,
    base: String,
}

/// The worker's payload.
struct Core {
    frames: Frames,
    /// The newest costmap, shared with the planning threads.
    grid: Option<Arc<Grid>>,
    /// When the costmap (or a patch to it) last arrived.
    costmap_heard: Arrival,
    /// s: older than this, a goal fails with TIMEOUT (Nav2's PlannerTimedOut).
    costmap_timeout: f64,
    /// map -> odom and odom -> base_link, each with when it arrived (s).
    map_odom: Option<(Pose, f64)>,
    odom_base: Option<(Pose, f64)>,
    plan_pub: Publisher<Path>,
    route_pub: Publisher<Path>,
    stops_pub: Publisher<PoseArray>,
    status: Publisher<DiagnosticStatus>,
    clock: Clock,
    logger: Logger,
    plans: u64,
    failures: u64,
    /// s: when the behaviour last said it waits behind something in the lane (TODO 0.8
    /// 5e: its state's `wait_behind`): the plans hold the lane, nothing gone round.
    behind_heard: Option<f64>,
    /// The last plan held the lane.
    held: bool,
    /// s: when the behaviour last said it goes round a person (its state's
    /// `round_person`, 20 Dec): the pass is wider than a box's.
    person_heard: Option<f64>,
    /// The last plan went round a person, wide.
    wide: bool,
}

/// Poses as a Path's, each with `header`.
fn stamped(header: &Header, poses: &[Pose]) -> Vec<PoseStamped> {
    poses
        .iter()
        .map(|p| PoseStamped {
            header: header.clone(),
            pose: PoseMsg {
                position: ros_env::geometry_msgs::msg::Point {
                    x: p.x,
                    y: p.y,
                    z: 0.0,
                },
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: (p.yaw / 2.0).sin(),
                    w: (p.yaw / 2.0).cos(),
                },
            },
        })
        .collect()
}

fn yaw_of(q: &Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

fn pose_of(p: &PoseMsg) -> Pose {
    Pose::new(p.position.x, p.position.y, yaw_of(&p.orientation))
}

/// b placed in a's frame: a ∘ b.
fn compose(a: &Pose, b: &Pose) -> Pose {
    let (s, c) = a.yaw.sin_cos();
    Pose::new(
        a.x + c * b.x - s * b.y,
        a.y + s * b.x + c * b.y,
        lattice_planner::curves::wrap(a.yaw + b.yaw),
    )
}

type Inputs = (Arc<Grid>, Pose, Vec<Pose>, Time);

/// Why a goal can't be planned now: an error code and the words for the status.
enum Refusal {
    /// The costmap or the car's pose is old, or not here yet: worth a short wait.
    NotCurrent(u16, String),
    /// Wrong whatever the wait: a goal or a start in another frame.
    Wrong(u16, String),
}

/// The goal's inputs once they are current: asked again every [`INPUT_RETRY`] while the
/// costmap or the pose is too old, for [`INPUT_WAIT`] s of the node's clock (at most
/// [`INPUT_WAIT_WALL`]); then the last refusal, as before.
async fn current_inputs(
    worker: &Worker<Core>,
    goals: Vec<PoseStamped>,
    use_start: bool,
    start: PoseStamped,
) -> Result<Inputs, (u16, String)> {
    let stopping = || (Answer::UNKNOWN, "the node is stopping".to_string());
    let began_wall = Instant::now();
    let began = worker
        .run(|s: &mut Core| s.now())
        .await
        .map_err(|_| stopping())?;
    let patience = Patience::new(began, INPUT_WAIT);
    loop {
        let (goals, start) = (goals.clone(), start.clone());
        let (answer, now) = worker
            .run(move |s: &mut Core| (s.inputs(&goals, use_start, &start), s.now()))
            .await
            .map_err(|_| stopping())?;
        match answer {
            Ok(inputs) => return Ok(inputs),
            Err(Refusal::NotCurrent(..))
                if patience.waiting(now) && began_wall.elapsed() < INPUT_WAIT_WALL =>
            {
                pause(INPUT_RETRY).await;
            }
            Err(Refusal::NotCurrent(code, why) | Refusal::Wrong(code, why)) => {
                return Err((code, why))
            }
        }
    }
}

/// Wait without holding the executor: a thread sleeps, then wakes the task.
async fn pause(how_long: Duration) {
    let (wake, woken) = oneshot::channel();
    std::thread::spawn(move || {
        std::thread::sleep(how_long);
        let _ = wake.send(());
    });
    let _ = woken.await;
}

impl Core {
    fn on_costmap(&mut self, msg: &CostmapMsg) {
        let m = &msg.metadata;
        if msg.header.frame_id.trim_start_matches('/') != self.frames.map {
            log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "the costmap is in {}, not {}: ignored",
                msg.header.frame_id,
                self.frames.map
            );
            return;
        }
        let (w, h) = (m.size_x as usize, m.size_y as usize);
        if msg.data.len() != w * h {
            return;
        }
        let mut grid = Grid::new(
            (m.origin.position.x, m.origin.position.y),
            f64::from(m.resolution),
            w,
            h,
            0,
        );
        grid.data.clone_from(&msg.data);
        self.grid = Some(Arc::new(grid));
        self.costmap_heard.mark(self.now());
    }

    fn now(&self) -> f64 {
        self.clock.now().nsec as f64 * 1e-9
    }

    /// The behaviour's state: `wait_behind` other than `-` holds the lane (TODO 0.8 5e).
    fn on_behaviour(&mut self, msg: &DiagnosticStatus) {
        let behind = msg
            .values
            .iter()
            .any(|v| v.key == "wait_behind" && v.value != "-" && !v.value.is_empty());
        self.behind_heard = behind.then(|| self.now());
        let person = msg
            .values
            .iter()
            .any(|v| v.key == "round_person" && v.value != "-" && !v.value.is_empty());
        self.person_heard = person.then(|| self.now());
    }

    /// How plans take the lane now: held (the behaviour waits behind something), wide
    /// round a person (it goes round one), or as they are.
    fn lane_mode(&mut self) -> LaneMode {
        let now = self.now();
        self.held = self.behind_heard.is_some_and(|t| now - t <= HOLD_FOR);
        self.wide = !self.held && self.person_heard.is_some_and(|t| now - t <= HOLD_FOR);
        if self.held {
            LaneMode::Hold
        } else if self.wide {
            LaneMode::RoundPerson
        } else {
            LaneMode::Free
        }
    }

    /// Nav2's partial update: a rectangle of new costs.
    fn on_update(&mut self, msg: &CostmapUpdate) {
        let Some(grid) = self.grid.as_mut() else {
            return;
        };
        let (x0, y0) = (msg.x as usize, msg.y as usize);
        let (w, h) = (msg.size_x as usize, msg.size_y as usize);
        if x0 + w > grid.width || y0 + h > grid.height || msg.data.len() != w * h {
            return;
        }
        // Copy on write: a planning thread may still hold the old one.
        let grid = Arc::make_mut(grid);
        for row in 0..h {
            let at = (y0 + row) * grid.width + x0;
            grid.data[at..at + w].copy_from_slice(&msg.data[row * w..(row + 1) * w]);
        }
        self.costmap_heard.mark(self.now());
    }

    fn on_tf(&mut self, msg: &TFMessage) {
        for t in &msg.transforms {
            let parent = t.header.frame_id.trim_start_matches('/');
            let child = t.child_frame_id.trim_start_matches('/');
            let r = &t.transform;
            let pose = Pose::new(r.translation.x, r.translation.y, yaw_of(&r.rotation));
            if parent == self.frames.map && child == self.frames.odom {
                self.map_odom = Some((pose, self.now()));
            } else if parent == self.frames.odom && child == self.frames.base {
                self.odom_base = Some((pose, self.now()));
            }
        }
    }

    /// Nav2's IsPathValid: invalid from the pose nearest the car on, where a pose sits on
    /// a lethal or inscribed cell (`Grid::blocked_along`).
    fn is_path_valid(&self, path: &Path) -> IsPathValid_Response {
        let invalid = |indices: Vec<i32>| IsPathValid_Response {
            is_valid: false,
            invalid_pose_indices: indices,
        };
        let frame = path.header.frame_id.trim_start_matches('/');
        let now = self.now();
        let grid = match &self.grid {
            Some(g) if self.costmap_heard.fresh(now, self.costmap_timeout) => g,
            _ => return invalid(Vec::new()),
        };
        if !(frame.is_empty() || frame == self.frames.map) {
            return invalid(Vec::new());
        }
        let points: Vec<(f64, f64)> = path
            .poses
            .iter()
            .map(|p| (p.pose.position.x, p.pose.position.y))
            .collect();
        let car = match (&self.map_odom, &self.odom_base) {
            (Some((a, _)), Some((b, _))) => Some(compose(a, b)),
            _ => None,
        };
        let from = car.map_or(0, |c| {
            points
                .iter()
                .enumerate()
                .min_by(|(_, p), (_, q)| {
                    let d = |(x, y): &(f64, f64)| (x - c.x).hypot(y - c.y);
                    d(p).total_cmp(&d(q))
                })
                .map_or(0, |(i, _)| i)
        });
        let blocked = grid.blocked_along(&points, from);
        // The behaviour waits behind what blocks it (its `wait_behind`): a path planned
        // holding the lane is the one to keep, not one to plan round it (20 Dec: "blocked:
        // planning again" every tick, and the plans swung round a car crossing ahead). A
        // path planned before the hold (a pass round it, clear or not) is planned again,
        // held (20 Dec, Ravensim: a pass planned round a car before it drove off was kept,
        // and the car followed it into the oncoming lane).
        let hold = self.behind_heard.is_some_and(|t| now - t <= HOLD_FOR);
        if hold && !self.held {
            return invalid(Vec::new());
        }
        if blocked.is_empty() || hold {
            IsPathValid_Response {
                is_valid: true,
                invalid_pose_indices: Vec::new(),
            }
        } else {
            invalid(
                blocked
                    .into_iter()
                    .map(|i| i32::try_from(i).unwrap_or(i32::MAX))
                    .collect(),
            )
        }
    }

    /// What a goal needs: the costmap, the start, the goals, and the time now.
    fn inputs(
        &self,
        goals: &[PoseStamped],
        use_start: bool,
        start: &PoseStamped,
    ) -> Result<Inputs, Refusal> {
        let grid = self
            .grid
            .clone()
            .ok_or_else(|| Refusal::NotCurrent(Answer::UNKNOWN, "no costmap yet".to_string()))?;
        // Nav2's planner waits costmap_update_timeout for a current costmap, then fails
        // with TIMEOUT (207; 307 through poses). Ours doesn't plan on a stale one.
        let now = self.now();
        if !self.costmap_heard.fresh(now, self.costmap_timeout) {
            let age = self.costmap_heard.age(now).unwrap_or(f64::INFINITY);
            return Err(Refusal::NotCurrent(
                Answer::TIMEOUT,
                format!(
                    "the costmap is {age:.2} s old (limit {:.1} s)",
                    self.costmap_timeout
                ),
            ));
        }
        let frame_ok = |f: &str| {
            let f = f.trim_start_matches('/');
            f.is_empty() || f == self.frames.map
        };
        if let Some(wrong) = goals.iter().find(|g| !frame_ok(&g.header.frame_id)) {
            return Err(Refusal::Wrong(
                Answer::TF_ERROR,
                format!(
                    "a goal is in {}, not {}",
                    wrong.header.frame_id, self.frames.map
                ),
            ));
        }
        let start = if use_start {
            if !frame_ok(&start.header.frame_id) {
                return Err(Refusal::Wrong(
                    Answer::TF_ERROR,
                    "the start is not in the map frame".into(),
                ));
            }
            pose_of(&start.pose)
        } else {
            match (&self.map_odom, &self.odom_base) {
                (Some((a, a_at)), Some((b, b_at))) => {
                    let age = now - a_at.min(*b_at);
                    if age > TRANSFORM_TIMEOUT {
                        return Err(Refusal::NotCurrent(
                            Answer::TF_ERROR,
                            format!(
                                "map -> odom -> base_link is {age:.2} s old \
                                 (limit {TRANSFORM_TIMEOUT:.1} s)"
                            ),
                        ));
                    }
                    compose(a, b)
                }
                _ => {
                    return Err(Refusal::NotCurrent(
                        Answer::TF_ERROR,
                        "no map -> odom -> base_link on /tf yet".into(),
                    ))
                }
            }
        };
        let stamp = self.clock.now().to_ros_msg().unwrap_or_default();
        let goals = goals.iter().map(|g| pose_of(&g.pose)).collect();
        Ok((grid, start, goals, stamp))
    }

    /// `how`: with a lane map, the lane or the lattice and why (the status's "how"), and
    /// how each end met the lane line (the status's "join": head, tail).
    /// `cut`: the goal was off the costmap; `route`: the whole way, on its own topic.
    fn succeeded(
        &mut self,
        plan: &Plan,
        how: Option<(How, Option<(JoinedBy, JoinedBy)>)>,
        cut: bool,
        route: &[Pose],
        stops: &[(f64, f64)],
        stamp: Time,
    ) -> Answer {
        self.plans += 1;
        let header = Header {
            stamp,
            frame_id: self.frames.map.clone(),
        };
        let route = Path {
            header: header.clone(),
            poses: stamped(&header, route),
        };
        if let Err(e) = self.route_pub.publish(&route) {
            log_error!(&self.logger, "{ROUTE_TOPIC}: {e}");
        }
        if how.is_some() {
            let stops = PoseArray {
                header: header.clone(),
                poses: stops
                    .iter()
                    .map(|&(x, y)| PoseMsg {
                        position: Point { x, y, z: 0.0 },
                        ..PoseMsg::default()
                    })
                    .collect(),
            };
            if let Err(e) = self.stops_pub.publish(&stops) {
                log_error!(&self.logger, "{STOPS_TOPIC}: {e}");
            }
        }
        let path = Path {
            header: header.clone(),
            poses: stamped(&header, &plan.poses),
        };
        if let Err(e) = self.plan_pub.publish(&path) {
            log_error!(&self.logger, "/plan: {e}");
        }
        let kv = |k: &str, v: String| KeyValue {
            key: k.into(),
            value: v,
        };
        let mut values = vec![
            kv("search_ms", format!("{:.2}", plan.search_time * 1e3)),
            kv("total_ms", format!("{:.2}", plan.total_time * 1e3)),
            kv("iterations", plan.iterations.to_string()),
            kv("length_m", format!("{:.2}", length(&plan.poses))),
            kv("cusps", cusps(&plan.poses).to_string()),
            kv("poses", plan.poses.len().to_string()),
            kv("plans", self.plans.to_string()),
            kv("failures", self.failures.to_string()),
            kv("cut", cut.to_string()),
            // The behaviour waits behind something: the lane held, nothing gone round.
            kv("held", self.held.to_string()),
            // The behaviour goes round a person: the pass wider than a box's.
            kv("round_person", self.wide.to_string()),
        ];
        if how.is_some() {
            values.push(kv("stops", stops.len().to_string()));
        }
        if let Some((_, Some((head, tail)))) = how {
            values.push(kv("join", format!("{} {}", head.word(), tail.word())));
        }
        match how.map(|(h, _)| h) {
            Some(How::Lane(m)) => {
                values.push(kv("how", "lane".into()));
                values.push(kv("lane_m", format!("{m:.1}")));
            }
            Some(How::Pass(m, d)) => {
                values.push(kv("how", "pass".into()));
                values.push(kv("lane_m", format!("{m:.1}")));
                values.push(kv("pass_m", format!("{d:.2}")));
            }
            Some(How::Lattice(why)) => values.push(kv("how", format!("lattice: {}", why.word()))),
            None => {}
        }
        let status = DiagnosticStatus {
            level: DiagnosticStatus::OK,
            name: "planner".into(),
            message: "path".into(),
            hardware_id: String::new(),
            values,
        };
        let _ = self.status.publish(&status);
        let secs = plan.total_time;
        Answer {
            path,
            planning_time: DurationMsg {
                sec: secs.floor() as i32,
                nanosec: ((secs - secs.floor()) * 1e9) as u32,
            },
            error_code: Answer::NONE,
            error_msg: String::new(),
        }
    }

    fn failed(&mut self, code: u16, why: &str) {
        self.failures += 1;
        log_warn!(
            self.logger.throttle(Duration::from_secs(2)),
            "no path ({code}): {why}"
        );
        let status = DiagnosticStatus {
            level: DiagnosticStatus::ERROR,
            name: "planner".into(),
            message: why.into(),
            hardware_id: String::new(),
            values: vec![
                KeyValue {
                    key: "error_code".into(),
                    value: code.to_string(),
                },
                KeyValue {
                    key: "failures".into(),
                    value: self.failures.to_string(),
                },
            ],
        };
        let _ = self.status.publish(&status);
    }
}

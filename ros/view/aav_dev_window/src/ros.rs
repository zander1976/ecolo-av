//! The ROS side of the developer window: the node `dev_window`, on its own thread, turning
//! each message into an [`Update`]. Never reads the lidar's point cloud: the car makes the
//! cubes.
//!
//! Subscribes: every topic of `config/dev_window.yaml` but the four writers below, through
//! feed-ros (`crates/feed-ros`, shared with `aav_web` since 5 Dec: the screens in the
//! browser, step 4; its docstring lists each topic and what it becomes), with this window's
//! own QoS (`Rules::Own`) and every topic (`Which::All`).
//! Publishes, only with `--developer`: `/goal_pose`, `/safety/estop` (only ever true), and
//! `/hud/dev_window/heartbeat` (frames drawn).
//! Calls, only with `--developer` and every sensor SIM: `/navigate_to_pose/_action/cancel_goal`
//! (action_msgs/CancelGoal, every goal: CANCEL THE GOAL). Serves nothing.

use std::{
    sync::atomic::{AtomicU64, Ordering},
    sync::{
        mpsc::{self, Receiver, SyncSender},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

use feed_ros::{Rules, Sink, Topics, Which};
use hud_core::{
    estop::{EstopButton, PERIOD},
    heartbeat::{Frames, Heartbeat},
    picture::Picture,
};
use map_core::geom::Pose;
use rclrs::IntoTimerOptions;
use rclrs::*;
use ros_env::action_msgs::srv::{CancelGoal, CancelGoal_Request, CancelGoal_Response};
use ros_env::geometry_msgs::msg::PoseStamped;
use ros_env::std_msgs::msg::{Bool, UInt64};
use world_view::feed::{Feed, Level, Update};

const NODE_NAME: &str = "dev_window";
/// How many updates may wait for the window. More are dropped: the window is stuck.
const QUEUE: usize = 512;
/// The word ROS uses to keep discovery on this computer.
const LOCALHOST: &str = "LOCALHOST";

/// A picture's newest-only place, filled by the ROS thread and emptied by the window.
type Slot = Arc<Mutex<Option<Picture>>>;

/// The two commands, which exist only in developer mode.
struct Commands {
    goal: Publisher<PoseStamped>,
    estop: Publisher<Bool>,
    cancel: Client<CancelGoal>,
    /// Where the services' answers go: the console.
    tx: SyncSender<Update>,
}

/// The node, seen from the window.
pub struct RosFeed {
    updates: Mutex<Receiver<Update>>,
    /// Newest-only: a slow window gets the newest picture, not a backlog.
    picture: Slot,
    /// What the car's camera sees, the same way.
    camera: Slot,
    commands: Option<Commands>,
    /// How many frames have reached the screen, for the heartbeat.
    drawn: Arc<AtomicU64>,
    estop: Mutex<EstopButton>,
    local: bool,
}

impl RosFeed {
    /// Starts the node. Without `developer`, no publisher exists at all.
    pub fn start(developer: bool) -> Result<Self, String> {
        let local =
            std::env::var("ROS_AUTOMATIC_DISCOVERY_RANGE").is_ok_and(|range| range == LOCALHOST);
        let (ready_tx, ready_rx) = mpsc::channel();
        let (tx, updates) = mpsc::sync_channel(QUEUE);
        let (picture, camera) = (Slot::default(), Slot::default());
        // The camera only from a car on this computer: beside a real one, its pictures
        // (7 MB a second) would fill the car's network.
        let shared = (Arc::clone(&picture), local.then(|| Arc::clone(&camera)));
        let drawn = Arc::new(AtomicU64::new(0));
        let frames = Arc::clone(&drawn);
        thread::Builder::new()
            .name("ros".into())
            .spawn(move || {
                if let Err(e) = spin(developer, tx, shared, frames, ready_tx.clone()) {
                    let _ = ready_tx.send(Err(format!("{e:#}")));
                    eprintln!("dev_window: the ROS node stopped: {e:#}");
                }
            })
            .map_err(|e| e.to_string())?;
        let commands = ready_rx
            .recv()
            .map_err(|_| "the ROS thread ended before the node was up".to_owned())?
            .map_err(|e| format!("starting the ROS node (is ROS sourced?): {e}"))?;
        Ok(Self {
            updates: Mutex::new(updates),
            picture,
            camera,
            commands,
            drawn,
            estop: Mutex::new(EstopButton::default()),
            local,
        })
    }
}

impl Feed for RosFeed {
    fn label(&self) -> &'static str {
        // Beside the real car (--watch) it must be plain that nothing is sent.
        if self.commands.is_some() {
            "ROS"
        } else {
            "ROS, WATCH ONLY"
        }
    }

    fn drain(&mut self, _now: Instant) -> Vec<Update> {
        let mut updates: Vec<Update> = self
            .updates
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .try_iter()
            .collect();
        let newest = |slot: &Slot| slot.lock().unwrap_or_else(PoisonError::into_inner).take();
        updates.extend(newest(&self.picture).map(Update::Picture));
        updates.extend(newest(&self.camera).map(Update::Camera));
        updates
    }

    fn may_command(&self) -> Result<(), String> {
        if self.commands.is_none() {
            return Err("watch only: this run has no --developer".to_owned());
        }
        if !self.local {
            return Err("watch only: ROS isn't kept on this computer".to_owned());
        }
        Ok(())
    }

    fn send_goal(&mut self, goal: Pose) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no publisher in this run")?;
        let half = goal.yaw / 2.0;
        let mut message = PoseStamped::default();
        message.header.frame_id = "map".into();
        message.pose.position.x = goal.position.x;
        message.pose.position.y = goal.position.y;
        message.pose.orientation.z = half.sin();
        message.pose.orientation.w = half.cos();
        commands.goal.publish(message).map_err(|e| e.to_string())
    }

    fn frame_drawn(&self) {
        self.drawn.fetch_add(1, Ordering::Relaxed);
    }

    fn press_estop(&mut self) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no publisher in this run")?;
        // The same burst as the HUD's button (hud_core::estop). A true each time, never false.
        let mut button = self.estop.lock().unwrap_or_else(PoisonError::into_inner);
        let start = Instant::now();
        button.press(start);
        let mut step = Duration::ZERO;
        while button.is_sending() {
            if button.poll(start + step).is_some() {
                commands
                    .estop
                    .publish(Bool { data: true })
                    .map_err(|e| e.to_string())?;
            }
            step += PERIOD;
        }
        Ok(())
    }

    fn cancel_goal(&mut self) -> Result<(), String> {
        self.may_command()?;
        let commands = self.commands.as_ref().ok_or("no client in this run")?;
        if !commands
            .cancel
            .service_is_ready()
            .map_err(|e| e.to_string())?
        {
            return Err("no navigator answers (is the stack running?)".to_owned());
        }
        let tx = commands.tx.clone();
        // An empty request (no id, no time) cancels every goal (action_msgs/CancelGoal).
        let promise = commands
            .cancel
            .call_then(
                &CancelGoal_Request::default(),
                move |r: CancelGoal_Response| {
                    send(&tx, cancel_reply(&r));
                },
            )
            .map_err(|e| e.to_string())?;
        // The promise needn't be kept (rclrs): the callback runs when the answer comes.
        drop(promise);
        Ok(())
    }
}

/// The navigator's answer to a cancel, for the console.
fn cancel_reply(response: &CancelGoal_Response) -> Update {
    let n = response.goals_canceling.len();
    match response.return_code {
        CancelGoal_Response::ERROR_NONE => Update::Log(
            Level::Info,
            format!("the goal is cancelled ({n} cancelling)"),
        ),
        CancelGoal_Response::ERROR_UNKNOWN_GOAL_ID => {
            Update::Log(Level::Info, "no goal to cancel".to_owned())
        }
        code => Update::Log(Level::Warn, format!("the cancel was refused (code {code})")),
    }
}

fn send(tx: &SyncSender<Update>, update: Update) {
    // Full or closed: the window is stuck or gone, and newer news will follow.
    let _ = tx.try_send(update);
}

type Ready = Result<Option<Commands>, String>;

/// The ROS thread: makes the node, says it's ready, then spins until the process ends.
fn spin(
    developer: bool,
    tx: SyncSender<Update>,
    (picture, camera): (Slot, Option<Slot>),
    frames: Arc<AtomicU64>,
    ready: mpsc::Sender<Ready>,
) -> Result<(), RclrsError> {
    let topics = match Topics::builtin() {
        Ok(topics) => topics,
        Err(e) => {
            let _ = ready.send(Err(e));
            return Ok(());
        }
    };
    let context = Context::new(
        std::iter::once(NODE_NAME.to_owned()),
        InitOptions::default(),
    )?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE_NAME)?;
    let sink: Sink = {
        let tx = tx.clone();
        Arc::new(move |update| send(&tx, update))
    };
    let which = Which::All { picture, camera };
    let _kept = feed_ros::subscribe(&node, &topics, Rules::Own, &which, &sink)?;

    let commands = if developer {
        let estop_qos = QoSProfile::topics_default().reliable().keep_last(10);
        Some(Commands {
            goal: node.create_publisher(topics.goal.as_str())?,
            estop: node.create_publisher(topics.estop.as_str().qos(estop_qos))?,
            cancel: node.create_client::<CancelGoal>(topics.cancel_goal.as_str())?,
            tx: tx.clone(),
        })
    } else {
        None
    };
    // The window's heartbeat: hud-core's rule, so it stops if the drawing does.
    let _alive = if developer {
        let alive: Publisher<UInt64> = node.create_publisher(topics.screen_alive.as_str())?;
        let mut heartbeat = Heartbeat::default();
        Some(
            node.create_timer_repeating(Duration::from_millis(10).steady_time(), move || {
                let drawn = Frames(frames.load(Ordering::Relaxed));
                if let Some(Frames(count)) = heartbeat.poll(Instant::now(), drawn) {
                    let _ = alive.publish(UInt64 { data: count });
                }
            })?,
        )
    } else {
        None
    };
    if ready.send(Ok(commands)).is_err() {
        return Ok(());
    }
    executor.spin(SpinOptions::default()).first_error()
}

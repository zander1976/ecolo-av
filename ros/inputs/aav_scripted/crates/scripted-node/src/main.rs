//! scripted_driver, in Rust: drive a speed profile on request. The same node as the Python
//! scripted_driver.py (until 17 Dec), action, topic and parameter for each.
//!
//! Action      scripted_drive            aav_interfaces/action/ScriptedDrive
//! Subscribes  localization/odom/local   nav_msgs/Odometry: speed and distance (ekf_local)
//!             safety/estop              std_msgs/Bool: true ends the drive at once
//!             safety/estop/state        std_msgs/Bool: the keeper's; false once a person cleared it
//!             control/cmd_vel           geometry_msgs/TwistStamped: twist_mux's choice, to
//!                                       see someone else driving
//! Publishes   drivers/scripted/cmd_vel  geometry_msgs/TwistStamped, base_link, at rate_hz
//!                                       while a goal runs; five zeros at the end
//! Parameters  max_speed (2.0 m/s: goals asking for more are refused), rate_hz (50),
//!             odom_timeout (0.5 s: hold_distance goals need fresh odometry)
//! No services, no calls.
//!
//! One goal at a time. The joystick outranks it in twist_mux, so a person can always take
//! over: when twist_mux passes another command for 0.3 s, or on the e-stop, the goal ends
//! at once; when a hold_distance goal loses its odometry, runs past twice its ideal time
//! (and 3 s), or asks for 0.3 m/s or more for 3 s while the odometry moves under 0.1 m
//! (24 Dec, the audit's 9 gate 5), it slows down and ends. Both count only while twist_mux
//! passes its commands: a lock holding it is not a car that won't move. A cancel
//! slows down and stops. The profile steps by the node clock's real time between ticks
//! (at most 0.5 s), so a busy computer or a slow simulator doesn't stretch it.
//!
//! The rules are scripted-core's (no ROS).
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/scripted_driver/health (DiagnosticArray, 1 Hz).

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use car_timer::CarTime;
use futures::channel::oneshot;
use rclrs::*;
use ros_env::aav_interfaces::action::{
    ScriptedDrive, ScriptedDrive_Feedback, ScriptedDrive_Goal, ScriptedDrive_Result,
};
use ros_env::geometry_msgs::msg::TwistStamped;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::std_msgs::msg::Bool;
use scripted_core::{
    goal_problem, stop_reason, taken_over, Moving, Phase, SpeedProfile, StopReason,
};
use watch_rclrs::Watch;

/// s of twist_mux passing someone else's command: taken over (as aav_drive_to_point).
const TAKEOVER_TIME: f64 = 0.3;
/// Our last commands kept, to tell ours from someone else's.
const OURS: usize = 50;
/// Zero commands at the end, so the mux sees the stop.
const ZEROS: u32 = 5;
/// The longest step the profile takes after a stall (s).
const MOST_STEP: f64 = 0.5;

/// The goal running now.
struct Active {
    profile: SpeedProfile,
    /// The goal's time limit (s), from its profile.
    limit: f64,
    /// Does the odometry move while it asks to?
    moving: Moving,
    /// The speed sent last tick (m/s).
    sent: f64,
    /// The time (s) twist_mux has passed this goal's commands: what the limit counts.
    driven: f64,
    curvature: f64,
    needs_odom: bool,
    start: f64,
    t0: f64,
    last: f64,
    tick: u64,
    zeros: u32,
    why: Option<StopReason>,
    cancel_asked: bool,
    done: Option<oneshot::Sender<()>>,
    feedback: FeedbackPublisher<ScriptedDrive>,
}

/// How a goal ended.
struct End {
    why: Option<StopReason>,
    distance: f64,
    duration: f64,
}

/// What the node knows, and the goal running.
struct Core {
    max_speed: f64,
    odom_timeout: f64,
    busy: bool,
    distance: f64,
    speed: f64,
    last_xy: Option<(f64, f64)>,
    odom_time: Option<f64>,
    estop: bool,
    ours: VecDeque<(f64, f64)>,
    other_since: Option<f64>,
    /// When twist_mux last passed one of our own moving commands (s): a lock holding us
    /// is not a car that won't move.
    passed_at: Option<f64>,
    active: Option<Active>,
    cmd: Publisher<TwistStamped>,
    clock: Clock,
    logger: Logger,
}

impl Core {
    fn seconds(&self) -> f64 {
        self.clock.now().nsec as f64 * 1e-9
    }

    fn on_odom(&mut self, msg: &Odometry) {
        let p = &msg.pose.pose.position;
        if let Some((x, y)) = self.last_xy {
            self.distance += (p.x - x).hypot(p.y - y);
        }
        self.last_xy = Some((p.x, p.y));
        self.speed = msg.twist.twist.linear.x;
        self.odom_time = Some(self.seconds());
    }

    fn odom_fresh(&self) -> bool {
        self.odom_time
            .is_some_and(|t| self.seconds() - t < self.odom_timeout)
    }

    fn on_mux(&mut self, msg: &TwistStamped) {
        let theirs = (msg.twist.linear.x, msg.twist.angular.z);
        if self.busy
            && theirs.0 != 0.0
            && !self.ours.is_empty()
            && !taken_over(self.ours.iter().copied(), theirs)
        {
            self.passed_at = Some(self.seconds());
        }
        if !self.busy || self.ours.is_empty() || !taken_over(self.ours.iter().copied(), theirs) {
            self.other_since = None;
        } else if self.other_since.is_none() {
            self.other_since = Some(self.seconds());
        }
    }

    fn is_taken_over(&self) -> bool {
        self.other_since
            .is_some_and(|s| self.seconds() - s > TAKEOVER_TIME)
    }

    /// Why this goal can't start now, or None (then the node is busy with it).
    fn claim(&mut self, g: &ScriptedDrive_Goal) -> Option<String> {
        let why = if self.busy {
            Some("another scripted drive is running".to_string())
        } else if self.estop {
            Some("the e-stop is on".to_string())
        } else {
            goal_problem(
                f64::from(g.target_speed),
                f64::from(g.acceleration),
                f64::from(g.deceleration),
                f64::from(g.hold_time),
                f64::from(g.hold_distance),
                self.max_speed,
            )
        }
        .or_else(|| {
            (g.hold_distance > 0.0 && !self.odom_fresh()).then(|| {
                "hold_distance needs /localization/odom/local, which is not arriving".into()
            })
        });
        match &why {
            Some(w) => log_warn!(&self.logger, "rejected goal: {w}"),
            // Claimed here: a second goal can come before this one runs.
            None => {
                self.busy = true;
                self.ours.clear();
                self.other_since = None;
            }
        }
        why
    }

    fn publish(&mut self, v: f64, curvature: f64) {
        let mut msg = TwistStamped::default();
        msg.header.stamp = self.clock.now().to_ros_msg().unwrap_or_default();
        msg.header.frame_id = "base_link".into();
        msg.twist.linear.x = v;
        msg.twist.angular.z = v * curvature;
        if self.ours.len() == OURS {
            self.ours.pop_front();
        }
        self.ours
            .push_back((msg.twist.linear.x, msg.twist.angular.z));
        if let Err(e) = self.cmd.publish(msg) {
            log_warn!(&self.logger, "drivers/scripted/cmd_vel: {e}");
        }
    }

    /// Start a goal already claimed: the done signal, or why the profile can't be made.
    fn begin(
        &mut self,
        g: &ScriptedDrive_Goal,
        feedback: FeedbackPublisher<ScriptedDrive>,
    ) -> Result<oneshot::Receiver<()>, String> {
        let profile = SpeedProfile::new(
            f64::from(g.target_speed),
            f64::from(g.acceleration),
            f64::from(g.deceleration),
            f64::from(g.hold_time),
            f64::from(g.hold_distance),
        )
        .map_err(|e| e.to_string())?;
        let (done, finished) = oneshot::channel();
        let t0 = self.seconds();
        self.active = Some(Active {
            limit: profile.time_limit(),
            moving: Moving::default(),
            sent: 0.0,
            driven: 0.0,
            profile,
            curvature: f64::from(g.curvature),
            needs_odom: g.hold_distance > 0.0,
            start: self.distance,
            t0,
            last: t0,
            tick: 0,
            zeros: 0,
            why: None,
            cancel_asked: false,
            done: Some(done),
            feedback,
        });
        Ok(finished)
    }

    /// The timer: one step of the goal running, if any.
    fn tick(&mut self) {
        let now = self.seconds();
        let estop = self.estop;
        let taken = self.is_taken_over();
        let fresh = self.odom_fresh();
        // Only while twist_mux passes our commands does a still car mean frozen wheels.
        let passing = self.passed_at.is_some_and(|t| now - t < 0.3);
        let (distance, measured) = (self.distance, self.speed);
        let Some(a) = self.active.as_mut() else {
            return;
        };
        if a.profile.phase() == Phase::Stopped {
            a.zeros += 1;
            if a.zeros >= ZEROS {
                if let Some(done) = a.done.take() {
                    let _ = done.send(());
                }
            }
            self.publish(0.0, 0.0);
            return;
        }
        if a.cancel_asked {
            a.profile.cancel();
        }
        let travelled = distance - a.start;
        let why = stop_reason(estop, taken, a.needs_odom, fresh)
            .or_else(|| (a.driven > a.limit).then_some(StopReason::TooLong))
            .or_else(|| {
                a.moving
                    .stuck(now, if passing { a.sent } else { 0.0 }, travelled)
                    .then_some(StopReason::NotMoving)
            });
        if let (Some(w), None) = (why, a.why) {
            a.why = Some(w);
            log_warn!(&self.logger, "scripted drive ended: {w}");
        }
        match a.why {
            // No distance to hold, but the speed still ramps down.
            Some(StopReason::OdometryStopped | StopReason::TooLong | StopReason::NotMoving) => {
                a.profile.cancel()
            }
            Some(_) => a.profile.stop(),
            None => {}
        }
        // The time that really passed on the node's clock (the simulator's in a simulator),
        // capped so a long stall doesn't jump the profile.
        let dt = (now - a.last).clamp(0.0, MOST_STEP);
        a.last = now;
        if passing {
            a.driven += dt;
        }
        let v = a.profile.step(dt, travelled);
        a.sent = v;
        if a.tick % 5 == 0 {
            let _ = a.feedback.publish(ScriptedDrive_Feedback {
                phase: a.profile.phase().code(),
                commanded_speed: v as f32,
                measured_speed: measured as f32,
                distance_travelled: travelled as f32,
            });
        }
        a.tick += 1;
        let curvature = a.curvature;
        self.publish(v, curvature);
    }

    /// The goal is over: free the node, and how it went.
    fn end(&mut self) -> Option<End> {
        let a = self.active.take()?;
        self.busy = false;
        Some(End {
            why: a.why,
            distance: self.distance - a.start,
            duration: self.seconds() - a.t0,
        })
    }
}

fn result(end: &End, success: bool, message: String) -> ScriptedDrive_Result {
    ScriptedDrive_Result {
        success,
        message,
        distance_travelled: end.distance as f32,
        duration: end.duration as f32,
    }
}

/// One goal, from its acceptance to its end.
async fn drive(worker: Worker<Core>, goal: ExecutingGoal<ScriptedDrive>) -> TerminatedGoal {
    let asked: ScriptedDrive_Goal = (**goal.goal()).clone();
    let feedback = goal.feedback_publisher();
    let started = worker
        .run(move |c: &mut Core| c.begin(&asked, feedback))
        .await
        .unwrap_or_else(|e| Err(format!("error: {e:?}")));
    let finished = match started {
        Ok(f) => f,
        Err(why) => {
            let _ = worker.run(|c: &mut Core| c.busy = false).await;
            return goal.aborted_with(ScriptedDrive_Result {
                message: why,
                ..ScriptedDrive_Result::default()
            });
        }
    };
    let (goal, cancelling) = match goal.until_cancel_requested(finished).await {
        Ok(_) => (Some(goal), None),
        Err(finished) => {
            let _ = worker
                .run(|c: &mut Core| {
                    if let Some(a) = c.active.as_mut() {
                        a.cancel_asked = true;
                    }
                })
                .await;
            let cancelling = goal.begin_cancelling();
            let _ = finished.await;
            (None, Some(cancelling))
        }
    };
    let end = worker
        .run(|c: &mut Core| c.end())
        .await
        .ok()
        .flatten()
        .unwrap_or(End {
            why: None,
            distance: 0.0,
            duration: 0.0,
        });
    match (goal, cancelling, end.why) {
        (Some(g), _, Some(why)) => g.aborted_with(result(&end, false, format!("stopped: {why}"))),
        (Some(g), _, None) => g.succeeded_with(result(&end, true, "done".into())),
        (None, Some(c), Some(why)) => {
            c.aborted_with(result(&end, false, format!("stopped: {why}")))
        }
        (None, Some(c), None) => c.cancelled_with(result(&end, false, "cancelled; stopped".into())),
        (None, None, _) => unreachable!("a goal is either running or cancelling"),
    }
}

/// What the node keeps alive: its parameters, subscriptions, timer, server and worker.
type Handles = Vec<Box<dyn std::any::Any>>;

fn start(node: &Node) -> Result<Handles> {
    let mut keep: Handles = Vec::new();
    let max_speed: ReadOnlyParameter<f64> = node
        .declare_parameter("max_speed")
        .default(2.0)
        .read_only()?;
    let rate_hz: ReadOnlyParameter<f64> = node
        .declare_parameter("rate_hz")
        .default(50.0)
        .read_only()?;
    let odom_timeout: ReadOnlyParameter<f64> = node
        .declare_parameter("odom_timeout")
        .default(0.5)
        .read_only()?;
    let rate = rate_hz.get();
    if rate.is_nan() || rate <= 0.0 {
        anyhow::bail!("rate_hz:={rate}: above 0");
    }
    let core = Core {
        max_speed: max_speed.get(),
        odom_timeout: odom_timeout.get(),
        busy: false,
        distance: 0.0,
        speed: 0.0,
        last_xy: None,
        odom_time: None,
        estop: false,
        ours: VecDeque::with_capacity(OURS),
        other_since: None,
        passed_at: None,
        active: None,
        cmd: node.create_publisher("drivers/scripted/cmd_vel")?,
        clock: node.get_clock(),
        logger: node.logger().clone(),
    };
    keep.push(Box::new(max_speed));
    keep.push(Box::new(rate_hz));
    keep.push(Box::new(odom_timeout));
    let watch = Watch::new(node)?;
    let worker = node.create_worker(core);
    keep.push(Box::new(worker.create_subscription(
        "localization/odom/local",
        watch.worker_sub("localization/odom/local", |c: &mut Core, m: Odometry| {
            c.on_odom(&m)
        }),
    )?));
    // A true on /safety/estop is a press; the keeper's state says when a person cleared it
    // (a false on the raw topic clears nothing since 24 Dec).
    keep.push(Box::new(worker.create_subscription(
        "safety/estop",
        watch.worker_sub("safety/estop", |c: &mut Core, m: Bool| c.estop |= m.data),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "safety/estop/state",
        watch.worker_sub("safety/estop/state", |c: &mut Core, m: Bool| {
            c.estop = m.data
        }),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "control/cmd_vel",
        watch.worker_sub("control/cmd_vel", |c: &mut Core, m: TwistStamped| {
            c.on_mux(&m)
        }),
    )?));
    keep.push(Box::new(worker.create_timer_repeating(
        Duration::from_secs_f64(1.0 / rate).car_time(node),
        watch.worker_timer(
            "tick",
            Duration::from_secs_f64(1.0 / rate),
            |c: &mut Core| c.tick(),
        ),
    )?));
    let w = worker.clone();
    keep.push(Box::new(node.create_action_server::<ScriptedDrive, _>(
        "scripted_drive",
        move |requested: RequestedGoal<ScriptedDrive>| {
            let worker = w.clone();
            async move {
                let asked: ScriptedDrive_Goal = (**requested.goal()).clone();
                let free = worker
                    .run(move |c: &mut Core| c.claim(&asked).is_none())
                    .await
                    .unwrap_or(false);
                if !free {
                    return requested.reject();
                }
                let goal = requested.accept().execute();
                drive(worker, goal).await
            }
        },
    )?));
    keep.push(Box::new(worker));
    keep.push(Box::new(watch));
    Ok(keep)
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("scripted_driver")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

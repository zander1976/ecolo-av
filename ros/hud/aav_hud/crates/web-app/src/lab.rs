//! The Places tab's **Lab** page (`docs/designs/2026-12-13_places-tab.md`): the car on
//! stands, one button a step. No ROS here: the feed thread hands in what ROS said, and
//! sends what [`Lab::step`] returns.
//!
//! | Step | Buttons | What goes out |
//! |---|---|---|
//! | 0 Start | none: the sensors' health, from the Car tab | nothing |
//! | 1 Slacken steering, save | LIMP, MARK left / centre / right, SAVE | panel-core's [`CalPage`]: `/drivers/buttons/steering_calibration` (limp), as the hardware panel's STEERING CAL page |
//! | 2 Car steers | CHECK (lock to lock inside the saved marks), END | the same page's jog |
//! | 3 Accelerate, release | ACCELERATE (held) | [`PEDAL_SPEED`] on the buttons slot for at most [`PEDAL_TIME`], then 0 |
//! | 4 Brake, release | BRAKE (held) | 0 on the buttons slot: the stop, braked, while held |
//! | 4b Hold brake | HOLD BRAKE (held) | the same, with no time limit: the parked hold |
//! | 4c Steering steps | STEERING STEPS (held, about 20 s) | [`STEER_SPEED`] with the steps of [`STEER_STEPS`] as a turn rate (ego's bicycle, `vehicle.yaml`'s wheelbase), then 0; recorded and fitted by the Places page (`lab_runs.rs`) |
//! | 5 Record the room ×2-3 | RECORD (30 s) | nothing: the cubes are counted (scene-core's `Recorder`) |
//! | 6 Bake | BAKE, START AGAIN | nothing: `scene.yaml` written; the things node reads it within 2 s |
//! | 7 Monitor | none | nothing: the things, as pills, over the baked room |
//!
//! The pedal steps are a small mode of their own (Ben, 13 Dec). panel-core's speed gate
//! (which needs a wheel speed on stands) is **not** loosened: these are open-loop pulses,
//! the same rules as a held GO, plus:
//!
//! | Rule | Here |
//! |---|---|
//! | where | SIM, BENCH, STANDS, or REAL only when the page was started with `--stands` (a person said the wheels are off the ground: `car.launch.py stands:=true`) |
//! | held | the browser's heartbeat every 50 ms; none for [`HOLD`]: let go |
//! | the throttle | [`PEDAL_SPEED`] m/s: the legacy ESP32's open mode turns it into speed / 3.0 m/s = 10 % throttle (Ben's cap: 15 %); for at most [`PEDAL_TIME`] a press, then 0 until let go |
//! | asked first | WHEELS IN THE AIR, once a session: a person checks (`--stands` alone is the launch's word, and stays if the car is lowered) |
//! | fails closed | ACCELERATE needs a fresh `/vehicle/throttle`: no reading, no pulse |
//! | rest | [`REST`] after each throttle pulse before the next |
//! | one driver | the Drive tab's GO held: the pedals refuse, and a held pedal stops |
//! | armed | ARM (`/spine/arm`, needs WHEELS IN THE AIR): until then the bridge sends only stops; an e-stop or a stale command disarms. DISARM always works, and withdrawing WHEELS IN THE AIR disarms |
//! | E-STOP | the page's own, always there with the Lab (`/safety/estop` true, five times) |
//! | refused | an e-stop; someone else driving (twist_mux passing another command for [`TAKEOVER`]); the throttle the car reports over [`THROTTLE_CAP`] (a speed loop pushing past it): 0 at once |
//! | after | let go: 0.5 s of zeros, then nothing (twist_mux, ego and the output gate stand behind it as always) |

use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

use panel_core::{
    buttons::Command,
    calibration::{self, Allowance, CalPage, CalPress, CalSettings, NotReady, Raw, Request},
    rules::Kind,
    state::Speed,
    steering_limits::Mark,
};
use scene_core::{bake, Pass, Recorder, Scene};
use serde::Serialize;
use voxel_map_core::{Grid, RoomPass};
use voxel_place::{BAKE_LEVEL, LAYER};

/// m/s on the buttons slot while ACCELERATE is held: 10 % throttle in the legacy ESP32's
/// open mode (speed / its full-throttle speed, 3.0 m/s), under Ben's 15 %, and the stands'
/// own cap (0.3 m/s, ego's `max_speed:=0.3` on stands).
pub const PEDAL_SPEED: f64 = 0.3;
/// The legacy ESP32's full-throttle speed (`legacy.yaml`'s `full_throttle_speed`).
pub const FULL_THROTTLE_SPEED: f64 = 3.0;
/// Ben's throttle cap on stands (13 Dec): checked when this is built.
pub const THROTTLE_CAP: f64 = 0.15;
const _: () = assert!(PEDAL_SPEED / FULL_THROTTLE_SPEED <= THROTTLE_CAP);
/// The longest throttle pulse a press.
pub const PEDAL_TIME: Duration = Duration::from_secs(2);
/// The heartbeat gone this long: let go (as the Drive tab's GO).
pub const HOLD: Duration = Duration::from_millis(200);
/// The rest after a throttle pulse before the next may start (the review, 14 Dec).
pub const REST: Duration = Duration::from_secs(2);
/// Zeros after a let-go.
pub const ZEROS: Duration = Duration::from_millis(500);
/// Someone else's command through twist_mux this long: a takeover.
pub const TAKEOVER: Duration = Duration::from_millis(300);
/// A room pass.
pub const PASS_TIME: Duration = Duration::from_secs(30);
/// How long a pedal trace runs on after the let-go (the brake coming on).
pub const TRACE_AFTER: Duration = Duration::from_secs(3);
/// m/s while STEERING STEPS is held: ego turns the wheels only above its
/// `min_speed_for_steering` (0.05 m/s); 0.1 m/s is about 3 % throttle in the ESP32's open
/// mode, under the cap and the pulse's own speed.
pub const STEER_SPEED: f64 = 0.1;
const _: () = assert!(STEER_SPEED <= PEDAL_SPEED);
/// The steering steps: (seconds held, front-wheel angle in rad, + left). The first 3 s at
/// 0 give the recorder time to start; each step is held 2.5 s, long enough for a lag of
/// 0.3 s to settle; the last is 0.
pub const STEER_STEPS: [(f64, f64); 8] = [
    (3.0, 0.0),
    (2.5, 0.2),
    (2.5, 0.0),
    (2.5, -0.2),
    (2.5, 0.0),
    (2.5, 0.3),
    (2.5, -0.3),
    (2.5, 0.0),
];

/// The steering angle asked `t` s into the steps, or `None` once they are done.
#[must_use]
pub fn steer_step_at(t: f64) -> Option<f64> {
    let mut end = 0.0;
    STEER_STEPS.iter().find_map(|&(held, angle)| {
        end += held;
        (t < end).then_some(angle)
    })
}

/// A trace sample every this long.
const SAMPLE: Duration = Duration::from_millis(50);

/// One thing the page asks for (`POST /api/lab?do=<name>`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// The steering calibration page's presses.
    Cal(CalPress),
    /// SAVE the marks' limits.
    Save,
    /// A pedal, held: its heartbeat.
    Pedal(Pedal),
    /// The pedal let go.
    LetGo,
    /// RECORD a 30 s room pass.
    Record,
    /// BAKE the passes into the scene.
    Bake,
    /// START AGAIN: forget the passes.
    Again,
    /// WHEELS IN THE AIR: a person confirms it, once a session (pressed again: withdrawn).
    WheelsUp,
    /// E-STOP: `/safety/estop` true, as the Drive tab's (always on with the Lab).
    Estop,
    /// ARM: a person lets the car drive (`/spine/arm` true); needs WHEELS IN THE AIR.
    Arm,
    /// DISARM: every frame to the actuators is a stop again. Always works.
    Disarm,
    /// The checklist: a person's tick (`do=tick&step=<name>&done=1|0`); the feed's, not
    /// the Lab's ([`crate::lab_list`]).
    Tick(crate::lab_list::StepId, bool),
    /// The checklist: NEW SESSION (`do=new_session`).
    NewSession,
}

impl Input {
    /// Every input, for the tables and tests.
    pub const ALL: [Input; 24] = [
        Input::Cal(CalPress::Limp),
        Input::Cal(CalPress::Hold),
        Input::Cal(CalPress::StepLeft),
        Input::Cal(CalPress::StepRight),
        Input::Cal(CalPress::Mark(Mark::Left)),
        Input::Cal(CalPress::Mark(Mark::Centre)),
        Input::Cal(CalPress::Mark(Mark::Right)),
        Input::Cal(CalPress::ClearMarks),
        Input::Cal(CalPress::Check),
        Input::Cal(CalPress::End),
        Input::Cal(CalPress::ConfirmStill),
        Input::Save,
        Input::Pedal(Pedal::Accelerate),
        Input::Pedal(Pedal::Brake),
        Input::Pedal(Pedal::HoldBrake),
        Input::Pedal(Pedal::SteerSteps),
        Input::LetGo,
        Input::Record,
        Input::Bake,
        Input::Again,
        Input::WheelsUp,
        Input::Estop,
        Input::Arm,
        Input::Disarm,
    ];

    /// Its name, as the page sends it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Input::Cal(CalPress::Limp) => "limp",
            Input::Cal(CalPress::Hold) => "hold",
            Input::Cal(CalPress::StepLeft) => "step_left",
            Input::Cal(CalPress::StepRight) => "step_right",
            Input::Cal(CalPress::Mark(Mark::Left)) => "mark_left",
            Input::Cal(CalPress::Mark(Mark::Centre)) => "mark_centre",
            Input::Cal(CalPress::Mark(Mark::Right)) => "mark_right",
            Input::Cal(CalPress::ClearMarks) => "clear_marks",
            Input::Cal(CalPress::Check) => "check",
            Input::Cal(CalPress::End) => "end",
            Input::Cal(CalPress::ConfirmStill) => "still",
            Input::Tick(..) => "tick",
            Input::NewSession => "new_session",
            Input::Save => "save",
            Input::Pedal(Pedal::Accelerate) => "accelerate",
            Input::Pedal(Pedal::Brake) => "brake",
            Input::Pedal(Pedal::HoldBrake) => "hold_brake",
            Input::Pedal(Pedal::SteerSteps) => "steer_steps",
            Input::LetGo => "up",
            Input::Record => "record",
            Input::Bake => "bake",
            Input::Again => "again",
            Input::WheelsUp => "wheels_up",
            Input::Estop => "estop",
            Input::Arm => "arm",
            Input::Disarm => "disarm",
        }
    }

    /// The input with this name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|i| i.name() == name)
    }

    /// From the whole query: `do=<name>`, or the checklist's `do=tick&step=..&done=..` and
    /// `do=new_session`.
    #[must_use]
    pub fn from_query(query: &str) -> Option<Self> {
        let value = |key: &str| {
            query
                .split('&')
                .find_map(|pair| pair.strip_prefix(key)?.strip_prefix('='))
        };
        match value("do")? {
            "tick" => Some(Self::Tick(
                crate::lab_list::StepId::parse(value("step")?)?,
                value("done") != Some("0"),
            )),
            "new_session" => Some(Self::NewSession),
            name => Self::from_name(name),
        }
    }
}

/// The pedal steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Pedal {
    /// The throttle pulse, then 0.
    Accelerate,
    /// 0 while held: the stop, braked.
    Brake,
    /// 0 while held, no time limit: the parked hold.
    HoldBrake,
    /// The steering steps at [`STEER_SPEED`], then 0.
    SteerSteps,
}

/// What ROS says this moment, for the Lab.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    /// `/system/source`.
    pub kind: Kind,
    /// An e-stop.
    pub estop: bool,
    /// What twist_mux passes on now (`/control/cmd_vel`), if heard lately.
    pub mux: Option<Command>,
    /// The speed, for the calibration page.
    pub speed: Speed,
    /// `/vehicle/steering_actuator/raw`, while fresh.
    pub raw: Option<Raw>,
    /// The throttle (command, measured), 0..1, NaN unknown; `None` unless fresh
    /// (`/vehicle/throttle` within its stale limit). ACCELERATE needs it: the cap is
    /// checked on what the car does.
    pub throttle: Option<(f32, f32)>,
    /// The brake (command, measured).
    pub brake: Option<(f32, f32)>,
    /// The Drive tab is sending (GO held): the Lab's pedals stand aside.
    pub drive_sending: bool,
}

/// One pedal trace sample: s from the press, the throttle and the brake (command,
/// measured), the command sent.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Sample {
    /// s from the press.
    pub t: f64,
    /// 0..1, NaN unknown.
    pub throttle_cmd: f32,
    /// 0..1.
    pub throttle: f32,
    /// 0..1.
    pub brake_cmd: f32,
    /// 0..1.
    pub brake: f32,
    /// m/s sent, NaN: nothing.
    pub sent: f64,
}

/// A press's trace, and what it showed.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Trace {
    /// Which pedal.
    pub pedal: Pedal,
    /// s held.
    pub held_s: f64,
    /// The samples, to [`TRACE_AFTER`] past the let-go.
    pub samples: Vec<Sample>,
    /// The highest throttle the firmware asked (0..1).
    pub throttle_peak: Option<f32>,
    /// s from the press to the throttle's first move (over 0.01).
    pub throttle_after_s: Option<f64>,
    /// The brake's travel: highest less lowest measured (0..1).
    pub brake_travel: Option<f32>,
    /// s from the let-go to the brake's first rise (0.02 over its lowest).
    pub brake_after_s: Option<f64>,
}

impl Trace {
    fn summarise(&mut self) {
        let finite = |v: f32| v.is_finite().then_some(v);
        let throttle = |s: &Sample| finite(s.throttle_cmd).or(finite(s.throttle));
        self.throttle_peak = self.samples.iter().filter_map(throttle).reduce(f32::max);
        self.throttle_after_s = self
            .samples
            .iter()
            .find(|s| throttle(s).is_some_and(|v| v > 0.01))
            .map(|s| s.t);
        let brakes: Vec<f32> = self
            .samples
            .iter()
            .filter_map(|s| finite(s.brake))
            .collect();
        let low = brakes.iter().copied().reduce(f32::min);
        let high = brakes.iter().copied().reduce(f32::max);
        self.brake_travel = low.zip(high).map(|(l, h)| h - l);
        self.brake_after_s = low.and_then(|l| {
            self.samples
                .iter()
                .find(|s| s.t >= self.held_s && finite(s.brake).is_some_and(|b| b > l + 0.02))
                .map(|s| s.t - self.held_s)
        });
    }
}

/// The pedal steps' state.
#[derive(Debug, Clone, Default)]
struct Pedals {
    /// The pedal held: which, when pressed, its last heartbeat.
    held: Option<(Pedal, Instant, Instant)>,
    /// Zeros until then, after a let-go.
    zeros_until: Option<Instant>,
    /// Must be let go before another press (after a cut-off, a takeover or a refusal).
    needs_release: bool,
    /// Why the last press was stopped or refused.
    stopped: Option<String>,
    /// Someone else's command, since.
    theirs_since: Option<Instant>,
    /// The trace being taken: it, when it started, when the let-go came.
    trace: Option<(Trace, Instant, Option<Instant>, Instant)>,
    /// The last finished trace.
    last: Option<Trace>,
    /// No new throttle pulse before then (the rest after one).
    rest_until: Option<Instant>,
    /// The checklist's words for the last good ACCELERATE (a peak under the cap) and brake
    /// (the brake moved).
    accelerated: Option<String>,
    braked: Option<String>,
}

/// Whether a press of `p` may start now, or why not: [`pedals_allowed`], plus a person's
/// WHEELS IN THE AIR, the Drive tab not driving, and for ACCELERATE the rest after the last
/// pulse and a fresh throttle reading (the cap is checked on it: no reading, no pulse).
fn may_press(
    p: Pedal,
    now: Instant,
    seen: &Seen,
    stands: bool,
    wheels_up: bool,
    rest_until: Option<Instant>,
) -> Result<(), String> {
    pedals_allowed(seen.kind, stands, seen.estop)?;
    if !wheels_up {
        return Err(
            "press WHEELS IN THE AIR first: a person checks the car is on its stands".into(),
        );
    }
    if seen.drive_sending {
        return Err("the Drive tab is driving (GO held): one or the other".into());
    }
    if matches!(p, Pedal::Accelerate | Pedal::SteerSteps) {
        if let Some(until) = rest_until.filter(|u| now < *u) {
            return Err(format!(
                "resting {:.1} s after the last pulse",
                until.duration_since(now).as_secs_f64()
            ));
        }
        if seen.throttle.is_none() {
            return Err(
                "no fresh throttle reading (/vehicle/throttle; the legacy bridge gives one only \
                 with uplink: true): the 15 % cap can't be checked, so no pulse"
                    .into(),
            );
        }
    }
    Ok(())
}

/// Whether the pedal steps may send here, or why not.
///
/// # Errors
///
/// Why not, in words for the page.
pub fn pedals_allowed(kind: Kind, stands: bool, estop: bool) -> Result<(), String> {
    if estop {
        return Err("the e-stop is on".into());
    }
    match kind {
        Kind::Sim | Kind::Bench | Kind::Stands => Ok(()),
        Kind::Real if stands => Ok(()),
        Kind::Real => Err(
            "the real car on the ground: the pedal steps need the car on \
                           stands, said by its launch (car.launch.py stands:=true)"
                .into(),
        ),
        Kind::Replay => Err("a replay: nothing to drive".into()),
        Kind::Unknown => Err("nothing has said where the data comes from (/system/source)".into()),
    }
}

/// The room's passes, and the bake.
#[derive(Debug, Clone, Default)]
struct Room {
    /// The pass being recorded, and when it ends.
    recording: Option<(Recorder, Instant)>,
    passes: Vec<Pass>,
    /// The same passes as 0.25 m voxels (the `voxels/` layer beside the scene): the one
    /// recording, and those done.
    voxels: Option<RoomPass>,
    voxel_passes: Vec<RoomPass>,
    /// The frame the cubes came in (the scene's).
    frame: Option<String>,
    /// What the last bake kept and let go: (still cells, gone cells, when).
    baked: Option<(usize, usize, String)>,
    /// Said about the last press.
    said: Option<String>,
}

/// The Lab page.
#[derive(Debug, Clone)]
pub struct Lab {
    enabled: bool,
    stands: bool,
    dir: PathBuf,
    cal: CalPage,
    saved: Option<String>,
    pedals: Pedals,
    room: Room,
    /// The session's record, kept until written (each line also goes to `session.log`).
    record: VecDeque<String>,
    /// A person pressed WHEELS IN THE AIR this session: the pedals need it.
    wheels_up: bool,
    /// E-STOP presses not yet sent.
    estops: u32,
    /// ARM or DISARM pressed, not yet asked of the bridge: the last press wins.
    arming: Option<bool>,
    /// m: `vehicle.yaml`'s wheelbase (panel-core's built-in copy), for the steering
    /// steps' turn rate.
    wheelbase: f64,
    /// The steering steps started, and their trace ended, since the last look.
    steer_events: (bool, bool),
}

/// What the page shows of the Lab.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct LabView {
    /// On (`--lab DIR`).
    pub enabled: bool,
    /// The scene's folder.
    pub dir: String,
    /// `--stands`: a person said the wheels are off the ground.
    pub stands: bool,
    /// Step 1-2: the calibration page's line ("SOFTWARE ALLOWS", or why not).
    pub cal_allowed: String,
    /// What the calibration page does now.
    pub cal_mode: String,
    /// Its note.
    pub cal_note: Option<String>,
    /// The steering actuator's position, counts.
    pub position: Option<u16>,
    /// The marks: left, centre, right (counts).
    pub marks: [Option<u16>; 3],
    /// The limits from the marks, or why not.
    pub limits: Option<String>,
    /// The lock-to-lock check's outcome.
    pub checked: Option<String>,
    /// Where SAVE wrote, or why not.
    pub saved: Option<String>,
    /// A person pressed WHEELS IN THE AIR this session.
    pub wheels_up: bool,
    /// Steps 3-4: whether the pedals may send, or why not.
    pub pedals_on: bool,
    /// Why not.
    pub pedals_why: String,
    /// The pedal held.
    pub pedal: Option<Pedal>,
    /// Let go first.
    pub needs_release: bool,
    /// Why the last press stopped.
    pub stopped: Option<String>,
    /// m/s sent now, if anything.
    pub sending: Option<f64>,
    /// The last trace.
    pub trace: Option<Trace>,
    /// Steps 5-6: s left in the pass being recorded.
    pub recording_s: Option<f64>,
    /// Clouds in it so far.
    pub recording_clouds: u32,
    /// Passes recorded.
    pub passes: usize,
    /// The last bake: still cells, gone cells, when.
    pub baked: Option<(usize, usize, String)>,
    /// Said about the last room press.
    pub room_said: Option<String>,
    /// The bridge says the car is armed, as heard lately (the feed fills it in).
    pub armed: Option<bool>,
    /// The bridge's answer to the last ARM or DISARM (the feed fills it in).
    pub arm_said: Option<String>,
    /// The session's checklist (the feed fills it in).
    pub checklist: Option<crate::lab_list::ChecklistView>,
}

impl Lab {
    /// The page: on only with `enabled` (`--lab DIR`), the scene in `dir`; `stands`: the
    /// launch said the wheels are off the ground.
    #[must_use]
    pub fn new(enabled: bool, stands: bool, dir: PathBuf, cal: CalSettings) -> Self {
        Self {
            enabled,
            stands,
            dir,
            cal: CalPage::new(cal),
            saved: None,
            pedals: Pedals::default(),
            room: Room::default(),
            record: VecDeque::new(),
            wheels_up: false,
            estops: 0,
            arming: None,
            wheelbase: panel_core::vehicle::Vehicle::default().wheelbase,
            steer_events: (false, false),
        }
    }

    /// The steering steps started, and ended (their trace done), since the last call: the
    /// Places page records them and fits the lag.
    pub fn take_steer_events(&mut self) -> (bool, bool) {
        std::mem::take(&mut self.steer_events)
    }

    /// For the checklist: what the page saw of WHEELS IN THE AIR, ACCELERATE, the brake
    /// and the room's bake, each in words (`None`: not yet).
    #[must_use]
    pub fn evidence(&self) -> crate::lab_list::Evidence {
        crate::lab_list::Evidence {
            wheels: self
                .wheels_up
                .then(|| "WHEELS IN THE AIR pressed".to_owned()),
            accelerate: self.pedals.accelerated.clone(),
            brake: self.pedals.braked.clone(),
            room: self.room.baked.as_ref().map(|(still, gone, at)| {
                format!(
                    "baked from {} passes: {still} still cells, {gone} let go ({at})",
                    self.room.passes.len()
                )
            }),
            ..crate::lab_list::Evidence::default()
        }
    }

    /// On.
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// The scene file.
    #[must_use]
    pub fn scene_file(dir: &Path) -> PathBuf {
        dir.join("scene.yaml")
    }

    fn note(&mut self, line: String) {
        self.record.push_back(line);
    }

    /// E-STOP was pressed since the last call: the node publishes its burst.
    pub fn take_estop(&mut self) -> bool {
        let pressed = self.estops > 0;
        self.estops = 0;
        pressed
    }

    /// ARM (true) or DISARM was pressed since the last call: the node asks the bridge.
    pub fn take_arming(&mut self) -> Option<bool> {
        self.arming.take()
    }

    /// The record's new lines, to write.
    pub fn take_record(&mut self) -> Vec<String> {
        self.record.drain(..).collect()
    }

    fn cal_ready(&self, seen: &Seen) -> Vec<NotReady> {
        calibration::readiness(&self.cal_situation(seen))
    }

    fn cal_situation(&self, seen: &Seen) -> calibration::Situation {
        calibration::Situation {
            estop: seen.estop,
            speed: seen.speed,
            still_confirmed: self.cal.still_confirmed(),
            raw: seen.raw,
        }
    }

    /// One input from the page; `stamp` names files (UTC).
    pub fn input(&mut self, input: Input, now: Instant, seen: &Seen, stamp: &str) {
        if !self.enabled {
            return;
        }
        match input {
            Input::Cal(p) => {
                let ready = self.cal_ready(seen);
                let position = seen.raw.and_then(|r| r.position);
                self.cal.press(p, now, position, &ready);
                self.note(format!("{stamp} steering: {p:?} at {position:?}"));
            }
            Input::Save => self.save(stamp),
            Input::Pedal(p) => self.pedal_beat(p, now, seen, stamp),
            Input::LetGo => self.let_go(now),
            Input::Record => self.record_pass(now),
            Input::Bake => self.bake(stamp),
            Input::WheelsUp => {
                self.wheels_up = !self.wheels_up;
                if !self.wheels_up {
                    self.stop_pedal("WHEELS IN THE AIR withdrawn", now);
                    self.arming = Some(false);
                }
                self.note(format!("{stamp} wheels in the air: {}", self.wheels_up));
            }
            Input::Estop => {
                self.estops += 1;
                self.stop_pedal("E-STOP pressed", now);
                self.note(format!("{stamp} E-STOP pressed on the Lab page"));
            }
            Input::Arm if self.wheels_up => {
                self.arming = Some(true);
                self.note(format!("{stamp} ARM pressed"));
            }
            Input::Arm => self.note(format!(
                "{stamp} ARM refused: press WHEELS IN THE AIR first"
            )),
            Input::Disarm => {
                self.stop_pedal("DISARM pressed", now);
                self.arming = Some(false);
                self.note(format!("{stamp} DISARM pressed"));
            }
            // The checklist's: the feed keeps the list.
            Input::Tick(..) | Input::NewSession => {}
            Input::Again => {
                self.room.passes.clear();
                self.room.recording = None;
                self.room.voxel_passes.clear();
                self.room.voxels = None;
                self.room.said = Some("passes forgotten: record the room again".into());
                self.note(format!("{stamp} room: start again"));
            }
        }
    }

    fn save(&mut self, stamp: &str) {
        let (Some(Ok(limits)), Some(marks)) = (self.cal.limits(), self.cal.marks()) else {
            self.saved = Some("NOT saved: mark left, centre and right first".into());
            return;
        };
        let text = calibration::result_file(&limits, marks, self.cal.checked());
        let path = self.dir.join(format!("steering-{stamp}.txt"));
        self.saved = Some(
            match std::fs::create_dir_all(&self.dir).and_then(|()| std::fs::write(&path, &text)) {
                Ok(()) => format!("saved to {}", path.display()),
                Err(e) => format!("NOT saved ({e}): the lines are in the session record"),
            },
        );
        self.note(format!("{stamp} steering saved:\n{text}"));
    }

    fn pedal_beat(&mut self, p: Pedal, now: Instant, seen: &Seen, stamp: &str) {
        let pd = &mut self.pedals;
        match pd.held {
            Some((held, at, _)) if held == p => pd.held = Some((p, at, now)),
            Some(_) => {}
            None if pd.needs_release => {}
            None => match self::may_press(p, now, seen, self.stands, self.wheels_up, pd.rest_until)
            {
                Ok(()) => {
                    // The last press's trace, still in its 3 s after the let-go: kept,
                    // cut short, not lost.
                    self.finish_trace(stamp);
                    let pd = &mut self.pedals;
                    if p == Pedal::SteerSteps {
                        self.steer_events.0 = true;
                    }
                    pd.held = Some((p, now, now));
                    pd.stopped = None;
                    pd.zeros_until = None;
                    pd.theirs_since = None;
                    pd.trace = Some((
                        Trace {
                            pedal: p,
                            held_s: 0.0,
                            samples: Vec::new(),
                            throttle_peak: None,
                            throttle_after_s: None,
                            brake_travel: None,
                            brake_after_s: None,
                        },
                        now,
                        None,
                        now,
                    ));
                }
                Err(why) => {
                    pd.stopped = Some(why);
                    pd.needs_release = true;
                }
            },
        }
    }

    fn let_go(&mut self, now: Instant) {
        let pd = &mut self.pedals;
        if let Some((p, _, _)) = pd.held.take() {
            pd.zeros_until = Some(now + ZEROS);
            if matches!(p, Pedal::Accelerate | Pedal::SteerSteps) {
                pd.rest_until = Some(now + REST);
            }
            if let Some((_, _, gone, _)) = pd.trace.as_mut() {
                gone.get_or_insert(now);
            }
        }
        pd.needs_release = false;
    }

    fn stop_pedal(&mut self, why: &str, now: Instant) {
        self.let_go(now);
        self.pedals.needs_release = true;
        self.pedals.stopped = Some(why.to_owned());
    }

    fn record_pass(&mut self, now: Instant) {
        if self.room.recording.is_some() {
            self.room.said = Some("a pass is already recording".into());
            return;
        }
        let Some(r) = Recorder::new(scene_core::RESOLUTION) else {
            return;
        };
        self.room.recording = Some((r, now + PASS_TIME));
        self.room.voxels = Some(RoomPass::new(Grid::default(), BAKE_LEVEL));
        self.room.said = Some(format!(
            "recording pass {}: everybody still for 30 s",
            self.room.passes.len() + 1
        ));
    }

    /// One cloud of cubes (x, y, z) in `frame`: counted while a pass records.
    pub fn cubes(&mut self, frame: &str, points: &[[f64; 3]]) {
        if let Some((r, _)) = self.room.recording.as_mut() {
            r.add(points);
            if let Some(v) = self.room.voxels.as_mut() {
                v.add(points);
            }
            self.room.frame = Some(frame.trim_start_matches('/').to_owned());
        }
    }

    /// The passes' voxels into `<dir>/voxels/` (the old bake's files gone): what it says.
    fn bake_voxels(&self) -> String {
        let dir = self.dir.join(LAYER);
        if self.room.voxel_passes.len() != self.room.passes.len() {
            return "no voxels (a pass without them)".into();
        }
        match voxel_place::bake_room(&self.room.voxel_passes, BAKE_LEVEL, &dir) {
            Ok(Some((room, wrote))) => format!(
                "{} still voxels of 0.25 m ({} let go), {} kB in {}",
                room.still,
                room.gone,
                wrote.bytes / 1000,
                dir.display()
            ),
            Ok(None) => "no voxels baked".into(),
            Err(e) => format!("voxels NOT baked: {e}"),
        }
    }

    fn bake(&mut self, stamp: &str) {
        let frame = self
            .room
            .frame
            .clone()
            .unwrap_or_else(|| "base_link".into());
        match bake(&self.room.passes, "room", &frame, stamp) {
            Err(e) => self.room.said = Some(e.to_string()),
            Ok(baked) => {
                // The voxels first: the things node reads them when scene.yaml changes.
                let voxels = self.bake_voxels();
                let file = Self::scene_file(&self.dir);
                let written = std::fs::create_dir_all(&self.dir)
                    .and_then(|()| std::fs::write(&file, baked.scene.to_text()));
                let (still, gone) = (baked.scene.cells.len(), baked.gone.len());
                self.room.said = Some(match written {
                    Ok(()) => format!(
                        "baked from {} passes: {still} still cells kept, {gone} let go (people, \
                         things moved); {}; {voxels}",
                        baked.scene.passes,
                        file.display()
                    ),
                    Err(e) => format!("NOT baked: {} ({e})", file.display()),
                });
                self.room.baked = Some((still, gone, stamp.to_owned()));
                self.note(format!(
                    "{stamp} room baked: {still} still, {gone} gone, {} passes",
                    baked.scene.passes
                ));
            }
        }
    }

    /// Call often (the feed's 5 ms): what to send to the buttons slot and the steering
    /// calibration topic now. `stamp` names the files.
    pub fn step(
        &mut self,
        now: Instant,
        seen: &Seen,
        stamp: &str,
    ) -> (Option<Command>, Option<Request>) {
        if !self.enabled {
            return (None, None);
        }
        let ready = self.cal_ready(seen);
        let request = self.cal.tick(now, seen.raw, &ready);
        self.finish_pass(now, stamp);
        (self.pedal_step(now, seen, stamp), request)
    }

    fn finish_pass(&mut self, now: Instant, stamp: &str) {
        let done = self
            .room
            .recording
            .as_ref()
            .is_some_and(|(_, end)| now >= *end);
        if !done {
            return;
        }
        let Some((r, _)) = self.room.recording.take() else {
            return;
        };
        let voxels = self.room.voxels.take();
        match r.finish() {
            Some(pass) => {
                let n = self.room.passes.len() + 1;
                self.room.said = Some(format!(
                    "pass {n} done: {} clouds, {} cells. Move people, then RECORD again (2-3 \
                     passes), or BAKE",
                    pass.clouds,
                    pass.cells.len()
                ));
                let frame = self
                    .room
                    .frame
                    .clone()
                    .unwrap_or_else(|| "base_link".into());
                let file = self
                    .dir
                    .join("passes")
                    .join(format!("pass-{n}-{stamp}.yaml"));
                let written = file
                    .parent()
                    .map(std::fs::create_dir_all)
                    .transpose()
                    .and_then(|_| {
                        std::fs::write(&file, pass.as_scene("pass", &frame, stamp).to_text())
                    });
                if let Err(e) = &written {
                    // Kept in memory for the bake all the same; the file is the record.
                    self.room.said = Some(format!(
                        "pass {n} done, but NOT saved to {} ({e}): BAKE still works",
                        file.display()
                    ));
                }
                self.note(format!(
                    "{stamp} room pass {n}: {} clouds, {} cells{}",
                    pass.clouds,
                    pass.cells.len(),
                    written
                        .map_or_else(|e| format!(" (file not written: {e})"), |()| String::new())
                ));
                self.room.passes.push(pass);
                self.room.voxel_passes.extend(voxels);
            }
            None => {
                self.room.said = Some(
                    "no cubes came in 30 s (/perception/voxels/cubes): is the lidar on, and \
                     voxels or things running?"
                        .into(),
                );
            }
        }
    }

    fn pedal_step(&mut self, now: Instant, seen: &Seen, stamp: &str) -> Option<Command> {
        // The heartbeat gone: let go.
        if let Some((_, _, beat)) = self.pedals.held {
            if now.duration_since(beat) > HOLD {
                self.let_go(now);
            }
        }
        if let Some((p, at, _)) = self.pedals.held {
            let throttle = seen
                .throttle
                .map(|(c, m)| if c.is_finite() { c } else { m })
                .filter(|v| v.is_finite());
            if let Err(why) = pedals_allowed(seen.kind, self.stands, seen.estop) {
                self.stop_pedal(&why, now);
            } else if seen.drive_sending {
                self.stop_pedal("the Drive tab drives (GO held)", now);
            } else if matches!(p, Pedal::Accelerate | Pedal::SteerSteps) && throttle.is_none() {
                // Fails closed: no fresh reading, no pulse.
                self.stop_pedal("the throttle reading was lost: 0 sent", now);
            } else if throttle.is_some_and(|v| f64::from(v) > THROTTLE_CAP + 0.005) {
                // Ben's cap is on what the car does, not only on what is asked: a speed
                // loop (speed_loop pi, or the simulator's) may push past it.
                let why = format!(
                    "the throttle reached {:.0} %, over the {:.0} % cap: 0 sent",
                    100.0 * throttle.unwrap_or(0.0),
                    100.0 * THROTTLE_CAP
                );
                self.stop_pedal(&why, now);
            } else {
                let ours = self.pedal_command(p, at, now);
                // Someone else driving: twist_mux passes theirs, not ours.
                let theirs = seen
                    .mux
                    .is_some_and(|m| (m.speed - ours.speed).abs() > 0.05);
                if theirs {
                    let since = *self.pedals.theirs_since.get_or_insert(now);
                    if now.duration_since(since) >= TAKEOVER {
                        self.stop_pedal("someone else drives (twist_mux passes theirs)", now);
                    }
                } else {
                    self.pedals.theirs_since = None;
                }
            }
        }
        let sending = match (self.pedals.held, self.pedals.zeros_until) {
            (Some((p, at, _)), _) => Some(self.pedal_command(p, at, now)),
            (None, Some(until)) if now < until => Some(Command::ZERO),
            _ => None,
        };
        if sending.is_none() {
            self.pedals.zeros_until = None;
        }
        self.sample(now, seen, sending, stamp);
        sending
    }

    /// The command for `p` pressed at `at`: the throttle pulse, or the steering steps,
    /// then 0.
    fn pedal_command(&self, p: Pedal, at: Instant, now: Instant) -> Command {
        let held = now.duration_since(at);
        match p {
            Pedal::Accelerate if held < PEDAL_TIME => Command {
                speed: PEDAL_SPEED,
                yaw_rate: 0.0,
            },
            Pedal::SteerSteps => match steer_step_at(held.as_secs_f64()) {
                Some(angle) => Command::from_steering(STEER_SPEED, angle, self.wheelbase),
                None => Command::ZERO,
            },
            _ => Command::ZERO,
        }
    }

    fn sample(&mut self, now: Instant, seen: &Seen, sending: Option<Command>, stamp: &str) {
        let Some((trace, start, gone, next)) = self.pedals.trace.as_mut() else {
            return;
        };
        if now >= *next {
            *next = now + SAMPLE;
            let (tc, tm) = seen.throttle.unwrap_or((f32::NAN, f32::NAN));
            let (bc, bm) = seen.brake.unwrap_or((f32::NAN, f32::NAN));
            trace.samples.push(Sample {
                t: now.duration_since(*start).as_secs_f64(),
                throttle_cmd: tc,
                throttle: tm,
                brake_cmd: bc,
                brake: bm,
                sent: sending.map_or(f64::NAN, |c| c.speed),
            });
        }
        let Some(g) = *gone else {
            return;
        };
        if now.duration_since(g) < TRACE_AFTER {
            return;
        }
        self.finish_trace(stamp);
    }

    /// The trace taken so far, summed up into the record and the checklist's words
    /// (after [`TRACE_AFTER`], or cut short by the next press).
    fn finish_trace(&mut self, stamp: &str) {
        let Some((mut trace, start, gone, _)) = self.pedals.trace.take() else {
            return;
        };
        trace.held_s = gone.map_or(0.0, |g| g.duration_since(start).as_secs_f64());
        trace.summarise();
        let line = format!(
            "{stamp} pedal {:?}: held {:.1} s; throttle peak {:?}, moved after {:?} s; brake \
             travel {:?}, rose {:?} s after the let-go; {} samples",
            trace.pedal,
            trace.held_s,
            trace.throttle_peak,
            trace.throttle_after_s,
            trace.brake_travel,
            trace.brake_after_s,
            trace.samples.len()
        );
        self.record.push_back(line);
        match trace.pedal {
            Pedal::SteerSteps => self.steer_events.1 = true,
            Pedal::Accelerate => {
                if let Some(peak) = trace
                    .throttle_peak
                    .filter(|p| *p > 0.01 && f64::from(*p) <= THROTTLE_CAP + 0.005)
                {
                    self.pedals.accelerated = Some(format!(
                        "throttle peak {:.0} % (cap {:.0} %), moved after {:.2} s",
                        100.0 * peak,
                        100.0 * THROTTLE_CAP,
                        trace.throttle_after_s.unwrap_or(f64::NAN)
                    ));
                }
            }
            Pedal::Brake | Pedal::HoldBrake => {
                if let Some(travel) = trace.brake_travel.filter(|t| *t > 0.02) {
                    self.pedals.braked = Some(format!(
                        "the brake moved {:.0} %{}",
                        100.0 * travel,
                        trace
                            .brake_after_s
                            .map_or(String::new(), |s| format!(", {s:.2} s after the let-go"))
                    ));
                }
            }
        }
        self.pedals.last = Some(trace);
    }

    /// What the page shows.
    #[must_use]
    pub fn view(&self, now: Instant, seen: &Seen) -> LabView {
        let allowed = calibration::allowance(&self.cal_situation(seen));
        let pedals = may_press(
            Pedal::Accelerate,
            now,
            seen,
            self.stands,
            self.wheels_up,
            self.pedals.rest_until,
        );
        let sending = match (self.pedals.held, self.pedals.zeros_until) {
            (Some((p, at, _)), _) => Some(self.pedal_command(p, at, now).speed),
            (None, Some(until)) if now < until => Some(0.0),
            _ => None,
        };
        LabView {
            enabled: self.enabled,
            dir: self.dir.display().to_string(),
            stands: self.stands,
            cal_allowed: match allowed {
                Allowance::NotAllowed(_) | Allowance::SoftwareAllows { .. } => allowed.to_string(),
            },
            cal_mode: format!("{:?}", self.cal.mode())
                .split(['(', ' ', '{'])
                .next()
                .unwrap_or("")
                .to_owned(),
            cal_note: self.cal.note().map(str::to_owned),
            position: seen.raw.and_then(|r| r.position),
            marks: [Mark::Left, Mark::Centre, Mark::Right].map(|m| self.cal.mark(m)),
            limits: self.cal.limits().map(|l| match l {
                Ok(l) => format!("centre {}, {}..{} (±{})", l.centre, l.lo, l.hi, l.half),
                Err(e) => format!("not yet: {e}"),
            }),
            checked: self.cal.checked().map(ToString::to_string),
            saved: self.saved.clone(),
            wheels_up: self.wheels_up,
            pedals_on: pedals.is_ok(),
            pedals_why: match pedals {
                Ok(()) => format!(
                    "may send: ACCELERATE is {PEDAL_SPEED} m/s ({:.0} % throttle in open mode) \
                     for at most {} s a press",
                    100.0 * PEDAL_SPEED / FULL_THROTTLE_SPEED,
                    PEDAL_TIME.as_secs()
                ),
                Err(why) => why,
            },
            pedal: self.pedals.held.map(|(p, _, _)| p),
            needs_release: self.pedals.needs_release,
            stopped: self.pedals.stopped.clone(),
            sending,
            trace: self.pedals.last.clone(),
            recording_s: self
                .room
                .recording
                .as_ref()
                .map(|(_, end)| end.saturating_duration_since(now).as_secs_f64()),
            recording_clouds: self.room.recording.as_ref().map_or(0, |(r, _)| r.clouds()),
            passes: self.room.passes.len(),
            baked: self.room.baked.clone(),
            room_said: self.room.said.clone(),
            armed: None,
            arm_said: None,
            checklist: None,
        }
    }
}

/// A baked scene for the Monitor: a cell's size (m), its frame, its cells (i, j).
pub type SceneCells = (f64, String, Vec<(i32, i32)>);

/// The baked scene for the page's Monitor: its cells (i, j) and their size, if baked.
#[must_use]
pub fn scene_cells(dir: &Path) -> Option<SceneCells> {
    let text = std::fs::read_to_string(Lab::scene_file(dir)).ok()?;
    let scene = Scene::from_text(&text).ok()?;
    Some((
        scene.resolution,
        scene.frame,
        scene.cells.into_iter().collect(),
    ))
}

/// What the Monitor hears (`lab_ros`): the things, the car's pose, the behaviour's state.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Monitor {
    /// `/world/things`, in odom.
    pub things: Vec<MonitorThing>,
    /// The car in odom: x, y, yaw.
    pub car: Option<(f64, f64, f64)>,
    /// `/world/road_ahead`'s state and reason.
    pub behaviour: Option<(String, String)>,
    /// The newest cloud of the lidar's cubes from above, in base_link (x, y): one per
    /// [`CUBE_CELL`] cell, within [`CUBES_WITHIN`] (the Campus page's live view).
    pub cubes: Vec<[f64; 2]>,
    /// The voxel map's newest level-of-detail squares from above (`/perception/voxel_map/lod`,
    /// base_link): see [`voxel_map_from_above`].
    pub voxel_map: Vec<[f32; 5]>,
    /// The armed bit of `/control/car/link_frame`, and when it came.
    pub armed: Option<(bool, Instant)>,
    /// The bridge's answer to the last ARM or DISARM.
    pub arm_said: Option<String>,
}

/// The armed bit older than this is no news.
pub const ARMED_FRESH: Duration = Duration::from_secs(1);

/// m: the cubes' cell on the Monitor.
pub const CUBE_CELL: f64 = 0.25;
/// m from the car: the cubes kept for the Monitor.
pub const CUBES_WITHIN: f64 = 16.0;

/// The cubes from above: one point per `CUBE_CELL` cell within `CUBES_WITHIN` of the car
/// (base_link), at most 5,000, so the page's JSON stays small.
#[must_use]
pub fn cubes_from_above(points: &[[f64; 3]]) -> Vec<[f64; 2]> {
    let mut cells = std::collections::BTreeSet::new();
    for p in points {
        if p[0].is_finite() && p[1].is_finite() && p[0].hypot(p[1]) <= CUBES_WITHIN {
            #[allow(clippy::cast_possible_truncation)]
            cells.insert((
                (p[0] / CUBE_CELL).floor() as i32,
                (p[1] / CUBE_CELL).floor() as i32,
            ));
        }
    }
    cells
        .into_iter()
        .take(5000)
        .map(|(x, y)| {
            [
                (f64::from(x) + 0.5) * CUBE_CELL,
                (f64::from(y) + 0.5) * CUBE_CELL,
            ]
        })
        .collect()
}

/// At most this many voxel-map squares go to the page, nearest first.
pub const VOXEL_MAP_MOST: usize = 4000;

/// The voxel map from above, for the Monitor: one square per occupied column, as
/// `[x, y, size, level, z]` (base_link; x and y its centre, size its edge in m, level its
/// level of detail, z the column's highest voxel centre), the nearest
/// [`VOXEL_MAP_MOST`] first, x y z rounded to the cm so the page's JSON stays small.
/// `voxels` are `/perception/voxel_map/lod`'s rows: x, y, z, size, level.
#[must_use]
pub fn voxel_map_from_above(voxels: &[[f64; 5]]) -> Vec<[f32; 5]> {
    let mut columns: std::collections::HashMap<(i64, i64, i64), [f64; 5]> =
        std::collections::HashMap::new();
    for v in voxels {
        let [x, y, z, size, level] = *v;
        if !(v.iter().all(|n| n.is_finite()) && size > 0.0) {
            continue;
        }
        // A voxel's centre is a half size off its grid: the column is the cell it sits in.
        #[allow(clippy::cast_possible_truncation)]
        let key = (
            (x / size).floor() as i64,
            (y / size).floor() as i64,
            (size * 1000.0).round() as i64,
        );
        let top = columns.entry(key).or_insert([x, y, size, level, z]);
        if z > top[4] {
            *top = [x, y, size, level, z];
        }
    }
    let mut squares: Vec<[f64; 5]> = columns.into_values().collect();
    squares.sort_by(|a, b| {
        a[0].hypot(a[1])
            .total_cmp(&b[0].hypot(b[1]))
            .then(a[0].total_cmp(&b[0]))
            .then(a[1].total_cmp(&b[1]))
    });
    let cm = |v: f64| ((v * 100.0).round() / 100.0) as f32;
    squares
        .into_iter()
        .take(VOXEL_MAP_MOST)
        .map(|[x, y, size, level, z]| [cm(x), cm(y), size as f32, level as f32, cm(z)])
        .collect()
}

/// One thing as `/world/things` has it (odom).
#[derive(Debug, Clone, PartialEq)]
pub struct MonitorThing {
    /// Its tracker's id.
    pub id: u32,
    /// Its camera name, or unknown.
    pub kind: String,
    /// m, odom.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m/s.
    pub vx: f64,
    /// m/s.
    pub vy: f64,
    /// m along odom x.
    pub length: f64,
    /// m along odom y.
    pub width: f64,
}

/// A thing's pill in the car's frame (base_link), as the MPC holds it: the Monitor draws
/// these over the baked room.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct PillView {
    /// Its tracker's id.
    pub id: u32,
    /// Its name.
    pub kind: String,
    /// One end of its line, m (x forward, y left).
    pub a: [f64; 2],
    /// The other end.
    pub b: [f64; 2],
    /// m.
    pub radius: f64,
    /// m/s.
    pub speed: f64,
}

/// The Monitor's view.
#[derive(Debug, Clone, Serialize, PartialEq, Default)]
pub struct MonitorView {
    /// Each thing's pill, in base_link.
    pub pills: Vec<PillView>,
    /// One line: what the car would do.
    pub doing: String,
    /// The lidar's cubes from above, base_link.
    pub cubes: Vec<[f64; 2]>,
    /// The voxel map from above, base_link: `[x, y, size, level, z]` each.
    pub voxel_map: Vec<[f32; 5]>,
}

/// m: a thing nearer than this ahead and within the lane's half width is "ahead".
const AHEAD_HALF_WIDTH: f64 = 2.0;

impl Monitor {
    /// The things as pills in base_link, and what the car would do.
    #[must_use]
    pub fn view(&self) -> MonitorView {
        let (cx, cy, cyaw) = self.car.unwrap_or((0.0, 0.0, 0.0));
        let (s, c) = cyaw.sin_cos();
        let local = |x: f64, y: f64| {
            let (dx, dy) = (x - cx, y - cy);
            [c * dx + s * dy, -s * dx + c * dy]
        };
        let pills: Vec<PillView> = self
            .things
            .iter()
            .filter_map(|t| {
                let seen = scene_core::Seen {
                    x: t.x,
                    y: t.y,
                    vx: t.vx,
                    vy: t.vy,
                    length: t.length,
                    width: t.width,
                };
                let p = scene_core::Pill::of(scene_core::Kind::of(&t.kind), &seen, 1.0)?;
                Some(PillView {
                    id: t.id,
                    kind: t.kind.clone(),
                    a: local(p.a.0, p.a.1),
                    b: local(p.b.0, p.b.1),
                    radius: p.radius,
                    speed: t.vx.hypot(t.vy),
                })
            })
            .collect();
        let ahead = pills
            .iter()
            .map(|p| {
                let mid = [(p.a[0] + p.b[0]) / 2.0, (p.a[1] + p.b[1]) / 2.0];
                (p, mid)
            })
            .filter(|(_, m)| m[0] > 0.0 && m[1].abs() < AHEAD_HALF_WIDTH)
            .min_by(|x, y| x.1[0].total_cmp(&y.1[0]));
        let name = |k: &str| {
            if k.is_empty() || k == "unknown" {
                "something".to_owned()
            } else {
                format!("the {}", k.replace('_', " "))
            }
        };
        let thing = ahead.map(|(p, m)| format!("{}, {:.1} m ahead", name(&p.kind), m[0]));
        let doing = match (&self.behaviour, thing) {
            (Some((state, reason)), Some(t)) if state != "DRIVE" => {
                format!(
                    "{state}{}: {t}",
                    if reason.is_empty() {
                        String::new()
                    } else {
                        format!(" ({reason})")
                    }
                )
            }
            (Some((state, reason)), None) => {
                format!(
                    "{state}{}: nothing ahead",
                    if reason.is_empty() {
                        String::new()
                    } else {
                        format!(" ({reason})")
                    }
                )
            }
            (_, Some(t)) => format!("would slow for {t}"),
            (None, None) => format!("{} things seen, none ahead", pills.len()),
        };
        MonitorView {
            pills,
            doing,
            cubes: self.cubes.clone(),
            voxel_map: self.voxel_map.clone(),
        }
    }
}

/// The Rust ESP32's direct socket (`wifi-control`, bench-core's shared bench), from the
/// status-lines URL `aav_web --esp32` reads: `ws://HOST:PORT/ws` becomes
/// `ws://HOST:PORT/direct`. The page's pedal and steering cards use it when it answers
/// (Ben, 13 Dec: bench tests go to the ESP32 directly), and ROS otherwise.
#[must_use]
pub fn esp32_direct_url(status_url: &str) -> Option<String> {
    let base = status_url.strip_suffix("/ws")?;
    let host = base
        .strip_prefix("ws://")
        .or_else(|| base.strip_prefix("wss://"))?;
    (!host.is_empty() && !host.contains('/')).then(|| format!("{base}/direct"))
}

/// One echo from the ESP32's direct socket (`{"echo":7,"from":"orin","did":"throttle",
/// "at_ms":1234,"refused":null}`), as a line of the session's record; `None` for anything
/// else. So every command the ESP32 accepted is recorded, whichever page sent it.
#[must_use]
pub fn esp32_echo_record(line: &str, stamp: &str) -> Option<String> {
    if line.len() > 512 {
        return None;
    }
    let v: serde_json::Value = serde_json::from_str(line).ok()?;
    let seq = v.get("echo")?.as_u64()?;
    let clean = |s: &str| -> String {
        s.chars()
            .filter(|c| c.is_ascii_alphanumeric() || " -_.".contains(*c))
            .take(32)
            .collect()
    };
    let from = clean(v.get("from")?.as_str()?);
    let did = clean(v.get("did")?.as_str()?);
    let at = v
        .get("at_ms")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(0);
    let refused = match v.get("refused").and_then(serde_json::Value::as_str) {
        Some(why) => format!(", refused: {}", clean(why)),
        None => String::new(),
    };
    Some(format!(
        "{stamp} esp32 #{seq} (board {at} ms): {from} sent {did}{refused}"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use panel_core::{calibration::FirmwareState, sweep::SweepSettings};

    fn settings() -> CalSettings {
        CalSettings {
            jog_step: 50,
            jog_min: 400,
            jog_max: 3500,
            sweep: SweepSettings::default(),
        }
    }

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("aav-lab-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn lab(name: &str, stands: bool) -> Lab {
        let mut lab = Lab::new(true, stands, dir(name), settings());
        lab.wheels_up = true;
        lab
    }

    fn seen(kind: Kind) -> Seen {
        Seen {
            kind,
            estop: false,
            mux: None,
            speed: Speed::Measured(0.0),
            raw: Some(Raw {
                position: Some(2000),
                state: FirmwareState::Off,
            }),
            throttle: Some((0.0, f32::NAN)),
            brake: Some((0.0, 0.2)),
            drive_sending: false,
        }
    }

    /// Hold `p` from `t` for `secs`, a beat every 50 ms, stepping every 10 ms; the speeds
    /// sent.
    fn hold(lab: &mut Lab, p: Pedal, t: Instant, secs: f64, s: &Seen) -> Vec<Option<f64>> {
        let mut sent = Vec::new();
        let mut k: u32 = 0;
        while f64::from(k) * 0.01 < secs {
            let now = t + Duration::from_millis(10 * u64::from(k));
            if k.is_multiple_of(5) {
                lab.input(Input::Pedal(p), now, s, "t");
            }
            sent.push(lab.step(now, s, "t").0.map(|c| c.speed));
            k += 1;
        }
        sent
    }

    #[test]
    fn a_press_right_after_another_keeps_the_first_ones_trace() {
        let mut lab = lab("cut", true);
        let mut s = seen(Kind::Real);
        s.throttle = Some((0.1, 0.1));
        let t = Instant::now();
        let mut at = t;
        while at < t + Duration::from_secs(2) {
            lab.input(Input::Pedal(Pedal::Accelerate), at, &s, "s");
            let _ = lab.step(at, &s, "s");
            at += Duration::from_millis(50);
        }
        lab.input(Input::LetGo, at, &s, "s");
        let _ = lab.step(at, &s, "s");
        // BRAKE at once, inside the accelerate's 3 s after the let-go.
        at += Duration::from_millis(100);
        lab.input(Input::Pedal(Pedal::Brake), at, &s, "s");
        let e = lab.evidence();
        assert!(e.accelerate.is_some_and(|w| w.contains("10 %")));
        assert!(lab.take_record().iter().any(|l| l.contains("Accelerate")));
    }

    #[test]
    fn steering_steps_turn_the_wheels_slowly_then_stop_and_say_so() {
        let mut lab = lab("steer", true);
        let s = seen(Kind::Real);
        let t = Instant::now();
        assert_eq!(steer_step_at(0.0), Some(0.0));
        assert_eq!(steer_step_at(4.0), Some(0.2));
        assert_eq!(steer_step_at(30.0), None);
        lab.input(Input::Pedal(Pedal::SteerSteps), t, &s, "s");
        assert_eq!(lab.take_steer_events(), (true, false));
        let mut at = t;
        let mut widest: f64 = 0.0;
        // Held (a heartbeat every 50 ms) to the end of the steps and past.
        while at < t + Duration::from_secs(23) {
            at += Duration::from_millis(50);
            lab.input(Input::Pedal(Pedal::SteerSteps), at, &s, "s");
            let (cmd, _) = lab.step(at, &s, "s");
            let cmd = cmd.expect("sending while held");
            assert!(cmd.speed <= STEER_SPEED + 1e-9);
            if cmd.speed > 0.0 {
                let angle = (cmd.yaw_rate * lab.wheelbase / cmd.speed).atan();
                widest = widest.max(angle.abs());
            }
        }
        assert!((widest - 0.3).abs() < 1e-6, "{widest}");
        // Past the steps: 0 while still held.
        assert_eq!(lab.step(at, &s, "s").0, Some(Command::ZERO));
        lab.input(Input::LetGo, at, &s, "s");
        let after = at + TRACE_AFTER + Duration::from_millis(100);
        let _ = lab.step(after, &s, "s");
        assert_eq!(lab.take_steer_events(), (false, true));
        // No throttle reading: refused, as ACCELERATE is.
        let mut blind = seen(Kind::Real);
        blind.throttle = None;
        let later = after + REST;
        lab.input(Input::Pedal(Pedal::SteerSteps), later, &blind, "s");
        assert!(lab.view(later, &blind).stopped.is_some());
    }

    #[test]
    fn names_go_both_ways() {
        for i in Input::ALL {
            assert_eq!(Input::from_name(i.name()), Some(i));
        }
        assert_eq!(Input::from_name("go"), None);
    }

    #[test]
    fn the_throttle_pulse_is_capped_and_ends_after_2_s() {
        let mut lab = lab("pulse", true);
        let s = seen(Kind::Stands);
        let t = Instant::now();
        let sent = hold(&mut lab, Pedal::Accelerate, t, 3.0, &s);
        assert_eq!(sent[0], Some(PEDAL_SPEED));
        assert!(sent.iter().flatten().all(|v| *v <= PEDAL_SPEED));
        // After 2 s, 0 while still held.
        assert_eq!(sent[210], Some(0.0));
        // Let go: 0.5 s of zeros, then nothing.
        let up = t + Duration::from_secs(3);
        lab.input(Input::LetGo, up, &s, "t");
        assert_eq!(
            lab.step(up + Duration::from_millis(100), &s, "t")
                .0
                .map(|c| c.speed),
            Some(0.0)
        );
        assert_eq!(lab.step(up + Duration::from_millis(600), &s, "t").0, None);
    }

    #[test]
    fn a_lost_heartbeat_lets_go() {
        let mut lab = lab("beat", true);
        let s = seen(Kind::Stands);
        let t = Instant::now();
        lab.input(Input::Pedal(Pedal::Accelerate), t, &s, "t");
        assert!(lab.step(t, &s, "t").0.is_some());
        let later = t + Duration::from_millis(300);
        assert_eq!(
            lab.step(later, &s, "t").0.map(|c| c.speed),
            Some(0.0),
            "zeros"
        );
        assert_eq!(lab.step(later + Duration::from_secs(1), &s, "t").0, None);
    }

    #[test]
    fn the_real_car_needs_the_stands_word_and_no_estop() {
        let mut ground = lab("ground", false);
        let t = Instant::now();
        let real = seen(Kind::Real);
        assert!(hold(&mut ground, Pedal::Accelerate, t, 0.5, &real)
            .iter()
            .all(Option::is_none));
        assert!(ground.view(t, &real).stopped.is_some());
        let mut stands = lab("stands", true);
        assert_eq!(
            hold(&mut stands, Pedal::Accelerate, t, 0.5, &real)[0],
            Some(PEDAL_SPEED)
        );
        let mut estop = lab("estop", true);
        let mut stopped = seen(Kind::Stands);
        stopped.estop = true;
        assert!(hold(&mut estop, Pedal::Brake, t, 0.5, &stopped)
            .iter()
            .all(Option::is_none));
        for kind in [Kind::Replay, Kind::Unknown] {
            assert!(pedals_allowed(kind, true, false).is_err());
        }
    }

    #[test]
    fn an_estop_or_a_takeover_stops_it_until_let_go() {
        let mut lab = lab("takeover", true);
        let mut s = seen(Kind::Stands);
        let t = Instant::now();
        hold(&mut lab, Pedal::Accelerate, t, 0.2, &s);
        // A person on the joystick: twist_mux passes 1 m/s.
        s.mux = Some(Command {
            speed: 1.0,
            yaw_rate: 0.0,
        });
        let later = t + Duration::from_millis(200);
        let sent = hold(&mut lab, Pedal::Accelerate, later, 1.0, &s);
        assert_eq!(sent.last().copied().flatten(), None, "stopped");
        assert!(lab.view(later, &s).needs_release);
        // Pressing again without a let-go does nothing.
        s.mux = None;
        let again = later + Duration::from_secs(2);
        assert!(hold(&mut lab, Pedal::Accelerate, again, 0.2, &s)
            .iter()
            .all(Option::is_none));
    }

    #[test]
    fn no_fresh_throttle_reading_no_pulse() {
        let mut lab = lab("nothrottle", true);
        let mut s = seen(Kind::Stands);
        s.throttle = None;
        let t = Instant::now();
        assert!(hold(&mut lab, Pedal::Accelerate, t, 0.3, &s)
            .iter()
            .all(Option::is_none));
        assert!(lab.view(t, &s).stopped.expect("why").contains("throttle"));
        // The brake needs none.
        lab.input(Input::LetGo, t + Duration::from_millis(300), &s, "t");
        let later = t + Duration::from_secs(1);
        assert_eq!(hold(&mut lab, Pedal::Brake, later, 0.2, &s)[0], Some(0.0));
        // Lost mid-pulse: 0 at once.
        let mut lab = lab_with_pulse();
        s.throttle = None;
        let now = Instant::now() + Duration::from_millis(200);
        assert_eq!(lab.step(now, &s, "t").0.map(|c| c.speed), Some(0.0));
    }

    /// A lab mid-pulse (held 0.2 s from now).
    fn lab_with_pulse() -> Lab {
        let mut lab = lab("pulse2", true);
        hold(
            &mut lab,
            Pedal::Accelerate,
            Instant::now(),
            0.2,
            &seen(Kind::Stands),
        );
        lab
    }

    #[test]
    fn a_pulse_needs_a_rest_before_the_next() {
        let mut lab = lab("rest", true);
        let s = seen(Kind::Stands);
        let t = Instant::now();
        hold(&mut lab, Pedal::Accelerate, t, 0.5, &s);
        let up = t + Duration::from_millis(500);
        lab.input(Input::LetGo, up, &s, "t");
        let soon = up + Duration::from_millis(600);
        assert!(hold(&mut lab, Pedal::Accelerate, soon, 0.2, &s)
            .iter()
            .all(Option::is_none));
        assert!(lab.view(soon, &s).stopped.expect("why").contains("resting"));
        lab.input(Input::LetGo, soon + Duration::from_millis(200), &s, "t");
        let rested = up + REST + Duration::from_millis(100);
        assert_eq!(
            hold(&mut lab, Pedal::Accelerate, rested, 0.2, &s)[0],
            Some(PEDAL_SPEED)
        );
    }

    #[test]
    fn arm_needs_the_wheels_word_and_withdrawing_it_disarms() {
        let (t, s) = (Instant::now(), seen(Kind::Real));
        let mut l = Lab::new(true, true, dir("arm"), settings());
        l.input(Input::Arm, t, &s, "t");
        assert_eq!(l.take_arming(), None, "nobody said the wheels are up");
        l.input(Input::WheelsUp, t, &s, "t");
        l.input(Input::Arm, t, &s, "t");
        assert_eq!((l.take_arming(), l.take_arming()), (Some(true), None));
        l.input(Input::WheelsUp, t, &s, "t");
        assert_eq!(l.take_arming(), Some(false));
        l.input(Input::Disarm, t, &s, "t");
        assert_eq!(l.take_arming(), Some(false), "DISARM always works");
    }

    #[test]
    fn wheels_up_drive_and_estop() {
        let s = seen(Kind::Stands);
        let t = Instant::now();
        let mut fresh = Lab::new(true, true, dir("wheels"), settings());
        assert!(hold(&mut fresh, Pedal::Brake, t, 0.2, &s)
            .iter()
            .all(Option::is_none));
        assert!(fresh.view(t, &s).stopped.expect("why").contains("WHEELS"));
        fresh.input(Input::LetGo, t, &s, "t");
        fresh.input(Input::WheelsUp, t, &s, "t");
        assert_eq!(hold(&mut fresh, Pedal::Brake, t, 0.2, &s)[0], Some(0.0));
        // The Drive tab's GO: the pedal stops; a new press is refused.
        let mut driving = s;
        driving.drive_sending = true;
        let later = t + Duration::from_millis(200);
        assert_eq!(
            fresh.step(later, &driving, "t").0.map(|c| c.speed),
            Some(0.0)
        );
        assert!(fresh
            .view(later, &driving)
            .stopped
            .expect("why")
            .contains("Drive"));
        // E-STOP: its burst is taken once, and the pedal stopped.
        let mut lab = lab_with_pulse();
        lab.input(Input::Estop, t, &s, "t");
        assert!(lab.take_estop() && !lab.take_estop());
        assert!(lab.view(t, &s).pedal.is_none());
    }

    #[test]
    fn a_throttle_over_the_cap_stops_the_pulse() {
        let mut lab = lab("cap", true);
        let mut s = seen(Kind::Stands);
        let t = Instant::now();
        assert_eq!(
            hold(&mut lab, Pedal::Accelerate, t, 0.2, &s)[0],
            Some(PEDAL_SPEED)
        );
        s.throttle = Some((0.24, f32::NAN));
        let sent = hold(
            &mut lab,
            Pedal::Accelerate,
            t + Duration::from_millis(200),
            0.2,
            &s,
        );
        assert_eq!(sent[0], Some(0.0), "zeros at once");
        assert!(lab.view(t, &s).stopped.expect("why").contains("15 %"));
    }

    #[test]
    fn brake_and_hold_brake_send_0_while_held() {
        let mut lab = lab("brake", true);
        let s = seen(Kind::Sim);
        let t = Instant::now();
        let sent = hold(&mut lab, Pedal::HoldBrake, t, 5.0, &s);
        assert!(sent.iter().all(|v| *v == Some(0.0)));
    }

    #[test]
    fn a_trace_is_kept_and_summed_up() {
        let mut lab = lab("trace", true);
        let mut s = seen(Kind::Sim);
        let t = Instant::now();
        hold(&mut lab, Pedal::Accelerate, t, 1.0, &s);
        let up = t + Duration::from_secs(1);
        lab.input(Input::LetGo, up, &s, "t");
        // The brake rises 0.5 s after the let-go.
        s.brake = Some((1.0, 0.8));
        s.throttle = Some((0.1, f32::NAN));
        for k in 50..=400 {
            lab.step(up + Duration::from_millis(10 * k), &s, "t");
        }
        let trace = lab.view(up, &s).trace.expect("a trace");
        assert!((trace.held_s - 1.0).abs() < 0.06);
        assert!((trace.brake_travel.expect("travel") - 0.6).abs() < 1e-6);
        assert!(trace.brake_after_s.expect("rose") < 0.6);
        assert!(lab
            .take_record()
            .iter()
            .any(|l| l.contains("pedal Accelerate")));
    }

    #[test]
    fn the_room_is_recorded_baked_and_written() {
        let mut lab = lab("room", true);
        let s = seen(Kind::Sim);
        let t = Instant::now();
        lab.input(Input::Bake, t, &s, "t");
        assert!(lab.view(t, &s).room_said.expect("said").contains("record"));
        let wall: Vec<[f64; 3]> = (0..10).map(|k| [3.0, f64::from(k) * 0.2, 1.0]).collect();
        for (n, person) in [[1.0, 0.0, 1.0], [1.0, 1.0, 1.0]].into_iter().enumerate() {
            let start = t + Duration::from_secs(40 * n as u64);
            lab.input(Input::Record, start, &s, "t");
            let mut cloud = wall.clone();
            cloud.push(person);
            for _ in 0..20 {
                lab.cubes("base_link", &cloud);
            }
            lab.step(start + PASS_TIME, &s, "t");
        }
        assert_eq!(lab.view(t, &s).passes, 2);
        lab.input(Input::Bake, t, &s, "t");
        let (still, gone, _) = lab.view(t, &s).baked.expect("baked");
        assert_eq!((still, gone), (10, 2));
        let (res, frame, cells) = scene_cells(&lab.dir).expect("the file");
        assert!((res - scene_core::RESOLUTION).abs() < 1e-9);
        assert_eq!((frame.as_str(), cells.len()), ("base_link", 10));
        // The voxels/ layer beside it: the wall's 0.25 m voxels, the person let go.
        let said = lab.view(t, &s).room_said.expect("said");
        assert!(said.contains("still voxels of 0.25 m (2 let go)"), "{said}");
        let still = voxel_map_core::Still::load(&lab.dir.join(LAYER), Grid::default(), BAKE_LEVEL)
            .expect("the voxels");
        assert!(still.holds([3.0, 1.0, 1.0], 0) && !still.holds([1.0, 0.0, 1.0], 0));
        lab.input(Input::Again, t, &s, "t");
        assert_eq!(lab.view(t, &s).passes, 0);
    }

    #[test]
    fn steering_limp_goes_out_and_save_writes_the_marks() {
        let mut lab = lab("steer", true);
        let s = seen(Kind::Stands);
        let t = Instant::now();
        lab.input(Input::Cal(CalPress::Limp), t, &s, "t");
        assert_eq!(lab.step(t, &s, "t").1, Some(Request::Limp));
        lab.input(Input::Save, t, &s, "t");
        assert!(lab.view(t, &s).saved.expect("said").contains("NOT"));
        let mut at = s;
        for (m, counts) in [
            (Mark::Left, 3000),
            (Mark::Centre, 2000),
            (Mark::Right, 1000),
        ] {
            at.raw = Some(Raw {
                position: Some(counts),
                state: FirmwareState::Limp,
            });
            lab.input(Input::Cal(CalPress::Mark(m)), t, &at, "t");
        }
        lab.input(Input::Save, t, &at, "stamp");
        let saved = lab.view(t, &at).saved.expect("said");
        assert!(saved.starts_with("saved to"), "{saved}");
        assert!(lab.dir.join("steering-stamp.txt").exists());
    }

    #[test]
    fn the_cubes_from_above_are_one_a_cell_and_near_the_car() {
        let got = cubes_from_above(&[
            [1.01, 0.1, 0.5],
            [1.1, 0.2, 1.5],
            [-3.0, 2.0, 0.4],
            [40.0, 0.0, 0.5],
        ]);
        assert_eq!(got, vec![[-2.875, 2.125], [1.125, 0.125]]);
    }

    #[test]
    fn the_voxel_map_from_above_keeps_each_columns_top_nearest_first() {
        let got = voxel_map_from_above(&[
            // One 0.25 m column, two voxels high: the top one is kept.
            [1.125, 0.125, 0.125, 0.25, 1.0],
            [1.125, 0.125, 0.875, 0.25, 1.0],
            // A 2 m voxel far away, and a coarse one nearer.
            [41.0, -3.0, 1.0, 2.0, 4.0],
            [-9.25, 0.25, 0.25, 0.5, 2.0],
            // Not a voxel.
            [f64::NAN, 0.0, 0.0, 0.25, 1.0],
            [2.0, 2.0, 0.0, 0.0, 1.0],
        ]);
        assert_eq!(
            got,
            vec![
                [1.13, 0.13, 0.25, 1.0, 0.88],
                [-9.25, 0.25, 0.5, 2.0, 0.25],
                [41.0, -3.0, 2.0, 4.0, 1.0],
            ]
        );
    }

    #[test]
    fn the_voxel_map_from_above_sends_only_the_nearest() {
        let many: Vec<[f64; 5]> = (0..5000)
            .map(|i| [f64::from(i) * 0.25 + 0.125, 0.125, 0.125, 0.25, 1.0])
            .collect();
        let got = voxel_map_from_above(&many);
        assert_eq!(got.len(), VOXEL_MAP_MOST);
        assert!((got[0][0] - 0.13).abs() < 1e-6);
        assert!(got.last().expect("some")[0] < 1000.1);
    }

    #[test]
    fn the_monitor_puts_pills_in_the_cars_frame_and_says_what_is_ahead() {
        let m = Monitor {
            things: vec![
                MonitorThing {
                    id: 1,
                    kind: "person".into(),
                    x: 14.0,
                    y: 10.0,
                    vx: 0.0,
                    vy: 0.0,
                    length: 0.5,
                    width: 0.5,
                },
                MonitorThing {
                    id: 2,
                    kind: "car".into(),
                    x: 10.0,
                    y: 15.0,
                    vx: 0.0,
                    vy: 0.0,
                    length: 4.0,
                    width: 2.0,
                },
            ],
            // The car at (10, 10), facing +x.
            car: Some((10.0, 10.0, 0.0)),
            cubes: Vec::new(),
            voxel_map: Vec::new(),
            behaviour: None,
            ..Monitor::default()
        };
        let v = m.view();
        assert_eq!(v.pills.len(), 2);
        assert!((v.pills[0].a[0] - 4.0).abs() < 1e-9 && v.pills[0].a[1].abs() < 1e-9);
        assert!((v.pills[1].radius - 1.0).abs() < 1e-9, "as wide as the car");
        assert_eq!(v.doing, "would slow for the person, 4.0 m ahead");
        let held = Monitor {
            behaviour: Some(("WAIT".into(), "person".into())),
            ..m
        };
        assert_eq!(held.view().doing, "WAIT (person): the person, 4.0 m ahead");
    }

    #[test]
    fn off_it_does_nothing() {
        let mut lab = Lab::new(false, true, dir("off"), settings());
        let s = seen(Kind::Sim);
        let t = Instant::now();
        lab.input(Input::Pedal(Pedal::Accelerate), t, &s, "t");
        lab.input(Input::Cal(CalPress::Limp), t, &s, "t");
        assert_eq!(lab.step(t, &s, "t"), (None, None));
    }

    #[test]
    fn the_esp32_direct_url_comes_from_its_status_url() {
        assert_eq!(
            esp32_direct_url("ws://192.168.1.50/ws").as_deref(),
            Some("ws://192.168.1.50/direct")
        );
        assert_eq!(
            esp32_direct_url("ws://127.0.0.1:8766/ws").as_deref(),
            Some("ws://127.0.0.1:8766/direct")
        );
        assert_eq!(esp32_direct_url("ws://host/other"), None);
        assert_eq!(esp32_direct_url("http://host/ws"), None);
        assert_eq!(esp32_direct_url("ws:///ws"), None);
    }

    #[test]
    fn an_esp32_echo_is_recorded_plainly() {
        let line =
            r#"{"echo":7,"from":"orin","did":"throttle","at_ms":1234,"refused":"not_on_stands"}"#;
        assert_eq!(
            esp32_echo_record(line, "12:00:01").as_deref(),
            Some("12:00:01 esp32 #7 (board 1234 ms): orin sent throttle, refused: not_on_stands")
        );
        let ok = r#"{"echo":8,"from":"page 2","did":"left","at_ms":5,"refused":null}"#;
        assert_eq!(
            esp32_echo_record(ok, "t").as_deref(),
            Some("t esp32 #8 (board 5 ms): page 2 sent left")
        );
        // Who is connected, junk and a page's own text are not echoes.
        assert_eq!(esp32_echo_record(r#"{"pages":2,"last":null}"#, "t"), None);
        assert_eq!(esp32_echo_record("not json", "t"), None);
        let sly = r#"{"echo":1,"from":"a\nb<script>","did":"go","at_ms":0}"#;
        assert_eq!(
            esp32_echo_record(sly, "t").as_deref(),
            Some("t esp32 #1 (board 0 ms): abscript sent go")
        );
    }
}

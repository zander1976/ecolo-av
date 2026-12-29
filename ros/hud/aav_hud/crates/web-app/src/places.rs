//! The Places tab's **Hall**, **Lot** and **Campus** pages
//! (`docs/designs/2026-12-13_places-tab.md`), beside the Lab (`lab.rs`). No ROS here: the
//! feed thread hands in what ROS said ([`Seen`]) and sends what [`Places::step`] returns.
//!
//! | Page | Buttons | What runs |
//! |---|---|---|
//! | Hall 1 | LEARN (start, stop) ×2+ | `tools/record.sh --mapping`: one pass of the hall, everything raw, while a person drives (RC or joystick) |
//! | Hall 2 | BAKE | `tools/map_area.py` (KISS-SLAM, the slam environment) on the passes: NDT's map and the 2D map in `<scene>/ndt/`; then the 2D map's walls baked by scene-core into `<scene>/scene.yaml` (the Lab's bake, the same file) |
//! | Hall 3 | AMCL FROM NDT | NDT's pose to AMCL as its start (`/localization/amcl/initial_pose`) |
//! | Hall 4 | STRAIGHT (held) | [`STRAIGHT_SPEED`] on the buttons slot |
//! | Hall 5 | SPEED UP, HOLD, SLOW DOWN (held) | [`profile`] on the buttons slot; asked against measured, PASS or FAIL |
//! | Lot | RUN (Virtual) | `tools/course_run.py <course>`: its own virtual car, the course's cones and people |
//! | Lot | RECORD (Real) | `tools/record.sh <lot>-<course>`: the drive, to score later |
//! | Campus | RECORD THE DRIVE | `tools/record.sh --mapping --name campus` |
//!
//! One tool at a time, in its own process group, stopped by that group (as the Tests tab's
//! ladder runs, `ladder.rs`); never by name.
//!
//! **The hall's speed** (Ben, 13 Dec): there is no wheel speed yet (TODO 49b), so the speed
//! is NDT's pose change on the baked hall over [`WINDOW`], with AMCL's beside it as a check,
//! and the EKF's (the IMU's) shown too.
//!
//! **The held moves** are the design's step 4 and 5, the one exception to the buttons
//! slot's "never the real car on the ground" (`docs/interfaces.yaml`), and only here:
//!
//! | Rule | Here |
//! |---|---|
//! | where | SIM and BENCH; REAL only with `--hall` (`car.launch.py hall:=true`: the car on the ground in the hall, spotters out); never STANDS, REPLAY or unknown |
//! | held | the browser's heartbeat every 50 ms; none for [`HOLD`]: let go, then [`ZEROS`] of zeros |
//! | the fit | NDT TRACKING with a good fit (its own `min_score_per_point`), fresh ([`FRESH`]); a poor fit mid-run stops it (zeros, as a let-go) |
//! | the check | AMCL has a pose within [`AGREE`] of NDT's (NDT's at AMCL's stamp); mid-run, once [`AMCL_AFTER`] m gone, heard within [`AMCL_QUIET`]; disagreeing or quiet for [`DISAGREE_FOR`]: stop |
//! | how fast | [`STRAIGHT_SPEED`], or the profile's top [`PROFILE_TOP`]; NDT's speed over the most asked so far by [`OVER`] for [`TAKEOVER`]: stop |
//! | how far | [`FENCE`] m from where the press began (NDT): stop |
//! | one driver | the Drive tab's GO or the Lab's pedals: refused; twist_mux passing someone else's for [`TAKEOVER`]: stop |
//! | E-STOP | the page's own (`/safety/estop` true, five times); an e-stop: stop |
//! | behind it | twist_mux, ego, the stop zone (raw voxels), the output gate and the spine, as always |

use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    process::Command as Process,
    time::{Duration, Instant},
};

use ladder_core::process::{Running, Signal};
use panel_core::{buttons::Command, rules::Kind};
use scene_core::{bake, Recorder};
use serde::Serialize;

/// m/s: STRAIGHT, very slow (the design's 0.3 m/s).
pub const STRAIGHT_SPEED: f64 = 0.3;
/// m/s: the top of SPEED UP, HOLD, SLOW DOWN.
pub const PROFILE_TOP: f64 = 0.5;
/// m/s²: the profile's speeding up and slowing down.
pub const PROFILE_RATE: f64 = 0.2;
/// s: the profile's hold at the top.
pub const PROFILE_HOLD: f64 = 5.0;
/// m/s: the profile passes when NDT's speed is within this of the asked, on average, over
/// its hold's last [`JUDGED`] s (the car takes a second or two to reach the top).
pub const PROFILE_PASS: f64 = 0.1;
/// s: the end of the hold that is judged.
pub const JUDGED: f64 = 2.0;
/// m from where the press began: no held move goes further.
pub const FENCE: f64 = 8.0;
/// m/s over the asked speed, NDT's, for [`TAKEOVER`]: a runaway, stop.
pub const OVER: f64 = 0.25;
/// m between NDT and AMCL: more, and they disagree.
pub const AGREE: f64 = 0.5;
/// Mid-run, NDT and AMCL apart (or AMCL quiet) this long: stop.
pub const DISAGREE_FOR: Duration = Duration::from_secs(1);
/// While moving, AMCL heard at least this lately (it publishes as the car moves)...
pub const AMCL_QUIET: Duration = Duration::from_secs(3);
/// ... once the car has gone this far from the press (AMCL's `update_min_d` is 0.25 m).
pub const AMCL_AFTER: f64 = 0.6;
/// NDT's status heard at least this lately (it says after every cloud).
pub const FRESH: Duration = Duration::from_millis(500);
/// The window a speed is measured over.
pub const WINDOW: f64 = 1.0;
/// The heartbeat gone this long: let go (the Drive tab's).
pub const HOLD: Duration = Duration::from_millis(200);
/// Zeros after a let-go.
pub const ZEROS: Duration = Duration::from_millis(500);
/// Someone else's command, or a runaway, this long: stop.
pub const TAKEOVER: Duration = Duration::from_millis(300);
/// A job's lines kept for the page.
const LINES: usize = 60;
/// How often a trace takes a sample.
const SAMPLE: Duration = Duration::from_millis(100);

/// A place's pose, map frame: m, m, rad, and the stamp (s) it is for.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub stamp: f64,
}

/// What ROS says about the hall, from the page's second node (`lab_ros.rs`).
#[derive(Debug, Clone, Default)]
pub struct News {
    /// NDT's status: TRACKING with a good fit (level OK), its message, the score per
    /// point, its pose; when heard.
    pub ndt: Option<(Ndt, Instant)>,
    /// AMCL's pose, when heard.
    pub amcl: Option<(Pose, Instant)>,
    /// The EKF's (IMU's) forward speed, m/s, when heard.
    pub odom_speed: Option<(f64, Instant)>,
}

/// NDT's status, as `/localization/ndt/status` says it.
#[derive(Debug, Clone, PartialEq)]
pub struct Ndt {
    /// Level OK and TRACKING: a good fit, by NDT's own `min_score_per_point`.
    pub good: bool,
    /// TRACKING, WAITING or LOST, and why.
    pub message: String,
    pub score_per_point: Option<f64>,
    pub pose: Option<Pose>,
}

/// What the feed knows this moment, for the held moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    pub kind: Kind,
    pub estop: bool,
    /// What twist_mux passes on now, if heard lately.
    pub mux: Option<Command>,
    /// The Drive tab's GO is sending.
    pub drive_sending: bool,
    /// The Lab's pedals are sending.
    pub lab_sending: bool,
}

/// m/s: AMCL's speed, over this many s (it speaks every 0.25 m: rarely at 0.3 m/s).
pub const AMCL_WINDOW: f64 = 2.5;
/// The simulator's own AMCL start from NDT: at most this often while AMCL is silent.
pub const AUTO_AMCL_EVERY: Duration = Duration::from_secs(5);

/// A speed from poses: their change over a window of stamps ([`WINDOW`] s by default).
#[derive(Debug, Clone)]
pub struct PoseSpeed {
    poses: VecDeque<Pose>,
    window: f64,
}

impl Default for PoseSpeed {
    fn default() -> Self {
        Self::over(WINDOW)
    }
}

impl PoseSpeed {
    /// Measured over `window` s.
    #[must_use]
    pub fn over(window: f64) -> Self {
        Self {
            poses: VecDeque::new(),
            window,
        }
    }

    /// The pose nearest `stamp`, within 0.2 s.
    #[must_use]
    pub fn at(&self, stamp: f64) -> Option<Pose> {
        self.poses
            .iter()
            .min_by(|a, b| (a.stamp - stamp).abs().total_cmp(&(b.stamp - stamp).abs()))
            .filter(|p| (p.stamp - stamp).abs() <= 0.2)
            .copied()
    }

    /// One more pose; an older or equal stamp than the last is ignored.
    pub fn push(&mut self, p: Pose) {
        if self.poses.back().is_some_and(|b| p.stamp <= b.stamp) {
            return;
        }
        self.poses.push_back(p);
        while self
            .poses
            .front()
            .is_some_and(|f| p.stamp - f.stamp > 2.0 * self.window)
        {
            self.poses.pop_front();
        }
    }

    /// m/s over the last window of poses (at least half of it); `None`: too few.
    #[must_use]
    pub fn speed(&self) -> Option<f64> {
        let last = self.poses.back()?;
        let first = self
            .poses
            .iter()
            .find(|p| last.stamp - p.stamp <= self.window)?;
        let dt = last.stamp - first.stamp;
        (dt >= self.window / 2.0).then(|| (last.x - first.x).hypot(last.y - first.y) / dt)
    }

    /// Forget every pose (a jump: a new start).
    pub fn clear(&mut self) {
        self.poses.clear();
    }
}

/// The held moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Move {
    /// [`STRAIGHT_SPEED`] while held.
    Straight,
    /// [`profile`] while held.
    Profile,
}

/// The profile's speed `t` s from the press: up at [`PROFILE_RATE`] to [`PROFILE_TOP`], held
/// [`PROFILE_HOLD`] s, down to 0, then 0.
#[must_use]
pub fn profile(t: f64) -> f64 {
    let up = PROFILE_TOP / PROFILE_RATE;
    if t < 0.0 {
        0.0
    } else if t < up {
        PROFILE_RATE * t
    } else if t < up + PROFILE_HOLD {
        PROFILE_TOP
    } else {
        (PROFILE_TOP - PROFILE_RATE * (t - up - PROFILE_HOLD)).max(0.0)
    }
}

/// Whether the profile's `t` is in its hold.
fn holding(t: f64) -> bool {
    let up = PROFILE_TOP / PROFILE_RATE;
    t >= up + PROFILE_HOLD - JUDGED && t < up + PROFILE_HOLD
}

/// The speed asked for `m`, `t` s from its press.
#[must_use]
pub fn asked(m: Move, t: f64) -> f64 {
    match m {
        Move::Straight => STRAIGHT_SPEED,
        Move::Profile => profile(t),
    }
}

/// One sample of a held move: s from the press, asked, and the three speeds (NaN unknown).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Sample {
    pub t: f64,
    pub asked: f64,
    pub ndt: f64,
    pub amcl: f64,
    pub odom: f64,
}

/// A held move's trace, and its verdict.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Trace {
    pub held: Move,
    pub samples: Vec<Sample>,
    /// m/s: NDT's mean |measured − asked| in the profile's hold, or STRAIGHT's after 2 s.
    pub error: Option<f64>,
    /// m/s: NDT's and AMCL's speeds apart, mean, where both are known.
    pub ndt_amcl: Option<f64>,
    /// PASS or FAIL (the profile), or what STRAIGHT showed.
    pub verdict: String,
}

fn mean(v: impl Iterator<Item = f64>) -> Option<f64> {
    let (sum, n) = v.fold((0.0, 0u32), |(s, n), x| (s + x, n + 1));
    (n > 0).then(|| sum / f64::from(n))
}

impl Trace {
    fn summarise(&mut self) {
        let judged = |s: &&Sample| match self.held {
            Move::Profile => holding(s.t),
            Move::Straight => s.t >= 2.0 && s.asked > 0.0,
        };
        self.error = mean(
            self.samples
                .iter()
                .filter(judged)
                .filter(|s| s.ndt.is_finite())
                .map(|s| (s.ndt - s.asked).abs()),
        );
        self.ndt_amcl = mean(
            self.samples
                .iter()
                .filter(|s| s.ndt.is_finite() && s.amcl.is_finite())
                .map(|s| (s.ndt - s.amcl).abs()),
        );
        self.verdict = match (self.held, self.error) {
            (_, None) => "no verdict: too short, or NDT's speed unknown".into(),
            (Move::Profile, Some(e)) if e <= PROFILE_PASS => {
                format!("PASS: NDT's speed {e:.2} m/s from the asked in the hold")
            }
            (Move::Profile, Some(e)) => format!(
                "FAIL: NDT's speed {e:.2} m/s from the asked in the hold (at most {PROFILE_PASS})"
            ),
            (Move::Straight, Some(e)) => {
                format!("NDT's speed {e:.2} m/s from {STRAIGHT_SPEED} after 2 s")
            }
        };
    }
}

/// The tools the page may start.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Job {
    /// One pass of the hall (its number).
    Learn(usize),
    /// The hall's bake.
    Bake,
    /// A course in its own virtual car (its name, the follower).
    LotRun(String, String),
    /// The real car's drive of a course, recorded (the course's name).
    LotRecord(String),
    /// A mapping drive of the campus.
    CampusRecord,
    /// One campus area baked into a new tiles folder (the map joiner, step 7): `map-area`
    /// on its drives, then `tile-join`; on a laptop's page only (DQ8).
    CampusBake(String),
    /// RUN ALL on a virtual car with hidden numbers (step 5b): `tools/run_all.py`, in a
    /// 60 x 36 m lot.
    RunAll,
    /// The same in a course's area (the Test track's Virtual side; its name): the tests
    /// planned to fit, shortened or skipped, the car driving itself between them.
    LotRunAll(String),
}

impl Job {
    /// The page whose tool it is.
    #[must_use]
    pub fn page(&self) -> &'static str {
        match self {
            Self::Learn(_) | Self::Bake | Self::RunAll => "hall",
            Self::LotRun(..) | Self::LotRecord(_) | Self::LotRunAll(_) => "lot",
            Self::CampusRecord | Self::CampusBake(_) => "campus",
        }
    }

    /// In words, for the page.
    #[must_use]
    pub fn label(&self) -> String {
        match self {
            Self::Learn(n) => format!("hall pass {n}"),
            Self::Bake => "the hall's bake".into(),
            Self::LotRun(c, f) => format!("{c} in Ravensim ({f})"),
            Self::LotRecord(c) => format!("{c}, recorded"),
            Self::CampusRecord => "the campus drive, recorded".into(),
            Self::CampusBake(area) => format!("{area} baked into the campus tiles"),
            Self::RunAll => "RUN ALL on a virtual car with hidden numbers".into(),
            Self::LotRunAll(c) => format!("RUN ALL in {c}'s area, a virtual car"),
        }
    }

    /// Its folder name in `bags/` when it records one (`*_<name>`).
    #[must_use]
    pub fn bag_name(&self, scene: &str) -> Option<String> {
        match self {
            Self::Learn(n) => Some(format!("{scene}-pass-{n}")),
            Self::LotRecord(c) => Some(format!("lot-{c}")),
            Self::CampusRecord => Some("campus".into()),
            Self::Bake
            | Self::LotRun(..)
            | Self::CampusBake(_)
            | Self::RunAll
            | Self::LotRunAll(_) => None,
        }
    }
}

/// The command for `job`: the program and its words, run from the repository's root.
/// `scene`: the hall's folder; `passes`: its recorded passes.
#[must_use]
pub fn command_for(job: &Job, scene: &Path, passes: &[String]) -> (String, Vec<String>) {
    let name = scene_name(scene);
    let words = |w: &[&str]| w.iter().map(|s| (*s).to_owned()).collect::<Vec<_>>();
    match job {
        Job::Learn(n) => {
            let mut w = words(&["--mapping", "--yes", "--no-ssh", "--name"]);
            w.push(format!("{name}-pass-{n}"));
            w.push("--note".into());
            w.push(format!("{name}: pass {n}, from the web page's Hall"));
            ("tools/record.sh".into(), w)
        }
        Job::Bake => {
            let mut w = words(&["run", "-e", "slam", "python3", "tools/map_area.py"]);
            w.push(name);
            w.extend(passes.iter().cloned());
            w.push("--out".into());
            w.push(scene.join("ndt").display().to_string());
            w.push("--no-gps".into());
            ("pixi".into(), w)
        }
        Job::LotRun(course, follower) => {
            let mut w = words(&["--local", "python3", "tools/course_run.py"]);
            w.push(course.clone());
            w.push("--follower".into());
            w.push(follower.clone());
            ("tools/ros.sh".into(), w)
        }
        Job::LotRecord(course) => ("tools/record.sh".into(), vec![format!("lot-{course}")]),
        Job::CampusBake(area) => {
            let mut w = words(&[
                "run",
                "-e",
                "slam",
                "python3",
                "tools/campus_areas.py",
                "--bake",
            ]);
            w.push(area.clone());
            ("pixi".into(), w)
        }
        Job::RunAll => (
            "tools/ros.sh".into(),
            words(&["--local", "python3", "tools/run_all.py"]),
        ),
        Job::LotRunAll(course) => {
            let mut w = words(&["--local", "python3", "tools/run_all.py", "--course"]);
            w.push(course.clone());
            ("tools/ros.sh".into(), w)
        }
        Job::CampusRecord => (
            "tools/record.sh".into(),
            words(&[
                "--mapping",
                "--yes",
                "--no-ssh",
                "--name",
                "campus",
                "--note",
                "the campus, from the web page",
            ]),
        ),
    }
}

/// The scene's name: its folder's.
fn scene_name(scene: &Path) -> String {
    scene
        .file_name()
        .map_or_else(|| "hall".into(), |n| n.to_string_lossy().into_owned())
}

/// A name the page may pass on to a tool: letters, digits, `-` and `_` only.
#[must_use]
pub fn plain(name: &str) -> Option<&str> {
    (!name.is_empty()
        && name.len() <= 64
        && name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_'))
    .then_some(name)
}

/// An area's id the page may pass on (`lot:P4`, `road:University Drive:2`), from the
/// query's percent-encoded value: letters, digits, spaces and `:-_.'` only.
#[must_use]
pub fn area_id(encoded: &str) -> Option<String> {
    let bytes = encoded.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'%' => {
                let hex = std::str::from_utf8(bytes.get(i + 1..i + 3)?).ok()?;
                out.push(u8::from_str_radix(hex, 16).ok()?);
                i += 3;
            }
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    let id = String::from_utf8(out).ok()?;
    (!id.is_empty()
        && id.len() <= 120
        && id
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || " :-_.'".contains(c)))
    .then_some(id)
}

/// One thing the page asks for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Input {
    /// A held move's heartbeat.
    Hold(Move),
    /// Let go.
    LetGo,
    /// Start a tool.
    Start(Job),
    /// Stop the tool that runs.
    Stop,
    /// NDT's pose to AMCL.
    AmclFromNdt,
    /// The hall's passes forgotten.
    Again,
    /// E-STOP.
    Estop,
    /// The record strip's REC, on a place's step.
    Rec(crate::record::Place, crate::record::Step),
    /// The record strip's MARK, with its words.
    Mark(String),
    /// The record strip's STOP.
    RecStop,
    /// ① Map: START PASS at a place.
    MapStart(crate::record::Place),
    /// ① Map: END PASS.
    MapEnd,
    /// ① Map: every pass forgotten.
    MapAgain,
    /// ⑤ Process: what a recording's data allows.
    ProcJobs(String),
    /// ⑤ Process: run a job on a recording.
    ProcRun(String, crate::process::FitJob),
    /// ⑤ Process: stop the job.
    ProcStop,
    /// The Lab: IMU STANDING STILL for this many minutes, then car-fit allan.
    ImuStill(u32),
    /// The Lab: STOP the IMU's (or the steering's) run.
    LabRunStop,
}

/// A MARK's words from the query: percent-decoded, printable, at most
/// [`crate::record::MARK_LEN`] characters.
pub fn mark_words(encoded: &str) -> String {
    let bytes = encoded.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'%' => {
                let byte = bytes
                    .get(i + 1..i + 3)
                    .and_then(|h| std::str::from_utf8(h).ok())
                    .and_then(|h| u8::from_str_radix(h, 16).ok());
                out.push(byte.unwrap_or(b' '));
                i += 3;
            }
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out)
        .chars()
        .filter(|c| !c.is_control())
        .take(crate::record::MARK_LEN)
        .collect()
}

impl Input {
    /// From the query `do=<name>[&course=..][&follower=..]`; `None`: not one of ours.
    #[must_use]
    pub fn from_query(query: &str) -> Option<Self> {
        let value = |key: &str| {
            query
                .split('&')
                .find_map(|pair| pair.strip_prefix(key)?.strip_prefix('='))
        };
        let course = || value("course").and_then(plain).map(str::to_owned);
        Some(match value("do")? {
            "straight" => Self::Hold(Move::Straight),
            "profile" => Self::Hold(Move::Profile),
            "let_go" => Self::LetGo,
            "learn" => Self::Start(Job::Learn(0)),
            "bake" => Self::Start(Job::Bake),
            "lot_run" => Self::Start(Job::LotRun(
                course()?,
                value("follower")
                    .and_then(plain)
                    .unwrap_or("mpc")
                    .to_owned(),
            )),
            "lot_record" => Self::Start(Job::LotRecord(course()?)),
            "campus_record" => Self::Start(Job::CampusRecord),
            "run_all" => Self::Start(Job::RunAll),
            "lot_run_all" => Self::Start(Job::LotRunAll(course()?)),
            "campus_bake" => Self::Start(Job::CampusBake(area_id(value("area")?)?)),
            "stop" => Self::Stop,
            "amcl_from_ndt" => Self::AmclFromNdt,
            "again" => Self::Again,
            "estop" => Self::Estop,
            "rec" => Self::Rec(
                crate::record::Place::parse(value("place")?)?,
                crate::record::Step::parse(value("step")?)?,
            ),
            "mark" => Self::Mark(value("text").map(mark_words).unwrap_or_default()),
            "rec_stop" => Self::RecStop,
            "map_start" => Self::MapStart(crate::record::Place::parse(value("place")?)?),
            "map_end" => Self::MapEnd,
            "map_again" => Self::MapAgain,
            "proc_jobs" => Self::ProcJobs(value("bag").and_then(plain)?.to_owned()),
            "proc_run" => Self::ProcRun(
                value("bag").and_then(plain)?.to_owned(),
                crate::process::FitJob::parse(value("job")?)?,
            ),
            "proc_stop" => Self::ProcStop,
            "imu_still" => Self::ImuStill(
                value("minutes")
                    .and_then(|m| m.parse().ok())
                    .unwrap_or(crate::lab_runs::IMU_MINUTES),
            ),
            "lab_run_stop" => Self::LabRunStop,
            _ => return None,
        })
    }
}

/// Whether a held move may start here, or why not.
///
/// # Errors
/// Why not, in words for the page.
pub fn moves_allowed(kind: Kind, hall: bool, estop: bool) -> Result<(), String> {
    if estop {
        return Err("the e-stop is on".into());
    }
    match kind {
        Kind::Sim | Kind::Bench => Ok(()),
        Kind::Real if hall => Ok(()),
        Kind::Real => Err(
            "the real car: the hall's moves need car.launch.py hall:=true (the \
                           car in the hall, on the ground, spotters at each end)"
                .into(),
        ),
        Kind::Stands => Err("on stands: the wheels are in the air (the Lab page)".into()),
        Kind::Replay => Err("a replay: nothing to drive".into()),
        Kind::Unknown => Err("nothing has said where the data comes from (/system/source)".into()),
    }
}

/// NDT good and fresh, AMCL beside it and agreeing: the localization's go, or why not.
/// `moving`: since when a held move has run [`AMCL_AFTER`] m; AMCL (which speaks as the car
/// moves) must then have been heard within [`AMCL_QUIET`] of now, or of that moment.
///
/// # Errors
/// Why not, in words for the page.
pub fn located(
    news: &News,
    now: Instant,
    moving: Option<Instant>,
    ndt_then: &PoseSpeed,
) -> Result<(Pose, Pose), String> {
    let n = ndt_go(news, now)?;
    amcl_go(news, now, moving, ndt_then, n).map(|a| (n, a))
}

/// NDT's half of [`located`]: a good fit, fresh. A poor fit stops a run at once.
///
/// # Errors
/// Why not.
pub fn ndt_go(news: &News, now: Instant) -> Result<Pose, String> {
    let Some((ndt, at)) = &news.ndt else {
        return Err("no NDT (/localization/ndt/status): ndt:=true ndt_map:=<the hall's>".into());
    };
    if now.duration_since(*at) > FRESH {
        return Err("NDT is quiet: no status in 0.5 s".into());
    }
    if !ndt.good {
        return Err(format!("NDT's fit is poor: {}", ndt.message));
    }
    ndt.pose.ok_or_else(|| "NDT gives no pose".into())
}

/// AMCL's half of [`located`]: a pose agreeing with NDT's `n`. Mid-run, a disagreement must
/// last [`DISAGREE_FOR`] to stop it (AMCL settles in jumps after its start).
///
/// # Errors
/// Why not.
pub fn amcl_go(
    news: &News,
    now: Instant,
    moving: Option<Instant>,
    ndt_then: &PoseSpeed,
    n: Pose,
) -> Result<Pose, String> {
    let Some((a, heard)) = news.amcl else {
        return Err(
            "no AMCL pose (amcl:=true): press AMCL FROM NDT, then nudge the car 0.3 m".into(),
        );
    };
    if moving.is_some_and(|since| now.duration_since(heard.max(since)) > AMCL_QUIET) {
        return Err("AMCL is quiet while moving".into());
    }
    // AMCL's pose against NDT's at AMCL's own stamp (it speaks every 0.25 m, so its last
    // pose may be well behind the car); NDT's newest when none is kept that near.
    let m = ndt_then.at(a.stamp).unwrap_or(n);
    let apart = (m.x - a.x).hypot(m.y - a.y);
    if apart > AGREE {
        return Err(format!(
            "NDT and AMCL disagree by {apart:.2} m (at most {AGREE}): wait, or AMCL FROM NDT"
        ));
    }
    Ok(a)
}

/// A held move in progress.
#[derive(Debug, Clone, Copy)]
struct Held {
    m: Move,
    since: Instant,
    beat: Instant,
    /// NDT's place at the press.
    from: (f64, f64),
    /// Someone else's command, or a runaway, since.
    theirs_since: Option<Instant>,
    over_since: Option<Instant>,
    /// When the car had gone [`AMCL_AFTER`] m: AMCL must speak from then on.
    amcl_from: Option<Instant>,
    /// AMCL not agreeing, since.
    apart_since: Option<Instant>,
    /// m/s: the most asked so far.
    peak: f64,
}

/// A tool running.
#[derive(Debug)]
struct Tool {
    job: Job,
    run: Running,
    began: Instant,
    stopping: bool,
}

/// What the page shows of the tool that runs, or ran last.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct JobView {
    pub label: String,
    /// The page it belongs to: `hall`, `lot` or `campus` (each page shows only its own).
    pub page: &'static str,
    pub running: bool,
    pub seconds: f64,
    /// Its exit: 0 is done; `None` while running or ended by a signal.
    pub code: Option<i32>,
    pub lines: Vec<String>,
}

/// What the page shows of the Hall, the Lot and the Campus.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct PlacesView {
    pub enabled: bool,
    /// `--hall`: the real car may move in the hall.
    pub hall: bool,
    /// The hall's scene folder.
    pub scene: String,
    /// NDT: its message, score per point, pose; whether the fit is good.
    pub ndt_message: Option<String>,
    pub ndt_score: Option<f64>,
    pub ndt_good: bool,
    pub ndt_pose: Option<Pose>,
    pub amcl_pose: Option<Pose>,
    /// m between them.
    pub apart: Option<f64>,
    /// m/s.
    pub ndt_speed: Option<f64>,
    pub amcl_speed: Option<f64>,
    pub odom_speed: Option<f64>,
    /// May a held move start, and why not.
    pub may_move: bool,
    pub why_not: String,
    pub held: Option<Move>,
    /// m/s sent now.
    pub sending: Option<f64>,
    pub stopped: Option<String>,
    pub needs_release: bool,
    pub trace: Option<Trace>,
    /// The hall's passes (their bag folders).
    pub passes: Vec<String>,
    /// The scene baked: its still cells, when.
    pub baked: Option<String>,
    pub job: Option<JobView>,
    pub said: Option<String>,
    /// The record strip (④ Record), on every place's every step.
    pub strip: crate::record::StripView,
    /// ① Map, live: the passes, static against moved, the gaps.
    pub map: crate::map_live::MapView,
    /// ② Watch: the graphs' lines and the Body panel (the feed puts them in).
    pub watch: Option<crate::watch::WatchView>,
    /// ⑤ Process: the recordings, their jobs, the parked rule, the job running.
    pub process: crate::process::ProcessView,
    /// The Lab's IMU standing still and steering steps, and their verdicts.
    pub lab_runs: crate::lab_runs::RunsView,
    /// The real car's page (the Orin's; on the ground or its stands): no BAKE there, it
    /// says "bake on a laptop".
    pub real_car: bool,
}

/// The Hall, Lot and Campus pages.
#[derive(Debug)]
pub struct Places {
    enabled: bool,
    hall: bool,
    repo: PathBuf,
    scene: PathBuf,
    ndt_speed: PoseSpeed,
    amcl_speed: PoseSpeed,
    last_ndt: Option<f64>,
    last_amcl: Option<f64>,
    held: Option<Held>,
    zeros_until: Option<Instant>,
    needs_release: bool,
    stopped: Option<String>,
    trace: Option<(Trace, Instant, Instant)>,
    last_trace: Option<Trace>,
    running: Option<Tool>,
    /// The hall's scene being baked, on its own thread.
    baking: crate::behind::Behind<Result<String, String>>,
    lines: VecDeque<String>,
    last_job: Option<JobView>,
    passes: Vec<String>,
    baked: Option<String>,
    said: Option<String>,
    estops: u32,
    amcl_start: Option<Pose>,
    /// When AMCL was last started from NDT by itself (the simulator only).
    auto_amcl: Option<Instant>,
    record: VecDeque<String>,
    strip: crate::record::Strip,
    live: crate::map_live::Live,
    process: crate::process::Processing,
    /// The Lab's IMU standing still and steering steps: recorded, then fitted.
    runs: crate::lab_runs::LabRuns,
    /// When ① Map's summary was last made again.
    live_at: Option<Instant>,
}

impl Places {
    /// The pages: on with `enabled` (`--places REPO`), the hall's scene in `scene`; `hall`:
    /// the real car may move in the hall (`--hall`).
    #[must_use]
    pub fn new(enabled: bool, hall: bool, repo: PathBuf, scene: PathBuf) -> Self {
        let passes = std::fs::read_to_string(scene.join("passes.txt"))
            .map(|t| {
                t.lines()
                    .map(str::to_owned)
                    .filter(|l| !l.is_empty())
                    .collect()
            })
            .unwrap_or_default();
        // A hall baked before this start: say so, so BAKE is not pressed again for nothing.
        let baked = scene
            .join("scene.yaml")
            .exists()
            .then(|| format!("{} (baked before)", scene.join("scene.yaml").display()));
        Self {
            enabled,
            hall,
            strip: crate::record::Strip::new(enabled, repo.clone()),
            live: crate::map_live::Live::default(),
            process: crate::process::Processing::new(repo.clone()),
            runs: crate::lab_runs::LabRuns::default(),
            live_at: None,
            repo,
            scene,
            ndt_speed: PoseSpeed::default(),
            amcl_speed: PoseSpeed::over(AMCL_WINDOW),
            last_ndt: None,
            last_amcl: None,
            held: None,
            zeros_until: None,
            needs_release: false,
            stopped: None,
            trace: None,
            last_trace: None,
            running: None,
            baking: crate::behind::Behind::default(),
            lines: VecDeque::new(),
            last_job: None,
            passes,
            baked,
            said: None,
            estops: 0,
            amcl_start: None,
            auto_amcl: None,
            record: VecDeque::new(),
        }
    }

    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// A held move is sending: the Lab's pedals stand aside.
    #[must_use]
    pub fn holding(&self) -> bool {
        self.held.is_some()
    }

    /// E-STOP was pressed since the last call.
    pub fn take_estop(&mut self) -> bool {
        std::mem::take(&mut self.estops) > 0
    }

    /// AMCL FROM NDT was pressed: the pose to send.
    pub fn take_amcl_start(&mut self) -> Option<Pose> {
        self.amcl_start.take()
    }

    /// The record's new lines.
    pub fn take_record(&mut self) -> Vec<String> {
        self.record.drain(..).collect()
    }

    /// The speeds, from the news's poses (call each loop).
    /// AMCL's speed while it speaks; `None` once it has been quiet [`AMCL_WINDOW`] (it
    /// says nothing while the car stands).
    fn amcl_speed_now(&self, news: &News, now: Instant) -> Option<f64> {
        news.amcl
            .filter(|(_, heard)| now.duration_since(*heard).as_secs_f64() <= AMCL_WINDOW)
            .and(self.amcl_speed.speed())
    }

    fn hear(&mut self, news: &News) {
        if let Some(p) = news.ndt.as_ref().and_then(|(n, _)| n.pose) {
            if self.last_ndt != Some(p.stamp) {
                self.last_ndt = Some(p.stamp);
                self.ndt_speed.push(p);
            }
        }
        if let Some((p, _)) = news.amcl {
            if self.last_amcl != Some(p.stamp) {
                self.last_amcl = Some(p.stamp);
                self.amcl_speed.push(p);
            }
        }
    }

    /// One input from the page.
    pub fn input(&mut self, input: Input, now: Instant, seen: &Seen, news: &News, stamp: &str) {
        if !self.enabled {
            return;
        }
        match input {
            Input::Hold(m) => self.beat(m, now, seen, news),
            Input::LetGo => self.let_go(now),
            Input::Start(job) => self.start(job, now, seen, stamp),
            Input::Stop => self.stop_job(),
            Input::AmclFromNdt => match located_ndt(news, now) {
                Ok(p) => {
                    self.amcl_start = Some(p);
                    self.amcl_speed.clear();
                    self.said = Some(format!(
                        "AMCL starts at NDT's pose ({:.2}, {:.2}): nudge the car 0.3 m so it \
                         answers",
                        p.x, p.y
                    ));
                    self.note(format!("{stamp} AMCL from NDT at {:.2}, {:.2}", p.x, p.y));
                }
                Err(why) => self.said = Some(why),
            },
            Input::Again => {
                self.passes.clear();
                let _ = std::fs::remove_file(self.scene.join("passes.txt"));
                self.said = Some("the hall's passes forgotten: LEARN again".into());
                self.note(format!("{stamp} hall: start again"));
            }
            Input::Estop => {
                self.estops += 1;
                self.stop_move("E-STOP pressed", now);
                self.note(format!("{stamp} E-STOP pressed on the Places page"));
            }
            Input::Rec(place, step) => self.strip.rec(place, step, now, stamp),
            Input::Mark(text) => self.strip.mark(&text, now, stamp),
            Input::RecStop => self.strip.stop(stamp),
            Input::MapStart(place) => self.live.start_pass(place, now),
            Input::MapEnd => self.live.end_pass(),
            Input::MapAgain => self.live.clear(),
            Input::ProcJobs(bag) => self.process.ask_jobs(&bag),
            Input::ProcRun(bag, job) => self.process.run(&bag, job, now, stamp),
            Input::ProcStop => self.process.stop("STOP pressed"),
            Input::ImuStill(minutes) => self.runs.start_imu(minutes, &mut self.strip, now, stamp),
            Input::LabRunStop => self.runs.stop(&mut self.strip, &mut self.process, stamp),
        }
    }

    /// The Lab's STEERING STEPS were pressed: their recording starts.
    pub fn steer_started(&mut self, now: Instant, stamp: &str) {
        if self.enabled {
            self.runs.steer_started(&mut self.strip, now, stamp);
        }
    }

    /// The Lab's steering steps ended: their recording stops, then car-fit lag.
    pub fn steer_ended(&mut self, stamp: &str) {
        if self.enabled {
            self.runs.steer_ended(&mut self.strip, stamp);
        }
    }

    /// For the Lab's checklist: the IMU's verdict and the steering's.
    #[must_use]
    pub fn lab_evidence(&self) -> (Option<String>, Option<String>) {
        self.runs.evidence()
    }

    /// The record strip's pre-roll (`--preroll`): its two recorders start.
    pub fn start_preroll(&mut self, now: Instant, stamp: &str) {
        self.strip.start_preroll(now, stamp);
    }

    /// One cloud of cubes (`base_link`) and the car's pose in odom, for ① Map.
    pub fn cloud(&mut self, points: &[[f64; 3]], pose: Option<(f64, f64, f64)>) {
        if self.enabled {
            self.live.add(points, pose);
        }
    }

    /// The MARKs to publish on `/system/record/mark`.
    pub fn take_marks(&mut self) -> Vec<String> {
        self.strip.take_marks()
    }

    /// A ⑤ Process job runs on the real car: driving inputs are refused meanwhile.
    #[must_use]
    pub fn processing_on_car(&self, kind: Kind) -> bool {
        self.process.busy() && matches!(kind, Kind::Real | Kind::Stands)
    }

    /// The page is closing: every recorder stops (Ctrl-C to its group).
    pub fn shut(&mut self) {
        self.strip.shut();
    }

    fn note(&mut self, line: String) {
        self.record.push_back(line);
    }

    fn beat(&mut self, m: Move, now: Instant, seen: &Seen, news: &News) {
        let processing = self.processing_on_car(seen.kind);
        match self.held.as_mut() {
            Some(h) if h.m == m => h.beat = now,
            Some(_) => {}
            None if self.needs_release => {}
            None if processing => {
                self.said =
                    Some("a ⑤ Process job runs: STOP it first (no driving meanwhile)".into());
            }
            None => match self.may_start(seen, news, now) {
                Ok(n) => {
                    self.held = Some(Held {
                        m,
                        since: now,
                        beat: now,
                        from: (n.x, n.y),
                        theirs_since: None,
                        over_since: None,
                        amcl_from: None,
                        apart_since: None,
                        peak: 0.0,
                    });
                    self.stopped = None;
                    self.zeros_until = None;
                    let trace = Trace {
                        held: m,
                        samples: Vec::new(),
                        error: None,
                        ndt_amcl: None,
                        verdict: String::new(),
                    };
                    self.trace = Some((trace, now, now));
                }
                Err(why) => {
                    self.stopped = Some(why);
                    self.needs_release = true;
                }
            },
        }
    }

    fn may_start(&self, seen: &Seen, news: &News, now: Instant) -> Result<Pose, String> {
        moves_allowed(seen.kind, self.hall, seen.estop)?;
        if seen.drive_sending {
            return Err("the Drive tab is driving (GO held): one or the other".into());
        }
        if seen.lab_sending {
            return Err("the Lab's pedals are sending: one or the other".into());
        }
        if self.baking.busy() || self.running.as_ref().is_some_and(|r| r.job == Job::Bake) {
            return Err("the bake is running: wait for it".into());
        }
        located(news, now, None, &self.ndt_speed).map(|(n, _)| n)
    }

    fn let_go(&mut self, now: Instant) {
        if self.held.take().is_some() {
            self.zeros_until = Some(now + ZEROS);
            if let Some((_, _, next)) = self.trace.as_mut() {
                // The trace ends 2 s after the let-go.
                *next = now;
            }
            if let Some((t, _, _)) = self.trace.as_mut() {
                t.verdict = "let go".into();
            }
        }
        self.needs_release = false;
    }

    fn stop_move(&mut self, why: &str, now: Instant) {
        let held = self.held.is_some();
        self.let_go(now);
        self.needs_release = true;
        if held || self.stopped.is_none() {
            self.stopped = Some(why.to_owned());
        }
    }

    fn start(&mut self, mut job: Job, now: Instant, seen: &Seen, stamp: &str) {
        if let Some(r) = &self.running {
            self.said = Some(format!("{} is running: STOP it first", r.job.label()));
            return;
        }
        match &mut job {
            Job::Learn(n) => *n = self.passes.len() + 1,
            Job::Bake if self.passes.len() < 2 => {
                self.said =
                    Some("LEARN the hall twice or more first (people moved between)".into());
                return;
            }
            Job::LotRun(..) if seen.kind == Kind::Real => {
                self.said = Some(
                    "Virtual runs start a virtual car: from a laptop's page, not the car's".into(),
                );
                return;
            }
            Job::RunAll | Job::LotRunAll(_) if matches!(seen.kind, Kind::Real | Kind::Stands) => {
                self.said = Some(
                    "RUN ALL here starts a virtual car, from a laptop's page. The real car's \
                     runs straight through the same way (planned in the lot's area, driving \
                     itself between tests): not wired to this page yet"
                        .into(),
                );
                return;
            }
            Job::CampusBake(_) if matches!(seen.kind, Kind::Real | Kind::Stands) => {
                self.said = Some(
                    "Bake on a laptop: the bake needs the slam environment (the map joiner, \
                     DQ8). Copy the bags to a laptop and press BAKE on its page"
                        .into(),
                );
                return;
            }
            _ => {}
        }
        let (program, words) = command_for(&job, &self.scene, &self.passes);
        let mut process = Process::new(&program);
        process.args(&words).current_dir(&self.repo);
        match Running::start(process) {
            Ok(run) => {
                self.note(format!(
                    "{stamp} started {}: {program} {}",
                    job.label(),
                    words.join(" ")
                ));
                self.said = Some(format!("{} started", job.label()));
                self.lines.clear();
                // ① Map, live: a recorded pass of the hall or the campus is a pass here too.
                match job {
                    Job::Learn(_) => self.live.start_pass(crate::record::Place::Hall, now),
                    Job::CampusRecord => self.live.start_pass(crate::record::Place::Campus, now),
                    _ => {}
                }
                self.running = Some(Tool {
                    job,
                    run,
                    began: now,
                    stopping: false,
                });
            }
            Err(e) => self.said = Some(format!("{program} did not start: {e}")),
        }
    }

    /// In the simulator only: AMCL silent and NDT tracking, AMCL is started from NDT's pose
    /// by itself (at most every [`AUTO_AMCL_EVERY`]), so the Hall needs no press there. The
    /// car keeps its AMCL FROM NDT button: a person checks NDT first.
    fn start_amcl_in_sim(&mut self, now: Instant, seen: &Seen, news: &News, stamp: &str) {
        let quiet = news
            .amcl
            .as_ref()
            .is_none_or(|(_, at)| now.duration_since(*at) > AMCL_QUIET);
        let due = self
            .auto_amcl
            .is_none_or(|t| now.duration_since(t) >= AUTO_AMCL_EVERY);
        if seen.kind != Kind::Sim || !quiet || !due {
            return;
        }
        if let Ok(p) = located_ndt(news, now) {
            self.auto_amcl = Some(now);
            self.amcl_start = Some(p);
            self.amcl_speed.clear();
            self.note(format!(
                "{stamp} the simulator: AMCL started from NDT at {:.2}, {:.2}",
                p.x, p.y
            ));
        }
    }

    fn stop_job(&mut self) {
        if let Some(r) = self.running.as_mut() {
            // The recorders close their bag on Ctrl-C (they ignore TERM); pressed
            // again, the group is asked to end.
            let signal = if r.stopping {
                Signal::Terminate
            } else {
                Signal::Interrupt
            };
            let _ = r.run.stop(signal);
            r.stopping = true;
            self.said = Some(format!("stopping {}", r.job.label()));
        }
    }

    /// A job runs: a recording, a bake, a fit, a course. The car's programs may not be
    /// started again under it.
    #[must_use]
    pub fn working(&self) -> bool {
        self.running.is_some()
            || self.baking.busy()
            || self.strip.recording()
            || self.process.busy()
    }

    /// Is the car parked, as the last [`Self::step`] judged it, or why not.
    ///
    /// # Errors
    /// Why not, in words.
    pub fn parked(&self) -> Result<(), String> {
        self.process.may_run()
    }

    /// Call often: what to send to the buttons slot now.
    pub fn step(&mut self, now: Instant, seen: &Seen, news: &News, stamp: &str) -> Option<Command> {
        if !self.enabled {
            return None;
        }
        self.hear(news);
        self.start_amcl_in_sim(now, seen, news, stamp);
        self.watch_job(now, stamp);
        self.strip.step(now, stamp);
        // ⑤ Process: parked means standing, and nobody (the Drive tab, the pedals, a held
        // move, anyone through the mux) asking for anything.
        let driving = seen.drive_sending
            || seen.lab_sending
            || self.held.is_some()
            || seen
                .mux
                .is_some_and(|c| c.speed.abs() > 1e-6 || c.yaw_rate.abs() > 1e-6);
        let speed = news
            .odom_speed
            .filter(|(_, at)| now.duration_since(*at) < Duration::from_secs(1))
            .map(|(v, _)| v);
        self.process.step(seen.kind, speed, driving, now, stamp);
        self.runs
            .step(&mut self.strip, &mut self.process, driving, now, stamp);
        for line in self.process.take_record() {
            self.note(line);
        }
        for line in self.runs.take_record() {
            self.note(line);
        }
        if self.live.recording()
            && self
                .live_at
                .is_none_or(|t| now.duration_since(t) >= Duration::from_secs(2))
        {
            self.live_at = Some(now);
            self.live.refresh();
        }
        for line in self.strip.take_record() {
            self.note(line);
        }
        if let Some(h) = self.held {
            if now.duration_since(h.beat) > HOLD {
                self.let_go(now);
            }
        }
        if let Some(h) = self.held {
            let ours = asked(h.m, now.duration_since(h.since).as_secs_f64());
            if let Err(why) = self.still_ok(&h, ours, now, seen, news) {
                self.stop_move(&why, now);
            }
        }
        let sending = match (self.held, self.zeros_until) {
            (Some(h), _) => Some(Command {
                speed: asked(h.m, now.duration_since(h.since).as_secs_f64()),
                yaw_rate: 0.0,
            }),
            (None, Some(until)) if now < until => Some(Command::ZERO),
            _ => None,
        };
        if sending.is_none() {
            self.zeros_until = None;
        }
        self.sample(now, news, sending, stamp);
        sending
    }

    /// Mid-run: everything that stops a held move.
    fn still_ok(
        &mut self,
        h: &Held,
        ours: f64,
        now: Instant,
        seen: &Seen,
        news: &News,
    ) -> Result<(), String> {
        moves_allowed(seen.kind, self.hall, seen.estop)?;
        if seen.drive_sending || seen.lab_sending {
            return Err("another button drives (the Drive tab, or the Lab's pedals)".into());
        }
        let n = ndt_go(news, now)?;
        let far = (n.x - h.from.0).hypot(n.y - h.from.1);
        let held = self.held.as_mut().ok_or("let go")?;
        let since = (far >= AMCL_AFTER).then(|| *held.amcl_from.get_or_insert(now));
        match amcl_go(news, now, since, &self.ndt_speed, n) {
            Ok(_) => held.apart_since = None,
            Err(why) => {
                let from = *held.apart_since.get_or_insert(now);
                if now.duration_since(from) >= DISAGREE_FOR {
                    return Err(why);
                }
            }
        }
        if far >= FENCE {
            return Err(format!("{far:.1} m from the start: the {FENCE} m fence"));
        }
        let theirs = seen.mux.is_some_and(|m| (m.speed - ours).abs() > 0.05);
        if theirs {
            let since = *held.theirs_since.get_or_insert(now);
            if now.duration_since(since) >= TAKEOVER {
                return Err("someone else drives (twist_mux passes theirs)".into());
            }
        } else {
            held.theirs_since = None;
        }
        // Over the most asked so far: slowing down, the car runs behind the asked speed.
        held.peak = held.peak.max(ours);
        let peak = held.peak;
        let over = self.ndt_speed.speed().is_some_and(|v| v > peak + OVER);
        if over {
            let since = *held.over_since.get_or_insert(now);
            if now.duration_since(since) >= TAKEOVER {
                return Err(format!(
                    "NDT's speed {:.2} m/s over the most asked, {peak:.2}: a runaway, 0 sent",
                    self.ndt_speed.speed().unwrap_or(0.0)
                ));
            }
        } else {
            held.over_since = None;
        }
        Ok(())
    }

    fn sample(&mut self, now: Instant, news: &News, sending: Option<Command>, stamp: &str) {
        let (ndt_now, amcl_now) = (self.ndt_speed.speed(), self.amcl_speed_now(news, now));
        let Some((trace, start, next)) = self.trace.as_mut() else {
            return;
        };
        let nan = |v: Option<f64>| v.unwrap_or(f64::NAN);
        if now >= *next {
            *next = now + SAMPLE;
            trace.samples.push(Sample {
                t: now.duration_since(*start).as_secs_f64(),
                asked: sending.map_or(f64::NAN, |c| c.speed),
                ndt: nan(ndt_now),
                amcl: nan(amcl_now),
                odom: nan(news.odom_speed.map(|(v, _)| v)),
            });
        }
        // Ended: let go 2 s ago, or longer than any move.
        let gone = self.held.is_none()
            && self.zeros_until.is_none()
            && trace
                .samples
                .iter()
                .rev()
                .find(|s| s.asked.is_finite())
                .is_none_or(|s| now.duration_since(*start).as_secs_f64() - s.t > 2.0);
        if !gone {
            return;
        }
        let Some((mut trace, _, _)) = self.trace.take() else {
            return;
        };
        trace.summarise();
        self.record.push_back(format!(
            "{stamp} hall {:?}: {} samples; {}; NDT-AMCL {:?} m/s",
            trace.held,
            trace.samples.len(),
            trace.verdict,
            trace.ndt_amcl
        ));
        self.last_trace = Some(trace);
    }

    fn watch_job(&mut self, now: Instant, stamp: &str) {
        if let Some(answer) = self.baking.take() {
            self.said = Some(match answer {
                Ok(said) => {
                    self.baked = Some(said.clone());
                    format!(
                        "{said}. Restart the car with ndt_map:={0}/ndt/ndt.pcd \
                         amcl_map:={0}/ndt/map2d.yaml",
                        self.scene.display()
                    )
                }
                Err(e) => format!("the SLAM map is made, but NOT baked: {e}"),
            });
        }
        let Some(r) = self.running.as_mut() else {
            return;
        };
        for line in r.run.new_lines() {
            self.lines.push_back(line);
        }
        let ended = match r.run.ended() {
            Ok(Some(status)) => Some(status.code()),
            Ok(None) => None,
            Err(_) => Some(None),
        };
        let Some(code) = ended else {
            while self.lines.len() > LINES {
                self.lines.pop_front();
            }
            return;
        };
        let Some(mut r) = self.running.take() else {
            return;
        };
        self.lines
            .extend(r.run.last_lines(Duration::from_millis(500)));
        while self.lines.len() > LINES {
            self.lines.pop_front();
        }
        let seconds = now.duration_since(r.began).as_secs_f64();
        self.note(format!(
            "{stamp} {} ended: {code:?} after {seconds:.0} s",
            r.job.label()
        ));
        self.finished(&r.job, code, r.stopping, stamp);
        self.last_job = Some(JobView {
            label: r.job.label(),
            page: r.job.page(),
            running: false,
            seconds,
            code,
            lines: self.lines.iter().cloned().collect(),
        });
    }

    /// After a tool: a pass's folder kept, a bake's scene written.
    fn finished(&mut self, job: &Job, code: Option<i32>, stopped: bool, stamp: &str) {
        if matches!(job, Job::Learn(_) | Job::CampusRecord) {
            self.live.end_pass();
        }
        let name = scene_name(&self.scene);
        match job {
            Job::Learn(_) => {
                // A pass is stopped by STOP: its bag is the pass.
                let bag = job
                    .bag_name(&name)
                    .and_then(|n| newest_bag(&self.repo.join("bags"), &n));
                match bag {
                    Some(folder) => {
                        self.passes.push(folder.clone());
                        let _ = std::fs::create_dir_all(&self.scene).and_then(|()| {
                            std::fs::write(self.scene.join("passes.txt"), self.passes.join("\n"))
                        });
                        self.said = Some(format!(
                            "pass {} kept ({folder}): move people, then LEARN again, or BAKE",
                            self.passes.len()
                        ));
                    }
                    None => self.said = Some("the pass left no bag: see its lines".into()),
                }
            }
            Job::Bake if code == Some(0) => {
                let (scene, stamp) = (self.scene.clone(), stamp.to_owned());
                self.baking.ask(move || bake_hall(&scene, &stamp));
                self.said = Some("the SLAM map is made: baking the hall".into());
            }
            _ if stopped => self.said = Some(format!("{} stopped", job.label())),
            _ if code == Some(0) => self.said = Some(format!("{} done", job.label())),
            _ => {
                self.said = Some(format!(
                    "{} ended with {code:?}: see its lines",
                    job.label()
                ))
            }
        }
    }

    /// What the page shows.
    #[must_use]
    pub fn view(&self, now: Instant, seen: &Seen, news: &News) -> PlacesView {
        let ndt = news.ndt.as_ref().map(|(n, _)| n);
        let amcl = news.amcl.map(|(p, _)| p);
        let may = self.may_start(seen, news, now);
        let sending = match (self.held, self.zeros_until) {
            (Some(h), _) => Some(asked(h.m, now.duration_since(h.since).as_secs_f64())),
            (None, Some(until)) if now < until => Some(0.0),
            _ => None,
        };
        let job = self.running.as_ref().map(|r| JobView {
            label: r.job.label(),
            page: r.job.page(),
            running: true,
            seconds: now.duration_since(r.began).as_secs_f64(),
            code: None,
            lines: self.lines.iter().cloned().collect(),
        });
        let ndt_pose = ndt.and_then(|n| n.pose);
        PlacesView {
            enabled: self.enabled,
            hall: self.hall,
            scene: self.scene.display().to_string(),
            ndt_message: ndt.map(|n| n.message.clone()),
            ndt_score: ndt.and_then(|n| n.score_per_point),
            ndt_good: ndt.is_some_and(|n| n.good),
            ndt_pose,
            amcl_pose: amcl,
            apart: ndt_pose
                .zip(amcl)
                .map(|(n, a)| (n.x - a.x).hypot(n.y - a.y)),
            ndt_speed: self.ndt_speed.speed(),
            amcl_speed: self.amcl_speed_now(news, now),
            odom_speed: news.odom_speed.map(|(v, _)| v),
            may_move: may.is_ok(),
            why_not: may.err().unwrap_or_default(),
            held: self.held.map(|h| h.m),
            sending,
            stopped: self.stopped.clone(),
            needs_release: self.needs_release,
            trace: self
                .trace
                .as_ref()
                .map(|(t, _, _)| t.clone())
                .or_else(|| self.last_trace.clone()),
            passes: self.passes.clone(),
            baked: self.baked.clone(),
            job: job.or_else(|| self.last_job.clone()),
            said: self.said.clone(),
            strip: self.strip.view(now),
            map: self.live.view(),
            watch: None,
            process: self.process.view(now),
            lab_runs: self.runs.view(now),
            real_car: matches!(seen.kind, Kind::Real | Kind::Stands),
        }
    }
}

/// NDT's pose when its fit is good and fresh.
fn located_ndt(news: &News, now: Instant) -> Result<Pose, String> {
    match &news.ndt {
        Some((n, at)) if n.good && now.duration_since(*at) <= FRESH => {
            n.pose.ok_or_else(|| "NDT gives no pose".into())
        }
        Some((n, _)) => Err(format!("NDT's fit is not good: {}", n.message)),
        None => Err("no NDT: ndt:=true ndt_map:=<the hall's>".into()),
    }
}

/// The newest folder in `bags` whose name ends `_<name>`, as `bags/<folder>`.
fn newest_bag(bags: &Path, name: &str) -> Option<String> {
    let tail = format!("_{name}");
    let mut found: Vec<String> = std::fs::read_dir(bags)
        .ok()?
        .filter_map(Result::ok)
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| n.ends_with(&tail))
        .collect();
    // Folders start with the date and time: the newest sorts last.
    found.sort();
    found.pop().map(|f| format!("bags/{f}"))
}

/// A 2D map (`map2d.yaml` beside its `.pgm`, map_server's): its occupied cells' middles.
///
/// # Errors
/// What can't be read.
pub fn occupied(yaml: &Path) -> Result<Vec<[f64; 3]>, String> {
    let text = std::fs::read_to_string(yaml).map_err(|e| format!("{}: {e}", yaml.display()))?;
    let field = |key: &str| {
        text.lines()
            .find_map(|l| l.trim().strip_prefix(key)?.trim().strip_prefix(':'))
            .map(str::trim)
    };
    let image = field("image").ok_or("map2d.yaml: no image")?;
    let resolution: f64 = field("resolution")
        .and_then(|v| v.parse().ok())
        .ok_or("map2d.yaml: no resolution")?;
    let origin: Vec<f64> = field("origin")
        .ok_or("map2d.yaml: no origin")?
        .trim_matches(|c| c == '[' || c == ']')
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    let (ox, oy) = match origin.as_slice() {
        [x, y, ..] => (*x, *y),
        _ => return Err("map2d.yaml: origin is not [x, y, yaw]".into()),
    };
    let negate = field("negate").is_some_and(|v| v == "1");
    let threshold: f64 = field("occupied_thresh")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.65);
    let pgm = yaml.with_file_name(image.trim_matches(|c| c == '"' || c == '\''));
    let bytes = std::fs::read(&pgm).map_err(|e| format!("{}: {e}", pgm.display()))?;
    let (width, height, pixels) = read_pgm(&bytes)?;
    let mut out = Vec::new();
    for (row, line) in pixels.chunks(width).enumerate().take(height) {
        for (col, &p) in line.iter().enumerate() {
            let shade = f64::from(p) / 255.0;
            let occupancy = if negate { shade } else { 1.0 - shade };
            if occupancy > threshold {
                // The image's first row is the map's top (map_server's).
                let y = oy + resolution * ((height - 1 - row) as f64 + 0.5);
                let x = ox + resolution * (col as f64 + 0.5);
                out.push([x, y, 0.0]);
            }
        }
    }
    Ok(out)
}

/// A binary PGM (P5, 8 bits): width, height, the pixels.
fn read_pgm(bytes: &[u8]) -> Result<(usize, usize, &[u8]), String> {
    let mut words = Vec::new();
    let mut i = 0;
    while words.len() < 4 && i < bytes.len() {
        match bytes[i] {
            b'#' => {
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
            }
            c if c.is_ascii_whitespace() => i += 1,
            _ => {
                let start = i;
                while i < bytes.len() && !bytes[i].is_ascii_whitespace() {
                    i += 1;
                }
                words.push(String::from_utf8_lossy(&bytes[start..i]).into_owned());
            }
        }
    }
    let [magic, w, h, max] = words.as_slice() else {
        return Err("not a PGM".into());
    };
    if magic != "P5" || max != "255" {
        return Err("only 8-bit binary PGMs (P5, 255)".into());
    }
    let (w, h): (usize, usize) = (
        w.parse().map_err(|_| "PGM width")?,
        h.parse().map_err(|_| "PGM height")?,
    );
    let pixels = bytes.get(i + 1..).ok_or("PGM: no pixels")?;
    if pixels.len() < w * h {
        return Err("PGM: too few pixels".into());
    }
    Ok((w, h, &pixels[..w * h]))
}

/// The hall's bake: the SLAM's 2D map (`<scene>/ndt/map2d.yaml`, people already out: the
/// passes saw through them) as one pass into scene-core's bake, the Lab's, written as
/// `<scene>/scene.yaml` (kind hall, frame map); and NDT's map (`<scene>/ndt/ndt.pcd`) baked
/// into the voxel map's `<scene>/voxels/` layer. Returns what it kept.
///
/// # Errors
/// What went wrong, in words.
pub fn bake_hall(scene: &Path, stamp: &str) -> Result<String, String> {
    let points = occupied(&scene.join("ndt").join("map2d.yaml"))?;
    let mut recorder = Recorder::new(scene_core::RESOLUTION).ok_or("the resolution")?;
    recorder.add(&points);
    let pass = recorder.finish().ok_or("the 2D map has no walls")?;
    let baked = bake(&[pass], "hall", "map", stamp).map_err(|e| e.to_string())?;
    let file = scene.join("scene.yaml");
    // NDT's map into the voxels/ layer first (0.25 m and up): the things node reads it
    // when scene.yaml changes. The SLAM's points, people that stood still included.
    let voxels = voxel_place::bake_ndt(scene, voxel_place::BAKE_LEVEL, voxel_place::BAKE_LEVEL)
        .map_err(|e| format!("voxels: {e}"))?;
    std::fs::write(&file, baked.scene.to_text()).map_err(|e| format!("{}: {e}", file.display()))?;
    Ok(format!(
        "baked: {} still cells in {}; {} voxels ({} kB) in {}",
        baked.scene.cells.len(),
        file.display(),
        voxels.voxels,
        voxels.bytes / 1000,
        scene.join(voxel_place::LAYER).display()
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(x: f64, y: f64, stamp: f64) -> Pose {
        Pose {
            x,
            y,
            yaw: 0.0,
            stamp,
        }
    }

    fn news(now: Instant, x: f64, good: bool, amcl_x: Option<f64>) -> News {
        News {
            ndt: Some((
                Ndt {
                    good,
                    message: if good {
                        "TRACKING"
                    } else {
                        "TRACKING: score too low"
                    }
                    .into(),
                    score_per_point: Some(if good { 3.0 } else { 1.0 }),
                    pose: Some(pose(x, 0.0, 1.0)),
                },
                now,
            )),
            amcl: amcl_x.map(|a| (pose(a, 0.0, 1.0), now)),
            odom_speed: None,
        }
    }

    fn seen(kind: Kind) -> Seen {
        Seen {
            kind,
            estop: false,
            mux: None,
            drive_sending: false,
            lab_sending: false,
        }
    }

    fn places(hall: bool) -> Places {
        Places::new(
            true,
            hall,
            PathBuf::from("/tmp"),
            PathBuf::from("/tmp/no-hall"),
        )
    }

    #[test]
    fn the_speed_is_the_pose_change_over_a_second() {
        let mut s = PoseSpeed::default();
        assert_eq!(s.speed(), None);
        for i in 0..=20 {
            let t = f64::from(i) * 0.1;
            s.push(pose(0.3 * t, 0.0, t));
        }
        assert!((s.speed().expect("a speed") - 0.3).abs() < 1e-9);
        s.push(pose(9.0, 0.0, 1.0)); // older: ignored
        assert!((s.speed().expect("a speed") - 0.3).abs() < 1e-9);
    }

    #[test]
    fn the_profile_goes_up_holds_and_comes_down() {
        assert_eq!(profile(0.0), 0.0);
        assert!((profile(1.0) - 0.2).abs() < 1e-9);
        assert!((profile(4.0) - PROFILE_TOP).abs() < 1e-9);
        assert!((profile(8.5) - 0.3).abs() < 1e-9);
        assert_eq!(profile(20.0), 0.0);
        assert!(holding(6.0) && !holding(3.5) && !holding(8.0));
    }

    #[test]
    fn the_real_car_moves_in_the_hall_only_when_its_launch_says_so() {
        assert!(moves_allowed(Kind::Sim, false, false).is_ok());
        assert!(moves_allowed(Kind::Real, false, false).is_err());
        assert!(moves_allowed(Kind::Real, true, false).is_ok());
        assert!(moves_allowed(Kind::Real, true, true).is_err());
        assert!(moves_allowed(Kind::Stands, true, false).is_err());
        assert!(moves_allowed(Kind::Replay, true, false).is_err());
    }

    #[test]
    fn a_poor_fit_or_no_amcl_or_a_disagreement_refuses() {
        let now = Instant::now();
        assert!(located(
            &news(now, 1.0, true, Some(1.1)),
            now,
            None,
            &PoseSpeed::default()
        )
        .is_ok());
        let poor = located(
            &news(now, 1.0, false, Some(1.0)),
            now,
            None,
            &PoseSpeed::default(),
        );
        assert!(poor.unwrap_err().contains("poor"));
        let none = located(
            &news(now, 1.0, true, None),
            now,
            None,
            &PoseSpeed::default(),
        );
        assert!(none.unwrap_err().contains("AMCL"));
        let apart = located(
            &news(now, 1.0, true, Some(2.0)),
            now,
            None,
            &PoseSpeed::default(),
        );
        assert!(apart.unwrap_err().contains("disagree"));
        let late = now + Duration::from_secs(1);
        assert!(located(
            &news(now, 1.0, true, Some(1.0)),
            late,
            None,
            &PoseSpeed::default()
        )
        .unwrap_err()
        .contains("quiet"));
        // AMCL speaks as the car moves: quiet 3 s before the press is fine, 3 s after is not.
        let mut old = news(late, 1.0, true, Some(1.0));
        if let Some((_, heard)) = old.amcl.as_mut() {
            *heard = now;
        }
        let press = now + Duration::from_secs(5);
        let ok = located(&old, press, Some(press), &PoseSpeed::default());
        assert!(ok.is_ok() || ok.unwrap_err().contains("NDT"));
        let after = press + Duration::from_secs(4);
        let mut stale = news(after, 1.0, true, Some(1.0));
        if let Some((_, heard)) = stale.amcl.as_mut() {
            *heard = now;
        }
        assert!(located(&stale, after, Some(press), &PoseSpeed::default())
            .unwrap_err()
            .contains("AMCL is quiet"));
    }

    #[test]
    fn held_straight_sends_then_zeros_after_the_let_go() {
        let mut p = places(false);
        let now = Instant::now();
        let n = news(now, 0.0, true, Some(0.0));
        let s = seen(Kind::Sim);
        p.input(Input::Hold(Move::Straight), now, &s, &n, "t");
        let sent = p.step(now, &s, &n, "t").expect("sending");
        assert!((sent.speed - STRAIGHT_SPEED).abs() < 1e-9);
        // No heartbeat: let go, then zeros, then nothing.
        let later = now + Duration::from_millis(300);
        let n2 = news(later, 0.1, true, Some(0.1));
        assert_eq!(p.step(later, &s, &n2, "t"), Some(Command::ZERO));
        let after = later + Duration::from_secs(1);
        let n3 = news(after, 0.1, true, Some(0.1));
        assert_eq!(p.step(after, &s, &n3, "t"), None);
    }

    #[test]
    fn the_fit_dropping_mid_run_stops_it() {
        let mut p = places(true);
        let now = Instant::now();
        let s = seen(Kind::Real);
        p.input(
            Input::Hold(Move::Profile),
            now,
            &s,
            &news(now, 0.0, true, Some(0.0)),
            "t",
        );
        let t1 = now + Duration::from_millis(100);
        p.input(
            Input::Hold(Move::Profile),
            t1,
            &s,
            &news(t1, 0.0, true, Some(0.0)),
            "t",
        );
        assert!(p
            .step(t1, &s, &news(t1, 0.0, true, Some(0.0)), "t")
            .is_some());
        let t2 = now + Duration::from_millis(150);
        assert_eq!(
            p.step(t2, &s, &news(t2, 0.0, false, Some(0.0)), "t"),
            Some(Command::ZERO)
        );
        assert!(p.stopped.as_deref().unwrap_or("").contains("poor"));
        // Held again without a let-go: nothing.
        p.input(
            Input::Hold(Move::Profile),
            t2,
            &s,
            &news(t2, 0.0, true, Some(0.0)),
            "t",
        );
        assert!(p.held.is_none());
    }

    #[test]
    fn the_fence_and_a_runaway_stop_it() {
        let now = Instant::now();
        let s = seen(Kind::Sim);
        let mut p = places(false);
        p.input(
            Input::Hold(Move::Straight),
            now,
            &s,
            &news(now, 0.0, true, Some(0.0)),
            "t",
        );
        let far = now + Duration::from_millis(100);
        p.input(
            Input::Hold(Move::Straight),
            far,
            &s,
            &news(far, 8.5, true, Some(8.5)),
            "t",
        );
        p.step(far, &s, &news(far, 8.5, true, Some(8.5)), "t");
        assert!(p.stopped.as_deref().unwrap_or("").contains("fence"));

        let mut p = places(false);
        p.input(
            Input::Hold(Move::Straight),
            now,
            &s,
            &news(now, 0.0, true, Some(0.0)),
            "t",
        );
        // 1 m/s on NDT, 0.3 asked: a runaway after 0.3 s.
        for i in 1..=24u32 {
            let t = now + Duration::from_millis(50 * u64::from(i));
            let x = f64::from(i) * 0.05;
            let mut n = news(t, x, true, Some(x));
            let stamp = 1.0 + f64::from(i) * 0.05;
            if let Some((ndt, _)) = n.ndt.as_mut() {
                ndt.pose = Some(pose(x, 0.0, stamp));
            }
            if let Some((amcl, _)) = n.amcl.as_mut() {
                amcl.stamp = stamp;
            }
            p.input(Input::Hold(Move::Straight), t, &s, &n, "t");
            p.step(t, &s, &n, "t");
        }
        assert!(p.stopped.as_deref().unwrap_or("").contains("runaway"));
    }

    #[test]
    fn one_driver_at_a_time() {
        let now = Instant::now();
        let mut p = places(false);
        let mut s = seen(Kind::Sim);
        s.drive_sending = true;
        p.input(
            Input::Hold(Move::Straight),
            now,
            &s,
            &news(now, 0.0, true, Some(0.0)),
            "t",
        );
        assert!(p.held.is_none());
        assert!(p.stopped.as_deref().unwrap_or("").contains("Drive tab"));
    }

    #[test]
    fn the_page_names_only_its_own_tools_with_plain_words() {
        assert_eq!(
            Input::from_query("do=lot_run&course=s-course&follower=mpc"),
            Some(Input::Start(Job::LotRun("s-course".into(), "mpc".into())))
        );
        assert_eq!(Input::from_query("do=lot_run&course=../etc"), None);
        assert_eq!(Input::from_query("do=lot_run&course=a;rm"), None);
        assert_eq!(Input::from_query("do=fly"), None);
        // The record strip: a known place and step only; a MARK's words decoded, cut short.
        use crate::record::{Place, Step};
        assert_eq!(
            Input::from_query("do=rec&place=test_track&step=test"),
            Some(Input::Rec(Place::TestTrack, Step::Test))
        );
        assert_eq!(Input::from_query("do=rec&place=moon&step=test"), None);
        assert_eq!(Input::from_query("do=rec&place=lab"), None);
        assert_eq!(
            Input::from_query("do=mark&text=hard+stop%202%0A"),
            Some(Input::Mark("hard stop 2".into()))
        );
        let long = "x".repeat(200);
        assert_eq!(
            Input::from_query(&format!("do=mark&text={long}")),
            Some(Input::Mark("x".repeat(crate::record::MARK_LEN)))
        );
        assert_eq!(Input::from_query("do=rec_stop"), Some(Input::RecStop));
        assert_eq!(
            Input::from_query("do=straight"),
            Some(Input::Hold(Move::Straight))
        );
        let (program, words) = command_for(
            &Job::Bake,
            Path::new("/r/maps/scenes/hall-4"),
            &["bags/a".into(), "bags/b".into()],
        );
        assert_eq!(program, "pixi");
        assert_eq!(
            words.join(" "),
            "run -e slam python3 tools/map_area.py hall-4 bags/a bags/b --out \
             /r/maps/scenes/hall-4/ndt --no-gps"
        );
        let (program, words) = command_for(&Job::Learn(2), Path::new("/s/hall"), &[]);
        assert_eq!(program, "tools/record.sh");
        assert!(words.join(" ").contains("--name hall-pass-2"));
    }

    #[test]
    fn run_all_in_a_courses_area_runs_on_a_laptop_only() {
        assert_eq!(
            Input::from_query("do=lot_run_all&course=s-course&follower=mpc"),
            Some(Input::Start(Job::LotRunAll("s-course".into())))
        );
        assert_eq!(Input::from_query("do=lot_run_all"), None);
        assert_eq!(Input::from_query("do=lot_run_all&course=../x"), None);
        let (program, w) = command_for(
            &Job::LotRunAll("s-course".into()),
            Path::new("maps/hall"),
            &[],
        );
        assert_eq!(program, "tools/ros.sh");
        assert_eq!(
            w.join(" "),
            "--local python3 tools/run_all.py --course s-course"
        );
        assert_eq!(Job::LotRunAll("s-course".into()).page(), "lot");
    }

    #[test]
    fn a_campus_bake_names_its_area_and_runs_on_a_laptop_only() {
        // The map joiner, step 7: BAKE per area; the id percent-encoded by the page.
        assert_eq!(
            Input::from_query("do=campus_bake&area=road%3AUniversity%20Drive%3A2"),
            Some(Input::Start(Job::CampusBake(
                "road:University Drive:2".into()
            )))
        );
        assert_eq!(
            Input::from_query("do=campus_bake&area=lot:P4"),
            Some(Input::Start(Job::CampusBake("lot:P4".into())))
        );
        for bad in ["", "lot%3BP4", "..%2Fetc", "a%2", "%FF"] {
            assert_eq!(
                Input::from_query(&format!("do=campus_bake&area={bad}")),
                None,
                "{bad}"
            );
        }
        let (program, words) = command_for(&Job::CampusBake("lot:P4".into()), Path::new("/s"), &[]);
        assert_eq!(program, "pixi");
        assert_eq!(
            words,
            [
                "run",
                "-e",
                "slam",
                "python3",
                "tools/campus_areas.py",
                "--bake",
                "lot:P4"
            ]
        );
        // The Orin's page: no bake (DQ8), and says where.
        let now = Instant::now();
        let mut p = places(true);
        p.input(
            Input::Start(Job::CampusBake("lot:P4".into())),
            now,
            &seen(Kind::Real),
            &News::default(),
            "t",
        );
        assert!(p.said.as_deref().unwrap_or("").contains("Bake on a laptop"));
        assert!(p.running.is_none());
        assert!(p.view(now, &seen(Kind::Real), &News::default()).real_car);
        assert!(!p.view(now, &seen(Kind::Sim), &News::default()).real_car);
    }

    #[test]
    fn a_bake_needs_two_passes_and_a_virtual_run_a_laptop() {
        let now = Instant::now();
        let mut p = places(true);
        p.input(
            Input::Start(Job::Bake),
            now,
            &seen(Kind::Real),
            &News::default(),
            "t",
        );
        assert!(p.said.as_deref().unwrap_or("").contains("twice"));
        p.input(
            Input::Start(Job::LotRun("s-course".into(), "mpc".into())),
            now,
            &seen(Kind::Real),
            &News::default(),
            "t",
        );
        assert!(p.said.as_deref().unwrap_or("").contains("laptop"));
        assert!(p.running.is_none());
    }

    #[test]
    fn a_tool_runs_in_its_own_group_and_its_lines_come_back() {
        let dir = std::env::temp_dir().join(format!("places-job-{}", std::process::id()));
        let tools = dir.join("tools");
        std::fs::create_dir_all(&tools).expect("dir");
        let script = tools.join("record.sh");
        std::fs::write(&script, "#!/bin/sh\necho recording \"$@\"\n").expect("script");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&script, std::fs::Permissions::from_mode(0o755))
                .expect("chmod");
        }
        let mut p = Places::new(true, false, dir.clone(), dir.join("hall"));
        let now = Instant::now();
        p.input(
            Input::Start(Job::CampusRecord),
            now,
            &seen(Kind::Sim),
            &News::default(),
            "t",
        );
        let end = Instant::now() + Duration::from_secs(5);
        while p.running.is_some() && Instant::now() < end {
            p.step(Instant::now(), &seen(Kind::Sim), &News::default(), "t");
            std::thread::sleep(Duration::from_millis(20));
        }
        let job = p.last_job.clone().expect("ended");
        assert_eq!(job.code, Some(0));
        assert!(
            job.lines.iter().any(|l| l.contains("--name campus")),
            "{job:?}"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_halls_2d_map_bakes_into_the_labs_scene_file() {
        let dir = std::env::temp_dir().join(format!("places-bake-{}", std::process::id()));
        let ndt = dir.join("ndt");
        std::fs::create_dir_all(&ndt).expect("dir");
        // 4 x 2 pixels at 0.5 m; the top row's first two black (walls), the rest white.
        let mut pgm = b"P5\n# a hall\n4 2\n255\n".to_vec();
        pgm.extend_from_slice(&[0, 0, 254, 254, 254, 254, 254, 254]);
        std::fs::write(ndt.join("map2d.pgm"), pgm).expect("pgm");
        std::fs::write(
            ndt.join("map2d.yaml"),
            "image: map2d.pgm\nresolution: 0.5\norigin: [-1.0, -1.0, 0.0]\nnegate: 0\n\
             occupied_thresh: 0.65\nfree_thresh: 0.25\n",
        )
        .expect("yaml");
        let walls = occupied(&ndt.join("map2d.yaml")).expect("read");
        assert_eq!(walls, vec![[-0.75, -0.25, 0.0], [-0.25, -0.25, 0.0]]);
        let said = bake_hall(&dir, "2026-12-14T00:00:00Z").expect("baked");
        assert!(said.contains("2 still cells"), "{said}");
        let scene = scene_core::Scene::from_text(
            &std::fs::read_to_string(dir.join("scene.yaml")).expect("file"),
        )
        .expect("a scene");
        assert_eq!((scene.kind.as_str(), scene.frame.as_str()), ("hall", "map"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn in_the_simulator_amcl_starts_from_ndt_by_itself_but_not_on_the_car() {
        let now = Instant::now();
        let n = news(now, 1.0, true, None);
        let mut sim = places(false);
        sim.step(now, &seen(Kind::Sim), &n, "t");
        assert!(sim
            .take_amcl_start()
            .is_some_and(|p| (p.x - 1.0).abs() < 1e-9));
        // Not again at once.
        sim.step(now, &seen(Kind::Sim), &n, "t");
        assert!(sim.take_amcl_start().is_none());
        let mut car = places(true);
        car.step(now, &seen(Kind::Real), &n, "t");
        assert!(car.take_amcl_start().is_none());
    }
}

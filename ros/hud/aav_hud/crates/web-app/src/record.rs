//! The record strip (Places as the home, step 2; `docs/designs/2026-12-18_places-home.md`,
//! ④ Record): REC, MARK and STOP on every step of every place, the time, the size and the
//! disk left, and the last minute kept from before REC. No ROS here: the feed thread hands
//! in the presses and sends a MARK's words on `/system/record/mark` (`lab_ros.rs`).
//!
//! | Part | How |
//! |---|---|
//! | REC | `tools/record.sh --lidar <place>-<step>` (or `--mapping` on ① Map), in its own process group; refused below [`FLOOR`] free, or while one runs |
//! | before REC | two `ros2 bag record --snapshot-mode` recorders (`tools/record.sh --preroll small\|big DIR`), started with the strip: the small topics ([`SMALL_CACHE`], about 60 s) and the lidar with the compressed cameras ([`BIG_CACHE`], about 10 s). REC asks each for its snapshot; each closes its file then, and the closed files go into the bag's `before/` |
//! | MARK | its words on `/system/record/mark` (so they are in the bag) and in `recording.yaml` |
//! | STOP | SIGINT to the recorder's group (the recorders wait for Ctrl-C to close the bag) |
//! | tags | `recording.yaml` beside the bag: the place, the step, when, the marks, the files kept from before |
//!
//! Recording only listens: REC, MARK and STOP send no command to the car.

use std::{
    path::{Path, PathBuf},
    process::Command as Process,
    sync::mpsc::Receiver,
    time::{Duration, Instant},
};

use ladder_core::process::{ask, Answer, Running, Signal};
use serde::Serialize;

use crate::behind::Behind;

/// Bytes free below which REC refuses (the design's review, L14: 20 GB, about 14 min of a
/// mapping drive at 87 GB an hour).
pub const FLOOR: u64 = 20 * 1_000_000_000;
/// Bytes free below which a recording is stopped: the stack runs from the same disk.
pub const STOP_FLOOR: u64 = 5 * 1_000_000_000;
/// The longest recording: one forgotten doesn't fill the disk for days.
pub const LONGEST: Duration = Duration::from_secs(2 * 3600);
/// Bytes: the small topics' pre-roll (IMU, odometry, commands, the car's state): about 60 s.
pub const SMALL_CACHE: u64 = 64 * 1024 * 1024;
/// Bytes: the lidar's and the compressed cameras' pre-roll: about 10 s (the lidar is about
/// 9 MB/s).
pub const BIG_CACHE: u64 = 256 * 1024 * 1024;
/// How often the strip looks at the disk and the bag's size.
const LOOK: Duration = Duration::from_secs(2);
/// A mark's words: at most this many characters.
pub const MARK_LEN: usize = 80;

/// The four places (PH1-PH3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Place {
    Lab,
    Hall,
    TestTrack,
    Campus,
}

impl Place {
    pub const ALL: [Self; 4] = [Self::Lab, Self::Hall, Self::TestTrack, Self::Campus];

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Lab => "lab",
            Self::Hall => "hall",
            Self::TestTrack => "test_track",
            Self::Campus => "campus",
        }
    }

    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.name() == s)
    }

    /// In a bag's folder name: `test-track`, not `test_track`.
    fn word(self) -> &'static str {
        match self {
            Self::TestTrack => "test-track",
            p => p.name(),
        }
    }
}

/// The five steps but ④ Record, which is the strip itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Step {
    Map,
    Watch,
    Test,
    Process,
}

impl Step {
    pub const ALL: [Self; 4] = [Self::Map, Self::Watch, Self::Test, Self::Process];

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Map => "map",
            Self::Watch => "watch",
            Self::Test => "test",
            Self::Process => "process",
        }
    }

    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.name() == s)
    }
}

/// The two pre-roll recorders.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kept {
    /// IMU, odometry, commands, the car's state: 60 s.
    Small,
    /// The lidar and the compressed cameras: 10 s.
    Big,
}

impl Kept {
    pub const BOTH: [Self; 2] = [Self::Small, Self::Big];

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Small => "small",
            Self::Big => "big",
        }
    }

    /// Its recorder's node (the snapshot service is `/<node>/snapshot`).
    #[must_use]
    pub fn node(self) -> String {
        format!("web_preroll_{}", self.name())
    }
}

/// One MARK: seconds since REC, and its words.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Mark {
    pub at: f64,
    pub text: String,
}

/// A recording's tags, written as `recording.yaml` beside its bag.
#[derive(Debug, Clone, PartialEq)]
pub struct Tags {
    pub place: Place,
    pub step: Step,
    /// UTC, `2026-12-18T23:10:04Z`.
    pub started: String,
    pub seconds: f64,
    pub marks: Vec<Mark>,
    /// The pre-roll's files, relative to the bag (`before/small/x_0.mcap`).
    pub before: Vec<String>,
    /// Stopped by STOP (`true`), or it ended by itself.
    pub stopped: bool,
}

/// YAML's double-quoted string, for words a person typed.
fn quoted(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if c.is_control() => out.push(' '),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// `recording.yaml`.
#[must_use]
pub fn recording_yaml(t: &Tags) -> String {
    let mut y = format!(
        "# Written by the web page's record strip (aav_web, record.rs).\nplace: {}\nstep: {}\nstarted: {}\nseconds: {:.1}\nstopped_by_person: {}\n",
        t.place.name(),
        t.step.name(),
        quoted(&t.started),
        t.seconds,
        t.stopped
    );
    if t.marks.is_empty() {
        y.push_str("marks: []\n");
    } else {
        y.push_str("marks:\n");
        for m in &t.marks {
            y.push_str(&format!(
                "  - {{at: {:.1}, text: {}}}\n",
                m.at,
                quoted(&m.text)
            ));
        }
    }
    if t.before.is_empty() {
        y.push_str("before: []\n");
    } else {
        y.push_str("before:\n");
        for f in &t.before {
            y.push_str(&format!("  - {}\n", quoted(f)));
        }
    }
    y
}

/// Bytes free from `df -Pk DIR`'s answer (POSIX: the same on a Mac and Linux).
#[must_use]
pub fn free_from_df(text: &str) -> Option<u64> {
    let line = text.lines().nth(1)?;
    // Filesystem, 1024-blocks, Used, Available, Capacity, Mounted on.
    let available: u64 = line.split_whitespace().nth(3)?.parse().ok()?;
    available.checked_mul(1024)
}

/// Bytes free where `dir` is, or will be, from `df`: on a computer that never recorded there
/// is no `bags/` yet, and its first REC was refused for it (29 Dec).
#[must_use]
pub fn free_bytes(dir: &Path) -> Option<u64> {
    let there = dir.ancestors().find(|d| d.is_dir())?;
    let out = Process::new("df").arg("-Pk").arg(there).output().ok()?;
    free_from_df(&String::from_utf8_lossy(&out.stdout))
}

/// A folder's size in bytes (one level deep and its sub-folders).
#[must_use]
pub fn size_of(dir: &Path) -> u64 {
    std::fs::read_dir(dir)
        .map(|entries| {
            entries
                .filter_map(Result::ok)
                .map(|e| match e.metadata() {
                    Ok(m) if m.is_dir() => size_of(&e.path()),
                    Ok(m) => m.len(),
                    Err(_) => 0,
                })
                .sum()
        })
        .unwrap_or(0)
}

/// May REC start? `free`: bytes free (`None`: unknown, refused: the floor fails closed).
///
/// # Errors
/// Why not, in words for the strip.
pub fn rec_allowed(free: Option<u64>, recording: bool) -> Result<(), String> {
    if recording {
        return Err("already recording: STOP first".into());
    }
    match free {
        None => Err("the disk's free space is unknown: not recording".into()),
        Some(b) if b < FLOOR => Err(format!(
            "{:.1} GB free, under the {:.0} GB floor: copy the bags off first",
            gb(b),
            gb(FLOOR)
        )),
        Some(_) => Ok(()),
    }
}

/// Must a recording end by itself? `free` as last looked at (`None`: not known: it goes on,
/// its time limit holds); `ran`: how long it has recorded.
#[must_use]
pub fn rec_must_end(free: Option<u64>, ran: Duration) -> Option<String> {
    match free {
        Some(b) if b < STOP_FLOOR => Some(format!(
            "STOPPED: {:.1} GB free, under {:.0} GB. Copy the bags off",
            gb(b),
            gb(STOP_FLOOR)
        )),
        _ if ran >= LONGEST => Some(format!(
            "STOPPED after {} h, the longest: REC again to go on",
            LONGEST.as_secs() / 3600
        )),
        _ => None,
    }
}

/// Bytes in GB, to the MB (enough for the strip).
fn gb(bytes: u64) -> f64 {
    f64::from(u32::try_from(bytes / 1_000_000).unwrap_or(u32::MAX)) / 1000.0
}

/// The bag's name: `<place>-<step>` (`record.sh` puts the date in front).
#[must_use]
pub fn bag_name(place: Place, step: Step) -> String {
    format!("{}-{}", place.word(), step.name())
}

/// REC's command, from the repository's root: a mapping drive on ① Map (every raw
/// sensor, checked before and after), else a drive with the lidar.
#[must_use]
pub fn rec_command(place: Place, step: Step) -> (String, Vec<String>) {
    let name = bag_name(place, step);
    let words = if step == Step::Map {
        vec![
            "--mapping".into(),
            "--yes".into(),
            "--no-ssh".into(),
            "--name".into(),
            name.clone(),
            "--note".into(),
            format!(
                "{}, {}: from the web page's record strip",
                place.name(),
                step.name()
            ),
        ]
    } else {
        vec!["--lidar".into(), name]
    };
    ("tools/record.sh".into(), words)
}

/// A pre-roll recorder's command: into `dir/<started>`.
#[must_use]
pub fn preroll_command(kept: Kept, dir: &Path) -> (String, Vec<String>) {
    (
        "tools/record.sh".into(),
        vec![
            "--preroll".into(),
            kept.name().into(),
            dir.display().to_string(),
        ],
    )
}

/// Its snapshot's call.
#[must_use]
pub fn snapshot_command(kept: Kept) -> (String, Vec<String>) {
    (
        "tools/ros.sh".into(),
        vec![
            "ros2".into(),
            "service".into(),
            "call".into(),
            format!("/{}/snapshot", kept.node()),
            "rosbag2_interfaces/srv/Snapshot".into(),
        ],
    )
}

/// The newest bag folder in `bags` named `*_<name>`.
#[must_use]
pub fn newest_bag(bags: &Path, name: &str) -> Option<PathBuf> {
    let suffix = format!("_{name}");
    let mut found: Vec<PathBuf> = std::fs::read_dir(bags)
        .ok()?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| {
            p.is_dir()
                && p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.ends_with(&suffix))
        })
        .collect();
    // record.sh's names start with the date and time: the last is the newest.
    found.sort();
    found.pop()
}

/// The snapshot's closed files: after a snapshot the recorder closes its file and opens the
/// next one (empty), so every `.mcap` but the newest. Sorted by their split number.
#[must_use]
pub fn closed_files(names: &[String]) -> Vec<String> {
    let number = |n: &str| -> Option<u64> {
        n.strip_suffix(".mcap")?
            .rsplit_once('_')
            .and_then(|(_, k)| k.parse().ok())
    };
    let mut files: Vec<(u64, String)> = names
        .iter()
        .filter_map(|n| number(n).map(|k| (k, n.clone())))
        .collect();
    files.sort();
    files.pop();
    files.into_iter().map(|(_, n)| n).collect()
}

/// What the strip shows.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct StripView {
    pub on: bool,
    pub recording: bool,
    pub place: Option<Place>,
    pub step: Option<Step>,
    pub seconds: f64,
    /// The bag's folder, once `record.sh` made it.
    pub bag: Option<String>,
    pub bytes: u64,
    pub free: Option<u64>,
    pub floor: u64,
    pub marks: Vec<Mark>,
    /// Seconds the pre-roll has kept so far (its recorders' age), at most its 60 s.
    pub keeping: Option<f64>,
    pub said: Option<String>,
    /// The last recording: its folder.
    pub last: Option<String>,
}

/// A recording in progress.
#[derive(Debug)]
struct Rec {
    /// The bag's name (`<place>-<step>`, or the Lab's own).
    name: String,
    place: Place,
    step: Step,
    run: Running,
    began: Instant,
    started: String,
    marks: Vec<Mark>,
    bag: Option<PathBuf>,
    /// The newest bag of this name before REC: not this recording's.
    older: Option<PathBuf>,
    stopping: bool,
    /// The pre-roll's snapshots on their way, one per recorder.
    snapshots: Vec<(Kept, Receiver<Result<Answer, String>>)>,
    before: Vec<String>,
}

/// A pre-roll recorder, and its folder.
#[derive(Debug)]
struct Pre {
    kept: Kept,
    run: Running,
    dir: PathBuf,
}

/// The record strip.
#[derive(Debug)]
pub struct Strip {
    on: bool,
    repo: PathBuf,
    rec: Option<Rec>,
    pre: Vec<Pre>,
    pre_since: Option<Instant>,
    free: Option<u64>,
    bytes: u64,
    looked: Option<Instant>,
    /// The disk's look, on its own thread: bytes free, and the bag's size.
    looking: Behind<Look>,
    /// Why the recording was ended by itself, said again once its bag is closed.
    ended_for: Option<String>,
    said: Option<String>,
    last: Option<String>,
    /// MARKs to publish.
    marks_out: Vec<String>,
    record: Vec<String>,
}

/// One look at the disk: bytes free, and a bag's size.
#[derive(Debug)]
struct Look {
    free: Option<u64>,
    bag: Option<(PathBuf, u64)>,
}

impl Strip {
    /// The strip, on with `--places REPO` (its bags in `REPO/bags`).
    #[must_use]
    pub fn new(on: bool, repo: PathBuf) -> Self {
        Self {
            on,
            repo,
            rec: None,
            pre: Vec::new(),
            pre_since: None,
            free: None,
            bytes: 0,
            looked: None,
            looking: Behind::default(),
            ended_for: None,
            said: None,
            last: None,
            marks_out: Vec::new(),
            record: Vec::new(),
        }
    }

    fn bags(&self) -> PathBuf {
        self.repo.join("bags")
    }

    /// The last recording's folder, once it ended.
    #[must_use]
    pub fn last_bag(&self) -> Option<&str> {
        self.last.as_deref()
    }

    /// Recording now.
    #[must_use]
    pub fn recording(&self) -> bool {
        self.rec.is_some()
    }

    /// Start the two pre-roll recorders (`preroll:=` on; the car's page). Their folders:
    /// `bags/.preroll/<kind>/<stamp>`.
    pub fn start_preroll(&mut self, now: Instant, stamp: &str) {
        if !self.on || !self.pre.is_empty() {
            return;
        }
        for kept in Kept::BOTH {
            let parent = self.bags().join(".preroll").join(kept.name());
            let _ = std::fs::create_dir_all(&parent);
            let dir = parent.join(stamp.replace(':', ""));
            let (program, words) = preroll_command(kept, &dir);
            let mut p = Process::new(&program);
            p.args(&words).current_dir(&self.repo);
            match Running::start(p) {
                Ok(run) => self.pre.push(Pre { kept, run, dir }),
                Err(e) => {
                    self.said = Some(format!("the {} pre-roll did not start: {e}", kept.name()))
                }
            }
        }
        self.pre_since = Some(now);
        self.note(format!(
            "{stamp} the pre-roll started: {} MB of the small topics (about 60 s), {} MB of the \
             lidar and cameras (about 10 s)",
            SMALL_CACHE >> 20,
            BIG_CACHE >> 20
        ));
    }

    /// REC.
    pub fn rec(&mut self, place: Place, step: Step, now: Instant, stamp: &str) {
        let command = rec_command(place, step);
        self.rec_with(place, step, bag_name(place, step), command, now, stamp);
    }

    /// REC under its own name, the small topics only (no lidar): the Lab's IMU standing
    /// still and its steering steps (`bags/<time>_<name>`).
    pub fn rec_named(&mut self, place: Place, step: Step, name: &str, now: Instant, stamp: &str) {
        self.rec_with(
            place,
            step,
            name.to_owned(),
            ("tools/record.sh".into(), vec![name.to_owned()]),
            now,
            stamp,
        );
    }

    /// REC with `(program, words)`, its bag named `name`.
    fn rec_with(
        &mut self,
        place: Place,
        step: Step,
        name: String,
        (program, words): (String, Vec<String>),
        now: Instant,
        stamp: &str,
    ) {
        if !self.on {
            return;
        }
        // The last look, 2 s old at most; before the first one, now.
        let free = self.free.or_else(|| free_bytes(&self.bags()));
        if let Err(why) = rec_allowed(free, self.recording()) {
            self.said = Some(why);
            return;
        }
        let _ = std::fs::create_dir_all(self.bags());
        let mut p = Process::new(&program);
        p.args(&words).current_dir(&self.repo);
        let run = match Running::start(p) {
            Ok(run) => run,
            Err(e) => {
                self.said = Some(format!("{program} did not start: {e}"));
                return;
            }
        };
        // The pre-roll: each recorder writes what it holds now.
        let snapshots = self
            .pre
            .iter()
            .map(|pre| {
                let (program, words) = snapshot_command(pre.kept);
                let mut p = Process::new(&program);
                p.args(&words).current_dir(&self.repo);
                (pre.kept, ask(p))
            })
            .collect();
        self.note(format!(
            "{stamp} REC {} {}: {program} {}",
            place.name(),
            step.name(),
            words.join(" ")
        ));
        self.said = Some(format!("recording {name}"));
        self.bytes = 0;
        self.ended_for = None;
        self.rec = Some(Rec {
            place,
            step,
            run,
            began: now,
            started: stamp.to_owned(),
            marks: Vec::new(),
            bag: None,
            older: newest_bag(&self.bags(), &name),
            name,
            stopping: false,
            snapshots,
            before: Vec::new(),
        });
    }

    /// MARK: its words go out on `/system/record/mark` and into `recording.yaml`.
    pub fn mark(&mut self, text: &str, now: Instant, stamp: &str) {
        let Some(r) = self.rec.as_mut() else {
            self.said = Some("MARK: not recording".into());
            return;
        };
        let text: String = text
            .chars()
            .filter(|c| !c.is_control())
            .take(MARK_LEN)
            .collect();
        let text = if text.trim().is_empty() {
            format!("mark {}", r.marks.len() + 1)
        } else {
            text.trim().to_owned()
        };
        let at = now.duration_since(r.began).as_secs_f64();
        r.marks.push(Mark {
            at,
            text: text.clone(),
        });
        self.marks_out
            .push(format!("{} {}: {text}", r.place.name(), r.step.name()));
        self.note(format!("{stamp} MARK at {at:.1} s: {text}"));
    }

    /// STOP: Ctrl-C to the recorder's group.
    pub fn stop(&mut self, stamp: &str) {
        let Some(r) = self.rec.as_mut() else {
            return;
        };
        r.stopping = true;
        let _ = r.run.stop(Signal::Interrupt);
        self.note(format!("{stamp} STOP"));
    }

    /// The MARKs to publish since the last call.
    pub fn take_marks(&mut self) -> Vec<String> {
        std::mem::take(&mut self.marks_out)
    }

    /// The session log's new lines.
    pub fn take_record(&mut self) -> Vec<String> {
        std::mem::take(&mut self.record)
    }

    fn note(&mut self, line: String) {
        self.record.push(line);
    }

    /// Every loop: the disk, the bag's size, the snapshots, the end.
    pub fn step(&mut self, now: Instant, stamp: &str) {
        if !self.on {
            return;
        }
        // A pre-roll recorder that ended by itself (no ROS yet, say): the strip says so.
        let mut gone = Vec::new();
        self.pre.retain_mut(|p| match p.run.ended() {
            Ok(None) => true,
            _ => {
                gone.push(p.kept.name());
                false
            }
        });
        for g in gone {
            self.said = Some(format!(
                "the {g} pre-roll stopped: REC keeps nothing from before"
            ));
        }
        let due = self.looked.is_none_or(|t| now.duration_since(t) >= LOOK);
        if due {
            self.looked = Some(now);
            let bags = self.bags();
            let bag = self.rec.as_ref().and_then(|r| r.bag.clone());
            self.looking.ask(move || Look {
                free: free_bytes(&bags),
                bag: bag.map(|b| {
                    let size = size_of(&b);
                    (b, size)
                }),
            });
        }
        if let Some(look) = self.looking.take() {
            self.free = look.free;
            let bag = self.rec.as_ref().and_then(|r| r.bag.as_ref());
            if let Some((_, size)) = look.bag.filter(|(of, _)| Some(of) == bag) {
                self.bytes = size;
            }
        }
        let over = self
            .rec
            .as_ref()
            .filter(|r| !r.stopping)
            .and_then(|r| rec_must_end(self.free, now.duration_since(r.began)));
        if let Some(why) = over {
            self.stop(stamp);
            self.note(format!("{stamp} {why}"));
            self.said = Some(why.clone());
            self.ended_for = Some(why);
        }
        let Some(r) = self.rec.as_mut() else {
            return;
        };
        let bags = self.repo.join("bags");
        if r.bag.is_none() {
            r.bag = newest_bag(&bags, &r.name).filter(|b| Some(b) != r.older.as_ref());
        }
        // The snapshots answered, and the bag's folder made: move the closed pre-roll files
        // into it.
        let mut answered = Vec::new();
        let ready = r.bag.is_some();
        r.snapshots.retain(|(kept, rx)| match rx.try_recv() {
            _ if !ready => true,
            Ok(a) => {
                answered.push((*kept, a));
                false
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => true,
            Err(std::sync::mpsc::TryRecvError::Disconnected) => false,
        });
        for (kept, answer) in answered {
            let ok = answer.as_ref().is_ok_and(Answer::succeeded);
            let Some(pre) = self.pre.iter().find(|p| p.kept == kept) else {
                continue;
            };
            if !ok {
                self.record.push(format!(
                    "{stamp} the {} pre-roll's snapshot failed",
                    kept.name()
                ));
                continue;
            }
            let Some(target) = r.bag.as_ref().map(|b| b.join("before").join(kept.name())) else {
                continue;
            };
            let names: Vec<String> = std::fs::read_dir(&pre.dir)
                .map(|d| {
                    d.filter_map(Result::ok)
                        .map(|e| e.file_name().to_string_lossy().into_owned())
                        .collect()
                })
                .unwrap_or_default();
            let _ = std::fs::create_dir_all(&target);
            for n in closed_files(&names) {
                if std::fs::rename(pre.dir.join(&n), target.join(&n)).is_ok() {
                    r.before.push(format!("before/{}/{n}", kept.name()));
                }
            }
        }
        let ended = match r.run.ended() {
            Ok(Some(status)) => Some(status.code()),
            Ok(None) => None,
            Err(_) => Some(None),
        };
        let Some(code) = ended else {
            return;
        };
        let Some(r) = self.rec.take() else {
            return;
        };
        let seconds = now.duration_since(r.began).as_secs_f64();
        let tags = Tags {
            place: r.place,
            step: r.step,
            started: r.started.clone(),
            seconds,
            marks: r.marks.clone(),
            before: r.before.clone(),
            stopped: r.stopping,
        };
        let bag = r.bag.clone().or_else(|| newest_bag(&bags, &r.name));
        match &bag {
            Some(b) => {
                let _ = std::fs::write(b.join("recording.yaml"), recording_yaml(&tags));
                self.last = Some(b.display().to_string());
                self.said = Some(format!(
                    "saved {} ({seconds:.0} s, {} marks)",
                    b.display(),
                    tags.marks.len()
                ));
            }
            None => {
                self.said = Some(format!("the recorder ended ({code:?}) with no bag"));
            }
        }
        if let (Some(why), Some(said)) = (self.ended_for.take(), self.said.as_mut()) {
            *said = format!("{why}; {said}");
        }
        self.note(format!(
            "{stamp} the recording ended: {code:?} after {seconds:.0} s"
        ));
    }

    /// What the strip shows.
    #[must_use]
    pub fn view(&self, now: Instant) -> StripView {
        let r = self.rec.as_ref();
        StripView {
            on: self.on,
            recording: r.is_some(),
            place: r.map(|r| r.place),
            step: r.map(|r| r.step),
            seconds: r.map_or(0.0, |r| now.duration_since(r.began).as_secs_f64()),
            bag: r
                .and_then(|r| r.bag.as_ref())
                .map(|b| b.display().to_string()),
            bytes: self.bytes,
            free: self.free,
            floor: FLOOR,
            marks: r.map(|r| r.marks.clone()).unwrap_or_default(),
            keeping: (!self.pre.is_empty())
                .then_some(self.pre_since)
                .flatten()
                .map(|t| now.duration_since(t).as_secs_f64().min(60.0)),
            said: self.said.clone(),
            last: self.last.clone(),
        }
    }

    /// The page is closing: stop every recorder (a bag closed, the pre-roll dropped).
    pub fn shut(&mut self) {
        if let Some(r) = self.rec.as_mut() {
            let _ = r.run.stop(Signal::Interrupt);
        }
        for p in &mut self.pre {
            let _ = p.run.stop(Signal::Interrupt);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_floor_refuses_and_fails_closed() {
        assert!(rec_allowed(Some(FLOOR + 1), false).is_ok());
        assert!(rec_allowed(Some(FLOOR - 1), false)
            .unwrap_err()
            .contains("floor"));
        assert!(rec_allowed(None, false).is_err());
        assert!(rec_allowed(Some(u64::MAX), true)
            .unwrap_err()
            .contains("already"));
    }

    #[test]
    fn a_recording_ends_before_the_disk_is_full_and_after_two_hours() {
        let minute = Duration::from_secs(60);
        assert_eq!(rec_must_end(Some(FLOOR), minute), None);
        assert_eq!(rec_must_end(None, minute), None);
        assert!(rec_must_end(Some(STOP_FLOOR - 1), minute)
            .is_some_and(|w| w.contains("Copy the bags off")));
        assert!(rec_must_end(Some(FLOOR), LONGEST).is_some_and(|w| w.contains("2 h")));
    }

    #[test]
    fn df_reads_on_a_mac_and_linux() {
        let mac = "Filesystem 1024-blocks      Used Available Capacity  Mounted on\n/dev/disk3s5 971350180 500000000 400000000    56%    /System/Volumes/Data\n";
        assert_eq!(free_from_df(mac), Some(400_000_000 * 1024));
        let linux = "Filesystem     1024-blocks     Used Available Capacity Mounted on\n/dev/nvme0n1p1   61255492 31469764  26644372      55% /\n";
        assert_eq!(free_from_df(linux), Some(26_644_372 * 1024));
        assert_eq!(free_from_df("nonsense"), None);
        let new = std::env::temp_dir().join("aav-never-recorded/bags");
        assert!(free_bytes(&new).is_some(), "the first recording's folder");
    }

    #[test]
    fn rec_records_the_lidar_and_a_mapping_drive_on_map() {
        let (p, w) = rec_command(Place::Hall, Step::Test);
        assert_eq!(p, "tools/record.sh");
        assert_eq!(w, vec!["--lidar", "hall-test"]);
        let (_, w) = rec_command(Place::TestTrack, Step::Map);
        assert_eq!(w[0], "--mapping");
        assert!(w.contains(&"test-track-map".to_owned()));
    }

    #[test]
    fn the_snapshot_keeps_every_closed_file() {
        let names: Vec<String> = ["a_0.mcap", "a_2.mcap", "a_1.mcap", "metadata.yaml"]
            .iter()
            .map(|s| (*s).to_owned())
            .collect();
        assert_eq!(closed_files(&names), vec!["a_0.mcap", "a_1.mcap"]);
        assert!(closed_files(&["a_0.mcap".to_owned()]).is_empty());
    }

    #[test]
    fn the_tags_are_yaml() {
        let t = Tags {
            place: Place::TestTrack,
            step: Step::Test,
            started: "2026-12-18T23:10:04Z".into(),
            seconds: 42.04,
            marks: vec![Mark {
                at: 3.25,
                text: "hard stop \"2\"".into(),
            }],
            before: vec!["before/small/x_0.mcap".into()],
            stopped: true,
        };
        let y = recording_yaml(&t);
        let v: serde_json::Value = serde_saphyr::from_str(&y).expect("yaml");
        assert_eq!(v["place"], "test_track");
        assert_eq!(v["step"], "test");
        assert_eq!(v["marks"][0]["text"], "hard stop \"2\"");
        assert_eq!(v["marks"][0]["at"], 3.2);
        assert_eq!(v["before"][0], "before/small/x_0.mcap");
        assert_eq!(v["stopped_by_person"], true);
    }

    #[test]
    fn record_sh_keeps_the_same_sizes() {
        let sh = include_str!("../../../../../../tools/record.sh");
        assert!(sh.contains(&format!("cache=$(({} * 1024 * 1024))", SMALL_CACHE >> 20)));
        assert!(sh.contains(&format!("cache=$(({} * 1024 * 1024))", BIG_CACHE >> 20)));
        for k in Kept::BOTH {
            assert!(sh.contains(&format!("    {})", k.name())));
        }
    }

    #[test]
    fn places_and_steps_read_back() {
        for p in Place::ALL {
            assert_eq!(Place::parse(p.name()), Some(p));
        }
        for s in Step::ALL {
            assert_eq!(Step::parse(s.name()), Some(s));
        }
        assert_eq!(Place::parse("garage"), None);
    }

    #[test]
    fn the_newest_bag_of_a_name() {
        let dir = std::env::temp_dir().join(format!("strip-bags-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        for n in [
            "2026-12-18_100000_hall-test",
            "2026-12-18_120000_hall-test",
            "2026-12-18_130000_lab-watch",
        ] {
            std::fs::create_dir_all(dir.join(n)).expect("dir");
        }
        assert_eq!(
            newest_bag(&dir, "hall-test")
                .and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned())),
            Some("2026-12-18_120000_hall-test".into())
        );
        assert_eq!(newest_bag(&dir, "campus-map"), None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_mark_is_kept_and_sent_only_while_recording() {
        let mut s = Strip::new(true, std::env::temp_dir());
        let now = Instant::now();
        s.mark("x", now, "t");
        assert!(s.take_marks().is_empty());
        assert!(s
            .view(now)
            .said
            .unwrap_or_default()
            .contains("not recording"));
    }
}

//! The Lab's two recordings that end in a fit by themselves (Ben, 19 Dec): one press, a
//! recording, then `car-fit` on it, and a plain verdict. No ROS here: it drives the record
//! strip ([`Strip`]) and ⑤ Process ([`Processing`]) as the page's own presses would.
//!
//! | Run | Starts | Ends | Then |
//! |---|---|---|---|
//! | the IMU standing still | IMU STANDING STILL (`do=imu_still&minutes=N`, [`IMU_MINUTES`] by default) | after N minutes; STOP; anyone driving spoils it (nothing fitted) | car-fit allan, against `imu_yahboom.yaml` |
//! | steering steps | the Lab's STEERING STEPS pressed (`lab.rs`), unless a recording already runs | the steps let go (and the trace's 3 s after) | car-fit lag, the verdict against RUN ALL's turn-arounds |
//!
//! Why 10 minutes: the Allan deviation at an averaging time τ needs many τ-long stretches.
//! The white noise (what the verdict is keyed on) shows at τ from 0.2 s to a few seconds: a
//! minute would do. The bias's part (instability, walk) shows at tens to hundreds of
//! seconds, and needs the recording many times longer than that τ: 10 minutes reads it
//! roughly to about a minute, as a check against Betsi's 2 hours, not a new number.
//!
//! The fit waits for the car to be parked (⑤ Process's rule: standing 10 s, nobody
//! driving), so steering steps are fitted 10 s after the let-go.

use std::time::{Duration, Instant};

use serde::Serialize;

use crate::process::{FitJob, Processing};
use crate::record::{Place, Step, Strip};

/// Minutes the IMU stands still, unless asked otherwise.
pub const IMU_MINUTES: u32 = 10;
/// The most a press may ask.
pub const MOST_MINUTES: u32 = 120;
/// The IMU's recording's name (`bags/<time>_lab-imu-still`).
pub const IMU_BAG: &str = "lab-imu-still";
/// The steering steps' recording's name.
pub const STEER_BAG: &str = "lab-steer";
/// A recorder that ended by itself this soon after the start: it failed.
const STARTING: Duration = Duration::from_secs(5);

/// Which run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    ImuStill,
    Steer,
}

impl Kind {
    fn job(self) -> FitJob {
        match self {
            Self::ImuStill => FitJob::Allan,
            Self::Steer => FitJob::SteerLag,
        }
    }

    fn bag(self) -> &'static str {
        match self {
            Self::ImuStill => IMU_BAG,
            Self::Steer => STEER_BAG,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Phase {
    /// Recording, until then (the IMU), or until the steps are let go.
    Recording(Option<Instant>),
    /// STOP sent: waiting for the bag to close, then for the car to be parked.
    Closing,
    /// car-fit runs on the bag.
    Fitting(String),
}

#[derive(Debug, Clone)]
struct Run {
    kind: Kind,
    phase: Phase,
    began: Instant,
}

/// One finished fit.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Outcome {
    pub bag: String,
    /// The verdict's words (`same: ...`, `fine (0.12 s ...): ...`).
    pub verdict: String,
    /// Every line a person reads (the numbers, the rows, the take line).
    pub lines: Vec<String>,
    pub at: String,
}

/// What the page shows.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RunsView {
    /// The run going on: which, its phase in words, seconds so far, seconds left.
    pub running: Option<(Kind, String, f64, Option<f64>)>,
    pub imu: Option<Outcome>,
    /// This page's steering runs, oldest first.
    pub steer: Vec<Outcome>,
    pub said: Option<String>,
    pub minutes: u32,
}

/// The two runs.
#[derive(Debug, Default)]
pub struct LabRuns {
    run: Option<Run>,
    imu: Option<Outcome>,
    steer: Vec<Outcome>,
    said: Option<String>,
    record: Vec<String>,
}

impl LabRuns {
    /// IMU STANDING STILL: `minutes` of the small topics, then the fit.
    pub fn start_imu(&mut self, minutes: u32, strip: &mut Strip, now: Instant, stamp: &str) {
        let minutes = minutes.clamp(1, MOST_MINUTES);
        if self.run.is_some() || strip.recording() {
            self.said = Some("a recording runs: STOP it first".into());
            return;
        }
        strip.rec_named(Place::Lab, Step::Test, IMU_BAG, now, stamp);
        if !strip.recording() {
            self.said = Some("the recording did not start (the strip says why)".into());
            return;
        }
        self.run = Some(Run {
            kind: Kind::ImuStill,
            phase: Phase::Recording(Some(now + Duration::from_secs(u64::from(minutes) * 60))),
            began: now,
        });
        self.said = Some(format!(
            "the IMU standing still for {minutes} min: nobody touches the car or the stands"
        ));
        self.record
            .push(format!("{stamp} IMU standing still: {minutes} min"));
    }

    /// The Lab's STEERING STEPS were pressed: their recording starts (unless one runs).
    pub fn steer_started(&mut self, strip: &mut Strip, now: Instant, stamp: &str) {
        if self.run.is_some() || strip.recording() {
            return;
        }
        strip.rec_named(Place::Lab, Step::Test, STEER_BAG, now, stamp);
        if strip.recording() {
            self.run = Some(Run {
                kind: Kind::Steer,
                phase: Phase::Recording(None),
                began: now,
            });
            self.said = Some("steering steps: recording".into());
        }
    }

    /// The steering steps' trace ended: the recording stops, the fit follows.
    pub fn steer_ended(&mut self, strip: &mut Strip, stamp: &str) {
        if let Some(r) = self
            .run
            .as_mut()
            .filter(|r| r.kind == Kind::Steer && matches!(r.phase, Phase::Recording(_)))
        {
            strip.stop(stamp);
            r.phase = Phase::Closing;
        }
    }

    /// STOP: the recording ends with nothing fitted; a fit running is stopped.
    pub fn stop(&mut self, strip: &mut Strip, process: &mut Processing, stamp: &str) {
        let Some(r) = self.run.take() else { return };
        match r.phase {
            Phase::Recording(_) | Phase::Closing => strip.stop(stamp),
            Phase::Fitting(_) => process.stop("STOP pressed"),
        }
        self.said = Some("stopped: nothing fitted".into());
        self.record.push(format!("{stamp} lab run stopped"));
    }

    /// Each loop. `driving`: anyone but the steering steps asking for anything.
    pub fn step(
        &mut self,
        strip: &mut Strip,
        process: &mut Processing,
        driving: bool,
        now: Instant,
        stamp: &str,
    ) {
        let Some(r) = self.run.as_mut() else { return };
        match r.phase.clone() {
            Phase::Recording(until) => {
                if r.kind == Kind::ImuStill && driving {
                    strip.stop(stamp);
                    self.run = None;
                    self.said = Some(
                        "spoiled: someone drove while the IMU stood still; nothing fitted, \
                         record again"
                            .into(),
                    );
                    self.record
                        .push(format!("{stamp} IMU standing still spoiled: someone drove"));
                } else if !strip.recording() {
                    // The recorder ended by itself.
                    if now.duration_since(r.began) < STARTING {
                        self.run = None;
                        self.said =
                            Some("the recorder stopped at once (the strip says why)".into());
                    } else {
                        r.phase = Phase::Closing;
                    }
                } else if until.is_some_and(|u| now >= u) {
                    strip.stop(stamp);
                    r.phase = Phase::Closing;
                }
            }
            Phase::Closing => {
                if strip.recording() {
                    return;
                }
                let bag = strip
                    .last_bag()
                    .and_then(|b| std::path::Path::new(b).file_name())
                    .map(|n| n.to_string_lossy().into_owned())
                    .filter(|n| n.ends_with(r.kind.bag()));
                let Some(bag) = bag else {
                    self.run = None;
                    self.said = Some("no bag was written: nothing to fit".into());
                    return;
                };
                if let Err(why) = process.may_run() {
                    self.said = Some(format!("{bag}: the fit waits ({why})"));
                    return;
                }
                process.run(&bag, r.kind.job(), now, stamp);
                if process.busy() {
                    self.said = Some(format!("{bag}: car-fit {} running", r.kind.job().name()));
                    r.phase = Phase::Fitting(bag);
                } else {
                    self.run = None;
                    self.said = Some(format!("{bag}: car-fit did not start"));
                }
            }
            Phase::Fitting(bag) => {
                if process.busy() {
                    return;
                }
                let kind = r.kind;
                self.run = None;
                let lines = process.result(&bag, kind.job()).unwrap_or_default();
                let Some(verdict) = lines
                    .iter()
                    .find_map(|l| l.strip_prefix("# verdict: "))
                    .map(str::to_owned)
                else {
                    self.said = Some(format!(
                        "{bag}: car-fit gave no verdict (⑤ Process shows its lines)"
                    ));
                    return;
                };
                self.record.push(format!("{stamp} {bag}: {verdict}"));
                let outcome = Outcome {
                    bag: bag.clone(),
                    verdict: verdict.clone(),
                    lines,
                    at: stamp.to_owned(),
                };
                match kind {
                    Kind::ImuStill => self.imu = Some(outcome),
                    Kind::Steer => self.steer.push(outcome),
                }
                self.said = Some(format!("{bag}: {verdict}"));
            }
        }
    }

    /// Running now (a recording or its fit).
    #[cfg(test)]
    #[must_use]
    pub fn busy(&self) -> bool {
        self.run.is_some()
    }

    /// The session log's new lines.
    pub fn take_record(&mut self) -> Vec<String> {
        std::mem::take(&mut self.record)
    }

    /// For the checklist: the IMU's verdict, and the steering's (with its run count).
    #[must_use]
    pub fn evidence(&self) -> (Option<String>, Option<String>) {
        let imu = self.imu.as_ref().map(|o| o.verdict.clone());
        let steer = self
            .steer
            .last()
            .map(|o| format!("run {} of 3: {}", self.steer.len(), o.verdict));
        (imu, steer)
    }

    #[must_use]
    pub fn view(&self, now: Instant) -> RunsView {
        RunsView {
            running: self.run.as_ref().map(|r| {
                let (words, left) = match &r.phase {
                    Phase::Recording(until) => (
                        "recording".to_owned(),
                        until.map(|u| u.saturating_duration_since(now).as_secs_f64()),
                    ),
                    Phase::Closing => ("closing the bag".to_owned(), None),
                    Phase::Fitting(b) => (format!("car-fit on {b}"), None),
                };
                (
                    r.kind,
                    words,
                    now.duration_since(r.began).as_secs_f64(),
                    left,
                )
            }),
            imu: self.imu.clone(),
            steer: self.steer.clone(),
            said: self.said.clone(),
            minutes: IMU_MINUTES,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn repo(name: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("lab-runs-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("tools")).expect("dir");
        std::fs::create_dir_all(d.join("bags")).expect("dir");
        d
    }

    #[test]
    fn with_no_recorder_nothing_runs_and_it_says_why() {
        // A repository with no tools/record.sh: the strip can't start, so no run.
        let d = repo("none");
        let mut strip = Strip::new(true, d.clone());
        let mut runs = LabRuns::default();
        let t = Instant::now();
        runs.start_imu(10, &mut strip, t, "s");
        assert!(!runs.busy());
        assert!(runs.view(t).said.is_some());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[cfg(unix)]
    #[test]
    fn a_still_run_records_then_fits_and_a_driver_spoils_it() {
        let d = repo("still");
        // A stand-in recorder: makes its bag, then waits for Ctrl-C.
        let script = d.join("tools/record.sh");
        crate::test_script::write(
            &script,
            "#!/bin/sh\nmkdir -p \"bags/2026-12-20_100000_$1\"\ntrap 'exit 0' INT TERM\nwhile :; do sleep 0.05; done\n",
        );
        let mut strip = Strip::new(true, d.clone());
        let mut process = Processing::new(d.clone());
        let mut runs = LabRuns::default();
        let t = Instant::now();
        // A driver spoils it.
        runs.start_imu(1, &mut strip, t, "s");
        assert!(runs.busy(), "{:?}", runs.view(t).said);
        runs.step(&mut strip, &mut process, true, t, "s");
        assert!(!runs.busy());
        assert!(runs.view(t).said.unwrap_or_default().contains("spoiled"));
        // Wait for that recorder to end.
        for _ in 0..100 {
            strip.step(Instant::now(), "s");
            if !strip.recording() {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        // A whole minute: then it closes the bag and asks for the fit.
        runs.start_imu(1, &mut strip, t, "s");
        assert!(runs.busy());
        let late = t + Duration::from_secs(61);
        runs.step(&mut strip, &mut process, false, late, "s");
        assert!(runs
            .view(late)
            .running
            .is_some_and(|r| r.1 == "closing the bag"));
        for _ in 0..100 {
            strip.step(Instant::now(), "s");
            if !strip.recording() {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        process.step(panel_core::rules::Kind::Sim, Some(0.0), false, late, "s");
        runs.step(&mut strip, &mut process, false, late, "s");
        // car-fit (cargo) starts or not here; either way the run went past the recording.
        let v = runs.view(late);
        assert!(
            v.running
                .as_ref()
                .is_none_or(|r| r.1.starts_with("car-fit")),
            "{v:?}"
        );
        process.stop("test over");
        let _ = std::fs::remove_dir_all(&d);
    }
}

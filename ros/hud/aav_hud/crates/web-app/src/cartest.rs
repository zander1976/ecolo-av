//! `car-test` from the page (the Garage's T6): the whole test on stands, and the hallway's
//! speed tests, started, answered and stopped with buttons. The program is the terminal's
//! own (`tools/car_test.sh`): its questions, its limits, its report. Here it is started,
//! its questions are shown, and a person's press is passed on.
//!
//! ```text
//! browser ──beat, every 0.4 s──▶ this ──touches the beat file──▶ car_test and actuator_test
//!         ◀──the question, its buttons── @ask {json} ◀──────────  watch it: quiet for 2 s,
//!         ──one press──▶ "<id> <answer>" on its stdin ──▶         they stop the car themselves
//! ```
//!
//! | Rule | |
//! |---|---|
//! | Every question is the program's, and needs its own press | an answer names its question; only the question's own words (or a number in its range) are taken; nothing is answered here |
//! | No double tap | a question takes no answer for [`THINK`]: a second tap can't start the next pass |
//! | Where | a virtual car (`--drive`). The real car on stands: only when its launch said so (`--lab`, `--stands`). In the hall: `--hall` |
//! | The page gone, or its WiFi | no beat for [`QUIET`]: Ctrl-C, here and by the programs themselves |
//! | STOP | Ctrl-C to its whole group, from any page: it stops the car and writes its report. Never refused |
//! | Who answers | only the page that started it; every page sees it |
//! | One at a time | and never beside WHO DRIVES ([`crate::drivers`]) |
//!
//! | Route | |
//! |---|---|
//! | `GET /api/cartest` | may it start, what runs, its question, its lines, the last report |
//! | `POST /api/cartest?do=start&test=stands\|hallway&by=<page>[&only=..][&repeats=..]` | start it |
//! | `POST /api/cartest?do=beat&by=<page>` | the person is still here |
//! | `POST /api/cartest?do=answer&by=<page>&id=<question>&say=<answer>` | one press |
//! | `POST /api/cartest?do=stop` | Ctrl-C |

use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    process::Command,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    time::{Duration, Instant},
};

use axum::{
    extract::Request,
    http::{header, HeaderMap, StatusCode, Uri},
    response::{IntoResponse, Response},
    routing::get,
    Router,
};
use ladder_core::process::{Running, Signal};
use panel_core::rules::Kind;
use serde::{Deserialize, Serialize};

use crate::drivers::{value, Which};

/// No beat for this long: the page has gone (`person.py`'s own limit).
const QUIET: Duration = Duration::from_secs(2);
/// A question takes no answer sooner than this after it is asked.
const THINK: Duration = Duration::from_secs(1);
/// After Ctrl-C it stops the car, fits the curves and writes the report.
const TIDY: Duration = Duration::from_secs(90);
/// Its lines kept.
const LINES: usize = 400;
/// The most of a report shown.
const REPORT: usize = 60_000;
/// How a question starts (`person.py`'s MARK).
const MARK: &str = "@ask ";
/// The environment: the beat file (`person.py`'s BEAT).
const BEAT: &str = "AAV_PAGE_BEAT";

/// Which session.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
enum Test {
    /// Phase A: the wheels off the ground.
    Stands,
    /// Phase B: speeding up, coasting, braking and steering in a measured hallway.
    Hallway,
}

/// The parts of the test on stands (`car_test.py`'s GROUPS and STEPS).
const PARTS: [&str; 5] = ["all", "preflight", "steering", "wheel-steps", "faults"];

/// A session as asked for.
#[derive(Debug, Clone, PartialEq)]
struct Asked {
    test: Test,
    /// One of [`PARTS`], for the stands.
    only: &'static str,
    /// Each hallway pass this many times.
    repeats: u8,
}

impl Asked {
    fn from_query(query: &str) -> Result<Self, String> {
        let test = match value(query, "test") {
            Some("stands") => Test::Stands,
            Some("hallway") => Test::Hallway,
            _ => return Err("test=stands or hallway".into()),
        };
        let only = value(query, "only").unwrap_or("all");
        let only = PARTS
            .into_iter()
            .find(|p| *p == only)
            .ok_or("no such part of the test")?;
        let repeats = value(query, "repeats")
            .unwrap_or("3")
            .parse()
            .ok()
            .filter(|n| (1..=5).contains(n))
            .ok_or("each pass 1 to 5 times")?;
        Ok(Self {
            test,
            only,
            repeats,
        })
    }

    fn words(&self) -> &'static str {
        match self.test {
            Test::Stands => "the test on stands",
            Test::Hallway => "the hallway's speed tests",
        }
    }

    /// Its command. The hallway's length isn't given: the program asks for it.
    fn command(&self, virtual_car: bool) -> Vec<String> {
        let mut w = vec!["tools/car_test.sh".to_owned()];
        match self.test {
            Test::Stands => {
                w.push("--stands".into());
                if self.only != "all" {
                    w.extend(["--only".into(), self.only.into()]);
                }
            }
            Test::Hallway => w.extend(["--hallway".into(), format!("--repeats={}", self.repeats)]),
        }
        if virtual_car {
            // The car this page shows; car_test.sh keeps it on this computer.
            w.extend(["--sim".into(), "--attach".into()]);
        }
        w
    }
}

/// One button of a question.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct Button {
    say: String,
    words: String,
    does: String,
}

/// A question, as the program asks it (`person.py`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct Question {
    id: String,
    ask: String,
    /// The word a person types at a terminal to let the car move.
    #[serde(default)]
    confirm: Option<String>,
    #[serde(default)]
    buttons: Vec<Button>,
    /// A number from the first to the second.
    #[serde(default)]
    number: Option<[f64; 2]>,
}

impl Question {
    fn from_line(line: &str) -> Option<Self> {
        serde_json::from_str(line.trim().strip_prefix(MARK)?).ok()
    }

    /// Only its own buttons' words, or a number in its range.
    fn takes(&self, say: &str) -> bool {
        self.buttons.iter().any(|b| b.say == say)
            || self.number.is_some_and(|[least, most]| {
                say.parse::<f64>()
                    .is_ok_and(|n| (least..=most).contains(&n))
            })
    }
}

/// The session that runs.
#[derive(Debug)]
struct Session {
    asked: Asked,
    /// The page that started it: its beats, its answers.
    by: String,
    real: bool,
    began: Instant,
    beat: Instant,
    beat_file: PathBuf,
    question: Option<(Question, Instant)>,
    stopped: Option<(Instant, String)>,
    process: Running,
}

impl Drop for Session {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.beat_file);
    }
}

/// How the last one ended.
#[derive(Debug, Clone, Serialize, PartialEq)]
struct Ended {
    words: String,
    passed: bool,
    how: String,
    folder: Option<String>,
    /// Its `report.md`.
    report: Option<String>,
}

/// Where the page may start it, from its launch's switches.
#[derive(Debug, Clone, Default)]
pub struct Allowed {
    /// The repository: its tools.
    pub repo: Option<PathBuf>,
    /// `--drive`: a virtual car may be driven from the page.
    pub drive: bool,
    /// `--lab` and `--stands`: a person said the real car's wheels are off the ground.
    pub stands: bool,
    /// `--places` and `--hall`: the real car is in the hall.
    pub hall: bool,
}

/// car-test, of this page's own car.
#[derive(Debug)]
pub struct CarTest {
    allowed: Allowed,
    which: Which,
    /// Somebody of [`crate::drivers`] has the car.
    others: Arc<AtomicBool>,
    /// This has it.
    busy: Arc<AtomicBool>,
    now: Option<Session>,
    last: Option<Ended>,
    lines: VecDeque<String>,
}

/// What `GET /api/cartest` says.
#[derive(Debug, Serialize)]
struct View {
    /// Why it may not start, or null: on stands, in the hallway.
    stands_not_now: Option<String>,
    hallway_not_now: Option<String>,
    real: bool,
    running: Option<&'static str>,
    test: Option<Test>,
    /// The page that answers.
    by: Option<String>,
    seconds: f64,
    stopping: bool,
    question: Option<Question>,
    last: Option<Ended>,
    lines: Vec<String>,
}

type Refusal = (StatusCode, String);

impl CarTest {
    /// `others`: true while WHO DRIVES has the car; `busy`: true while this does.
    #[must_use]
    pub fn new(
        allowed: Allowed,
        which: Which,
        others: Arc<AtomicBool>,
        busy: Arc<AtomicBool>,
    ) -> Self {
        Self {
            allowed,
            which,
            others,
            busy,
            now: None,
            last: None,
            lines: VecDeque::new(),
        }
    }

    fn kind(&self) -> Kind {
        *self.which.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn may_start(&self, test: Test) -> Result<&Path, String> {
        let kind = self.kind();
        match (kind, test) {
            (Kind::Sim, _) if !self.allowed.drive => {
                return Err("this page may not drive: drive:=true lets it".into())
            }
            (Kind::Sim, _) => {}
            (Kind::Real | Kind::Stands, Test::Stands) if self.allowed.stands => {}
            (Kind::Real, Test::Stands) => {
                return Err("the car's launch must say it is on stands: \
                            car.launch.py lab:=<folder> stands:=true"
                    .into())
            }
            (Kind::Real, Test::Hallway) if self.allowed.hall => {}
            (Kind::Real, Test::Hallway) => {
                return Err("the car's launch must say it is in the hall: \
                            car.launch.py places:=true hall:=true"
                    .into())
            }
            (kind, _) => return Err(format!("not on {kind}")),
        }
        let Some(repo) = &self.allowed.repo else {
            return Err("this page doesn't know where the tools are: places:=true".into());
        };
        if self.now.is_some() {
            return Err("it runs already".into());
        }
        if self.others.load(Ordering::SeqCst) {
            return Err("somebody drives (the Drive tab): STOP that first".into());
        }
        Ok(repo)
    }

    fn start(&mut self, asked: Asked, by: &str, now: Instant) -> Result<(), String> {
        let repo = self.may_start(asked.test)?.to_path_buf();
        let virtual_car = self.kind() == Kind::Sim;
        let beat_file = std::env::temp_dir().join(format!("aav-car-test-{}", std::process::id()));
        std::fs::write(&beat_file, "").map_err(|e| format!("{}: {e}", beat_file.display()))?;
        let words = asked.command(virtual_car);
        let mut command = Command::new(&words[0]);
        command
            .args(&words[1..])
            .current_dir(repo)
            .env(BEAT, &beat_file)
            .env("PYTHONUNBUFFERED", "1");
        let process =
            Running::start_asking(command).map_err(|e| format!("it did not start: {e}"))?;
        println!("aav_web: car-test: {}", words.join(" "));
        self.lines.clear();
        self.last = None;
        self.busy.store(true, Ordering::SeqCst);
        self.now = Some(Session {
            asked,
            by: by.to_owned(),
            real: !virtual_car,
            began: now,
            beat: now,
            beat_file,
            question: None,
            stopped: None,
            process,
        });
        Ok(())
    }

    fn mine(&mut self, by: &str) -> Result<&mut Session, Refusal> {
        let s = self
            .now
            .as_mut()
            .ok_or((StatusCode::CONFLICT, "nothing runs".to_owned()))?;
        if by.is_empty() || s.by != by {
            return Err((
                StatusCode::CONFLICT,
                "another page started it: only that one answers. STOP works here".into(),
            ));
        }
        Ok(s)
    }

    fn beat(&mut self, by: &str, now: Instant) -> Result<(), Refusal> {
        let s = self.mine(by)?;
        // A beat queued by a stalled WiFi doesn't bring a page back.
        if s.stopped.is_none() && now.saturating_duration_since(s.beat) <= QUIET {
            s.beat = now;
            // Its contents don't matter: a write changes its time.
            let _ = std::fs::write(&s.beat_file, "");
        }
        Ok(())
    }

    fn answer(&mut self, by: &str, id: &str, say: &str, now: Instant) -> Result<(), Refusal> {
        let s = self.mine(by)?;
        let refuse = |why: &str| Err((StatusCode::CONFLICT, why.to_owned()));
        if s.stopped.is_some() {
            return refuse("it is stopping");
        }
        let Some((question, asked)) = &s.question else {
            return refuse("it asks nothing now");
        };
        if question.id != id {
            return refuse("that question is over");
        }
        if now.saturating_duration_since(*asked) < THINK {
            return refuse("read it first: press again");
        }
        if !question.takes(say) {
            return Err((StatusCode::BAD_REQUEST, "not one of its answers".into()));
        }
        s.process
            .answer(&format!("{id} {say}"))
            .map_err(|e| (StatusCode::CONFLICT, format!("it has gone: {e}")))?;
        s.question = None;
        Ok(())
    }

    fn stop(&mut self, why: &str) {
        if let Some(s) = self.now.as_mut().filter(|s| s.stopped.is_none()) {
            s.stopped = Some((Instant::now(), why.to_owned()));
            s.question = None;
            println!("aav_web: car-test: {why}");
            let _ = s.process.stop(Signal::Interrupt);
        }
    }

    /// Reads what it says, stops it when it must, files it once it has ended ([`watch`]).
    fn look(&mut self, now: Instant) {
        let kind = self.kind();
        let gone = self
            .now
            .as_ref()
            .filter(|s| s.stopped.is_none())
            .and_then(|s| {
                if now.saturating_duration_since(s.beat) > QUIET {
                    Some("the page that started it went quiet")
                } else if s.real != (kind != Kind::Sim) {
                    Some("this is another car now")
                } else {
                    None
                }
            });
        if let Some(why) = gone {
            self.stop(why);
        }
        let Some(s) = &mut self.now else { return };
        let mut new: Vec<String> = s.process.new_lines().collect();
        let ended = s.process.ended();
        let over = !matches!(ended, Ok(None));
        if over {
            new.extend(s.process.last_lines(Duration::from_millis(300)));
        }
        for line in new {
            match Question::from_line(&line) {
                Some(q) if s.stopped.is_none() => s.question = Some((q, now)),
                Some(_) => {}
                None => self.lines.push_back(line),
            }
        }
        if over {
            let code = ended.ok().flatten().and_then(|e| e.code());
            let passed = s.stopped.is_none() && code == Some(0);
            let how = match (&s.stopped, code) {
                (Some((_, why)), _) => why.clone(),
                (None, Some(0)) => "passed".into(),
                (None, Some(5)) => "something failed: see the report".into(),
                (None, Some(6)) => "a part of it never ran: see the report".into(),
                _ => "it did not finish: its last lines say why".into(),
            };
            let folder = self.lines.iter().rev().find_map(|l| saved_in(l));
            let report = folder.as_deref().and_then(read_report);
            let words = s.asked.words().to_owned();
            println!("aav_web: car-test: {words}: {how}");
            self.last = Some(Ended {
                words,
                passed,
                how,
                folder,
                report,
            });
            self.now = None;
            self.busy.store(false, Ordering::SeqCst);
        } else if s
            .stopped
            .as_ref()
            .is_some_and(|(at, _)| now.saturating_duration_since(*at) > TIDY)
        {
            let _ = s.process.stop(Signal::Kill);
        }
        let extra = self.lines.len().saturating_sub(LINES);
        self.lines.drain(..extra);
    }

    fn view(&self, now: Instant) -> View {
        let s = self.now.as_ref();
        View {
            stands_not_now: self.may_start(Test::Stands).err(),
            hallway_not_now: self.may_start(Test::Hallway).err(),
            real: self.kind() != Kind::Sim,
            running: s.map(|s| s.asked.words()),
            test: s.map(|s| s.asked.test),
            by: s.map(|s| s.by.clone()),
            seconds: s.map_or(0.0, |s| {
                now.saturating_duration_since(s.began).as_secs_f64()
            }),
            stopping: s.is_some_and(|s| s.stopped.is_some()),
            question: s.and_then(|s| s.question.as_ref().map(|(q, _)| q.clone())),
            last: self.last.clone(),
            lines: self.lines.iter().cloned().collect(),
        }
    }

    /// The page's program ends: so does the test, its car stopped first.
    pub fn close(&mut self) {
        self.stop("the page's program stopped");
        let until = Instant::now() + Duration::from_secs(15);
        while self.now.is_some() && Instant::now() < until {
            self.look(Instant::now());
            std::thread::sleep(Duration::from_millis(50));
        }
    }
}

/// `Saved in <folder> (report.md...)`, its last words.
fn saved_in(line: &str) -> Option<String> {
    let (folder, rest) = line.trim().strip_prefix("Saved in ")?.rsplit_once(" (")?;
    rest.starts_with("report.md").then(|| folder.to_owned())
}

fn read_report(folder: &str) -> Option<String> {
    let mut text = std::fs::read_to_string(Path::new(folder).join("report.md")).ok()?;
    if text.len() > REPORT {
        let end = (0..=REPORT).rev().find(|&i| text.is_char_boundary(i))?;
        text.truncate(end);
        text.push_str("\n\n(cut here: the rest is in the file)");
    }
    Some(text)
}

/// Shared by the routes and [`watch`].
pub type Shared = Arc<Mutex<CarTest>>;

/// Looks after it 10 times a second, page or no page.
pub async fn watch(test: Shared) {
    loop {
        let t = Arc::clone(&test);
        let _ = tokio::task::spawn_blocking(move || {
            t.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .look(Instant::now());
        })
        .await;
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

/// The routes. `ours`: does a write come from this page, and for this page's own car?
pub fn routes(
    test: Shared,
    ours: impl Fn(Option<&str>, &HeaderMap) -> Result<(), String> + Clone + Send + Sync + 'static,
) -> Router {
    let writes = Arc::clone(&test);
    Router::new().route(
        "/api/cartest",
        get(move || {
            let view = test
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .view(Instant::now());
            async move { ([(header::CACHE_CONTROL, "no-store")], axum::Json(view)) }
        })
        .post(move |uri: Uri, request: Request| {
            let answer = ours(uri.query(), request.headers())
                .map_err(|why| (StatusCode::FORBIDDEN, why))
                .and_then(|()| {
                    let mut t = writes.lock().unwrap_or_else(PoisonError::into_inner);
                    press(&mut t, uri.query().unwrap_or(""), Instant::now())
                });
            async move { reply(answer) }
        }),
    )
}

fn press(test: &mut CarTest, query: &str, now: Instant) -> Result<(), Refusal> {
    let by = value(query, "by").unwrap_or("");
    match value(query, "do") {
        Some("stop") => {
            test.stop("stopped by hand");
            Ok(())
        }
        Some("beat") => test.beat(by, now),
        Some("answer") => test.answer(
            by,
            value(query, "id").unwrap_or(""),
            value(query, "say").unwrap_or(""),
            now,
        ),
        Some("start") if by.is_empty() || by.len() > 40 => {
            Err((StatusCode::BAD_REQUEST, "by=<the page>: reload it".into()))
        }
        Some("start") => {
            let asked = Asked::from_query(query).map_err(|w| (StatusCode::BAD_REQUEST, w))?;
            test.start(asked, by, now)
                .map_err(|w| (StatusCode::CONFLICT, w))
        }
        _ => Err((
            StatusCode::BAD_REQUEST,
            "do=start, beat, answer or stop".into(),
        )),
    }
}

fn reply(answer: Result<(), Refusal>) -> Response {
    let (code, text) = match answer {
        Ok(()) => (StatusCode::OK, "{\"ok\":true}".to_owned()),
        Err(refused) => refused,
    };
    (code, [(header::CACHE_CONTROL, "no-store")], text).into_response()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test(kind: Kind, allowed: Allowed) -> CarTest {
        CarTest::new(
            allowed,
            Arc::new(Mutex::new(kind)),
            Arc::default(),
            Arc::default(),
        )
    }

    fn everything(repo: &Path) -> Allowed {
        Allowed {
            repo: Some(repo.to_path_buf()),
            drive: true,
            stands: true,
            hall: true,
        }
    }

    /// A folder whose `tools/car_test.sh` is this script.
    fn repo(name: &str, script: &str) -> PathBuf {
        use std::os::unix::fs::PermissionsExt as _;
        let dir = std::env::temp_dir().join(format!("aav-cartest-{}-{name}", std::process::id()));
        std::fs::create_dir_all(dir.join("tools")).expect("a folder");
        let file = dir.join("tools/car_test.sh");
        std::fs::write(&file, format!("#!/bin/sh\n{script}\n")).expect("a script");
        std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o755)).expect("mode");
        dir
    }

    const ASKS: &str = r#"echo "$@"
trap 'echo stopping the car; exit 3' INT
echo '@ask {"id":"7-1","ask":"Start?","confirm":"hallway","buttons":[{"say":"hallway","words":"YES","does":"go"}]}'
read id say
echo "got $id $say"
[ "$say" = hallway ] && echo MOVING
i=0; while [ $i -lt 100 ]; do sleep 0.05; i=$((i+1)); done"#;

    /// Look until `done`, beating as a page would, or 5 s.
    fn until(t: &mut CarTest, beats: bool, done: impl Fn(&CarTest) -> bool) -> bool {
        let began = Instant::now();
        while began.elapsed() < Duration::from_secs(5) {
            let now = Instant::now();
            if beats {
                let _ = t.beat("me", now);
            }
            t.look(now);
            if done(t) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        false
    }

    fn says(t: &CarTest, words: &str) -> bool {
        t.lines.iter().any(|l| l.contains(words))
    }

    #[test]
    fn the_real_car_needs_its_launchs_word_for_each() {
        let dir = std::env::temp_dir();
        let none = Allowed {
            stands: false,
            hall: false,
            ..everything(&dir)
        };
        let t = test(Kind::Real, none);
        assert!(t.may_start(Test::Stands).unwrap_err().contains("on stands"));
        assert!(t
            .may_start(Test::Hallway)
            .unwrap_err()
            .contains("in the hall"));
        let t = test(
            Kind::Real,
            Allowed {
                hall: false,
                ..everything(&dir)
            },
        );
        assert!(t.may_start(Test::Stands).is_ok() && t.may_start(Test::Hallway).is_err());
        for kind in [Kind::Unknown, Kind::Replay] {
            assert!(test(kind, everything(&dir))
                .may_start(Test::Stands)
                .is_err());
        }
        // On its stands it never drives the hallway.
        assert!(test(Kind::Stands, everything(&dir))
            .may_start(Test::Hallway)
            .is_err());
        let off = Allowed {
            drive: false,
            ..everything(&dir)
        };
        assert!(test(Kind::Sim, off).may_start(Test::Stands).is_err());
    }

    #[test]
    fn the_command_is_the_terminals_and_the_length_is_asked() {
        let hall = Asked::from_query("test=hallway&repeats=2").expect("a hallway");
        assert_eq!(
            hall.command(false),
            ["tools/car_test.sh", "--hallway", "--repeats=2"]
        );
        let stands = Asked::from_query("test=stands&only=faults").expect("the faults");
        assert_eq!(
            stands.command(true).join(" "),
            "tools/car_test.sh --stands --only faults --sim --attach"
        );
        for bad in [
            "test=lot",
            "test=stands&only=--no-manual",
            "test=hallway&repeats=9",
            "",
        ] {
            assert!(Asked::from_query(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn it_moves_only_on_a_press_for_this_question_by_this_page() {
        let dir = repo("asks", ASKS);
        let mut t = test(Kind::Real, everything(&dir));
        let begun = press(&mut t, "do=start&test=hallway&by=me", Instant::now());
        assert!(begun.is_ok(), "{begun:?}");
        assert!(until(&mut t, true, |t| t
            .view(Instant::now())
            .question
            .is_some()));
        let now = Instant::now();
        let later = now + THINK;
        // A double tap, another page, an old question, words that are not its own.
        assert!(t.answer("me", "7-1", "hallway", now).is_err());
        assert!(t.answer("you", "7-1", "hallway", later).is_err());
        assert!(t.answer("me", "6-9", "hallway", later).is_err());
        assert!(t.answer("me", "7-1", "yes", later).is_err());
        assert!(!says(&t, "got"));
        assert!(t.answer("me", "7-1", "hallway", later).is_ok());
        assert!(t.view(later).question.is_none());
        assert!(until(&mut t, true, |t| says(t, "MOVING")));
        assert!(t.busy.load(Ordering::SeqCst));
        assert!(t
            .start(Asked::from_query("test=stands").expect("ok"), "me", now)
            .is_err());
        // STOP from any page: Ctrl-C, and it tidies up itself.
        assert!(press(&mut t, "do=stop", now).is_ok());
        assert!(until(&mut t, true, |t| t.now.is_none()));
        assert!(says(&t, "stopping the car"));
        assert!(!t.busy.load(Ordering::SeqCst));
        assert!(t
            .last
            .as_ref()
            .is_some_and(|l| !l.passed && l.how == "stopped by hand"));
    }

    #[test]
    fn a_page_that_goes_quiet_stops_it_and_a_late_beat_does_not_save_it() {
        let dir = repo("quiet", ASKS);
        let mut t = test(Kind::Sim, everything(&dir));
        let began = Instant::now();
        press(&mut t, "do=start&test=hallway&by=me", began).expect("it starts");
        t.look(began + QUIET / 2);
        assert!(t.now.as_ref().is_some_and(|s| s.stopped.is_none()));
        let late = began + QUIET + Duration::from_millis(50);
        assert!(t.beat("me", late).is_ok());
        t.look(late);
        assert!(t.now.as_ref().is_none_or(|s| s.stopped.is_some()));
        assert!(until(&mut t, true, |t| t.now.is_none()));
        assert!(t.last.as_ref().is_some_and(|l| l.how.contains("quiet")));
    }

    #[test]
    fn the_report_it_saved_is_shown() {
        let dir = repo("report", "");
        std::fs::write(dir.join("report.md"), "# It passed").expect("a report");
        repo(
            "report",
            &format!("echo 'Saved in {} (report.md)'", dir.display()),
        );
        let mut t = test(Kind::Sim, everything(&dir));
        press(&mut t, "do=start&test=stands&by=me", Instant::now()).expect("it starts");
        assert!(until(&mut t, true, |t| t.now.is_none()));
        let last = t.last.expect("it ended");
        assert!(last.passed);
        assert_eq!(last.report.as_deref(), Some("# It passed"));
    }

    #[test]
    fn never_beside_somebody_who_drives() {
        let t = test(Kind::Sim, everything(&std::env::temp_dir()));
        t.others.store(true, Ordering::SeqCst);
        assert!(t
            .may_start(Test::Stands)
            .unwrap_err()
            .contains("somebody drives"));
    }

    #[test]
    fn a_question_reads_as_person_py_writes_it() {
        let q = Question::from_line(
            r#"@ask {"id": "9-2", "ask": "The hallway: metres", "number": [1, 200]}"#,
        )
        .expect("a question");
        assert!(q.takes("12.5") && !q.takes("0.5") && !q.takes("nan") && !q.takes(""));
        assert!(Question::from_line("asks @ask {}").is_none());
    }
}

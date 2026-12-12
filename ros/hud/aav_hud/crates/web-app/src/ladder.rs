//! `--ladder REPO`: the Tests tab, the test ladder's results in the browser (the screens in
//! the browser, DQ8). No ROS.
//!
//! `tools/ladder.py` owns the rules and the progress file; this module asks it, and only
//! while somebody has the tab open. What it may start is decided by `ladder-core`, which has
//! no command that moves a real car.
//!
//! | Route | Gives |
//! |---|---|
//! | `GET /api/ladder` | the rungs with their results, whether Run is on, the run in progress and the last one |
//! | `GET /api/ladder/session?rung=<id>` | that rung's answer: the verdict, the graphs, the steps (`&which=counted`: the run the ladder counts) |
//! | `POST /api/ladder/run?rung=<id>[&test=<name>]` | a run in the simulator, only with `--ladder-run` |
//! | `POST /api/ladder/stop` | stops that run and everything it started |
//!
//! `--ladder-run` is for a laptop beside Ravensim: the car's launch never passes it, and
//! `aav_web` refuses it with `--profile car`.

use std::{
    collections::{HashMap, VecDeque},
    path::{Path, PathBuf},
    sync::{Arc, Mutex, MutexGuard},
    time::{Duration, Instant},
};

use ladder_core::{
    process::{self, Running, Signal},
    show::{run_button, test_button},
    Ladder, RunButton, ToolCommand, Which,
};
use serde_json::{json, Value};

/// How long an answer of the tool's is kept: several browsers then cost one call.
const KEEP: Duration = Duration::from_secs(2);
/// How long the tool may take to answer before the page says so.
const PATIENCE: Duration = Duration::from_secs(20);
/// The run's last lines that are kept for the page.
const LINES: usize = 200;
/// How long a stopped run may tidy up before it is killed: longer than `tools/ladder.py`
/// gives its simulator (`STOP_WAIT`, 60 s), or a slow stop would leave the simulator open.
const TIDY: Duration = Duration::from_secs(70);
/// How long an ended run's last lines may take to arrive (a busy computer).
const LAST_LINES: Duration = Duration::from_millis(500);

/// Why a request isn't answered: the HTTP code and the words.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Refused {
    pub code: u16,
    pub why: String,
}

impl Refused {
    fn new(code: u16, why: impl Into<String>) -> Self {
        Self {
            code,
            why: why.into(),
        }
    }
}

/// An answer of the tool's, and when it came.
#[derive(Debug, Clone)]
struct Kept {
    at: Instant,
    json: Result<Value, String>,
}

impl Kept {
    fn is_fresh(&self) -> bool {
        self.at.elapsed() < KEEP
    }
}

/// The run this page started.
#[derive(Debug)]
struct Run {
    rung: String,
    test: Option<String>,
    began: Instant,
    stopped: Option<Instant>,
    process: Running,
    lines: VecDeque<String>,
}

impl Run {
    fn read(&mut self) {
        self.lines.extend(self.process.new_lines());
        let extra = self.lines.len().saturating_sub(LINES);
        self.lines.drain(..extra);
    }

    /// Once it has ended: every line it printed, the last ones too.
    fn read_to_end(&mut self) {
        let last = self.process.last_lines(LAST_LINES);
        self.lines.extend(last);
        self.read();
    }

    fn refused(&mut self) -> bool {
        self.read();
        let last = self.lines.iter().rfind(|l| !l.trim().is_empty());
        last.is_some_and(|l| l.starts_with("REFUSED"))
    }
}

/// How the last run ended.
#[derive(Debug, Clone)]
struct Ended {
    rung: String,
    test: Option<String>,
    words: String,
    lines: Vec<String>,
}

#[derive(Debug, Default)]
struct Runs {
    now: Option<Run>,
    last: Option<Ended>,
}

impl Runs {
    /// Read the run's new lines, and file it once it has ended.
    fn look(&mut self) {
        let Some(run) = &mut self.now else { return };
        run.read();
        if run.stopped.is_some_and(|at| at.elapsed() > TIDY) {
            // It had its time to tidy up. An error here: the group has already gone.
            let _ = run.process.stop(Signal::Kill);
        }
        let ended = match run.process.ended() {
            Ok(None) => return,
            Ok(Some(status)) => Ok(status),
            Err(why) => Err(why),
        };
        // Its exit can be seen before its last line (REFUSED, say) has been read.
        run.read_to_end();
        let words = match ended {
            Ok(_) if run.stopped.is_some() => "stopped".to_owned(),
            Ok(status) if status.success() => "finished: passed".to_owned(),
            // The tool says REFUSED when it never started: that is no result at all.
            Ok(_) if run.refused() => "did not run".to_owned(),
            Ok(status) => format!("finished: not passed ({status})"),
            Err(why) => format!("lost: {why}"),
        };
        run.read();
        self.last = self.now.take().map(|run| Ended {
            rung: run.rung,
            test: run.test,
            words,
            lines: run.lines.into(),
        });
    }
}

/// The Tests tab's side of the server.
#[derive(Debug)]
pub struct Tests {
    root: PathBuf,
    may_run: bool,
    table: Mutex<Option<Kept>>,
    sessions: Mutex<HashMap<(String, bool), Kept>>,
    runs: Mutex<Runs>,
}

impl Tests {
    /// The ladder of the repository at `root`.
    ///
    /// # Errors
    ///
    /// No `tools/ladder.py` there.
    pub fn open(root: &Path, may_run: bool) -> Result<Self, String> {
        if !root.join(ladder_core::command::TOOL).is_file() {
            return Err(format!(
                "--ladder {}: no {} there; give the repository's folder",
                root.display(),
                ladder_core::command::TOOL
            ));
        }
        Ok(Self {
            root: root.to_owned(),
            may_run,
            table: Mutex::default(),
            sessions: Mutex::default(),
            runs: Mutex::default(),
        })
    }

    /// `GET /api/ladder`.
    #[must_use]
    pub fn state(&self) -> Value {
        let table = self.table();
        let (now, last) = {
            let mut runs = lock(&self.runs);
            runs.look();
            (
                runs.now.as_ref().map(|r| {
                    json!({"rung": r.rung, "test": r.test, "seconds": r.began.elapsed().as_secs(),
                           "stopping": r.stopped.is_some(), "lines": r.lines})
                }),
                runs.last.as_ref().map(
                    |l| json!({"rung": l.rung, "test": l.test, "words": l.words, "lines": l.lines}),
                ),
            )
        };
        let (ladder, problem) = match table {
            Ok(json) => (json, None),
            Err(why) => (Value::Null, Some(why)),
        };
        let parsed = parse(&ladder);
        let busy = busy(
            parsed.as_ref(),
            now.as_ref().and_then(|r| r["rung"].as_str()),
        );
        // Why a rung's Run is off, by rung; a rung that isn't here can run.
        let off: HashMap<String, String> = parsed
            .iter()
            .flat_map(|l| &l.rungs)
            .filter_map(|r| match run_button(r, busy.as_deref()) {
                RunButton::Ready(_) => None,
                RunButton::Off(why) => Some((r.id.clone(), why.to_string())),
            })
            .collect();
        json!({"ladder": ladder, "problem": problem, "may_run": self.may_run, "off": off,
               "running": now, "last": last})
    }

    /// `GET /api/ladder/session?rung=<id>`.
    ///
    /// # Errors
    ///
    /// A rung the ladder hasn't got, or the tool's own trouble.
    pub fn session(&self, query: Option<&str>) -> Result<Value, Refused> {
        let id = value(query, "rung").ok_or_else(|| Refused::new(400, "rung=<its id>"))?;
        let counted = value(query, "which") == Some("counted");
        let ladder = self.ladder()?;
        let rung = ladder
            .rung(id)
            .ok_or_else(|| Refused::new(404, "the ladder has no such rung"))?;
        let mut sessions = lock(&self.sessions);
        let key = (id.to_owned(), counted);
        if let Some(kept) = sessions.get(&key).filter(|k| k.is_fresh()) {
            return kept.json.clone().map_err(|why| Refused::new(502, why));
        }
        let which = if counted {
            Which::Recorded
        } else {
            Which::Newest
        };
        let json = self.ask(&ToolCommand::session(rung, which));
        sessions.insert(
            key,
            Kept {
                at: Instant::now(),
                json: json.clone(),
            },
        );
        json.map_err(|why| Refused::new(502, why))
    }

    /// `POST /api/ladder/run?rung=<id>[&test=<name>]`: start it in the simulator.
    ///
    /// # Errors
    ///
    /// Run is off here, the rung or test isn't there, or `ladder-core` says not now.
    pub fn run(&self, query: Option<&str>) -> Result<(), Refused> {
        if !self.may_run {
            return Err(Refused::new(
                403,
                "the Tests tab is read only here: aav_web --ladder-run adds Run, on a laptop beside Ravensim",
            ));
        }
        let id = value(query, "rung").ok_or_else(|| Refused::new(400, "rung=<its id>"))?;
        let ladder = self.ladder()?;
        let rung = ladder
            .rung(id)
            .ok_or_else(|| Refused::new(404, "the ladder has no such rung"))?;
        let mut runs = lock(&self.runs);
        runs.look();
        let busy = busy(Some(&ladder), runs.now.as_ref().map(|r| r.rung.as_str()));
        let test = value(query, "test");
        let button = match test {
            None => run_button(rung, busy.as_deref()),
            Some(name) => {
                let test = rung
                    .test(name)
                    .ok_or_else(|| Refused::new(404, "the rung has no such test"))?;
                test_button(rung, test, busy.as_deref())
            }
        };
        let command = match button {
            RunButton::Ready(command) => command,
            RunButton::Off(why) => return Err(Refused::new(409, why.to_string())),
        };
        let process = Running::start(command.process(&self.root))
            .map_err(|why| Refused::new(502, format!("it did not start: {why}")))?;
        runs.now = Some(Run {
            rung: id.to_owned(),
            test: test.map(str::to_owned),
            began: Instant::now(),
            stopped: None,
            process,
            lines: VecDeque::from([command.line()]),
        });
        Ok(())
    }

    /// `POST /api/ladder/stop`: this page's own run, by its process group.
    ///
    /// # Errors
    ///
    /// Run is off here, or nothing of this page's runs.
    pub fn stop(&self) -> Result<(), Refused> {
        if !self.may_run {
            return Err(Refused::new(403, "the Tests tab is read only here"));
        }
        let mut runs = lock(&self.runs);
        runs.look();
        let run = runs
            .now
            .as_mut()
            .ok_or_else(|| Refused::new(409, "nothing is running from this page"))?;
        run.stopped.get_or_insert_with(Instant::now);
        run.process
            .stop(Signal::Terminate)
            .map_err(|why| Refused::new(502, why.to_string()))
    }

    /// The tool's table, at most [`KEEP`] old.
    fn table(&self) -> Result<Value, String> {
        let mut table = lock(&self.table);
        if let Some(kept) = table.as_ref().filter(|k| k.is_fresh()) {
            return kept.json.clone();
        }
        let json = self.ask(&ToolCommand::table()).and_then(|json| {
            Ladder::parse(&json.to_string())
                .map(|_| json)
                .map_err(|why| why.to_string())
        });
        *table = Some(Kept {
            at: Instant::now(),
            json: json.clone(),
        });
        json
    }

    fn ladder(&self) -> Result<Ladder, Refused> {
        let table = self.table().map_err(|why| Refused::new(502, why))?;
        parse(&table).ok_or_else(|| Refused::new(502, "the ladder does not read"))
    }

    /// One short call of the tool, its JSON with the home folder as `~`.
    fn ask(&self, command: &ToolCommand) -> Result<Value, String> {
        let answer = process::ask(command.process(&self.root))
            .recv_timeout(PATIENCE)
            .map_err(|_| format!("{} did not answer", command.line()))??;
        if !answer.succeeded() {
            let why = answer.stderr.trim().lines().last().unwrap_or_default();
            return Err(format!("{}: {why}", command.line()));
        }
        let mut json = serde_json::from_str(&answer.stdout)
            .map_err(|why| format!("{}: {why}", command.line()))?;
        if let Ok(home) = std::env::var("HOME") {
            hide_home(&mut json, &home);
        }
        Ok(json)
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|p| p.into_inner())
}

fn parse(ladder: &Value) -> Option<Ladder> {
    Ladder::parse(&ladder.to_string()).ok()
}

/// The rung something is busy with: this page's run, or a suite somebody else started.
fn busy(ladder: Option<&Ladder>, own: Option<&str>) -> Option<String> {
    own.map(str::to_owned).or_else(|| {
        let live = ladder?.live.as_ref()?;
        live.state.is_going().then(|| match &live.rung {
            Some(rung) => rung.id.clone(),
            None => "the whole ladder".to_owned(),
        })
    })
}

/// `name`'s value in a query: plain names only, as the ladder's ids and tests are.
fn value<'a>(query: Option<&'a str>, name: &str) -> Option<&'a str> {
    query?
        .split('&')
        .filter_map(|pair| pair.split_once('='))
        .find(|(key, _)| *key == name)
        .map(|(_, value)| value)
        .filter(|v| {
            !v.is_empty()
                && !v.starts_with('-')
                && v.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
        })
}

/// Whose computer it is isn't the page's business.
fn hide_home(json: &mut Value, home: &str) {
    match json {
        Value::String(text) if home.len() > 1 && text.contains(home) => {
            *text = text.replace(home, "~");
        }
        Value::Array(items) => items.iter_mut().for_each(|v| hide_home(v, home)),
        Value::Object(fields) => fields.values_mut().for_each(|v| hide_home(v, home)),
        _ => {}
    }
}

/// The Tests tab's routes; without `--ladder` there are none, and the page says so.
pub fn routes(
    tests: Option<Arc<Tests>>,
    same_origin: fn(Option<&str>, Option<&str>) -> bool,
) -> axum::Router {
    use axum::{
        http::{header, HeaderMap, StatusCode, Uri},
        response::{IntoResponse, Response},
        routing::{get, post},
        Router,
    };

    /// The tool is a program: its answer is waited for off the server's own threads.
    async fn reply(work: impl FnOnce() -> Result<Value, Refused> + Send + 'static) -> Response {
        let answer = tokio::task::spawn_blocking(work)
            .await
            .unwrap_or_else(|why| Err(Refused::new(500, why.to_string())));
        let (code, body) = match answer {
            Ok(json) => (200, json),
            Err(no) => (no.code, json!({"error": no.why})),
        };
        (
            StatusCode::from_u16(code).unwrap_or(StatusCode::INTERNAL_SERVER_ERROR),
            [(header::CACHE_CONTROL, "no-store")],
            axum::Json(body),
        )
            .into_response()
    }

    let Some(tests) = tests else {
        return Router::new();
    };
    let own_page = move |headers: &HeaderMap| {
        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
        if same_origin(h(header::HOST), h(header::ORIGIN)) {
            Ok(())
        } else {
            Err(Refused::new(
                403,
                "the Tests tab works only from its own page",
            ))
        }
    };
    let (session, run, stop) = (Arc::clone(&tests), Arc::clone(&tests), Arc::clone(&tests));
    Router::new()
        .route(
            "/api/ladder",
            get(move || {
                let tests = Arc::clone(&tests);
                reply(move || Ok(tests.state()))
            }),
        )
        .route(
            "/api/ladder/session",
            get(move |uri: Uri| {
                let tests = Arc::clone(&session);
                reply(move || tests.session(uri.query()))
            }),
        )
        .route(
            "/api/ladder/run",
            post(move |uri: Uri, headers: HeaderMap| {
                let (tests, own) = (Arc::clone(&run), own_page(&headers));
                reply(move || {
                    own.and_then(|()| tests.run(uri.query()))
                        .map(|()| json!({"ok": true}))
                })
            }),
        )
        .route(
            "/api/ladder/stop",
            post(move |headers: HeaderMap| {
                let (tests, own) = (Arc::clone(&stop), own_page(&headers));
                reply(move || {
                    own.and_then(|()| tests.stop())
                        .map(|()| json!({"ok": true}))
                })
            }),
        )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A repository whose `tools/ladder.py` prints the kept table and answers; its `run`
    /// writes down what it was asked, and goes on until it is stopped.
    fn repo(name: &str) -> PathBuf {
        let root =
            std::env::temp_dir().join(format!("aav-web-ladder-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(root.join("tools")).expect("a folder");
        let kept = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../aav_dev_window/crates/ladder-core/tests");
        let script = format!(
            "import sys, time, pathlib\n\
             kept = pathlib.Path({kept:?})\n\
             a = sys.argv[1:]\n\
             if a == ['--json']:\n    print((kept / 'ladder.json').read_text())\n\
             elif a[0] == 'session':\n    print((kept / 'session-stands.json').read_text())\n\
             elif a[0] == 'run':\n    pathlib.Path('asked').write_text(' '.join(a))\n    print('a line', flush=True)\n    time.sleep(60)\n\
             else:\n    sys.exit(2)\n"
        );
        std::fs::write(root.join("tools/ladder.py"), script).expect("a script");
        root
    }

    fn until(mut done: impl FnMut() -> bool) -> bool {
        let began = Instant::now();
        while began.elapsed() < Duration::from_secs(10) {
            if done() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        false
    }

    #[test]
    fn it_needs_the_repository() {
        let why = Tests::open(Path::new("/nowhere"), false).expect_err("no ladder there");
        assert!(why.contains("tools/ladder.py"), "{why}");
    }

    #[test]
    fn the_results_show_and_nothing_runs_without_the_switch() {
        let root = repo("read");
        let tests = Tests::open(&root, false).expect("a ladder");
        let state = tests.state();
        assert_eq!(state["problem"], Value::Null);
        assert_eq!(state["may_run"], false);
        assert_eq!(state["ladder"]["rungs"][0]["id"], "stands");
        let session = tests.session(Some("rung=stands")).expect("an answer");
        assert!(session["steps"].is_array());
        for query in ["rung=stands", "rung=stands&test=preflight"] {
            assert_eq!(tests.run(Some(query)).expect_err("read only").code, 403);
        }
        assert_eq!(tests.stop().expect_err("read only").code, 403);
        assert!(!root.join("asked").exists());
    }

    #[test]
    fn only_the_ladders_own_names_are_asked_for() {
        let tests = Tests::open(&repo("names"), true).expect("a ladder");
        for (query, code) in [
            (None, 400),
            (Some("rung="), 400),
            (Some("rung=--car"), 400),
            (Some("rung=a%20b"), 400),
            (Some("rung=../x"), 400),
            (Some("rung=nope"), 404),
        ] {
            assert_eq!(
                tests.run(query).expect_err("refused").code,
                code,
                "{query:?}"
            );
            assert_eq!(tests.session(query).expect_err("refused").code, code);
        }
        let no_test = tests.run(Some("rung=stands&test=nope"));
        assert_eq!(no_test.expect_err("refused").code, 404);
    }

    #[test]
    fn one_run_at_a_time_in_the_simulator_and_stop_ends_it() {
        let root = repo("run");
        let tests = Tests::open(&root, true).expect("a ladder");
        tests.run(Some("rung=stands")).expect("it starts");
        assert!(until(|| {
            tests.state()["running"]["lines"]
                .as_array()
                .is_some_and(|l| l.iter().any(|x| x == "a line"))
        }));
        let asked = std::fs::read_to_string(root.join("asked")).expect("what it was asked");
        assert_eq!(asked, "run stands");
        assert_eq!(tests.run(Some("rung=stands")).expect_err("busy").code, 409);
        tests.stop().expect("it stops");
        assert!(until(|| tests.state()["running"].is_null()));
        assert_eq!(tests.state()["last"]["words"], "stopped");
        assert_eq!(tests.stop().expect_err("nothing runs").code, 409);
    }

    #[test]
    fn a_run_the_tool_refused_is_no_result() {
        let mut process = std::process::Command::new("sh");
        process.args(["-c", "echo 'REFUSED: too busy'; exit 2"]);
        let mut runs = Runs {
            now: Some(Run {
                rung: "stands".into(),
                test: None,
                began: Instant::now(),
                stopped: None,
                process: Running::start(process).expect("a shell"),
                lines: VecDeque::new(),
            }),
            last: None,
        };
        assert!(until(|| {
            runs.look();
            runs.last.is_some()
        }));
        assert_eq!(runs.last.expect("ended").words, "did not run");
    }

    #[test]
    fn the_home_folder_is_not_told() {
        let mut json = json!({"a": ["/home/someone/aav-tests/x"], "b": 3});
        hide_home(&mut json, "/home/someone");
        assert_eq!(json, json!({"a": ["~/aav-tests/x"], "b": 3}));
    }
}

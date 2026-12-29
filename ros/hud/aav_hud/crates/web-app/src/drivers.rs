//! WHO DRIVES (the Garage, step 4; Ben, 28 Dec: "the test just attaches the characteristic
//! driver and goes nuts"): one list of drivers for a virtual car, picked on the Drive tab.
//! Each is a program that already exists, with its own rules; here it is started, watched,
//! judged and stopped.
//!
//! | [`Recipe`] | The driver | Its slot (twist_mux) |
//! |---|---|---|
//! | `pattern` | `aav_scripted`: speed up, hold, slow down (`tools/drive_pattern.py`) | 50 |
//! | `metres` | the same, so many metres by the wheels alone: no GPS | 50 |
//! | `turn` | `aav_drive_to_point`'s wheels_driver: ahead and to the side, by the wheels alone | 50 |
//! | `point` | `aav_drive_to_point`: straight to a place, by where it thinks it is | 25 |
//! | `map` | our navigator: plans a way, stops for things (`tools/go_there.py`) | 20 |
//! | `test` | `aav_actuator_tests`: how it speeds up, coasts, brakes, turns | 60 |
//!
//! | Rule | |
//! |---|---|
//! | **A virtual car only** | refused unless `/system/source` says SIM, twice: here, and by each program (`--sim`, or this file's `--local`) |
//! | One at a time | the last one must have let go first |
//! | A person beats it | the joystick, the RC and the keyboard outrank every slot above |
//! | STOP, or the car's source changing | Ctrl-C: each program slows the car and lets go. Still there after [`TIDY`]: killed, and twist_mux stops hearing it |
//! | It always lets go | the program ends, so its slot is empty: that is PUT BACK |
//!
//! | Route | |
//! |---|---|
//! | `GET /api/drivers` | the list, what runs, its lines, how the last one ended |
//! | `POST /api/drivers?do=start&driver=..&<numbers>` | start one |
//! | `POST /api/drivers?do=stop` | stop it |
//! | `POST /api/drivers?do=pad&name=<computer>` | whose controller drives this car (empty: nobody's; [`pads`]) |

use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    process::Command,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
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
use serde::Serialize;

use crate::pads;

/// Which car this is, as the feed last heard it.
pub type Which = Arc<Mutex<Kind>>;

/// How long a stopped driver has to slow the car down and let go: longer than
/// `tools/one_goal.py` takes to give up.
const TIDY: Duration = Duration::from_secs(20);
/// Its lines kept.
const LINES: usize = 60;
/// How long an ended one's last lines may take to arrive.
const LAST_LINES: Duration = Duration::from_millis(300);

/// A number a driver takes, with its limits.
#[derive(Debug, Clone, Copy, Serialize)]
struct Field {
    name: &'static str,
    words: &'static str,
    least: f64,
    most: f64,
    usual: f64,
}

const fn field(name: &'static str, words: &'static str, [least, usual, most]: [f64; 3]) -> Field {
    Field {
        name,
        words,
        least,
        most,
        usual,
    }
}

/// A driver as the page lists it.
#[derive(Debug, Clone, Copy, Serialize)]
struct Offer {
    driver: &'static str,
    words: &'static str,
    /// What it uses to know where it is.
    by: &'static str,
    fields: &'static [Field],
    /// The tests it can run; empty: it isn't a test.
    tests: &'static [(&'static str, &'static str)],
}

const SPEED: Field = field(
    "speed",
    "speed, m/s (the car's own limit still holds)",
    [0.2, 1.0, 3.0],
);

/// Every driver, in the page's order.
const OFFERS: [Offer; 6] = [
    Offer {
        driver: "pattern",
        words: "A pattern: speed up, hold, slow down",
        by: "nothing: it goes straight",
        fields: &[
            SPEED,
            field("up", "speed up for, s", [1.0, 5.0, 20.0]),
            field("hold", "hold for, s", [0.0, 10.0, 60.0]),
            field("down", "slow down for, s", [1.0, 5.0, 20.0]),
        ],
        tests: &[],
    },
    Offer {
        driver: "metres",
        words: "Straight, so many metres",
        by: "the wheels only (dead reckoning)",
        fields: &[SPEED, field("metres", "metres", [1.0, 10.0, 100.0])],
        tests: &[],
    },
    Offer {
        driver: "turn",
        words: "Ahead and to the side, by the wheels",
        by: "the wheels and the gyro only (dead reckoning)",
        fields: &[
            SPEED,
            field("ahead", "metres ahead", [2.0, 10.0, 40.0]),
            field("left", "metres to the left (- right)", [-30.0, 5.0, 30.0]),
        ],
        tests: &[],
    },
    Offer {
        driver: "point",
        words: "To a point, in a straight line",
        by: "GPS, IMU and wheels together",
        fields: &[
            SPEED,
            field("ahead", "metres ahead", [3.0, 20.0, 150.0]),
            field("left", "metres to the left (- right)", [-50.0, 0.0, 50.0]),
        ],
        tests: &[],
    },
    Offer {
        driver: "map",
        words: "The map: plan a way, stop for things",
        by: "everything, the lidar and the map too",
        fields: &[
            field("ahead", "metres ahead (- behind)", [-150.0, 30.0, 150.0]),
            field("left", "metres to the left (- right)", [-150.0, 0.0, 150.0]),
        ],
        tests: &[],
    },
    Offer {
        driver: "test",
        words: "A test: how does this car move?",
        by: "nothing: it measures",
        fields: &[],
        tests: &[
            ("speed-up", "how hard it speeds up"),
            ("coast", "how it slows by itself"),
            ("brake", "how far it takes to stop"),
            ("straight", "does it go straight?"),
            ("circles", "how tight it turns"),
            ("hold", "does it hold a speed?"),
        ],
    },
];

/// Whether the list has `name`: a driver, or `test:` and one of its tests (`docs/jobs.yaml`).
#[cfg(test)]
pub fn offers(name: &str) -> bool {
    match name.split_once(':') {
        Some((driver, test)) => OFFERS
            .iter()
            .any(|o| o.driver == driver && o.tests.iter().any(|(t, _)| *t == test)),
        None => OFFERS
            .iter()
            .any(|o| o.driver == name && o.tests.is_empty()),
    }
}

/// A driver with its numbers, all within their limits.
#[derive(Debug, Clone, PartialEq)]
enum Recipe {
    Pattern {
        speed: f64,
        up: f64,
        hold: f64,
        down: f64,
    },
    Metres {
        speed: f64,
        metres: f64,
    },
    Turn {
        speed: f64,
        ahead: f64,
        left: f64,
    },
    Point {
        speed: f64,
        ahead: f64,
        left: f64,
    },
    Map {
        ahead: f64,
        left: f64,
    },
    Test(&'static str),
}

/// The value of `name` in a query.
pub fn value<'q>(query: &'q str, name: &str) -> Option<&'q str> {
    query
        .split('&')
        .filter_map(|pair| pair.split_once('='))
        .find_map(|(k, v)| (k == name).then_some(v))
}

impl Recipe {
    /// From the page's query, every number checked.
    fn from_query(query: &str) -> Result<Self, String> {
        let name = value(query, "driver").unwrap_or("");
        let offer = OFFERS
            .iter()
            .find(|o| o.driver == name)
            .ok_or("no such driver")?;
        let number = |field: &str| -> Result<f64, String> {
            let f = offer
                .fields
                .iter()
                .find(|f| f.name == field)
                .ok_or("no such number")?;
            let given = value(query, field).unwrap_or("");
            match given.parse::<f64>() {
                Ok(n) if (f.least..=f.most).contains(&n) => Ok(n),
                _ => Err(format!("{}: from {} to {}", f.words, f.least, f.most)),
            }
        };
        Ok(match offer.driver {
            "pattern" => Self::Pattern {
                speed: number("speed")?,
                up: number("up")?,
                hold: number("hold")?,
                down: number("down")?,
            },
            "metres" => Self::Metres {
                speed: number("speed")?,
                metres: number("metres")?,
            },
            "turn" => Self::Turn {
                speed: number("speed")?,
                ahead: number("ahead")?,
                left: number("left")?,
            },
            "point" => Self::Point {
                speed: number("speed")?,
                ahead: number("ahead")?,
                left: number("left")?,
            },
            "map" => {
                let (ahead, left) = (number("ahead")?, number("left")?);
                if f64::hypot(ahead, left) < 3.0 {
                    return Err("at least 3 m away".into());
                }
                Self::Map { ahead, left }
            }
            _ => {
                let test = value(query, "test").unwrap_or("");
                let found = offer.tests.iter().find(|(name, _)| *name == test);
                Self::Test(found.ok_or("no such test")?.0)
            }
        })
    }

    /// Its words on the page and in the log.
    fn words(&self) -> String {
        match self {
            Self::Pattern { speed, hold, .. } => {
                format!("a pattern to {speed} m/s, held {hold} s")
            }
            Self::Metres { speed, metres } => {
                format!("{metres} m straight by the wheels, {speed} m/s")
            }
            Self::Turn { ahead, left, .. } => {
                format!("by the wheels to {ahead} m ahead, {left} m left")
            }
            Self::Point { ahead, left, .. } => {
                format!("straight to a point {ahead} m ahead, {left} m left")
            }
            Self::Map { ahead, left } => {
                format!("by the map to {ahead} m ahead, {left} m left")
            }
            Self::Test(name) => format!("the {name} test"),
        }
    }

    /// The command, in the repository's folder. Every one stays on this computer.
    fn command(&self) -> Vec<String> {
        let strings = |w: &[&str]| w.iter().map(|s| (*s).to_owned()).collect::<Vec<_>>();
        let python = |tool: &str| strings(&["tools/ros.sh", "--local", "python3", tool]);
        match self {
            Self::Pattern {
                speed,
                up,
                hold,
                down,
            } => {
                let mut w = python("tools/drive_pattern.py");
                w.extend([
                    format!("--speed={speed:.2}"),
                    format!("--up={up:.2}"),
                    format!("--hold={hold:.2}"),
                    format!("--down={down:.2}"),
                ]);
                w
            }
            Self::Metres { speed, metres } => {
                let mut w = python("tools/drive_pattern.py");
                w.extend([
                    format!("--speed={speed:.2}"),
                    format!("--metres={metres:.2}"),
                ]);
                w
            }
            Self::Turn { speed, ahead, left } | Self::Point { speed, ahead, left } => {
                let mut w = strings(&["tools/drive_to_point.sh", "--sim"]);
                if matches!(self, Self::Turn { .. }) {
                    w.push("--wheels".into());
                }
                w.push(format!("--ahead={ahead:.2}"));
                w.push(format!("--left={left:.2}"));
                w.push(format!("--speed={speed:.2}"));
                w
            }
            Self::Map { ahead, left } => {
                let mut w = python("tools/go_there.py");
                w.push(format!("--ahead={ahead:.2}"));
                w.push(format!("--left={left:.2}"));
                w
            }
            Self::Test(name) => strings(&["tools/actuator_test.sh", name, "--sim"]),
        }
    }
}

/// The driver that has the car.
#[derive(Debug)]
struct Driving {
    recipe: Recipe,
    began: Instant,
    /// When it was told to stop, and why.
    stopped: Option<(Instant, String)>,
    process: Running,
}

/// How the last one ended.
#[derive(Debug, Clone, Serialize, PartialEq)]
struct Ended {
    words: String,
    passed: bool,
    how: String,
}

/// The drivers of this page's own car.
#[derive(Debug)]
pub struct Drivers {
    /// The repository: its tools. `None`: the page may not drive.
    repo: Option<PathBuf>,
    which: Which,
    pads: pads::Shared,
    /// One of these has the car, for [`crate::cartest`]; and it has it.
    busy: Arc<AtomicBool>,
    car_test: Arc<AtomicBool>,
    now: Option<Driving>,
    last: Option<Ended>,
    lines: VecDeque<String>,
}

/// What `GET /api/drivers` says.
#[derive(Debug, Serialize)]
struct View {
    offers: &'static [Offer],
    /// Why none may start, or null.
    not_now: Option<String>,
    running: Option<String>,
    seconds: f64,
    stopping: bool,
    last: Option<Ended>,
    lines: Vec<String>,
    /// The controllers this car may pick; null: it takes none from the network.
    pads: Option<pads::View>,
}

impl Drivers {
    /// `repo`: where the tools are, with `--drive` and `--places`.
    #[must_use]
    pub fn new(repo: Option<PathBuf>, which: Which, pads: pads::Shared) -> Self {
        Self {
            repo,
            which,
            pads,
            busy: Arc::default(),
            car_test: Arc::default(),
            now: None,
            last: None,
            lines: VecDeque::new(),
        }
    }

    /// Never beside `car-test`: `busy` is true while a driver has the car, `car_test`
    /// while that has it.
    #[must_use]
    pub fn beside(mut self, busy: Arc<AtomicBool>, car_test: Arc<AtomicBool>) -> Self {
        self.busy = busy;
        self.car_test = car_test;
        self
    }

    fn is_virtual(&self) -> bool {
        *self.which.lock().unwrap_or_else(|p| p.into_inner()) == Kind::Sim
    }

    fn may_start(&self) -> Result<&Path, String> {
        let Some(repo) = &self.repo else {
            return Err("this page may not drive: aav_web --drive --places adds it".into());
        };
        if !self.is_virtual() {
            return Err("only a virtual car takes a driver from this list".into());
        }
        if self.now.is_some() {
            return Err("somebody drives already: STOP first".into());
        }
        if self.car_test.load(Ordering::SeqCst) {
            return Err("car-test runs (the Tests tab): STOP it first".into());
        }
        Ok(repo)
    }

    fn start(&mut self, recipe: Recipe) -> Result<(), String> {
        let repo = self.may_start()?;
        let words = recipe.command();
        let mut command = Command::new(&words[0]);
        command.args(&words[1..]).current_dir(repo);
        let process = Running::start(command).map_err(|e| format!("it did not start: {e}"))?;
        println!("aav_web: who drives: {}", recipe.words());
        self.lines.clear();
        self.busy.store(true, Ordering::SeqCst);
        self.now = Some(Driving {
            recipe,
            began: Instant::now(),
            stopped: None,
            process,
        });
        Ok(())
    }

    fn stop(&mut self, why: &str) {
        if let Some(d) = self.now.as_mut().filter(|d| d.stopped.is_none()) {
            d.stopped = Some((Instant::now(), why.to_owned()));
            let _ = d.process.stop(Signal::Interrupt);
        }
    }

    /// Reads what it says, ends it when it must, and files it once it has ended. Called
    /// by [`watch`], page or no page.
    fn look(&mut self) {
        if self.now.is_some() && !self.is_virtual() {
            self.stop("this is not a virtual car any more");
        }
        let Some(d) = &mut self.now else { return };
        self.lines.extend(d.process.new_lines());
        let ended = d.process.ended();
        if ended.is_err() || matches!(ended, Ok(Some(_))) {
            self.lines.extend(d.process.last_lines(LAST_LINES));
            let code = ended.ok().flatten().and_then(|s| s.code());
            let passed = d.stopped.is_none() && code == Some(0);
            let how = match &d.stopped {
                Some((_, why)) => why.clone(),
                None if passed => "done".into(),
                None => "it did not finish: its last lines say why".into(),
            };
            let words = d.recipe.words();
            println!("aav_web: who drives: {words}: {how}");
            self.last = Some(Ended { words, passed, how });
            self.now = None;
            self.busy.store(false, Ordering::SeqCst);
        } else if d
            .stopped
            .as_ref()
            .is_some_and(|(at, _)| at.elapsed() > TIDY)
        {
            let _ = d.process.stop(Signal::Kill);
        }
        let extra = self.lines.len().saturating_sub(LINES);
        self.lines.drain(..extra);
    }

    fn view(&self) -> View {
        View {
            offers: &OFFERS,
            not_now: self.may_start().err(),
            running: self.now.as_ref().map(|d| d.recipe.words()),
            seconds: self
                .now
                .as_ref()
                .map_or(0.0, |d| d.began.elapsed().as_secs_f64()),
            stopping: self.now.as_ref().is_some_and(|d| d.stopped.is_some()),
            last: self.last.clone(),
            lines: self.lines.iter().cloned().collect(),
            pads: self
                .pads
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .view(Instant::now()),
        }
    }

    /// The page goes: the driver must too.
    pub fn close(&mut self) {
        self.stop("the page's program stopped");
        let until = Instant::now() + TIDY;
        while self.now.is_some() && Instant::now() < until {
            self.look();
            std::thread::sleep(Duration::from_millis(50));
        }
        if let Some(d) = &mut self.now {
            let _ = d.process.stop(Signal::Kill);
        }
    }
}

/// Shared by the routes and [`watch`].
pub type Shared = Arc<Mutex<Drivers>>;

/// Looks after the driver 5 times a second, whether or not a page is open.
pub async fn watch(drivers: Shared) {
    loop {
        let d = Arc::clone(&drivers);
        let _ = tokio::task::spawn_blocking(move || {
            d.lock().unwrap_or_else(|p| p.into_inner()).look();
        })
        .await;
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
}

/// The routes. `ours`: does a write (its query, its headers) come from this page, and for
/// this page's own car?
pub fn routes(
    drivers: Shared,
    ours: impl Fn(Option<&str>, &HeaderMap) -> Result<(), String> + Clone + Send + Sync + 'static,
) -> Router {
    let writes = Arc::clone(&drivers);
    Router::new().route(
        "/api/drivers",
        get(move || {
            let view = drivers.lock().unwrap_or_else(|p| p.into_inner()).view();
            async move { ([(header::CACHE_CONTROL, "no-store")], axum::Json(view)) }
        })
        .post(move |uri: Uri, request: Request| {
            let answer = ours(uri.query(), request.headers())
                .map_err(|why| (StatusCode::FORBIDDEN, why))
                .and_then(|()| {
                    let mut d = writes.lock().unwrap_or_else(|p| p.into_inner());
                    press(&mut d, uri.query().unwrap_or(""))
                });
            async move { reply(answer) }
        }),
    )
}

fn press(drivers: &mut Drivers, query: &str) -> Result<(), (StatusCode, String)> {
    match value(query, "do") {
        Some("stop") => {
            drivers.stop("stopped by hand");
            Ok(())
        }
        Some("start") => {
            let recipe = Recipe::from_query(query).map_err(|w| (StatusCode::BAD_REQUEST, w))?;
            drivers.start(recipe).map_err(|w| (StatusCode::CONFLICT, w))
        }
        Some("pad") if drivers.is_virtual() => {
            let mut pads = drivers.pads.lock().unwrap_or_else(|p| p.into_inner());
            pads.pick(value(query, "name").unwrap_or(""), Instant::now())
                .map_err(|w| (StatusCode::CONFLICT, w))
        }
        Some("pad") => Err((StatusCode::CONFLICT, "only a virtual car".into())),
        _ => Err((StatusCode::BAD_REQUEST, "do=start, stop or pad".into())),
    }
}

fn reply(answer: Result<(), (StatusCode, String)>) -> Response {
    let (code, text) = match answer {
        Ok(()) => (StatusCode::OK, "{\"ok\":true}".to_owned()),
        Err(refused) => refused,
    };
    (code, [(header::CACHE_CONTROL, "no-store")], text).into_response()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn which(kind: Kind) -> Which {
        Arc::new(Mutex::new(kind))
    }

    fn recipe(query: &str) -> Result<Recipe, String> {
        Recipe::from_query(query)
    }

    #[test]
    fn a_pattern_goes_to_its_tool_with_its_numbers() {
        let r = recipe("do=start&driver=pattern&speed=1.5&up=5&hold=10&down=3").expect("fine");
        assert_eq!(
            r.command().join(" "),
            "tools/ros.sh --local python3 tools/drive_pattern.py --speed=1.50 --up=5.00 \
             --hold=10.00 --down=3.00"
        );
    }

    #[test]
    fn a_turn_by_the_wheels_never_asks_for_the_gps_driver() {
        let numbers = "speed=0.5&ahead=10&left=-5";
        let words = |driver: &str| {
            recipe(&format!("driver={driver}&{numbers}"))
                .expect("fine")
                .command()
                .join(" ")
        };
        assert_eq!(
            words("turn"),
            "tools/drive_to_point.sh --sim --wheels --ahead=10.00 --left=-5.00 --speed=0.50"
        );
        assert!(!words("point").contains("--wheels"));
    }

    #[test]
    fn every_number_has_limits_and_nothing_else_gets_through() {
        for bad in [
            "",
            "driver=rocket",
            "driver=pattern&speed=9&up=5&hold=1&down=5",
            "driver=pattern&speed=1&up=0&hold=1&down=5",
            "driver=pattern&speed=NaN&up=5&hold=1&down=5",
            "driver=point&speed=1&ahead=20",
            "driver=map&ahead=1&left=1",
            "driver=test&test=steer-sweep;rm",
            "driver=test",
        ] {
            assert!(recipe(bad).is_err(), "{bad}");
        }
        assert_eq!(recipe("driver=test&test=brake"), Ok(Recipe::Test("brake")));
    }

    #[test]
    fn every_offer_starts_as_it_stands_and_stays_on_this_computer() {
        for offer in &OFFERS {
            let mut query = format!("driver={}", offer.driver);
            for f in offer.fields {
                assert!((f.least..=f.most).contains(&f.usual), "{}", f.name);
                query += &format!("&{}={}", f.name, f.usual);
            }
            if let Some((test, _)) = offer.tests.first() {
                query += &format!("&test={test}");
            }
            let words = recipe(&query).expect("its own usual numbers").command();
            assert!(
                words.iter().any(|w| w == "--local" || w == "--sim"),
                "{words:?}"
            );
            for tool in words.iter().filter(|w| w.starts_with("tools/")) {
                let tool = Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../../../../..")
                    .join(tool);
                assert!(tool.is_file(), "{}", tool.display());
            }
        }
    }

    #[test]
    fn only_a_virtual_car_takes_one() {
        let here = Some(std::env::temp_dir());
        for kind in [
            Kind::Real,
            Kind::Stands,
            Kind::Unknown,
            Kind::Replay,
            Kind::Bench,
        ] {
            let mut d = Drivers::new(here.clone(), which(kind), pads::Shared::default());
            assert!(d.start(Recipe::Test("brake")).is_err(), "{kind:?}");
        }
        assert!(
            Drivers::new(None, which(Kind::Sim), pads::Shared::default())
                .may_start()
                .is_err()
        );
        assert!(
            Drivers::new(here, which(Kind::Sim), pads::Shared::default())
                .may_start()
                .is_ok()
        );
    }

    /// A driver that is really `sh -c words`.
    fn pretend(d: &mut Drivers, recipe: Recipe, words: &str) {
        let mut c = Command::new("sh");
        c.args(["-c", words]);
        d.now = Some(Driving {
            recipe,
            began: Instant::now(),
            stopped: None,
            process: Running::start(c).expect("sh"),
        });
    }

    fn end(d: &mut Drivers) -> Ended {
        let until = Instant::now() + Duration::from_secs(5);
        while d.now.is_some() {
            assert!(Instant::now() < until, "it never ended");
            d.look();
            std::thread::sleep(Duration::from_millis(20));
        }
        d.last.clone().expect("how it ended")
    }

    #[test]
    fn done_is_what_its_tool_says() {
        let mut d = Drivers::new(Some(".".into()), which(Kind::Sim), pads::Shared::default());
        pretend(&mut d, Recipe::Test("brake"), "echo PASS");
        assert!(end(&mut d).passed);
        assert_eq!(d.lines, ["PASS"]);
        pretend(&mut d, Recipe::Test("brake"), "exit 3");
        assert!(!end(&mut d).passed);
    }

    #[test]
    fn a_controller_is_picked_on_a_virtual_car_only() {
        let car = which(Kind::Sim);
        let pads = pads::Shared::default();
        let mut d = Drivers::new(Some(".".into()), Arc::clone(&car), Arc::clone(&pads));
        assert!(press(&mut d, "do=pad&name=lab").is_err(), "no pad_link");
        let there = vec!["lab".to_owned()];
        pads.lock()
            .expect("the pads")
            .hear(String::new(), there, Instant::now());
        assert_eq!(press(&mut d, "do=pad&name=lab"), Ok(()));
        *car.lock().expect("the car") = Kind::Real;
        assert!(press(&mut d, "do=pad&name=lab").is_err());
    }

    #[test]
    fn it_lets_go_when_told_and_when_the_car_is_not_virtual_any_more() {
        let car = which(Kind::Sim);
        let mut d = Drivers::new(Some(".".into()), Arc::clone(&car), pads::Shared::default());
        let slow = "trap 'echo letting go; exit 1' INT; while :; do sleep 0.05; done";
        pretend(&mut d, Recipe::Test("brake"), slow);
        std::thread::sleep(Duration::from_millis(200));
        assert!(d.may_start().is_err(), "one at a time");
        d.stop("stopped by hand");
        let ended = end(&mut d);
        assert!(!ended.passed && ended.how == "stopped by hand");
        assert!(d.lines.iter().any(|l| l == "letting go"));
        pretend(&mut d, Recipe::Test("brake"), slow);
        std::thread::sleep(Duration::from_millis(200));
        *car.lock().expect("the car") = Kind::Real;
        assert!(end(&mut d).how.contains("not a virtual car"));
    }
}

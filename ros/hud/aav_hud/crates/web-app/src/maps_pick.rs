//! Which place's maps the car runs on (TODO T4): picked by a person on the Places tab, and
//! held against what each node says it really loaded. No ROS here: `maps_pick_ros` listens.
//!
//! ```text
//!  a person picks ─▶ may it? (standing, nobody driving, not armed, no goal, no job)
//!                 ─▶ the pick is written ─▶ the car's programs start again, all of them
//!                 ─▶ car.launch.py place:=page gives every node that place's maps
//!                 ─▶ each node says what it loaded ─▶ this page: OK, or red
//! ```
//!
//! Starting again is the point: no node can keep the old map, every goal is gone, and the car
//! has to find itself (NDT TRACKING) before a program may drive. The bridge hears no command
//! meanwhile, so the car brakes and is no longer armed.
//!
//! | [`Restart`] | Where | How |
//! |---|---|---|
//! | `systemd` | the car | the pick's file, then `systemctl --user restart aav-car` |
//! | `garage:<port>:<car>` | a virtual car | the Garage starts it again in that place's world |
//! | none | started some other way | refused, or the pick waits for the next start |
//!
//! | Route | |
//! |---|---|
//! | `GET /api/places/maps` | the places and what each has and lacks, this start's place, asked against loaded, whether a pick is allowed now |
//! | `POST /api/places/maps?do=pick&place=<id>[&x=&y=&yaw=]` | pick (m, m, rad: where the car stands on that map) |

use std::{
    collections::BTreeMap,
    io::{Read as _, Write as _},
    net::TcpStream,
    path::{Path, PathBuf},
    process::Command,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use axum::{
    http::{header, HeaderMap, StatusCode, Uri},
    response::IntoResponse,
    routing::get,
    Router,
};
use panel_core::rules::Kind;
use serde::{Deserialize, Serialize};

use crate::process::{PARKED_FOR, PARKED_SPEED};

/// A virtual car stands this long before its place may change: nothing heavy can roll.
const SIM_STILL: Duration = Duration::from_secs(2);
/// A node that hasn't said its map this long after the start is missing one: NDT's tiles and
/// a whole campus take 10 s and more.
const LOADED_WITHIN: Duration = Duration::from_secs(60);
/// The navigator says its step twice a second: older, it isn't running.
const GOAL_FRESH: Duration = Duration::from_secs(2);
/// The places on the disk are looked at again this often.
const LIST_EVERY: Duration = Duration::from_secs(10);
/// A start again that hasn't ended this program after this long didn't happen.
const RESTART_WITHIN: Duration = Duration::from_secs(60);
/// The tool that knows the places' folders, in the repository.
const TOOL: &str = "ros/bringup/aav_description/aav_description/place.py";
/// The car's programs, as systemd knows them (`tools/systemd/aav-car.service`).
const SERVICE: &str = "aav-car";

/// How this car's programs are started again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Restart {
    /// The car's own service.
    Systemd,
    /// The Garage on this computer, and the car's number there.
    Garage {
        /// The Garage's port.
        port: u16,
        /// The car's number.
        car: u8,
    },
    /// Nobody here can.
    ByHand,
}

impl Restart {
    /// `systemd`, `garage:<port>:<car>`; anything else is by hand.
    fn parse(s: &str) -> Self {
        let mut parts = s.split(':');
        match (parts.next(), parts.next(), parts.next()) {
            (Some("systemd"), None, None) => Self::Systemd,
            (Some("garage"), Some(port), Some(car)) => match (port.parse(), car.parse()) {
                (Ok(port), Ok(car)) => Self::Garage { port, car },
                _ => Self::ByHand,
            },
            _ => Self::ByHand,
        }
    }
}

/// What the launch gave the nodes (`--place`, from `place.py`'s `for_the_page`).
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
pub struct Given {
    /// The place; empty: nobody picked one.
    pub id: String,
    /// `page`, `hand`, `world` or `none`.
    pub how: String,
    /// Maps a person typed, which win over the place's.
    #[serde(default)]
    pub by_hand: Vec<String>,
    #[serde(default)]
    restart: String,
    /// The folder of maps.
    #[serde(default)]
    maps: PathBuf,
    /// The kind, and the file or folder given to the nodes of it.
    #[serde(default)]
    pub asked: BTreeMap<String, String>,
}

impl Given {
    /// Reads `--place`.
    ///
    /// # Errors
    ///
    /// It isn't `place.py`'s JSON.
    pub fn parse(text: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(text)
    }
}

/// What a node said it loaded (`/system/maps_loaded`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Loaded {
    pub node: String,
    pub path: String,
    /// What was in it, or why it couldn't be used.
    pub what: String,
    pub ok: bool,
}

/// A kind of map: asked for against loaded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Verdict {
    /// Every node of it has the one asked for.
    Ok,
    /// Asked for, not said yet, and the start is young.
    Waiting,
    /// Asked for, and nobody said it: that node has no map.
    Missing,
    /// A node has another one, or couldn't use it.
    Wrong,
    /// A node has one nobody asked for.
    NotAsked,
}

/// One row on the page.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Row {
    pub kind: String,
    pub words: &'static str,
    pub asked: Option<String>,
    pub loaded: Vec<Loaded>,
    pub verdict: Verdict,
}

fn words(kind: &str) -> &'static str {
    match kind {
        "ndt" => "Where am I (NDT's lidar map)",
        "occupancy" => "The walls (the planner's map)",
        "amcl" => "The check on NDT (AMCL's map)",
        "lanes" => "Lanes and stop lines",
        "scene" => "The empty room",
        _ => "Another map",
    }
}

/// Links followed (`maps/campus/chunks` is one), so one map under two names is one map.
fn real(path: &str) -> PathBuf {
    std::fs::canonicalize(path).unwrap_or_else(|_| PathBuf::from(path))
}

/// Asked against loaded, `since` the start.
#[must_use]
pub fn judge(
    asked: &BTreeMap<String, String>,
    loaded: &BTreeMap<(String, String), Loaded>,
    since: Duration,
) -> Vec<Row> {
    let mut kinds: Vec<&String> = asked
        .keys()
        .chain(loaded.keys().map(|(kind, _)| kind))
        .collect();
    kinds.sort_unstable();
    kinds.dedup();
    kinds
        .into_iter()
        .map(|kind| {
            let said: Vec<Loaded> = loaded
                .iter()
                .filter(|((k, _), _)| k == kind)
                .map(|(_, l)| l.clone())
                .collect();
            let want = asked.get(kind);
            let verdict = match want {
                None => Verdict::NotAsked,
                Some(_) if said.is_empty() && since < LOADED_WITHIN => Verdict::Waiting,
                Some(_) if said.is_empty() => Verdict::Missing,
                Some(w) if said.iter().all(|l| l.ok && real(&l.path) == real(w)) => Verdict::Ok,
                Some(_) => Verdict::Wrong,
            };
            Row {
                kind: kind.clone(),
                words: words(kind),
                asked: want.cloned(),
                loaded: said,
                verdict,
            }
        })
        .collect()
}

/// What the feed knows of the car this moment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Moment {
    pub kind: Kind,
    /// m/s, while fresh.
    pub speed: Option<f64>,
    /// Anybody sending, or the mux passing anything but zero.
    pub driving: bool,
    /// The bridge's word, while fresh; silence is no bridge, and then nothing can drive.
    pub armed: Option<bool>,
    /// A recording, a bake or another job of this page.
    pub working: bool,
}

/// Has the car stood long enough to change its maps?
#[derive(Debug, Clone, Default)]
pub struct Still {
    since: Option<Instant>,
}

impl Still {
    /// Each loop of the feed.
    ///
    /// # Errors
    ///
    /// Why not now, in words.
    pub fn update(&mut self, m: Moment, now: Instant) -> Result<(), String> {
        let moving = match m.speed {
            None => Some("its speed is unknown: it must be known to stand still"),
            Some(v) if v.is_nan() || v.abs() >= PARKED_SPEED => Some("the car is moving"),
            Some(_) if m.driving => Some("someone is driving"),
            Some(_) => None,
        };
        if let Some(why) = moving {
            self.since = None;
            return Err(why.into());
        }
        let since = *self.since.get_or_insert(now);
        if m.armed == Some(true) && m.kind != Kind::Sim {
            return Err("the car is armed: disarm it first (pixi run arm off)".into());
        }
        if m.working {
            return Err("a recording or another job runs: let it end first".into());
        }
        let need = match m.kind {
            Kind::Sim | Kind::Bench => SIM_STILL,
            Kind::Replay => return Err("a recording plays: there is no car to start again".into()),
            Kind::Real | Kind::Stands | Kind::Unknown => PARKED_FOR,
        };
        let stood = now.saturating_duration_since(since);
        if stood < need {
            return Err(format!(
                "standing {} s of {}",
                stood.as_secs(),
                need.as_secs()
            ));
        }
        Ok(())
    }
}

/// The feed's word on [`Still`].
pub type Gate = Arc<Mutex<Result<(), String>>>;

/// Before the feed has judged: no.
#[must_use]
pub fn gate() -> Gate {
    Arc::new(Mutex::new(Err("not judged yet".into())))
}

/// The Places tab's maps, shared by the routes and `maps_pick_ros`.
#[derive(Debug)]
pub struct Picker {
    given: Option<Given>,
    repo: PathBuf,
    /// Where the pick is kept (`place.py`'s `pick_file`).
    file: Option<PathBuf>,
    began: Instant,
    loaded: BTreeMap<(String, String), Loaded>,
    /// The navigator's step, and when it said it.
    goal: Option<(String, Instant)>,
    gate: Gate,
    list: Option<(Instant, serde_json::Value)>,
    restarting: Option<Instant>,
    said: String,
}

/// Shared.
pub type Shared = Arc<Mutex<Picker>>;

/// What the page shows.
#[derive(Debug, Serialize)]
pub struct View {
    /// This start's place; empty: nobody picked one.
    id: String,
    how: String,
    by_hand: Vec<String>,
    rows: Vec<Row>,
    /// Something is wrong: red, on every place's page.
    wrong: bool,
    /// May a place be picked now; why not.
    can: bool,
    why: String,
    /// It starts again now.
    restarting: bool,
    said: String,
    places: serde_json::Value,
}

/// A pick, as the page sends it.
#[derive(Debug, Clone, PartialEq)]
pub struct Pick {
    place: String,
    start: [f64; 3],
}

impl Pick {
    /// `do=pick&place=<id>[&x=&y=&yaw=]`.
    ///
    /// # Errors
    ///
    /// What is wrong with it.
    pub fn from_query(query: &str) -> Result<Self, String> {
        let value = |key: &str| {
            query
                .split('&')
                .find_map(|pair| pair.strip_prefix(key)?.strip_prefix('='))
        };
        if value("do") != Some("pick") {
            return Err("do=pick".into());
        }
        let place = value("place")
            .and_then(crate::places::plain)
            .ok_or("place: letters, digits, - and _")?
            .to_owned();
        let mut start = [0.0; 3];
        for (slot, key) in start.iter_mut().zip(["x", "y", "yaw"]) {
            if let Some(text) = value(key).filter(|t| !t.is_empty()) {
                *slot = text
                    .parse()
                    .ok()
                    .filter(|v: &f64| v.is_finite() && v.abs() < 100_000.0)
                    .ok_or_else(|| format!("{key}: a number"))?;
            }
        }
        Ok(Self { place, start })
    }
}

/// The virtual world that is this place, for the Garage.
fn world_of(place: &str) -> Option<&'static str> {
    match place {
        "campus" => Some("campus"),
        "lot" => Some("test_lot"),
        _ => None,
    }
}

impl Picker {
    /// `given`: `--place`; `repo`: `--places`; `run`: the computer's run folder.
    #[must_use]
    pub fn new(
        given: Option<Given>,
        repo: PathBuf,
        run: Option<PathBuf>,
        gate: Gate,
        now: Instant,
    ) -> Self {
        Self {
            given,
            repo,
            file: run.map(|r| r.join("aav").join("place.json")),
            began: now,
            loaded: BTreeMap::new(),
            goal: None,
            gate,
            list: None,
            restarting: None,
            said: String::new(),
        }
    }

    /// A node said which map it has.
    pub fn hear(&mut self, kind: String, loaded: Loaded) {
        self.loaded.insert((kind, loaded.node.clone()), loaded);
    }

    /// The navigator said its step.
    pub fn hear_goal(&mut self, step: String, now: Instant) {
        self.goal = Some((step, now));
    }

    fn restarting(&self, now: Instant) -> bool {
        self.restarting
            .is_some_and(|at| now.saturating_duration_since(at) < RESTART_WITHIN)
    }

    /// May a place be picked now?
    ///
    /// # Errors
    ///
    /// Why not, in words.
    fn may(&self, now: Instant) -> Result<&Given, String> {
        let given = self
            .given
            .as_ref()
            .ok_or("this car was started without its places (places:=true)")?;
        if self.restarting(now) {
            return Err("it is starting again: wait".into());
        }
        if let Some((step, at)) = &self.goal {
            if step != "idle" && now.saturating_duration_since(*at) <= GOAL_FRESH {
                return Err(format!("a goal is running ({step}): stop it first"));
            }
        }
        self.gate
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .clone()?;
        Ok(given)
    }

    /// The places on the disk, looked at at most every [`LIST_EVERY`].
    fn places(&mut self, now: Instant) -> serde_json::Value {
        if let Some((at, list)) = &self.list {
            if now.saturating_duration_since(*at) < LIST_EVERY {
                return list.clone();
            }
        }
        let maps = self.given.as_ref().map(|g| g.maps.clone());
        let list = maps.map_or_else(|| serde_json::json!([]), |m| listed(&self.repo, &m));
        self.list = Some((now, list.clone()));
        list
    }

    /// For the page.
    pub fn view(&mut self, now: Instant) -> View {
        let places = self.places(now);
        let may = self.may(now).map(|_| ());
        let given = self.given.clone().unwrap_or_default();
        let rows = judge(
            &given.asked,
            &self.loaded,
            now.saturating_duration_since(self.began),
        );
        View {
            wrong: rows.iter().any(|r| {
                matches!(
                    r.verdict,
                    Verdict::Missing | Verdict::Wrong | Verdict::NotAsked
                )
            }),
            rows,
            id: given.id,
            how: given.how,
            by_hand: given.by_hand,
            can: may.is_ok(),
            why: may.err().unwrap_or_default(),
            restarting: self.restarting(now),
            said: self.said.clone(),
            places,
        }
    }

    /// A person's pick: judged, kept, and the car's programs started again.
    ///
    /// # Errors
    ///
    /// Why not, in words; nothing has changed then.
    pub fn pick(&mut self, pick: &Pick, now: Instant) -> Result<(), String> {
        let restart = Restart::parse(&self.may(now)?.restart);
        let places = self.places(now);
        let there = places
            .as_array()
            .and_then(|all| all.iter().find(|p| p["id"] == pick.place.as_str()))
            .ok_or_else(|| format!("{}: no such place here", pick.place))?;
        if let Restart::Garage { port, car } = restart {
            // A virtual car is where its world is: that world has its own maps.
            let world = world_of(&pick.place).ok_or_else(|| {
                format!(
                    "{} has no virtual world: a virtual car can be on the campus or the test track",
                    pick.place
                )
            })?;
            ask_garage(port, car, world)?;
            self.restarting = Some(now);
            self.said = format!("starting again in the world {world}");
            return Ok(());
        }
        if there["can"] != true {
            return Err(format!("{} has no map yet: see what it needs", pick.place));
        }
        if restart == Restart::ByHand {
            return Err("this car can't start itself again: pick its world in the Garage".into());
        }
        let file = self
            .file
            .as_ref()
            .ok_or("this computer has no run folder (XDG_RUNTIME_DIR): no place to keep it")?;
        keep(file, pick)?;
        let by_service = Command::new("systemctl")
            .args(["--user", "is-active", "--quiet", SERVICE])
            .status()
            .is_ok_and(|s| s.success());
        if !by_service {
            self.said = format!(
                "{} is picked. This car was started by hand: stop it (Ctrl-C) and start it again, \
                 the same way. It still runs on the OLD maps until then",
                pick.place
            );
            return Ok(());
        }
        // This page's own program is one of them: --no-block, or it would wait for its own end.
        let asked = Command::new("systemctl")
            .args(["--user", "--no-block", "restart", SERVICE])
            .output()
            .map_err(|e| format!("systemctl: {e}"))?;
        if !asked.status.success() {
            return Err(format!(
                "picked, but it did not start again: {}",
                String::from_utf8_lossy(&asked.stderr).trim()
            ));
        }
        self.restarting = Some(now);
        self.said = format!("starting again with the maps of {}", pick.place);
        Ok(())
    }
}

/// The places in `maps`, by the tool that knows their folders; its error as `[]`.
fn listed(repo: &Path, maps: &Path) -> serde_json::Value {
    let out = Command::new("python3")
        .arg(repo.join(TOOL))
        .arg("--page")
        .arg("--maps")
        .arg(maps)
        .stdin(std::process::Stdio::null())
        .output();
    match out {
        Ok(o) if o.status.success() => {
            serde_json::from_slice(&o.stdout).unwrap_or_else(|_| serde_json::json!([]))
        }
        Ok(o) => {
            eprintln!(
                "aav_web: {TOOL}: {}",
                String::from_utf8_lossy(&o.stderr).trim()
            );
            serde_json::json!([])
        }
        Err(e) => {
            eprintln!("aav_web: {TOOL}: {e}");
            serde_json::json!([])
        }
    }
}

/// Writes the pick whole or not at all: a half-written one would stop the next start.
fn keep(file: &Path, pick: &Pick) -> Result<(), String> {
    let said = |e: std::io::Error| format!("{}: {e}", file.display());
    if let Some(dir) = file.parent() {
        std::fs::create_dir_all(dir).map_err(said)?;
    }
    let new = file.with_extension("new");
    let text = serde_json::json!({"place": pick.place, "start": pick.start}).to_string();
    std::fs::write(&new, text).map_err(said)?;
    std::fs::rename(&new, file).map_err(said)
}

/// Asks the Garage on this computer to start car `car` again in `world`.
fn ask_garage(port: u16, car: u8, world: &str) -> Result<(), String> {
    let gone = |e: std::io::Error| {
        format!("the Garage doesn't answer ({e}): open it with pixi run virtualcar")
    };
    let body = serde_json::json!({"car": car, "picks": {"world": world}}).to_string();
    let mut stream = TcpStream::connect(("127.0.0.1", port)).map_err(gone)?;
    for set in [TcpStream::set_read_timeout, TcpStream::set_write_timeout] {
        set(&stream, Some(Duration::from_secs(3))).map_err(gone)?;
    }
    write!(
        stream,
        "POST /api/change HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Type: application/json\r\n\
         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
    .map_err(gone)?;
    let mut answer = Vec::new();
    let mut piece = [0_u8; 2048];
    // Its answer is one small packet; it may keep the line open after it.
    while !complete(&answer) {
        match stream.read(&mut piece).map_err(gone)? {
            0 => break,
            n => answer.extend_from_slice(&piece[..n]),
        }
    }
    let text = String::from_utf8_lossy(&answer);
    if text.starts_with("HTTP/1.1 200") {
        return Ok(());
    }
    let why = text
        .split_once("\r\n\r\n")
        .and_then(|(_, b)| serde_json::from_str::<serde_json::Value>(b).ok())
        .and_then(|v| v["why"].as_str().map(str::to_owned));
    Err(format!(
        "the Garage: {}",
        why.as_deref().unwrap_or("no clear answer")
    ))
}

/// Has the whole answer come, by its Content-Length?
fn complete(answer: &[u8]) -> bool {
    let text = String::from_utf8_lossy(answer);
    text.split_once("\r\n\r\n").is_some_and(|(head, body)| {
        head.lines()
            .find_map(|l| {
                let (name, n) = l.split_once(':')?;
                name.eq_ignore_ascii_case("content-length")
                    .then(|| n.trim().parse::<usize>().ok())?
            })
            .is_some_and(|n| body.len() >= n)
    })
}

/// The routes. `ours`: does a write come from this page, and for this page's own car?
pub fn routes(
    picker: Shared,
    ours: impl Fn(Option<&str>, &HeaderMap) -> Result<(), String> + Clone + Send + Sync + 'static,
) -> Router {
    let writes = Arc::clone(&picker);
    Router::new().route(
        "/api/places/maps",
        get(move || {
            let picker = Arc::clone(&picker);
            async move {
                // The places are listed by a tool: not on the server's own threads.
                let view = tokio::task::spawn_blocking(move || {
                    let mut p = picker.lock().unwrap_or_else(|p| p.into_inner());
                    serde_json::to_string(&p.view(Instant::now()))
                })
                .await;
                match view {
                    Ok(Ok(json)) => (
                        StatusCode::OK,
                        [
                            (header::CONTENT_TYPE, "application/json"),
                            (header::CACHE_CONTROL, "no-store"),
                        ],
                        json,
                    )
                        .into_response(),
                    _ => (StatusCode::INTERNAL_SERVER_ERROR, "the places").into_response(),
                }
            }
        })
        .post(move |uri: Uri, headers: HeaderMap| {
            let picker = Arc::clone(&writes);
            let ours = ours(uri.query(), &headers);
            async move {
                let answer = match ours {
                    Err(why) => Err((StatusCode::FORBIDDEN, why)),
                    Ok(()) => tokio::task::spawn_blocking(move || {
                        let pick = Pick::from_query(uri.query().unwrap_or(""))
                            .map_err(|w| (StatusCode::BAD_REQUEST, w))?;
                        let mut p = picker.lock().unwrap_or_else(|p| p.into_inner());
                        p.pick(&pick, Instant::now())
                            .map_err(|w| (StatusCode::CONFLICT, w))
                    })
                    .await
                    .unwrap_or_else(|_| {
                        Err((StatusCode::INTERNAL_SERVER_ERROR, "it failed".into()))
                    }),
                };
                let (code, text) = match answer {
                    Ok(()) => (StatusCode::OK, "{\"ok\":true}".to_owned()),
                    Err(refused) => refused,
                };
                (code, [(header::CACHE_CONTROL, "no-store")], text)
            }
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn said(node: &str, path: &str) -> Loaded {
        Loaded {
            node: node.into(),
            path: path.into(),
            what: "12 points".into(),
            ok: true,
        }
    }

    fn all(list: &[(&str, Loaded)]) -> BTreeMap<(String, String), Loaded> {
        list.iter()
            .map(|(k, l)| (((*k).to_owned(), l.node.clone()), l.clone()))
            .collect()
    }

    fn asked(list: &[(&str, &str)]) -> BTreeMap<String, String> {
        list.iter()
            .map(|(k, p)| ((*k).to_owned(), (*p).to_owned()))
            .collect()
    }

    fn verdicts(rows: &[Row]) -> Vec<(&str, Verdict)> {
        rows.iter().map(|r| (r.kind.as_str(), r.verdict)).collect()
    }

    #[test]
    fn what_was_asked_is_held_against_what_each_node_has() {
        let want = asked(&[
            ("ndt", "/m/hall/ndt.pcd"),
            ("lanes", "/m/campus/lanes.yaml"),
        ]);
        let young = Duration::from_secs(5);
        let old = Duration::from_secs(61);
        let none = BTreeMap::new();
        assert_eq!(
            verdicts(&judge(&want, &none, young)),
            [("lanes", Verdict::Waiting), ("ndt", Verdict::Waiting)]
        );
        assert_eq!(judge(&want, &none, old)[1].verdict, Verdict::Missing);
        // Two nodes read the lanes: one on yesterday's is wrong, whatever the other has.
        let some = all(&[
            ("ndt", said("ndt", "/m/hall/ndt.pcd")),
            ("lanes", said("behaviour", "/m/campus/lanes.yaml")),
            ("lanes", said("lane_pose", "/m/old/lanes.yaml")),
            ("occupancy", said("map_server", "/m/campus/campus.yaml")),
        ]);
        assert_eq!(
            verdicts(&judge(&want, &some, old)),
            [
                ("lanes", Verdict::Wrong),
                ("ndt", Verdict::Ok),
                ("occupancy", Verdict::NotAsked)
            ]
        );
        // A file it was given and couldn't use.
        let bad = Loaded {
            ok: false,
            ..said("ndt", "/m/hall/ndt.pcd")
        };
        assert_eq!(
            judge(&want, &all(&[("ndt", bad)]), old)[1].verdict,
            Verdict::Wrong
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_map_by_its_link_is_the_same_map() {
        let dir = std::env::temp_dir().join(format!("aav-maps-pick-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("chunks-2")).expect("dir");
        std::os::unix::fs::symlink("chunks-2", dir.join("chunks")).expect("link");
        let link = dir.join("chunks").display().to_string();
        let folder = dir.join("chunks-2").display().to_string();
        let rows = judge(
            &asked(&[("ndt", &link)]),
            &all(&[("ndt", said("ndt", &folder))]),
            Duration::ZERO,
        );
        assert_eq!(rows[0].verdict, Verdict::Ok);
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn standing(kind: Kind) -> Moment {
        Moment {
            kind,
            speed: Some(0.0),
            driving: false,
            armed: Some(false),
            working: false,
        }
    }

    #[test]
    fn only_a_car_that_stands_disarmed_and_idle_changes_its_maps() {
        let t = Instant::now();
        let mut still = Still::default();
        let real = standing(Kind::Real);
        assert!(still.update(real, t).is_err(), "just stopped");
        assert!(still.update(real, t + PARKED_FOR).is_ok());
        for (bad, word) in [
            (
                Moment {
                    armed: Some(true),
                    ..real
                },
                "armed",
            ),
            (
                Moment {
                    working: true,
                    ..real
                },
                "job",
            ),
            (
                Moment {
                    driving: true,
                    ..real
                },
                "driving",
            ),
            (
                Moment {
                    speed: Some(f64::NAN),
                    ..real
                },
                "moving",
            ),
            (
                Moment {
                    speed: None,
                    ..real
                },
                "unknown",
            ),
            (
                Moment {
                    kind: Kind::Replay,
                    ..real
                },
                "recording plays",
            ),
        ] {
            let mut s = still.clone();
            let why = s.update(bad, t + PARKED_FOR * 2).expect_err(word);
            assert!(why.contains(word), "{why}");
        }
        // Moved: the wait begins again. An unknown source is judged as the real car.
        let moved = Moment {
            speed: Some(0.3),
            ..real
        };
        assert!(still.update(moved, t + PARKED_FOR).is_err());
        let unknown = standing(Kind::Unknown);
        assert!(still.update(unknown, t + PARKED_FOR).is_err());
        assert!(still.update(unknown, t + PARKED_FOR + SIM_STILL).is_err());
        assert!(still.update(unknown, t + PARKED_FOR * 2).is_ok());
    }

    fn picker(restart: &str, dir: &Path) -> Picker {
        let given = Given::parse(&format!(
            r#"{{"id":"","how":"none","restart":"{restart}","maps":"/none"}}"#
        ))
        .expect("json");
        let mut p = Picker::new(
            Some(given),
            dir.into(),
            Some(dir.into()),
            Arc::new(Mutex::new(Ok(()))),
            Instant::now(),
        );
        let places = serde_json::json!([{"id": "hall", "can": true}, {"id": "lot", "can": false}]);
        p.list = Some((Instant::now(), places));
        p
    }

    fn pick(place: &str) -> Pick {
        Pick::from_query(&format!("do=pick&place={place}")).expect("a pick")
    }

    #[test]
    fn a_pick_is_read_from_its_query() {
        let p = Pick::from_query("do=pick&place=hall&x=1.5&y=-2&yaw=").expect("ok");
        assert_eq!((p.place.as_str(), p.start), ("hall", [1.5, -2.0, 0.0]));
        for bad in [
            "",
            "place=hall",
            "do=pick",
            "do=pick&place=../etc",
            "do=pick&place=hall&x=nan",
            "do=pick&place=hall&x=1e9",
        ] {
            assert!(Pick::from_query(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn refused_with_a_goal_running_with_no_map_and_by_the_gate() {
        let now = Instant::now();
        let mut p = picker("systemd", Path::new("/none"));
        assert!(p.pick(&pick("moon"), now).is_err());
        assert!(p
            .pick(&pick("lot"), now)
            .expect_err("lot")
            .contains("no map"));
        p.hear_goal("following".into(), now);
        assert!(p
            .pick(&pick("hall"), now)
            .expect_err("goal")
            .contains("goal"));
        p.hear_goal("idle".into(), now);
        *p.gate.lock().expect("gate") = Err("the car is moving".into());
        assert!(p
            .pick(&pick("hall"), now)
            .expect_err("gate")
            .contains("moving"));
        // Not given by a launch at all.
        let mut none = Picker::new(None, "/none".into(), None, gate(), now);
        assert!(none.pick(&pick("hall"), now).is_err());
        assert!(!none.view(now).can);
    }

    #[test]
    fn a_virtual_car_goes_to_a_place_that_has_a_world() {
        let mut p = picker("garage:1:2", Path::new("/none"));
        let why = p.pick(&pick("hall"), Instant::now()).expect_err("no world");
        assert!(why.contains("no virtual world"), "{why}");
        // The lot has no recorded map here, but its world has: the Garage is asked (nobody
        // listens on port 1).
        let why = p.pick(&pick("lot"), Instant::now()).expect_err("no Garage");
        assert!(why.contains("Garage doesn't answer"), "{why}");
        assert!(p.restarting.is_none());
        assert_eq!(Restart::parse("garage:x:2"), Restart::ByHand);
        assert_eq!(Restart::parse(""), Restart::ByHand);
    }

    #[test]
    fn the_garage_is_asked_and_its_no_is_said() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("port");
        let port = listener.local_addr().expect("addr").port();
        let garage = std::thread::spawn(move || {
            let mut asked = Vec::new();
            for answer in [
                "HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}",
                "HTTP/1.1 409 Conflict\r\nContent-Length: 16\r\n\r\n{\"why\": \"busy\"} ",
            ] {
                let (mut s, _) = listener.accept().expect("a caller");
                let mut text = Vec::new();
                let mut piece = [0_u8; 1024];
                while !complete(&text) {
                    let n = s.read(&mut piece).expect("read");
                    text.extend_from_slice(&piece[..n]);
                }
                s.write_all(answer.as_bytes()).expect("answer");
                asked.push(String::from_utf8_lossy(&text).into_owned());
            }
            asked
        });
        assert_eq!(ask_garage(port, 2, "campus"), Ok(()));
        assert_eq!(
            ask_garage(port, 2, "campus"),
            Err("the Garage: busy".into())
        );
        let asked = garage.join().expect("garage");
        assert!(asked[0].starts_with("POST /api/change "), "{}", asked[0]);
        assert!(
            asked[0].ends_with(r#"{"car":2,"picks":{"world":"campus"}}"#),
            "{}",
            asked[0]
        );
    }

    #[test]
    fn the_pick_is_kept_whole() {
        let dir = std::env::temp_dir().join(format!("aav-pick-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let file = dir.join("aav/place.json");
        keep(&file, &pick("hall")).expect("kept");
        let text = std::fs::read_to_string(&file).expect("read");
        assert_eq!(text, r#"{"place":"hall","start":[0.0,0.0,0.0]}"#);
        assert!(!file.with_extension("new").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }
}

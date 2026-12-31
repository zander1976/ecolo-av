//! `aav_web`: the Orin's web page (docs/designs/2026-11-27_web-screens.md): read only, and
//! with `--drive` (D1, Ben 29 Nov) a Drive tab that sends the hardware panel's buttons
//! through ROS's buttons slot, as `hw_panel` does.
//!
//! One page, five tabs, for any browser on the car's network:
//!
//! | Tab | Shows |
//! |---|---|
//! | Car | each sensor and actuator: OK, STALE or NEVER, its rate, its numbers |
//! | Hops | what ROS asked (ego, the mux), what CORTEX wrote, what the ESP32 got: 60 s graphs, each hop's verdict, the counts that prove the wire |
//! | Nodes | every node the profile expects (from `docs/interfaces.yaml`): RUNNING, OTHER NODE or MISSING, its topics, and for trouble a "why" dropdown: the likely cause and the next check ([`nodes`], [`why`]) |
//! | ROS | every topic against `docs/interfaces.yaml` for a profile: LIVE, MISSING, WRONG TYPE, QUIET, NOT IN CONTRACT |
//! | Drive | SPEED + / −, ◀ ▶, CENTRE, STOP, GO held, E-STOP: panel-core's buttons and gate ([`drive`]); only with `--drive`, and speed only on SIM and BENCH |
//! | Parts | each slot of this car and its part, from `/system/parts`; with `--parts` on a virtual car, a swap button per allowed part (`/system/swap_part`; [`parts`]) |
//!
//! Node `web` (topic names as `hw_panel`'s, from `--config` or its parameters):
//!
//! | Direction | What |
//! |---|---|
//! | sub | `hw_panel`'s subscriptions (aav_hud README): `/vehicle/status`, the actuators, the sensors, `/system/source`, `/safety/estop`, `/control/cmd_vel`, `/ego/actuator_cmd`, `/control/car/actuator_cmd`, `/control/car/link_frame`, `/vehicle/esp32/uplink_health`... |
//! | reads | the graph once a second: topics, types, publishers, nodes |
//! | sub | for the Nodes view, only timed: the profile's needed `nav_msgs/Odometry` topics (the EKFs, navsat_transform's) and `/map` (latched) |
//! | reads | `--esp32 ws://HOST:PORT/ws`: the ESP32's status lines, straight from the board |
//! | pub | without `--drive`: **nothing** (only rclrs's own `/rosout` and `/parameter_events`) |
//! | sub | node `web_parts` (its own, `parts_ros`): `/system/parts`, `/system/car`, `/system/virtual_things` (latched: the purple VIRTUAL bar on every tab) |
//! | calls | with `--parts`: `/system/swap_part` (`aav_interfaces/SwapPart`, who `web`), only for a swap [`parts`] allows; `/world/virtual/switch` (`std_srvs/SetBool`), the Lot's Virtual people ON/OFF (`slot=virtual&part=on|off`) |
//! | pub | with `--drive`: `buttons_topic` `/drivers/buttons/cmd_vel` (`TwistStamped`, twist_mux slot 45; only while GO is held, then 0.5 s of zeros, 10 a second) and `estop_topic` `/safety/estop` (only `true`, five times) |
//! | serves | HTTP on `--bind`:`--port` (127.0.0.1:8780): `/` the page, `/api/snapshot` the JSON (`?tab=<tab>`: only the heavy parts that tab draws; `&heavy=0`: none, the page keeps its last); with `--drive`, `POST /api/drive?do=<name>` (`speed_up`, `speed_down`, `left`, `right`, `centre`, `stop`, `go`, `up`, `estop`), from this page's own origin only; with `--parts`, `POST /api/parts?slot=<slot>&part=<part>`, the same |
//! | sub | the Monitor (the Car tab), only while a browser has it open: node `web_monitor` ([`monitor_ros`]): the actuators, ego's speed, the local EKF, the IMU, wheels, GPS, battery, level body, lidar, radar, the cameras' info and, with its pictures on, the cameras; best-effort; publishes nothing |
//! | serves | `GET /api/monitor?car=&window=&since=&pictures=` (the Monitor's JSON, [`monitor`]) and `GET /api/monitor/picture?car=&name=` (a camera's JPEG) |
//! | sub | the Health tab: node `web_health` ([`health_ros`]): every `/system/<node>/health` on the graph (aav_watch), best-effort; publishes nothing |
//! | serves | `GET /api/health` (each watched node's last report, [`health`]) |
//! | sub | with `--views DIR`, node `web_views` (its own, [`views_ros`]): `/localization/odom/global`, `/localization/odom/local`, `/plan`, `/world/things`; while a browser is attached (the screens in the browser, step 4) also `/perception/voxels/cubes`, `/sensors/lidar/points` (best-effort, keep last 1), the cameras it asks for (a real car's `/perception/camera/<c>/preview/compressed`, a virtual car's `/sensors/camera/<c>/image_raw`) and the info pages' topics (feed-ros, `config/dev_window.yaml`'s, watch only); publishes nothing |
//! | serves | with `--views DIR`: `GET /ws/car/<id>` (a WebSocket, from this page's own origin only: [`views`]' frames; it takes `attach`, `detach`, `cameras`, at most 10 a second, which change only what is subscribed), `/views/` the built views (`DIR`: the loader, `manifest.json` and a folder per build; their `.br` or `.gz` as made on the laptop, never compressed here; the hashed folders kept for good, the rest `no-cache`), `/views/assets/` the campus model's files (`--views-assets DIR`; a file's `.gz` as it is, else gzipped as it goes), `/views/assets/sizes.json` (their sizes on the wire, for the loading screen) |
//! | serves | with `--ladder REPO`: `GET /api/ladder`, `GET /api/ladder/session?rung=<id>`, the Tests tab; with `--ladder-run` too (a laptop beside Ravensim, refused with `--profile car`), `POST /api/ladder/run` and `/stop`, from this page's own origin only ([`ladder`]) |
//! | serves | with `--views DIR --maps DIR` (the screens in the browser, step 3): `GET /api/maps` (each map folder under `DIR`, its `rev` and layers: [`maps`]), `/maps/<map>/...` (its files; a chunk's `.br` or `.gz` as `pixi run campus` made it, never compressed here; `?rev=` cached for good, else `no-cache`), and a `maps` frame on every car's socket, first and when the `rev` changes (looked at every 10 s); `GET /api/streets` and `/api/streets/lots.osm`: the street map for the MAP view ([`streets`]) |
//! | serves | with `--tls-cert FILE --tls-key FILE`: the same over HTTPS on `--bind`:`--tls-port` (8781; HTTP/2 by ALPN), beside the plain HTTP: browsers give WebGPU only to a secure page (`docs/designs/2026-12-05_screens-in-the-browser.md`, section 2) |
//! | serves | with `--places REPO`: the record strip (Places as the home, step 2; [`record`]): `POST /api/places?do=rec&place=&step=`, `do=mark&text=`, `do=rec_stop`; REC starts `tools/record.sh` in its own process group, STOP is Ctrl-C to it; with `--preroll` two snapshot recorders (`tools/record.sh --preroll`) keep the last minute, asked for it on REC (`ros2 service call /web_preroll_<kind>/snapshot`); MARK publishes `/system/record/mark` (node `web_lab`) |
//! | serves | with `--lab DIR`: `POST /api/lab?do=<name>`, `GET /api/lab/scene`; `GET /api/lab/esp32` (the Rust ESP32's `/direct`, from `--esp32`, which the page's pedal and steering cards use straight when it answers) and `POST /api/lab/esp32` (one of its echoes, into `DIR/session.log`), from this page's own origin only |
//! | serves | with `--drive` and `--places REPO`, on a virtual car only: `GET /api/drivers`, `POST /api/drivers?do=start&driver=..` and `do=stop`: WHO DRIVES ([`drivers`]) |
//! | serves | with `--places REPO`: `GET /api/always`, `POST /api/always?do=keep` and `do=set`: the recording that is always on ([`always`]; `tools/rolling_record.py`), its last minutes kept |
//! | serves | `GET /api/cartest`, `POST /api/cartest?do=start&test=stands\|hallway`, `beat`, `answer`, `stop`: `pixi run car-test` with buttons for its questions ([`cartest`]); on the real car only where its launch said so (`--lab` with `--stands`, `--hall`) |
//! | serves | `GET /api/jobs`: every job from the bench to the road, from `docs/jobs.yaml` ([`jobs`]) |
//! | serves | `GET /api/hand`, `POST /api/hand?do=give_back|only_talks|may_drive`: whose car it is ([`hand`]); the node `web_hand` listens and calls `/safety/hand/give_back` and `/safety/hand/set_only_talks`, on the real car too |
//! | serves | `GET /api/eyes?since=N`, `/api/eyes/picture`: the Eyes tab, from the node `web_eyes`, subscribed only while the tab is open ([`eyes`], `eyes_ros`) |
//! | serves | with `--places REPO`: `GET /api/places/maps`, `POST /api/places/maps?do=pick&place=<id>`: which place's maps the car runs on, and what each node loaded ([`maps_pick`]; heard by the node `web_place`) |
//! | serves | with `--places REPO`: `GET /api/recordings` (every recording in `bags/`) and `GET /api/recordings/<name>.tar` (one, copied; on the car only while parked; [`download`]) |
//! | serves | with `--lab DIR`, the Lab's checklist (`do=tick&step=..&done=..`, `do=new_session`), its ticks in `DIR/checklists/`; with `--places REPO`, `GET /api/places/fit?bag=<name>` (a recording's Allan picture, `fit/allan/allan.svg`, a plain name only) |
//! | checks | every request's `Host`: `localhost`, this computer's name (or `<name>.local`), an IP address or a `--host NAME`, else 421 (no DNS rebinding) |
//!
//! The logic is in `contract`, `nodes`, `why` and `snapshot` (no ROS); the news is panel-feed's.

// Without ROS only the tests use the snapshot: the program itself needs the node.
#![cfg_attr(not(feature = "ros"), allow(dead_code))]

mod about;
mod always;
mod behind;
mod cars;
#[cfg(feature = "ros")]
mod cars_ros;
mod cartest;
mod contract;
mod download;
mod drive;
mod drivers;
mod eyes;
#[cfg(feature = "ros")]
mod eyes_ros;
mod hand;
#[cfg(feature = "ros")]
mod hand_ros;
mod health;
#[cfg(feature = "ros")]
mod health_ros;
mod holds;
mod jobs;
mod lab;
mod lab_list;
#[cfg(feature = "ros")]
mod lab_ros;
mod lab_runs;
mod ladder;
mod map_live;
mod maps;
mod maps_pick;
#[cfg(feature = "ros")]
mod maps_pick_ros;
mod monitor;
#[cfg(feature = "ros")]
mod monitor_ros;
mod nodes;
mod pads;
#[cfg(feature = "ros")]
mod pads_ros;
mod parts;
#[cfg(feature = "ros")]
mod parts_ros;
mod places;
mod process;
mod record;
mod results;
mod snapshot;
mod streets;
#[cfg(test)]
mod test_script;
mod views;
#[cfg(feature = "ros")]
mod views_ros;
mod watch;
mod why;

use std::{
    net::SocketAddr,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex, RwLock,
    },
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};

/// The page: plain HTML and JS, no library, nothing from the internet (the car is offline),
/// before [`page`] puts the shared look in.
const PAGE: &str = include_str!("../web/index.html");
/// The AAV pages' one stylesheet, raven and header script, shared with the ESP32's page.
const AAV_CSS: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/aav.css");
const RAVEN: &str =
    include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/raven.svg");
const AAV_JS: &str = include_str!("../../../../../../firmware/spine/boards/esp32-umod/web/aav.js");
/// The Tests tab's results sub-tabs (`results.rs`), a script of their own.
const RESULTS_JS: &str = include_str!("../web/results.js");
/// The Health tab (0.9 row 2, step 7), in files of its own: its section and its script.
const HEALTH_HTML: &str = include_str!("../web/health.html");
const HEALTH_JS: &str = include_str!("../web/health.js");
/// The little robot's eyes (the easter egg), a script of its own.
const ROBOT_JS: &str = include_str!("../web/robot.js");

/// The page as served: the shared look in its three places.
fn page() -> String {
    PAGE.replacen("/*AAV_CSS*/", AAV_CSS, 1)
        .replacen("<!--AAV_RAVEN-->", RAVEN.trim_end(), 1)
        .replacen("/*AAV_JS*/", AAV_JS, 1)
        .replacen("/*RESULTS_JS*/", RESULTS_JS, 1)
        .replacen("<!--HEALTH_SECTION-->", HEALTH_HTML.trim_end(), 1)
        .replacen("/*HEALTH_JS*/", HEALTH_JS, 1)
        .replacen("/*ROBOT_JS*/", ROBOT_JS, 1)
}
/// The contract built in: `--contract` reads another.
const CONTRACT: &str = include_str!("../../../../../../docs/interfaces.yaml");

/// The command line.
#[derive(Debug, Clone)]
struct Options {
    bind: String,
    port: u16,
    profile: String,
    contract: Option<PathBuf>,
    config: Option<PathBuf>,
    esp32: Option<String>,
    /// `--drive`: the Drive tab sends (off by default; the launch's `drive:=`).
    drive: bool,
    /// `--parts`: the Parts tab's swap buttons, on a virtual car (the launch's `parts:=`).
    parts: bool,
    /// `--no-cameras`: this run's cars were started without cameras, so nothing from one
    /// is missed.
    no_cameras: bool,
    /// `--expected PROFILE`: print the topics the profile needs live, and stop.
    expected: bool,
    /// `--views DIR`: the views in a browser, built (`pixi run web-views`'s `dist/`); off
    /// without it.
    views: Option<PathBuf>,
    /// `--views-assets DIR`: the campus model's files for the views (`maps/campus`).
    views_assets: Option<PathBuf>,
    /// `--maps DIR`: the map folders the views stream their chunks from (`maps`); off
    /// without it (the views then load `--views-assets` whole, as before).
    maps: Option<PathBuf>,
    /// `--ladder REPO`: the Tests tab, the test ladder's results from that repository; off
    /// without it.
    ladder: Option<PathBuf>,
    /// `--ladder-run`: the Tests tab may start a rung in the simulator. A laptop's only.
    ladder_run: bool,
    /// `--tls-cert FILE` and `--tls-key FILE` (PEM): HTTPS beside HTTP; off without them.
    tls: Option<(PathBuf, PathBuf)>,
    /// `--tls-port`: HTTPS's port (8781).
    tls_port: u16,
    /// `--host NAME` (again for more): names this server answers to beside its own.
    hosts: Vec<String>,
    /// `--domains 42,61-80`: the other cars' domains, joined watch only (the screens in
    /// the browser, step 2); empty (the default): only this page's own domain.
    domains: Vec<u8>,
    /// `--lab DIR`: the Places tab's Lab page, its scene in DIR (`maps/scenes/lab`); off
    /// without it.
    lab: Option<PathBuf>,
    /// `--stands`: a person said the wheels are off the ground (the Lab's pedals on REAL).
    stands: bool,
    /// `--places REPO`: the Places tab's Hall, Lot and Campus pages, their tools run in REPO
    /// (the repository's root); off without it.
    places: Option<PathBuf>,
    /// `--hall`: the car is in the hall, on the ground (the Hall's held moves on REAL).
    hall: bool,
    /// `--hall-scene NAME`: the hall's scene, `REPO/maps/scenes/NAME` (`hall`).
    hall_scene: String,
    /// `--preroll`: with `--places`, the record strip keeps the last minute before REC (two
    /// snapshot recorders; the car's page, `car.launch.py places:=true`).
    preroll: bool,
    /// `--place JSON`: with `--places`, whose maps this start gave the nodes
    /// (`maps_pick::Given`).
    place: Option<maps_pick::Given>,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self> {
        let mut o = Self {
            bind: "127.0.0.1".into(),
            port: 8780,
            profile: "car".into(),
            contract: None,
            config: None,
            esp32: None,
            drive: false,
            parts: false,
            no_cameras: false,
            expected: false,
            views: None,
            views_assets: None,
            maps: None,
            ladder: None,
            ladder_run: false,
            tls: None,
            tls_port: 8781,
            hosts: Vec::new(),
            domains: Vec::new(),
            lab: None,
            stands: false,
            places: None,
            hall: false,
            hall_scene: "hall".into(),
            preroll: false,
            place: None,
        };
        let (mut cert, mut key) = (None, None);
        let mut it = args.iter().skip(1);
        while let Some(a) = it.next() {
            if a == "--ros-args" {
                break;
            }
            let mut value = || it.next().with_context(|| format!("{a} needs a value"));
            match a.as_str() {
                "--bind" => o.bind = value()?.clone(),
                "--port" => o.port = value()?.parse().context("--port")?,
                "--profile" => o.profile = value()?.clone(),
                "--contract" => o.contract = Some(value()?.into()),
                "--config" => o.config = Some(value()?.into()),
                "--expected" => {
                    o.profile = value()?.clone();
                    o.expected = true;
                }
                "--esp32" => o.esp32 = Some(value()?.clone()).filter(|u| !u.is_empty()),
                "--drive" => o.drive = true,
                "--parts" => o.parts = true,
                "--no-cameras" => o.no_cameras = true,
                "--views" => o.views = Some(value()?.into()),
                "--views-assets" => o.views_assets = Some(value()?.into()),
                "--maps" => o.maps = Some(value()?.into()),
                "--ladder" => o.ladder = Some(value()?.into()),
                "--ladder-run" => o.ladder_run = true,
                "--tls-cert" => cert = Some(PathBuf::from(value()?)),
                "--tls-key" => key = Some(PathBuf::from(value()?)),
                "--tls-port" => o.tls_port = value()?.parse().context("--tls-port")?,
                "--host" => o.hosts.push(value()?.to_ascii_lowercase()),
                "--lab" => {
                    o.lab = Some(value()?.into()).filter(|p: &PathBuf| !p.as_os_str().is_empty())
                }
                "--stands" => o.stands = true,
                "--places" => {
                    o.places = Some(value()?.into()).filter(|p: &PathBuf| !p.as_os_str().is_empty())
                }
                "--hall" => o.hall = true,
                "--preroll" => o.preroll = true,
                "--place" => {
                    o.place = Some(maps_pick::Given::parse(value()?).context("--place")?);
                }
                "--hall-scene" => {
                    let name = value()?;
                    o.hall_scene = places::plain(name)
                        .context("--hall-scene: letters, digits, - and _")?
                        .to_owned();
                }
                "--domains" => {
                    let text = value()?;
                    o.domains = if text.trim().is_empty() {
                        Vec::new()
                    } else {
                        world_core::guard::parse_domains(text).map_err(anyhow::Error::msg)?
                    };
                }
                "-h" | "--help" => {
                    println!("{}", HELP);
                    std::process::exit(0);
                }
                other => bail!("unknown option {other}\n{HELP}"),
            }
        }
        o.tls = match (cert, key) {
            (Some(cert), Some(key)) => Some((cert, key)),
            (None, None) => None,
            _ => bail!("--tls-cert and --tls-key go together"),
        };
        if o.maps.is_some() && o.views.is_none() {
            bail!("--maps goes with --views: the views stream the chunks");
        }
        if o.ladder_run && (o.ladder.is_none() || o.profile == "car") {
            bail!(
                "--ladder-run goes with --ladder, on a laptop beside Ravensim: never --profile car"
            );
        }
        if o.tls.is_some() && o.tls_port == o.port {
            bail!("--tls-port {}: the same as --port", o.tls_port);
        }
        if !contract::PROFILES.contains(&o.profile.as_str()) {
            bail!("--profile {}: one of {:?}", o.profile, contract::PROFILES);
        }
        Ok(o)
    }
}

const HELP: &str = "aav_web [--bind 127.0.0.1] [--port 8780] [--profile car|virtual|sim|...] \
[--contract docs/interfaces.yaml] [--config hw_panel.yaml] [--esp32 ws://HOST:PORT/ws] [--drive] [--parts] [--no-cameras] [--views DIR [--views-assets DIR] [--maps DIR]] [--ladder REPO [--ladder-run]] \
[--tls-cert FILE --tls-key FILE [--tls-port 8781]] [--host NAME]... [--domains 42,61-80] [--lab DIR [--stands]] [--ros-args ...]
Read only: serves the page and /api/snapshot; publishes nothing.
--drive: the Drive tab sends the hardware panel's buttons (/drivers/buttons/cmd_vel, twist_mux 45)
and its E-STOP; speed only on SIM and BENCH. Off by default: never on the car unless asked.
--parts: the Parts tab's swap buttons (/system/swap_part), only on a virtual car; the real car's are read only.
--no-cameras: the cars were started with cameras:=false: no camera topic or node is missed.
--views DIR: the Views tab, the views in a browser (pixi run web-views builds DIR): /views/, /ws/car/<id>
(read only; attach for the lidar, the cameras and the info pages) and, with --views-assets DIR (maps/campus), the campus model's files at /views/assets/.
--maps DIR: the map folders under DIR (maps), for the views to stream chunk by chunk, nearest first:
/api/maps, /maps/<map>/... (the .br and .gz pixi run campus made; ?rev= cached for good).
--ladder REPO: the Tests tab, the test ladder's results (tools/ladder.py in REPO), read only.
--ladder-run: its Run buttons too, in the simulator on this computer; refused with --profile car.
--tls-cert FILE --tls-key FILE: HTTPS too, on --tls-port (8781), where browsers give the views WebGPU
(pixi run tls makes the team certificate in ~/.config/aav/tls/).
--host NAME: a name this server answers to (the Orin: aav-orin); localhost, this computer's name,
<name>.local and IP addresses always; any other Host is refused (421).
--domains 42,61-80: the car picker lists the cars on these domains too, joined watch only (no
publisher, no client, no rosout); every tab follows the car picked (/api/cars, /ws/car/<id>,
/api/snapshot?car=<id>). Only 42 and 61-80. Default: this page's own domain (ROS_DOMAIN_ID) only.
--lab DIR: the Places tab's Lab page (the car on stands): the steering calibration
(/drivers/buttons/steering_calibration, limp and jog), the pedal pulses (the buttons slot, held,
0.3 m/s for at most 2 s), the room recorded and baked into DIR/scene.yaml, the Monitor.
--stands: the wheels are off the ground (car.launch.py stands:=true): the pedals may send on REAL.
--places REPO: the Places tab's Hall (learn and bake the hall, NDT's speed with AMCL's beside it,
the held moves STRAIGHT and SPEED UP, HOLD, SLOW DOWN on the buttons slot), Lot (a course run in
its own virtual car, or the real drive recorded) and Campus (the drive recorded); their tools
run in REPO, one at a time, each in its own process group. --hall: the car is in the hall, on
the ground (car.launch.py hall:=true): the held moves may send on REAL. --hall-scene NAME (hall).
aav_web --expected PROFILE: the topics the profile needs live, one a line (as check_graph.py).";

/// The latest snapshot, as JSON, for every request.
type Latest = Arc<RwLock<Arc<String>>>;

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let opts = Options::parse(&args)?;
    let contract = match &opts.contract {
        Some(path) => contract::Contract::from_yaml(
            &std::fs::read_to_string(path).with_context(|| format!("{}", path.display()))?,
        )?,
        None => contract::Contract::from_yaml(CONTRACT)?,
    };
    let contract = if opts.no_cameras {
        contract.without_cameras()
    } else {
        contract
    };
    if opts.expected {
        contract
            .must_be_live(&opts.profile)
            .for_each(|t| println!("{t}"));
        return Ok(());
    }
    let latest: Latest = Arc::new(RwLock::new(Arc::new("{}".to_owned())));
    let stop = Arc::new(AtomicBool::new(false));
    // The car picker: this page's own domain, and the others (--domains), joined watch only.
    let own = own_domain();
    let others: Vec<u8> = opts.domains.iter().copied().filter(|d| *d != own).collect();
    let cars = Arc::new(Mutex::new(cars::Cars::new(own, &others)));
    // Their contexts first: world-ros sets the discovery range in the environment while
    // each one starts, and the page's own nodes read the environment too.
    #[cfg(feature = "ros")]
    let opened = cars_ros::open(&others)?;
    #[cfg(feature = "ros")]
    let other_contract = contract.clone();
    let (inputs_tx, inputs) = mpsc::channel();
    let (swaps_tx, swaps) = mpsc::channel();
    let (lab_tx, lab_inputs) = mpsc::channel();
    let (places_tx, places_inputs) = mpsc::channel();
    let estop: EstopNow = Arc::default();
    let may_copy = download::gate();
    let which_car: drivers::Which = Arc::new(Mutex::new(panel_core::rules::Kind::Unknown));
    let place_gate = maps_pick::gate();
    let links = FeedLinks {
        latest: Arc::clone(&latest),
        stop: Arc::clone(&stop),
        inputs,
        swaps,
        lab_inputs,
        places_inputs,
        cars: Arc::clone(&cars),
        estop: Arc::clone(&estop),
        may_copy: Arc::clone(&may_copy),
        which_car: Arc::clone(&which_car),
        place_gate: Arc::clone(&place_gate),
    };
    let feed = feed::start(args, &opts, contract, links)?;
    // The Monitor (the Car tab): its own node, subscribing only while a browser has it open.
    let own_monitor = monitor::Monitor::shared();
    #[cfg(feature = "ros")]
    let _monitor = monitor_ros::start_own(Arc::clone(&own_monitor), &stop, own)?;
    // The Health tab: every watched node's /system/<node>/health (aav_watch).
    let own_health = health::Health::shared();
    #[cfg(feature = "ros")]
    let _health = health_ros::start_own(Arc::clone(&own_health), &stop)?;
    // The Eyes tab: its own node, subscribing only while a browser has it open.
    let own_eyes = eyes::Eyes::shared();
    #[cfg(feature = "ros")]
    let _eyes = eyes_ros::start_own(Arc::clone(&own_eyes), &stop, own)?;
    // Whose car it is, on every tab: its own node, on the real car too.
    let own_hand = hand::Shared::default();
    #[cfg(feature = "ros")]
    let _hand = hand_ros::start_own(Arc::clone(&own_hand), &stop)?;
    // Whose maps the car runs on (the Places tab): its own node, which only listens.
    let picker = opts.places.clone().map(|repo| {
        Arc::new(Mutex::new(maps_pick::Picker::new(
            opts.place.clone(),
            repo,
            std::env::var_os("XDG_RUNTIME_DIR").map(PathBuf::from),
            place_gate,
            Instant::now(),
        )))
    });
    #[cfg(feature = "ros")]
    let _place = picker
        .as_ref()
        .map(|p| maps_pick_ros::start_own(p, &stop))
        .transpose()?;
    // The controller pick (the Drive tab): its own node, never on the real car's domain.
    let own_pads = pads::Shared::default();
    #[cfg(feature = "ros")]
    let _pads = opts
        .drive
        .then(|| pads_ros::start_own(Arc::clone(&own_pads), &stop, own))
        .transpose()?;
    // WHO DRIVES and car-test: never both at once.
    let (driving, testing) = (Arc::default(), Arc::default());
    let addr: SocketAddr = format!("{}:{}", opts.bind, opts.port)
        .parse()
        .context("--bind and --port")?;
    let drive = opts.drive.then_some(Mutex::new(inputs_tx));
    let swaps = opts.parts.then_some(Mutex::new(swaps_tx));
    let lab = opts.lab.clone().map(|dir| (Mutex::new(lab_tx), dir));
    let places = opts.places.clone().map(|repo| {
        let scene = hall_scene(&repo, &opts.hall_scene);
        (Mutex::new(places_tx), repo, scene)
    });
    let views = match &opts.views {
        Some(dir) => Some(start_views(
            dir,
            opts.views_assets.as_deref(),
            opts.maps.as_deref(),
            &stop,
            &cars,
        )?),
        None => None,
    };
    #[cfg(feature = "ros")]
    let other_cars: Others = opened
        .into_iter()
        .map(|o| {
            let domain = o.plan.domain;
            cars_ros::start(
                o,
                Arc::clone(&cars),
                opts.views.is_some(),
                other_contract.clone(),
                Arc::clone(&stop),
            )
            .map(|car| (domain, car))
        })
        .collect::<Result<_>>()?;
    #[cfg(not(feature = "ros"))]
    let other_cars = Others::new();
    if !others.is_empty() {
        println!(
            "aav_web: the car picker joins domains {others:?} too, watch only (this page's own: {own})"
        );
    }
    let tls = match &opts.tls {
        Some((cert, key)) => Some(Tls {
            addr: SocketAddr::new(addr.ip(), opts.tls_port),
            cert: cert.clone(),
            key: key.clone(),
        }),
        None => None,
    };
    let hosts = Hosts::here(&opts.hosts);
    let tests = match &opts.ladder {
        Some(root) => Some(Arc::new(
            ladder::Tests::open(root, opts.ladder_run).map_err(anyhow::Error::msg)?,
        )),
        None => None,
    };
    let served = serve(
        Served {
            addr,
            tls,
            hosts,
            drive,
            swaps,
            views,
            tests,
            lab,
            places,
            esp32_direct: opts.esp32.as_deref().and_then(lab::esp32_direct_url),
            cars,
            others: Arc::new(other_cars),
            own_monitor,
            own_health,
            own_eyes,
            own_hand,
            estop,
            may_copy,
            picker,
            drivers: Arc::new(Mutex::new(
                drivers::Drivers::new(
                    opts.places.clone().filter(|_| opts.drive),
                    Arc::clone(&which_car),
                    own_pads,
                )
                .beside(Arc::clone(&driving), Arc::clone(&testing)),
            )),
            car_test: Arc::new(Mutex::new(cartest::CarTest::new(
                cartest::Allowed {
                    repo: opts.places.clone().or_else(|| opts.ladder.clone()),
                    drive: opts.drive,
                    stands: opts.lab.is_some() && opts.stands,
                    hall: opts.places.is_some() && opts.hall,
                },
                which_car,
                driving,
                testing,
            ))),
        },
        latest,
        Arc::clone(&stop),
    );
    stop.store(true, Ordering::SeqCst);
    let _ = feed.join();
    served
}

/// This page's own domain: its `ROS_DOMAIN_ID` (0 without one, as ROS).
fn own_domain() -> u8 {
    std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|d| d.trim().parse().ok())
        .unwrap_or(0)
}

/// When a browser last asked for a car (its socket, or its snapshot).
type Wanted = Arc<Mutex<Option<Instant>>>;

/// Another car's domain, as the server sees it: its tabs' snapshot, its frames (with
/// `--views`), and when it was last asked for ([`cars_ros`] starts and drops it).
#[derive(Clone)]
struct OtherCar {
    latest: Latest,
    door: Option<views::Door>,
    wanted: Wanted,
    /// Its Monitor (the Car tab), run while a browser has it open.
    monitor: monitor::Shared,
}

impl OtherCar {
    fn ask(&self) {
        *self.wanted.lock().unwrap_or_else(|p| p.into_inner()) = Some(Instant::now());
    }
}

/// Every other car's domain, by domain.
type Others = std::collections::BTreeMap<u8, OtherCar>;

/// The car picker, shared.
type SharedCars = Arc<Mutex<cars::Cars>>;

/// What the feed's thread shares with the server: the snapshot it writes, the stop, what
/// the page sends (the Drive tab's presses, the Parts tab's swaps) and the car picker.
struct FeedLinks {
    /// The latest snapshot, as JSON: the feed writes it, the server reads it.
    latest: Latest,
    /// Set when everything stops: Ctrl-C, or the feed's node failed.
    stop: Arc<AtomicBool>,
    /// The Drive tab's presses, with when each came.
    inputs: mpsc::Receiver<(drive::Input, Instant)>,
    /// The Parts tab's swaps: (slot, part).
    swaps: mpsc::Receiver<(String, String)>,
    /// The Lab page's presses.
    lab_inputs: mpsc::Receiver<(lab::Input, Instant)>,
    /// The Places tab's Hall, Lot and Campus presses.
    places_inputs: mpsc::Receiver<(places::Input, Instant)>,
    /// The car picker.
    cars: SharedCars,
    /// The e-stop, pressed straight from the HTTP handlers (set by the feed once its node is up).
    estop: EstopNow,
    /// May a recording be copied now: judged here each loop.
    may_copy: download::Gate,
    /// Which car this is, from `/system/source`, each loop ([`drivers`]).
    which_car: drivers::Which,
    /// May the car be started again on another place's maps: judged by the feed.
    place_gate: maps_pick::Gate,
}

/// A press of the e-stop from any thread: the feed's node sends it on its own timer, not
/// behind the feed loop (the audit's 9 web 3, 24 Dec). Empty until the node is up, and
/// always on a page without a publisher.
type EstopNow = Arc<std::sync::OnceLock<Box<dyn Fn() + Send + Sync>>>;

/// Whether a write's query is the E-STOP (`do=estop`).
fn is_estop(query: Option<&str>) -> bool {
    query.is_some_and(|q| q.split('&').any(|pair| pair == "do=estop"))
}

/// After a write's own checks let it through: an E-STOP is pressed here at once, and the feed
/// still gets it as before (a second burst does no harm).
fn press_now(estop: &EstopNow, query: Option<&str>, code: u16) {
    if code == 200 && is_estop(query) {
        if let Some(press) = estop.get() {
            press();
        }
    }
}

/// `--views`: the folders to serve, and the door to the frames.
#[derive(Clone)]
struct ViewsServe {
    dir: PathBuf,
    assets: Option<PathBuf>,
    /// `--maps DIR`: the maps the views stream.
    maps: Option<maps::Maps>,
    door: views::Door,
}

/// The views' node (with ROS) and what the server needs.
fn start_views(
    dir: &std::path::Path,
    assets: Option<&std::path::Path>,
    maps_dir: Option<&std::path::Path>,
    stop: &Arc<AtomicBool>,
    cars: &SharedCars,
) -> Result<ViewsServe> {
    if !dir.join("index.html").is_file() {
        bail!(
            "--views {}: no index.html there (pixi run web-views builds it)",
            dir.display()
        );
    }
    let hub = views::Views::new();
    let door = hub.door();
    #[cfg(feature = "ros")]
    {
        let cars = Arc::clone(cars);
        let domain = cars.lock().unwrap_or_else(|p| p.into_inner()).own();
        let heard = move || {
            let mut c = cars.lock().unwrap_or_else(|p| p.into_inner());
            let own = c.own();
            c.hear_pose(own, Instant::now());
        };
        let _thread = views_ros::start(Arc::new(Mutex::new(hub)), Arc::clone(stop), domain, heard)?;
    }
    #[cfg(not(feature = "ros"))]
    let _ = (hub, stop, cars);
    println!(
        "aav_web: the Views tab is on: /views/ from {}",
        dir.display()
    );
    let maps = match maps_dir {
        Some(m) => {
            let maps = maps::Maps::open(m).map_err(anyhow::Error::msg)?;
            let names: Vec<String> = maps
                .list()
                .into_iter()
                .map(|i| format!("{} (rev {})", i.map, i.rev))
                .collect();
            println!(
                "aav_web: the views stream chunks from {}: {}",
                m.display(),
                if names.is_empty() {
                    "no map yet".to_owned()
                } else {
                    names.join(", ")
                }
            );
            // Each map's rev looked at again every 10 s (a rebuilt layer: a new rev).
            let (again, stop) = (maps.clone(), Arc::clone(stop));
            std::thread::Builder::new()
                .name("maps".into())
                .spawn(move || {
                    let mut next = Instant::now() + maps::REFRESH;
                    while !stop.load(Ordering::SeqCst) {
                        std::thread::sleep(std::time::Duration::from_millis(250));
                        if Instant::now() >= next {
                            again.refresh();
                            next = Instant::now() + maps::REFRESH;
                        }
                    }
                })?;
            Some(maps)
        }
        None => None,
    };
    Ok(ViewsServe {
        dir: dir.to_owned(),
        assets: assets.map(std::path::Path::to_owned),
        maps,
        door,
    })
}

/// Whether a WebSocket comes from this page itself: browsers always send an `Origin` with
/// one, so it must be there, `http://` or `https://`, and this request's own `Host`.
fn ws_origin_ok(host: Option<&str>, origin: Option<&str>) -> bool {
    origin.is_some() && same_origin(host, origin)
}

/// The loader and `manifest.json`: asked again each time (a 304 when unchanged), so a new
/// build is seen at once.
const VIEWS_CACHE: &str = "no-cache";
/// A build's own folder, named by its files' hash (`webgpu-3f2a9c41d0e7/`): it never
/// changes, so a browser keeps it for good and asks nothing.
const BUILD_CACHE: &str = "public, max-age=31536000, immutable";

/// The Cache-Control for a path under `/views/`: [`BUILD_CACHE`] inside a hashed build
/// folder, else [`VIEWS_CACHE`].
fn views_cache(path: &str) -> &'static str {
    let first = path.trim_start_matches('/').split('/').next().unwrap_or("");
    let hashed = first.split_once('-').is_some_and(|(gl, hash)| {
        matches!(gl, "webgpu" | "webgl2")
            && hash.len() == 12
            && hash.bytes().all(|b| b.is_ascii_hexdigit())
    });
    if hashed && path.trim_start_matches('/').len() > first.len() + 1 {
        BUILD_CACHE
    } else {
        VIEWS_CACHE
    }
}
/// How long a browser keeps the campus model's files: they change only with a new map.
const ASSETS_CACHE: &str = "public, max-age=86400";

/// The campus files the loading screen counts (`/views/assets/sizes.json`): the folder's
/// own files and those in these, one level down (not the chunks: they come near the car).
const SIZED_FOLDERS: [&str; 2] = ["meshes", "textures"];

/// Each campus file's size on the wire, for the views' loading screen: its `.gz`'s when
/// `tools/views_assets.py` made one (then it is sent as it is), else its own. JSON:
/// `{"version": 1, "packed": N, "files": {"meshes/road.obj": 690123, ...}}`, `packed`
/// the number with a `.gz`.
fn asset_sizes(dir: &std::path::Path) -> serde_json::Value {
    let mut files = serde_json::Map::new();
    let mut packed = 0;
    let folders = std::iter::once(String::new()).chain(SIZED_FOLDERS.map(|f| format!("{f}/")));
    for prefix in folders {
        let Ok(entries) = std::fs::read_dir(dir.join(&prefix)) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            let name = entry.file_name().to_string_lossy().into_owned();
            if name.ends_with(".gz") || name.starts_with('.') || !path.is_file() {
                continue;
            }
            let gz = std::fs::metadata(path.with_file_name(format!("{name}.gz")));
            let size = match (&gz, entry.metadata()) {
                (Ok(gz), _) => {
                    packed += 1;
                    gz.len()
                }
                (Err(_), Ok(raw)) => raw.len(),
                (Err(_), Err(_)) => continue,
            };
            files.insert(format!("{prefix}{name}"), size.into());
        }
    }
    serde_json::json!({ "version": 1, "packed": packed, "files": files })
}

/// What a socket on `/ws/car/<id>` follows: the car picker's row for it (the `car` frame,
/// first and on change) and, for another car's domain, its ask (keeps it selected).
struct Follow {
    cars: SharedCars,
    id: cars::CarId,
    other: Option<OtherCar>,
}

/// The door to a car's frames: the page's own (`--views`), or another domain's; or why not.
fn car_door(
    id: &str,
    own: Option<&views::Door>,
    cars: &SharedCars,
    others: &Others,
) -> Result<(cars::CarId, views::Door, Option<OtherCar>), String> {
    let id: cars::CarId = id.parse()?;
    let (domain, own_domain) = {
        let c = cars.lock().unwrap_or_else(|p| p.into_inner());
        (c.follow(&id)?, c.own())
    };
    if domain == own_domain {
        let door = own.ok_or("no views here: aav_web --views")?;
        return Ok((id, door.clone(), None));
    }
    let other = others
        .get(&domain)
        .ok_or_else(|| format!("domain {domain} isn't joined"))?;
    let door = other.door.clone().ok_or("no views here: aav_web --views")?;
    Ok((id, door, Some(other.clone())))
}

/// `/ws/car/<id>`, `/views/` and `/views/assets/`; nothing without `--views`.
fn views_routes(
    views: Option<ViewsServe>,
    stop: Arc<AtomicBool>,
    cars: SharedCars,
    others: Arc<Others>,
) -> axum::Router {
    use axum::{
        extract::ws::{rejection::WebSocketUpgradeRejection, WebSocketUpgrade},
        extract::Path,
        http::{header, HeaderMap, HeaderValue, StatusCode},
        response::IntoResponse,
        routing::get,
        Router,
    };
    use tower_http::{
        compression::CompressionLayer, services::ServeDir, set_header::SetResponseHeaderLayer,
    };
    let Some(v) = views else {
        return Router::new();
    };
    let own_door = v.door.clone();
    let car_stop = Arc::clone(&stop);
    let car_maps = v.maps.clone();
    let cache = |value: &'static str| {
        SetResponseHeaderLayer::overriding(header::CACHE_CONTROL, HeaderValue::from_static(value))
    };
    let mut router = Router::new()
        .route(
            "/ws/car/{id}",
            get(
                move |Path(id): Path<String>,
                      headers: HeaderMap,
                      ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>| {
                    let (cars, others) = (Arc::clone(&cars), Arc::clone(&others));
                    let own = own_door.clone();
                    let stop = Arc::clone(&car_stop);
                    let maps = car_maps.clone();
                    async move {
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        if !ws_origin_ok(h(header::HOST), h(header::ORIGIN)) {
                            return (
                                StatusCode::FORBIDDEN,
                                "the views work only from their own page",
                            )
                                .into_response();
                        }
                        let (id, door, other) = match car_door(&id, Some(&own), &cars, &others) {
                            Ok(found) => found,
                            Err(why) => return (StatusCode::NOT_FOUND, why).into_response(),
                        };
                        if let Some(o) = &other {
                            o.ask();
                        }
                        let follow = Follow { cars, id, other };
                        match ws {
                            Ok(ws) => ws.on_upgrade(move |socket| {
                                views_client(socket, door, stop, follow, maps)
                            }),
                            Err(not_a_socket) => not_a_socket.into_response(),
                        }
                    }
                },
            ),
        )
        .nest_service(
            "/views",
            // The .br or .gz the laptop made (tools/web_views.sh): never compressed here.
            Router::new()
                .fallback_service(
                    ServeDir::new(&v.dir)
                        .precompressed_br()
                        .precompressed_gzip(),
                )
                .layer(axum::middleware::from_fn(
                    |request: axum::extract::Request, next: axum::middleware::Next| async move {
                        let cache = views_cache(request.uri().path());
                        let mut response = next.run(request).await;
                        response
                            .headers_mut()
                            .insert(header::CACHE_CONTROL, HeaderValue::from_static(cache));
                        response
                    },
                )),
        );
    if let Some(maps) = &v.maps {
        router = router.merge(maps_routes(maps.clone()));
    }
    if let Some(assets) = &v.assets {
        // Each file's .gz when tools/views_assets.py made one (sent as it is), else the
        // file gzipped as it goes; and the sizes for the loading screen, read each time.
        let dir = assets.clone();
        let sizes = get(move || {
            let dir = dir.clone();
            async move {
                let sizes = tokio::task::spawn_blocking(move || asset_sizes(&dir))
                    .await
                    .unwrap_or_default();
                ([(header::CACHE_CONTROL, VIEWS_CACHE)], axum::Json(sizes))
            }
        });
        router = router
            .route("/views/assets/sizes.json", sizes)
            .nest_service(
                "/views/assets",
                tower::ServiceBuilder::new()
                    .layer(cache(ASSETS_CACHE))
                    .layer(CompressionLayer::new().gzip(true))
                    .service(ServeDir::new(assets).precompressed_gzip()),
            );
    }
    router
}

/// `/api/maps` and `/maps/` (`--maps DIR`): the list, and each map's files as they are on
/// the disk, their `.br` or `.gz` when the browser takes it; nothing compressed here. A
/// file asked for with `?rev=` is cached for good ([`maps::cache_control`]).
fn maps_routes(maps: maps::Maps) -> axum::Router {
    use axum::{
        http::{header, HeaderValue},
        routing::get,
        Router,
    };
    use tower_http::services::ServeDir;
    let listed = maps.clone();
    let streets = streets::Streets::new(maps.dir());
    Router::new()
        .merge(streets_routes(streets))
        .route(
            "/api/maps",
            get(move || {
                let list = listed.list();
                async move { ([(header::CACHE_CONTROL, maps::NO_CACHE)], axum::Json(list)) }
            }),
        )
        .nest_service(
            "/maps",
            Router::new()
                .fallback_service(
                    ServeDir::new(maps.dir())
                        .precompressed_br()
                        .precompressed_gzip(),
                )
                .layer(axum::middleware::from_fn(
                    |request: axum::extract::Request, next: axum::middleware::Next| async move {
                        let cache = maps::cache_control(request.uri().query());
                        let mut response = next.run(request).await;
                        if response.status().is_success() {
                            response
                                .headers_mut()
                                .insert(header::CACHE_CONTROL, HeaderValue::from_static(cache));
                        }
                        response
                    },
                )),
        )
}

/// `/api/streets` and the trimmed lots: the MAP view's street map ([`streets`]). The street
/// map itself is under `/maps/`, sent in the parts the browser asks for.
fn streets_routes(streets: streets::Streets) -> axum::Router {
    use axum::{
        http::{header, StatusCode, Uri},
        response::IntoResponse,
        routing::get,
        Router,
    };
    use tower_http::compression::CompressionLayer;
    let lots = streets.clone();
    Router::new()
        .route(
            "/api/streets",
            get(move || {
                let listed = streets.listed();
                async move {
                    (
                        [(header::CACHE_CONTROL, maps::NO_CACHE)],
                        axum::Json(listed),
                    )
                }
            }),
        )
        .route(
            streets::LOTS,
            get(move |uri: Uri| {
                let lots = lots.clone();
                async move {
                    // 6 MB read and trimmed the first time: off the server's own threads.
                    let text = tokio::task::spawn_blocking(move || lots.lots()).await;
                    let Ok(Some(text)) = text else {
                        return StatusCode::NOT_FOUND.into_response();
                    };
                    let cache = maps::cache_control(uri.query());
                    let kind = (header::CONTENT_TYPE, "application/xml");
                    let headers = [kind, (header::CACHE_CONTROL, cache)];
                    (headers, text.as_str().to_owned()).into_response()
                }
            }),
        )
        .layer(CompressionLayer::new().gzip(true))
}

/// The `car` frame for a followed car, now; `None` if it isn't listed (any more).
fn car_frame(follow: &Follow) -> Option<views_wire::Car> {
    follow
        .cars
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .row(&follow.id, Instant::now())
}

/// Two `car` frames that say the same but for `heard_s`.
fn same_car(a: &views_wire::Car, b: &views_wire::Car) -> bool {
    views_wire::Car {
        heard_s: None,
        ..a.clone()
    } == views_wire::Car {
        heard_s: None,
        ..b.clone()
    }
}

/// How often a followed car's `car` frame is looked at (sent only when it changed).
const CAR_EVERY: std::time::Duration = std::time::Duration::from_secs(1);

/// The most messages a browser may send a second; the rest are ignored.
const ASKS_A_SECOND: u32 = 10;

/// What a socket has asked for, and the rate it asks at (no ROS: tested).
#[derive(Debug, Default)]
struct Asking {
    window: Option<Instant>,
    count: u32,
    /// The cameras asked for, kept while detached too (sent before `attach`).
    cameras: Vec<String>,
    /// Said once a socket: a message ignored.
    warned: bool,
}

impl Asking {
    /// A message from the browser, at `now`: what it asks, or `None` (too many this second,
    /// or not one of the four: ignored, and said once in the log).
    fn take(&mut self, text: &str, now: Instant) -> Option<views_wire::Ask> {
        if self
            .window
            .is_none_or(|t| now.saturating_duration_since(t) >= std::time::Duration::from_secs(1))
        {
            self.window = Some(now);
            self.count = 0;
        }
        self.count += 1;
        let why = if self.count > ASKS_A_SECOND {
            "more than 10 a second".to_owned()
        } else {
            match views_wire::Ask::from_text(text) {
                Ok(ask) => {
                    if let views_wire::Ask::Cameras { list } = &ask {
                        self.cameras.clone_from(list);
                    }
                    return Some(ask);
                }
                Err(e) => e.to_string(),
            }
        };
        if !std::mem::replace(&mut self.warned, true) {
            let short: String = text.chars().take(80).collect();
            eprintln!("aav_web: a views socket's message ignored ({why}): {short}");
        }
        None
    }
}

/// One browser on `/ws/car/<id>`: the car's `car` frame first, the map and its parts, the
/// latest of each selected frame, then every frame, until it goes or the server stops.
/// After `attach`, the attached frames too (the cameras it asked for only), until `detach`
/// or it closes. What it sends changes only what is subscribed: nothing reaches ROS.
async fn views_client(
    mut socket: axum::extract::ws::WebSocket,
    door: views::Door,
    stop: Arc<AtomicBool>,
    follow: Follow,
    maps: Option<maps::Maps>,
) {
    use axum::extract::ws::Message;
    use tokio::sync::broadcast::error::RecvError;
    let message = |w: views_wire::Wire| match w {
        views_wire::Wire::Text(t) => Message::Text(t.into()),
        views_wire::Wire::Binary(b) => Message::Binary(b.into()),
    };
    let mut said = car_frame(&follow);
    let mut parts_said = parts_frame(&follow);
    let mut map_said = maps.as_ref().and_then(maps::Maps::default_map);
    let first = said
        .clone()
        .map(views_wire::Frame::Car)
        .into_iter()
        .chain(map_said.clone().map(views_wire::Frame::Maps))
        .chain(std::iter::once(views_wire::Frame::Parts(
            parts_said.clone(),
        )));
    for frame in first {
        if socket.send(message(frame.to_wire())).await.is_err() {
            return;
        }
    }
    let mut car_next = Instant::now() + CAR_EVERY;
    let (first, mut rx) = door.open();
    for w in first {
        if socket.send(message(w)).await.is_err() {
            return;
        }
    }
    let mut asking = Asking::default();
    // While attached: its attachment (counted by the hub) and its frames.
    let mut attached: Option<(
        views::Attachment,
        tokio::sync::broadcast::Receiver<views::Out>,
    )> = None;
    let mut tick = tokio::time::interval(std::time::Duration::from_millis(200));
    loop {
        let from_attached = async {
            match attached.as_mut() {
                Some((_, rx)) => rx.recv().await,
                None => std::future::pending().await,
            }
        };
        tokio::select! {
            next = rx.recv() => match next {
                Ok(w) => if socket.send(message(w)).await.is_err() { return },
                // A slow browser skips to the newest frames.
                Err(RecvError::Lagged(_)) => {}
                Err(RecvError::Closed) => return,
            },
            next = from_attached => match next {
                Ok(out) => {
                    let wanted = attached.as_ref().is_some_and(|(a, _)| a.wants(&out));
                    if wanted && socket.send(message(out.wire)).await.is_err() {
                        return;
                    }
                }
                Err(RecvError::Lagged(_)) => {}
                Err(RecvError::Closed) => attached = None,
            },
            heard = socket.recv() => match heard {
                None | Some(Err(_)) | Some(Ok(Message::Close(_))) => return,
                Some(Ok(Message::Text(text))) => match asking.take(&text, Instant::now()) {
                    Some(views_wire::Ask::Attach) if attached.is_none() => {
                        let mut a = door.attach();
                        a.set_cameras(asking.cameras.clone(), Instant::now());
                        let (latest, rx) = a.open();
                        for out in latest {
                            if socket.send(message(out.wire)).await.is_err() {
                                return;
                            }
                        }
                        attached = Some((a, rx));
                    }
                    // The page's console: its lines only (logs, states, locks), no lidar.
                    Some(views_wire::Ask::Console) if attached.is_none() => {
                        let a = door.console();
                        let (latest, rx) = a.open();
                        for out in latest {
                            if socket.send(message(out.wire)).await.is_err() {
                                return;
                            }
                        }
                        attached = Some((a, rx));
                    }
                    Some(views_wire::Ask::Detach) => attached = None,
                    Some(views_wire::Ask::Cameras { list }) => {
                        if let Some((a, _)) = attached.as_mut() {
                            a.set_cameras(list, Instant::now());
                        }
                    }
                    Some(views_wire::Ask::Attach | views_wire::Ask::Console) | None => {}
                },
                Some(Ok(_)) => {}
            },
            _ = tick.tick() => {
                if stop.load(Ordering::SeqCst) {
                    let _ = socket.send(Message::Close(None)).await;
                    return;
                }
                if let Some(m) = &maps {
                    let now = m.default_map();
                    if now.is_some() && now != map_said {
                        if let Some(map) = &now {
                            let frame = views_wire::Frame::Maps(map.clone()).to_wire();
                            if socket.send(message(frame)).await.is_err() {
                                return;
                            }
                        }
                        map_said = now;
                    }
                }
                // Another car's domain stays selected while this socket is open.
                if let Some(o) = &follow.other {
                    o.ask();
                }
                if Instant::now() < car_next {
                    continue;
                }
                car_next = Instant::now() + CAR_EVERY;
                let now = car_frame(&follow);
                let changed = match (&said, &now) {
                    (Some(a), Some(b)) => !same_car(a, b),
                    (None, Some(_)) => true,
                    _ => false,
                };
                if changed {
                    if let Some(car) = &now {
                        let frame = views_wire::Frame::Car(car.clone()).to_wire();
                        if socket.send(message(frame)).await.is_err() {
                            return;
                        }
                    }
                }
                said = now;
                let parts = parts_frame(&follow);
                if parts != parts_said {
                    let frame = views_wire::Frame::Parts(parts.clone()).to_wire();
                    if socket.send(message(frame)).await.is_err() {
                        return;
                    }
                    parts_said = parts;
                }
            },
        }
    }
}

/// The followed car's parts, now (the `parts` frame).
fn parts_frame(follow: &Follow) -> views_wire::Parts {
    follow
        .cars
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .parts(follow.id.domain)
}

/// Whether a write (`/api/drive`, `/api/parts`) names a car other than this page's own:
/// then the reason it is refused. No `car=`: the page's own.
fn other_car_write(query: Option<&str>, own: u8) -> Option<String> {
    let named = cars::query_car(query)?;
    match named.parse::<cars::CarId>() {
        Ok(id) if id == cars::CarId::on(own) => None,
        _ => Some(format!(
            "watch only: car {named} is another car's; Drive and the Parts swaps work only on \
             this page's own car (domain {own})"
        )),
    }
}

/// `/api/snapshot?car=<id>`: that car's tabs (the page's own without `car=`), or why not.
fn snapshot_for(
    query: Option<&str>,
    own_latest: &Latest,
    cars: &SharedCars,
    others: &Others,
) -> (u16, String) {
    let read = |l: &Latest| {
        l.read()
            .map(|j| Arc::clone(&j))
            .unwrap_or_else(|p| Arc::clone(&p.into_inner()))
            .as_str()
            .to_owned()
    };
    let Some(named) = cars::query_car(query) else {
        return (200, read(own_latest));
    };
    let found = named.parse::<cars::CarId>().and_then(|id| {
        let c = cars.lock().unwrap_or_else(|p| p.into_inner());
        Ok((c.follow(&id)?, c.own()))
    });
    let (domain, own) = match found {
        Ok(found) => found,
        Err(why) => return (404, serde_json::json!({ "error": why }).to_string()),
    };
    if domain == own {
        return (200, read(own_latest));
    }
    let Some(other) = others.get(&domain) else {
        return (
            404,
            serde_json::json!({ "error": format!("domain {domain} isn't joined") }).to_string(),
        );
    };
    other.ask();
    let json = read(&other.latest);
    if json == "{}" {
        let waiting = format!("starting the watch on domain {domain} (a moment)");
        return (200, serde_json::json!({ "waiting": waiting }).to_string());
    }
    (200, json)
}

/// The Monitor of the car `car=` names (the page's own without it), or why not.
fn monitor_of(
    query: Option<&str>,
    own_monitor: &monitor::Shared,
    cars: &SharedCars,
    others: &Others,
) -> Result<monitor::Shared, (u16, String)> {
    let Some(named) = cars::query_car(query) else {
        return Ok(Arc::clone(own_monitor));
    };
    let (domain, own) = named
        .parse::<cars::CarId>()
        .and_then(|id| {
            let c = cars.lock().unwrap_or_else(|p| p.into_inner());
            Ok((c.follow(&id)?, c.own()))
        })
        .map_err(|why| (404, why))?;
    if domain == own {
        return Ok(Arc::clone(own_monitor));
    }
    others
        .get(&domain)
        .map(|o| Arc::clone(&o.monitor))
        .ok_or_else(|| (404, format!("domain {domain} isn't joined")))
}

/// `/api/monitor?car=<id>&window=&since=&pictures=`: that car's Monitor (it runs while
/// asked), or why not.
fn monitor_json(
    query: Option<&str>,
    own_monitor: &monitor::Shared,
    cars: &SharedCars,
    others: &Others,
) -> (u16, String) {
    match monitor_of(query, own_monitor, cars, others) {
        Ok(m) => {
            let ask = monitor::Ask::from_query(query);
            let now = Instant::now();
            let mut m = m.lock().unwrap_or_else(|p| p.into_inner());
            m.ask(ask.pictures, now);
            let view = m.view(now, ask.window, ask.since);
            drop(m);
            (
                200,
                serde_json::to_string(&view).unwrap_or_else(|_| "{}".into()),
            )
        }
        Err((code, why)) => (code, serde_json::json!({ "error": why }).to_string()),
    }
}

/// What the page's Drive tab hands the feed thread: an input and when it came.
type DriveInputs = mpsc::Sender<(drive::Input, Instant)>;

/// Whether a write comes from this page itself: its `Origin` must be `http://` or
/// `https://` and this request's own `Host` (another web site can't drive the car). A write
/// with no `Origin` is refused (audit 23 Dec): every browser sends one with a POST, and a
/// script (`tools/lab_session.py`) names the page as its origin.
fn same_origin(host: Option<&str>, origin: Option<&str>) -> bool {
    match (host, origin) {
        (Some(host), Some(origin)) => {
            origin
                .strip_prefix("http://")
                .or_else(|| origin.strip_prefix("https://"))
                == Some(host)
        }
        (Some(_), None) => false,
        (None, _) => false,
    }
}

/// Does a write come from this page, and for this page's own car (domain `own`)?
fn from_this_page(
    query: Option<&str>,
    headers: &axum::http::HeaderMap,
    own: u8,
    what: &str,
) -> Result<(), String> {
    use axum::http::header;
    if let Some(why) = other_car_write(query, own) {
        return Err(why);
    }
    let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
    if same_origin(h(header::HOST), h(header::ORIGIN)) {
        Ok(())
    } else {
        Err(format!("{what} works only from its own page"))
    }
}

/// `POST /api/drive?do=<name>`: one Drive input, or why not.
fn drive_reply(
    drive: Option<&Mutex<DriveInputs>>,
    query: Option<&str>,
    host: Option<&str>,
    origin: Option<&str>,
) -> (u16, &'static str) {
    let Some(tx) = drive else {
        return (
            403,
            "the Drive tab is off: aav_web --drive (drive:=true) turns it on",
        );
    };
    if !same_origin(host, origin) {
        return (403, "the Drive tab works only from its own page");
    }
    let input = query
        .into_iter()
        .flat_map(|q| q.split('&'))
        .find_map(|pair| pair.strip_prefix("do="))
        .and_then(drive::Input::from_name);
    let Some(input) = input else {
        return (
            400,
            "do: speed_up, speed_down, left, right, centre, stop, go, up or estop",
        );
    };
    let sent = tx
        .lock()
        .map(|tx| tx.send((input, Instant::now())).is_ok())
        .unwrap_or(false);
    if sent {
        (200, "{\"ok\":true}")
    } else {
        (503, "the feed has stopped")
    }
}

/// What the page's Lab hands the feed thread: a press, and when it came.
type LabInputs = mpsc::Sender<(lab::Input, Instant)>;

/// `POST /api/lab?do=<name>`: one Lab press, or why not.
fn lab_reply(
    lab: Option<&Mutex<LabInputs>>,
    query: Option<&str>,
    host: Option<&str>,
    origin: Option<&str>,
) -> (u16, &'static str) {
    let Some(tx) = lab else {
        return (
            403,
            "the Lab page is off: aav_web --lab DIR (lab:=) turns it on",
        );
    };
    if !same_origin(host, origin) {
        return (403, "the Lab page works only from its own page");
    }
    let input = query.and_then(lab::Input::from_query);
    let Some(input) = input else {
        return (
            400,
            "do: one of the Lab page's buttons (limp, mark_left, accelerate, record, bake...)",
        );
    };
    let sent = tx
        .lock()
        .map(|tx| tx.send((input, Instant::now())).is_ok())
        .unwrap_or(false);
    if sent {
        (200, "{\"ok\":true}")
    } else {
        (503, "the feed has stopped")
    }
}

/// `GET /api/places/fit?bag=<name>`: a recording's Allan picture
/// (`REPO/bags/<name>/fit/allan/allan.svg`, written by ⑤ Process). Only a plain name: no
/// other file can be read.
fn allan_picture(repo: &Path, query: Option<&str>) -> Option<String> {
    let bag = query?
        .split('&')
        .find_map(|pair| pair.strip_prefix("bag="))
        .and_then(places::plain)?;
    std::fs::read_to_string(repo.join("bags").join(bag).join("fit/allan/allan.svg")).ok()
}

/// What the page's Places tab (Hall, Lot, Campus) hands the feed thread: a press, and when.
type PlacesInputs = mpsc::Sender<(places::Input, Instant)>;

/// The hall's scene folder: `REPO/maps/scenes/NAME`.
fn hall_scene(repo: &Path, name: &str) -> PathBuf {
    repo.join("maps").join("scenes").join(name)
}

/// `POST /api/places?do=<name>[&course=..&follower=..]`: one press, or why not.
fn places_reply(
    places: Option<&Mutex<PlacesInputs>>,
    query: Option<&str>,
    host: Option<&str>,
    origin: Option<&str>,
) -> (u16, &'static str) {
    let Some(tx) = places else {
        return (
            403,
            "the Places pages are off: aav_web --places REPO (places:=) turns them on",
        );
    };
    if !same_origin(host, origin) {
        return (403, "the Places pages work only from their own page");
    }
    let Some(input) = query.and_then(places::Input::from_query) else {
        return (
            400,
            "do: one of the Places pages' buttons (straight, profile, learn, bake, lot_run...)",
        );
    };
    let sent = tx
        .lock()
        .map(|tx| tx.send((input, Instant::now())).is_ok())
        .unwrap_or(false);
    if sent {
        (200, "{\"ok\":true}")
    } else {
        (503, "the feed has stopped")
    }
}

/// The lots and courses (`tools/courses.py --page`), asked again at most every 30 s.
fn courses_page(repo: &Path, kept: &Mutex<Option<(Instant, String)>>) -> String {
    tool_page(repo, "tools/courses.py", kept)
}

/// The Campus page's areas and which the recorded drives mapped (`tools/campus_areas.py
/// --page`), kept 30 s like the courses.
fn campus_page(repo: &Path, kept: &Mutex<Option<(Instant, String)>>) -> String {
    tool_page(repo, "tools/campus_areas.py", kept)
}

/// A tool's `--page` JSON, run in the repository, kept 30 s; its error as `{"error": ...}`.
fn tool_page(repo: &Path, tool: &str, kept: &Mutex<Option<(Instant, String)>>) -> String {
    let mut kept = kept.lock().unwrap_or_else(|p| p.into_inner());
    if let Some((at, text)) = kept.as_ref() {
        if at.elapsed() < Duration::from_secs(30) {
            return text.clone();
        }
    }
    let out = std::process::Command::new("python3")
        .args([tool, "--page"])
        .current_dir(repo)
        .stdin(std::process::Stdio::null())
        .output();
    let text = match out {
        Ok(o) if o.status.success() => String::from_utf8_lossy(&o.stdout).trim().to_owned(),
        Ok(o) => {
            serde_json::json!({"error": String::from_utf8_lossy(&o.stderr).trim()}).to_string()
        }
        Err(e) => serde_json::json!({"error": format!("python3 {tool}: {e}")}).to_string(),
    };
    *kept = Some((Instant::now(), text.clone()));
    text
}

/// What the page's Parts tab hands the feed thread: a swap (slot, part) to check and ask for.
type Swaps = mpsc::Sender<(String, String)>;

/// `POST /api/parts?slot=<slot>&part=<part>`: one swap handed on, or why not. The feed
/// thread checks it (`parts::PartsTab::check`) before the keeper is asked.
fn parts_reply(
    swaps: Option<&Mutex<Swaps>>,
    query: Option<&str>,
    host: Option<&str>,
    origin: Option<&str>,
) -> (u16, &'static str) {
    let Some(tx) = swaps else {
        return (
            403,
            "the Parts tab is read only: aav_web --parts (parts:=true) adds the swaps",
        );
    };
    if !same_origin(host, origin) {
        return (403, "the Parts tab works only from its own page");
    }
    let Some(swap) = parts::parse_query(query) else {
        return (400, "slot and part: names such as slot=gps&part=world");
    };
    let sent = tx.lock().map(|tx| tx.send(swap).is_ok()).unwrap_or(false);
    if sent {
        (202, "{\"ok\":true}")
    } else {
        (503, "the feed has stopped")
    }
}

/// HTTPS beside HTTP: where, and the team certificate's files.
struct Tls {
    addr: SocketAddr,
    cert: PathBuf,
    key: PathBuf,
}

/// The names a request's `Host` may carry (the design, section 8): `localhost`, this
/// computer's name and `<name>.local`, the `--host` names, and any IP address. DNS
/// rebinding needs a name the attacker controls, so an IP is safe to let through.
#[derive(Clone, Debug)]
struct Hosts(Vec<String>);

impl Hosts {
    /// This computer's names and `extra` (`--host`).
    fn here(extra: &[String]) -> Self {
        let own = gethostname::gethostname()
            .to_string_lossy()
            .to_ascii_lowercase();
        Self::new(&own, extra)
    }

    fn new(own: &str, extra: &[String]) -> Self {
        let own = own.trim_end_matches(".local");
        let mut names = vec!["localhost".to_owned()];
        if !own.is_empty() {
            names.push(own.to_owned());
            names.push(format!("{own}.local"));
        }
        names.extend(extra.iter().map(|h| h.to_ascii_lowercase()));
        Self(names)
    }

    /// Whether a `Host` (with or without its port) is one of ours.
    fn allows(&self, host: &str) -> bool {
        let name = match host.strip_prefix('[') {
            // [::1]:8780
            Some(rest) => rest.split(']').next().unwrap_or(""),
            None => host.rsplit_once(':').map_or(host, |(name, port)| {
                if port.bytes().all(|b| b.is_ascii_digit()) {
                    name
                } else {
                    host
                }
            }),
        };
        let name = name.trim_end_matches('.').to_ascii_lowercase();
        name.parse::<std::net::IpAddr>().is_ok() || self.0.contains(&name)
    }
}

/// Every request: its `Host` (HTTP/2 sends the URI's authority instead: copied into `Host`,
/// so the Origin checks see it) must be one of [`Hosts`], else 421.
async fn check_host(
    hosts: Hosts,
    mut request: axum::extract::Request,
    next: axum::middleware::Next,
) -> axum::response::Response {
    use axum::{
        http::{header, HeaderValue, StatusCode},
        response::IntoResponse,
    };
    if !request.headers().contains_key(header::HOST) {
        if let Some(value) = request
            .uri()
            .authority()
            .and_then(|a| HeaderValue::from_str(a.as_str()).ok())
        {
            request.headers_mut().insert(header::HOST, value);
        }
    }
    let host = request
        .headers()
        .get(header::HOST)
        .and_then(|h| h.to_str().ok());
    match host {
        Some(host) if hosts.allows(host) => next.run(request).await,
        _ => (
            StatusCode::MISDIRECTED_REQUEST,
            "aav_web: not a name this server answers to (aav_web --host NAME adds one)",
        )
            .into_response(),
    }
}

/// One line onto the end of a session's record (the ESP32's echoes, beside the feed's).
fn append_line(path: &std::path::Path, line: &str) -> std::io::Result<()> {
    use std::io::Write as _;
    let mut f = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)?;
    writeln!(f, "{line}")
}

/// What [`serve`] serves, from the command line.
struct Served {
    addr: SocketAddr,
    tls: Option<Tls>,
    hosts: Hosts,
    drive: Option<Mutex<DriveInputs>>,
    swaps: Option<Mutex<Swaps>>,
    views: Option<ViewsServe>,
    /// The Tests tab (`--ladder`).
    tests: Option<Arc<ladder::Tests>>,
    /// The Lab page (`--lab DIR`): its presses go to the feed; DIR holds the scene.
    lab: Option<(Mutex<LabInputs>, PathBuf)>,
    /// The Places tab's Hall, Lot and Campus (`--places REPO`): presses, the repository,
    /// the hall's scene.
    places: Option<(Mutex<PlacesInputs>, PathBuf, PathBuf)>,
    /// The Rust ESP32's direct socket, from `--esp32` (`lab::esp32_direct_url`).
    esp32_direct: Option<String>,
    /// The car picker, and the other cars' domains (`--domains`).
    cars: SharedCars,
    others: Arc<Others>,
    /// The page's own car's Monitor (the Car tab); the others' are in `others`.
    own_monitor: monitor::Shared,
    /// The Health tab's store (this car's nodes only).
    own_health: health::Shared,
    /// The Eyes tab: this car's front camera and what it has picked up.
    own_eyes: eyes::Shared,
    /// Whose car it is.
    own_hand: hand::Shared,
    /// The E-STOP, pressed straight from the handlers.
    estop: EstopNow,
    /// May a recording be copied now ([`download`]).
    may_copy: download::Gate,
    /// Whose maps the car runs on; `None` without `--places`.
    picker: Option<maps_pick::Shared>,
    /// Who drives, on a virtual car.
    drivers: drivers::Shared,
    /// `car-test` from the Tests tab.
    car_test: cartest::Shared,
}

/// The web server, until `stop`: plain HTTP, and with [`Tls`] HTTPS beside it.
fn serve(served: Served, latest: Latest, stop: Arc<AtomicBool>) -> Result<()> {
    let Served {
        addr,
        tls,
        hosts,
        drive,
        swaps,
        views,
        tests,
        lab,
        places,
        esp32_direct,
        cars,
        others,
        own_monitor,
        own_health,
        own_eyes,
        own_hand,
        estop,
        may_copy,
        picker,
        drivers,
        car_test,
    } = served;
    use axum::{
        http::{header, HeaderMap, StatusCode, Uri},
        response::{Html, IntoResponse},
        routing::{get, post},
        Router,
    };
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()?;
    let drive_on = drive.is_some();
    let views_on = views.is_some();
    let showcase = about::Showcase::from_env();
    let views = views_routes(
        views,
        Arc::clone(&stop),
        Arc::clone(&cars),
        Arc::clone(&others),
    );
    let own = cars.lock().unwrap_or_else(|p| p.into_inner()).own();
    // A write for this page's own car, from this page itself.
    let ours = move |query: Option<&str>, headers: &HeaderMap| {
        if let Some(why) = other_car_write(query, own) {
            return Err(why);
        }
        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
        if same_origin(h(header::HOST), h(header::ORIGIN)) {
            Ok(())
        } else {
            Err("this works only from its own page".to_owned())
        }
    };
    let who = Arc::clone(&drivers);
    let testing = Arc::clone(&car_test);
    let done = runtime.block_on(async move {
        tokio::spawn(drivers::watch(Arc::clone(&drivers)));
        tokio::spawn(cartest::watch(Arc::clone(&car_test)));
        let html: Arc<str> = page().into();
        let (estop_drive, estop_lab, estop_places) =
            (Arc::clone(&estop), Arc::clone(&estop), estop);
        let drive = Arc::new(drive);
        let swaps = Arc::new(swaps);
        let lab_dir = lab.as_ref().map(|(_, dir)| dir.clone());
        let lab = Arc::new(lab.map(|(tx, _)| tx));
        let downloads = download::routes(places.as_ref().map(|(_, r, _)| r.as_path()), may_copy);
        let places_dirs = places
            .as_ref()
            .map(|(_, repo, scene)| (repo.clone(), scene.clone()));
        let places = Arc::new(places.map(|(tx, _, _)| tx));
        let courses: Arc<Mutex<Option<(Instant, String)>>> = Arc::default();
        let campus: Arc<Mutex<Option<(Instant, String)>>> = Arc::default();
        // One held button at a time, whichever tab or phone (holds.rs).
        let holds_drive: Arc<Mutex<holds::Holds>> = Arc::default();
        let (holds_lab, holds_places) = (Arc::clone(&holds_drive), Arc::clone(&holds_drive));
        // GET only, but for the Drive tab's one POST (refused without --drive).
        let app = Router::new()
            .route("/", get(move || async move { Html(html.to_string()) }))
            .route(
                "/api/drive",
                post(move |uri: Uri, headers: HeaderMap| {
                    let drive = Arc::clone(&drive);
                    let estop = Arc::clone(&estop_drive);
                    let holds = Arc::clone(&holds_drive);
                    async move {
                        if let Some(why) = other_car_write(uri.query(), own) {
                            return (
                                StatusCode::FORBIDDEN,
                                [(header::CACHE_CONTROL, "no-store")],
                                why,
                            );
                        }
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        let held = holds
                            .lock()
                            .unwrap_or_else(|p| p.into_inner())
                            .judge(uri.query(), Instant::now());
                        let (code, text) = match held {
                            holds::Verdict::Refuse(why) => (409, why),
                            holds::Verdict::Drop => (200, "{\"ok\":true}"),
                            holds::Verdict::Pass => drive_reply(
                                drive.as_ref().as_ref(),
                                uri.query(),
                                h(header::HOST),
                                h(header::ORIGIN),
                            ),
                        };
                        press_now(&estop, uri.query(), code);
                        let code = StatusCode::from_u16(code).unwrap_or(StatusCode::FORBIDDEN);
                        (code, [(header::CACHE_CONTROL, "no-store")], text.to_owned())
                    }
                }),
            )
            .route(
                "/api/parts",
                post(move |uri: Uri, headers: HeaderMap| {
                    let swaps = Arc::clone(&swaps);
                    async move {
                        if let Some(why) = other_car_write(uri.query(), own) {
                            return (
                                StatusCode::FORBIDDEN,
                                [(header::CACHE_CONTROL, "no-store")],
                                why,
                            );
                        }
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        let (code, text) = parts_reply(
                            swaps.as_ref().as_ref(),
                            uri.query(),
                            h(header::HOST),
                            h(header::ORIGIN),
                        );
                        let code = StatusCode::from_u16(code).unwrap_or(StatusCode::FORBIDDEN);
                        (code, [(header::CACHE_CONTROL, "no-store")], text.to_owned())
                    }
                }),
            )
            .route(
                "/api/lab",
                post(move |uri: Uri, headers: HeaderMap| {
                    let lab = Arc::clone(&lab);
                    let estop = Arc::clone(&estop_lab);
                    let holds = Arc::clone(&holds_lab);
                    async move {
                        if let Some(why) = other_car_write(uri.query(), own) {
                            return (
                                StatusCode::FORBIDDEN,
                                [(header::CACHE_CONTROL, "no-store")],
                                why,
                            );
                        }
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        let held = holds
                            .lock()
                            .unwrap_or_else(|p| p.into_inner())
                            .judge(uri.query(), Instant::now());
                        let (code, text) = match held {
                            holds::Verdict::Refuse(why) => (409, why),
                            holds::Verdict::Drop => (200, "{\"ok\":true}"),
                            holds::Verdict::Pass => lab_reply(
                                lab.as_ref().as_ref(),
                                uri.query(),
                                h(header::HOST),
                                h(header::ORIGIN),
                            ),
                        };
                        press_now(&estop, uri.query(), code);
                        let code = StatusCode::from_u16(code).unwrap_or(StatusCode::FORBIDDEN);
                        (code, [(header::CACHE_CONTROL, "no-store")], text.to_owned())
                    }
                }),
            )
            .route(
                "/api/places",
                post(move |uri: Uri, headers: HeaderMap| {
                    let places = Arc::clone(&places);
                    let estop = Arc::clone(&estop_places);
                    let holds = Arc::clone(&holds_places);
                    async move {
                        if let Some(why) = other_car_write(uri.query(), own) {
                            return (
                                StatusCode::FORBIDDEN,
                                [(header::CACHE_CONTROL, "no-store")],
                                why,
                            );
                        }
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        let held = holds
                            .lock()
                            .unwrap_or_else(|p| p.into_inner())
                            .judge(uri.query(), Instant::now());
                        let (code, text) = match held {
                            holds::Verdict::Refuse(why) => (409, why),
                            holds::Verdict::Drop => (200, "{\"ok\":true}"),
                            holds::Verdict::Pass => places_reply(
                                places.as_ref().as_ref(),
                                uri.query(),
                                h(header::HOST),
                                h(header::ORIGIN),
                            ),
                        };
                        press_now(&estop, uri.query(), code);
                        let code = StatusCode::from_u16(code).unwrap_or(StatusCode::FORBIDDEN);
                        (code, [(header::CACHE_CONTROL, "no-store")], text.to_owned())
                    }
                }),
            )
            .route(
                "/api/places/courses",
                get({
                    let repo = places_dirs.as_ref().map(|(r, _)| r.clone());
                    move || {
                        let (repo, courses) = (repo.clone(), Arc::clone(&courses));
                        async move {
                            let body = match repo {
                                Some(repo) => tokio::task::spawn_blocking(move || {
                                    courses_page(&repo, &courses)
                                })
                                .await
                                .unwrap_or_else(|_| "null".into()),
                                None => "null".into(),
                            };
                            (
                                [
                                    (header::CONTENT_TYPE, "application/json"),
                                    (header::CACHE_CONTROL, "no-store"),
                                ],
                                body,
                            )
                        }
                    }
                }),
            )
            .route(
                "/api/places/campus",
                get({
                    let repo = places_dirs.as_ref().map(|(r, _)| r.clone());
                    move || {
                        let (repo, campus) = (repo.clone(), Arc::clone(&campus));
                        async move {
                            let body = match repo {
                                Some(repo) => {
                                    tokio::task::spawn_blocking(move || campus_page(&repo, &campus))
                                        .await
                                        .unwrap_or_else(|_| "null".into())
                                }
                                None => "null".into(),
                            };
                            (
                                [
                                    (header::CONTENT_TYPE, "application/json"),
                                    (header::CACHE_CONTROL, "no-store"),
                                ],
                                body,
                            )
                        }
                    }
                }),
            )
            .route(
                "/api/places/fit",
                get({
                    let repo = places_dirs.as_ref().map(|(r, _)| r.clone());
                    move |uri: Uri| {
                        let repo = repo.clone();
                        async move {
                            match repo.and_then(|r| allan_picture(&r, uri.query())) {
                                Some(svg) => (
                                    StatusCode::OK,
                                    [
                                        (header::CONTENT_TYPE, "image/svg+xml"),
                                        (header::CACHE_CONTROL, "no-store"),
                                    ],
                                    svg,
                                ),
                                None => (
                                    StatusCode::NOT_FOUND,
                                    [
                                        (header::CONTENT_TYPE, "text/plain"),
                                        (header::CACHE_CONTROL, "no-store"),
                                    ],
                                    "no Allan picture for that recording".to_owned(),
                                ),
                            }
                        }
                    }
                }),
            )
            .route(
                "/api/places/scene",
                get({
                    let scene = places_dirs.as_ref().map(|(_, s)| s.clone());
                    move || {
                        let scene = scene.clone();
                        async move {
                            let cells = scene.as_deref().and_then(lab::scene_cells);
                            let body = match cells {
                                Some((resolution, frame, cells)) => serde_json::json!({
                                    "resolution": resolution, "frame": frame, "cells": cells}),
                                None => serde_json::Value::Null,
                            };
                            ([(header::CACHE_CONTROL, "no-store")], axum::Json(body))
                        }
                    }
                }),
            )
            .route(
                "/api/lab/esp32",
                get({
                    let direct = esp32_direct.clone();
                    let on = lab_dir.is_some();
                    move || async move {
                        // The pedal and steering cards go to the ESP32 directly when this
                        // answers (and the Rust ESP32 says who is connected); ROS otherwise.
                        let body = serde_json::json!({
                            "direct": if on { direct } else { None }});
                        ([(header::CACHE_CONTROL, "no-store")], axum::Json(body))
                    }
                })
                .post({
                    let dir = lab_dir.clone();
                    move |uri: Uri, headers: HeaderMap, body: String| async move {
                        let h = |name| headers.get(name).and_then(|v| v.to_str().ok());
                        let refused = if dir.is_none() {
                            Some("the Lab page is off".to_string())
                        } else if !same_origin(h(header::HOST), h(header::ORIGIN)) {
                            Some("the Lab page works only from its own page".to_string())
                        } else {
                            other_car_write(uri.query(), own)
                        };
                        if let Some(why) = refused {
                            return (StatusCode::FORBIDDEN, why);
                        }
                        let stamp = panel_core::calibration::utc_stamp(
                            std::time::SystemTime::now()
                                .duration_since(std::time::UNIX_EPOCH)
                                .map_or(0, |d| d.as_secs()),
                        );
                        match (lab::esp32_echo_record(&body, &stamp), dir) {
                            (Some(line), Some(dir)) => {
                                match append_line(&dir.join("session.log"), &line) {
                                    Ok(()) => (StatusCode::OK, "{\"ok\":true}".to_string()),
                                    Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
                                }
                            }
                            _ => (StatusCode::BAD_REQUEST, "not an ESP32 echo".to_string()),
                        }
                    }
                }),
            )
            .route(
                "/api/lab/scene",
                get(move || {
                    let dir = lab_dir.clone();
                    async move {
                        let cells = dir.as_deref().and_then(lab::scene_cells);
                        let body = match cells {
                            Some((resolution, frame, cells)) => serde_json::json!({
                                "resolution": resolution, "frame": frame, "cells": cells}),
                            None => serde_json::Value::Null,
                        };
                        ([(header::CACHE_CONTROL, "no-store")], axum::Json(body))
                    }
                }),
            )
            .route(
                "/api/health",
                get(move || {
                    let health = Arc::clone(&own_health);
                    async move {
                        let body = health
                            .lock()
                            .unwrap_or_else(std::sync::PoisonError::into_inner)
                            .json(Instant::now());
                        ([(header::CACHE_CONTROL, "no-store")], axum::Json(body))
                    }
                }),
            )
            .route(
                "/api/monitor",
                get({
                    let (cars, others, mine) = (
                        Arc::clone(&cars),
                        Arc::clone(&others),
                        Arc::clone(&own_monitor),
                    );
                    move |uri: Uri| {
                        let (cars, others, mine) =
                            (Arc::clone(&cars), Arc::clone(&others), Arc::clone(&mine));
                        async move {
                            let (code, json) = monitor_json(uri.query(), &mine, &cars, &others);
                            (
                                StatusCode::from_u16(code).unwrap_or(StatusCode::NOT_FOUND),
                                [
                                    (header::CONTENT_TYPE, "application/json"),
                                    (header::CACHE_CONTROL, "no-store"),
                                ],
                                json,
                            )
                        }
                    }
                }),
            )
            .route(
                "/api/monitor/picture",
                get({
                    let (cars, others, mine) = (
                        Arc::clone(&cars),
                        Arc::clone(&others),
                        Arc::clone(&own_monitor),
                    );
                    move |uri: Uri| {
                        let (cars, others, mine) =
                            (Arc::clone(&cars), Arc::clone(&others), Arc::clone(&mine));
                        async move {
                            let jpeg = monitor_of(uri.query(), &mine, &cars, &others)
                                .ok()
                                .zip(monitor::query_camera(uri.query()))
                                .and_then(|(m, name)| {
                                    m.lock()
                                        .unwrap_or_else(|p| p.into_inner())
                                        .picture(name, Instant::now())
                                });
                            match jpeg {
                                Some(j) => (
                                    StatusCode::OK,
                                    [
                                        (header::CONTENT_TYPE, "image/jpeg"),
                                        (header::CACHE_CONTROL, "no-store"),
                                    ],
                                    j.as_ref().clone(),
                                ),
                                None => (
                                    StatusCode::NOT_FOUND,
                                    [
                                        (header::CONTENT_TYPE, "text/plain"),
                                        (header::CACHE_CONTROL, "no-store"),
                                    ],
                                    b"no picture".to_vec(),
                                ),
                            }
                        }
                    }
                }),
            )
            .route(
                "/api/snapshot",
                get({
                    let (cars, others) = (Arc::clone(&cars), Arc::clone(&others));
                    move |uri: Uri| {
                        let (latest, cars, others) =
                            (Arc::clone(&latest), Arc::clone(&cars), Arc::clone(&others));
                        async move {
                            let (code, json) = snapshot_for(uri.query(), &latest, &cars, &others);
                            // The page names its tab: only the heavy parts it draws.
                            let json = match snapshot::Tab::from_query(uri.query()) {
                                Some(tab) if code == 200 => {
                                    snapshot::for_tab(&json, tab, snapshot::heavy_held(uri.query()))
                                }
                                _ => json,
                            };
                            (
                                StatusCode::from_u16(code).unwrap_or(StatusCode::NOT_FOUND),
                                [
                                    (header::CONTENT_TYPE, "application/json"),
                                    (header::CACHE_CONTROL, "no-store"),
                                ],
                                json,
                            )
                        }
                    }
                }),
            )
            .route(
                "/api/about",
                get(move || {
                    let about = about::About::here(views_on, &showcase);
                    async move { ([(header::CACHE_CONTROL, "no-store")], axum::Json(about)) }
                }),
            )
            .route(
                "/api/cars",
                get(move || {
                    let cars = Arc::clone(&cars);
                    async move {
                        let rows = cars
                            .lock()
                            .unwrap_or_else(|p| p.into_inner())
                            .listed(Instant::now());
                        ([(header::CACHE_CONTROL, "no-store")], axum::Json(rows))
                    }
                }),
            )
            .merge(views)
            .merge(results::routes(
                tests.as_ref().map(|t| t.root().to_path_buf()),
            ))
            .merge(ladder::routes(tests, same_origin))
            .merge(downloads)
            .merge(eyes::routes(own_eyes))
            .merge(jobs::routes())
            .merge(hand::routes(own_hand, ours))
            .merge(drivers::routes(Arc::clone(&drivers), ours))
            .merge(cartest::routes(car_test, ours))
            .merge(always::routes(
                places_dirs.as_ref().map(|(r, _)| r.clone()),
                ours,
            ))
            .merge(picker.map_or_else(Router::new, |p| {
                maps_pick::routes(p, move |query, headers| {
                    from_this_page(query, headers, own, "the maps' pick")
                })
            }))
            .fallback(|| async { (StatusCode::NOT_FOUND, "not here").into_response() })
            .layer(axum::middleware::from_fn(move |request, next| {
                check_host(hosts.clone(), request, next)
            }));
        let secure = match tls {
            Some(tls) => Some(serve_tls(tls, app.clone(), Arc::clone(&stop)).await?),
            None => None,
        };
        let listener = tokio::net::TcpListener::bind(addr)
            .await
            .with_context(|| format!("listening on {addr}"))?;
        println!(
            "aav_web: http://{addr}/ ({})",
            if drive_on {
                "the Drive tab sends: --drive"
            } else {
                "read only"
            }
        );
        let plain = axum::serve(listener, app)
            .with_graceful_shutdown(async move {
                while !stop.load(Ordering::SeqCst) {
                    tokio::time::sleep(std::time::Duration::from_millis(200)).await;
                }
            })
            .await
            .context("serving");
        if let Some(secure) = secure {
            secure.await.context("the HTTPS server")??;
        }
        plain
    });
    // A driver this page started ends with it.
    who.lock().unwrap_or_else(|p| p.into_inner()).close();
    testing.lock().unwrap_or_else(|p| p.into_inner()).close();
    done
}

/// HTTPS on `tls.addr` with the team certificate (rustls, ring), until `stop`; HTTP/2 or
/// 1.1, as the browser offers (ALPN).
async fn serve_tls(
    tls: Tls,
    app: axum::Router,
    stop: Arc<AtomicBool>,
) -> Result<tokio::task::JoinHandle<Result<()>>> {
    let config = axum_server::tls_rustls::RustlsConfig::from_pem_file(&tls.cert, &tls.key)
        .await
        .with_context(|| {
            format!(
                "--tls-cert {} --tls-key {} (pixi run tls makes them)",
                tls.cert.display(),
                tls.key.display()
            )
        })?;
    let handle = axum_server::Handle::new();
    let watch = handle.clone();
    tokio::spawn(async move {
        while !stop.load(Ordering::SeqCst) {
            tokio::time::sleep(std::time::Duration::from_millis(200)).await;
        }
        watch.graceful_shutdown(Some(std::time::Duration::from_secs(2)));
    });
    let addr = tls.addr;
    let server = axum_server::bind_rustls(addr, config).handle(handle.clone());
    let task = tokio::spawn(async move {
        server
            .serve(app.into_make_service())
            .await
            .with_context(|| format!("HTTPS on {addr}"))
    });
    // Bound, or why not, before the plain server says it is up.
    if handle.listening().await.is_none() {
        return match task.await {
            Ok(Err(e)) => Err(e),
            _ => bail!("HTTPS on {addr}: never listened"),
        };
    }
    println!("aav_web: https://{addr}/ (the team certificate: WebGPU in the Views tab)");
    Ok(task)
}

#[cfg(feature = "ros")]
mod feed {
    //! The news, on a thread of its own: ROS (listen-only) and the ESP32's lines into the
    //! panel's state every 5 ms, then a snapshot five times a second.

    use std::{
        sync::{atomic::Ordering, Arc},
        thread::{self, JoinHandle},
        time::{Duration, Instant},
    };

    use anyhow::{Context as _, Result};
    use hud_core::health::Health;
    use panel_core::{
        config::PanelConfig,
        state::{PanelState, Row, Update},
        vehicle::Vehicle,
    };
    use panel_feed::{
        esp32::Esp32Reader,
        ros::{RosSource, Watch, WatchKind},
        source::DataSource as _,
    };

    use crate::{
        contract::{Contract, Seen},
        drive::{self, DriveView, WebDrive},
        lab::{self, Lab, LabView, Monitor, MonitorView},
        lab_ros, nodes,
        parts::{PartsTab, PartsView},
        parts_ros, places,
        snapshot::{self, PageCar, Ros},
        FeedLinks, Latest, Options,
    };

    /// How often the news is taken: an update's time is when it was taken, so this is the
    /// delays' resolution.
    const DRAIN: Duration = Duration::from_millis(5);
    /// How often the page's snapshot is made.
    const EVERY: Duration = Duration::from_millis(200);

    /// The topics the NODES view only times, as a listener watches them.
    pub fn watch_of(watched: &[(String, bool)]) -> Vec<Watch> {
        watched
            .iter()
            .map(|(topic, latched)| Watch {
                topic: topic.clone(),
                kind: if *latched {
                    WatchKind::LatchedGrid
                } else {
                    WatchKind::Odometry
                },
            })
            .collect()
    }

    /// What one car's tabs read (`/api/snapshot`), from its listener: the page's own car's,
    /// or another domain's (`cars_ros`). The same rules for both.
    pub struct TabsInput<'a> {
        pub state: &'a PanelState,
        pub config: &'a PanelConfig,
        pub contract: &'a Contract,
        pub profile: &'a str,
        pub watched: &'a [(String, bool)],
        pub ros: &'a RosSource,
        pub drive: DriveView,
        pub parts: PartsView,
        pub car: PageCar,
        pub lab: Option<LabView>,
        pub monitor: Option<MonitorView>,
        pub places: Option<places::PlacesView>,
    }

    /// The tabs' JSON; `None` if it won't serialise.
    pub fn tabs_json(t: TabsInput<'_>, now: Instant) -> Option<String> {
        let seen: Option<Vec<Seen>> = t.ros.topics().map(|topics| {
            topics
                .into_iter()
                .map(|t| Seen {
                    name: t.name,
                    types: t.types,
                    publishers: t.publishers,
                    publisher_nodes: t.publisher_nodes,
                })
                .collect()
        });
        let ros_tab = Ros::judge(t.contract, t.profile, seen.as_deref());
        let on_graph = t.ros.nodes();
        let graph = seen
            .as_deref()
            .zip(on_graph.as_deref())
            .map(|(topics, nodes)| nodes::Graph { topics, nodes });
        let facts = snapshot::facts(t.state, t.config, t.watched, &t.ros.heard(), now);
        let nodes_view = nodes::judge(t.contract, t.profile, graph, &facts);
        let snap = snapshot::WithDrive {
            snapshot: snapshot::build(t.state, ros_tab, nodes_view, now),
            drive: t.drive,
            parts: t.parts,
            car: t.car,
            lab: t.lab,
            monitor: t.monitor,
            places: t.places,
        };
        serde_json::to_string(&snap).ok()
    }

    /// Puts a snapshot where the server reads it.
    pub fn publish(latest: &Latest, json: String) {
        if let Ok(mut l) = latest.write() {
            *l = Arc::new(json);
        }
    }

    /// Appends the Lab's record to its session file; a failure is said, not fatal.
    fn write_session(path: &std::path::Path, lines: &[String]) {
        use std::io::Write as _;
        let written = path
            .parent()
            .map_or(Ok(()), std::fs::create_dir_all)
            .and_then(|()| {
                let mut f = std::fs::OpenOptions::new()
                    .create(true)
                    .append(true)
                    .open(path)?;
                lines.iter().try_for_each(|l| writeln!(f, "{l}"))
            });
        if let Err(e) = written {
            eprintln!(
                "aav_web: the Lab's record not written to {}: {e}",
                path.display()
            );
        }
        for l in lines {
            println!("aav_web lab: {l}");
        }
    }

    /// Starts the feed's thread, joined to the server by `links`.
    pub fn start(
        args: Vec<String>,
        opts: &Options,
        contract: Contract,
        links: FeedLinks,
    ) -> Result<JoinHandle<()>> {
        let FeedLinks {
            latest,
            stop,
            inputs,
            swaps,
            lab_inputs,
            places_inputs,
            cars,
            estop,
            may_copy,
            which_car,
            place_gate,
        } = links;
        let own = cars.lock().unwrap_or_else(|p| p.into_inner()).own();
        // The Parts tab: its own node and thread; swaps go there only once checked here.
        let parts_news: parts_ros::News = Default::default();
        let (keeper_tx, keeper_rx) = std::sync::mpsc::channel();
        let _parts_thread = parts_ros::start(
            opts.parts,
            Arc::clone(&parts_news),
            keeper_rx,
            Arc::clone(&cars),
            Arc::clone(&stop),
        )?;
        let parts_tab = PartsTab::new(opts.parts);
        let mut config = match &opts.config {
            Some(path) => PanelConfig::from_yaml(
                &std::fs::read_to_string(path).with_context(|| format!("{}", path.display()))?,
            )?,
            None => PanelConfig::default(),
        };
        if let Some(url) = &opts.esp32 {
            config.esp32_url = url.clone();
        }
        // The Nodes view's timed topics: the EKFs, navsat_transform's odometry, the map.
        let watched = nodes::watch_list(&contract, &opts.profile);
        let watch = watch_of(&watched);
        // Read only, or (--drive) a listener that also sends the buttons and the E-STOP.
        let (mut ros, config) = if opts.drive || opts.lab.is_some() || opts.places.is_some() {
            if opts.drive {
                println!(
                    "aav_web: the Drive tab is ON (--drive): /drivers/buttons/cmd_vel, /safety/estop"
                );
            }
            if let Some(dir) = &opts.lab {
                println!(
                    "aav_web: the Lab page is ON (--lab {}{}): /drivers/buttons/steering_calibration, \
                     the pedals on /drivers/buttons/cmd_vel",
                    dir.display(),
                    if opts.stands { ", --stands" } else { "" }
                );
            }
            if let Some(repo) = &opts.places {
                println!(
                    "aav_web: the Places pages are ON (--places {}{}): the hall's held moves on \
                     /drivers/buttons/cmd_vel, AMCL's start on /localization/amcl/initial_pose, \
                     the tools in their own process groups",
                    repo.display(),
                    if opts.hall { ", --hall" } else { "" }
                );
            }
            RosSource::listen_and_drive(args, config, "web", watch, opts.lab.is_some())?
        } else {
            RosSource::listen(args, config, "web", watch)?
        };
        let presser = ros.estop_presser();
        let _ = estop.set(Box::new(move || presser.press()));
        let mut drive = WebDrive::new(opts.drive, &config, &Vehicle::default());
        let mut lab = Lab::new(
            opts.lab.is_some(),
            opts.stands,
            opts.lab.clone().unwrap_or_default(),
            config.calibration(),
        );
        let mut still = crate::maps_pick::Still::default();
        let mut places = places::Places::new(
            opts.places.is_some(),
            opts.hall,
            opts.places.clone().unwrap_or_default(),
            opts.places
                .as_deref()
                .map(|r| crate::hall_scene(r, &opts.hall_scene))
                .unwrap_or_default(),
        );
        let places_news: Arc<std::sync::Mutex<places::News>> = Arc::default();
        let (amcl_tx, amcl_rx) = std::sync::mpsc::channel();
        let (mark_tx, mark_rx) = std::sync::mpsc::channel::<String>();
        // ② Watch's lines and the Body panel, filled by web_lab.
        let watch: Arc<std::sync::Mutex<crate::watch::Watch>> = Arc::default();
        if opts.preroll && places.is_enabled() {
            let stamp = panel_core::calibration::utc_stamp(
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |d| d.as_secs()),
            );
            places.start_preroll(Instant::now(), &stamp);
        }
        let monitor: Arc<std::sync::Mutex<Monitor>> = Arc::default();
        let (arm_tx, arm_rx) = std::sync::mpsc::channel::<bool>();
        let (cloud_tx, clouds) = std::sync::mpsc::sync_channel::<lab_ros::Cloud>(2);
        let _lab_thread = if opts.lab.is_some() || opts.places.is_some() {
            Some(lab_ros::start(
                cloud_tx,
                Arc::clone(&monitor),
                Arc::clone(&places_news),
                lab_ros::Asks {
                    amcl_starts: opts.places.is_some().then_some(amcl_rx),
                    marks: opts.places.is_some().then_some(mark_rx),
                    arms: opts.lab.is_some().then_some(arm_rx),
                },
                opts.places.is_some().then(|| Arc::clone(&watch)),
                Arc::clone(&stop),
            )?)
        } else {
            None
        };
        let places_session = opts
            .places
            .as_deref()
            .map(|r| crate::hall_scene(r, &opts.hall_scene).join("session.log"));
        let session = opts.lab.as_ref().map(|d| d.join("session.log"));
        // The Lab's checklist: its ticks saved per session in the Lab's folder.
        let mut checklist = opts.lab.as_ref().map(|d| {
            crate::lab_list::Checklist::open(
                d,
                &panel_core::calibration::utc_stamp(
                    std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map_or(0, |d| d.as_secs()),
                ),
            )
        });
        // twist_mux's latest output, and when: the Lab's takeover check.
        let mut mux: Option<(panel_core::buttons::Command, Instant)> = None;
        let mut esp32 = match config.esp32().context("esp32_url")? {
            Some(url) => {
                println!("aav_web: reading the ESP32's status lines from {url} (read only)");
                Some(Esp32Reader::start(url)?)
            }
            None => None,
        };
        let profile = opts.profile.clone();
        let mut state = PanelState::new(config.stale_after());
        state
            .graphs
            .set_frame_steering_sign(config.frame_steering_sign);
        Ok(thread::Builder::new().name("feed".into()).spawn(move || {
            let mut next_snapshot = Instant::now();
            while !stop.load(Ordering::SeqCst) && !ros.has_stopped() {
                let now = Instant::now();
                for update in ros.drain(now) {
                    if let Update::Mux(c) = &update {
                        drive.observe_mux(*c, now);
                        mux = Some((*c, now));
                    }
                    state.apply(update, now);
                }
                // ⑤ Process on the real car: no driving while its job runs (GO's heartbeat
                // dropped, so the Drive tab lets go within 0.2 s).
                let processing = places.processing_on_car(state.kind());
                for (input, at) in inputs.try_iter() {
                    if processing && input == drive::Input::Go {
                        continue;
                    }
                    drive.input(input, at);
                }
                for (slot, part) in swaps.try_iter() {
                    let mut news = parts_news.lock().unwrap_or_else(|p| p.into_inner());
                    if slot == crate::parts::VIRTUAL_SLOT {
                        // Not a part: the virtual things' switch, which judges it itself.
                        match crate::parts::virtual_switch(&part) {
                            Some(_) => {
                                let _ = keeper_tx.send((slot, part));
                            }
                            None => news.virtual_answer = Some(format!("{part}: on or off")),
                        }
                        continue;
                    }
                    match parts_tab.check(&news, state.kind(), &slot, &part) {
                        Some(why) => news.answer = Some((slot, part, false, why)),
                        None => {
                            let _ = keeper_tx.send((slot, part));
                        }
                    }
                }
                let stamp = panel_core::calibration::utc_stamp(
                    std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map_or(0, |d| d.as_secs()),
                );
                let lab_seen = lab::Seen {
                    kind: state.kind(),
                    estop: state.estop_on(),
                    mux: mux
                        .filter(|(_, at)| now.duration_since(*at) < Duration::from_millis(300))
                        .map(|(c, _)| c),
                    speed: state.speed(now),
                    raw: state.fresh_raw(now),
                    // Only a fresh reading: the throttle cap fails closed without one.
                    throttle: matches!(state.health(Row::Throttle, now), Health::Ok(_))
                        .then_some(state.throttle)
                        .flatten()
                        .map(|a| (a.command, a.measured)),
                    brake: matches!(state.health(Row::Brake, now), Health::Ok(_))
                        .then_some(state.brake)
                        .flatten()
                        .map(|a| (a.command, a.measured)),
                    // One driver at a time: the Drive tab's GO, as last sent, or the
                    // hall's held move.
                    drive_sending: drive.view().sending.is_some() || places.holding(),
                };
                let mut lab_out = (None, None);
                // Each cloud of cubes to the Lab's room and to ① Map, live (the car's pose
                // in odom from web_lab's odometry).
                let car = monitor.lock().unwrap_or_else(|p| p.into_inner()).car;
                for (frame, points) in clouds.try_iter() {
                    if lab.is_enabled() {
                        lab.cubes(&frame, &points);
                    }
                    places.cloud(&points, car);
                }
                if lab.is_enabled() {
                    for (input, at) in lab_inputs.try_iter() {
                        // ⑤ Process on the real car: the pedals are refused meanwhile.
                        if processing && matches!(input, lab::Input::Pedal(_) | lab::Input::Arm) {
                            continue;
                        }
                        match (input, checklist.as_mut()) {
                            (lab::Input::Tick(step, done), Some(c)) => c.tick(step, done, &stamp),
                            (lab::Input::NewSession, Some(c)) => c.new_session(&stamp),
                            _ => lab.input(input, at, &lab_seen, &stamp),
                        }
                    }
                    lab_out = lab.step(now, &lab_seen, &stamp);
                    // The steering steps: recorded, then fitted, by the Places page.
                    let (started, ended) = lab.take_steer_events();
                    if started {
                        places.steer_started(now, &stamp);
                    }
                    if ended {
                        places.steer_ended(&stamp);
                    }
                    if let Some(c) = checklist.as_mut() {
                        let (imu_still, steering_steps) = places.lab_evidence();
                        c.observe(
                            &crate::lab_list::Evidence {
                                imu_still,
                                steering_steps,
                                ..lab.evidence()
                            },
                            &stamp,
                        );
                    }
                    if lab.take_estop() {
                        ros.press_estop();
                    }
                    if let Some(on) = lab.take_arming() {
                        let _ = arm_tx.send(on);
                    }
                    let lines = lab.take_record();
                    if let (false, Some(path)) = (lines.is_empty(), &session) {
                        write_session(path, &lines);
                    }
                }
                *which_car.lock().unwrap_or_else(|p| p.into_inner()) = lab_seen.kind;
                let places_seen = places::Seen {
                    kind: lab_seen.kind,
                    estop: lab_seen.estop,
                    mux: lab_seen.mux,
                    drive_sending: drive.view().sending.is_some(),
                    lab_sending: lab_out.0.is_some(),
                };
                let news = places_news
                    .lock()
                    .unwrap_or_else(|p| p.into_inner())
                    .clone();
                let mut hall_out = None;
                if places.is_enabled() {
                    for (input, at) in places_inputs.try_iter() {
                        places.input(input, at, &places_seen, &news, &stamp);
                    }
                    hall_out = places.step(now, &places_seen, &news, &stamp);
                    *may_copy.lock().unwrap_or_else(|p| p.into_inner()) = places.parked();
                    let armed = monitor
                        .lock()
                        .unwrap_or_else(|p| p.into_inner())
                        .armed
                        .filter(|(_, at)| now.saturating_duration_since(*at) <= lab::ARMED_FRESH)
                        .map(|(armed, _)| armed);
                    let moment = crate::maps_pick::Moment {
                        kind: state.kind(),
                        speed: state.seen_speed(now),
                        driving: places_seen.drive_sending
                            || places_seen.lab_sending
                            || hall_out.is_some()
                            || places_seen
                                .mux
                                .is_some_and(|c| c.speed != 0.0 || c.yaw_rate != 0.0),
                        armed,
                        working: places.working(),
                    };
                    *place_gate.lock().unwrap_or_else(|p| p.into_inner()) =
                        still.update(moment, now);
                    if places.take_estop() {
                        ros.press_estop();
                    }
                    if let Some(p) = places.take_amcl_start() {
                        let _ = amcl_tx.send(p);
                    }
                    for text in places.take_marks() {
                        let _ = mark_tx.send(text);
                    }
                    let lines = places.take_record();
                    if let (false, Some(path)) = (lines.is_empty(), &places_session) {
                        if let Some(dir) = path.parent() {
                            let _ = std::fs::create_dir_all(dir);
                        }
                        write_session(path, &lines);
                    }
                }
                if drive.is_enabled() || lab.is_enabled() || places.is_enabled() {
                    let seen = drive::Seen {
                        kind: state.kind(),
                        estop: state.estop_on(),
                        steer: state.seen_steer(now),
                        speed: state.seen_speed(now),
                        no_timeout_lock: state.no_timeout_lock,
                    };
                    let command = drive.step(&seen, now);
                    if drive.take_estop() {
                        ros.press_estop();
                    }
                    // One driver: the Lab's pedals refuse while the Drive tab sends and stop
                    // when it starts (lab.rs), so at most one of the two is Some, but for
                    // the pedal's 0.5 s of zeros after it stopped for the Drive tab.
                    let (pedal, calibration) = lab_out;
                    // Sent only while this loop runs (hud-core's heartbeat, 10 a second).
                    // The hall's held moves refuse while either sends, too (places.rs).
                    ros.frame_drawn(pedal.or(hall_out).or(command), calibration);
                }
                if let Some(e) = esp32.as_mut() {
                    for update in e.drain() {
                        state.apply(update, now);
                    }
                }
                if now >= next_snapshot {
                    next_snapshot = now + EVERY;
                    // The page's own car in the picker: heard here, with or without --views.
                    if let Some(&at) = ros.heard().get(crate::cars::POSE).and_then(|v| v.last()) {
                        cars.lock()
                            .unwrap_or_else(|p| p.into_inner())
                            .hear_pose(own, at);
                    }
                    let parts = {
                        let news = parts_news.lock().unwrap_or_else(|p| p.into_inner());
                        parts_tab.view(&news, state.kind())
                    };
                    let tabs = TabsInput {
                        state: &state,
                        config: &config,
                        contract: &contract,
                        profile: &profile,
                        watched: &watched,
                        ros: &ros,
                        drive: drive.view(),
                        parts,
                        lab: lab.is_enabled().then(|| {
                            let mut v = lab.view(now, &lab_seen);
                            v.checklist = checklist.as_ref().map(crate::lab_list::Checklist::view);
                            let m = monitor.lock().unwrap_or_else(|p| p.into_inner());
                            v.arm_said.clone_from(&m.arm_said);
                            v.armed = m
                                .armed
                                .filter(|(_, at)| {
                                    now.saturating_duration_since(*at) <= lab::ARMED_FRESH
                                })
                                .map(|(armed, _)| armed);
                            drop(m);
                            v
                        }),
                        monitor: (lab.is_enabled() || places.is_enabled())
                            .then(|| monitor.lock().unwrap_or_else(|p| p.into_inner()).view()),
                        places: places
                            .is_enabled()
                            .then(|| places.view(now, &places_seen, &news))
                            .map(|mut v| {
                                v.watch =
                                    Some(watch.lock().unwrap_or_else(|p| p.into_inner()).view(now));
                                v
                            }),
                        car: PageCar {
                            id: own.to_string(),
                            domain: own,
                            own: true,
                        },
                    };
                    if let Some(json) = tabs_json(tabs, now) {
                        publish(&latest, json);
                    }
                }
                thread::sleep(DRAIN);
            }
            // Ctrl-C (the node's handler) or the node failed: the server stops too, and the
            // record strip's recorders close their bags.
            places.shut();
            stop.store(true, Ordering::SeqCst);
        })?)
    }
}

#[cfg(not(feature = "ros"))]
mod feed {
    use std::thread::JoinHandle;

    use anyhow::{bail, Result};

    use crate::{contract::Contract, FeedLinks, Options};

    pub fn start(
        _args: Vec<String>,
        _opts: &Options,
        _contract: Contract,
        _links: FeedLinks,
    ) -> Result<JoinHandle<()>> {
        bail!("aav_web was built without ROS (--no-default-features): only its tests run")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_do_estop_is_the_estop() {
        assert!(is_estop(Some("do=estop")));
        assert!(is_estop(Some("car=abc&do=estop")));
        assert!(!is_estop(Some("do=estopx")));
        assert!(!is_estop(Some("do=stop")));
        assert!(!is_estop(None));
    }

    #[test]
    fn an_estop_is_pressed_only_once_its_checks_pass() {
        let estop: EstopNow = Arc::default();
        let count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let c = Arc::clone(&count);
        let _ = estop.set(Box::new(move || {
            c.fetch_add(1, Ordering::SeqCst);
        }));
        press_now(&estop, Some("do=estop"), 403);
        press_now(&estop, Some("do=go"), 200);
        assert_eq!(count.load(Ordering::SeqCst), 0);
        press_now(&estop, Some("do=estop"), 200);
        assert_eq!(count.load(Ordering::SeqCst), 1);
    }

    fn args(a: &[&str]) -> Vec<String> {
        std::iter::once("aav_web")
            .chain(a.iter().copied())
            .map(str::to_owned)
            .collect()
    }

    #[test]
    fn the_allan_picture_is_read_only_by_a_plain_name() {
        let repo = std::env::temp_dir().join(format!("web-fit-{}", std::process::id()));
        let dir = repo.join("bags/2026-12-20_100000_lab-imu-still/fit/allan");
        std::fs::create_dir_all(&dir).expect("dir");
        std::fs::write(dir.join("allan.svg"), "<svg/>").expect("w");
        assert_eq!(
            allan_picture(&repo, Some("bag=2026-12-20_100000_lab-imu-still")).as_deref(),
            Some("<svg/>")
        );
        assert!(allan_picture(&repo, Some("bag=../../etc")).is_none());
        assert!(allan_picture(&repo, Some("bag=other")).is_none());
        assert!(allan_picture(&repo, None).is_none());
        let _ = std::fs::remove_dir_all(&repo);
    }

    #[test]
    fn the_defaults_listen_on_this_computer_only() {
        let o = Options::parse(&args(&[])).expect("ok");
        assert_eq!(
            (o.bind.as_str(), o.port, o.profile.as_str()),
            ("127.0.0.1", 8780, "car")
        );
        let o = Options::parse(&args(&[
            "--profile",
            "virtual",
            "--esp32",
            "",
            "--ros-args",
            "-r",
            "x",
        ]))
        .expect("ok");
        assert_eq!(o.profile, "virtual");
        assert!(o.esp32.is_none());
        assert!(Options::parse(&args(&["--profile", "moon"])).is_err());
        assert!(Options::parse(&args(&["--port"])).is_err());
    }

    #[test]
    fn the_page_reads_the_snapshot_and_writes_only_the_drive_tab() {
        let page = page();
        assert!(page.contains("/api/snapshot"));
        // Its writes: the Drive tab to /api/drive, the Parts tab to /api/parts, the Tests tab to
        // /api/ladder/run and stop, the Places tab's Lab to /api/lab, its Hall, Lot and Campus to
        // /api/places, the ESP32's echoes into the Lab's record (/api/lab/esp32), and the
        // E-STOP's retries (pressEstop: only those three routes' do=estop).
        // And the held buttons' beats (`beat`, holds.rs): the same three routes.
        assert_eq!(page.matches("method: \"POST\"").count(), 13);
        assert!(page.contains("\"/api/hand?do=\" + what"));
        assert!(page.contains("\"/api/always?\" + query"));
        assert!(page.contains("\"/api/cartest?\" + query"));
        assert!(page.contains("\"/api/places/maps?do=pick"));
        assert!(page.contains("\"/api/drivers?\" + query"));
        assert_eq!(page.matches("beat(\"/api/").count(), 3);
        for url in ["/api/drive?do=go", "/api/lab?do=", "/api/places?do="] {
            assert!(page.contains(&format!("beat(\"{url}\"")), "{url}");
        }
        assert_eq!(page.matches("pressEstop(\"/api/").count(), 3);
        for url in [
            "/api/drive?do=estop",
            "/api/lab?do=estop",
            "/api/places?do=estop",
        ] {
            assert!(page.contains(&format!("pressEstop(\"{url}\"")), "{url}");
        }
        assert!(page.contains("\"/api/lab?do=\""));
        assert!(page.contains("\"/api/places?do=\""));
        assert!(page.contains("\"/api/lab/esp32\""));
        assert!(page.contains("\"/api/ladder/\" + what"));
        assert!(page.contains("\"/api/drive?do=\""));
        assert!(page.contains("\"/api/parts?slot=\""));
        assert!(page.contains("data-tab=\"parts\"") && page.contains("s.parts"));
        for verb in ["DELETE", "PUT", "XMLHttpRequest"] {
            assert!(!page.contains(verb), "the page has {verb}");
        }
        // Two sockets: the Views tab's console (step 5), which says only `console` (what is
        // subscribed, never anything in ROS); and the Lab's, to the Rust ESP32's /direct
        // (its bench, inside the firmware's rules), only where /api/lab/esp32 names one.
        assert_eq!(page.matches("new WebSocket(").count(), 2);
        assert_eq!(page.matches(".send(").count(), 3);
        assert!(page.contains("ws.send(JSON.stringify({t: \"console\"}))"));
        assert!(page.contains("ws.send(\"hello orin page\")"));
        assert!(page.contains("espWs.send(t)"));
        assert!(
            !page.contains("http://") && !page.contains("https://"),
            "the page loads from the internet"
        );
        for marker in [
            "/*AAV_CSS*/",
            "<!--AAV_RAVEN-->",
            "/*AAV_JS*/",
            "/*RESULTS_JS*/",
            "<!--HEALTH_SECTION-->",
            "/*HEALTH_JS*/",
            "/*ROBOT_JS*/",
        ] {
            assert!(!page.contains(marker), "{marker} left in");
        }
        assert!(page.contains("#E91C24") && page.contains("class=\"raven\""));
        // The Nodes tab: its rows and the "why" dropdown, drawn from the snapshot's nodes.
        assert!(page.contains("data-tab=\"nodes\"") && page.contains("<details class=\"why"));
        assert!(page.contains("s.nodes"));
    }

    #[test]
    fn places_is_the_home_and_the_side_is_just_links() {
        // Places as the home, step 6; the side bar just its links, no headings (Ben, 20 Dec:
        // they looked clickable), Inside renamed System. Clicked in a browser:
        // tools/tests/test_web_page_tabs.py.
        let page = page();
        let at = |w: &str| page.find(w).unwrap_or(usize::MAX);
        let side: Vec<usize> = ["places", "drive", "car", "tests", "system"]
            .iter()
            .map(|t| at(&format!("<button data-top=\"{t}\"")))
            .collect();
        assert!(side.windows(2).all(|w| w[0] < w[1]) && side[4] < usize::MAX);
        assert!(!page.contains("class=\"grp\"") && !page.contains(">Inside<"));
        // A toggle with no true or false flips: the highlight bug.
        assert!(!page.contains("x.dataset.inside"));
        assert!(page.contains("<section id=\"places\" class=\"on\">"));
        assert!(page.contains("let tab = \"places\""));
        // Every System tab on its own bar and under the side's System; each section there.
        for t in ["nodes", "ros", "hops", "parts", "views"] {
            assert!(page.contains(&format!("<section id=\"{t}\"")), "{t}");
            assert!(page.contains(&format!("data-tab=\"{t}\"")), "{t}");
        }
        // The steps on every place, and the strip.
        for id in [
            "rec-strip",
            "pl-maplive",
            "pl-watch",
            "pl-test",
            "pl-process",
        ] {
            assert!(page.contains(&format!("id=\"{id}\"")), "{id}");
        }
    }

    #[test]
    fn no_id_twice_on_the_page() {
        // Two elements with one id: $() finds the first, and the other's drawing throws
        // (the Hall's map canvas and ① Map's card, 19 Dec).
        let page = page();
        let mut seen = std::collections::BTreeSet::new();
        for part in page.split(" id=\"").skip(1) {
            let id = part.split('"').next().unwrap_or_default();
            assert!(seen.insert(id.to_string()), "id {id} twice");
        }
    }

    #[test]
    fn the_test_track_is_a_place() {
        // Places as the home, step 7: the Lot's panel (cones, Real / Virtual) in its own place,
        // the strip's place `test_track`, Real greyed until the lot is mapped.
        let page = page();
        let places = page.find("data-place=\"lab\"").unwrap_or(usize::MAX);
        let track = page
            .find("data-place=\"lot\">Test track<")
            .unwrap_or(usize::MAX);
        let campus = page.find("data-place=\"campus\"").unwrap_or(usize::MAX);
        assert!(places < track && track < campus && campus < usize::MAX);
        for w in [
            "id=\"pl-track\"",
            "id=\"pl-track-slot\"",
            "\"test_track\"",
            "!lotMapped",
        ] {
            assert!(page.contains(w), "{w}");
        }
    }

    #[test]
    fn the_lab_is_off_by_default_and_from_its_own_page_only() {
        let o = Options::parse(&args(&[])).expect("ok");
        assert!(o.lab.is_none() && !o.stands);
        assert!(o.places.is_none() && !o.hall && o.hall_scene == "hall" && !o.preroll);
        let o = Options::parse(&args(&[
            "--places",
            "/r",
            "--hall",
            "--hall-scene",
            "hall-4",
        ]))
        .expect("ok");
        assert_eq!(o.places, Some(PathBuf::from("/r")));
        assert!(o.hall && o.hall_scene == "hall-4");
        assert!(Options::parse(&args(&["--hall-scene", "../x"])).is_err());
        let host = Some("127.0.0.1:8780");
        let own = Some("http://127.0.0.1:8780");
        assert_eq!(places_reply(None, Some("do=straight"), host, own).0, 403);
        let (ptx, prx) = mpsc::channel();
        let pon = Mutex::new(ptx);
        assert_eq!(
            places_reply(Some(&pon), Some("do=straight"), host, own).0,
            200
        );
        assert_eq!(
            places_reply(
                Some(&pon),
                Some("do=straight"),
                host,
                Some("http://evil.example")
            )
            .0,
            403
        );
        assert_eq!(places_reply(Some(&pon), Some("do=fly"), host, own).0, 400);
        assert_eq!(prx.try_iter().count(), 1);
        let o = Options::parse(&args(&["--lab", "/tmp/lab", "--stands"])).expect("ok");
        assert_eq!(o.lab, Some(PathBuf::from("/tmp/lab")));
        assert!(o.stands);
        assert!(Options::parse(&args(&["--lab", ""]))
            .expect("ok")
            .lab
            .is_none());
        let host = Some("127.0.0.1:8780");
        let own = Some("http://127.0.0.1:8780");
        assert_eq!(lab_reply(None, Some("do=limp"), host, own).0, 403);
        let (tx, rx) = mpsc::channel();
        let on = Mutex::new(tx);
        assert_eq!(
            lab_reply(Some(&on), Some("do=accelerate"), host, own).0,
            200
        );
        assert_eq!(
            lab_reply(
                Some(&on),
                Some("do=limp"),
                host,
                Some("http://evil.example")
            )
            .0,
            403
        );
        assert_eq!(lab_reply(Some(&on), Some("do=fly"), host, own).0, 400);
        let got: Vec<lab::Input> = rx.try_iter().map(|(i, _)| i).collect();
        assert_eq!(got, [lab::Input::Pedal(lab::Pedal::Accelerate)]);
    }

    #[test]
    fn drive_is_off_by_default_and_from_its_own_page_only() {
        assert!(!Options::parse(&args(&[])).expect("ok").drive);
        assert!(Options::parse(&args(&["--drive"])).expect("ok").drive);
        let host = Some("127.0.0.1:8780");
        let own = Some("http://127.0.0.1:8780");
        let (code, why) = drive_reply(None, Some("do=go"), host, own);
        assert_eq!(code, 403, "{why}");
        let (tx, rx) = mpsc::channel();
        let on = Mutex::new(tx);
        assert_eq!(drive_reply(Some(&on), Some("do=go"), host, own).0, 200);
        assert_eq!(
            drive_reply(Some(&on), Some("do=go"), host, None).0,
            403,
            "no Origin: refused"
        );
        assert_eq!(
            drive_reply(
                Some(&on),
                Some("do=speed_up"),
                host,
                Some("http://127.0.0.1:8780")
            )
            .0,
            200
        );
        assert_eq!(
            drive_reply(Some(&on), Some("do=go"), host, Some("http://evil.example")).0,
            403
        );
        assert_eq!(drive_reply(Some(&on), Some("do=fly"), host, own).0, 400);
        assert_eq!(drive_reply(Some(&on), None, None, None).0, 403, "no Host");
        let got: Vec<drive::Input> = rx.try_iter().map(|(i, _)| i).collect();
        assert_eq!(
            got,
            [
                drive::Input::Go,
                drive::Input::Press(panel_core::buttons::Press::SpeedUp)
            ]
        );
    }

    #[test]
    fn the_built_in_contract_reads() {
        assert!(
            contract::Contract::from_yaml(CONTRACT)
                .expect("reads")
                .len()
                > 50
        );
    }

    #[test]
    fn parts_swaps_only_with_the_switch_and_from_its_own_page() {
        assert!(!Options::parse(&args(&[])).expect("ok").parts);
        assert!(Options::parse(&args(&["--parts"])).expect("ok").parts);
        let host = Some("127.0.0.1:8780");
        let own = Some("http://127.0.0.1:8780");
        let q = Some("slot=gps&part=world");
        assert_eq!(parts_reply(None, q, host, own).0, 403);
        let (tx, rx) = mpsc::channel();
        let on = Mutex::new(tx);
        assert_eq!(parts_reply(Some(&on), q, host, own).0, 202);
        assert_eq!(
            parts_reply(Some(&on), q, host, None).0,
            403,
            "no Origin: refused"
        );
        assert_eq!(
            parts_reply(Some(&on), q, host, Some("http://evil.example")).0,
            403
        );
        assert_eq!(parts_reply(Some(&on), Some("slot=gps"), host, own).0, 400);
        let got: Vec<(String, String)> = rx.try_iter().collect();
        assert_eq!(got, [("gps".to_owned(), "world".to_owned())]);
    }

    fn views_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("aav-web-views-{name}-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("assets-src")).expect("a folder");
        std::fs::create_dir_all(dir.join(BUILD)).expect("a folder");
        std::fs::write(dir.join("index.html"), "<canvas id=\"views\"></canvas>").expect("written");
        std::fs::write(dir.join("manifest.json"), "{}").expect("written");
        // A build's file with its .br and .gz beside it, as tools/web_views.sh leaves them.
        let wasm = dir.join(BUILD).join("aav_web_views_bg.wasm");
        std::fs::write(&wasm, b"\0asm plain").expect("written");
        std::fs::write(wasm.with_extension("wasm.br"), b"brotli").expect("written");
        std::fs::write(wasm.with_extension("wasm.gz"), b"gzip").expect("written");
        std::fs::write(dir.join("assets-src/chunks.yaml"), "size: 64\n".repeat(100))
            .expect("written");
        // A mesh with its .gz beside it (tools/views_assets.py), and a picture without.
        std::fs::create_dir_all(dir.join("assets-src/meshes")).expect("a folder");
        std::fs::write(
            dir.join("assets-src/meshes/road.obj"),
            "v 0 0 0\n".repeat(100),
        )
        .expect("written");
        std::fs::write(
            dir.join("assets-src/meshes/road.obj.gz"),
            b"made on the laptop",
        )
        .expect("written");
        dir
    }

    fn ask(
        router: axum::Router,
        uri: &str,
        headers: &[(&str, &str)],
    ) -> (u16, axum::http::HeaderMap) {
        use tower::ServiceExt as _;
        let mut request = axum::http::Request::builder().uri(uri);
        for (k, v) in headers {
            request = request.header(*k, *v);
        }
        let request = request.body(axum::body::Body::empty()).expect("a request");
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("a runtime");
        let response = runtime
            .block_on(router.oneshot(request))
            .expect("an answer");
        (response.status().as_u16(), response.headers().clone())
    }

    /// A hashed build folder, as tools/web_views.sh names one.
    const BUILD: &str = "webgpu-3f2a9c41d0e7";

    /// A car picker with only this page's own car (61), and no other domain.
    fn no_cars() -> (SharedCars, Arc<Others>) {
        (
            Arc::new(Mutex::new(cars::Cars::new(61, &[]))),
            Arc::new(Others::new()),
        )
    }

    #[test]
    fn domains_are_the_watched_ones_and_default_to_none() {
        assert!(Options::parse(&args(&[])).unwrap().domains.is_empty());
        let o = Options::parse(&args(&["--domains", "42,61-62"])).unwrap();
        assert_eq!(o.domains, vec![42, 61, 62]);
        assert!(Options::parse(&args(&["--domains", ""]))
            .unwrap()
            .domains
            .is_empty());
        // A test domain is never joined as another car's (only as the page's own).
        assert!(Options::parse(&args(&["--domains", "140"])).is_err());
    }

    #[test]
    fn writes_are_only_for_the_pages_own_car() {
        assert_eq!(other_car_write(Some("do=go"), 61), None);
        assert_eq!(other_car_write(Some("do=go&car=61"), 61), None);
        let why = other_car_write(Some("do=go&car=42"), 61).expect("refused");
        assert!(
            why.contains("watch only") && why.contains("domain 61"),
            "{why}"
        );
        assert!(other_car_write(Some("slot=gps&part=world&car=62"), 61).is_some());
        assert!(other_car_write(Some("car=61@x"), 61).is_some());
        assert!(other_car_write(Some("car=nonsense"), 61).is_some());
    }

    #[test]
    fn a_snapshot_is_the_cars_asked_for() {
        let own: Latest = Arc::new(RwLock::new(Arc::new("{\"rows\":[]}".to_owned())));
        let cars: SharedCars = Arc::new(Mutex::new(cars::Cars::new(61, &[62])));
        let other = OtherCar {
            latest: Arc::new(RwLock::new(Arc::new("{}".to_owned()))),
            door: None,
            wanted: Wanted::default(),
            monitor: monitor::Monitor::shared(),
        };
        let others: Others = [(62, other.clone())].into_iter().collect();
        assert_eq!(
            snapshot_for(None, &own, &cars, &others),
            (200, "{\"rows\":[]}".into())
        );
        assert_eq!(
            snapshot_for(Some("car=61"), &own, &cars, &others).1,
            "{\"rows\":[]}"
        );
        // Another car's: asked for (so its watch starts), and "waiting" until its first.
        let (code, json) = snapshot_for(Some("car=62"), &own, &cars, &others);
        assert_eq!(code, 200);
        assert!(json.contains("waiting"), "{json}");
        assert!(other.wanted.lock().unwrap().is_some(), "asked for");
        *other.latest.write().unwrap() = Arc::new("{\"rows\":[1]}".to_owned());
        assert_eq!(
            snapshot_for(Some("car=62"), &own, &cars, &others).1,
            "{\"rows\":[1]}"
        );
        // A domain not joined, or not a car.
        assert_eq!(snapshot_for(Some("car=63"), &own, &cars, &others).0, 404);
        assert_eq!(snapshot_for(Some("car=x"), &own, &cars, &others).0, 404);
    }

    #[test]
    fn a_cars_socket_needs_a_joined_domain_and_its_own_page() {
        let dir = views_dir("car-socket");
        let on = ViewsServe {
            dir,
            assets: None,
            maps: None,
            door: views::Views::new().door(),
        };
        let (cars, others) = no_cars();
        let router = views_routes(Some(on), Arc::new(AtomicBool::new(false)), cars, others);
        let upgrade = |origin: &'static str| {
            [
                ("host", "127.0.0.1:8780"),
                ("origin", origin),
                ("connection", "upgrade"),
                ("upgrade", "websocket"),
                ("sec-websocket-version", "13"),
                ("sec-websocket-key", "dGhlIHNhbXBsZSBub25jZQ=="),
            ]
        };
        let page = "http://127.0.0.1:8780";
        assert_eq!(ask(router.clone(), "/ws/car/62", &upgrade(page)).0, 404);
        assert_eq!(ask(router.clone(), "/ws/car/61@x", &upgrade(page)).0, 404);
        assert_eq!(
            ask(
                router.clone(),
                "/ws/car/61",
                &upgrade("http://evil.example")
            )
            .0,
            403
        );
        // Its own car: the door is there (only a real connection can upgrade).
        assert_ne!(ask(router, "/ws/car/61", &upgrade(page)).0, 404);
    }

    #[test]
    fn views_an_unknown_message_is_ignored_and_at_most_10_a_second() {
        let mut asking = Asking::default();
        let t0 = Instant::now();
        assert_eq!(asking.take("hello", t0), None);
        assert_eq!(asking.take(r#"{"t":"drive","speed":5}"#, t0), None);
        assert_eq!(
            asking.take(r#"{"t":"attach"}"#, t0),
            Some(views_wire::Ask::Attach)
        );
        assert_eq!(
            asking.take(r#"{"t":"cameras","list":["front_left","../x"]}"#, t0),
            Some(views_wire::Ask::Cameras {
                list: vec!["front_left".into()]
            })
        );
        assert_eq!(asking.cameras, vec!["front_left".to_owned()]);
        // 4 so far this second: 6 more taken, then none until the next second.
        for _ in 0..6 {
            assert!(asking.take(r#"{"t":"detach"}"#, t0).is_some());
        }
        assert_eq!(asking.take(r#"{"t":"detach"}"#, t0), None, "the 11th");
        assert!(asking
            .take(r#"{"t":"detach"}"#, t0 + std::time::Duration::from_secs(1))
            .is_some());
    }

    #[test]
    fn the_tests_tab_is_off_by_default_and_run_is_never_the_cars() {
        let o = Options::parse(&args(&[])).expect("the defaults");
        assert!(o.ladder.is_none() && !o.ladder_run);
        let read = Options::parse(&args(&["--ladder", "."])).expect("read only, as the car");
        assert!(!read.ladder_run);
        for refused in [
            &["--ladder", ".", "--ladder-run"][..],
            &["--ladder", ".", "--ladder-run", "--profile", "car"],
            &["--ladder-run", "--profile", "sim"],
        ] {
            assert!(Options::parse(&args(refused)).is_err(), "{refused:?}");
        }
        let laptop = ["--ladder", ".", "--ladder-run", "--profile", "sim"];
        assert!(Options::parse(&args(&laptop)).expect("a laptop").ladder_run);
    }

    #[test]
    fn views_are_off_without_the_switch() {
        let o = Options::parse(&args(&[])).expect("ok");
        assert!(o.views.is_none() && o.views_assets.is_none());
        let stop = Arc::new(AtomicBool::new(false));
        let (cars, others) = no_cars();
        let off = views_routes(None, Arc::clone(&stop), cars, others);
        assert_eq!(ask(off.clone(), "/views/", &[]).0, 404);
        assert_eq!(ask(off.clone(), "/ws/views", &[]).0, 404);
        assert_eq!(ask(off, "/ws/car/61", &[]).0, 404);
        let o = Options::parse(&args(&["--views", "dist", "--views-assets", "maps/campus"]))
            .expect("ok");
        assert_eq!(o.views, Some(PathBuf::from("dist")));
        assert_eq!(o.views_assets, Some(PathBuf::from("maps/campus")));
        assert!(start_views(
            std::path::Path::new("/no/such/dist"),
            None,
            None,
            &stop,
            &no_cars().0
        )
        .is_err());
    }

    #[test]
    fn views_are_served_gzipped_and_cached() {
        let dir = views_dir("serve");
        let stop = Arc::new(AtomicBool::new(false));
        let on = ViewsServe {
            dir: dir.clone(),
            assets: Some(dir.join("assets-src")),
            maps: None,
            door: views::Views::new().door(),
        };
        let (cars, others) = no_cars();
        let router = views_routes(Some(on), stop, cars, others);
        let (code, headers) = ask(router.clone(), "/views/", &[("accept-encoding", "gzip")]);
        assert_eq!(code, 200);
        assert_eq!(headers["cache-control"], VIEWS_CACHE);
        let (code, headers) = ask(router.clone(), "/views/manifest.json", &[]);
        assert_eq!(
            (code, headers["cache-control"].to_str().ok()),
            (200, Some(VIEWS_CACHE))
        );
        // A build's file: the .br made on the laptop when the browser takes it, else the
        // .gz, else plain; kept for good; never compressed here.
        let wasm = format!("/views/{BUILD}/aav_web_views_bg.wasm");
        let (code, headers) = ask(router.clone(), &wasm, &[("accept-encoding", "gzip, br")]);
        assert_eq!(code, 200);
        assert_eq!(headers["content-encoding"], "br");
        assert_eq!(headers["content-type"], "application/wasm");
        assert_eq!(headers["cache-control"], BUILD_CACHE);
        let (_, headers) = ask(router.clone(), &wasm, &[("accept-encoding", "gzip")]);
        assert_eq!(headers["content-encoding"], "gzip");
        let (code, headers) = ask(router.clone(), &wasm, &[]);
        assert_eq!(code, 200);
        assert!(headers.get("content-encoding").is_none());
        let (code, headers) = ask(
            router.clone(),
            "/views/assets/chunks.yaml",
            &[("accept-encoding", "gzip")],
        );
        assert_eq!(code, 200);
        assert_eq!(headers["cache-control"], ASSETS_CACHE);
        assert_eq!(headers["content-encoding"], "gzip");
        assert_eq!(ask(router.clone(), "/views/assets/nothing.pgm", &[]).0, 404);
        // A mesh's .gz is sent as it is (its length known), not gzipped again.
        let (code, headers) = ask(
            router.clone(),
            "/views/assets/meshes/road.obj",
            &[("accept-encoding", "gzip")],
        );
        assert_eq!(code, 200);
        assert_eq!(headers["content-encoding"], "gzip");
        assert_eq!(headers["content-length"], "18");
        // The sizes for the loading screen: the .gz's when there is one.
        let (code, headers) = ask(router, "/views/assets/sizes.json", &[]);
        assert_eq!(code, 200);
        assert_eq!(headers["cache-control"], VIEWS_CACHE);
        let sizes = asset_sizes(&dir.join("assets-src"));
        assert_eq!(sizes["files"]["meshes/road.obj"], 18);
        assert_eq!(sizes["files"]["chunks.yaml"], 900);
        assert_eq!(sizes["packed"], 1);
        assert!(sizes["files"].get("meshes/road.obj.gz").is_none());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn maps_are_served_precompressed_and_cached_by_rev() {
        let dir = views_dir("maps");
        let maps_dir = dir.join("maps");
        let chunks = maps_dir.join("campus/chunks/scene");
        std::fs::create_dir_all(&chunks).expect("a folder");
        std::fs::write(
            maps_dir.join("campus/chunks/chunks.yaml"),
            "version: 3\norigin: [0, 0]\nsize: 64\nlayers: {scene: 2}\n",
        )
        .expect("written");
        std::fs::write(chunks.join("0_0.bin"), b"AAVS plain").expect("written");
        std::fs::write(chunks.join("0_0.bin.br"), b"brotli").expect("written");
        std::fs::write(chunks.join("0_0.bin.gz"), b"gzip").expect("written");
        std::fs::write(chunks.join("1_0.bin"), b"AAVS alone").expect("written");
        std::fs::write(dir.join("secret.txt"), b"not a map").expect("written");
        let maps = maps::Maps::open(&maps_dir).expect("maps");
        let rev = maps.list()[0].rev.clone();
        let on = ViewsServe {
            dir: dir.clone(),
            assets: None,
            maps: Some(maps),
            door: views::Views::new().door(),
        };
        let (cars, others) = no_cars();
        let router = views_routes(Some(on), Arc::new(AtomicBool::new(false)), cars, others);
        let (code, headers) = ask(router.clone(), "/api/maps", &[]);
        assert_eq!(
            (code, headers["cache-control"].to_str().ok()),
            (200, Some(maps::NO_CACHE))
        );
        // The .br when the browser takes it, with its rev: kept for good.
        let chunk = format!("/maps/campus/chunks/scene/0_0.bin?rev={rev}");
        let (code, headers) = ask(router.clone(), &chunk, &[("accept-encoding", "gzip, br")]);
        assert_eq!(code, 200);
        assert_eq!(headers["content-encoding"], "br");
        assert_eq!(headers["cache-control"], maps::IMMUTABLE);
        let (_, headers) = ask(router.clone(), &chunk, &[("accept-encoding", "gzip")]);
        assert_eq!(headers["content-encoding"], "gzip");
        // No .br or .gz beside it: sent plain, never compressed here.
        let (code, headers) = ask(
            router.clone(),
            "/maps/campus/chunks/scene/1_0.bin?rev=1-2",
            &[("accept-encoding", "gzip, br")],
        );
        assert_eq!(code, 200);
        assert!(headers.get("content-encoding").is_none());
        assert_eq!(headers["content-length"], "10");
        // Without a rev: asked again each time.
        let (_, headers) = ask(router.clone(), "/maps/campus/chunks/chunks.yaml", &[]);
        assert_eq!(headers["cache-control"], maps::NO_CACHE);
        // Nothing outside DIR, nor a chunk that isn't there.
        for outside in [
            "/maps/../secret.txt",
            "/maps/%2e%2e/secret.txt",
            "/maps/campus/../../secret.txt",
        ] {
            assert_ne!(ask(router.clone(), outside, &[]).0, 200, "{outside}");
        }
        assert_eq!(
            ask(router.clone(), "/maps/campus/chunks/scene/9_9.bin", &[]).0,
            404
        );
        // No street map in this folder: said, not a 404 (the browser draws the plain map).
        assert_eq!(ask(router.clone(), "/api/streets", &[]).0, 200);
        assert_eq!(ask(router.clone(), streets::LOTS, &[]).0, 404);
        // One: listed, and sent in parts, never compressed.
        std::fs::create_dir_all(maps_dir.join("streets")).expect("a folder");
        std::fs::write(maps_dir.join("streets/ottawa.pmtiles"), [7u8; 5000]).expect("written");
        let part = [("range", "bytes=100-299"), ("accept-encoding", "gzip, br")];
        let at = "/maps/streets/ottawa.pmtiles?rev=1-2";
        let (code, headers) = ask(router.clone(), at, &part);
        assert_eq!(
            (code, &headers["content-length"]),
            (206, &"200".parse().expect("ok"))
        );
        assert_eq!(headers["content-range"], "bytes 100-299/5000");
        assert_eq!(headers["cache-control"], maps::IMMUTABLE);
        assert!(headers.get("content-encoding").is_none());
        // --maps without --views is refused.
        assert!(Options::parse(&args(&["--maps", "maps"])).is_err());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn only_the_hashed_build_folders_are_kept_for_good() {
        assert_eq!(views_cache("/"), VIEWS_CACHE);
        assert_eq!(views_cache("/index.html"), VIEWS_CACHE);
        assert_eq!(views_cache("/manifest.json"), VIEWS_CACHE);
        assert_eq!(
            views_cache(&format!("/{BUILD}/aav_web_views.js")),
            BUILD_CACHE
        );
        assert_eq!(
            views_cache("/webgl2-9c1d77ab2f30/aav_web_views_bg.wasm"),
            BUILD_CACHE
        );
        for not_hashed in [
            "/webgpu/aav_web_views.js",
            "/webgpu-3f2a9c41d0e/x.js",
            "/webgpu-3f2a9c41d0eZ/x.js",
            "/other-3f2a9c41d0e7/x.js",
            "/webgpu-3f2a9c41d0e7",
            "/assets/chunks.yaml",
        ] {
            assert_eq!(views_cache(not_hashed), VIEWS_CACHE, "{not_hashed}");
        }
    }

    #[test]
    fn https_comes_with_both_files_on_its_own_port() {
        let o = Options::parse(&args(&[])).expect("ok");
        assert!(o.tls.is_none() && o.hosts.is_empty());
        assert_eq!(o.tls_port, 8781);
        let o = Options::parse(&args(&[
            "--tls-cert",
            "a.pem",
            "--tls-key",
            "a-key.pem",
            "--host",
            "AAV-Orin",
        ]))
        .expect("ok");
        assert_eq!(
            o.tls,
            Some((PathBuf::from("a.pem"), PathBuf::from("a-key.pem")))
        );
        assert_eq!(o.hosts, ["aav-orin"]);
        assert!(Options::parse(&args(&["--tls-cert", "a.pem"])).is_err());
        assert!(Options::parse(&args(&["--tls-key", "a-key.pem"])).is_err());
        assert!(Options::parse(&args(&[
            "--tls-cert",
            "a",
            "--tls-key",
            "b",
            "--tls-port",
            "8780"
        ]))
        .is_err());
    }

    #[test]
    fn only_our_own_names_and_addresses_are_answered() {
        let hosts = Hosts::new("bens-mac.local", &["aav-orin".to_owned()]);
        for ok in [
            "localhost",
            "localhost:8780",
            "127.0.0.1:8780",
            "[::1]:8781",
            "192.168.1.20:8780",
            "aav-orin:8781",
            "AAV-ORIN",
            "bens-mac:8780",
            "bens-mac.local:8780",
        ] {
            assert!(hosts.allows(ok), "{ok}");
        }
        for refused in [
            "evil.example",
            "evil.example:8780",
            "aav-orin.evil.example",
            "",
        ] {
            assert!(!hosts.allows(refused), "{refused}");
        }
        // The whole server: a request for another name is refused before any route.
        let app = axum::Router::new()
            .route("/", axum::routing::get(|| async { "page" }))
            .layer(axum::middleware::from_fn(move |request, next| {
                check_host(hosts.clone(), request, next)
            }));
        assert_eq!(ask(app.clone(), "/", &[("host", "127.0.0.1:8780")]).0, 200);
        assert_eq!(ask(app.clone(), "/", &[("host", "evil.example")]).0, 421);
        assert_eq!(ask(app.clone(), "/", &[]).0, 421, "no Host at all");
        // HTTP/2 names the host in the address, not in a Host header.
        assert_eq!(ask(app, "https://aav-orin:8781/", &[]).0, 200);
    }

    #[test]
    fn a_tls_listener_answers() {
        // A certificate made here for the test only (rcgen's is not a dependency: a fixed
        // throwaway pair would be a key in git). Skipped without openssl.
        let dir = std::env::temp_dir().join(format!("aav-web-tls-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a folder");
        let (cert, key) = (dir.join("cert.pem"), dir.join("key.pem"));
        let made = std::process::Command::new("openssl")
            .args([
                "req",
                "-x509",
                "-newkey",
                "ec",
                "-pkeyopt",
                "ec_paramgen_curve:P-256",
            ])
            .args(["-nodes", "-days", "1", "-subj", "/CN=localhost", "-keyout"])
            .arg(&key)
            .arg("-out")
            .arg(&cert)
            .output()
            .is_ok_and(|o| o.status.success());
        if !made {
            eprintln!("no openssl here: the TLS listener is checked by tools/web_views_check.py");
            return;
        }
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .expect("a runtime");
        let stop = Arc::new(AtomicBool::new(false));
        let app = axum::Router::new().route("/", axum::routing::get(|| async { "page" }));
        let probe = std::net::TcpListener::bind("127.0.0.1:0").expect("a port");
        let addr = probe.local_addr().expect("its address");
        drop(probe);
        runtime.block_on(async {
            let task = serve_tls(
                Tls {
                    addr,
                    cert: cert.clone(),
                    key: key.clone(),
                },
                app,
                Arc::clone(&stop),
            )
            .await
            .expect("listening");
            // A TLS handshake starts with the server's answer to a ClientHello: here,
            // that the port speaks TLS (a plain HTTP request gets no HTTP answer).
            use tokio::io::{AsyncReadExt as _, AsyncWriteExt as _};
            let mut s = tokio::net::TcpStream::connect(addr)
                .await
                .expect("connects");
            s.write_all(b"GET / HTTP/1.1\r\nHost: localhost\r\n\r\n")
                .await
                .expect("sent");
            let mut got = Vec::new();
            let _ =
                tokio::time::timeout(std::time::Duration::from_secs(2), s.read_to_end(&mut got))
                    .await;
            assert!(
                !got.starts_with(b"HTTP/"),
                "plain HTTP answered on the TLS port"
            );
            stop.store(true, Ordering::SeqCst);
            let _ = tokio::time::timeout(std::time::Duration::from_secs(5), task).await;
        });
        // A key that isn't there: a clear error, not a panic.
        let missing = runtime.block_on(serve_tls(
            Tls {
                addr,
                cert: dir.join("none.pem"),
                key,
            },
            axum::Router::new(),
            stop,
        ));
        assert!(missing.is_err());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_views_socket_refuses_another_sites_page() {
        let host = Some("127.0.0.1:8780");
        assert!(ws_origin_ok(host, Some("http://127.0.0.1:8780")));
        assert!(ws_origin_ok(host, Some("https://127.0.0.1:8780")));
        assert!(!ws_origin_ok(host, Some("http://evil.example")));
        assert!(!ws_origin_ok(host, None), "a browser always sends one");
        assert!(!ws_origin_ok(None, Some("http://127.0.0.1:8780")));
        let dir = views_dir("origin");
        let on = ViewsServe {
            dir: dir.clone(),
            assets: None,
            maps: None,
            door: views::Views::new().door(),
        };
        let (cars, others) = no_cars();
        let router = views_routes(Some(on), Arc::new(AtomicBool::new(false)), cars, others);
        let upgrade = [
            ("host", "127.0.0.1:8780"),
            ("connection", "upgrade"),
            ("upgrade", "websocket"),
            ("sec-websocket-version", "13"),
            ("sec-websocket-key", "dGhlIHNhbXBsZSBub25jZQ=="),
        ];
        let mut evil = upgrade.to_vec();
        evil.push(("origin", "http://evil.example"));
        assert_eq!(ask(router.clone(), "/ws/car/61", &evil).0, 403);
        // /ws/views went in step 4: every socket names its car.
        assert_eq!(ask(router, "/ws/views", &upgrade).0, 404);
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_views_node_never_writes_to_ros() {
        let node = include_str!("views_ros.rs");
        for writes in [
            "create_publisher",
            "create_client",
            "create_service",
            "create_action",
        ] {
            assert!(!node.contains(writes), "views_ros.rs has {writes}");
        }
        // The six selected topics and the pose (its own, with the picker's heard time); the
        // trajectory line's three (`/ego/trace`, `/ego/ahead`, the behaviour's state) and the
        // virtual things; what other vehicles see (`/world/warnings`); while
        // attached the voxels, the voxel map and its new cubes, the lidar and a camera (raw
        // or preview). The info pages' are feed-ros's, which only subscribes too.
        assert_eq!(node.matches("create_subscription(").count(), 18);
    }

    #[test]
    fn the_monitor_never_writes_to_ros() {
        let node = include_str!("monitor_ros.rs");
        for writes in [
            "create_publisher",
            "create_client",
            "create_service",
            "create_action",
            "publish(",
        ] {
            assert!(!node.contains(writes), "monitor_ros.rs has {writes}");
        }
        // The actuators (one for three), the speed asked, the odometry, the IMU, the
        // wheels, the GPS, the battery, the level body, the lidar, the radar, the cameras'
        // info (one for three); the pictures, preview or raw.
        assert_eq!(node.matches("create_subscription(").count(), 13);
        // Every one best-effort but a virtual car's raw pictures (as the views take them).
        assert_eq!(node.matches(".reliable()").count(), 1);
    }

    #[test]
    fn the_health_tab_never_writes_to_ros() {
        let node = include_str!("health_ros.rs");
        for writes in [
            "create_publisher",
            "create_client",
            "create_service",
            "create_action",
            "publish(",
        ] {
            assert!(!node.contains(writes), "health_ros.rs has {writes}");
        }
        assert_eq!(node.matches("create_subscription(").count(), 1);
        assert!(!node.contains(".reliable()"));
    }

    #[test]
    fn the_maps_node_only_listens() {
        let node = include_str!("maps_pick_ros.rs");
        for writes in [
            "create_publisher",
            "create_client",
            "create_service",
            "publish(",
        ] {
            assert!(!node.contains(writes), "maps_pick_ros.rs has {writes}");
        }
        assert_eq!(node.matches("create_subscription(").count(), 2);
    }

    #[test]
    fn the_monitor_is_the_cars_asked_for() {
        let cars: SharedCars = Arc::new(Mutex::new(cars::Cars::new(61, &[62])));
        let mine = monitor::Monitor::shared();
        let other = OtherCar {
            latest: Arc::new(RwLock::new(Arc::new("{}".to_owned()))),
            door: None,
            wanted: Wanted::default(),
            monitor: monitor::Monitor::shared(),
        };
        let others: Others = [(62, other.clone())].into_iter().collect();
        let (code, json) = monitor_json(Some("window=10"), &mine, &cars, &others);
        assert_eq!(code, 200, "{json}");
        assert!(json.contains("\"actuators\""), "{json}");
        // Asked: the page's own Monitor runs, the other's doesn't.
        let now = Instant::now();
        assert!(mine.lock().unwrap().wanted(now));
        assert!(!other.monitor.lock().unwrap().wanted(now));
        assert_eq!(
            monitor_json(Some("car=62&pictures=0"), &mine, &cars, &others).0,
            200
        );
        let m = other.monitor.lock().unwrap();
        assert!(m.wanted(now) && !m.pictures_wanted(now));
        drop(m);
        assert_eq!(monitor_json(Some("car=63"), &mine, &cars, &others).0, 404);
    }

    #[test]
    fn the_other_cars_domains_never_write_to_ros() {
        // cars_ros.rs's own code, before its ROS test (whose talker publishes a pose).
        let file = include_str!("cars_ros.rs");
        let code = file.split("#[cfg(test)]").next().unwrap_or(file);
        for writes in [
            "create_publisher",
            "create_client",
            "create_service",
            "create_action",
            "listen_and_drive",
            "RosSource::listen(",
            "Context::new",
            "executor.create_node(",
        ] {
            assert!(!code.contains(writes), "cars_ros.rs has {writes}");
        }
        // Every context and node from the plan (world-ros), the listener watch only.
        assert!(code.contains("world_ros::open_context(&plan)"));
        assert!(code.contains("world_ros::plan_node(&executor, &plan, CARS_NODE)"));
        assert!(code.contains("RosSource::watch_only("));
    }

    #[test]
    fn the_page_has_a_views_tab_as_an_iframe() {
        let page = page();
        assert!(page.contains("data-tab=\"views\""));
        assert!(page.contains("<iframe") && page.contains("/views/"));
    }
}

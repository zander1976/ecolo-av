//! map: the big screen's map window. One program: a raylib window, and the ROS node `map`.
//!
//! Subscribes  (names from config/map.yaml, or ROS parameters)
//!             map_topic     nav_msgs/OccupancyGrid       latched: Nav2's map, drawn north up
//!             odom_topic    nav_msgs/Odometry            the car, in the map frame, and its speed
//!             plan_topic    nav_msgs/Path                Nav2's plan: the line, the distance left
//!             goal_topic    geometry_msgs/PoseStamped    RViz's goal (or ours), until Nav2 plans for it
//!             source_topic  aav_interfaces/DataSource    latched: the SIMULATED banner
//!             street_route_topic  nav_msgs/Path          latched: street_router's street route
//!                                                        (aav_routes), violet, under the plan
//!             watchdog_topic  std_msgs/String            the sensor watchdog's verdict
//!                                                        (/safety/sensor_watchdog/state):
//!                                                        a banner unless OK
//!             the debug page's (key D):
//!             mux_state_topic  diagnostic_msgs/DiagnosticStatus  who is driving
//!                                                        (/control/command_mux/state)
//!             command_topic  geometry_msgs/TwistStamped  what it asks (/control/cmd_vel)
//!             actuator_topic  ackermann_msgs/AckermannDriveStamped  what ego sends
//!                                                        (/ego/actuator_cmd)
//!             output_mux_topic  std_msgs/String          the gate (/safety/output_mux/state)
//!             vehicle_status_topic  aav_interfaces/VehicleStatus  what the car did
//!             algorithms_topic  diagnostic_msgs/DiagnosticStatus  latched: the
//!                                                        navigator's path follower
//! Publishes   goal_topic    geometry_msgs/PoseStamped    the place search's goal, map frame,
//!                                                        only after DRIVE HERE then CONFIRM
//! Parameters  the topics above, stale_after, plan_stale_after (s), final_approach (m),
//!             plan_kept_for (s), arrive_within (m),
//!             street_map (the offline street map's file), places (the place database),
//!             theme (campus, campus_dark, initial_d, mocha, latte, calm), blur (frosted glass over the map),
//!             car_marker (outline, robot: the little robot)
//!
//! Under Nav2's map: OpenStreetMap's streets, from an offline file (streets.rs), placed
//! with navsat_transform's datum (navsat.yaml), so the car sits on real streets.
//!
//! The place search (search.rs, `/` to type): OpenStreetMap's names and addresses from
//! ottawa.db, then DRIVE HERE and CONFIRM send Nav2 a goal. Refused off Nav2's map or
//! with no car position. A tap (or a click) on the box opens an on-screen keyboard, for
//! the car's touchscreen; a real keyboard works as well.
//!
//! Tap to go (map-core's `tap` and `stops`, ui/tap.rs): a tap on the map drops a pin and
//! shows a card with what it is and how far; GO there sends the goal, the same way. A
//! building's goal is on the road beside it. GO is off, and says why, while the e-stop, a
//! lock, the sensor watchdog, the gate or an old position holds the car. A drag moves the
//! map, and never taps.
//!
//! The debug page (key D, `--debug-page`): who is driving and what it asks, what ego
//! sends, the gate, what the car did, the locks, the sensors and real or simulated, over
//! the map (map-core's `debug`, TODO 247). Its topics (ros.rs): the command mux's state,
//! /control/cmd_vel, /ego/actuator_cmd, the output mux's state, /vehicle/status and
//! /system/algorithms.
//!
//! The HARDWARE page (F2, or the HARDWARE PAGE button; MAP or F2 goes back; Ben, 25 Nov):
//! the hardware panel itself (panel-app's `HardwarePage`, the very code `hw_panel` runs),
//! so the car's second screen can watch every number and the commands against what was
//! measured. With ROS it brings its own node, `hw_panel`, in this process, with the
//! panel's topics, QoS and parameters (config/hw_panel.yaml) unchanged, and every one of
//! its rules: the buttons drive only on SIM and BENCH (this program has no --stands), GO
//! only while held on the showing page, a command only while frames are drawn, the
//! E-STOP only true. Hidden, the page gets no keys, clicks or GO; hiding it ends the
//! calibration page's mode. `--no-hardware`: no page and no second node.
//!
//! raylib owns the main thread (macOS needs that); rclrs spins on its own thread and
//! sends news over a channel (ros.rs). `--demo` swaps the ROS node for pretend data.
//! The maths (map to screen, the distance left) is in map-core.
//!
//! usage: map [--demo [--demo-real]] [--fullscreen] [--monitor NAME|N] [--list-monitors]
//!            [--whole-map] [--config FILE] [--vehicle FILE]
//!            [--navsat FILE] [--streets FILE] [--places FILE] [--zoom PX_PER_M]
//!            [--search TEXT [--pick N]] [--keyboard] [--send-goal TEXT] [--screenshot FILE [--screenshot-after S]]
//!            [--tap X,Y [--go]] [--flat] [--demo-campus ring|tower] [--bench SECONDS] [--robot-now] [--debug-page]
//!            [--hardware-page] [--hardware-tab TAB] [--no-hardware] [--ros-args ...]

mod demo;
mod frost;
#[cfg(feature = "ros")]
mod ros;
mod search;
mod source;
mod ui;

use std::{
    path::{Path, PathBuf},
    sync::Arc,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use hud_app::{
    ground::{
        data_file,
        streets::{Files, StreetMap},
    },
    window,
};
use hud_core::{
    robot::{EasterEgg, EggSettings, Watch},
    screen::Monitor,
};
use map_core::{
    car::CarShape,
    config::MapConfig,
    destination::Key,
    earth::{Datum, BUILT_IN_NAVSAT_YAML},
    geom::Point,
    keyboard::Press,
    mesh::Detail,
    places::Places,
    signs,
    state::MapState,
    stops::{self, Under},
    tap::{self, Gesture, Pin},
    view::{PixelsPerMetre, ScreenPoint, Tilt, View},
};
use raylib::prelude::*;

use panel_app::{
    page::FLIP_KEY, source::DataSource as PanelSource, ui::Page as HardwareTab, HardwarePage, Host,
    Input, PageSetup, SourceOptions,
};
use panel_core::{config::PanelConfig, vehicle::Vehicle};

use crate::{
    demo::{Demo, Trip},
    search::Search,
    source::DataSource,
    ui::{Layout, MapFrame, SearchLayout, TapCard, Ui},
};

const USAGE: &str = "\
usage: map [--demo [--demo-real]] [--fullscreen] [--monitor NAME|N] [--list-monitors]
           [--whole-map] [--config FILE] [--vehicle FILE]
           [--navsat FILE] [--streets FILE] [--places FILE] [--zoom PX_PER_M]
           [--search TEXT [--pick N]] [--keyboard] [--send-goal TEXT] [--screenshot FILE [--screenshot-after S]]
           [--tap X,Y [--go]] [--flat] [--demo-campus ring|tower] [--bench SECONDS] [--robot-now] [--debug-page]
           [--hardware-page] [--hardware-tab TAB] [--no-hardware] [--ros-args ...]

  --demo             pretend data: no ROS, no car
  --demo-real        with --demo: the pretend car says REAL, so the HARDWARE page
                     only watches, as on the car's dash screen
  --demo-campus TRIP with --demo: the pretend car drives round the campus: ring (out on
                     University Drive, back on Campus Avenue) or tower (Library Road,
                     starting behind Dunton Tower)
  --flat             start with the map in 2D, from straight above (V switches)
  --fullscreen       fill the screen (F11 switches too)
  --monitor NAME|N   open on this monitor: its name exactly (HDMI-2, as xrandr says) or
                     its number (0 = the first). Not there: an error that lists them
  --list-monitors    print the monitors' numbers, names and sizes, then quit
  --whole-map        start showing the whole map, not following the car (F switches)
  --config FILE      topic names from FILE instead of the built-in config/map.yaml
  --vehicle FILE     the car's size from FILE instead of the built-in vehicle.yaml
  --navsat FILE      the datum (map 0,0 on the Earth) from navsat_transform's FILE
                     instead of the built-in navsat.yaml
  --streets FILE     the street map (PMTiles) instead of street_map in config/map.yaml
  --places FILE      the place database (SQLite) instead of places in config/map.yaml
  --zoom PX_PER_M    start at this scale, in pixels per metre (0.1 shows ~10 km)
  --search TEXT      start with TEXT typed in the search box (for screenshots)
  --pick N           with --search: pick result N (1 = the first)
  --keyboard         start with the search box open and the on-screen keyboard showing
                     (as after a tap on the box; for screenshots)
  --send-goal TEXT   once the map and the car are known: search TEXT, send the first
                     result inside the map as the goal, say so on the terminal (tests)
  --tap X,Y          once the map and the car are known: tap the map there (metres, the
                     map's frame), for screenshots and tests
  --go               with --tap: press the card's GO too, if it is on, and say so on the
                     terminal (tests)
  --screenshot FILE  save the window as a PNG after 4 s, then quit (for the docs)
  --screenshot-after SECONDS
                     with --screenshot: wait this long first (a big map, such as the
                     campus's, takes longer than 4 s to arrive and draw)
  --bench SECONDS    draw as fast as it can for SECONDS, print the frame rate, then quit
                     (the frosted glass's test: 60 fps or more)
  --debug-page       start on the debug page: who drives, what it asks, what ego sends,
                     the gate, the car, the locks (D switches; for screenshots)
  --hardware-page    start on the HARDWARE page: the hardware panel (F2 switches)
  --hardware-tab TAB the HARDWARE page opens on this tab: drive, calibration, graphs,
                     measure or ladder (the test ladder); with --hardware-page, shown at once
  --no-hardware      no HARDWARE page, and no hw_panel node in this program
  --ros-args ...     passed to ROS, e.g. --ros-args -p plan_topic:=/plan

keys: R the car as the little robot / the arrow, / search for a place (Esc closes; Up Down and Enter pick; Enter: DRIVE HERE, then
      CONFIRM), F follow the car / whole map, V the map in 2D / 2.5D, S streets on / off,
      + - or the wheel zoom, drag to move, D the debug page, F2 the HARDWARE page (its own keys: hw_panel --help),
      F11 full screen
touch: tap the map for a pin and its card, then GO or CANCEL (Esc); tap the search box
       for the on-screen keyboard, a result, DRIVE HERE, CONFIRM;
       HARDWARE PAGE, and MAP to come back";

/// When --screenshot saves its picture, unless --screenshot-after says otherwise: once the
/// data has had time to arrive.
const SCREENSHOT_AFTER: Duration = Duration::from_secs(4);
/// How long --send-goal waits for the map and the car before it gives up.
const SEND_GOAL_WAIT: Duration = Duration::from_secs(120);
/// A tap this near a building's pin is on it, at the reference size.
const FINGER_PX: f64 = 6.0;
/// The little robot peeks after this much quiet, when no hardware page says how long.
const EGG_AFTER: Duration = Duration::from_secs(60);
/// One click of the mouse wheel, or one press of + or -.
const WHEEL_ZOOM: f64 = 1.15;
const KEY_ZOOM: f64 = 1.25;

/// The command line, before `--ros-args`.
#[derive(Debug, Default)]
struct Options {
    demo: bool,
    /// The demo's car announces REAL: the dash screen's watch-only page.
    demo_real: bool,
    /// The demo drives round the campus, not the pretend lot.
    demo_campus: Option<Trip>,
    /// Start in 2D.
    flat: bool,
    fullscreen: bool,
    monitor: Option<Monitor>,
    list_monitors: bool,
    whole_map: bool,
    config: Option<PathBuf>,
    vehicle: Option<PathBuf>,
    navsat: Option<PathBuf>,
    streets: Option<PathBuf>,
    places: Option<PathBuf>,
    zoom: Option<f64>,
    search: Option<String>,
    pick: Option<usize>,
    keyboard: bool,
    send_goal: Option<String>,
    tap: Option<Point>,
    go: bool,
    screenshot: Option<PathBuf>,
    screenshot_after: Option<Duration>,
    bench: Option<Duration>,
    robot_now: bool,
    debug_page: bool,
    hardware_page: bool,
    /// The HARDWARE page's tab to open on.
    hardware_tab: Option<HardwareTab>,
    no_hardware: bool,
}

impl Options {
    /// Reads our own options; stops at `--ros-args`, which belongs to ROS.
    fn parse(args: &[String]) -> Result<Self> {
        let mut opts = Self::default();
        let mut it = args.iter().skip(1);
        while let Some(arg) = it.next() {
            // The option's value: a file, or words.
            let mut value = |what: &str| -> Result<String> {
                Ok(it
                    .next()
                    .with_context(|| format!("{what} needs a value"))?
                    .clone())
            };
            match arg.as_str() {
                "--ros-args" => break,
                "--demo" => opts.demo = true,
                "--demo-real" => opts.demo_real = true,
                "--flat" => opts.flat = true,
                "--demo-campus" => opts.demo_campus = Some(value("--demo-campus")?.parse()?),
                "--fullscreen" => opts.fullscreen = true,
                "--list-monitors" => opts.list_monitors = true,
                "--monitor" => opts.monitor = Some(value("--monitor")?.parse()?),
                "--whole-map" => opts.whole_map = true,
                "--config" => opts.config = Some(value("--config")?.into()),
                "--vehicle" => opts.vehicle = Some(value("--vehicle")?.into()),
                "--navsat" => opts.navsat = Some(value("--navsat")?.into()),
                "--streets" => opts.streets = Some(value("--streets")?.into()),
                "--places" => opts.places = Some(value("--places")?.into()),
                "--search" => opts.search = Some(value("--search")?),
                "--send-goal" => opts.send_goal = Some(value("--send-goal")?),
                "--tap" => {
                    let text = value("--tap")?;
                    let numbers: Option<Vec<f64>> =
                        text.split(',').map(|n| n.trim().parse().ok()).collect();
                    opts.tap = match numbers.as_deref() {
                        Some(&[x, y]) if x.is_finite() && y.is_finite() => Some(Point::new(x, y)),
                        _ => bail!("--tap: two numbers in metres, X,Y, not {text:?}"),
                    };
                }
                "--go" => opts.go = true,
                "--keyboard" => opts.keyboard = true,
                "--robot-now" => opts.robot_now = true,
                "--debug-page" => opts.debug_page = true,
                "--hardware-page" => opts.hardware_page = true,
                "--hardware-tab" => {
                    let name = value("--hardware-tab")?;
                    opts.hardware_tab = Some(HardwareTab::from_name(&name).with_context(|| {
                        format!(
                            "--hardware-tab: drive, calibration, graphs, measure or ladder, \
                             not {name:?}"
                        )
                    })?);
                }
                "--no-hardware" => opts.no_hardware = true,
                "--pick" => {
                    let n: usize = it
                        .next()
                        .context("--pick needs a number")?
                        .parse()
                        .context("--pick: a result's number, 1 for the first")?;
                    if n == 0 {
                        bail!("--pick counts from 1");
                    }
                    opts.pick = Some(n);
                }
                "--zoom" => {
                    let k: f64 = it
                        .next()
                        .context("--zoom needs a number")?
                        .parse()
                        .context("--zoom: pixels per metre, such as 0.2")?;
                    if !(k.is_finite() && k > 0.0) {
                        bail!("--zoom must be a positive number");
                    }
                    opts.zoom = Some(k);
                }
                "--screenshot" => opts.screenshot = Some(value("--screenshot")?.into()),
                "--screenshot-after" => {
                    let s = value("--screenshot-after")?;
                    let secs: f64 = s.parse().with_context(|| format!("not seconds: {s:?}"))?;
                    opts.screenshot_after = Some(
                        Duration::try_from_secs_f64(secs)
                            .with_context(|| format!("not a time: {s:?}"))?,
                    );
                }
                "--bench" => {
                    let s = value("--bench")?;
                    let secs: f64 = s.parse().with_context(|| format!("not seconds: {s:?}"))?;
                    opts.bench = Some(
                        Duration::try_from_secs_f64(secs)
                            .with_context(|| format!("not a time: {s:?}"))?,
                    );
                }
                "-h" | "--help" => {
                    println!("{USAGE}");
                    std::process::exit(0);
                }
                other => bail!("unknown option {other:?}\n{USAGE}"),
            }
        }
        if opts.demo_real && !opts.demo {
            bail!("--demo-real needs --demo: it is for the pretend car only");
        }
        if opts.demo_campus.is_some() && !opts.demo {
            bail!("--demo-campus needs --demo: it is for the pretend car only");
        }
        if opts.go && opts.tap.is_none() {
            bail!("--go needs --tap");
        }
        if opts.pick.is_some() && opts.search.is_none() {
            bail!("--pick needs --search");
        }
        if (opts.hardware_page || opts.hardware_tab.is_some()) && opts.no_hardware {
            bail!("--hardware-page (or --hardware-tab) and --no-hardware: one or the other");
        }
        Ok(opts)
    }
}

fn read(path: &Path) -> Result<String> {
    std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let opts = Options::parse(&args)?;
    if opts.list_monitors {
        window::print_monitors();
        return Ok(());
    }
    let config = match &opts.config {
        Some(path) => {
            MapConfig::from_yaml(&read(path)?).with_context(|| format!("in {}", path.display()))?
        }
        None => MapConfig::default(),
    };
    let car = match &opts.vehicle {
        Some(path) => CarShape::from_vehicle_yaml(&read(path)?)
            .with_context(|| format!("in {}", path.display()))?,
        None => CarShape::default(),
    };
    let datum = match &opts.navsat {
        Some(path) => Datum::from_navsat_yaml(&read(path)?),
        None => Datum::from_navsat_yaml(BUILT_IN_NAVSAT_YAML),
    }
    .with_context(|| {
        let file = opts
            .navsat
            .as_deref()
            .unwrap_or(Path::new("the built-in navsat.yaml"));
        format!("the datum, in {}", file.display())
    })?;
    let hardware_args = panel_app::ros_args::for_hosted_panel(&args);
    let (source, mut config) = open_source(&opts, args, config)?;
    // After the map's own node, so Ctrl-C stops the map first (one handler a process).
    let hardware = if opts.no_hardware {
        None
    } else {
        open_hardware(&opts, hardware_args)?
    };
    if opts.robot_now {
        config.car_marker = map_core::robot::CarMarker::Robot;
    }
    let files = Files {
        streets: data_file(opts.streets.as_deref(), &config.street_map),
        lanes: data_file(None, &config.campus_lanes),
        osm: data_file(None, &config.campus_osm),
    };
    let look = config.theme.theme().illustrated;
    let streets = StreetMap::open(files, datum, look.map(|l| (l, Detail::Map)));
    let places_file = data_file(opts.places.as_deref(), &config.places);
    let places = Places::open(&places_file).map_err(|e| e.to_string());
    if let Err(why) = &places {
        eprintln!("map: no place search: {why}");
    }
    let search = Search::new(places, datum);
    run(&opts, source, config, car, streets, search, hardware)
}

/// What the HARDWARE page needs before the window opens.
struct Hardware {
    source: Box<dyn PanelSource>,
    config: PanelConfig,
    /// The same vehicle.yaml as the map's car.
    vehicle: Vehicle,
}

/// The HARDWARE page's source: the demo with --demo, else the node `hw_panel`. If it
/// can't start, the map runs without the page, and says why.
fn open_hardware(opts: &Options, args: Vec<String>) -> Result<Option<Hardware>> {
    let vehicle = match &opts.vehicle {
        Some(path) => Vehicle::from_vehicle_yaml(&read(path)?)
            .with_context(|| format!("in {}", path.display()))?,
        None => Vehicle::default(),
    };
    let source_options = SourceOptions {
        demo: opts.demo,
        demo_real: opts.demo_real,
        ..SourceOptions::default()
    };
    match panel_app::open_source(args, PanelConfig::default(), &source_options, "map") {
        Ok((source, config)) => Ok(Some(Hardware {
            source,
            config,
            vehicle,
        })),
        Err(e) => {
            eprintln!("map: no HARDWARE page: {e:#}");
            Ok(None)
        }
    }
}

/// The demo, or the ROS node (which may rename topics from its parameters).
fn open_source(
    opts: &Options,
    args: Vec<String>,
    config: MapConfig,
) -> Result<(Box<dyn DataSource>, MapConfig)> {
    if opts.demo {
        let now = Instant::now();
        let demo = match opts.demo_campus {
            Some(trip) => Demo::campus(now, trip),
            None => Demo::new(now),
        };
        return Ok((Box::new(demo), config));
    }
    #[cfg(feature = "ros")]
    {
        let (source, config) = ros::RosSource::start(args, config)?;
        Ok((Box::new(source), config))
    }
    #[cfg(not(feature = "ros"))]
    {
        let _ = (args, config);
        bail!("this map was built without ROS (--no-default-features): run it with --demo")
    }
}

/// The window's loop: news in, keys and mouse, one frame drawn.
fn run(
    opts: &Options,
    mut source: Box<dyn DataSource>,
    config: MapConfig,
    car: CarShape,
    mut streets: StreetMap,
    mut search: Search,
    hardware: Option<Hardware>,
) -> Result<()> {
    let (mut rl, thread) = raylib::init()
        .size(1600, 900)
        .title("AAV map")
        .resizable()
        .msaa_4x()
        .highdpi()
        .log_level(TraceLogLevel::LOG_WARNING)
        .build();
    // Escape would close the map by accident; the window's close button still does.
    rl.set_exit_key(None);
    // --bench: as fast as it can, to measure; otherwise 30 frames a second is plenty.
    rl.set_target_fps(if opts.bench.is_some() { 0 } else { 30 });
    rl.set_window_min_size(800, 450);
    window::place(&mut rl, opts.monitor.as_ref(), opts.fullscreen)?;
    let mut ui = Ui::new(
        &mut rl,
        &thread,
        config.theme.theme(),
        config.blur,
        config.car_marker,
        hardware.is_some(),
    );
    let started = Instant::now();
    // The HARDWARE page (F2): the hardware panel, the same as hw_panel's window.
    // The little robot on the map (the easter egg): hw_panel.yaml's settings.
    let mut egg = EasterEgg::new(
        hardware.as_ref().map_or(
            EggSettings {
                on: opts.robot_now,
                idle_after: EGG_AFTER,
            },
            |h| h.config.easter_egg_settings(),
        ),
        started,
    );
    if opts.robot_now {
        egg.drive_across(started);
    }
    let mut hardware = hardware.map(|mut h| {
        // One window, one look: the page in the map's colours, not hw_panel.yaml's.
        h.config.theme = config.theme;
        let mut egg = h.config.easter_egg_settings();
        if opts.robot_now {
            egg.on = true;
        }
        let setup = PageSetup {
            config: h.config,
            vehicle: &h.vehicle,
            // No --stands here: the stricter rule (the real car's speed buttons stay off).
            stands: false,
            host: Host::Map,
            egg,
        };
        HardwarePage::new(&mut rl, &thread, h.source, setup, started)
    });
    if let (Some(page), Some(tab)) = (hardware.as_mut(), opts.hardware_tab) {
        page.show(tab, started);
    }
    let mut on_hardware = opts.hardware_page && hardware.is_some();
    let mut hardware_stopped = false;
    let theme = config.theme.theme();
    let mut state = MapState::new(config);
    let mut view = View::default();
    if ui.raises() && !opts.flat {
        view.tilt = Tilt::RAISED;
    }
    if opts.whole_map {
        view.toggle_follow();
    }
    if let Some(k) = opts.zoom {
        view.set_scale(PixelsPerMetre(k));
    }
    // Nav2's map is drawn see-through over the streets: redrawn when they come or go.
    let mut over_streets = streets.visible();
    let mut gesture = Gesture::default();
    // Tap to go: the pin, while its card shows.
    let mut pin: Option<Pin> = None;
    let mut tap_at = opts.tap;
    let mut press_go = opts.go;
    let mut frames: u64 = 0;
    // --search waits for the first news (the car), so the distances show.
    let mut prefill = opts.search.clone();
    let mut send_goal = opts.send_goal.clone();
    // The on-screen keyboard: opened by a tap on the box (or --keyboard), shown while
    // the box is typing. `/` on a real keyboard leaves it shut.
    let mut keyboard_on = false;
    let mut open_keyboard = opts.keyboard;
    // The debug page over the map (D); the search hides while it shows.
    let mut debug_page = opts.debug_page;

    while !rl.window_should_close() && !source.has_stopped() {
        let now = Instant::now();
        for update in source.drain(now) {
            state.apply(update, now);
        }
        let streets_changed = over_streets != streets.visible();
        if state.take_grid_change() || streets_changed {
            over_streets = streets.visible();
            if let Some(grid) = &state.grid {
                if let Err(e) = ui.upload(&mut rl, &thread, grid, over_streets) {
                    state.map_problem = Some(format!("can't show the map: {e}"));
                }
            }
        }

        if let Some(page) = hardware.as_mut() {
            page.news(now);
            if page.has_stopped() && !hardware_stopped {
                hardware_stopped = true;
                eprintln!("map: the hardware page's node stopped; the map goes on");
            }
        }

        if let Some(page) = hardware.as_mut().filter(|_| on_hardware) {
            // The HARDWARE page: the hardware panel, its keys and its buttons.
            let input = page.read_input(&mut rl, now);
            if rl.is_key_pressed(KeyboardKey::KEY_F11) {
                window::toggle_fullscreen(&mut rl);
            }
            let leave = input.leave;
            let step = page.step(now, input);
            let mut d = rl.begin_drawing(&thread);
            page.draw(&mut d, now, &step);
            drop(d);
            page.frame_drawn(&step);
            if leave {
                page.hide(now);
                on_hardware = false;
            }
        } else {
            let banner = state.origins.banner().is_some();
            let layout = Layout::new(rl.get_screen_width(), rl.get_screen_height(), banner);
            let vp = layout.map;
            let mouse = rl.get_mouse_position();
            let mouse = ScreenPoint::new(f64::from(mouse.x), f64::from(mouse.y));
            let over_map = vp.contains(mouse);

            search.learn(streets.campus());
            // The place search first: while typing, every key is a letter for it.
            if let Some(query) = prefill.take_if(|_| !streets.is_loading()) {
                search.prefill(&query, &state, &mut view, source.as_mut(), now);
                if let Some(n) = opts.pick {
                    search.choose(n - 1, &state, &mut view, source.as_mut(), now);
                }
            }
            // --keyboard: after --search, so the words are there.
            if prefill.is_none() && std::mem::take(&mut open_keyboard) {
                if !search.finder.is_typing() {
                    search.key(Key::Open, &state, &mut view, source.as_mut(), now);
                }
                keyboard_on = true;
            }
            if let Some(query) = send_goal.clone() {
                let held = tap::hold(&state, now);
                if state.grid.is_some() && state.car.is_some() && held.is_none() {
                    send_goal = None;
                    match search.send_first(&query, &state, source.as_mut(), now) {
                        Ok(said) => println!("map: --send-goal: {said}"),
                        Err(why) => eprintln!("map: --send-goal {query:?}: {why}"),
                    }
                } else if now.duration_since(started) > SEND_GOAL_WAIT {
                    send_goal = None;
                    let why =
                        held.map_or("no map or no car position".to_owned(), |h| h.to_string());
                    eprintln!("map: --send-goal {query:?}: {why}, after {SEND_GOAL_WAIT:?}");
                }
            }
            let typed: Vec<char> = std::iter::from_fn(|| rl.get_char_pressed()).collect();
            let touched = !typed.is_empty()
                || rl.is_mouse_button_down(MouseButton::MOUSE_BUTTON_LEFT)
                || rl.get_mouse_delta().length() > 0.0
                || rl.get_mouse_wheel_move() != 0.0;
            for key in search_keys(
                &rl,
                &typed,
                search.finder.is_typing(),
                search.finder.is_open(),
            ) {
                search.key(key, &state, &mut view, source.as_mut(), now);
            }
            // The keyboard goes away once a place is picked, or the box shuts.
            keyboard_on &= search.finder.is_typing();
            let keyboard = keyboard_on.then(|| layout.keyboard());
            let on_keyboard = keyboard.as_ref().filter(|kb| kb.contains(mouse));
            let boxes = SearchLayout::new(&layout, &search.finder, keyboard.as_ref());
            let tilt_buttons = layout.tilt_buttons();
            let on_tilt = ui.raises()
                && tilt_buttons
                    .iter()
                    .any(|r| r.check_collision_point_rec(rl.get_mouse_position()));
            if search.finder.is_open() {
                pin = None;
            }
            let card = pin.is_some().then(|| TapCard::new(&layout));
            let on_card = card.as_ref().filter(|c| c.contains(mouse));
            let over_boxes =
                boxes.contains(mouse) || on_keyboard.is_some() || on_tilt || on_card.is_some();
            if rl.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT) && !debug_page {
                if let Some(kb) = on_keyboard {
                    // A tap on a key (between keys: nothing, and not the map either).
                    match kb.key_at(mouse).map(|cap| cap.press()) {
                        Some(Press::Search(key)) => {
                            search.key(key, &state, &mut view, source.as_mut(), now)
                        }
                        Some(Press::Close) => keyboard_on = false,
                        None => {}
                    }
                } else if let Some(click) = boxes.click(mouse) {
                    match click {
                        ui::Click::Field => {
                            search.key(Key::Open, &state, &mut view, source.as_mut(), now);
                            keyboard_on = true;
                        }
                        ui::Click::Result(i) => {
                            search.choose(i, &state, &mut view, source.as_mut(), now)
                        }
                        ui::Click::Button => {
                            search.key(Key::Enter, &state, &mut view, source.as_mut(), now)
                        }
                        ui::Click::Cancel => {
                            search.key(Key::Escape, &state, &mut view, source.as_mut(), now)
                        }
                    }
                } else if let Some(press) = on_card.and_then(|c| c.press(mouse)) {
                    match press {
                        ui::Press::Go => {
                            if let Some(said) =
                                go(&mut pin, &state, source.as_mut(), &mut search, now)
                            {
                                println!("map: GO pressed: {said}");
                            }
                        }
                        ui::Press::Cancel => pin = None,
                    }
                }
            }
            if !search.finder.is_open() && rl.is_key_pressed(KeyboardKey::KEY_ESCAPE) {
                pin = None;
            }

            // The HARDWARE PAGE button, or F2 (not a letter: it works while typing too).
            let tapped_hardware = rl.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT)
                && layout
                    .hardware_button()
                    .check_collision_point_rec(rl.get_mouse_position());
            if hardware.is_some() && (rl.is_key_pressed(FLIP_KEY) || tapped_hardware) {
                on_hardware = true;
            }

            // The map's own keys, unless they're letters for the search box.
            let map_keys = !search.finder.is_typing();
            if rl.is_key_pressed(KeyboardKey::KEY_F11) {
                window::toggle_fullscreen(&mut rl);
            }
            if map_keys && rl.is_key_pressed(KeyboardKey::KEY_F) {
                view.toggle_follow();
            }
            let tapped_tilt = rl.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT)
                && !debug_page
                && tilt_buttons
                    .iter()
                    .position(|r| r.check_collision_point_rec(rl.get_mouse_position()))
                    .is_some_and(|i| (i == 1) != view.tilt.is_raised());
            if ui.raises() && (tapped_tilt || map_keys && rl.is_key_pressed(KeyboardKey::KEY_V)) {
                view.toggle_tilt();
            }
            if map_keys && rl.is_key_pressed(KeyboardKey::KEY_R) {
                ui.toggle_marker();
            }
            if map_keys && rl.is_key_pressed(KeyboardKey::KEY_S) {
                streets.shown = !streets.shown;
            }
            if map_keys && rl.is_key_pressed(KeyboardKey::KEY_D) {
                debug_page = !debug_page;
            }
            let wheel = rl.get_mouse_wheel_move();
            if wheel != 0.0 && over_map && !over_boxes {
                view.zoom(WHEEL_ZOOM.powf(f64::from(wheel)), Some(mouse), &vp);
            }
            let zoom_in = [KeyboardKey::KEY_EQUAL, KeyboardKey::KEY_KP_ADD];
            let zoom_out = [KeyboardKey::KEY_MINUS, KeyboardKey::KEY_KP_SUBTRACT];
            if map_keys && zoom_in.into_iter().any(|k| rl.is_key_pressed(k)) {
                view.zoom(KEY_ZOOM, None, &vp);
            }
            if map_keys && zoom_out.into_iter().any(|k| rl.is_key_pressed(k)) {
                view.zoom(1.0 / KEY_ZOOM, None, &vp);
            }
            // A drag moves the map, a tap drops a pin: only one that starts on the map, not
            // on a box over it.
            if rl.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT)
                && over_map
                && !over_boxes
                && !debug_page
            {
                gesture.press(mouse);
            }
            if let Some((dx, dy)) = gesture.moved(mouse, layout.scale()) {
                view.pan(dx, dy);
            }
            let tapped = (!rl.is_mouse_button_down(MouseButton::MOUSE_BUTTON_LEFT))
                .then(|| gesture.release())
                .flatten();
            if let Some(c) = &state.car {
                ui.roll(c.pose);
            }
            let car_centre = state.car.as_ref().map(|c| car.centre(c.pose));
            let map_bounds = state.grid.as_ref().map(|g| g.info.bounds());
            view.update(car_centre, map_bounds, &vp);

            let label = source.label();
            let tiles = streets.frame(&view, &vp);
            let campus = Arc::clone(streets.campus());
            // --tap: once there is something to tap.
            let known = state.grid.is_some() && state.car.is_some() && streets.is_settled(&tiles);
            let tapped = tapped.or_else(|| {
                let at = tap_at.take_if(|_| known)?;
                Some(view.to_screen(at, &vp))
            });
            let signs = ui.signs(&layout, &view, &campus, streets.visible(), &state);
            let tapped = tapped.map(|at| {
                let finger = (FINGER_PX * layout.scale()) as f32;
                let (under, street) = match signs::tapped(&signs, at, finger) {
                    Some(way) => (Under::Building(Some(way)), None),
                    None => streets.under(&tiles, &view, &vp, at),
                };
                (view.to_map(at, &vp), under, street)
            });
            // A campus building picked in the search: as a tap on its pin.
            let picked = search.take_building();
            let picked = picked.map(|way| (Point::default(), Under::Building(Some(way)), None));
            if let Some((at, under, street)) = tapped.or(picked) {
                let (car, grid) = (state.car_position(), state.grid.as_ref());
                let target = stops::target(streets.campus(), at, under, street, car, grid);
                search.finder.close();
                pin = Some(Pin::new(target, now));
            }
            if press_go && pin.as_ref().is_some_and(|p| p.is_armed(now)) {
                press_go = false;
                if let Some(Err(why)) = pin.as_ref().map(|p| tap::goal(&p.target, &state, now)) {
                    eprintln!("map: --go: GO is off: {why}");
                }
                if let Some(said) = go(&mut pin, &state, source.as_mut(), &mut search, now) {
                    println!("map: --go: {said}");
                }
            }
            // After this frame's taps: the keyboard as it is now, and the key held down.
            keyboard_on &= search.finder.is_typing();
            let keyboard = keyboard_on.then(|| layout.keyboard());
            let held = keyboard
                .as_ref()
                .filter(|_| rl.is_mouse_button_down(MouseButton::MOUSE_BUTTON_LEFT))
                .and_then(|kb| kb.key_at(mouse));
            ui.prepare(&mut rl, &thread, &mut streets, &tiles);
            let mut d = rl.begin_drawing(&thread);
            let frame = MapFrame {
                state: &state,
                view: &view,
                car: &car,
                now,
                source: label,
                streets: &streets,
                tiles: &tiles,
                search: &search,
                keyboard: keyboard.as_ref().map(|kb| (kb, held)),
                debug_page,
                pin: pin.as_ref(),
                signs: &signs,
            };
            ui.draw(&mut d, &thread, &frame);
            // The little robot: only on a quiet map, the car standing still, nothing wrong.
            let busy = debug_page || pin.is_some() || search.finder.is_open();
            let quiet = Watch {
                input: touched,
                still: state
                    .car
                    .as_ref()
                    .is_none_or(|c| f64::from(c.speed.0).abs() < panel_core::easter_egg::STILL),
                alarm: tap::hold(&state, now).is_some(),
                scene: u64::from(busy),
            };
            let show = egg.update(now, quiet);
            if !busy {
                hud_app::robot::draw(&mut d, theme, show, layout.robot_room());
            }
            drop(d);
            // The hidden HARDWARE page: no keys, no clicks, no GO; news and the
            // buttons' zeros still go through its rules.
            if let Some(page) = hardware.as_mut() {
                let step = page.step(now, Input::default());
                page.frame_drawn(&step);
            }
        }

        frames += 1;
        if let Some(length) = opts.bench {
            let took = now.duration_since(started);
            if took > length {
                let fps = frames as f64 / took.as_secs_f64();
                let blur = if ui.blurs() { "on" } else { "off" };
                println!("map: {fps:.0} fps over {took:.1?} (blur {blur})");
                break;
            }
        }
        if let Some(path) = &opts.screenshot {
            if now.duration_since(started) > opts.screenshot_after.unwrap_or(SCREENSHOT_AFTER) {
                save_screenshot(&mut rl, &thread, path)?;
                break;
            }
        }
    }
    Ok(())
}

/// GO on the tap's card: sends the goal, if the card lets it; the pin is then the goal's.
/// What happened, if anything was tried.
fn go(
    pin: &mut Option<Pin>,
    state: &MapState,
    source: &mut dyn DataSource,
    search: &mut Search,
    now: Instant,
) -> Option<String> {
    let goal = pin.as_ref()?.go(state, now)?;
    let title = pin.take()?.target.title;
    let (text, good) = match source.send_goal(goal, state.frame()) {
        Ok(()) => (format!("Goal sent to the navigator: {title}"), true),
        Err(e) => (format!("Couldn't send the goal: {e:#}"), false),
    };
    search.say(text.clone(), good, now);
    let Point { x, y } = goal.position;
    Some(format!(
        "{text} (x {x:.2} m, y {y:.2} m, yaw {:.2} rad)",
        goal.yaw
    ))
}

/// This frame's keys for the search box. Typing: the letters, and the editing keys
/// (held Backspace repeats). Open: Enter and Esc. Shut: `/` opens it.
fn search_keys(rl: &RaylibHandle, typed: &[char], typing: bool, open: bool) -> Vec<Key> {
    let pressed = |k| rl.is_key_pressed(k);
    let mut keys = Vec::new();
    if typing {
        keys.extend(typed.iter().copied().map(Key::Char));
        let backspace = KeyboardKey::KEY_BACKSPACE;
        if pressed(backspace) || rl.is_key_pressed_repeat(backspace) {
            keys.push(Key::Backspace);
        }
        if pressed(KeyboardKey::KEY_UP) {
            keys.push(Key::Up);
        }
        if pressed(KeyboardKey::KEY_DOWN) {
            keys.push(Key::Down);
        }
    } else if typed.contains(&'/') {
        keys.push(Key::Open);
        return keys;
    }
    if open {
        if pressed(KeyboardKey::KEY_ENTER) || pressed(KeyboardKey::KEY_KP_ENTER) {
            keys.push(Key::Enter);
        }
        if pressed(KeyboardKey::KEY_ESCAPE) {
            keys.push(Key::Escape);
        }
    }
    keys
}

/// Saves what the window shows as a PNG. (raylib's own take_screenshot only writes into
/// the folder the program started in.)
fn save_screenshot(rl: &mut RaylibHandle, thread: &RaylibThread, path: &Path) -> Result<()> {
    let path = std::path::absolute(path)?;
    let name = path
        .to_str()
        .context("--screenshot: the path must be UTF-8")?;
    rl.load_image_from_screen(thread).export_image(name);
    if !path.exists() {
        bail!("raylib couldn't write {name}");
    }
    println!("saved {name}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(list: &[&str]) -> Vec<String> {
        std::iter::once("map")
            .chain(list.iter().copied())
            .map(String::from)
            .collect()
    }

    #[test]
    fn options_stop_at_ros_args() {
        assert!(
            Options::parse(&args(&["--demo-real"])).is_err(),
            "needs --demo"
        );
        assert!(Options::parse(&args(&["--demo", "--demo-real"])).is_ok_and(|o| o.demo_real));
        let o = Options::parse(&args(&["--demo", "--ros-args", "--whatever"])).expect("valid");
        assert!(o.demo);
        assert!(!o.fullscreen);
    }

    #[test]
    fn options_take_files() {
        let o = Options::parse(&args(&["--vehicle", "v.yaml", "--screenshot", "a.png"]))
            .expect("valid");
        assert_eq!(o.vehicle, Some(PathBuf::from("v.yaml")));
        assert_eq!(o.screenshot, Some(PathBuf::from("a.png")));
        let o = Options::parse(&args(&[
            "--screenshot",
            "a.png",
            "--screenshot-after",
            "12",
        ]))
        .expect("valid");
        assert_eq!(o.screenshot_after, Some(Duration::from_secs(12)));
        assert!(Options::parse(&args(&["--screenshot-after", "soon"])).is_err());
        assert!(Options::parse(&args(&["--config"])).is_err());
        assert!(Options::parse(&args(&["--bogus"])).is_err());
    }

    #[test]
    fn options_take_the_street_map_and_a_zoom() {
        let o = Options::parse(&args(&[
            "--streets",
            "s.pmtiles",
            "--navsat",
            "n.yaml",
            "--zoom",
            "0.2",
        ]))
        .expect("valid");
        assert_eq!(o.streets, Some(PathBuf::from("s.pmtiles")));
        assert_eq!(o.navsat, Some(PathBuf::from("n.yaml")));
        assert_eq!(o.zoom, Some(0.2));
        assert!(Options::parse(&args(&["--zoom", "-1"])).is_err());
        assert!(Options::parse(&args(&["--zoom", "near"])).is_err());
    }

    #[test]
    fn options_take_a_search() {
        let o = Options::parse(&args(&[
            "--places",
            "p.db",
            "--search",
            "carleton u",
            "--pick",
            "2",
            "--send-goal",
            "university drive",
        ]))
        .expect("valid");
        assert_eq!(o.places, Some(PathBuf::from("p.db")));
        assert_eq!(o.search.as_deref(), Some("carleton u"));
        assert_eq!(o.pick, Some(2));
        assert_eq!(o.send_goal.as_deref(), Some("university drive"));
        assert!(!o.keyboard);
        assert!(
            Options::parse(&args(&["--keyboard"]))
                .expect("valid")
                .keyboard
        );
        assert!(
            Options::parse(&args(&["--pick", "1"])).is_err(),
            "--pick needs --search"
        );
        assert!(Options::parse(&args(&["--search", "x", "--pick", "0"])).is_err());
        assert!(Options::parse(&args(&["--search"])).is_err());
    }

    #[test]
    fn options_take_a_monitor() {
        let o = Options::parse(&args(&["--monitor", "HDMI-2", "--fullscreen"])).expect("valid");
        assert_eq!(o.monitor, Some(Monitor::Name("HDMI-2".into())));
        assert!(o.fullscreen);
        let o = Options::parse(&args(&["--monitor", "0"])).expect("valid");
        assert_eq!(o.monitor, Some(Monitor::Number(0)));
        assert!(
            Options::parse(&args(&["--list-monitors"]))
                .expect("valid")
                .list_monitors
        );
        assert!(Options::parse(&args(&["--monitor"])).is_err());
        assert!(
            Options::parse(&args(&["--robot-now"]))
                .expect("valid")
                .robot_now
        );
        assert!(
            Options::parse(&args(&["--debug-page"]))
                .expect("valid")
                .debug_page
        );
        assert!(Options::parse(&args(&["--monitor", " "])).is_err());
    }

    #[test]
    fn options_take_the_hardware_page() {
        let o = Options::parse(&args(&["--hardware-page"])).expect("valid");
        assert!(o.hardware_page && !o.no_hardware);
        let o = Options::parse(&args(&["--no-hardware"])).expect("valid");
        assert!(o.no_hardware);
        assert!(Options::parse(&args(&["--hardware-page", "--no-hardware"])).is_err());
        let o = Options::parse(&args(&["--hardware-tab", "ladder"])).expect("valid");
        assert_eq!(o.hardware_tab, Some(HardwareTab::Ladder));
        assert!(Options::parse(&args(&["--hardware-tab", "car"])).is_err());
        assert!(Options::parse(&args(&["--hardware-tab", "ladder", "--no-hardware"])).is_err());
        assert!(USAGE.contains("F2 the HARDWARE page"));
    }

    #[test]
    fn the_built_in_datum_reads() {
        assert!(Datum::from_navsat_yaml(BUILT_IN_NAVSAT_YAML).is_ok());
    }
}

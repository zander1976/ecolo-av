//! hud: the in-car screen. One program: a raylib window, and the ROS node `hud`.
//!
//! Subscribes  (names from config/hud.yaml, or ROS parameters)
//!             vehicle_status_topic  aav_interfaces/VehicleStatus  speed, mode, e-stop, faults
//!             gps_topic             sensor_msgs/NavSatFix         the GPS panel
//!             gps_filtered_topic    sensor_msgs/NavSatFix         listed under TOPICS
//!             stop_sign_topic       std_msgs/Bool                 the STOP SIGN banner
//!             battery_topic         sensor_msgs/BatteryState      the strip's battery
//!             camera_topic          sensor_msgs/Image             the camera panel
//!             source_topic          aav_interfaces/DataSource     latched: the SIMULATED banner
//!             virtual_things_topic  diagnostic_msgs/DiagnosticStatus latched: the purple VIRTUAL bar
//!             watchdog_topic        std_msgs/String               the sensor watchdog: a banner,
//!                                                                 and the GO / STOP panel
//!             output_mux_topic      std_msgs/String               the output mux's gate: the
//!                                                                 GO / STOP panel (hud_core::gate)
//!             self_test_topic       diagnostic_msgs/DiagnosticStatus  the boot self-test: a small
//!                                                                 READY, or a NOT READY banner
//!             camera_status_topic   diagnostic_msgs/DiagnosticStatus  latched, one per machine:
//!                                                                 NO CAMERA, red, when a camera
//!                                                                 part couldn't start
//!             things_topic          aav_interfaces/Things         odom: drawn in AHEAD
//!             virtual_thing_list_topic aav_interfaces/Things      odom: the virtual walkers,
//!                                                                 drawn with them
//!             and only with the campus face (face: campus, --face campus; face.rs):
//!             mux_state_topic       diagnostic_msgs/DiagnosticStatus  who drives, the locks
//!             map_pose_topic        nav_msgs/Odometry             the car on the campus
//!             plan_topic            nav_msgs/Path                 the line, the way left
//!             goal_topic            geometry_msgs/PoseStamped     where to
//!             behaviour_topic       diagnostic_msgs/DiagnosticStatus  slowing, and why
//! Publishes   estop_topic           std_msgs/Bool                 only true: the e-stop button
//!             heartbeat_topic       std_msgs/UInt64               10 Hz while the screen draws:
//!                                                                 frames drawn (hud_core::heartbeat)
//! Parameters  the topics above, stale_after (s), max_speed (m/s: the gauge's redline),
//!             theme (initial_d, mocha, latte, calm; campus, campus_dark) and face
//!             (classic, campus)
//!
//! raylib owns the main thread (macOS needs that); rclrs spins on its own thread and
//! sends news over a channel (ros.rs). `--demo` swaps the ROS node for pretend data.
//!
//! usage: hud [--demo] [--fullscreen] [--monitor NAME|N] [--list-monitors] [--config FILE]
//!            [--face classic|campus] [--theme NAME] [--scene NAME] [--bench SECONDS]
//!            [--screenshot FILE] [--robot-now] [--ros-args ...]

mod demo;
mod face;
mod face_demo;
#[cfg(feature = "ros")]
mod ros;
mod source;
mod ui;

use std::{
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use hud_app::{paint, window};
use hud_core::{
    config::{Face, HudConfig},
    robot::{EasterEgg, EggSettings},
    screen::Monitor,
    state::HudState,
    theme::ThemeName,
};
use map_core::{
    config::MapConfig,
    face::{echo, robot_watch},
    state::MapState,
};
use raylib::prelude::*;

use crate::{
    demo::Demo,
    face::CampusFace,
    face_demo::{FaceDemo, Scene},
    source::DataSource,
    ui::Ui,
};

const USAGE: &str = "\
usage: hud [--demo] [--fullscreen] [--monitor NAME|N] [--list-monitors] [--config FILE]
           [--face classic|campus] [--theme NAME] [--scene NAME] [--streets FILE]
           [--bench SECONDS] [--screenshot FILE [--screenshot-after SECONDS]] [--robot-now]
           [--ros-args ...]

  --demo             pretend data: no ROS, no car
  --fullscreen       fill the screen (F11 switches too)
  --monitor NAME|N   open on this monitor: its name exactly (HDMI-1, as xrandr says) or
                     its number (0 = the first). Not there: an error that lists them
  --list-monitors    print the monitors' numbers, names and sizes, then quit
  --config FILE      topic names from FILE instead of the built-in config/hud.yaml
  --face NAME        campus (the default: the campus round the car, what it does and
                     why) or classic (the gauge, the camera, the topics); over the
                     face parameter
  --theme NAME       the colours; the campus face: campus (light) or campus_dark
  --scene NAME       with --demo, the campus face: only this one, again and again: drive,
                     person, estop, silent or parked
  --streets FILE     the campus face's street map, for config/map.yaml's
  --bench SECONDS    draw as fast as it can, print the frame time, then quit
  --screenshot FILE  save the window as a PNG after 4 s, then quit (for the docs)
  --screenshot-after SECONDS
                     when to save it instead: the demo's STOP is at 50 s, AUTO STOP at 37 s
  --robot-now        the little robot's eyes (the easter egg) after 1 s of quiet; with
                     --demo the car is parked
  --ros-args ...     passed to ROS, e.g. --ros-args -p gps_topic:=/localization/gps/fix";

/// When --screenshot saves its picture, unless --screenshot-after says otherwise: once the
/// data has had time to arrive.
const SCREENSHOT_AFTER: Duration = Duration::from_secs(4);

/// `--robot-now`: the quiet before the eyes peek.
const ROBOT_NOW_AFTER: Duration = Duration::from_secs(1);

/// --bench counts from here on: the street map takes a moment to load.
const BENCH_FROM: Duration = Duration::from_secs(3);

/// What the command line asks for over the settings.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Asked {
    face: Option<Face>,
    theme: Option<ThemeName>,
}

impl Asked {
    fn apply(self, config: &mut HudConfig) {
        config.face = self.face.unwrap_or(config.face);
        config.theme = self.theme.unwrap_or(config.theme);
    }
}

/// The command line, before `--ros-args`.
#[derive(Debug, Default)]
struct Options {
    demo: bool,
    fullscreen: bool,
    monitor: Option<Monitor>,
    list_monitors: bool,
    config: Option<PathBuf>,
    asked: Asked,
    scene: Option<Scene>,
    streets: Option<String>,
    bench: Option<Duration>,
    screenshot: Option<PathBuf>,
    screenshot_after: Option<Duration>,
    robot_now: bool,
}

impl Options {
    /// Reads our own options; stops at `--ros-args`, which belongs to ROS.
    fn parse(args: &[String]) -> Result<Self> {
        let mut opts = Self::default();
        let mut it = args.iter().skip(1);
        while let Some(arg) = it.next() {
            match arg.as_str() {
                "--ros-args" => break,
                "--demo" => opts.demo = true,
                "--fullscreen" => opts.fullscreen = true,
                "--list-monitors" => opts.list_monitors = true,
                "--monitor" => {
                    let m = it.next().context("--monitor needs a name or a number")?;
                    opts.monitor = Some(m.parse()?);
                }
                "--config" => {
                    opts.config = Some(it.next().context("--config needs a file")?.into())
                }
                "--screenshot" => {
                    opts.screenshot = Some(it.next().context("--screenshot needs a file")?.into())
                }
                "--screenshot-after" => {
                    let s = it.next().context("--screenshot-after needs seconds")?;
                    opts.screenshot_after = Some(seconds(s)?);
                }
                "--robot-now" => opts.robot_now = true,
                "--streets" => {
                    opts.streets = Some(it.next().context("--streets needs a file")?.clone())
                }
                "--bench" => {
                    let s = it.next().context("--bench needs seconds")?;
                    opts.bench = Some(seconds(s)?);
                }
                "--face" => {
                    let s = it.next().context("--face needs classic or campus")?;
                    opts.asked.face = Some(s.parse()?);
                }
                "--theme" => {
                    let s = it.next().context("--theme needs a name")?;
                    opts.asked.theme = Some(s.parse()?);
                }
                "--scene" => {
                    let s = it.next().context("--scene needs a name")?;
                    opts.scene = Some(s.parse()?);
                }
                "-h" | "--help" => {
                    println!("{USAGE}");
                    std::process::exit(0);
                }
                other => bail!("unknown option {other:?}\n{USAGE}"),
            }
        }
        if opts.scene.is_some() && !(opts.demo && opts.asked.face != Some(Face::Classic)) {
            bail!("--scene needs --demo and the campus face: it is pretend data");
        }
        Ok(opts)
    }
}

fn seconds(s: &str) -> Result<Duration> {
    let secs: f64 = s.parse().with_context(|| format!("not seconds: {s:?}"))?;
    Duration::try_from_secs_f64(secs).with_context(|| format!("not a time: {s:?}"))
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
            let text = std::fs::read_to_string(path)
                .with_context(|| format!("reading {}", path.display()))?;
            HudConfig::from_yaml(&text).with_context(|| format!("in {}", path.display()))?
        }
        None => HudConfig::default(),
    };
    let (source, config) = open_source(&opts, args, config)?;
    run(&opts, source, config)
}

/// The demo, or the ROS node (which may rename topics from its parameters).
fn open_source(
    opts: &Options,
    args: Vec<String>,
    mut config: HudConfig,
) -> Result<(Box<dyn DataSource>, HudConfig)> {
    if opts.demo {
        opts.asked.apply(&mut config);
        let now = Instant::now();
        let demo: Box<dyn DataSource> = match config.face {
            Face::Classic => Box::new(Demo::new(now)),
            // The little robot only shows beside a car that stands.
            Face::Campus => Box::new(FaceDemo::new(
                now,
                opts.scene.or(opts.robot_now.then_some(Scene::Parked)),
            )),
        };
        return Ok((demo, config));
    }
    #[cfg(feature = "ros")]
    {
        let (source, config) = ros::RosSource::start(args, config, opts.asked)?;
        Ok((Box::new(source), config))
    }
    #[cfg(not(feature = "ros"))]
    {
        let _ = (args, &mut config);
        bail!("this hud was built without ROS (--no-default-features): run it with --demo")
    }
}

/// The window's face, as asked.
enum Screen {
    Classic(Box<Ui>),
    Campus(Box<CampusFace>),
}

impl Screen {
    /// The e-stop button's place in the window, in window pixels.
    fn estop_button(&self, window_w: i32, window_h: i32) -> Rectangle {
        match self {
            Self::Classic(_) => Ui::estop_button(window_w, window_h),
            Self::Campus(_) => CampusFace::estop_button(window_w, window_h),
        }
    }
}

/// The window's loop: news in, a click on the e-stop out, one frame drawn.
fn run(opts: &Options, mut source: Box<dyn DataSource>, config: HudConfig) -> Result<()> {
    let (mut rl, thread) = raylib::init()
        .size(1280, 720)
        .title("AAV HUD")
        .resizable()
        .msaa_4x()
        .highdpi()
        .log_level(TraceLogLevel::LOG_WARNING)
        .build();
    // Escape would close the HUD by accident; the window's close button still does.
    rl.set_exit_key(None);
    // --bench: as fast as it can, to measure; otherwise 30 frames a second is plenty.
    rl.set_target_fps(if opts.bench.is_some() { 0 } else { 30 });
    rl.set_window_min_size(640, 360);
    window::place(&mut rl, opts.monitor.as_ref(), opts.fullscreen)?;
    // The speed gauge's scale, from max_speed (validate() has checked it).
    let dial = config.gauge()?;
    let theme = config.face.theme(config.theme).theme();
    let mut map_config = MapConfig::default();
    if let Some(file) = &opts.streets {
        map_config.street_map.clone_from(file);
    }
    let mut screen = match config.face {
        Face::Classic => Screen::Classic(Box::new(Ui::new(&mut rl, &thread, theme, dial))),
        Face::Campus => {
            let face = CampusFace::new(&mut rl, &thread, theme, &map_config)?;
            Screen::Campus(Box::new(face))
        }
    };
    let mut state = HudState::new(config);
    // The campus face's map: the same news, and the map's own rules.
    let mut map = MapState::new(map_config);
    let mut frames: u32 = 0;
    let started = Instant::now();
    // The little robot (the campus face's): across once at start-up, then its eyes peek
    // when all is quiet.
    let mut settings = state.config.easter_egg_settings();
    if opts.robot_now {
        settings = EggSettings {
            on: true,
            idle_after: ROBOT_NOW_AFTER,
        };
    } else if opts.bench.is_some() || opts.screenshot.is_some() {
        settings.on = false;
    }
    let mut egg = EasterEgg::new(settings, started);
    if !opts.robot_now {
        egg.drive_across(started);
    }
    let mut mouse = rl.get_mouse_position();

    while !rl.window_should_close() && !source.has_stopped() {
        let now = Instant::now();
        for update in source.drain(now) {
            if let Some(update) = echo(&update) {
                map.apply(update, now);
            }
            state.apply(update, now);
        }
        for update in source.drain_map() {
            map.apply(update, now);
        }
        if let (Some(picture), Screen::Classic(ui)) = (state.take_new_picture(), &mut screen) {
            if let Err(e) = ui.upload(&mut rl, &thread, &picture) {
                state.picture_problem = Some(format!("can't show the picture: {e}"));
            }
        }
        if rl.is_key_pressed(KeyboardKey::KEY_F11) {
            window::toggle_fullscreen(&mut rl);
        }
        let button = screen.estop_button(rl.get_screen_width(), rl.get_screen_height());
        let hover = button.check_collision_point_rec(rl.get_mouse_position());
        // A touchscreen's tap arrives as a left click.
        if hover && rl.is_mouse_button_pressed(MouseButton::MOUSE_BUTTON_LEFT) {
            source.press_estop();
            state.estop_pressed();
        }
        // Any touch at all hides the little robot.
        let pointer = rl.get_mouse_position();
        let touched = rl.get_key_pressed().is_some()
            || rl.is_mouse_button_down(MouseButton::MOUSE_BUTTON_LEFT)
            || pointer != mouse;
        mouse = pointer;
        let show = egg.update(now, robot_watch(&state, &map, touched, now));
        let label = source.label();
        if let Screen::Campus(face) = &mut screen {
            face.prepare(&rl, &thread, &map);
        }
        let mut d = rl.begin_drawing(&thread);
        match &mut screen {
            Screen::Classic(ui) => ui.draw(&mut d, &state, now, label, hover),
            Screen::Campus(face) => {
                face.draw(&mut d, &state, &map, now, hover);
                CampusFace::robot(&mut d, theme, show);
            }
        }
        let width = d.get_screen_width();
        paint::virtual_bar(&mut d, width, state.virtual_things.as_deref());
        drop(d);
        // On the screen now: the heartbeat may say so.
        source.frame_drawn();

        if let Some(length) = opts.bench {
            let measured = now.saturating_duration_since(started + BENCH_FROM);
            if measured > length {
                let ms = measured.as_secs_f64() * 1000.0 / f64::from(frames.max(1));
                let (w, h) = (rl.get_render_width(), rl.get_render_height());
                println!("hud: {ms:.2} ms a frame ({frames} frames, {w} x {h} pixels)");
                break;
            }
            frames += u32::from(!measured.is_zero());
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
        std::iter::once("hud")
            .chain(list.iter().copied())
            .map(String::from)
            .collect()
    }

    #[test]
    fn options_stop_at_ros_args() {
        let o = Options::parse(&args(&["--demo", "--ros-args", "--whatever"])).expect("valid");
        assert!(o.demo);
        assert!(!o.fullscreen);
    }

    #[test]
    fn options_take_files() {
        let o = Options::parse(&args(&["--config", "a.yaml", "--fullscreen"])).expect("valid");
        assert_eq!(o.config, Some(PathBuf::from("a.yaml")));
        assert!(o.fullscreen);
        assert!(Options::parse(&args(&["--config"])).is_err());
        assert!(Options::parse(&args(&["--bogus"])).is_err());
    }

    #[test]
    fn options_take_a_screenshot_time() {
        let o = Options::parse(&args(&[
            "--screenshot",
            "a.png",
            "--screenshot-after",
            "50",
        ]))
        .expect("valid");
        assert_eq!(o.screenshot, Some(PathBuf::from("a.png")));
        assert_eq!(o.screenshot_after, Some(Duration::from_secs(50)));
        assert!(Options::parse(&args(&["--screenshot-after", "soon"])).is_err());
        assert!(Options::parse(&args(&["--screenshot-after", "-1"])).is_err());
        assert!(Options::parse(&args(&["--screenshot-after"])).is_err());
    }

    #[test]
    fn options_take_a_face() {
        let campus = ["--demo", "--face", "campus"];
        let o = Options::parse(&args(&campus)).expect("valid");
        let mut config = HudConfig::default();
        o.asked.apply(&mut config);
        assert_eq!(config.face, Face::Campus);
        let classic = Options::parse(&args(&["--face", "classic"])).expect("valid");
        classic.asked.apply(&mut config);
        assert_eq!(config.face, Face::Classic);
        let dark = [
            &campus[..],
            &["--theme", "campus_dark", "--scene", "person"],
        ]
        .concat();
        let o = Options::parse(&args(&dark)).expect("valid");
        assert_eq!(o.asked.theme, Some(ThemeName::CampusDark));
        assert_eq!(o.scene, Some(Scene::Person));
        assert!(Options::parse(&args(&["--face", "new"])).is_err());
        assert!(Options::parse(&args(&["--demo", "--scene", "person"])).is_ok());
        let gauge = ["--demo", "--face", "classic", "--scene", "person"];
        assert!(Options::parse(&args(&gauge)).is_err());
        // Pretend news never mixes with a real car's.
        assert!(Options::parse(&args(&["--face", "campus", "--scene", "person"])).is_err());
    }

    #[test]
    fn options_take_a_monitor() {
        let o = Options::parse(&args(&["--monitor", "HDMI-1", "--fullscreen"])).expect("valid");
        assert_eq!(o.monitor, Some(Monitor::Name("HDMI-1".into())));
        let o = Options::parse(&args(&["--monitor", "1"])).expect("valid");
        assert_eq!(o.monitor, Some(Monitor::Number(1)));
        assert!(
            Options::parse(&args(&["--list-monitors"]))
                .expect("valid")
                .list_monitors
        );
        assert!(Options::parse(&args(&["--monitor"])).is_err());
        assert!(Options::parse(&args(&["--monitor", ""])).is_err());
    }
}

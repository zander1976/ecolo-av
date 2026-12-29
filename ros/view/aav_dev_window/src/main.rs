//! The developer window (`docs/designs/2026-11-05_own-simulator.md`): Ben's layout, in Bevy
//! and egui, for laptops.
//!
//! ```text
//! dev_window [--live] [--developer] [--ndt-map FILE] [--click-goal X,Y] [--cubes N] [--all-layers]
//!            [--map-whole] [--map 2d|2.5d] [--map-up north|car] [--page sensors|where|sees|plan|plots|events|diagnostics|car|hear] [--seconds S] [--screenshot FILE]
//! ```
//!
//! Without `--live`: pretend data, with no ROS. `--live` (the `ros` feature) is the node
//! `dev_window`; its topics are in `ros.rs`. `--developer` lets it send goals and set the
//! e-stop, in the simulator only: `tools/dev_window.sh` is what gives it.
//!
//! `--seconds` is the speed test: no vsync, the frame rate printed, then it exits.
//! `--all-layers` starts with every layer on (the ground too). `--map-whole` starts the
//! map panel on the whole map (the button; F follows the car). `--map 2.5d` starts it tilted, the
//! buildings as blocks (with `--chunks`); `--map-up car` with the car's way up (the panel's
//! buttons too; `world_view::map_look`). `--screenshot` saves one picture halfway
//! through `--seconds`. `--click-goal X,Y` is what a click and the two presses do, after
//! `CLICK_AFTER` seconds, through the same gates: macOS blocks scripted clicks.

#[cfg(feature = "ros")]
mod ros;

use std::path::PathBuf;

use bevy::{
    app::AppExit,
    prelude::*,
    render::view::screenshot::{save_to_disk, Screenshot},
    window::PresentMode,
};
use bevy_egui::EguiPlugin;
use debug_core::ndt::MapFile;
use map_core::geom::Point;
use world_view::{
    car_frames, feed,
    feed::Feed,
    lanes, panels, pretend,
    scene3d::{ScenePlugin, SceneSet, Source},
};

const USAGE: &str = "usage: dev_window [--live] [--developer] [--ndt-map FILE] \
                     [--click-goal X,Y] [--cubes N] \
                     [--all-layers] [--map-whole] [--map 2d|2.5d] [--map-up north|car] [--map-only] [--map-span M] [--title WORDS] [--position X,Y] \
                     [--page sensors|where|sees|plan|plots|events|diagnostics|car|hear] [--seconds S] [--screenshot FILE] [--screenshot-every S]";
/// One NDT map cube's edge on screen, metres: at 1 m a kerb looked as big as a building.
const NDT_CELL: f64 = 0.5;
/// What this run was asked for.
#[derive(Resource, Clone, Debug)]
struct Options {
    live: bool,
    developer: bool,
    ndt_map: Option<String>,
    lanes: Option<String>,
    chunks: Option<String>,
    click_goal: Option<[f64; 2]>,
    cubes: u32,
    all_layers: bool,
    /// The map panel starts with the whole map, not following the car.
    map_whole: bool,
    /// The map panel's look at the start: `--map 2.5d`, `--map-up car`.
    map_look: (Option<String>, Option<String>),
    seconds: Option<f32>,
    screenshot: Option<PathBuf>,
    /// Save the screenshot again every so many seconds: the newest picture of a long run.
    screenshot_every: Option<f32>,
    /// Only the status strip and the map panel: the navigation view (`pixi run nav-view`).
    map_only: bool,
    /// The window's title; `None` for the program's own.
    title: Option<String>,
    /// How many metres across the map panel starts, round the car.
    map_span: Option<f64>,
    /// Where the window opens on the screen, in pixels from its top left.
    position: Option<[i32; 2]>,
    /// The corner's tab at the start: a page (sensors, where, sees, plan; wrap-up step 4),
    /// or plots, events, diagnostics, car (28 Nov), hear (28 Dec).
    page: Option<panels::Tab>,
}

impl Options {
    fn parse(args: impl Iterator<Item = String>) -> Result<Self, String> {
        let mut options = Self {
            live: false,
            developer: false,
            ndt_map: None,
            lanes: None,
            chunks: None,
            click_goal: None,
            cubes: 20_000,
            all_layers: false,
            map_whole: false,
            map_look: (None, None),
            seconds: None,
            screenshot: None,
            screenshot_every: None,
            map_only: false,
            title: None,
            map_span: None,
            position: None,
            page: None,
        };
        let mut args = args;
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
            match arg.as_str() {
                "--live" => options.live = true,
                "--developer" => options.developer = true,
                "--ndt-map" => options.ndt_map = Some(value()?),
                "--lanes" => options.lanes = Some(value()?),
                "--chunks" => options.chunks = Some(value()?),
                "--click-goal" => {
                    let text = value()?;
                    let parsed = text
                        .split_once(',')
                        .and_then(|(x, y)| Some([x.trim().parse().ok()?, y.trim().parse().ok()?]));
                    options.click_goal =
                        Some(parsed.ok_or(format!("--click-goal {text}: use X,Y in metres"))?);
                }
                "--cubes" => {
                    options.cubes = value()?.parse().map_err(|e| format!("--cubes: {e}"))?;
                }
                "--seconds" => {
                    options.seconds =
                        Some(value()?.parse().map_err(|e| format!("--seconds: {e}"))?);
                }
                "--all-layers" => options.all_layers = true,
                "--map-whole" => options.map_whole = true,
                "--map" => options.map_look.0 = Some(value()?),
                "--map-up" => options.map_look.1 = Some(value()?),
                "--screenshot" => options.screenshot = Some(value()?.into()),
                "--screenshot-every" => {
                    options.screenshot_every = Some(
                        value()?
                            .parse()
                            .ok()
                            .filter(|s: &f32| *s >= 0.5)
                            .ok_or("--screenshot-every: seconds, 0.5 or more")?,
                    );
                }
                "--map-only" => options.map_only = true,
                "--title" => options.title = Some(value()?),
                "--map-span" => {
                    options.map_span = Some(
                        value()?
                            .parse()
                            .ok()
                            .filter(|m: &f64| m.is_finite() && *m > 0.0)
                            .ok_or("--map-span: metres across, more than 0")?,
                    );
                }
                "--position" => {
                    let text = value()?;
                    let parsed = text
                        .split_once(',')
                        .and_then(|(x, y)| Some([x.trim().parse().ok()?, y.trim().parse().ok()?]));
                    options.position =
                        Some(parsed.ok_or(format!("--position {text}: use X,Y in pixels"))?);
                }
                "--page" => {
                    let word = value()?;
                    options.page = Some(panels::Tab::from_word(&word).ok_or(format!(
                        "--page {word}: sensors, where, sees, plan, plots, events, diagnostics, car or hear"
                    ))?);
                }
                other => return Err(format!("unknown option {other}")),
            }
        }
        Ok(options)
    }
}
/// The frame times of the speed test, after it has warmed up.
#[derive(Resource, Default)]
struct SpeedTest {
    frames: Vec<f32>,
    /// When the last screenshot was asked for, seconds.
    shot_at: Option<f32>,
}

/// How long `--click-goal` waits, seconds: Nav2 needs time to start.
const CLICK_AFTER: f32 = 20.0;
/// How long the speed test lets things settle before it counts, in seconds.
const WARM_UP: f32 = 3.0;

fn make_source(options: &Options) -> Result<Box<dyn Feed>, String> {
    if !options.live {
        return Ok(Box::new(pretend::PretendFeed::new(options.cubes)));
    }
    #[cfg(feature = "ros")]
    {
        ros::RosFeed::start(options.developer).map(|feed| Box::new(feed) as Box<dyn Feed>)
    }
    #[cfg(not(feature = "ros"))]
    {
        Err("--live needs the ros feature: use pixi run dev-window --live".to_owned())
    }
}

fn main() -> AppExit {
    let options = match Options::parse(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("{message}\n{USAGE}");
            return AppExit::from_code(2);
        }
    };
    let source = match make_source(&options) {
        Ok(source) => source,
        Err(message) => {
            eprintln!("{message}");
            return AppExit::from_code(1);
        }
    };
    let present_mode = if options.seconds.is_some() {
        PresentMode::AutoNoVsync
    } else {
        PresentMode::AutoVsync
    };
    let mut ui_state = panels::UiState::default();
    match feed::lidar_mount() {
        Ok(eyes) => ui_state.eyes = eyes,
        Err(why) => ui_state.world.note(format!("the car's eyes: {why}")),
    }
    ui_state.layers.nav2_cubes = options.all_layers;
    ui_state.layers.ground |= options.all_layers;
    ui_state.layers.particles |= options.all_layers;
    if let Some(tab) = options.page {
        ui_state.tab = tab;
    }

    if options.map_whole {
        ui_state.map.show_whole();
    }
    ui_state.map_only = options.map_only;
    ui_state.map_look = world_view::map_look::MapLook::from_page(
        options.map_look.0.as_deref(),
        options.map_look.1.as_deref(),
    );
    if let Some(metres) = options.map_span {
        ui_state.map.start_span(metres);
    }
    let position = options
        .position
        .map_or(WindowPosition::Automatic, |[x, y]| {
            WindowPosition::At(IVec2::new(x, y))
        });
    match feed::body() {
        Ok(body) => ui_state.world.body = Some(body),
        Err(why) => ui_state.world.note(format!("the car's body: {why}")),
    }
    match car_frames::vehicle_mounts() {
        Ok(mounts) => ui_state.world.file_mounts = mounts,
        Err(why) => ui_state
            .world
            .note(format!("vehicle.yaml's sensors: {why}")),
    }
    let title = options.title.clone().unwrap_or_else(|| {
        if options.map_only {
            "AAV navigation view".to_owned()
        } else {
            "AAV developer window".to_owned()
        }
    });
    let size = if options.map_only {
        (900, 760)
    } else {
        (1600, 1000)
    };
    ui_state.world.ndt = if options.live {
        options.ndt_map.as_deref().map(|path| {
            let file = MapFile::read(path, NDT_CELL);
            ui_state.world.note(file.to_string());
            file.cells().cloned()
        })
    } else {
        Some(Some(pretend::ndt_cells()))
    }
    .flatten();
    if let Some(path) = options.lanes.as_deref() {
        match lanes::read(path) {
            Ok(lines) => {
                ui_state
                    .world
                    .note(format!("{path}: {} lane lines", lines.len()));
                ui_state.world.lanes = lines;
            }
            Err(why) => ui_state.world.note(format!("{path}: {why}")),
        }
    }
    if let Some(path) = options.chunks.as_deref() {
        match map_chunks::files::read_grid(std::path::Path::new(path)) {
            Ok(grid) => {
                ui_state
                    .world
                    .note(format!("{path}: {} m chunks", grid.size()));
                ui_state.world.chunks = Some(grid);
                ui_state.world.chunk_folder = Some(path.into());
            }
            Err(why) => ui_state.world.note(format!("{path}: {why}")),
        }
    }

    let options_cubes = options.cubes;
    App::new()
        .insert_resource(ClearColor(Color::BLACK))
        .insert_resource(options)
        .insert_resource(ui_state)
        .insert_resource(Source(source))
        .init_resource::<SpeedTest>()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title,
                position,
                resolution: size.into(),
                present_mode,
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .add_plugins(ScenePlugin {
            cubes: options_cubes,
        })
        .add_systems(Update, (click_goal, speed_test).chain().after(SceneSet))
        .run()
}

/// `--click-goal`: the same refusal and gates as a person's click and two presses.
fn click_goal(
    time: Res<Time<Real>>,
    options: Res<Options>,
    mut source: ResMut<Source>,
    mut state: ResMut<panels::UiState>,
    mut done: Local<bool>,
) {
    let Some([x, y]) = options.click_goal else {
        return;
    };
    if *done || time.elapsed_secs() < CLICK_AFTER {
        return;
    }
    *done = true;
    panels::click_and_confirm(&mut state, source.0.as_mut(), Point::new(x, y));
}

/// `--seconds`: counts frames after the warm-up, prints the rate and exits.
fn speed_test(
    mut commands: Commands,
    time: Res<Time<Real>>,
    options: Res<Options>,
    mut test: ResMut<SpeedTest>,
    mut exit: MessageWriter<AppExit>,
) {
    let elapsed = time.elapsed_secs();
    let shot_at = WARM_UP + options.seconds.unwrap_or(0.0) / 2.0;
    let due = match (options.screenshot_every, test.shot_at) {
        (_, None) => elapsed > shot_at,
        (Some(every), Some(last)) => elapsed > last + every,
        (None, Some(_)) => false,
    };
    if due {
        if let Some(path) = &options.screenshot {
            commands
                .spawn(Screenshot::primary_window())
                .observe(save_to_disk(path.clone()));
            test.shot_at = Some(elapsed);
        }
    }
    let Some(seconds) = options.seconds else {
        return;
    };
    if elapsed > WARM_UP {
        test.frames.push(time.delta_secs());
    }
    if elapsed > WARM_UP + seconds {
        let mut frames = test.frames.clone();
        frames.sort_by(f32::total_cmp);
        let total: f32 = frames.iter().sum();
        let worst = frames
            .get(frames.len().saturating_mul(99) / 100)
            .copied()
            .unwrap_or(0.0);
        println!(
            "cubes {}: {:.1} fps on average, slowest 1% of frames {:.1} ms, over {} frames",
            options.cubes,
            frames.len() as f32 / total.max(f32::EPSILON),
            worst * 1000.0,
            frames.len(),
        );
        exit.write(AppExit::Success);
    }
}

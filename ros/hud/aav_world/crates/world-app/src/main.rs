//! The world sim (`docs/designs/2026-12-03_digital-twin.md`, section 6): every car on one
//! campus, on a laptop. Bevy and egui, with the developer window's scene and panels
//! (`world-view`).
//!
//! ```text
//! aav_world [--pretend] [--domains 42,61-80] [--attach NAME] [--cubes N]
//!           [--seconds S] [--screenshot FILE] [--sky]
//! ```
//!
//! It joins every watched domain (the `ros` feature, `ros.rs`): the real car's (42, over
//! the network, watch only) and the virtual cars' (61-80, this computer only). A car is found
//! only by its `/system/car`. Each car is drawn in its colour, with its name and domain
//! over it; a red outline on a car with a part on anything but real data. The scene and
//! panels stay dark until you attach to one car (the CARS window, or `--attach NAME`): then
//! its lidar, its voxels and a follow camera. It sends nothing to any car: the panels'
//! buttons are refused.
//!
//! `--pretend`: three pretend cars, no ROS. `--seconds`: run that long, then exit;
//! `--screenshot` saves the window halfway through, panels and labels too (off screen:
//! the scene and egui each into a picture, joined by `glass`); each car's pose is printed at the
//! start, the picture and the end.
//!
//! `--sky` (W2): one sky for every virtual car. It sends `aav_description`'s `sky.yaml`
//! (compiled in), with this run's start as the epoch, once, latched, on `/vehicle/sim/sky`
//! in each virtual car's domain (61-80; never 42: world-core's guard). Only its write.

use std::{
    path::PathBuf,
    sync::{Arc, Mutex, PoisonError},
    time::Instant,
};

use bevy::{
    app::AppExit,
    camera::{ImageRenderTarget, RenderTarget},
    prelude::*,
    render::{
        render_resource::{TextureFormat, TextureUsages},
        view::screenshot::{save_to_disk, Screenshot, ScreenshotCaptured},
    },
    window::PrimaryWindow,
};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext};
use map_core::geom::{Point, Pose as MapPose};
use world_core::{
    cars::{self, Registry},
    guard,
    others::Others,
    pose::Pose,
};
use world_view::{
    feed::{self, Feed, Update},
    panels::{self, UiState},
    scene3d::{CubesCamera, ScenePlugin, SceneSet, Source},
};

use world_app::{
    car_scene::{self, CarBody, CarLook, NameTag},
    link::{clock, News, Watch},
    pretend,
};

const USAGE: &str = "usage: aav_world [--pretend] [--domains 42,61-80] [--attach NAME] \
                     [--cubes N] [--seconds S] [--screenshot FILE] [--chunks DIR] [--hidden] \
                     [--sky]";
/// Seconds before `--screenshot`'s clock starts: the window and the first news settle.
const WARM_UP: f32 = 3.0;
/// The most lidar points drawn: lines cost more than cubes.
const MAX_POINTS: usize = 6_000;
/// How far the camera stands back from the cars before it's attached, metres.
const OVERVIEW: f32 = 70.0;

/// What this run was asked for.
#[derive(Resource, Clone, Debug)]
struct Options {
    pretend: bool,
    domains: Vec<u8>,
    attach: Option<String>,
    cubes: u32,
    seconds: Option<f32>,
    screenshot: Option<PathBuf>,
    /// A map's chunks (`maps/campus/chunks`): its static cells and stop signs in 3D.
    chunks: Option<PathBuf>,
    /// No window on the screen: the world sim still places each virtual car's body in the
    /// others' Ravensim (`twin-demo` with `AAV_NO_OPEN`: a test or a helper, 6 Dec).
    hidden: bool,
    /// Send one sky to every virtual car (W2: `sky.yaml`, latched on `/vehicle/sim/sky`).
    sky: bool,
}

impl Options {
    fn parse(args: impl Iterator<Item = String>) -> Result<Self, String> {
        let mut options = Self {
            pretend: false,
            domains: cars::watched_domains().collect(),
            attach: None,
            cubes: 20_000,
            seconds: None,
            screenshot: None,
            chunks: None,
            hidden: false,
            sky: false,
        };
        let mut args = args;
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
            match arg.as_str() {
                "--pretend" => options.pretend = true,
                "--domains" => options.domains = guard::parse_domains(&value()?)?,
                "--attach" => options.attach = Some(value()?),
                "--cubes" => {
                    options.cubes = value()?.parse().map_err(|e| format!("--cubes: {e}"))?;
                }
                "--seconds" => {
                    options.seconds =
                        Some(value()?.parse().map_err(|e| format!("--seconds: {e}"))?);
                }
                "--screenshot" => options.screenshot = Some(value()?.into()),
                "--chunks" => options.chunks = Some(value()?.into()),
                "--hidden" => options.hidden = true,
                "--sky" => options.sky = true,
                other => return Err(format!("unknown option {other}")),
            }
        }
        Ok(options)
    }
}

/// Every car, and the one attached.
#[derive(Resource, Default)]
struct World {
    cars: Registry,
    attached: Option<u8>,
    /// A press in the CARS window: attach to this domain, or to none.
    request: Option<Option<u8>>,
    /// `--attach NAME`, until that car is heard.
    want: Option<String>,
    /// Each domain whose announcement was refused, and why (said once).
    refused: Vec<(u8, String)>,
    /// The other cars' bodies in each virtual car's Ravensim (step 5).
    others: Others,
}

/// The domains' news.
#[derive(Resource)]
struct Domains(Box<dyn Watch>);

/// The attached car's lidar, on the map.
#[derive(Resource, Default)]
struct Lidar(Vec<[f32; 3]>);

/// What goes to the scene's feed: the attached car's news.
#[derive(Resource, Clone, Default)]
struct Inbox(Arc<Mutex<Vec<Update>>>);

impl Inbox {
    fn push(&self, update: Update) {
        self.0
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(update);
    }
}

/// The scene's feed: only the attached car's news, and every command refused.
struct AttachedFeed(Inbox);

impl Feed for AttachedFeed {
    fn label(&self) -> &'static str {
        "WORLD SIM, WATCH ONLY"
    }

    fn drain(&mut self, _now: Instant) -> Vec<Update> {
        std::mem::take(&mut *self.0 .0.lock().unwrap_or_else(PoisonError::into_inner))
    }

    fn may_command(&self) -> Result<(), String> {
        Err("the world sim only watches: drive from the car's own screens".to_owned())
    }

    fn send_goal(&mut self, _goal: MapPose) -> Result<(), String> {
        self.may_command()
    }

    fn press_estop(&mut self) -> Result<(), String> {
        self.may_command()
    }
}

/// `--seconds` and `--screenshot`.
#[derive(Resource, Default)]
struct Run {
    started: bool,
    shot: bool,
    /// The off-screen camera's picture, and the frames it has drawn.
    film: Option<(Handle<Image>, u32)>,
    /// egui's own off-screen picture, once the panels moved onto it.
    glass: Option<Handle<Image>>,
    /// The pictures' size (the window's size in points) and the window's pixels a point.
    size: UVec2,
    scale: f32,
}

/// The screenshot's two pictures as they come back from the GPU: the scene and the panels.
#[derive(Resource, Default)]
struct Shots {
    scene: Option<Image>,
    panels: Option<Image>,
}

/// The screenshot's camera: it follows the scene's camera into an off-screen picture, so a
/// window that macOS doesn't draw (hidden, behind another) still gives a real picture. The
/// egui camera (the panels, the CARS window, the cars' labels) moves onto a transparent
/// picture of its own for the last second, laid over the scene's (`glass`); the window
/// then has no panels until the program ends.
#[derive(Component)]
struct FilmCamera;

/// Each car's body in the scene (its car scene's root), by domain.
#[derive(Resource, Default)]
struct Bodies(std::collections::BTreeMap<u8, Entity>);

/// Each car's pose now, on stdout: `--seconds` prints it at the start, the screenshot
/// and the end, so a run shows the cars moving without a person watching.
fn say_poses(world: &World, when: &str) {
    let now = clock();
    for car in world.cars.cars() {
        match car.track.at(now) {
            Some(p) => println!(
                "{when}: {} at x {:.2} y {:.2} yaw {:.2}",
                car.label(),
                p.x,
                p.y,
                p.yaw
            ),
            None => println!("{when}: {} has no pose yet", car.label()),
        }
    }
}

fn make_watch(options: &Options) -> Result<Box<dyn Watch>, String> {
    if options.pretend {
        return Ok(Box::new(pretend::PretendWatch::default()));
    }
    #[cfg(feature = "ros")]
    {
        use world_app::ros::{RosWatch, SkySend};
        let sky = if options.sky {
            let sky = world_core::sky::Sky::default_file().map_err(|e| e.to_string())?;
            println!(
                "aav_world: one sky for the virtual cars: seed {}, sigma {} m, tau {} s, {:.0} % shared",
                sky.seed,
                sky.sigma,
                sky.tau,
                sky.shared * 100.0
            );
            Some(SkySend::now(sky))
        } else {
            None
        };
        RosWatch::start(&options.domains, sky).map(|w| Box::new(w) as Box<dyn Watch>)
    }
    #[cfg(not(feature = "ros"))]
    {
        Err("the domains need the ros feature: use pixi run world (or --pretend)".to_owned())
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
    let watch = match make_watch(&options) {
        Ok(watch) => watch,
        Err(message) => {
            eprintln!("aav_world: {message}");
            return AppExit::from_code(1);
        }
    };
    let mut ui_state = UiState::default();
    fresh_world(&mut ui_state, options.chunks.as_deref());
    ui_state.no_car = true;
    ui_state.orbit.distance = OVERVIEW;
    ui_state.world.note(format!(
        "watching {} domain(s): {}",
        options.domains.len(),
        describe(&options.domains)
    ));
    let inbox = Inbox::default();
    let world = World {
        want: options.attach.clone(),
        ..World::default()
    };
    let cubes = options.cubes;
    let visible = !options.hidden;

    App::new()
        .insert_resource(ClearColor(Color::BLACK))
        .insert_resource(options)
        .insert_resource(ui_state)
        .insert_resource(Source(Box::new(AttachedFeed(inbox.clone()))))
        .insert_resource(inbox)
        .insert_resource(world)
        .insert_resource(Domains(watch))
        .init_resource::<Lidar>()
        .init_resource::<Run>()
        .init_resource::<Shots>()
        .init_resource::<Bodies>()
        .add_systems(Startup, make_car_look)
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "AAV world sim".to_owned(),
                resolution: (1600, 1000).into(),
                visible,
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .add_plugins(ScenePlugin { cubes })
        .add_systems(Update, (take_cars, place_others).chain().before(SceneSet))
        .add_systems(
            Update,
            (
                spawn_bodies,
                move_bodies,
                draw_cars,
                make_film,
                follow_film,
                finish,
                save_shot,
            )
                .chain()
                .after(SceneSet),
        )
        .add_systems(
            EguiPrimaryContextPass,
            (car_labels, cars_window).after(panels::draw),
        )
        .run()
}

/// `42 (real, SUBNET), 61-80 (virtual, LOCALHOST)`: the domains and their reach.
fn describe(domains: &[u8]) -> String {
    let mut words = Vec::new();
    let mut i = 0;
    while let Some(&from) = domains.get(i) {
        let mut to = from;
        while domains.get(i + 1) == Some(&(to + 1)) {
            to += 1;
            i += 1;
        }
        i += 1;
        let reach = guard::plan(from)
            .map(|p| format!("{}, {}", p.kind.word(), p.discovery.env_value()))
            .unwrap_or_default();
        words.push(if from == to {
            format!("{from} ({reach})")
        } else {
            format!("{from}-{to} ({reach})")
        });
    }
    words.join(", ")
}

/// A new, empty view of the world, with the car's body from `vehicle.yaml` and the map's
/// chunks (`--chunks`).
fn fresh_world(state: &mut UiState, chunks: Option<&std::path::Path>) {
    state.world = panels::WorldNews::default();
    if let Some(path) = chunks {
        match world_view::chunks::open_folder(path) {
            Ok(grid) => {
                state.world.chunks = Some(grid);
                state.world.chunk_folder = Some(path.to_path_buf());
            }
            Err(why) => state.world.note(format!("{}: {why}", path.display())),
        }
    }
    match feed::lidar_mount() {
        Ok(eyes) => state.eyes = eyes,
        Err(why) => state.world.note(format!("the car's eyes: {why}")),
    }
    match feed::body() {
        Ok(body) => state.world.body = Some(body),
        Err(why) => state.world.note(format!("the car's body: {why}")),
    }
}

fn map_pose(p: Pose) -> MapPose {
    MapPose {
        position: Point::new(p.x, p.y),
        yaw: p.yaw,
    }
}

/// The domains' news into the registry; the attached car's into the scene's feed.
fn take_cars(
    mut domains: ResMut<Domains>,
    mut world: ResMut<World>,
    inbox: Res<Inbox>,
    mut lidar: ResMut<Lidar>,
    mut state: ResMut<UiState>,
    options: Res<Options>,
) {
    if let Some(attach) = world.request.take() {
        match domains.0.attach(attach) {
            Ok(()) => {
                world.attached = attach;
                fresh_world(&mut state, options.chunks.as_deref());
                lidar.0.clear();
                let words = attach
                    .and_then(|d| world.cars.car(d))
                    .map_or("nothing".to_owned(), |c| c.label());
                state.world.note(format!("attached to {words}"));
                state.orbit.distance = if attach.is_some() { 20.0 } else { OVERVIEW };
            }
            Err(why) => state.world.note(format!("can't attach: {why}")),
        }
    }
    for (domain, news) in domains.0.drain() {
        match news {
            News::Car(said) => {
                let new = world.cars.car(domain).is_none();
                match world.cars.hear_car(domain, said) {
                    Ok(car) => {
                        let name = car.name.clone();
                        if new {
                            state
                                .world
                                .note(format!("found '{name}' on domain {domain}"));
                        }
                        if world.attached.is_none() && world.want.as_deref() == Some(&name) {
                            world.want = None;
                            world.request = Some(Some(domain));
                        }
                    }
                    Err(why) => {
                        if !world.refused.iter().any(|(d, _)| *d == domain) {
                            state.world.note(format!("domain {domain}: refused: {why}"));
                            world.refused.push((domain, why.to_string()));
                        }
                    }
                }
            }
            News::Parts(parts) => {
                world.cars.hear_parts(domain, parts);
            }
            News::Pose(heard) => {
                world.cars.hear_pose(domain, heard);
            }
            News::Truth(heard, z) => world.others.hear_truth(domain, heard, z),
            News::Lost(name) => world.others.lost(domain, &name),
            News::View(update) if world.attached == Some(domain) => inbox.push(update),
            News::Lidar(points) if world.attached == Some(domain) => lidar.0 = points,
            News::View(_) | News::Lidar(_) => {}
            News::Note(line) => state.world.note(format!("[{domain}] {line}")),
        }
    }
    let now = clock();
    let attached = world
        .attached
        .and_then(|d| world.cars.car(d))
        .and_then(|c| c.track.at(now));
    match attached {
        Some(pose) => {
            // The scene's odom is the map here: every car is drawn on the one campus.
            inbox.push(Update::CarInMap(map_pose(pose)));
            inbox.push(Update::CarInOdom(map_pose(pose)));
            state.no_car = false;
        }
        None => {
            state.no_car = true;
            let at: Vec<Pose> = world.cars.cars().filter_map(|c| c.track.at(now)).collect();
            if !at.is_empty() {
                let n = at.len() as f64;
                let centre = Pose {
                    x: at.iter().map(|p| p.x).sum::<f64>() / n,
                    y: at.iter().map(|p| p.y).sum::<f64>() / n,
                    yaw: 0.0,
                };
                state.world.car_odom = map_pose(centre);
                state.world.car_map = map_pose(centre);
            }
        }
    }
}

/// Every virtual car's body into the others' Ravensim: spawned once, placed at 10 Hz
/// (world-core `others`; never into the real car).
fn place_others(mut domains: ResMut<Domains>, mut world: ResMut<World>) {
    let world = &mut *world;
    let orders = world.others.orders(&world.cars, clock());
    if !orders.is_empty() {
        domains.0.send(&orders);
    }
}

fn colour([r, g, b]: [u8; 3]) -> Color {
    Color::srgb_u8(r, g, b)
}

/// The car scene's meshes, from `vehicle.yaml`.
fn make_car_look(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut state: ResMut<UiState>,
) {
    match feed::car_shape() {
        Ok(shape) => commands.insert_resource(CarLook::new(shape, &mut meshes, &mut materials)),
        Err(why) => state.world.note(format!("the cars' shape: {why}")),
    }
}

/// A new car heard: its car scene, in its colour, with its name (`bsn!`, car_scene.rs).
fn spawn_bodies(
    mut commands: Commands,
    world: Res<World>,
    look: Option<Res<CarLook>>,
    mut bodies: ResMut<Bodies>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Some(look) = look else {
        return;
    };
    for car in world.cars.cars() {
        if bodies.0.contains_key(&car.domain) {
            continue;
        }
        let paint = car_scene::paint(colour(car.colour), &mut materials);
        let scene = car_scene::car(&look, car.domain, &car.name, paint);
        let id = commands.spawn_scene(scene).id();
        bodies.0.insert(car.domain, id);
    }
}

/// Each body to its car's pose now; hidden until it has one.
fn move_bodies(world: Res<World>, mut bodies: Query<(&CarBody, &mut Transform, &mut Visibility)>) {
    let now = clock();
    for (body, mut at, mut seen) in &mut bodies {
        match world.cars.car(body.domain).and_then(|c| c.track.at(now)) {
            Some(p) => {
                *at = Transform::from_xyz(p.x as f32, p.y as f32, 0.0)
                    .with_rotation(Quat::from_rotation_z(p.yaw as f32));
                *seen = Visibility::Inherited;
            }
            None => *seen = Visibility::Hidden,
        }
    }
}

/// Each car's arrow and pole in its colour (its body is its car scene); a red outline
/// for a fake part, a red ring for a clash; the attached car's lidar (key I).
fn draw_cars(world: Res<World>, lidar: Res<Lidar>, state: Res<UiState>, mut gizmos: Gizmos) {
    let now = clock();
    for car in world.cars.cars() {
        let Some(p) = car.track.at(now) else {
            continue;
        };
        let mut shade = colour(car.colour);
        if car.track.is_stale(now) {
            shade = shade.with_alpha(0.35);
        }
        let (x, y, yaw) = (p.x as f32, p.y as f32, p.yaw as f32);
        let turn = Quat::from_rotation_z(yaw);
        let at = Vec3::new(x, y, 0.05);
        let way = Vec3::new(yaw.cos(), yaw.sin(), 0.0);
        gizmos.arrow(at, at + way * 3.0, shade);
        // A pole, so each car is found from far off.
        gizmos.line(at, at + Vec3::Z * 3.0, shade);
        if car.has_fake_part() {
            gizmos.rect(
                Isometry3d::new(Vec3::new(x, y, 0.03), turn),
                Vec2::new(3.6, 2.2),
                Color::srgb(0.95, 0.15, 0.15),
            );
        }
        if car.clash.is_some() {
            gizmos.circle(
                Isometry3d::from_translation(Vec3::new(x, y, 0.05)),
                3.0,
                Color::srgb(0.95, 0.15, 0.15),
            );
        }
    }
    // The raw lidar's dots make rings on the ground: only with key I (Ben, 5 Dec: "No
    // need for lidar rings"); the cubes show what it sees.
    if !state.layers.info {
        return;
    }
    let step = (lidar.0.len() / MAX_POINTS).max(1);
    let dot = Color::srgb(0.85, 0.95, 1.0);
    for p in lidar.0.iter().step_by(step) {
        let at = Vec3::from_array(*p);
        gizmos.line(at, at + Vec3::Z * 0.1, dot);
    }
}

/// Each car's name and domain over it, in its colour, at its car scene's name tag.
fn car_labels(
    mut contexts: EguiContexts,
    world: Res<World>,
    camera: Single<(&Camera, &GlobalTransform), With<CubesCamera>>,
    bodies: Res<Bodies>,
    tags: Query<(&NameTag, &GlobalTransform, &ChildOf)>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let (eyes, at) = *camera;
    let Some(view) = eyes.logical_viewport_rect() else {
        return Ok(());
    };
    let painter = ctx.layer_painter(egui::LayerId::new(
        egui::Order::Foreground,
        egui::Id::new("car labels"),
    ));
    let now = clock();
    for car in world.cars.cars() {
        if car.track.at(now).is_none() {
            continue;
        }
        let body = bodies.0.get(&car.domain);
        let Some((_, top, _)) = tags.iter().find(|(_, _, of)| Some(&of.parent()) == body) else {
            continue;
        };
        let Ok(spot) = eyes.world_to_viewport(at, top.translation()) else {
            continue;
        };
        if !view.contains(spot) {
            continue;
        }
        let [r, g, b] = car.colour;
        painter.text(
            egui::pos2(spot.x, spot.y),
            egui::Align2::CENTER_BOTTOM,
            car.label(),
            egui::FontId::proportional(18.0),
            egui::Color32::from_rgb(r, g, b),
        );
    }
    Ok(())
}

/// The CARS window: every car, and Attach.
fn cars_window(
    mut contexts: EguiContexts,
    mut world: ResMut<World>,
    domains: Res<Domains>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let now = clock();
    let mut press = None;
    egui::Window::new("CARS")
        .default_pos(egui::pos2(24.0, 120.0))
        .resizable(false)
        .show(ctx, |ui| {
            ui.label(egui::RichText::new(domains.0.label()).weak());
            if world.cars.is_empty() {
                ui.label("no car heard yet: a car says who it is on /system/car (car_file:=)");
            }
            for car in world.cars.cars() {
                ui.horizontal(|ui| {
                    let [r, g, b] = car.colour;
                    let (rect, _) =
                        ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::hover());
                    ui.painter()
                        .rect_filled(rect, 2.0, egui::Color32::from_rgb(r, g, b));
                    ui.label(format!("{}  {}", car.label(), car.kind.word()));
                    if car.track.is_stale(now) {
                        ui.label(egui::RichText::new("no pose").color(egui::Color32::GRAY));
                    }
                    if car.has_fake_part() {
                        ui.label(egui::RichText::new("SIM parts").color(egui::Color32::RED));
                    }
                    if let Some(clash) = &car.clash {
                        ui.label(egui::RichText::new(clash).color(egui::Color32::RED));
                    }
                    if world.attached == Some(car.domain) {
                        if ui.button("Detach").clicked() {
                            press = Some(None);
                        }
                    } else if ui.button("Attach").clicked() {
                        press = Some(Some(car.domain));
                    }
                });
            }
        });
    if press.is_some() {
        world.request = press;
    }
    Ok(())
}

/// The film's frames before the panels move onto it.
const PANELS_AFTER: u32 = 10;

/// The off-screen pictures' size, pixels, when no window says (1600 x 1000, as it opens).
const FILM: (u32, u32) = (1600, 1000);

/// A picture to draw into, that a screenshot can read back.
fn film(images: &mut Assets<Image>, size: UVec2) -> Handle<Image> {
    let mut image = Image::new_target_texture(size.x, size.y, TextureFormat::Rgba8UnormSrgb, None);
    image.texture_descriptor.usage |= TextureUsages::COPY_SRC;
    images.add(image)
}

/// What the scene's camera is: where it stands, its viewport, its lens.
type SceneEye = (
    &'static GlobalTransform,
    &'static Camera,
    &'static Projection,
);

/// The off-screen camera stands where the scene's camera stands and sees what it sees: its
/// viewport (the scene's panel) too, in the film's pixels (the window's points).
fn follow_film(
    eyes: Query<SceneEye, (With<CubesCamera>, Without<FilmCamera>)>,
    mut film: Query<(&mut Transform, &mut Camera, &mut Projection), With<FilmCamera>>,
    run: Res<Run>,
) {
    let Ok((from, eye, lens)) = eyes.single() else {
        return;
    };
    for (mut at, mut camera, mut projection) in &mut film {
        *at = from.compute_transform();
        *projection = lens.clone();
        camera.viewport = eye.viewport.clone().map(|mut v| {
            v.physical_position = (v.physical_position.as_vec2() / run.scale).as_uvec2();
            v.physical_size = (v.physical_size.as_vec2() / run.scale)
                .as_uvec2()
                .max(UVec2::ONE);
            v
        });
    }
}

/// `--screenshot`: the off-screen pictures, from a second before the screenshot.
fn make_film(
    mut commands: Commands,
    mut images: ResMut<Assets<Image>>,
    panels: Query<Entity, With<PrimaryEguiContext>>,
    window: Query<&Window, With<PrimaryWindow>>,
    time: Res<Time<Real>>,
    options: Res<Options>,
    mut run: ResMut<Run>,
) {
    let (Some(seconds), Some(_)) = (options.seconds, &options.screenshot) else {
        return;
    };
    let elapsed = time.elapsed_secs();
    // The off-screen camera starts a second before the picture, so its frames are drawn.
    if run.film.is_none() && elapsed > WARM_UP + seconds / 2.0 - 1.0 {
        // The window's size in points: egui lays the panels out the same on the pictures.
        (run.size, run.scale) = window.single().map_or((UVec2::from(FILM), 1.0), |w| {
            (
                UVec2::new(w.width() as u32, w.height() as u32).max(UVec2::ONE),
                w.scale_factor(),
            )
        });
        let film = film(&mut images, run.size);
        commands.spawn((
            FilmCamera,
            Camera3d::default(),
            RenderTarget::Image(ImageRenderTarget::from(film.clone())),
        ));
        run.film = Some((film, 0));
    }
    if let Some((_, frames)) = &mut run.film {
        *frames += 1;
        // egui moves onto a picture of the film's size: the window's points, so the
        // panels lay out as on screen and the labels' places still fit. On the film
        // itself, Bevy 0.20 paired the window's colour with the film's depth (glass.rs).
        if *frames == PANELS_AFTER {
            let glass = self::film(&mut images, run.size);
            for camera in &panels {
                commands
                    .entity(camera)
                    .insert(RenderTarget::Image(ImageRenderTarget::from(glass.clone())));
            }
            run.glass = Some(glass);
        }
    }
}

/// `--screenshot` halfway through `--seconds`, then exit; each car's pose at the start,
/// the screenshot and the end.
fn finish(
    mut commands: Commands,
    time: Res<Time<Real>>,
    options: Res<Options>,
    world: Res<World>,
    mut run: ResMut<Run>,
    mut exit: MessageWriter<AppExit>,
) {
    let Some(seconds) = options.seconds else {
        return;
    };
    let elapsed = time.elapsed_secs();
    if !run.started && elapsed > WARM_UP {
        run.started = true;
        say_poses(&world, "start");
    }
    if !run.shot && elapsed > WARM_UP + seconds / 2.0 {
        run.shot = true;
        say_poses(&world, "picture");
        if let Some((film, _)) = &run.film {
            // From the off-screen pictures: never black, whatever the window's state.
            commands.spawn(Screenshot::image(film.clone())).observe(
                |shot: On<ScreenshotCaptured>, mut shots: ResMut<Shots>| {
                    shots.scene = Some(shot.image.clone());
                },
            );
            if let Some(glass) = &run.glass {
                commands.spawn(Screenshot::image(glass.clone())).observe(
                    |shot: On<ScreenshotCaptured>, mut shots: ResMut<Shots>| {
                        shots.panels = Some(shot.image.clone());
                    },
                );
            }
        }
    }
    if elapsed > WARM_UP + seconds {
        say_poses(&world, "end");
        exit.write(AppExit::Success);
    }
}

/// `--screenshot`: once both pictures are back (or the scene alone, with no panels), join
/// them and save once.
fn save_shot(
    mut commands: Commands,
    options: Res<Options>,
    run: Res<Run>,
    mut shots: ResMut<Shots>,
) {
    if let Some(path) = &options.screenshot {
        let panels_due = run.glass.is_some();
        if shots.scene.is_some() && (shots.panels.is_some() || !panels_due) {
            let mut picture = shots.scene.take().expect("checked above");
            if let (Some(panels), Some(data)) = (shots.panels.take(), picture.data.as_mut()) {
                let joined = panels
                    .data
                    .as_deref()
                    .is_some_and(|glass| world_app::glass::lay_over(data, glass));
                if !joined {
                    warn!("--screenshot: the panels' picture did not fit; the scene alone");
                }
            }
            let saver = commands
                .spawn_empty()
                .observe(save_to_disk(path.clone()))
                .id();
            commands.trigger(ScreenshotCaptured {
                entity: saver,
                image: picture,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn domains_are_watched_ones_only() {
        let parsed =
            |text: &str| Options::parse(["--domains".to_owned(), text.to_owned()].into_iter());
        assert_eq!(parsed("42, 61-63").unwrap().domains, vec![42, 61, 62, 63]);
        assert!(parsed("140").is_err());
    }

    #[test]
    fn hidden_is_asked_for() {
        let parse = |args: &[&str]| Options::parse(args.iter().map(|a| (*a).to_owned()));
        assert!(!parse(&[]).unwrap().hidden);
        assert!(parse(&["--hidden"]).unwrap().hidden);
        assert!(!parse(&[]).unwrap().sky);
        assert!(parse(&["--sky"]).unwrap().sky);
    }

    #[test]
    fn describes_the_reach() {
        assert_eq!(
            describe(&[42, 61, 62, 63]),
            "42 (real, SUBNET), 61-63 (virtual, LOCALHOST)"
        );
    }
}

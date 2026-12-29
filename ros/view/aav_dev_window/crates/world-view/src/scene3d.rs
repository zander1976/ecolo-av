//! The developer window's 3D scene, as a Bevy plug-in ([`ScenePlugin`]): the pool of cubes,
//! NDT's cells, the ground's grid, the car, the plan, the road ahead, the things, the
//! localizers, AMCL's particles, the trajectory line, and the camera that follows the car.
//! The panels ([`crate::panels::draw`]) are added with it. Moved here from the developer
//! window's `main.rs` (the digital twin, step 4), so the world sim (`aav_world`) draws the
//! same scene.
//!
//! The app gives it a [`Source`] (pretend data or ROS) and a [`panels::UiState`].

use std::{f32::consts::PI, time::Instant};

use bevy::{
    asset::RenderAssetUsages,
    camera::{visibility::RenderLayers, CameraOutputMode, Viewport},
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat},
};
use bevy_egui::{EguiGlobalSettings, EguiPrimaryContextPass, PrimaryEguiContext};
use debug_core::{cubes::Band, state::Localizer};
use hud_core::picture::Picture;
use map_core::geom::Point;
use wgpu_types::BlendState;

use crate::{
    feed::{self, Feed, Update},
    panels, pretend,
};

/// The scene and the panels, for an app that already has Bevy's and egui's plug-ins.
pub struct ScenePlugin {
    /// How many cubes the pool holds: the most drawn at once.
    pub cubes: u32,
}

/// The scene's systems in `Update`, in order: the news, then the drawing, then the camera.
/// An app's own systems that read the scene go `.after(SceneSet)`.
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct SceneSet;

/// How many cubes the pool holds.
#[derive(Resource)]
struct PoolSize(u32);

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(PoolSize(self.cubes))
            .init_gizmo_group::<PlanAheadGizmos>()
            .init_gizmo_group::<TraceGizmos>()
            .init_resource::<crate::static3d::StaticDrawn>()
            .add_systems(Startup, (setup, set_line_widths))
            .add_systems(
                Update,
                (
                    take_news,
                    (
                        draw_cubes,
                        draw_wireframes,
                        draw_ahead,
                        aim_camera,
                        crate::static3d::sync_static,
                        crate::static3d::draw_signs,
                    ),
                )
                    .chain()
                    .in_set(SceneSet),
            )
            .add_systems(EguiPrimaryContextPass, panels::draw);
    }
}

/// The most outlines drawn in red. Drawing lines costs more than drawing cubes.
const MAX_OUTLINES: usize = 2_000;
/// The view's width from behind, top to bottom, radians. From the car: `state.driver_fov`.
const ORBIT_FOV: f32 = PI / 4.0;
/// The ground's grid: a line every so many metres, out to this many lines each way.
const GRID_STEP: f32 = 5.0;
const GRID_LINES: i32 = 12;
/// How far from the car NDT's cells are drawn, metres: about the lidar's reach.
const NDT_REACH: f64 = 40.0;
/// How far the car moves before the cells near it are found again, metres.
const NEAR_MOVE: f64 = 5.0;
/// A pool cube is this big already; a map cell scales it up to its own size.
const POOL_CUBE: f32 = pretend::CUBE_SIDE * 0.9;
/// AMCL's particles: the most drawn, and each arrow's length, metres (the debug screen's).
const MAX_PARTICLES_DRAWN: usize = 2_000;
const PARTICLE_LEN: f32 = 0.45;
/// A cell is drawn a little smaller than itself, so its neighbours show as separate blocks.
const CELL_FILL: f32 = 0.92;

/// Where the news comes from: pretend data or ROS. Nothing else knows which.
#[derive(Resource)]
pub struct Source(pub Box<dyn Feed>);

/// One of the pool of cubes, and the band it's drawn as.
#[derive(Component)]
struct PoolCube {
    number: usize,
    look: Look,
}

/// What one cube in the pool is showing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Look {
    Band(Band),
    MapDark,
    MapLit,
    NotOnMap,
}

/// The camera that draws the cubes.
#[derive(Component)]
pub struct CubesCamera;

/// The trajectory line's faint plan: its own gizmo group, for its own line width.
#[derive(Default, Reflect, GizmoConfigGroup)]
struct PlanAheadGizmos;

/// The trajectory line's bold trace and stop bar.
#[derive(Default, Reflect, GizmoConfigGroup)]
struct TraceGizmos;

/// The lines' widths, pixels.
const PLAN_AHEAD_WIDTH: f32 = 3.0;
const TRACE_WIDTH: f32 = 8.0;
/// How high over the road the trajectory line floats, metres, so the road cubes don't hide it.
const AHEAD_LIFT: f32 = 0.12;

/// One material per height band.
#[derive(Resource)]
struct LookMaterials(Vec<(Look, Handle<StandardMaterial>)>);

impl LookMaterials {
    fn of(&self, look: Look) -> Handle<StandardMaterial> {
        self.0
            .iter()
            .find(|(l, _)| *l == look)
            .map(|(_, m)| m.clone())
            .unwrap_or_default()
    }
}

fn rgb([r, g, b]: [u8; 3]) -> Color {
    Color::srgb_u8(r, g, b)
}

/// The car's picture, as a Bevy image.
#[derive(Resource)]
pub struct PictureImage(pub Handle<Image>);

/// What the car's camera sees (`lens`), as a Bevy image.
#[derive(Resource)]
pub struct CameraImage(pub Handle<Image>);

fn band_colour(band: Band) -> Color {
    rgb(match band {
        Band::Ground => panels::BAND_RGB[0],
        Band::Knee => panels::BAND_RGB[1],
        Band::Waist => panels::BAND_RGB[2],
        Band::Head => panels::BAND_RGB[3],
        Band::High => panels::BAND_RGB[4],
        Band::Above => panels::BAND_RGB[5],
    })
}

fn setup(
    mut commands: Commands,
    pool_size: Res<PoolSize>,
    mut global: ResMut<EguiGlobalSettings>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    global.auto_create_primary_context = false;

    let colours = Band::ALL
        .iter()
        .map(|&band| (Look::Band(band), band_colour(band)))
        .chain([
            (Look::MapDark, rgb(panels::NDT_DARK_RGB)),
            (Look::MapLit, rgb(panels::NDT_LIT_RGB)),
            (Look::NotOnMap, rgb(panels::NEW_CUBE_RGB)),
        ]);
    let look_materials = LookMaterials(
        colours
            .map(|(look, colour)| {
                let material = materials.add(StandardMaterial {
                    base_color: colour,
                    unlit: true,
                    ..default()
                });
                (look, material)
            })
            .collect(),
    );

    // One mesh for all, so Bevy can batch them. Hidden until a scan gives them a place.
    let cube = meshes.add(Cuboid::from_length(POOL_CUBE));
    let start = look_materials.of(Look::Band(Band::Knee));
    let pool: Vec<_> = (0..pool_size.0 as usize)
        .map(|number| {
            (
                PoolCube {
                    number,
                    look: Look::Band(Band::Knee),
                },
                Mesh3d(cube.clone()),
                MeshMaterial3d(start.clone()),
                Transform::default(),
                Visibility::Hidden,
            )
        })
        .collect();
    commands.spawn_batch(pool);
    commands.insert_resource(look_materials);

    let picture = blank_image(16, 9);
    commands.insert_resource(PictureImage(images.add(picture)));
    commands.insert_resource(CameraImage(images.add(blank_image(16, 9))));

    // The world stays in ROS's axes: z up, so nothing needs converting.
    commands.spawn((
        CubesCamera,
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            fov: PI / 4.0,
            ..default()
        }),
        Transform::from_xyz(-20.0, 0.0, 15.0).looking_at(Vec3::ZERO, Vec3::Z),
    ));
    // egui's own camera, drawn over the top and adding nothing else.
    commands.spawn((
        PrimaryEguiContext,
        Camera2d,
        RenderLayers::none(),
        Camera {
            order: 1,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));
}

fn blank_image(width: u32, height: u32) -> Image {
    Image::new_fill(
        Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        &[20, 20, 20, 255],
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD | RenderAssetUsages::MAIN_WORLD,
    )
}

/// Puts a picture into its image, made again when the size changes.
fn fill(images: &mut Assets<Image>, handle: &Handle<Image>, picture: Picture) {
    if let Some(mut image) = images.get_mut(handle) {
        if image.width() != picture.width || image.height() != picture.height {
            *image = blank_image(picture.width, picture.height);
        }
        image.data = Some(picture.rgba);
    }
}

/// Everything that arrived, into the window's state. Each picture goes into its image.
fn take_news(
    mut source: ResMut<Source>,
    mut state: ResMut<panels::UiState>,
    scene: Res<PictureImage>,
    camera: Res<CameraImage>,
    mut images: ResMut<Assets<Image>>,
) {
    source.0.frame_drawn();
    let now = Instant::now();
    for update in source.0.drain(now) {
        match update {
            Update::Picture(picture) => {
                state.world.scene.picture(now);
                state.world.picture_size = Some([picture.width, picture.height]);
                fill(&mut images, &scene.0, picture);
            }
            Update::Camera(picture) => {
                let size = [picture.width, picture.height];
                state.world.lens.picture(size, now);
                fill(&mut images, &camera.0, picture);
            }
            other => state.world.apply(other, now),
        }
    }
    // Where the car really is: the simulator's truth (the odometry runs on with the wheels
    // on stands), else the map's pose.
    let car = state
        .world
        .debug
        .0
        .pose_in_map(Localizer::Truth)
        .unwrap_or(state.world.car_map)
        .position;
    state.world.scene.car(now, [car.x, car.y]);
}

/// Gives the pool of cubes the newest scan's places.
fn draw_cubes(
    state: Res<panels::UiState>,
    materials: Res<LookMaterials>,
    mut near: Local<NearCells>,
    mut pool: Query<(
        &mut PoolCube,
        &mut Transform,
        &mut Visibility,
        &mut MeshMaterial3d<StandardMaterial>,
    )>,
) {
    if !state.is_changed() {
        return;
    }
    near.refresh(&state.world);
    let shown = cubes_to_show(&state, &near.cells);
    pool.par_iter_mut()
        .for_each(|(mut cube, mut transform, mut visibility, mut material)| {
            match shown.get(cube.number) {
                Some(&(at, scale, look)) => {
                    transform.translation = at;
                    transform.scale = Vec3::splat(scale);
                    if *visibility != Visibility::Inherited {
                        *visibility = Visibility::Inherited;
                    }
                    if cube.look != look {
                        cube.look = look;
                        material.0 = materials.of(look);
                    }
                }
                None => {
                    if *visibility != Visibility::Hidden {
                        *visibility = Visibility::Hidden;
                    }
                }
            }
        });
}

/// NDT's cells around the car. A campus has too many to search every frame, so they're found
/// again only when the car has moved a little of the distance they reach.
#[derive(Default)]
struct NearCells {
    around: Option<Point>,
    cells: Vec<usize>,
}

impl NearCells {
    fn refresh(&mut self, world: &panels::WorldNews) {
        let Some(map) = &world.ndt else { return };
        let car = world.car_map.position;
        if self.around.is_some_and(|at| at.distance(car).0 < NEAR_MOVE) {
            return;
        }
        self.around = Some(car);
        self.cells = map
            .centres
            .iter()
            .enumerate()
            .filter(|(_, c)| {
                Point::new(f64::from(c[0]), f64::from(c[1])).distance(car).0 < NDT_REACH + NEAR_MOVE
            })
            .map(|(number, _)| number)
            .collect();
    }
}

/// What the cubes view shows, in the order the pool fills. With NDT's map and N on: one set of
/// cells, dark or lit, and only the cubes the map doesn't explain. Otherwise the raw cubes.
fn cubes_to_show(state: &panels::UiState, near: &[usize]) -> Vec<(Vec3, f32, Look)> {
    let world = &state.world;
    let ground = state.layers.ground;
    let road = ground.then_some(world.road.cubes.as_slice());
    // The ground (key G) and the lidar's rings on raised grass are hidden unless asked for.
    let shown_cube = |c: &&debug_core::cubes::Cube| ground || c.band != Band::Ground;
    let raw = |c: &debug_core::cubes::Cube| (Vec3::from_array(c.centre), 1.0, Look::Band(c.band));
    let mut shown: Vec<(Vec3, f32, Look)> = Vec::new();
    match (&world.ndt, state.layers.ndt_cubes) {
        (Some(cells), true) => {
            let scale = cells.size * CELL_FILL / POOL_CUBE;
            let is_lit = |number: usize| world.map_match.lit.get(number).copied().unwrap_or(false);
            let cell = |number: &usize, look| {
                cells
                    .centres
                    .get(*number)
                    .map(|centre| (cell_in_odom(world, centre), scale, look))
            };
            // Lit first: they matter most if the pool runs out.
            shown.extend(
                near.iter()
                    .filter(|&&number| is_lit(number))
                    .filter_map(|number| cell(number, Look::MapLit)),
            );
            shown.extend(
                world
                    .map_match
                    .off_map
                    .iter()
                    .filter_map(|&i| world.cubes.cubes.get(i))
                    .map(|c| (Vec3::from_array(c.centre), 1.0, Look::NotOnMap)),
            );
            // Kerbs, in their own colours; the raised grass's rings only with G.
            shown.extend(
                world
                    .cubes
                    .cubes
                    .iter()
                    .filter(|c| c.centre[2] < panels::WAVES_TOP)
                    .filter(shown_cube)
                    .map(raw),
            );
            shown.extend(
                near.iter()
                    .filter(|&&number| !is_lit(number))
                    .filter_map(|number| cell(number, Look::MapDark)),
            );
        }
        _ => shown.extend(world.cubes.cubes.iter().filter(shown_cube).map(raw)),
    }
    if let Some(road) = road {
        shown.extend(road.iter().map(raw));
    }
    shown
}

/// A map cell's place in odom, where the cubes view lives: the opposite of odom to map.
fn cell_in_odom(world: &panels::WorldNews, centre: &[f32; 3]) -> Vec3 {
    let at = feed::odom_to_map([centre[0], centre[1]], world.car_map, world.car_odom);
    Vec3::new(at.x as f32, at.y as f32, centre[2])
}

/// The overlays: the ground's grid, the car from behind, and outlines of the live cubes.
fn draw_wireframes(state: Res<panels::UiState>, mut gizmos: Gizmos) {
    let world = &state.world;
    let car = world.car_odom;
    // A faint grid on the ground, so moving past nothing still looks like moving.
    let reach = GRID_STEP * GRID_LINES as f32;
    let snap = |v: f64| (v as f32 / GRID_STEP).round() * GRID_STEP;
    let (cx, cy) = (snap(car.position.x), snap(car.position.y));
    let grid = Color::srgb(0.13, 0.15, 0.16);
    for i in -GRID_LINES..=GRID_LINES {
        let d = i as f32 * GRID_STEP;
        gizmos.line(
            Vec3::new(cx + d, cy - reach, 0.0),
            Vec3::new(cx + d, cy + reach, 0.0),
            grid,
        );
        gizmos.line(
            Vec3::new(cx - reach, cy + d, 0.0),
            Vec3::new(cx + reach, cy + d, 0.0),
            grid,
        );
    }
    // From inside the car, its own box would only be in the way.
    if state.camera == panels::Eyes::Orbit && !state.no_car {
        gizmos.cube(
            Transform::from_xyz(car.position.x as f32, car.position.y as f32, 0.7)
                .with_rotation(Quat::from_rotation_z(car.yaw as f32))
                .with_scale(Vec3::new(2.6, 1.2, 1.4)),
            Color::srgb(0.55, 0.75, 1.0),
        );
    }
    // Rings round the car, for reading distance (key I only: Ben, 5 Dec, "No need for
    // lidar rings"); and which way it faces.
    let at = Vec3::new(car.position.x as f32, car.position.y as f32, 0.05);
    if state.camera == panels::Eyes::Orbit && !state.no_car {
        let rings: &[f32] = if state.layers.info {
            &[10.0, 20.0, 40.0]
        } else {
            &[]
        };
        for &radius in rings {
            gizmos.circle(
                Isometry3d::from_translation(at),
                radius,
                Color::srgb(0.25, 0.28, 0.30),
            );
        }
        let heading = Vec3::new(car.yaw.cos() as f32, car.yaw.sin() as f32, 0.0);
        gizmos.arrow(at, at + heading * 3.0, Color::srgb(0.5, 1.0, 0.3));
    }
    if state.layers.plan {
        let line = world.plan.iter().map(|p| {
            let odom = feed::odom_to_map([p.x as f32, p.y as f32], world.car_map, car);
            Vec3::new(odom.x as f32, odom.y as f32, 0.1)
        });
        gizmos.linestrip(line, Color::srgb(1.0, 0.85, 0.2));
    }
    if state.layers.plan && world.road_ahead.line.len() >= 2 {
        // The road ahead, in the scene (odom): green where it allows the top speed, red at
        // a stop; a red bar across its end.
        let top = world.road_ahead.top_speed();
        let lift = |p: Point, z: f32| {
            let odom = feed::odom_to_map([p.x as f32, p.y as f32], world.car_map, car);
            Vec3::new(odom.x as f32, odom.y as f32, z)
        };
        gizmos.linestrip_gradient(world.road_ahead.line.iter().map(|&(p, v)| {
            let share = feed::speed_share(v, top);
            (
                lift(p, 0.15),
                Color::srgb(0.92 - 0.76 * share, 0.16 + 0.66 * share, 0.24),
            )
        }));
        if let Some((end, heading)) = world.road_ahead.end {
            let (sin, cos) = heading.sin_cos();
            let side = |s: f64| {
                lift(
                    Point::new(end.x - 1.5 * s * sin, end.y + 1.5 * s * cos),
                    0.15,
                )
            };
            gizmos.line(side(1.0), side(-1.0), Color::srgb(0.92, 0.16, 0.16));
        }
    }
    if state.layers.things {
        // The things near the car (odom): each an upright box in its kind's colour
        // (hud_core::things); their names are words over the scene (panels::thing_names).
        for thing in world.things_now(std::time::Instant::now()) {
            let c = thing.colour();
            gizmos.cube(
                Transform::from_xyz(thing.x as f32, thing.y as f32, thing.height as f32 / 2.0)
                    .with_scale(Vec3::new(
                        thing.length.max(0.1) as f32,
                        thing.width.max(0.1) as f32,
                        thing.height.max(0.1) as f32,
                    )),
                Color::srgb_u8(c.r, c.g, c.b),
            );
        }
    }
    if state.layers.localizers {
        draw_localizers(world, &mut gizmos);
    }
    if state.layers.particles {
        // AMCL's particles: small orange arrows, as on the debug screen (key A).
        let colour = bevy_colour(panels::localizer_rgb(Localizer::Amcl));
        for p in world.debug.0.particles_in_odom().take(MAX_PARTICLES_DRAWN) {
            let at = Vec3::new(p.position.x as f32, p.position.y as f32, 0.08);
            let way = Vec3::new(p.yaw.cos() as f32, p.yaw.sin() as f32, 0.0);
            gizmos.arrow(at, at + way * PARTICLE_LEN, colour);
        }
    }
    if state.layers.nav2_cubes {
        for cube in world.cubes.cubes.iter().take(MAX_OUTLINES) {
            gizmos.cube(
                Transform::from_translation(Vec3::from_array(cube.centre))
                    .with_scale(Vec3::splat(pretend::CUBE_SIDE)),
                Color::srgb(0.9, 0.15, 0.15),
            );
        }
    }
}

/// An egui colour as Bevy's.
fn bevy_colour(c: bevy_egui::egui::Color32) -> Color {
    Color::srgb_u8(c.r(), c.g(), c.b())
}

/// Where the other localizers put the car (key W): an outline the car's size, an arrow and
/// a pole each, in its colour (EKF global green, truth white, AMCL orange, NDT purple).
/// Their poses are on the map; they come into odom as everything else on the map does, by
/// the car's two newest poses. The car's own box is EKF local's.
fn draw_localizers(world: &panels::WorldNews, gizmos: &mut Gizmos) {
    let turn = world.car_odom.yaw - world.car_map.yaw;
    for who in [
        Localizer::Global,
        Localizer::Truth,
        Localizer::Amcl,
        Localizer::Ndt,
    ] {
        let Some(pose) = world.debug.0.pose_in_map(who) else {
            continue;
        };
        let at = feed::odom_to_map(
            [pose.position.x as f32, pose.position.y as f32],
            world.car_map,
            world.car_odom,
        );
        let yaw = (pose.yaw + turn) as f32;
        let colour = bevy_colour(panels::localizer_rgb(who));
        let centre = Vec3::new(at.x as f32, at.y as f32, 0.02);
        gizmos.rect(
            Isometry3d::new(centre, Quat::from_rotation_z(yaw)),
            Vec2::new(2.6, 1.2),
            colour,
        );
        let way = Vec3::new(yaw.cos(), yaw.sin(), 0.0);
        gizmos.arrow(centre, centre + way * 2.0, colour);
        // A pole, so each one is found from far off.
        gizmos.line(centre, centre + Vec3::Z * 2.2, colour);
    }
}

/// The trajectory line's widths, and drawn over the cubes rather than behind them.
fn set_line_widths(mut store: ResMut<GizmoConfigStore>) {
    let plan = store.config_mut::<PlanAheadGizmos>().0;
    plan.line.width = PLAN_AHEAD_WIDTH;
    plan.depth_bias = -0.5;
    let trace = store.config_mut::<TraceGizmos>().0;
    trace.line.width = TRACE_WIDTH;
    trace.depth_bias = -0.5;
}

/// The trajectory line in the scene: ego's trace (bold, coloured by how well it keeps to the
/// plan), the plan ahead (faint), the stop bar. Sent in base_link: placed with the car in odom.
fn draw_ahead(
    state: Res<panels::UiState>,
    mut plan_gizmos: Gizmos<PlanAheadGizmos>,
    mut trace_gizmos: Gizmos<TraceGizmos>,
) {
    if !state.layers.ahead {
        return;
    }
    let world = &state.world;
    let Some(trajectory) = world.ahead_now(Instant::now()) else {
        return;
    };
    let car = world.car_odom;
    let place = |p: (f64, f64), lift: f32| {
        let at = feed::from_base(car, p);
        Vec3::new(at.x as f32, at.y as f32, lift)
    };
    if trajectory.plan.len() >= 2 {
        plan_gizmos.linestrip(
            trajectory.plan.iter().map(|p| place(*p, AHEAD_LIFT)),
            rgb(panels::AHEAD_PLAN_RGB),
        );
    }
    if trajectory.trace.len() >= 2 {
        trace_gizmos.linestrip(
            trajectory
                .trace
                .iter()
                .map(|p| place(*p, AHEAD_LIFT + 0.02)),
            rgb(panels::trace_rgb(trajectory.summary.as_ref())),
        );
    }
    if let Some(stop) = trajectory.stop {
        let (sin, cos) = stop.yaw.sin_cos();
        let half = panels::STOP_BAR_HALF;
        let end = |side: f64| {
            place(
                (stop.x - side * sin, stop.y + side * cos),
                AHEAD_LIFT + 0.04,
            )
        };
        let colour = rgb(panels::AHEAD_STOP_RGB);
        trace_gizmos.line(end(half), end(-half), colour);
        // Two short posts, so the bar reads as a wall to stop at from behind the car.
        for side in [half, -half] {
            let foot = end(side);
            trace_gizmos.line(foot, foot + Vec3::Z * 0.5, colour);
        }
    }
}

/// The orbit camera's follow of the car: a critically damped spring (Ben, 5 Dec: "The car
/// jumps around a lot and the camera really reflects that"; `camera_core::follow`), the
/// car's speed fed forward from its last two poses. The car is drawn where its pose says.
#[derive(Default)]
struct Smoothed {
    follow: camera_core::follow::Follow,
    last: Option<(map_core::geom::Pose, f64)>,
    speed: f64,
}

/// Puts the camera where the view wants it: the car's own eyes, or behind it (smoothed).
fn aim_camera(
    mut state: ResMut<panels::UiState>,
    camera: Single<(&mut Transform, &mut Projection), With<CubesCamera>>,
    time: Res<Time<Real>>,
    mut smoothed: Local<Option<Smoothed>>,
) {
    let (mut transform, mut projection) = camera.into_inner();
    let car = state.world.car_odom;
    let now = time.elapsed_secs_f64();
    let s = smoothed.get_or_insert_with(|| Smoothed {
        follow: camera_core::follow::Follow::new(),
        ..Smoothed::default()
    });
    // The car's speed along its heading, from the pose's own moves.
    match s.last {
        Some((was, at)) if was != car && now > at => {
            let d = car.position.distance(was.position).0;
            s.speed = 0.7 * s.speed + 0.3 * (d / (now - at)).min(40.0);
            s.last = Some((car, now));
        }
        None => s.last = Some((car, now)),
        _ => {}
    }
    let eased = s.follow.step(
        camera_core::follow::Target {
            x: car.position.x,
            y: car.position.y,
            yaw: car.yaw,
            speed: s.speed,
        },
        time.delta_secs_f64(),
    );
    let mut follow_pose = car;
    follow_pose.position = map_core::geom::Point::new(eased.x, eased.y);
    follow_pose.yaw = eased.yaw;
    state.orbit.update(Some(follow_pose));
    let (from, target, fov) = match state.camera {
        panels::Eyes::Driver => {
            let (from, target) = feed::driver_eye(car, state.eyes, state.look);
            (from, target, state.driver_fov)
        }
        panels::Eyes::Orbit => (state.orbit.position(), state.orbit.target, ORBIT_FOV),
    };
    *transform = Transform::from_translation(Vec3::from_array(from))
        .looking_at(Vec3::from_array(target), Vec3::Z);
    if let Projection::Perspective(perspective) = projection.as_mut() {
        perspective.fov = fov;
    }
}

/// Fits the 3D view into its panel. Called by the panels, which know where it is.
pub fn set_viewport(camera: &mut Camera, position: UVec2, size: UVec2) {
    camera.viewport = Some(Viewport {
        physical_position: position,
        physical_size: size.max(UVec2::ONE),
        ..default()
    });
}

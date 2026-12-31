//! The views in a browser (the digital twin, step 8; section 10 of
//! `docs/designs/2026-12-03_digital-twin.md`): one Bevy app, built for wasm32 twice, WebGPU
//! (Bevy's Atmosphere) and WebGL2 (the skybox), served by `aav_web --views` as `/views/` and
//! shown in the web page's Views tab. The page's loader picks the build
//! (`docs/designs/2026-12-05_screens-in-the-browser.md`, section 1); [`overlay`] tells it
//! when this one draws, or fails.
//!
//! One canvas, `#views`, with three cameras on three viewports (the spike, 3 Dec: a second
//! Bevy window on a second canvas panics in wgpu's WebGL2 backend, in Safari and Chrome):
//!
//! ```text
//! ┌──────────────────────────┬──────────────┐
//! │ the world: the campus     │ the cubes:   │
//! │ as it looks, the cars,    │ the same eye │
//! │ the plan; the camera      ├──────────────┤
//! │ rides with a car or flies │ the map      │
//! └──────────────────────────┴──────────────┘
//! ```
//!
//! Ben, 5 Dec: "we should see the real scene in the center and then the same camera angle
//! at the top but show blue cubes for ndt and orange wireframe cubes for dynamic objects".
//! The world view draws no cubes, no lidar and no debugging words (key I, or `#debug`,
//! shows the words and the lidar's points); the CUBES view (`cubes`) has the world
//! camera's place, way and lens every frame (key L: from above the car, as the old LIDAR
//! view). The camera rides with a car, smoothed (`camera`, `camera_core::follow`), or
//! flies free; the time of day is the panel's too.
//!
//! | Reads | From |
//! |---|---|
//! | the pose, the plan, the things, the car's parts | `GET /ws/car/<id>` for the page's `?car=<id>` (a WebSocket, `ws_feed`); the parent page's `postMessage` switches the car |
//! | attached (the ATTACH panel, or `#attach`): the voxels, the voxel map (CUBES; the panel's SHOW VOXEL MAP), the lidar (points, coloured by height), the cameras ticked (`#cameras=front_left,front_right`; pictures in the world view's corner), the info pages' rows (counted; step 5 draws them) | the same socket, after `attach` (the screens in the browser, step 4) |
//! | the chunks' grid and map, the lanes, the campus world (`campus.sdf`, its meshes and pictures) | `GET /views/assets/...` (`assets`) |
//!
//! It sends only `attach`, `detach` and `cameras` (what `aav_web` subscribes to): the views
//! only watch. What to draw is `world_view::view::ViewModel`'s
//! (no Bevy, tested there); this file only draws it. The campus world is drawn with
//! Ravensim's own look (`scene`, `world-look`).
//!
//! The page's address may end in `#key=value&...`: `sun=2026-06-21T12:00` (the sun then,
//! not now), `orbit=30` (the demo orbit held still at 30 degrees: for frame diffs),
//! `height=2` (the demo orbit that high, not 45 m), `at=X,Y,DEG` (a still camera there,
//! 1.6 m up, looking DEG from east), `season=christmas|none|auto`, `bumps`
//! (fetch the normal maps too), `grass=off`; the MAP view's `map=2.5d`, `map-up=car` and
//! `car=X,Y,DEG` (a pretend car while none is heard; `map`), `map-theme=campus_dark`; `fly=X0,Y0,X1,Y1[,SPEED[,HEIGHT]]`
//! (no car heard: the camera flies that line, 30 m/s and 40 m up by default, looking along it,
//! after `fly-wait=S` seconds; the chunks stream round it: the screens in the browser, step 3).
//!
//! The map's files come from `aav_web --maps` when `/api/maps` answers (streamed round the
//! camera, nearest first: `world_view::stream`), else from `/views/assets/` whole.

mod assets;
mod camera;
mod campus;
mod car_lights;
mod cubes;
mod hints;
mod lamps;
mod map;
mod overlay;
mod scene;
mod share;
mod things;
mod trajectory;
mod ws_feed;

use bevy::{
    asset::RenderAssetUsages,
    camera::{visibility::RenderLayers, ScalingMode, Viewport},
    image::ImageSampler,
    mesh::PrimitiveTopology,
    prelude::*,
    render::{
        render_resource::{Extent3d, TextureDimension, TextureFormat},
        view::Tonemapping,
    },
    window::PrimaryWindow,
};
use world_view::{
    campus_map::{self, CampusMap},
    lanes::LaneLook,
    panel::Panel,
    view::{ChunkGrid, Link, Source, ViewFeed, ViewModel},
};

/// The world camera's layers: the campus model only it draws.
const MODEL: usize = 0;
/// The map's own layer: the chunks' saved map.
const MAP: usize = 1;
/// What every view draws: the plan, the cars.
const SHARED: usize = 2;
/// The cubes view's own: the map's cells, the dynamic cubes, the things, the lanes.
const CUBES: usize = 3;
/// The lidar's raw points: only with key I (Ben: "No need for lidar rings").
const LIDAR: usize = 4;
/// The campus map's own (`campus`): the map camera sees it, or [`MAP`] and [`SHARED`].
const CAMPUS: usize = 5;
/// The world view's share of the canvas's width.
const WORLD_SHARE: f32 = 0.62;
/// The map view's height, metres.
const MAP_SPAN: f32 = 300.0;
/// The cubes view's height over the car from above (key L), metres.
const LIDAR_HEIGHT: f32 = 45.0;
/// The scene's turn into Bevy's axes. The scene is in ROS's (z up); Bevy's Atmosphere
/// needs y up, so everything turns a quarter about x (`sim_cameras`' `ros_to_bevy`). The
/// skybox turns the same way.
const TURN: Quat = Quat::from_xyzw(
    -std::f32::consts::FRAC_1_SQRT_2,
    0.0,
    0.0,
    std::f32::consts::FRAC_1_SQRT_2,
);

/// A transform in ROS's axes, turned into the scene's ([`TURN`]).
fn turned(t: Transform) -> Transform {
    Transform::from_rotation(TURN) * t
}

#[derive(Component)]
enum View {
    World,
    Cubes,
    Map,
}

/// The feed: not `Send` in the browser, so a non-send resource.
struct Feed(Box<dyn ViewFeed>);

/// Which window this instance draws (`?panel=`; the screens in the browser, step 5):
/// `all` is the three on one canvas, as before.
#[derive(Resource, Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThisPanel(pub Panel);

/// The page's `?panel=` (on a laptop, `AAV_PANEL`).
fn page_panel() -> Panel {
    #[cfg(target_arch = "wasm32")]
    {
        web_sys::window()
            .and_then(|w| w.location().search().ok())
            .map_or(Panel::All, |q| Panel::from_query(&q))
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::env::var("AAV_PANEL")
            .ok()
            .and_then(|p| Panel::named(&p))
            .unwrap_or_default()
    }
}

/// The world's eye shared with the other instances (`share`): not `Send` in the browser.
struct Shared(share::Share);

/// What to draw.
#[derive(Resource, Default)]
struct Model(ViewModel);

/// The changes drawn so far, to rebuild a part only when it changed.
#[derive(Resource, Default)]
struct Drawn {
    lidar: u64,
    cameras: u64,
    chunks: u64,
    lanes: u64,
    /// The lane lines' entity: replaced on each change.
    lane_lines: Option<Entity>,
    /// Each coarse chunk's square on the map.
    squares: std::collections::BTreeMap<(i32, i32), Entity>,
    /// The map's start (a new `rev` starts it again).
    generation: u64,
}

/// The cars' wire boxes and arrows: the CUBES view and the map only. The world view
/// draws each car solid ([`sync_bodies`]), so its picture stays clean (Ben, 5 Dec).
#[derive(Default, Reflect, GizmoConfigGroup)]
struct CarGizmos;

/// Each car's solid body in the world view, by name (`""`: the car followed).
#[derive(Resource, Default)]
struct Bodies {
    by_name: std::collections::BTreeMap<String, Entity>,
    mesh: Option<(Handle<Mesh>, Handle<Mesh>)>,
    /// Their head and tail lamps (`car_lights`), made once.
    lamps: Option<car_lights::CarLamps>,
}

/// The cameras the ATTACH panel offers (a car's three: `docs/interfaces.yaml`).
const CAMERAS: [&str; 3] = ["front_left", "front_right", "rear"];

/// The attach switches, shared with the feed (not `Send` in the browser).
struct AttachSwitch(ws_feed::Attach);

/// The lidar's points: one mesh of points, rebuilt when a `lidar` frame comes.
#[derive(Component)]
struct LidarPoints;

/// The page's address: the WebSockets' base (`ws://HOST`), its origin, the files' base,
/// and the car its `?car=<id>` names (the screens in the browser, step 2).
fn addresses() -> (String, String, String, Option<String>) {
    #[cfg(target_arch = "wasm32")]
    {
        let location = web_sys::window().map(|w| w.location());
        let host = location
            .as_ref()
            .and_then(|l| l.host().ok())
            .unwrap_or_else(|| "127.0.0.1:8780".to_owned());
        let secure = location
            .and_then(|l| l.protocol().ok())
            .is_some_and(|p| p == "https:");
        let (ws, http) = if secure {
            ("wss", "https")
        } else {
            ("ws", "http")
        };
        let car = web_sys::window()
            .and_then(|w| w.location().search().ok())
            .and_then(|q| {
                q.trim_start_matches('?')
                    .split('&')
                    .find_map(|pair| pair.strip_prefix("car=").map(str::to_owned))
            })
            .map(|id| id.replace("%40", "@"))
            .and_then(|id| ws_feed::car_id(&id));
        (
            format!("{ws}://{host}"),
            format!("{http}://{host}"),
            "assets/".to_owned(),
            car,
        )
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        // On a laptop, for a try beside aav_web: AAV_WEB names it (host:port).
        let host = std::env::var("AAV_WEB").unwrap_or_else(|_| "127.0.0.1:8780".to_owned());
        // AAV_CAR: a car's id, as the page's ?car=; else this computer's ROS_DOMAIN_ID.
        let car = std::env::var("AAV_CAR")
            .or_else(|_| std::env::var("ROS_DOMAIN_ID"))
            .ok()
            .and_then(|id| ws_feed::car_id(&id));
        (
            format!("ws://{host}"),
            format!("http://{host}"),
            format!("http://{host}/views/assets/"),
            car,
        )
    }
}

fn main() {
    let (ws, origin, files, car) = addresses();
    // Attach from the address (`#attach`, `#cameras=front_left,front_right`): the checks,
    // or a link that opens attached.
    let attach = overlay::page_value("attach").is_some();
    let cameras: Vec<String> = overlay::page_value("cameras")
        .unwrap_or_default()
        .split(',')
        .filter(|c| views_wire::camera_name_ok(c))
        .map(str::to_owned)
        .collect();
    let feed = ws_feed::WsFeed::new(ws, origin, files, car, attach, cameras);
    let switch = AttachSwitch(feed.attach());
    let panel = page_panel();
    // The debug view and the map follow the world's eye; the world says where it is.
    let shared = Shared(share::Share::open(!panel.draws_world()));
    let mut app = App::new();
    app.insert_resource(ClearColor(Color::srgb(0.04, 0.04, 0.05)))
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "AAV views".to_owned(),
                canvas: Some("#views".to_owned()),
                fit_canvas_to_parent: true,
                ..default()
            }),
            ..default()
        }))
        .insert_non_send(Feed(Box::new(feed)))
        .insert_non_send(switch)
        .insert_non_send(shared)
        .insert_resource(ThisPanel(panel))
        .insert_resource(Model({
            let mut model = ViewModel::default();
            model.bumps = overlay::page_value("bumps").is_some();
            // The cars aav_web lists: the world's camera may ride with any of them.
            model.list_cars = panel.draws_world();
            // Only this window's files (the screens in the browser, step 5).
            model.panel = panel;
            // Ask aav_web for its maps first (--maps): answered, the chunks stream.
            model.source = Source::Asking;
            // The MAP view as the dash's bright campus map (TODO 330), when aav_web has its
            // street map; `#map-theme=campus_dark` at night, never by itself.
            let theme = overlay::page_value("map-theme");
            model.campus_map = CampusMap::asking(campus_map::colours(theme.as_deref()));
            model
        }))
        .init_resource::<Drawn>()
        .init_resource::<Bodies>()
        .init_resource::<things::Drawn>()
        .init_gizmo_group::<CarGizmos>()
        .init_gizmo_group::<trajectory::BoldGizmos>()
        .init_gizmo_group::<trajectory::FaintGizmos>()
        .init_gizmo_group::<hints::HintGizmos>()
        .init_resource::<camera::CameraChoice>()
        .add_plugins(overlay::OverlayPlugin)
        .add_systems(Startup, (setup, trajectory::setup, hints::setup))
        .add_systems(
            Update,
            (
                pump,
                (
                    layout,
                    camera::fly,
                    follow,
                    info_layers,
                    draw_lines,
                    trajectory::draw,
                    hints::draw,
                    sync_bodies,
                    sync_things,
                    sync_lidar,
                    show_cameras,
                    sync_chunks,
                    sync_lanes,
                    status,
                ),
            )
                .chain(),
        );
    // Each window only what it draws: the world's campus, the debug view's cubes (and
    // ATTACH), the map's own look.
    if panel.draws_world() {
        app.add_plugins(scene::ScenePlugin)
            .add_systems(Update, car_lights::sync_car_lights.after(sync_bodies))
            .add_systems(
                bevy_egui::EguiPrimaryContextPass,
                (camera::panel, trajectory::panel, hints::words),
            );
    }
    if panel.draws_debug() {
        app.add_plugins(cubes::CubesPlugin)
            .add_systems(bevy_egui::EguiPrimaryContextPass, attach_panel);
    }
    if panel.draws_map() {
        app.add_plugins((map::MapPlugin, campus::CampusPlugin));
    }
    // A window held to fewer frames (the map: 30), or `#fps=N` for any: the page's
    // instances share its one main thread.
    let cap = overlay::page_value("fps")
        .and_then(|f| f.parse::<f64>().ok())
        .filter(|f| (1.0..=240.0).contains(f))
        .or(panel.frame_cap());
    if let Some(fps) = cap {
        let wait = std::time::Duration::from_secs_f64(1.0 / fps);
        app.insert_resource(bevy::winit::WinitSettings {
            focused_mode: bevy::winit::UpdateMode::reactive_low_power(wait),
            unfocused_mode: bevy::winit::UpdateMode::reactive_low_power(wait),
        });
    }
    if !panel.draws_world() {
        // The campus's own count (scene.rs) is the world's: these say their map's.
        app.add_systems(Update, report_map);
    }
    app.run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut gizmos: ResMut<GizmoConfigStore>,
    panel: Res<ThisPanel>,
) {
    let panel = panel.0;
    let (config, _) = gizmos.config_mut::<DefaultGizmoConfigGroup>();
    config.render_layers = RenderLayers::layer(SHARED);
    config.line.width = 2.0;
    let (cars, _) = gizmos.config_mut::<CarGizmos>();
    cars.render_layers = RenderLayers::from_layers(&[CUBES, MAP]);
    cars.line.width = 2.0;
    let camera = |order: isize, layers: &[usize]| {
        let layers: &[usize] = layers;
        (
            Camera3d::default(),
            Camera { order, ..default() },
            // No tonemapping tables in the bundle: plain colours.
            Tonemapping::None,
            RenderLayers::from_layers(layers),
        )
    };
    // The world view's sky comes once the GPU is known (overlay::choose_sky).
    if panel.draws_world() {
        commands.spawn((
            camera(0, &[MODEL, SHARED]),
            View::World,
            overlay::WorldCamera,
            Transform::default(),
        ));
    }
    let keep = |mut c: (Camera3d, Camera, Tonemapping, RenderLayers)| {
        c.1.clear_color = ClearColorConfig::Custom(Color::srgb(0.04, 0.04, 0.05));
        c
    };
    let lidar = panel.draws_debug().then(|| {
        commands
            .spawn((
                keep(camera(1, &[CUBES, SHARED])),
                View::Cubes,
                Transform::default(),
            ))
            .id()
    });
    let map = panel.draws_map().then(|| {
        commands
            .spawn((
                keep(camera(2, &[MAP, SHARED])),
                View::Map,
                Projection::Orthographic(OrthographicProjection {
                    scaling_mode: ScalingMode::FixedVertical {
                        viewport_height: MAP_SPAN,
                    },
                    ..OrthographicProjection::default_3d()
                }),
                Transform::default(),
            ))
            .id()
    });
    // Grass blades only in the world view.
    #[cfg(feature = "webgpu")]
    for e in lidar.into_iter().chain(map) {
        commands.entity(e).insert(bevy_grass::prelude::NoGrass);
    }
    #[cfg(not(feature = "webgpu"))]
    let _ = (lidar, map);
    // The sun, the ambient and the sky: the scene's, once the GPU is known (scene.rs).
    let unlit = |c: Color| StandardMaterial {
        base_color: c,
        unlit: true,
        ..default()
    };
    // The lidar's points, only with key I (both 3D views); filled by sync_lidar.
    commands.spawn((
        LidarPoints,
        Mesh3d(meshes.add(points_mesh(&[]))),
        MeshMaterial3d(materials.add(unlit(Color::WHITE))),
        Transform::from_rotation(TURN),
        RenderLayers::layer(LIDAR),
    ));
}

/// A mesh of points (map, ROS's axes), each coloured by its height: blue on the ground to
/// yellow at 3 m.
fn points_mesh(points: &[[f32; 3]]) -> Mesh {
    let colours: Vec<[f32; 4]> = points
        .iter()
        .map(|p| {
            let t = (p[2] / 3.0).clamp(0.0, 1.0);
            [0.2 + 0.8 * t, 0.6 + 0.3 * t, 1.0 - 0.8 * t, 1.0]
        })
        .collect();
    Mesh::new(PrimitiveTopology::PointList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, points.to_vec())
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
}

/// The lidar's points, rebuilt when a frame came (or the car was detached).
fn sync_lidar(
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    points: Query<&Mesh3d, With<LidarPoints>>,
) {
    if drawn.lidar == model.0.changes.lidar {
        return;
    }
    drawn.lidar = model.0.changes.lidar;
    for mesh in &points {
        if let Some(mut m) = meshes.get_mut(&mesh.0) {
            *m = points_mesh(&model.0.attached.lidar);
        }
    }
}

/// What the ATTACH panel keeps between frames.
#[derive(Default)]
struct PanelMemory {
    /// Attached last frame.
    was_attached: bool,
    /// The car it last attached by itself (the debug view).
    attached_for: Option<String>,
    /// What it last told the page (`aavAttachPanel`).
    said: String,
}

/// The ATTACH panel: attach or detach this car, and which cameras. However it was let go
/// (the button, or the page's `{"attach": false}`), the lidar and the pictures go with it,
/// and an unticked camera's picture.
fn attach_panel(
    mut contexts: bevy_egui::EguiContexts,
    switch: NonSend<AttachSwitch>,
    mut model: ResMut<Model>,
    alone: Res<ThisPanel>,
    mut show_map: ResMut<cubes::ShowVoxelMap>,
    mut memory: Local<PanelMemory>,
) -> Result {
    let PanelMemory {
        was_attached,
        attached_for,
        said,
    } = &mut *memory;
    let ctx = contexts.ctx_mut()?;
    let mut wanted = switch.0.borrow_mut();
    // The debug view attaches by itself, once a car, to a virtual one: DETACH stays.
    if let Some(car) = &model.0.selected {
        if attached_for.as_deref() != Some(car.id.as_str()) {
            *attached_for = Some(car.id.clone());
            if alone.0.attaches_by_itself(&car.kind) {
                wanted.attach = true;
            }
        }
    }
    if std::mem::replace(was_attached, wanted.attach) && !wanted.attach {
        model.0.detached();
    }
    let shown = bevy_egui::egui::Window::new("attach")
        // Above the night notice (index.html's #night, 32 px up, two lines); a window
        // alone (the debug view) has no notice: lower, and folded at first.
        .anchor(
            bevy_egui::egui::Align2::LEFT_BOTTOM,
            [8.0, if alone.0 == Panel::All { -104.0 } else { -32.0 }],
        )
        .default_open(alone.0.attach_panel_open() || wanted.attach)
        .resizable(false)
        .show(ctx, |ui| {
            if !wanted.attach && alone.0 == Panel::Debug {
                ui.label("ATTACH for the lidar and the voxel map (a real car: its WiFi)");
            }
            let word = if wanted.attach { "DETACH" } else { "ATTACH" };
            if ui
                .button(word)
                .on_hover_text("the lidar, the cameras ticked and the info pages: more WiFi")
                .clicked()
            {
                wanted.attach = !wanted.attach;
            }
            for camera in CAMERAS {
                let mut on = wanted.cameras.iter().any(|c| c == camera);
                if ui.checkbox(&mut on, camera).changed() {
                    wanted.cameras.retain(|c| c != camera);
                    if on {
                        wanted.cameras.push(camera.to_owned());
                    } else if model.0.attached.cameras.remove(camera).is_some() {
                        model.0.changes.cameras += 1;
                    }
                }
            }
            ui.checkbox(&mut show_map.0, "SHOW VOXEL MAP (V)")
                .on_hover_text(
                    "the voxel map's cubes, each its size (0.25 to 2 m), blue, lighter the higher; off by default; key V; #voxels",
                );
            let a = &model.0.attached;
            if wanted.attach {
                let ground = model.0.voxel_map.iter().filter(|v| v.ground).count();
                ui.label(format!(
                    "lidar {} points · voxel map {} cubes ({} road) · {} pages' rows",
                    a.lidar.len(),
                    model.0.voxel_map.len(),
                    ground,
                    a.update_count()
                ));
            }
        });
    // For the checks (and Safari's: the clicks reach the panel, 17 Dec): whether it is
    // open, and what it asks.
    let open = shown.is_some_and(|r| r.inner.is_some());
    let cameras: Vec<String> = wanted.cameras.iter().map(|c| format!("\"{c}\"")).collect();
    let now = format!(
        "{{\"open\":{open},\"attach\":{},\"voxel_map\":{},\"cameras\":[{}]}}",
        wanted.attach,
        show_map.0,
        cameras.join(",")
    );
    if *said != now {
        set_page("aavAttachPanel", &now);
        *said = now;
    }
    Ok(())
}

/// Each camera's newest picture, in the world view's corner (the browser decodes the JPEG).
#[cfg(target_arch = "wasm32")]
fn show_cameras(model: Res<Model>, mut drawn: ResMut<Drawn>) {
    if drawn.cameras == model.0.changes.cameras {
        return;
    }
    drawn.cameras = model.0.changes.cameras;
    let Some(document) = web_sys::window().and_then(|w| w.document()) else {
        return;
    };
    let Some(box_) = document.get_element_by_id("cams") else {
        return;
    };
    let pictures = &model.0.attached.cameras;
    // Pictures no longer sent (detached, or unticked) go.
    let children = box_.children();
    for i in (0..children.length()).rev() {
        if let Some(img) = children.item(i) {
            let name = img.get_attribute("data-camera").unwrap_or_default();
            if !pictures.contains_key(&name) {
                if let Some(old) = img.get_attribute("src") {
                    let _ = web_sys::Url::revoke_object_url(&old);
                }
                img.remove();
            }
        }
    }
    for (name, picture) in pictures {
        let img = match document.query_selector(&format!("#cams img[data-camera='{name}']")) {
            Ok(Some(img)) => img,
            _ => {
                let Ok(img) = document.create_element("img") else {
                    continue;
                };
                let _ = img.set_attribute("data-camera", name);
                let _ = img.set_attribute("title", name);
                let _ = box_.append_child(&img);
                img
            }
        };
        if img.get_attribute("data-count").as_deref() == Some(&picture.count.to_string()) {
            continue;
        }
        let bytes = js_sys::Uint8Array::from(picture.jpeg.as_slice());
        let parts = js_sys::Array::of1(&bytes);
        let options = web_sys::BlobPropertyBag::new();
        options.set_type("image/jpeg");
        let Ok(blob) = web_sys::Blob::new_with_u8_array_sequence_and_options(&parts, &options)
        else {
            continue;
        };
        let Ok(url) = web_sys::Url::create_object_url_with_blob(&blob) else {
            continue;
        };
        if let Some(old) = img.get_attribute("src") {
            let _ = web_sys::Url::revoke_object_url(&old);
        }
        let _ = img.set_attribute("src", &url);
        let _ = img.set_attribute("data-count", &picture.count.to_string());
    }
}

/// On a laptop the pictures are only counted (the status line).
#[cfg(not(target_arch = "wasm32"))]
fn show_cameras(model: Res<Model>, mut drawn: ResMut<Drawn>) {
    drawn.cameras = model.0.changes.cameras;
}

/// The feed's news into the model, and the files it now wants asked for.
fn pump(mut feed: NonSendMut<Feed>, mut model: ResMut<Model>, time: Res<Time<Real>>) {
    model.0.pump(feed.0.as_mut(), time.elapsed_secs_f64());
}

/// The three viewports, from the canvas's size; one window alone (`?panel=`) has all of it.
fn layout(
    window: Single<&Window, With<PrimaryWindow>>,
    panel: Res<ThisPanel>,
    mut cameras: Query<(&mut Camera, &View)>,
) {
    let (w, h) = (window.physical_width(), window.physical_height());
    if w < 4 || h < 4 {
        return;
    }
    if panel.0 != Panel::All {
        for (mut camera, _) in &mut cameras {
            let whole = Viewport {
                physical_position: UVec2::ZERO,
                physical_size: UVec2::new(w, h),
                ..default()
            };
            let same = camera.viewport.as_ref().is_some_and(|v| {
                v.physical_position == whole.physical_position
                    && v.physical_size == whole.physical_size
            });
            if !same {
                camera.viewport = Some(whole);
            }
        }
        return;
    }
    let left = (w as f32 * WORLD_SHARE) as u32;
    let (right, half) = (w - left, h / 2);
    for (mut camera, view) in &mut cameras {
        let (at, size) = match view {
            View::World => (UVec2::ZERO, UVec2::new(left, h)),
            View::Cubes => (UVec2::new(left, 0), UVec2::new(right, half)),
            View::Map => (UVec2::new(left, half), UVec2::new(right, h - half)),
        };
        camera.viewport = Some(Viewport {
            physical_position: at,
            physical_size: size.max(UVec2::ONE),
            ..default()
        });
    }
}

/// The page's camera settings, read once: the orbit's angle held, its height, a still
/// camera's place (`#orbit=`, `#height=`, `#at=`).
type Held = (Option<f32>, f32, Option<[f32; 3]>);

/// `#fly=X0,Y0,X1,Y1[,SPEED[,HEIGHT]]` and `#fly-wait=S`: a flight along a line.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Flight {
    from: Vec2,
    to: Vec2,
    speed: f32,
    height: f32,
    wait: f32,
}

impl Flight {
    /// From the page's address, if it asks for one.
    fn from_page() -> Option<Self> {
        let n: Vec<f32> = overlay::page_value("fly")?
            .split(',')
            .filter_map(|p| p.parse().ok())
            .collect();
        (n.len() >= 4).then(|| Self {
            from: Vec2::new(n[0], n[1]),
            to: Vec2::new(n[2], n[3]),
            speed: n.get(4).copied().unwrap_or(30.0),
            height: n.get(5).copied().unwrap_or(40.0),
            wait: overlay::page_value("fly-wait")
                .and_then(|w| w.parse().ok())
                .unwrap_or(0.0),
        })
    }

    /// Where it is `t` seconds after the page started, and its way.
    fn at(&self, t: f32) -> (Vec2, Vec2) {
        let line = self.to - self.from;
        let way = line.normalize_or(Vec2::X);
        let gone = ((t - self.wait).max(0.0) * self.speed).min(line.length());
        (self.from + way * gone, way)
    }
}

/// Key I: the lidar's raw points in both 3D views, or in neither.
fn info_layers(info: Res<overlay::Info>, mut cameras: Query<(&View, &mut RenderLayers)>) {
    if !info.is_changed() {
        return;
    }
    for (view, mut layers) in &mut cameras {
        let base: &[usize] = match view {
            View::World => &[MODEL, SHARED],
            View::Cubes => &[CUBES, SHARED],
            View::Map => continue,
        };
        let mut wanted = RenderLayers::from_layers(base);
        if info.0 {
            wanted = wanted.with(LIDAR);
        }
        *layers = wanted;
    }
}

/// Where the world camera's eye is and what it looks at (ROS's axes, the map frame).
#[derive(Clone, Copy, Debug)]
struct Eye {
    from: Vec3,
    to: Vec3,
}

/// Each camera: the world's riding with the car (smoothed) or flying, the demo's orbit or
/// flight while no car is heard; the cubes view with the world's very eye (or from above
/// the car, key L); the map north up under it.
#[expect(
    clippy::too_many_arguments,
    reason = "a Bevy system: Bevy hands it each resource and query it asks for"
)]
fn follow(
    mut model: ResMut<Model>,
    time: Res<Time<Real>>,
    mut choice: ResMut<camera::CameraChoice>,
    mut cameras: Query<(&mut Transform, &View, &mut Projection)>,
    mut held: Local<Option<Held>>,
    mut flight: Local<Option<Option<Flight>>>,
    mut map_now: Option<ResMut<map::MapNow>>,
    mut followed: Local<Option<String>>,
    shared: NonSend<Shared>,
    panel: Res<ThisPanel>,
) {
    let now = time.elapsed_secs_f64();
    let dt = time.delta_secs_f64();
    let flight = *flight.get_or_insert_with(Flight::from_page);
    // The streamed chunks come round the car's chunks and where the world camera looks.
    let car = model.0.car_now(now);
    model.0.focus.car = car.map(|c| [c.x, c.y]);
    model.0.focus.route = model.0.plan.clone();
    // `#orbit=DEG`: the demo orbit held still there (a still camera shows a flicker).
    // `#height=M`: the demo orbit this high (45 m by default; 2 m to see the grass).
    // `#at=X,Y,DEG`: no orbit, a still camera there (the map's metres), looking DEG from
    // east, `height` up (1.6 m here by default): close to a road.
    let (held, height, still) = *held.get_or_insert_with(|| {
        let number = |key| overlay::page_value(key).and_then(|d| d.parse::<f32>().ok());
        let still = overlay::page_value("at").and_then(|v| {
            let n: Vec<f32> = v.split(',').filter_map(|p| p.parse().ok()).collect();
            (n.len() == 3).then(|| [n[0], n[1], n[2].to_radians()])
        });
        let default_height = if still.is_some() { 1.6 } else { 45.0 };
        (
            number("orbit").map(f32::to_radians),
            number("height").unwrap_or(default_height),
            still,
        )
    });
    // Another car: the camera snaps to it (a teleport), then follows it smoothly.
    let car_id = model.0.selected.as_ref().map(|c| c.id.clone());
    if *followed != car_id {
        followed.clone_from(&car_id);
        choice.follow = camera_core::follow::Follow::new();
    }
    // The world camera's eye, and the ground point the views are about.
    let (eye, ground, way): (Eye, Vec3, Vec3) = if choice.eye == camera::Eye::Free {
        let f = choice.fly;
        let from = Vec3::new(f.at[0] as f32, f.at[1] as f32, f.at[2] as f32);
        let [x, y, z] = f.looking_at();
        let to = Vec3::new(x as f32, y as f32, z as f32);
        let way = Vec3::new(f.yaw.cos() as f32, f.yaw.sin() as f32, 0.0);
        let ground = Vec3::new(from.x, from.y, 0.0) + way * (from.z * 1.5).min(150.0);
        (Eye { from, to }, ground, way)
    } else if let Some(car) = car {
        let target = camera_core::follow::Target {
            x: car.x,
            y: car.y,
            yaw: car.yaw,
            speed: car.v,
        };
        let smooth = if choice.smooth {
            choice.follow.step(target, dt)
        } else {
            target
        };
        let at = Vec3::new(smooth.x as f32, smooth.y as f32, 0.0);
        let way = Vec3::new(smooth.yaw.cos() as f32, smooth.yaw.sin() as f32, 0.0);
        let eye = Eye {
            from: at - way * 14.0 + Vec3::Z * 7.0,
            to: at + way * 6.0,
        };
        (eye, at, way)
    } else if let Some(f) = flight {
        // `#fly=`: along the line, looking along it, the map under it.
        let (p, w) = f.at(now as f32);
        let at = Vec3::new(p.x, p.y, 0.0);
        let way = Vec3::new(w.x, w.y, 0.0);
        let eye = Eye {
            from: at + Vec3::Z * f.height,
            to: at + way * 120.0,
        };
        (eye, at, way)
    } else if let Some([x, y, a]) = still {
        let way = Vec3::new(a.cos(), a.sin(), 0.0);
        let at = Vec3::new(x, y, 0.0);
        let eye = Eye {
            from: Vec3::new(x, y, height),
            to: at + way * 30.0,
        };
        (eye, at, way)
    } else {
        // No car heard: a demo orbit, the same each run (the frame rate's measure): round
        // the campus's middle, 250 m out and 45 m up, looking in across it.
        let a = held.unwrap_or((now * 0.05) as f32);
        let at = Vec3::new(250.0 * a.cos(), 250.0 * a.sin(), 0.0);
        let way = Vec3::new(-a.cos(), -a.sin(), 0.0);
        let eye = Eye {
            from: at + Vec3::Z * height,
            to: at + way * 250.0,
        };
        (eye, at, way)
    };
    // The world says where its eye is; the debug view and the map, riding with the car,
    // look through it while it is fresh (another instance, the same car).
    let car_word = car_id.as_deref();
    let (eye, ground, way) = if panel.0.draws_world() {
        shared.0.tell(share::SharedEye {
            sender: 0,
            car: car_word.unwrap_or("-").to_owned(),
            from: eye.from,
            to: eye.to,
            ground: ground.truncate(),
            yaw: way.y.atan2(way.x),
        });
        (eye, ground, way)
    } else {
        match shared.0.fresh(car_word) {
            Some(s) if choice.eye != camera::Eye::Free => (
                Eye {
                    from: s.from,
                    to: s.to,
                },
                s.ground.extend(0.0),
                Vec3::new(s.yaw.cos(), s.yaw.sin(), 0.0),
            ),
            _ => (eye, ground, way),
        }
    };
    set_page(
        "aavShared",
        if panel.0.draws_world() {
            "told"
        } else if shared.0.fresh(car_word).is_some() {
            "following"
        } else {
            "own"
        },
    );
    model.0.focus.at = [f64::from(ground.x), f64::from(ground.y)];
    model.0.focus.height = f64::from(eye.from.z);
    // The free camera starts where this eye is.
    let look = (eye.to - eye.from).normalize_or(Vec3::X);
    choice.eye_was = (
        [
            f64::from(eye.from.x),
            f64::from(eye.from.y),
            f64::from(eye.from.z),
        ],
        f64::from(look.y.atan2(look.x)),
        f64::from(look.z.asin()),
    );
    // The eye on the page, each frame: the checks measure its jitter.
    set_page(
        "aavCamera",
        &format!(
            "{{\"x\":{:.4},\"y\":{:.4},\"z\":{:.4},\"car\":{},\"eye\":\"{}\",\"t\":{:.4}}}",
            eye.from.x,
            eye.from.y,
            eye.from.z,
            car.map_or("null".to_owned(), |c| format!(
                "[{:.4},{:.4},{:.4}]",
                c.x, c.y, c.yaw
            )),
            if choice.eye == camera::Eye::Free {
                "free"
            } else {
                "car"
            },
            now
        ),
    );
    let world_eye = turned(Transform::from_translation(eye.from).looking_at(eye.to, Vec3::Z));
    let yaw = way.y.atan2(way.x);
    let from_above = choice.from_above;
    for (mut transform, view, mut projection) in &mut cameras {
        match view {
            View::World => *transform = world_eye,
            View::Cubes if from_above => {
                *transform = turned(
                    Transform::from_translation(ground + Vec3::Z * LIDAR_HEIGHT)
                        .looking_at(ground, way),
                );
            }
            View::Cubes => *transform = world_eye,
            View::Map => {
                if let Some(now) = map_now.as_deref_mut() {
                    map::place(now, ground, yaw, &mut transform, &mut projection);
                }
            }
        }
    }
}

/// The car and the other virtual cars: lines, each frame (the things are the cubes
/// view's; the plan is the trajectory line's, `trajectory.rs`).
fn draw_lines(model: Res<Model>, time: Res<Time<Real>>, mut cars: Gizmos<CarGizmos>) {
    let model = &model.0;
    // The other virtual cars (the digital twin), each a box its size in its own colour.
    for other in &model.others {
        let [r, g, b] = other.colour();
        let colour = Color::srgb_u8(r, g, b);
        let (x, y, yaw) = (other.x as f32, other.y as f32, other.yaw as f32);
        cars.cube(
            turned(
                Transform::from_xyz(x, y, 0.75)
                    .with_rotation(Quat::from_rotation_z(yaw))
                    .with_scale(Vec3::new(2.8, 1.4, 1.5)),
            ),
            colour,
        );
        let at = Vec3::new(x, y, 0.05);
        let tip = at + Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 3.0;
        cars.arrow(TURN * at, TURN * tip, colour);
    }
    if let Some(car) = model.car_now(time.elapsed_secs_f64()) {
        let (x, y, yaw) = (car.x as f32, car.y as f32, car.yaw as f32);
        let white = Color::WHITE;
        cars.cube(
            turned(
                Transform::from_xyz(x, y, 0.75)
                    .with_rotation(Quat::from_rotation_z(yaw))
                    .with_scale(Vec3::new(2.8, 1.4, 1.5)),
            ),
            white,
        );
        let at = Vec3::new(x, y, 0.05);
        let tip = at + Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 3.0;
        cars.arrow(TURN * at, TURN * tip, white);
    }
}

/// Each car as a plain solid body in the world view: a lower body and a cabin, its
/// size the wire box's (2.8 m by 1.4 m), the car followed light grey, every other car in
/// its colour. Where the pose says, never smoothed.
fn sync_bodies(
    mut commands: Commands,
    model: Res<Model>,
    time: Res<Time<Real>>,
    mut bodies: ResMut<Bodies>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut placed: Query<&mut Transform>,
) {
    let model = &model.0;
    let (lower, cabin) = bodies
        .mesh
        .get_or_insert_with(|| {
            (
                meshes.add(Cuboid::new(2.8, 1.4, 0.75)),
                meshes.add(Cuboid::new(1.5, 1.25, 0.55)),
            )
        })
        .clone();
    let lamps = car_lights::lamps(&mut bodies.lamps, &mut meshes, &mut materials);
    let mut cars: Vec<(String, [f64; 3], Color)> = model
        .others
        .iter()
        .map(|o| {
            let [r, g, b] = o.colour();
            (o.name.clone(), [o.x, o.y, o.yaw], Color::srgb_u8(r, g, b))
        })
        .collect();
    if let Some(car) = model.car_now(time.elapsed_secs_f64()) {
        cars.push((
            String::new(),
            [car.x, car.y, car.yaw],
            Color::srgb(0.82, 0.83, 0.85),
        ));
    }
    let gone: Vec<String> = bodies
        .by_name
        .keys()
        .filter(|n| !cars.iter().any(|c| &c.0 == *n))
        .cloned()
        .collect();
    for name in gone {
        if let Some(e) = bodies.by_name.remove(&name) {
            commands.entity(e).despawn();
        }
    }
    for (name, [x, y, yaw], colour) in cars {
        let at = turned(
            Transform::from_xyz(x as f32, y as f32, 0.0)
                .with_rotation(Quat::from_rotation_z(yaw as f32)),
        );
        if let Some(e) = bodies.by_name.get(&name) {
            if let Ok(mut t) = placed.get_mut(*e) {
                *t = at;
            }
            continue;
        }
        let paint = materials.add(StandardMaterial {
            base_color: colour,
            perceptual_roughness: 0.4,
            ..default()
        });
        let glass = materials.add(StandardMaterial {
            base_color: Color::srgb(0.08, 0.1, 0.12),
            perceptual_roughness: 0.15,
            ..default()
        });
        let e = commands
            .spawn((at, Visibility::default(), RenderLayers::layer(MODEL)))
            .with_children(|car| {
                car.spawn((
                    Mesh3d(lower.clone()),
                    MeshMaterial3d(paint),
                    Transform::from_xyz(0.0, 0.0, 0.55),
                    RenderLayers::layer(MODEL),
                ));
                car.spawn((
                    Mesh3d(cabin.clone()),
                    MeshMaterial3d(glass),
                    Transform::from_xyz(-0.2, 0.0, 1.2),
                    RenderLayers::layer(MODEL),
                ));
                car_lights::add_to(car, &lamps);
            })
            .id();
        bodies.by_name.insert(name, e);
    }
}

/// The things in the world view (Ben, 6 Dec: the sim's people and cones were boxes in
/// DEBUG only): the same `things` list as DEBUG's boxes, each a simple solid
/// ([`things`]), none on a car already drawn, none the map's cells explain.
fn sync_things(
    mut commands: Commands,
    model: Res<Model>,
    time: Res<Time<Real>>,
    mut drawn: ResMut<things::Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut placed: Query<&mut Transform>,
) {
    let m = &model.0;
    let cars: Vec<[f64; 2]> = m
        .others
        .iter()
        .map(|o| [o.x, o.y])
        .chain(m.car_now(time.elapsed_secs_f64()).map(|c| [c.x, c.y]))
        .collect();
    let list = things::to_draw(&m.things, &cars, |t| {
        let (x, y) = (t.x as f32, t.y as f32);
        [0.5, 1.5, 2.5]
            .into_iter()
            .any(|z| m.cells.explains([x, y, z]))
    });
    things::sync(
        &mut commands,
        &mut drawn,
        &list,
        things::Place {
            turn: TURN,
            layer: MODEL,
        },
        &mut meshes,
        &mut materials,
        &mut placed,
    );
}

/// A chunk's grey levels as the map's colours: free (the roads) light, taken dark,
/// unknown darker.
fn chunk_image(side: u32, grey: &[u8]) -> Image {
    let rgba = grey
        .iter()
        .flat_map(|&g| {
            let v: u8 = match g {
                0..=50 => 38,
                230..=255 => 92,
                _ => 22,
            };
            [v, v, v.saturating_add(6), 255]
        })
        .collect();
    let mut image = Image::new(
        Extent3d {
            width: side,
            height: side,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.sampler = ImageSampler::nearest();
    image
}

/// Each new chunk as a square on the map, under everything else.
fn sync_chunks(
    mut commands: Commands,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut model: ResMut<Model>,
) {
    // The map started again (a new rev), or chunks let go: their squares go.
    let mut gone: Vec<(i32, i32)> = std::mem::take(&mut model.0.chunks_gone);
    if drawn.generation != model.0.changes.generation {
        drawn.generation = model.0.changes.generation;
        gone.extend(drawn.squares.keys().copied());
    }
    for key in gone {
        if let Some(e) = drawn.squares.remove(&key) {
            commands.entity(e).despawn();
        }
    }
    let model = &model.0;
    let Some(grid) = model.grid else {
        return;
    };
    if drawn.chunks == model.changes.chunks {
        return;
    }
    drawn.chunks = model.changes.chunks;
    let size = grid.size as f32;
    for (key, chunk) in &model.chunks {
        if drawn.squares.contains_key(key) {
            continue;
        }
        let [x, y] = ChunkGrid::corner(&grid, *key);
        let material = materials.add(StandardMaterial {
            base_color_texture: Some(images.add(chunk_image(chunk.side, &chunk.grey))),
            unlit: true,
            ..default()
        });
        let square = commands
            .spawn((
                Mesh3d(meshes.add(Rectangle::new(size, size))),
                MeshMaterial3d(material),
                turned(Transform::from_xyz(
                    x as f32 + size / 2.0,
                    y as f32 + size / 2.0,
                    -0.2,
                )),
                RenderLayers::layer(MAP),
            ))
            .id();
        drawn.squares.insert(*key, square);
    }
}

/// The lane map's lines as one mesh of line pieces, in their looks' colours.
fn sync_lanes(
    mut commands: Commands,
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let model = &model.0;
    if drawn.lanes == model.changes.lanes {
        return;
    }
    drawn.lanes = model.changes.lanes;
    let (mut positions, mut colours) = (Vec::new(), Vec::new());
    for (points, look) in &model.lanes {
        let colour = match look {
            LaneLook::Solid => [0.9, 0.9, 0.9, 1.0],
            LaneLook::Dashed => [0.6, 0.6, 0.6, 1.0],
            LaneLook::Stop => [0.92, 0.16, 0.16, 1.0],
            LaneLook::Curb => [0.78, 0.67, 0.24, 1.0],
        };
        for pair in points.windows(2) {
            for p in pair {
                positions.push([p[0] as f32, p[1] as f32, 0.06]);
                colours.push(colour);
            }
        }
    }
    let mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours);
    // The lines drawn before go: streamed, they change as the chunks come and go.
    if let Some(old) = drawn.lane_lines.take() {
        commands.entity(old).despawn();
    }
    let lines = commands.spawn((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            ..default()
        })),
        turned(Transform::default()),
        RenderLayers::from_layers(&[CUBES, MAP]),
    ));
    drawn.lane_lines = Some(lines.id());
}

/// How far a window without the campus (the debug view, the map) has loaded, to the
/// page's loading screen: four times a second until it is in.
fn report_map(
    model: Res<Model>,
    time: Res<Time<Real>>,
    mut last: Local<Option<f64>>,
    mut over: Local<bool>,
) {
    let now = time.elapsed_secs_f64();
    if *over || last.is_some_and(|t| now - t < 0.25) {
        return;
    }
    *last = Some(now);
    let progress = model.0.progress(&model.0.drawn, false);
    *over = progress.done;
    overlay::call_page("aavProgress", &progress.to_json());
}

/// One line under the views: the link, the frames, the files read.
fn status(
    model: Res<Model>,
    time: Res<Time<Real>>,
    sky: Res<overlay::SkyNow>,
    frames: Res<overlay::Frames>,
    scene: Option<Res<scene::Scene>>,
    panel: Res<ThisPanel>,
    mut last: Local<f64>,
) {
    let now = time.elapsed_secs_f64();
    if now - *last < 0.5 {
        return;
    }
    *last = now;
    let m = &model.0;
    let link = match &m.link {
        Link::Connecting => "CONNECTING".to_owned(),
        Link::Open => "LIVE".to_owned(),
        Link::Closed(why) => format!("NO LINK ({why}): trying again"),
    };
    // The car followed (the page's car picker): its name and domain first.
    let following = m
        .selected
        .as_ref()
        .map_or(String::new(), |c| format!("{} ({}): ", c.name, c.domain));
    let car = m
        .car_now(now)
        .map_or(format!("{following}no pose yet: a demo orbit"), |p| {
            format!("{following}car x {:.1} y {:.1} at {:.1} m/s", p.x, p.y, p.v)
        });
    // Streamed: the map and its rev, the chunks held and their MB, the requests out and
    // cancelled (the checks read them from the page too: `aavStream`).
    let streamed = match &m.source {
        Source::Maps(map) => {
            let c = m.streamer.counts;
            let stats = format!(
                "{{\"map\":\"{}\",\"rev\":\"{}\",\"held\":{},\"held_bytes\":{},\"in_flight\":{},\"asked\":{},\"arrived\":{},\"cancelled\":{},\"dropped\":{},\"bytes\":{},\"scene_drawn\":{},\"focus\":[{:.1},{:.1}]}}",
                map.map,
                map.rev,
                m.streamer.held_count(),
                m.streamer.held_bytes(),
                m.streamer.in_flight(),
                c.asked,
                c.arrived,
                c.cancelled,
                c.dropped,
                m.map_bytes,
                m.scene_drawn.len(),
                m.focus.at[0],
                m.focus.at[1],
            );
            set_page("aavStream", &stats);
            format!(
                " · map {} rev {} · {} held ({:.1} MB) · {} out · {} cancelled",
                map.map,
                map.rev,
                m.streamer.held_count(),
                m.streamer.held_bytes() as f64 / 1e6,
                m.streamer.in_flight(),
                c.cancelled
            )
        }
        Source::Asking => " · asking for maps".to_owned(),
        Source::Assets => String::new(),
    };
    // Attached (step 4): the lidar, each camera's pictures, the info pages' rows (the checks
    // read them from the page too: `aavAttach`).
    let a = &m.attached;
    let cams: Vec<String> = a
        .cameras
        .iter()
        .map(|(name, p)| format!("\"{name}\":{}", p.count))
        .collect();
    set_page(
        "aavAttach",
        &format!(
            "{{\"lidar_frames\":{},\"lidar_points\":{},\"voxels\":{},\"voxel_map\":{},\"voxel_map_ground\":{},\"cameras\":{{{}}},\"updates\":{},\"update_kinds\":{},\"parts\":{}}}",
            a.lidar_frames,
            a.lidar.len(),
            m.voxels.len(),
            m.voxel_map.len(),
            m.voxel_map.iter().filter(|v| v.ground).count(),
            cams.join(","),
            a.update_count(),
            a.updates.len(),
            m.parts.len(),
        ),
    );
    let attached = if a.lidar_frames > 0 || !a.cameras.is_empty() || !a.updates.is_empty() {
        let pictures: Vec<String> = a
            .cameras
            .iter()
            .map(|(name, p)| format!("{name} {}", p.count))
            .collect();
        format!(
            " · attached: lidar {} pts · cams {} · {} rows",
            a.lidar.len(),
            if pictures.is_empty() {
                "none".to_owned()
            } else {
                pictures.join(", ")
            },
            a.update_count()
        )
    } else {
        String::new()
    };
    // The cars the views offer (the camera panel's Ride with), for the checks.
    let ids: Vec<String> = m.cars.iter().map(|c| format!("\"{}\"", c.id)).collect();
    set_page("aavCars", &format!("[{}]", ids.join(",")));
    // The map's own word, before the link so a small window shows it: how much of the
    // campus map is in, or why it is the plain one.
    let map = panel
        .0
        .draws_map()
        .then(|| m.campus_map.words())
        .flatten()
        .unwrap_or_default();
    set_page("aavMap", &map);
    let said = if map.is_empty() {
        map
    } else {
        format!(" · {map}")
    };
    let line = format!(
        "{}{}{said} · {link} · {} frames · {car} · {} cubes · {} things · {} chunks · {} shapes{attached}{streamed}{}{}",
        match panel.0 {
            Panel::All => String::new(),
            p => format!("{} · ", p.word().to_uppercase()),
        },
        if panel.0.draws_world() {
            overlay::status_head(sky.0, frames.now)
        } else {
            // No sky in the debug view or the map: only the GPU API and the frame rate.
            format!("{} · {:.0} fps", overlay::GPU, frames.now)
        },
        m.frames,
        m.voxels.len(),
        m.things.len(),
        m.chunks.len(),
        scene.as_ref().map_or(0, |s| s.drawn),
        if let Some(left) = scene.as_ref().map(|s| s.left_out).filter(|&n| n > 0) {
            format!(" ({left} left out)")
        } else {
            String::new()
        },
        m.errors
            .iter()
            .chain(&m.campus_map.errors)
            .next_back()
            .map_or(String::new(), |e| format!(
                " · {} file(s) not read: {e}",
                m.errors.len() + m.campus_map.errors.len()
            )),
    );
    show_status(&line);
}

/// A value on the page's `window` (`aavStream`), for the checks.
#[cfg(target_arch = "wasm32")]
pub fn set_page(name: &str, value: &str) {
    if let Some(window) = web_sys::window() {
        let _ = js_sys::Reflect::set(&window, &name.into(), &value.into());
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub fn set_page(_name: &str, _value: &str) {}

/// The status line under the views.
fn show_status(line: &str) {
    show_in("status", line);
}

/// Text into the page's element `id` (on a laptop, the log).
#[cfg(target_arch = "wasm32")]
fn show_in(id: &str, text: &str) {
    if let Some(element) = web_sys::window()
        .and_then(|w| w.document())
        .and_then(|d| d.get_element_by_id(id))
    {
        element.set_text_content(Some(text));
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn show_in(id: &str, text: &str) {
    bevy::log::info!("{id}: {text}");
}

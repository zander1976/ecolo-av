//! Where a camera's picture meets a flat road: a detection's box to points on the ground,
//! and every camera's newest points kept together. No ROS: `cargo test` on any laptop.
//!
//! The camera is a pinhole: each pixel looks along one ray. `base_link` sits on the road,
//! so the road is z = 0 there, and the ray through the bottom edge of a box meets it where
//! the object stands. The lens (intrinsics) comes from the camera's CameraInfo; where the
//! camera is, and how it's tilted, from TF.
//!
//! Frames: `base_link` is x forward, y left, z up. A camera's frame is either the same way
//! round (`camera_left_link` in vehicle.yaml) or an optical frame, z forward, x right, y
//! down (a name that ends in `_optical` or `_optical_frame`, as REP-103 says). Lens
//! distortion is ignored.
//!
//! | Part | What |
//! |---|---|
//! | [`Lens`], [`Mount`] | the camera's intrinsics; where it is on the car |
//! | [`on_road`], [`box_points`], [`view_edge`] | a pixel, a box's bottom edge, the far edge of the view, on the road |
//! | [`counts`], [`ROAD_USERS`], [`NEVER`] | which labels go in the costmap (never a stop sign) |
//! | [`Recent`] | each camera's newest points, published together |
//! | [`xyz32`] | points as a `PointCloud2`'s bytes (x, y, z float32) |
//!
//! The Rust port (17 Dec) of `aav_detector_py`'s `ground.py` and `recent.py` (tag
//! `save/camera-stream-detector-py-2026-12-17`): the same answers, its tests' cases below.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// A point on the road: (x, y) in `base_link`, m.
pub type Point = (f64, f64);

/// Never obstacles, whatever the class list says. A stop sign stops the car through
/// twist_mux's lock instead, and it stands up on a post: the bottom of its box isn't where
/// it meets the road, so its point would land far beyond it.
pub const NEVER: [&str; 1] = ["stop sign"];

/// COCO classes that stand on the road (the stock model's names).
pub const ROAD_USERS: [&str; 9] = [
    "person",
    "bicycle",
    "car",
    "motorcycle",
    "bus",
    "truck",
    "cat",
    "dog",
    "horse",
];

/// A pinhole camera's intrinsics, in pixels: CameraInfo's K, and the picture's size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lens {
    /// Focal length across, px.
    pub fx: f64,
    /// Focal length down, px.
    pub fy: f64,
    /// The centre's column, px.
    pub cx: f64,
    /// The centre's row, px.
    pub cy: f64,
    /// The picture's width, px.
    pub width: u32,
    /// The picture's height, px.
    pub height: u32,
}

impl Lens {
    /// Read CameraInfo's K (row by row, 3 x 3). `None` for an uncalibrated camera (K is 0)
    /// or a picture of no size.
    pub fn from_k(k: &[f64; 9], width: u32, height: u32) -> Option<Self> {
        let (fx, fy) = (k[0], k[4]);
        (fx > 0.0 && fy > 0.0 && width > 0 && height > 0).then_some(Self {
            fx,
            fy,
            cx: k[2],
            cy: k[5],
            width,
            height,
        })
    }

    /// The direction a pixel looks along, in the camera's own frame.
    fn ray(&self, u: f64, v: f64, optical: bool) -> [f64; 3] {
        let (right, down) = ((u - self.cx) / self.fx, (v - self.cy) / self.fy);
        if optical {
            [right, down, 1.0]
        } else {
            [1.0, -right, -down]
        }
    }
}

/// A rotation as a 3 x 3 matrix: it turns a direction in the camera's frame into
/// `base_link`.
pub type Rotation = [[f64; 3]; 3];

/// Where a camera is on the car: its position in `base_link`, and its rotation to it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mount {
    /// m, in `base_link`.
    pub position: [f64; 3],
    /// Camera frame to `base_link`.
    pub rotation: Rotation,
    /// The camera's frame is z forward, x right, y down.
    pub optical: bool,
}

impl Mount {
    /// A mount from TF's translation and unit quaternion (x, y, z, w), and the frame's name.
    pub fn from_tf(position: [f64; 3], quaternion: [f64; 4], frame: &str) -> Self {
        Self {
            position,
            rotation: rotation(quaternion),
            optical: is_optical(frame),
        }
    }

    fn look(&self, lens: &Lens, u: f64, v: f64) -> [f64; 3] {
        turn(&self.rotation, lens.ray(u, v, self.optical))
    }

    /// `p`, or, read up to [`DIP`] times too far, the point on its bearing at `max_range`.
    fn within(&self, p: Point, max_range: f64) -> Option<Point> {
        let range = self.ground_range(p);
        if range <= max_range {
            return Some(p);
        }
        let (ox, oy) = (self.position[0], self.position[1]);
        let k = max_range / range;
        (range <= DIP * max_range).then_some((ox + k * (p.0 - ox), oy + k * (p.1 - oy)))
    }

    /// How far a point on the road is from the spot under the camera.
    fn ground_range(&self, p: Point) -> f64 {
        (p.0 - self.position[0]).hypot(p.1 - self.position[1])
    }
}

/// Whether a frame's name is an optical frame's (REP-103: z forward, x right, y down).
pub fn is_optical(frame_id: &str) -> bool {
    frame_id.ends_with("_optical") || frame_id.ends_with("_optical_frame")
}

/// The rotation matrix of a unit quaternion (TF's x, y, z, w).
pub fn rotation([x, y, z, w]: [f64; 4]) -> Rotation {
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

/// `m` times `v`.
pub fn turn(m: &Rotation, v: [f64; 3]) -> [f64; 3] {
    m.map(|row| row.iter().zip(v).map(|(a, b)| a * b).sum())
}

/// Where a pixel's ray meets the road, (x, y) in `base_link`; `None` at or above the
/// horizon, or for a camera not above the road.
pub fn on_road(lens: &Lens, mount: &Mount, u: f64, v: f64) -> Option<Point> {
    let d = mount.look(lens, u, v);
    let [px, py, pz] = mount.position;
    if d[2] >= -1e-9 || pz <= 0.0 {
        return None;
    }
    let s = -pz / d[2];
    Some((px + s * d[0], py + s * d[1]))
}

/// Points from `a` to `b`, no more than `step` apart, both ends included.
fn along(a: Point, b: Point, step: f64) -> impl Iterator<Item = Point> {
    let n = ((b.0 - a.0).hypot(b.1 - a.1) / step).ceil().max(1.0) as usize;
    (0..=n).map(move |i| {
        let t = i as f64 / n as f64;
        (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
    })
}

/// A detection's box, in pixels: its centre and size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PixelBox {
    /// The centre's column, px.
    pub cx: f64,
    /// The centre's row, px.
    pub cy: f64,
    /// px across.
    pub width: f64,
    /// px down.
    pub height: f64,
}

/// How much farther than it is a thing at `max_range` may read with the nose dipped: 12 m
/// reads 18 m at 1.9 degrees, 1.2 m up.
pub const DIP: f64 = 1.5;

/// Points on the road along a box's bottom edge, `step` m apart.
///
/// The bottom edge is where the object stands; a box cut off by the bottom of the picture
/// gives the nearest road the camera sees, so the object is at least that close. Nothing
/// above the horizon, or read farther than [`DIP`] times `max_range` from the camera: the
/// road's distance grows quickly with any error in the camera's tilt.
///
/// What reads between `max_range` and that is put at `max_range`, on its own bearing: the
/// nose dips 2 degrees as the car brakes, a person 10 m off then reads 14 m, and was
/// dropped just as the car braked for them (audit 23 Dec). What really is that far shows a
/// few metres near, and only slows the car early.
pub fn box_points(
    lens: &Lens,
    mount: &Mount,
    b: PixelBox,
    step: f64,
    max_range: f64,
) -> Vec<Point> {
    let v = (b.cy + b.height / 2.0).min(f64::from(lens.height));
    let left = on_road(lens, mount, (b.cx - b.width / 2.0).max(0.0), v);
    let right = on_road(
        lens,
        mount,
        (b.cx + b.width / 2.0).min(f64::from(lens.width)),
        v,
    );
    match (left, right) {
        (Some(l), Some(r)) => along(l, r, step)
            .filter_map(|p| mount.within(p, max_range))
            .collect(),
        _ => Vec::new(),
    }
}

/// Which way a pixel looks, across the road: rad from x, + left.
fn bearing(mount: &Mount, lens: &Lens, u: f64, v: f64) -> f64 {
    let d = mount.look(lens, u, v);
    d[1].atan2(d[0])
}

/// Points on the road `view_range` from the camera, across its picture's width.
///
/// The edge of what the camera sees: the costmap clears its camera layer from the car out
/// to these points, then marks what the detectors see now, so old boxes don't linger. A
/// camera tilted so far down that the top of its picture shows the road sees less far:
/// the edge comes in to where the top row meets the road.
pub fn view_edge(lens: &Lens, mount: &Mount, view_range: f64, step: f64) -> Vec<Point> {
    let reach = on_road(lens, mount, lens.cx, 0.0)
        .map_or(view_range, |top| view_range.min(mount.ground_range(top)));
    let right = bearing(mount, lens, f64::from(lens.width), lens.cy);
    let left = bearing(mount, lens, 0.0, lens.cy);
    let span = (left - right).rem_euclid(TAU);
    let n = (reach * span / step).ceil().max(1.0) as usize;
    let (ox, oy) = (mount.position[0], mount.position[1]);
    (0..=n)
        .map(|i| {
            let a = right + span * i as f64 / n as f64;
            (ox + reach * a.cos(), oy + reach * a.sin())
        })
        .collect()
}

/// 'Stop_Sign' (the 2024-25 model) and 'stop sign' (the stock model) are the same label.
pub fn normal_label(label: &str) -> String {
    label
        .replace(['_', '-'], " ")
        .to_lowercase()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

/// Whether a detection's label goes in the costmap: listed, and never a stop sign.
pub fn counts<S: AsRef<str>>(label: &str, classes: &[S]) -> bool {
    let name = normal_label(label);
    !NEVER.contains(&name.as_str()) && classes.iter().any(|c| normal_label(c.as_ref()) == name)
}

/// Each camera's newest obstacle points, together: what camera_obstacles publishes.
///
/// camera_obstacles gets one detection message per picture, from whichever camera it came.
/// Published one camera at a time, a person behind the car would come and go with every
/// front picture, and the stop zone, which keeps only a source's newest cloud, would stop
/// and start. So it keeps each camera's newest points and publishes them all, every time;
/// a camera silent for more than `max_age` s drops out (a stale picture shows where things
/// were, not where they are).
#[derive(Debug, Clone, Default)]
pub struct Recent {
    max_age: f64,
    /// camera -> (s, obstacles, view edge).
    latest: BTreeMap<String, (f64, Vec<Point>, Vec<Point>)>,
}

impl Recent {
    /// Nothing yet; a camera counts for `max_age` s after its newest picture.
    pub fn new(max_age: f64) -> Self {
        Self {
            max_age,
            latest: BTreeMap::new(),
        }
    }

    /// Keep this camera's newest obstacles and view edge (s, `base_link` points).
    pub fn update(&mut self, camera: &str, stamp: f64, obstacles: Vec<Point>, view: Vec<Point>) {
        self.latest
            .insert(camera.to_owned(), (stamp, obstacles, view));
    }

    fn fresh(&self, now: f64) -> impl Iterator<Item = (&String, &(f64, Vec<Point>, Vec<Point>))> {
        let max_age = self.max_age;
        self.latest
            .iter()
            .filter(move |(_, (t, _, _))| now - t <= max_age)
    }

    /// The cameras heard from within `max_age` of `now` (s), by name.
    pub fn cameras(&self, now: f64) -> Vec<&str> {
        self.fresh(now).map(|(c, _)| c.as_str()).collect()
    }

    /// Every fresh camera's obstacle points.
    pub fn obstacles(&self, now: f64) -> Vec<Point> {
        self.fresh(now)
            .flat_map(|(_, (_, o, _))| o.iter().copied())
            .collect()
    }

    /// Every fresh camera's view edge: the costmap clears out to it.
    pub fn view(&self, now: f64) -> Vec<Point> {
        self.fresh(now)
            .flat_map(|(_, (_, _, v))| v.iter().copied())
            .collect()
    }
}

/// Bytes a point takes in [`xyz32`]: x, y, z as float32.
pub const POINT_STEP: u32 = 12;

/// Points on the road (z = 0) as a `PointCloud2`'s data: x, y, z float32, little-endian,
/// fields at offsets 0, 4, 8 (sensor_msgs_py's `create_cloud_xyz32`).
pub fn xyz32(points: &[Point]) -> Vec<u8> {
    points
        .iter()
        .flat_map(|&(x, y)| {
            let mut b = [0u8; 12];
            b[..4].copy_from_slice(&(x as f32).to_le_bytes());
            b[4..8].copy_from_slice(&(y as f32).to_le_bytes());
            b
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPS: f64 = 1e-9;

    // The bench camera: 640 x 360, 343 px focal length, centred; 1.2 m up, 1.8 m ahead of
    // base_link (vehicle.yaml's camera_left_link, without its 0.29 m to the left).
    const LENS: Lens = Lens {
        fx: 343.0,
        fy: 343.0,
        cx: 320.0,
        cy: 180.0,
        width: 640,
        height: 360,
    };
    const LEVEL: Rotation = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    const CAMERA: Mount = Mount {
        position: [1.8, 0.0, 1.2],
        rotation: LEVEL,
        optical: false,
    };

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6 * (1.0 + b.abs())
    }

    /// The row where a level pinhole camera sees the road `distance` m ahead.
    fn row_for(distance: f64) -> f64 {
        LENS.cy + LENS.fy * 1.2 / distance
    }

    /// CAMERA tilted down by `angle` (rad): + pitch, about y.
    fn pitched_down(angle: f64) -> Mount {
        Mount {
            rotation: rotation([0.0, (angle / 2.0).sin(), 0.0, (angle / 2.0).cos()]),
            ..CAMERA
        }
    }

    fn dist(a: Point, b: Point) -> f64 {
        (a.0 - b.0).hypot(a.1 - b.1)
    }

    #[test]
    fn a_level_camera_sees_the_road_at_the_known_distance() {
        for d in [3.0, 5.0, 10.0] {
            let (x, y) = on_road(&LENS, &CAMERA, LENS.cx, row_for(d)).unwrap();
            assert!(close(x, 1.8 + d) && y.abs() < EPS, "{d}: {x} {y}");
        }
    }

    #[test]
    fn left_of_the_centre_is_left() {
        let (x, y) = on_road(
            &LENS,
            &CAMERA,
            LENS.cx - LENS.fx * 0.5 / 10.0,
            row_for(10.0),
        )
        .unwrap();
        assert!(close(x, 11.8) && close(y, 0.5), "{x} {y}");
    }

    #[test]
    fn a_tilted_camera_sees_the_road_where_it_points() {
        let tilt = 1.2_f64.atan2(10.0);
        let (x, y) = on_road(&LENS, &pitched_down(tilt), LENS.cx, LENS.cy).unwrap();
        assert!(close(x, 11.8) && y.abs() < EPS, "{x} {y}");
    }

    #[test]
    fn the_horizon_and_above_never_meet_the_road() {
        assert_eq!(on_road(&LENS, &CAMERA, LENS.cx, LENS.cy), None);
        assert_eq!(on_road(&LENS, &CAMERA, LENS.cx, LENS.cy - 50.0), None);
    }

    #[test]
    fn a_person_stays_in_the_points_as_the_nose_dips() {
        // 10 m ahead, seen by a camera whose nose dips while TF says level.
        let seen = |d: f64, dip: f64| {
            let row = LENS.cy + LENS.fy * ((1.2_f64 / d).atan() - dip).tan();
            let b = PixelBox {
                cx: 420.0,
                cy: row - 40.0,
                width: 20.0,
                height: 80.0,
            };
            box_points(&LENS, &CAMERA, b, 0.2, 12.0)
        };
        for dip in [0.0, 1.0_f64.to_radians(), 2.0_f64.to_radians()] {
            let points = seen(10.0, dip);
            assert!(!points.is_empty(), "{dip}");
            // Never past the range, and on their own bearing: to the right.
            for p in points {
                let range = (p.0 - 1.8).hypot(p.1);
                assert!(range > 9.0 && range <= 12.0 + EPS && p.1 < 0.0, "{p:?}");
            }
        }
        assert!(
            seen(25.0, 0.0).is_empty(),
            "really far: not an obstacle yet"
        );
    }

    #[test]
    fn an_optical_frame_gives_the_same_point() {
        // REP-103's camera_optical_frame: z forward, x right, y down; rpy (-pi/2, 0, -pi/2).
        let optical = Mount::from_tf(
            [1.8, 0.0, 1.2],
            [-0.5, 0.5, -0.5, 0.5],
            "camera_left_optical_frame",
        );
        assert!(optical.optical);
        assert!(!is_optical("camera_left_link"));
        let (u, v) = (LENS.cx - 40.0, row_for(7.0));
        let a = on_road(&LENS, &optical, u, v).unwrap();
        let b = on_road(&LENS, &CAMERA, u, v).unwrap();
        assert!(close(a.0, b.0) && close(a.1, b.1), "{a:?} {b:?}");
    }

    #[test]
    fn the_rotation_of_a_quarter_turn_left() {
        let s = std::f64::consts::FRAC_PI_4;
        let r = rotation([0.0, 0.0, s.sin(), s.cos()]);
        let v = turn(&r, [1.0, 0.0, 0.0]);
        assert!(v[0].abs() < 1e-12 && (v[1] - 1.0).abs() < 1e-12 && v[2].abs() < 1e-12);
    }

    #[test]
    fn a_box_becomes_points_along_its_bottom_edge() {
        // A person 0.5 m wide, 10 m ahead: 17.15 px wide, feet on row_for(10).
        let (width, bottom) = (LENS.fx * 0.5 / 10.0, row_for(10.0));
        let b = PixelBox {
            cx: LENS.cx,
            cy: bottom - 40.0,
            width,
            height: 80.0,
        };
        let points = box_points(&LENS, &CAMERA, b, 0.1, 12.0);
        assert_eq!(points.len(), 6);
        assert!(points.iter().all(|p| close(p.0, 11.8)));
        assert!(close(points[0].1, 0.25) && close(points[5].1, -0.25));
        assert!(points.windows(2).all(|w| dist(w[0], w[1]) <= 0.1 + EPS));
    }

    #[test]
    fn a_box_too_far_away_is_dropped() {
        let b = PixelBox {
            cx: LENS.cx,
            cy: row_for(20.0) - 10.0,
            width: 10.0,
            height: 20.0,
        };
        assert!(box_points(&LENS, &CAMERA, b, 0.1, 12.0).is_empty());
    }

    #[test]
    fn a_box_cut_off_by_the_bottom_of_the_picture_is_at_least_that_close() {
        let b = PixelBox {
            cx: LENS.cx,
            cy: 330.0,
            width: 20.0,
            height: 200.0,
        };
        let points = box_points(&LENS, &CAMERA, b, 0.1, 12.0);
        let nearest = 1.2 * LENS.fy / (f64::from(LENS.height) - LENS.cy); // 2.29 m
        assert!(!points.is_empty() && points.iter().all(|p| close(p.0, 1.8 + nearest)));
    }

    #[test]
    fn a_box_in_the_sky_gives_nothing() {
        let b = PixelBox {
            cx: LENS.cx,
            cy: 60.0,
            width: 40.0,
            height: 40.0,
        };
        assert!(box_points(&LENS, &CAMERA, b, 0.1, 12.0).is_empty());
    }

    #[test]
    fn the_view_edge_spans_the_picture_at_its_range() {
        let edge = view_edge(&LENS, &CAMERA, 12.0, 0.1);
        let half = LENS.cx.atan2(LENS.fx); // 43 degrees each side
        let (first, last) = (edge[0], edge[edge.len() - 1]);
        assert!(close(first.1.atan2(first.0 - 1.8), -half));
        assert!(close(last.1.atan2(last.0 - 1.8), half));
        assert!(edge.iter().all(|p| close((p.0 - 1.8).hypot(p.1), 12.0)));
        assert!(edge.windows(2).all(|w| dist(w[0], w[1]) <= 0.1 + EPS));
    }

    #[test]
    fn a_camera_tilted_hard_down_sees_less_far() {
        let tilt = 40.0_f64.to_radians(); // more than half its view (27.7 degrees) down
        let edge = view_edge(&LENS, &pitched_down(tilt), 12.0, 0.1);
        let top = tilt - LENS.cy.atan2(LENS.fy); // the top row looks 12.3 down
        let reach = 1.2 / top.tan();
        assert!(edge.iter().all(|p| close((p.0 - 1.8).hypot(p.1), reach)));
        assert!(reach < 12.0);
    }

    #[test]
    fn stop_signs_never_count() {
        assert!(!counts("stop sign", &["stop sign", "person"]));
        assert!(!counts("Stop_Sign", &["Stop_Sign"]));
        assert!(counts("person", &ROAD_USERS));
        assert!(counts("Person", &["person"]));
        assert!(!counts("traffic light", &ROAD_USERS));
        assert!(!ROAD_USERS.contains(&"stop sign"));
    }

    #[test]
    fn the_lens_comes_from_camera_info() {
        let k = [343.0, 0.0, 320.0, 0.0, 343.0, 180.0, 0.0, 0.0, 1.0];
        assert_eq!(Lens::from_k(&k, 640, 360), Some(LENS));
        assert_eq!(Lens::from_k(&[0.0; 9], 640, 360), None);
    }

    #[test]
    fn both_cameras_count_every_time() {
        let mut r = Recent::new(1.0);
        r.update(
            "camera_left_link",
            10.0,
            vec![(5.0, 0.0)],
            vec![(12.0, 0.0)],
        );
        r.update(
            "camera_rear_link",
            10.05,
            vec![(-3.0, 0.2)],
            vec![(-12.0, 0.0)],
        );
        // A front picture with nobody in it: the person behind stays.
        r.update("camera_left_link", 10.1, vec![], vec![(12.0, 0.0)]);
        assert_eq!(r.obstacles(10.1), [(-3.0, 0.2)]);
        let mut view = r.view(10.1);
        view.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert_eq!(view, [(-12.0, 0.0), (12.0, 0.0)]);
        assert_eq!(r.cameras(10.1), ["camera_left_link", "camera_rear_link"]);
    }

    #[test]
    fn a_silent_camera_drops_out() {
        let mut r = Recent::new(1.0);
        r.update("camera_rear_link", 10.0, vec![(-3.0, 0.0)], vec![]);
        r.update("camera_left_link", 11.5, vec![], vec![]);
        assert!(r.obstacles(11.5).is_empty()); // 1.5 s old: gone
        assert_eq!(r.cameras(11.5), ["camera_left_link"]);
    }

    #[test]
    fn nothing_yet() {
        assert!(Recent::new(1.0).obstacles(0.0).is_empty());
        assert!(Recent::new(1.0).view(0.0).is_empty());
    }

    #[test]
    fn a_cloud_is_twelve_bytes_a_point() {
        let data = xyz32(&[(1.5, -2.0)]);
        assert_eq!(data.len(), POINT_STEP as usize);
        assert_eq!(f32::from_le_bytes(data[0..4].try_into().unwrap()), 1.5);
        assert_eq!(f32::from_le_bytes(data[4..8].try_into().unwrap()), -2.0);
        assert_eq!(f32::from_le_bytes(data[8..12].try_into().unwrap()), 0.0);
    }

    #[test]
    fn labels_are_compared_plainly() {
        assert_eq!(normal_label("  Stop_Sign "), "stop sign");
        assert_eq!(normal_label("traffic-light"), "traffic light");
    }
}

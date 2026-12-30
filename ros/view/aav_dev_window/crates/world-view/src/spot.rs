//! Everything the car has picked up, as wireframes over THE SCENE (Ben, 28 Dec: "real or
//! virtual doesn't matter. If it's picked up or injected it should show us"). No Bevy, no
//! egui, no ROS: shapes in `base_link`, and the scene camera that puts them on its picture.
//!
//! | From | Shape | Words |
//! |---|---|---|
//! | the things (`/world/things`), the virtual things | a person: a capsule; the rest: a box | its name and how far |
//! | the ghost (`/safety/ghost/marker`) | a purple box | `ghost` |
//! | a box in the camera's picture with no such thing near it | a capsule or a box | `person, camera only, ~2 m` |
//!
//! **The camera-only distance is a guess**: the nearer of where the box's foot meets a flat
//! road and how far off something that tall would be. A person cut off by the picture's edge
//! reads farther than they are. Every distance is from the car's body: the front bumper, for
//! what is ahead.

use std::f64::consts::{PI, TAU};

use hud_core::{
    theme::Rgba,
    things::{CarPose, Kind, Thing},
};
use serde::Deserialize;

use crate::{feed::CarShape, lens::SeenBox};

/// Things farther than this from the car are left out, m: a wood of orange boxes helps nobody.
pub const RANGE: f64 = 40.0;
/// The ghost's colour, as its marker.
const GHOST: Rgba = Rgba {
    r: 200,
    g: 90,
    b: 255,
    a: 255,
};
/// How far off a camera-only guess may be from a thing of the same name and still be it.
const SAME_BEARING: f64 = 0.14;
const SAME_RANGE: f64 = 2.0;

/// A line in `base_link`, m.
pub type Line = [[f64; 3]; 2];

/// One wireframe: its lines, its colour, its words and where they go.
#[derive(Clone, Debug, PartialEq)]
pub struct Spot {
    /// The wireframe, in `base_link`.
    pub lines: Vec<Line>,
    /// Its colour on every screen.
    pub colour: Rgba,
    /// What it is and how far; empty for a thing with no name.
    pub words: String,
    /// Above its middle: the words' place.
    pub top: [f64; 3],
}

impl Spot {
    fn person(at: (f64, f64), width: f64, height: f64, colour: Rgba, words: String) -> Self {
        let (radius, height) = ((width / 2.0).clamp(0.25, 0.6), height.max(1.4));
        Self {
            lines: capsule(at, radius, height),
            colour,
            words,
            top: [at.0, at.1, height + 0.15],
        }
    }

    fn boxed(corners: [(f64, f64); 4], height: f64, colour: Rgba, words: String) -> Self {
        let middle = |f: fn(&(f64, f64)) -> f64| corners.iter().map(f).sum::<f64>() / 4.0;
        Self {
            top: [middle(|c| c.0), middle(|c| c.1), height + 0.15],
            lines: box_lines(corners, height),
            colour,
            words,
        }
    }
}

/// An upright capsule standing at `(x, y)`: two rings, four sides, a dome at each end.
#[must_use]
pub fn capsule((x, y): (f64, f64), radius: f64, height: f64) -> Vec<Line> {
    const RING: u32 = 16;
    const DOME: u32 = 6;
    let step = |i: u32, n: u32, whole: f64| whole * f64::from(i) / f64::from(n);
    let (low, high) = (radius, height - radius);
    let mut lines = Vec::new();
    for z in [low, high] {
        let ring = |i: u32| {
            let a = step(i, RING, TAU);
            [x + radius * a.cos(), y + radius * a.sin(), z]
        };
        lines.extend((0..RING).map(|i| [ring(i), ring(i + 1)]));
    }
    for (dx, dy) in [(1.0, 0.0), (0.0, 1.0)] {
        for side in [-radius, radius] {
            let (px, py) = (x + dx * side, y + dy * side);
            lines.push([[px, py, low], [px, py, high]]);
        }
        for (z, up) in [(low, -1.0), (high, 1.0)] {
            let dome = |i: u32| {
                let a = step(i, DOME, PI);
                let out = radius * a.cos();
                [x + dx * out, y + dy * out, z + up * radius * a.sin()]
            };
            lines.extend((0..DOME).map(|i| [dome(i), dome(i + 1)]));
        }
    }
    lines
}

/// A box on the road: its foot, its top and its four edges.
#[must_use]
pub fn box_lines(corners: [(f64, f64); 4], height: f64) -> Vec<Line> {
    (0..4)
        .flat_map(|i| {
            let ((ax, ay), (bx, by)) = (corners[i], corners[(i + 1) % 4]);
            [
                [[ax, ay, 0.0], [bx, by, 0.0]],
                [[ax, ay, height], [bx, by, height]],
                [[ax, ay, 0.0], [ax, ay, height]],
            ]
        })
        .collect()
}

/// How far a point is from the car's body, m: from the bumper, when it is ahead.
#[must_use]
pub fn gap((x, y): (f64, f64), body: &CarShape) -> f64 {
    let rear = -f64::from(body.rear_overhang);
    let front = rear + f64::from(body.length);
    let along = (rear - x).max(x - front).max(0.0);
    let aside = (y.abs() - f64::from(body.width) / 2.0).max(0.0);
    along.hypot(aside)
}

/// The things within [`RANGE`], real or virtual.
#[must_use]
pub fn of_things(things: &[Thing], car: CarPose, body: &CarShape) -> Vec<Spot> {
    things
        .iter()
        .filter_map(|t| {
            let at = t.in_base(car);
            let far = gap(at, body);
            if far > RANGE {
                return None;
            }
            let words = if t.camera_only() {
                format!("{}, camera only, ~{far:.0} m", t.name.trim())
            } else if t.is_named() {
                format!("{}, {far:.0} m", t.name.trim())
            } else {
                String::new()
            };
            Some(if t.kind() == Kind::Person {
                Spot::person(at, t.length.max(t.width), t.height, t.colour(), words)
            } else {
                Spot::boxed(t.corners_in_base(car), t.height.max(0.3), t.colour(), words)
            })
        })
        .collect()
}

/// The ghost at `(x, y)` in `base_link`, `radius` round it.
#[must_use]
pub fn of_ghost((x, y): (f64, f64), radius: f64) -> Spot {
    let r = radius.max(0.2);
    let corners = [
        (x - r, y - r),
        (x + r, y - r),
        (x + r, y + r),
        (x - r, y + r),
    ];
    Spot::boxed(corners, 1.7, GHOST, "ghost".to_owned())
}

/// A camera level or tilted down, on the car.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Eye {
    /// Its place, `base_link`, m.
    pub at: [f64; 3],
    /// How far it looks down, rad.
    pub pitch: f64,
    /// Focal length, px.
    pub focal: f64,
    /// Its picture, px.
    pub size: [f64; 2],
}

impl Eye {
    /// Where a point of `base_link` is on its picture, as shares of the width and height;
    /// `None` behind it. A share outside 0 to 1 is outside the picture.
    #[must_use]
    pub fn place(&self, point: [f64; 3]) -> Option<[f32; 2]> {
        let [x, y, z] = [0, 1, 2].map(|i| point[i] - self.at[i]);
        let (sin, cos) = self.pitch.sin_cos();
        let depth = x * cos - z * sin;
        let up = x * sin + z * cos;
        (depth > 0.1).then(|| {
            [
                (0.5 - y / depth * self.focal / self.size[0]) as f32,
                (0.5 - up / depth * self.focal / self.size[1]) as f32,
            ]
        })
    }

    /// Where a box in its picture stands in `base_link`, guessed (the module's words), for
    /// something `tall` m tall.
    #[must_use]
    pub fn stands(&self, seen: &SeenBox, tall: f64) -> (f64, f64) {
        let foot = seen.centre[1] + seen.size[1] / 2.0 - self.size[1] / 2.0;
        let down = (foot / self.focal).atan() + self.pitch;
        let by_foot = if down > 0.01 {
            self.at[2] / down.tan()
        } else {
            RANGE
        };
        let by_height = tall * self.focal / seen.size[1].max(1.0);
        let ahead = by_foot.min(by_height).clamp(0.5, RANGE);
        let left = (self.size[0] / 2.0 - seen.centre[0]) / self.focal * ahead;
        (self.at[0] + ahead, self.at[1] + left)
    }
}

/// How tall a kind of thing is, m, for the camera's guess.
fn usual_height(kind: Kind) -> f64 {
    match kind {
        Kind::Person => 1.7,
        Kind::Vehicle => 1.5,
        Kind::StopSign => 0.75,
        Kind::Other | Kind::Unknown => 1.0,
    }
}

/// What the camera is sure of and nothing else holds: a guess at each one's place.
#[must_use]
pub fn of_camera(
    boxes: &[SeenBox],
    eye: &Eye,
    things: &[Thing],
    car: CarPose,
    body: &CarShape,
) -> Vec<Spot> {
    boxes
        .iter()
        .filter(|b| b.sure())
        .filter_map(|b| {
            let kind = Kind::of(&b.label);
            let tall = usual_height(kind);
            let at = eye.stands(b, tall);
            let (far, bearing) = (at.0.hypot(at.1), at.1.atan2(at.0));
            let known = things.iter().filter(|t| t.kind() == kind).any(|t| {
                let (x, y) = t.in_base(car);
                let share = x.hypot(y) / far;
                (y.atan2(x) - bearing).abs() < SAME_BEARING
                    && (1.0 / SAME_RANGE..SAME_RANGE).contains(&share)
            });
            if known {
                return None;
            }
            let words = format!("{}, camera only, ~{:.0} m", b.label, gap(at, body));
            if kind == Kind::Person {
                return Some(Spot::person(at, 0.6, tall, kind.colour(), words));
            }
            let half = (b.size[0] / eye.focal * far / 2.0).clamp(0.2, 2.0);
            let (x, y) = at;
            let corners = [
                (x - half, y - half),
                (x + half, y - half),
                (x + half, y + half),
                (x - half, y + half),
            ];
            Some(Spot::boxed(corners, tall, kind.colour(), words))
        })
        .collect()
}

/// The scene's camera and the car's front left one, from the files that place them:
/// `aav_sim_cameras`' `cameras.yaml` and `vehicle.yaml`.
///
/// # Errors
///
/// Why, in words, when either file doesn't read or lacks its camera.
pub fn eyes() -> Result<(Eye, Eye), String> {
    #[derive(Deserialize)]
    struct Cameras {
        cameras: Vec<Camera>,
    }
    #[derive(Deserialize)]
    struct Camera {
        name: String,
        width: f64,
        height: f64,
        focal_px: Option<f64>,
        horizontal_fov: Option<f64>,
        mount_xyz: Option<[f64; 3]>,
        mount_rpy: Option<[f64; 3]>,
    }
    #[derive(Deserialize)]
    struct File {
        sensors: Sensors,
    }
    #[derive(Deserialize)]
    struct Sensors {
        camera_left_link: Mount,
    }
    #[derive(Deserialize)]
    struct Mount {
        xyz: [f64; 3],
        rpy: [f64; 3],
    }
    let cameras: Cameras = serde_saphyr::from_str(include_str!(
        "../../../../../sim/aav_sim_cameras/config/cameras.yaml"
    ))
    .map_err(|e| format!("cameras.yaml: {e}"))?;
    let car: File = serde_saphyr::from_str(include_str!(
        "../../../../../bringup/aav_description/config/vehicle.yaml"
    ))
    .map_err(|e| format!("vehicle.yaml: {e}"))?;
    let eye = |name: &str, mount: Option<([f64; 3], f64)>| {
        let c = cameras.cameras.iter().find(|c| c.name == name)?;
        let (at, pitch) = mount.or_else(|| Some((c.mount_xyz?, c.mount_rpy?[1])))?;
        let focal = c
            .focal_px
            .or_else(|| Some(c.width / 2.0 / (c.horizontal_fov? / 2.0).tan()))?;
        Some(Eye {
            at,
            pitch,
            focal,
            size: [c.width, c.height],
        })
    };
    let left = car.sensors.camera_left_link;
    Ok((
        eye("chase", None).ok_or("cameras.yaml: no chase camera")?,
        eye("front_left", Some((left.xyz, left.rpy[1])))
            .ok_or("cameras.yaml: no front_left camera")?,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eye() -> Eye {
        Eye {
            at: [0.9, 0.2, 1.5],
            pitch: 0.0,
            focal: 343.0,
            size: [640.0, 360.0],
        }
    }

    fn body() -> CarShape {
        crate::feed::car_shape().expect("vehicle.yaml reads")
    }

    #[test]
    fn a_distance_is_from_the_bumper_and_none_inside() {
        let (car, front) = (body(), f64::from(body().length - body().rear_overhang));
        assert!((gap((front + 2.0, 0.0), &car) - 2.0).abs() < 1e-6);
        assert!((gap((0.0, f64::from(car.width) / 2.0 + 1.0), &car) - 1.0).abs() < 1e-6);
        assert!(gap((0.5, 0.1), &car).abs() < 1e-9);
    }

    fn person(centre: [f64; 2], size: [f64; 2]) -> SeenBox {
        SeenBox {
            label: "person".to_owned(),
            score: 0.95,
            centre,
            size,
        }
    }

    #[test]
    fn the_files_place_both_cameras() {
        let (scene, front) = eyes().expect("both files read");
        assert_eq!(scene.at, [-6.0, 0.0, 5.5]);
        assert!(front.at[2] > 1.0 && front.focal > 300.0);
        // The scene looks down at the car: its rear axle is below the middle, left to right.
        let [across, down] = scene.place([0.0; 3]).expect("in front of it");
        assert!(
            (across - 0.5).abs() < 1e-6 && (0.5..1.0).contains(&down),
            "{down}"
        );
    }

    #[test]
    fn left_is_left_and_up_is_up_and_behind_is_nowhere() {
        let e = eye();
        let [u, v] = e.place([10.0, 2.0, 1.5]).expect("ahead");
        assert!(u < 0.5 && (v - 0.5).abs() < 1e-6);
        assert!(e.place([10.0, 0.0, 3.0]).expect("ahead")[1] < 0.5);
        assert_eq!(e.place([-1.0, 0.0, 1.0]), None);
    }

    #[test]
    fn a_whole_person_is_put_where_they_stand() {
        // Someone 1.7 m tall, 6 m from the camera, seen by the camera's own rule.
        let e = eye();
        let foot = e.place([6.9, 0.2, 0.0]).expect("ahead");
        let head = e.place([6.9, 0.2, 1.7]).expect("ahead");
        let (top, bottom) = (f64::from(head[1]) * 360.0, f64::from(foot[1]) * 360.0);
        let b = person([320.0, (top + bottom) / 2.0], [80.0, bottom - top]);
        let (x, y) = e.stands(&b, 1.7);
        assert!((x - 6.9).abs() < 0.01 && (y - 0.2).abs() < 0.01, "{x} {y}");
    }

    #[test]
    fn a_person_only_the_camera_has_is_a_capsule_and_a_known_one_is_not_drawn_twice() {
        let e = eye();
        let b = [person([320.0, 180.0], [340.0, 266.0])];
        let car = (0.0, 0.0, 0.0);
        let alone = of_camera(&b, &e, &[], car, &body());
        assert_eq!(alone.len(), 1);
        assert!(alone[0].words.contains("camera only"), "{}", alone[0].words);
        let (x, y) = e.stands(&b[0], 1.7);
        let same = Thing {
            name: "person".to_owned(),
            x,
            y,
            ..Thing::default()
        };
        assert!(of_camera(&b, &e, std::slice::from_ref(&same), car, &body()).is_empty());
        // The lidar's person far behind them is someone else: both show.
        let far = Thing { x: x * 5.0, ..same };
        assert_eq!(of_camera(&b, &e, &[far], car, &body()).len(), 1);
        // A guess is not drawn.
        let mut guess = b.clone();
        guess[0].score = 0.4;
        assert!(of_camera(&guess, &e, &[], car, &body()).is_empty());
    }

    #[test]
    fn a_named_thing_has_words_an_unnamed_one_only_its_box_and_a_far_one_nothing() {
        let thing = |name: &str, x: f64| Thing {
            name: name.to_owned(),
            x,
            length: 0.5,
            width: 0.5,
            height: 1.7,
            ..Thing::default()
        };
        let spots = of_things(
            &[
                thing("person", 5.0),
                thing("unknown", 8.0),
                thing("car", 90.0),
            ],
            (0.0, 0.0, 0.0),
            &body(),
        );
        assert_eq!(spots.len(), 2);
        assert_eq!(spots[0].words, "person, 3 m");
        assert!(spots[1].words.is_empty());
        assert_eq!(spots[1].lines.len(), 12);
        // The capsule stands on the road and is as tall as the person.
        let z = |f: fn(f64, f64) -> f64, from: f64| {
            spots[0].lines.iter().flatten().map(|p| p[2]).fold(from, f)
        };
        assert!(z(f64::min, 9.0).abs() < 1e-9 && (z(f64::max, 0.0) - 1.7).abs() < 1e-9);
    }
}

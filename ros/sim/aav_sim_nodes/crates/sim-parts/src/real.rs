//! A real sensor on a virtual car: the real lidar's points and the real camera's picture,
//! put where Ravensim's would be (`real_lidar`, `real_camera`).
//!
//! ```text
//!   Ravensim's scan ───────────────┐
//!                                  ├─> less what the real things hide ─> one cloud
//!   the real scan ─> in the box? ──┘
//! ```
//!
//! The real lidar stands on a bench in a room. Only what is in a box in front of it counts
//! ([`Window`]): the room's walls would shut the virtual car in. A virtual point behind a
//! real thing is dropped, as a real one would be hidden.
//!
//! The picture is redrawn through the virtual camera's lens ([`Redraw`]), so everything
//! that reads it (the names, a stop sign's distance) keeps the car's own calibration.

use std::fmt;

use sim_core::math::{Pose, Vec3};

/// The virtual car's azimuth bins: 1 degree each.
const BINS: usize = 360;
/// rad: how far above and below a real thing's points its shadow reaches (the VLP-16's
/// beams are 2 degrees apart).
const SHADOW: f64 = 2.0 * std::f64::consts::PI / 180.0;

/// Why a setting can't be used.
#[derive(Debug, Clone, PartialEq)]
pub enum RealError {
    /// The box is empty or not finite.
    Window(Window),
    /// The real lidar's height above the floor, m.
    Height(f64),
    /// The real camera's view across, rad.
    FieldOfView(f64),
    /// A picture with no pixels, or fewer bytes than its size says.
    Picture,
    /// The picture's encoding is not one of rgb8, bgr8.
    Encoding(String),
}

impl fmt::Display for RealError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RealError::Window(w) => write!(
                f,
                "the box: from {} to {} m ahead, {} m wide: from must be 0 or more and under to",
                w.from, w.to, w.width
            ),
            RealError::Height(h) => write!(f, "the lidar's height must be 0 to 5 m, not {h}"),
            RealError::FieldOfView(v) => {
                write!(f, "the camera's view must be 0.2 to 2.8 rad, not {v}")
            }
            RealError::Picture => write!(f, "the picture is empty or cut short"),
            RealError::Encoding(e) => write!(f, "the picture is {e}: rgb8 or bgr8"),
        }
    }
}

impl std::error::Error for RealError {}

/// The box in front of the real lidar whose points count, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Window {
    /// Nearest, ahead of the lidar.
    pub from: f64,
    /// Farthest, ahead of the lidar.
    pub to: f64,
    /// Across, half each side.
    pub width: f64,
}

impl Window {
    /// m above the floor: lower is the floor itself.
    pub const LOW: f64 = 0.15;
    /// m above the floor: higher is the ceiling.
    pub const HIGH: f64 = 2.2;

    fn contains(&self, x: f64, y: f64, above_floor: f64) -> bool {
        (self.from..=self.to).contains(&x)
            && y.abs() <= self.width / 2.0
            && (Self::LOW..=Self::HIGH).contains(&above_floor)
    }
}

/// Where the real lidar's points go on the virtual car.
#[derive(Debug, Clone)]
pub struct Bench {
    window: Window,
    height: f64,
    /// The virtual lidar on the car (`vehicle.yaml`'s `lidar_link` in `base_link`).
    mount: Pose,
}

impl Bench {
    /// A level lidar `height` m above the floor, standing for the one at `mount`.
    ///
    /// # Errors
    ///
    /// [`RealError::Window`] for an empty box, [`RealError::Height`] for a height outside
    /// 0 to 5 m.
    pub fn new(window: Window, height: f64, mount: Pose) -> Result<Self, RealError> {
        let ok = window.from >= 0.0 && window.from < window.to && window.width > 0.0;
        if !ok || !window.to.is_finite() || !window.width.is_finite() {
            return Err(RealError::Window(window));
        }
        if !(0.0..=5.0).contains(&height) {
            return Err(RealError::Height(height));
        }
        Ok(Self {
            window,
            height,
            mount,
        })
    }

    /// The real point (its own lidar's frame, m) in the virtual `lidar_link`; `None`
    /// outside the box. What is 3 m ahead of the bench is 3 m ahead of the roof's lidar,
    /// as high above the road as above the floor.
    #[must_use]
    pub fn place(&self, [x, y, z]: [f64; 3]) -> Option<[f64; 3]> {
        let above_floor = z + self.height;
        if !self.window.contains(x, y, above_floor) {
            return None;
        }
        let from_mount = Vec3::new(x, y, above_floor - self.mount.position.z);
        let p = self.mount.rotation.transpose().apply(from_mount);
        Some([p.x, p.y, p.z])
    }
}

/// What the real things hide, seen from the lidar: by bearing, the nearest range and the
/// lowest and highest beam that hit them.
#[derive(Debug, Clone)]
pub struct Shadow {
    bins: Vec<Option<Hidden>>,
}

#[derive(Debug, Clone, Copy)]
struct Hidden {
    range: f64,
    low: f64,
    high: f64,
}

fn polar([x, y, z]: [f64; 3]) -> (usize, f64, f64) {
    let flat = x.hypot(y);
    let turn = y.atan2(x).rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU;
    ((turn * BINS as f64) as usize % BINS, flat, z.atan2(flat))
}

impl Shadow {
    /// The shadow of these points (`lidar_link`, m), a bin wider on each side.
    #[must_use]
    pub fn of(points: &[[f64; 3]]) -> Self {
        let mut bins: Vec<Option<Hidden>> = vec![None; BINS];
        for &p in points {
            let (bin, range, up) = polar(p);
            for b in [bin + BINS - 1, bin, bin + 1] {
                let hidden = bins[b % BINS].get_or_insert(Hidden {
                    range,
                    low: up,
                    high: up,
                });
                hidden.range = hidden.range.min(range);
                hidden.low = hidden.low.min(up);
                hidden.high = hidden.high.max(up);
            }
        }
        Self { bins }
    }

    /// Whether a real thing stands in front of this virtual point.
    #[must_use]
    pub fn hides(&self, p: [f64; 3]) -> bool {
        let (bin, range, up) = polar(p);
        self.bins[bin]
            .is_some_and(|h| range > h.range && (h.low - SHADOW..=h.high + SHADOW).contains(&up))
    }
}

/// The virtual camera's lens (`camera_info`'s K) and picture size, px.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lens {
    /// Focal lengths.
    pub focal: [f64; 2],
    /// The picture's centre.
    pub centre: [f64; 2],
    /// Width and height.
    pub size: [usize; 2],
}

/// A colour picture's bytes, three a pixel.
#[derive(Debug, Clone, Copy)]
pub struct Picture<'a> {
    /// Width and height, px.
    pub size: [usize; 2],
    /// Bytes a row.
    pub step: usize,
    /// rgb8 or bgr8.
    pub encoding: &'a str,
    /// The bytes.
    pub data: &'a [u8],
}

/// Redraws the real camera's pictures through the virtual camera's lens. Built once for a
/// picture size: which real pixel each virtual one shows.
#[derive(Debug, Clone)]
pub struct Redraw {
    from: [usize; 2],
    lens: Lens,
    /// The real pixel for each virtual one; `None` past the real camera's edge (black).
    pixels: Vec<Option<[usize; 2]>>,
}

impl Redraw {
    /// The real camera sees `view` rad across a `from` px picture, as a pinhole.
    ///
    /// # Errors
    ///
    /// [`RealError::FieldOfView`] outside 0.2 to 2.8 rad, [`RealError::Picture`] for a
    /// picture or lens with no size.
    pub fn new(from: [usize; 2], view: f64, lens: Lens) -> Result<Self, RealError> {
        if !(0.2..=2.8).contains(&view) {
            return Err(RealError::FieldOfView(view));
        }
        let lens_ok = lens.focal.iter().all(|f| *f > 0.0);
        if from.contains(&0) || lens.size.contains(&0) || !lens_ok {
            return Err(RealError::Picture);
        }
        let focal = from[0] as f64 / 2.0 / (view / 2.0).tan();
        let real = |pixel: usize, axis: usize| -> Option<usize> {
            let ray = (pixel as f64 + 0.5 - lens.centre[axis]) / lens.focal[axis];
            let at = ray * focal + from[axis] as f64 / 2.0;
            (0.0..from[axis] as f64)
                .contains(&at)
                .then_some(at as usize)
        };
        let across: Vec<_> = (0..lens.size[0]).map(|u| real(u, 0)).collect();
        let pixels = (0..lens.size[1])
            .flat_map(|v| {
                let row = real(v, 1);
                across.iter().map(move |u| Some([(*u)?, row?]))
            })
            .collect();
        Ok(Self { from, lens, pixels })
    }

    /// Whether this was built for such a picture and lens.
    #[must_use]
    pub fn fits(&self, from: [usize; 2], lens: &Lens) -> bool {
        self.from == from && self.lens == *lens
    }

    /// The picture as the virtual camera would show it, rgb8.
    ///
    /// # Errors
    ///
    /// [`RealError::Encoding`] unless it is rgb8 or bgr8, [`RealError::Picture`] when it
    /// is another size or cut short.
    pub fn draw(&self, picture: &Picture<'_>) -> Result<Vec<u8>, RealError> {
        let order = match picture.encoding {
            "rgb8" => [0, 1, 2],
            "bgr8" => [2, 1, 0],
            other => return Err(RealError::Encoding(other.into())),
        };
        let [w, h] = picture.size;
        if picture.size != self.from
            || picture.step < 3 * w
            || picture.data.len() < picture.step * h
        {
            return Err(RealError::Picture);
        }
        Ok(self
            .pixels
            .iter()
            .flat_map(|pixel| {
                pixel.map_or([0; 3], |[u, v]| {
                    let at = v * picture.step + 3 * u;
                    order.map(|c| picture.data[at + c])
                })
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BOX: Window = Window {
        from: 0.8,
        to: 6.0,
        width: 3.0,
    };

    fn bench() -> Bench {
        Bench::new(
            BOX,
            1.0,
            Pose::from_xyz_rpy([0.49, 0.0, 1.52], [0.012, 0.033, 0.0]),
        )
        .unwrap()
    }

    #[test]
    fn a_person_ahead_keeps_their_place_and_height_above_the_road() {
        // 3 m ahead, 0.2 m left, 0.4 m above a lidar 1 m up: 1.4 m above the floor.
        let p = bench().place([3.0, 0.2, 0.4]).unwrap();
        let m = Pose::from_xyz_rpy([0.49, 0.0, 1.52], [0.012, 0.033, 0.0]);
        let on_car = m.apply(Vec3::new(p[0], p[1], p[2]));
        assert!((on_car.x - 3.49).abs() < 1e-9);
        assert!((on_car.y - 0.2).abs() < 1e-9);
        assert!((on_car.z - 1.4).abs() < 1e-9);
    }

    #[test]
    fn the_walls_the_floor_and_the_ceiling_stay_out() {
        let b = bench();
        for wall in [[7.0, 0.0, 0.0], [3.0, 2.0, 0.0], [-3.0, 0.0, 0.0]] {
            assert_eq!(b.place(wall), None, "{wall:?}");
        }
        assert_eq!(b.place([3.0, 0.0, -0.95]), None, "the floor");
        assert_eq!(b.place([3.0, 0.0, 1.5]), None, "the ceiling");
        assert_eq!(b.place([f64::NAN, 0.0, 0.0]), None, "no return");
    }

    #[test]
    fn an_empty_box_and_a_wrong_height_are_refused() {
        let m = Pose::from_xyz_rpy([0.0; 3], [0.0; 3]);
        let none = Window { to: 0.5, ..BOX };
        assert!(matches!(
            Bench::new(none, 1.0, m),
            Err(RealError::Window(_))
        ));
        let m = Pose::from_xyz_rpy([0.0; 3], [0.0; 3]);
        assert_eq!(Bench::new(BOX, 9.0, m).unwrap_err(), RealError::Height(9.0));
    }

    #[test]
    fn a_real_thing_hides_what_is_behind_it_and_nothing_else() {
        let person: Vec<[f64; 3]> = (-10..=10)
            .flat_map(|y| (-5..=2).map(move |z| [3.0, f64::from(y) * 0.025, f64::from(z) * 0.1]))
            .collect();
        let s = Shadow::of(&person);
        assert!(s.hides([10.0, 0.0, 0.0]), "a wall behind");
        assert!(!s.hides([2.0, 0.0, 0.0]), "a post in front");
        assert!(!s.hides([10.0, 5.0, 0.0]), "a wall beside");
        assert!(!s.hides([-10.0, 0.0, 0.0]), "a wall behind the car");
        assert!(!s.hides([10.0, 0.0, 4.0]), "a roof above");
    }

    #[test]
    fn nothing_real_hides_nothing() {
        assert!(!Shadow::of(&[]).hides([10.0, 0.0, 0.0]));
    }

    fn lens() -> Lens {
        Lens {
            focal: [343.0; 2],
            centre: [320.0, 180.0],
            size: [640, 360],
        }
    }

    #[test]
    fn a_picture_through_its_own_lens_is_the_same_picture() {
        let view = 2.0 * (320.0_f64 / 343.0).atan();
        let r = Redraw::new([640, 360], view, lens()).unwrap();
        let data: Vec<u8> = (0..640 * 360 * 3).map(|i| (i % 251) as u8).collect();
        let p = Picture {
            size: [640, 360],
            step: 1920,
            encoding: "rgb8",
            data: &data,
        };
        assert_eq!(r.draw(&p).unwrap(), data);
    }

    #[test]
    fn a_narrower_camera_keeps_angles_and_leaves_black_edges() {
        // 1280 x 720, 1.2 rad across: a dot 0.2 rad right of centre stays 0.2 rad right.
        let focal = 640.0 / (0.6_f64).tan();
        let at = (640.0 + focal * (0.2_f64).tan()) as usize;
        let mut data = vec![50u8; 1280 * 720 * 3];
        for v in 355..365 {
            for u in at - 4..at + 4 {
                data[(v * 1280 + u) * 3] = 200; // bgr8: blue
            }
        }
        let p = Picture {
            size: [1280, 720],
            step: 3840,
            encoding: "bgr8",
            data: &data,
        };
        let r = Redraw::new([1280, 720], 1.2, lens()).unwrap();
        let out = r.draw(&p).unwrap();
        let u = (320.0 + 343.0 * (0.2_f64).tan()) as usize;
        assert_eq!(out[(180 * 640 + u) * 3 + 2], 200, "blue, 0.2 rad right");
        assert_eq!(out[180 * 640 * 3], 0, "black past its edge");
        assert_eq!(out[(180 * 640 + 320) * 3], 50);
    }

    #[test]
    fn a_wrong_picture_is_refused() {
        let r = Redraw::new([4, 2], 1.2, lens()).unwrap();
        let short = Picture {
            size: [4, 2],
            step: 12,
            encoding: "rgb8",
            data: &[0; 20],
        };
        assert_eq!(r.draw(&short), Err(RealError::Picture));
        let grey = Picture {
            encoding: "mono8",
            data: &[0; 24],
            ..short
        };
        assert_eq!(r.draw(&grey), Err(RealError::Encoding("mono8".into())));
        assert!(Redraw::new([4, 2], 0.0, lens()).is_err());
    }
}

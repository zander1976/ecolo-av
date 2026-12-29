//! From a pixel to a place on the ground, with the drone's tilt taken out.
//!
//! The camera is bolted on, so every picture is read with the drone's pose at the moment
//! it was taken. Ten metres up and 10 degrees over, a picture read as if level is 1.8 m out.
//!
//! Frames: the camera's link looks along its x, y left, z up (REP-103), as Ravensim's
//! cameras; looking down is a pitch of +90 degrees, the top of the picture then forward.

use sim_core::math::{Pose, Rot3, Vec3};

/// A place in the picture, in pixels: right, down.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pixel {
    /// px, right.
    pub u: f64,
    /// px, down.
    pub v: f64,
}

impl Pixel {
    /// A pixel at `u` right and `v` down.
    #[must_use]
    pub const fn new(u: f64, v: f64) -> Self {
        Self { u, v }
    }
}

/// How unsure what goes in is, one standard deviation each.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Doubt {
    /// px: where the thing is in the picture.
    pub pixel: f64,
    /// rad: the drone's roll and pitch, each (and the mount's).
    pub tilt: f64,
    /// m: the drone's own place, x and y each.
    pub place: f64,
    /// m: its height over the ground.
    pub height: f64,
}

impl Default for Doubt {
    /// A small drone's own estimate: 1 degree of tilt, 0.3 m of place, 0.1 m of height.
    fn default() -> Self {
        Self {
            pixel: 2.0,
            tilt: 0.017,
            place: 0.3,
            height: 0.1,
        }
    }
}

/// A place on the ground and how sure we are of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ground {
    /// m, map frame.
    pub at: Vec3,
    /// m²: the covariance of x and y: xx, xy, yy.
    pub covariance: [f64; 3],
}

impl Ground {
    /// m: one standard deviation in the worst direction.
    #[must_use]
    pub fn sigma(&self) -> f64 {
        let [xx, xy, yy] = self.covariance;
        let half = (xx + yy) / 2.0;
        (half + ((xx - yy) / 2.0).hypot(xy)).sqrt()
    }
}

/// The steepest a sight line may lie: at least this far below level (15 degrees), or a
/// small error in the tilt throws the place tens of metres.
const LEAST_DOWN: f64 = 0.2588;

/// A camera bolted on a drone: its lens (no distortion) and its mount.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Eye {
    /// px.
    pub width: usize,
    /// px.
    pub height: usize,
    /// px: the focal length.
    pub focal: f64,
    /// px: the picture's centre, right.
    pub cx: f64,
    /// px: the centre, down.
    pub cy: f64,
    /// The camera's link in the drone's `base_link`.
    pub mount: Pose,
}

impl Eye {
    /// The sample quad's: 640 x 480, 77 degrees across, under its body, straight down.
    #[must_use]
    pub fn under_the_quad() -> Self {
        Self {
            width: 640,
            height: 480,
            focal: 400.0,
            cx: 320.0,
            cy: 240.0,
            mount: Pose::from_xyz_rpy([0.0, 0.0, 0.05], [0.0, std::f64::consts::FRAC_PI_2, 0.0]),
        }
    }

    /// Where the pixel looks, a direction in the drone's `base_link` (not of length 1).
    #[must_use]
    pub fn sight(&self, p: Pixel) -> Vec3 {
        self.mount.rotation.apply(Vec3::new(
            1.0,
            -(p.u - self.cx) / self.focal,
            -(p.v - self.cy) / self.focal,
        ))
    }

    /// Where a place in the map lands in the picture; `None` behind the camera. It may be
    /// outside the picture.
    #[must_use]
    pub fn project(&self, drone: &Pose, at: Vec3) -> Option<Pixel> {
        let in_base = drone.rotation.transpose().apply(at - drone.position);
        let p = self
            .mount
            .rotation
            .transpose()
            .apply(in_base - self.mount.position);
        (p.x > 1e-6).then(|| {
            Pixel::new(
                self.cx - self.focal * p.y / p.x,
                self.cy - self.focal * p.z / p.x,
            )
        })
    }

    /// Where the pixel's sight line meets the level at `level` (m, map z), the drone at
    /// `drone`. `None` if it looks above the horizon or too flat to say.
    #[must_use]
    pub fn meets(&self, drone: &Pose, p: Pixel, level: f64) -> Option<Vec3> {
        let from = drone.position + drone.rotation.apply(self.mount.position);
        let ray = drone.rotation.apply(self.sight(p));
        let down = -ray.z / ray.length();
        let above = from.z - level;
        (down > LEAST_DOWN && above > 0.0).then(|| from + ray * (above / -ray.z))
    }

    /// The same, with how sure it is: each doubt carried through to the ground.
    #[must_use]
    pub fn ground(&self, drone: &Pose, p: Pixel, level: f64, doubt: &Doubt) -> Option<Ground> {
        let at = self.meets(drone, p, level)?;
        let mut covariance = [0.0; 3];
        // A small step in each input, one at a time: how far does the place move?
        let mut add = |moved: Option<Vec3>, step: f64, sigma: f64| -> Option<()> {
            let d = (moved? - at) * (sigma / step);
            covariance[0] += d.x * d.x;
            covariance[1] += d.x * d.y;
            covariance[2] += d.y * d.y;
            Some(())
        };
        const PX: f64 = 0.1;
        const RAD: f64 = 1e-4;
        const M: f64 = 1e-3;
        add(
            self.meets(drone, Pixel::new(p.u + PX, p.v), level),
            PX,
            doubt.pixel,
        )?;
        add(
            self.meets(drone, Pixel::new(p.u, p.v + PX), level),
            PX,
            doubt.pixel,
        )?;
        for turn in [Rot3::from_rpy(RAD, 0.0, 0.0), Rot3::from_rpy(0.0, RAD, 0.0)] {
            let tilted = Pose::new(drone.position, drone.rotation.then(&turn));
            add(self.meets(&tilted, p, level), RAD, doubt.tilt)?;
        }
        let higher = Pose::new(drone.position + Vec3::new(0.0, 0.0, M), drone.rotation);
        add(self.meets(&higher, p, level), M, doubt.height)?;
        covariance[0] += doubt.place.powi(2);
        covariance[2] += doubt.place.powi(2);
        Some(Ground { at, covariance })
    }

    /// Where a flat square of `side` metres lies, from its four corners in the picture
    /// (its own top left, then clockwise) and the drone's turn: no height needed, as its
    /// size in the picture says how far it is.
    #[must_use]
    pub fn flat_square(&self, turn: &Rot3, corners: &[Pixel; 4], side: f64) -> Option<Square> {
        // Each corner's sight line where it is one metre under the camera.
        let mut q = [Vec3::ZERO; 4];
        for (q, &c) in q.iter_mut().zip(corners) {
            let ray = turn.apply(self.sight(c));
            if -ray.z / ray.length() <= LEAST_DOWN {
                return None;
            }
            *q = ray * (1.0 / -ray.z);
        }
        let edge = |i: usize| q[(i + 1) % 4] - q[i];
        let mean = (0..4).map(|i| edge(i).length()).sum::<f64>() / 4.0;
        let under = side / mean;
        if !under.is_finite() {
            return None;
        }
        let middle = (q[0] + q[1] + q[2] + q[3]) * 0.25;
        // Its right, from its top and bottom edges; its up is a quarter turn left of that.
        let right = edge(0) - edge(2);
        let up = edge(3) - edge(1);
        let yaw = (right.x + up.y).atan2(up.x - right.y);
        // How far the corners are from a true square, over its side.
        let (sin, cos) = yaw.sin_cos();
        let misfit = [[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5]]
            .iter()
            .zip(&q)
            .map(|(&[ahead, left], q)| {
                let ideal =
                    Vec3::new(cos * ahead - sin * left, sin * ahead + cos * left, 0.0) * mean;
                (*q - middle - ideal).length() / mean
            })
            .fold(0.0, f64::max);
        let camera = turn.apply(self.mount.position);
        Some(Square {
            from_drone: camera + middle * under,
            yaw,
            misfit,
        })
    }
}

/// A flat square as seen: where from the drone, and how turned.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Square {
    /// m: its middle from the drone's `base_link`, along the map's axes (z down is -).
    pub from_drone: Vec3,
    /// rad: which way its top points, in the map.
    pub yaw: f64,
    /// Its worst corner's distance from a true square's, over its side: 0 is perfect. A big
    /// one means it isn't flat, isn't our square, or the tilt is wrong.
    pub misfit: f64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::math::wrap;

    const RIG: &str = include_str!("../../../../aav_sim_models/robots/quad/cameras.yaml");

    /// The number after `key:` in the rig's file.
    fn of(key: &str) -> f64 {
        RIG.lines()
            .find_map(|l| l.trim().strip_prefix(key)?.split_whitespace().next())
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| panic!("no {key} in cameras.yaml"))
    }

    #[test]
    fn the_camera_is_the_one_ravensim_draws() {
        let eye = Eye::under_the_quad();
        assert_eq!(eye.width as f64, of("width:"));
        assert_eq!(eye.height as f64, of("height:"));
        assert_eq!(eye.focal, of("focal_px:"));
        let list = |v: [f64; 3]| format!("[{:?}, {:?}, {:?}]", v[0], v[1], v[2]);
        let p = eye.mount.position;
        assert!(RIG.contains(&format!("mount_xyz: {}", list([p.x, p.y, p.z]))));
        let down = std::f64::consts::FRAC_PI_2;
        assert!(RIG.contains(&format!("mount_rpy: {}", list([0.0, down, 0.0]))));
    }

    fn drone(x: f64, y: f64, z: f64, rpy: [f64; 3]) -> Pose {
        Pose::from_xyz_rpy([x, y, z], rpy)
    }

    #[test]
    fn level_the_middle_of_the_picture_is_straight_under_and_its_top_is_ahead() {
        let eye = Eye::under_the_quad();
        let d = drone(3.0, 4.0, 10.0, [0.0; 3]);
        let mid = eye.meets(&d, Pixel::new(320.0, 240.0), 0.0).expect("down");
        assert!((mid - Vec3::new(3.0, 4.0, 0.0)).length() < 1e-9);
        let top = eye.meets(&d, Pixel::new(320.0, 0.0), 0.0).expect("down");
        assert!(top.x > 8.0 && (top.y - 4.0).abs() < 1e-9, "{top:?}");
        let right = eye.meets(&d, Pixel::new(640.0, 240.0), 0.0).expect("down");
        assert!(right.y < -3.0, "{right:?}");
    }

    #[test]
    fn a_tilt_not_taken_out_is_1_8_m_at_10_m_and_10_degrees() {
        let eye = Eye {
            mount: Pose::from_xyz_rpy([0.0; 3], [0.0, std::f64::consts::FRAC_PI_2, 0.0]),
            ..Eye::under_the_quad()
        };
        let tilted = drone(0.0, 0.0, 10.0, [0.0, 10f64.to_radians(), 0.0]);
        let seen = eye.project(&tilted, Vec3::ZERO).expect("in front");
        let level = drone(0.0, 0.0, 10.0, [0.0; 3]);
        let wrong = eye.meets(&level, seen, 0.0).expect("down");
        assert!((wrong.length() - 1.76).abs() < 0.02, "{wrong:?}");
        let right = eye.meets(&tilted, seen, 0.0).expect("down");
        assert!(right.length() < 1e-9, "{right:?}");
    }

    #[test]
    fn there_and_back_from_any_pose() {
        let eye = Eye::under_the_quad();
        for (roll, pitch, yaw) in [(0.2, -0.1, 1.0), (-0.3, 0.3, -2.5), (0.0, 0.4, 3.0)] {
            let d = drone(-5.0, 7.0, 8.0, [roll, pitch, yaw]);
            for at in [Vec3::new(-5.0, 7.0, 0.0), Vec3::new(-3.0, 8.0, 0.0)] {
                let p = eye.project(&d, at).expect("in front");
                let back = eye.meets(&d, p, 0.0).expect("down");
                assert!((back - at).length() < 1e-9, "{back:?} for {at:?}");
            }
        }
    }

    #[test]
    fn a_sight_line_near_the_horizon_says_nothing() {
        let eye = Eye::under_the_quad();
        let d = drone(0.0, 0.0, 10.0, [0.0, -1.2, 0.0]);
        assert_eq!(eye.meets(&d, Pixel::new(320.0, 0.0), 0.0), None);
        assert_eq!(
            eye.meets(
                &drone(0.0, 0.0, -1.0, [0.0; 3]),
                Pixel::new(320.0, 240.0),
                0.0
            ),
            None
        );
    }

    /// The doubt it says is the spread it has: 4,000 noisy looks.
    #[test]
    fn its_doubt_is_honest() {
        let eye = Eye::under_the_quad();
        let doubt = Doubt::default();
        let truth = [0.15, -0.1, 0.7];
        let d = drone(0.0, 0.0, 12.0, truth);
        let p = Pixel::new(500.0, 100.0);
        let g = eye.ground(&d, p, 0.0, &doubt).expect("down");
        let mut noise = crate::draw::Noise::new(5);
        let n = 4000;
        let (mut sx, mut sy) = (0.0, 0.0);
        for _ in 0..n {
            let mut e = || noise.normal();
            let place = Vec3::new(
                e() * doubt.place,
                e() * doubt.place,
                12.0 + e() * doubt.height,
            );
            let turn = d
                .rotation
                .then(&Rot3::from_rpy(e() * doubt.tilt, e() * doubt.tilt, 0.0));
            let px = Pixel::new(p.u + e() * doubt.pixel, p.v + e() * doubt.pixel);
            let at = eye.meets(&Pose::new(place, turn), px, 0.0).expect("down");
            sx += (at.x - g.at.x).powi(2);
            sy += (at.y - g.at.y).powi(2);
        }
        let n = f64::from(n);
        assert!((sx / n / g.covariance[0] - 1.0).abs() < 0.1, "{sx} {g:?}");
        assert!((sy / n / g.covariance[2] - 1.0).abs() < 0.1, "{sy} {g:?}");
        assert!(g.sigma() > 0.3 && g.sigma() < 0.6, "{}", g.sigma());
    }

    #[test]
    fn higher_up_is_less_sure() {
        let eye = Eye::under_the_quad();
        let sigma = |z| {
            eye.ground(
                &drone(0.0, 0.0, z, [0.0; 3]),
                Pixel::new(500.0, 240.0),
                0.0,
                &Doubt::default(),
            )
            .expect("down")
            .sigma()
        };
        assert!(sigma(40.0) > 1.5 * sigma(5.0));
    }

    #[test]
    fn a_square_gives_its_place_its_turn_and_no_misfit() {
        let eye = Eye::under_the_quad();
        for yaw in [0.0, 0.4, 1.9, -2.8, 3.1] {
            let d = drone(2.0, -1.0, 6.0, [0.12, -0.2, 0.9]);
            let middle = Vec3::new(2.5, -0.5, 0.0);
            let turn = Rot3::from_yaw(yaw);
            let corner = |ahead: f64, left: f64| {
                let at = middle + turn.apply(Vec3::new(ahead * 0.4, left * 0.4, 0.0));
                eye.project(&d, at).expect("in front")
            };
            let corners = [
                corner(1.0, 1.0),
                corner(1.0, -1.0),
                corner(-1.0, -1.0),
                corner(-1.0, 1.0),
            ];
            let s = eye.flat_square(&d.rotation, &corners, 0.8).expect("seen");
            assert!(
                (s.from_drone - (middle - d.position)).length() < 1e-9,
                "{s:?}"
            );
            assert!(wrap(s.yaw - yaw).abs() < 1e-9, "{} for {yaw}", s.yaw);
            assert!(s.misfit < 1e-9, "{}", s.misfit);
            // Read as if the drone were level: not a square any more, and it says so.
            let level = eye.flat_square(&Rot3::from_yaw(0.9), &corners, 0.8);
            assert!(level.expect("seen").misfit > 0.01);
        }
    }
}

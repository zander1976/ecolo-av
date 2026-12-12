//! The GPS's measured noise (`sensor_noise:=measured`, physics and sensor parts, step 2;
//! `docs/designs/2026-12-06_physics-and-sensor-parts.md`, section 6).
//!
//! ```text
//!   sky:       16 rays from the antenna (8 directions x 25°, 50°), 200 m, into the scene
//!              f = the fraction that hit a building (or a tree, a wall...)
//!   drift:     Gauss-Markov, east and north each (sigma 1 m, tau 300 s)
//!   shared:    with one sky (W2, GpsNoise::share): part of the drift is the other virtual
//!              cars' too (noise.rs SharedDrift); the own part shrinks, the whole stays
//!   white:     each fix, white * (1 + cov_gain f): fewer satellites, a worse fix
//!   multipath: in at f >= 0.5, out at f < 0.375. While in, a jump starts at 0.1 a
//!              second: 2-8 m, away from the blocked sky, held 2-20 s; the fix moves
//!              onto it and back off over `settle` s (a receiver's own filter)
//!   dropout:   in at f >= 0.75, out at f < 0.625: no fix
//!   sigma:     horizontal = hypot(white * (1 + cov_gain f), drift sigma) + |the jump now|
//! ```
//!
//! The buildings are the ones the simulator already knows: the world's scene, the same
//! triangles the lidar's rays hit. The numbers come from `aav_description`'s
//! `config/sensors/zed_f9r.yaml` (every one a GUESS until an RTK drive), overridden by the
//! car file's component (`noise:`), then by a `gps_model.<key>:=` switch typed by hand.

use crate::geo::Geodetic;
use crate::math::Vec3;
use crate::noise::{GaussMarkov, Noise, SharedDrift, SkyRefusal, SkySeed};
use crate::scene::{Ray, Scene};

/// A switch that turns on at one level and off only below a lower one, so a value sitting
/// on the edge doesn't flicker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hysteresis {
    /// On at this fraction of blocked sky or more.
    pub enter: f64,
    /// Off again below this.
    pub leave: f64,
}

impl Hysteresis {
    /// Never on.
    pub const OFF: Hysteresis = Hysteresis {
        enter: f64::INFINITY,
        leave: f64::INFINITY,
    };

    /// Whether it is on now, having been `was`, at `f`.
    #[must_use]
    pub fn next(&self, was: bool, f: f64) -> bool {
        if was {
            f >= self.leave
        } else {
            f >= self.enter
        }
    }
}

/// The sky the antenna looks at: rays all round, at a few elevations.
#[derive(Debug, Clone, PartialEq)]
pub struct Sky {
    /// How many directions, evenly round from north (8: every 45°). 0: no rays, open sky.
    pub azimuths: usize,
    /// rad above the horizon, each direction's rays.
    pub elevations: Vec<f64>,
    /// m: a ray's reach.
    pub length: f64,
}

impl Sky {
    /// No rays: the sky is always open.
    #[must_use]
    pub fn open() -> Sky {
        Sky {
            azimuths: 0,
            elevations: Vec::new(),
            length: 0.0,
        }
    }

    /// Each ray's direction, a unit vector in the world (x east, y north, z up).
    pub fn directions(&self) -> impl Iterator<Item = Vec3> + '_ {
        let n = self.azimuths;
        (0..n).flat_map(move |i| {
            // Clockwise from north, as a compass.
            let azimuth = std::f64::consts::TAU * i as f64 / n as f64;
            let (sa, ca) = (libm::sin(azimuth), libm::cos(azimuth));
            self.elevations.iter().map(move |&e| {
                let (se, ce) = (libm::sin(e), libm::cos(e));
                Vec3::new(sa * ce, ca * ce, se)
            })
        })
    }

    /// What the antenna at `antenna` (world, m) sees of the sky in `scene`.
    #[must_use]
    pub fn look(&self, scene: &Scene, antenna: Vec3) -> SkyView {
        let (mut rays, mut blocked) = (0_usize, 0_usize);
        let mut toward = (0.0, 0.0);
        for direction in self.directions() {
            rays += 1;
            let ray = Ray {
                origin: antenna,
                direction,
            };
            if scene.cast(&ray, self.length).is_some() {
                blocked += 1;
                toward.0 += direction.x;
                toward.1 += direction.y;
            }
        }
        if rays == 0 {
            return SkyView::OPEN;
        }
        SkyView {
            blocked: blocked as f64 / rays as f64,
            toward: if blocked > 0 {
                (toward.0 / blocked as f64, toward.1 / blocked as f64)
            } else {
                (0.0, 0.0)
            },
        }
    }
}

/// How much of the sky the buildings hide, and on which side.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkyView {
    /// The fraction of rays that hit something: 0 open, 1 boxed in.
    pub blocked: f64,
    /// The mean horizontal direction of the blocked rays (east, north): near 0 when they
    /// block both sides alike (a street between two buildings).
    pub toward: (f64, f64),
}

impl SkyView {
    /// Nothing in the way.
    pub const OPEN: SkyView = SkyView {
        blocked: 0.0,
        toward: (0.0, 0.0),
    };
}

/// Multipath: the fix jumps near buildings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Multipath {
    /// When it can happen (the fraction of blocked sky).
    pub band: Hysteresis,
    /// Jumps a second while in, one at a time (0: none).
    pub rate: f64,
    /// m: a jump's size, uniform between these.
    pub size: (f64, f64),
    /// s: how long it is held, uniform between these.
    pub hold: (f64, f64),
    /// s: the time constant the fix moves onto a jump and back off with (0: at once).
    pub settle: f64,
}

impl Multipath {
    /// Never.
    pub const OFF: Multipath = Multipath {
        band: Hysteresis::OFF,
        rate: 0.0,
        size: (0.0, 0.0),
        hold: (0.0, 0.0),
        settle: 0.0,
    };
}

/// A GPS type's noise: one sensor model file (`zed_f9r.yaml`).
#[derive(Debug, Clone, PartialEq)]
pub struct GpsModel {
    /// m, 1 sigma, each fix, east and north each, under an open sky.
    pub white: f64,
    /// m, 1 sigma, each fix, up, under an open sky.
    pub vertical_white: f64,
    /// m: the slow wander's settled spread, east and north each (0: none).
    pub drift_sigma: f64,
    /// s: how long the wander remembers.
    pub drift_tau: f64,
    /// The rays that find the buildings.
    pub sky: Sky,
    /// Jumps near buildings.
    pub multipath: Multipath,
    /// No fix under deep cover.
    pub dropout: Hysteresis,
    /// How much the white noise (and its sigma) grows with the blocked sky: x (1 + gain f).
    pub cov_gain: f64,
}

impl Default for GpsModel {
    /// A perfect GPS: no noise, no rays (`gps_part:=world`).
    fn default() -> Self {
        Self {
            white: 0.0,
            vertical_white: 0.0,
            drift_sigma: 0.0,
            drift_tau: 0.0,
            sky: Sky::open(),
            multipath: Multipath::OFF,
            dropout: Hysteresis::OFF,
            cov_gain: 0.0,
        }
    }
}

/// The GPS slot's component: its model, how often it fixes, its own seed. Its mount is
/// `vehicle.yaml`'s `gps_link`; `mount_error` is where the antenna really sits against it.
#[derive(Debug, Clone, PartialEq)]
pub struct GpsComponent {
    /// Its noise.
    pub model: GpsModel,
    /// Hz (the car's receiver: 5).
    pub rate: f64,
    /// Its own seed, mixed with the run's and the slot's name.
    pub seed: u64,
    /// m, in `base_link`: where the antenna really is against `gps_link`.
    pub mount_error: Vec3,
}

impl Default for GpsComponent {
    fn default() -> Self {
        Self {
            model: GpsModel::default(),
            rate: 5.0,
            seed: 12,
            mount_error: Vec3::default(),
        }
    }
}

/// Whether the receiver has a fix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixStatus {
    /// A fix (`NavSatStatus.STATUS_FIX`).
    Fix,
    /// Too little sky: no fix (`STATUS_NO_FIX`).
    NoFix,
}

/// One reading's error and what the receiver says of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsError {
    /// m, east, north, up: what the fix is off by.
    pub offset: Vec3,
    /// Fix or no fix.
    pub status: FixStatus,
    /// m, 1 sigma, east and north each: what the receiver says it is good to.
    pub horizontal_sigma: f64,
    /// m, 1 sigma, up.
    pub vertical_sigma: f64,
    /// The fraction of the sky blocked.
    pub blocked: f64,
}

/// A measured fix, as the simulator publishes it (`sensor_noise:=measured`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsFix {
    /// Where the receiver says the antenna is.
    pub position: Geodetic,
    /// Fix or no fix.
    pub status: FixStatus,
    /// m, 1 sigma, east and north each.
    pub horizontal_sigma: f64,
    /// m, 1 sigma, up.
    pub vertical_sigma: f64,
    /// The fraction of the sky blocked (for logs and checks).
    pub blocked: f64,
}

/// A jump being held.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Jump {
    /// m, east and north: where the fix is pulled to.
    target: (f64, f64),
    /// s left.
    left: f64,
}

/// A running GPS's noise: its drift, its jump, its switches, its own stream.
#[derive(Debug, Clone)]
pub struct GpsNoise {
    model: GpsModel,
    noise: Noise,
    east: GaussMarkov,
    north: GaussMarkov,
    in_multipath: bool,
    no_fix: bool,
    jump: Option<Jump>,
    /// m, east and north: where the fix is now, moving onto the jump (or back to 0).
    pulled: (f64, f64),
    /// m, east and north each: the whole drift's spread, for the sigma it reports (the
    /// model's, unless a shared sky's part is larger).
    drift_sigma: f64,
    /// The drift shared with the other virtual cars (W2), if a sky came before the first fix.
    shared: Option<Shared>,
    /// Whether it has read a fix: a sky then comes too late.
    has_read: bool,
}

/// The shared drift and the wall clock of the next reading.
#[derive(Debug, Clone)]
struct Shared {
    drift: SharedDrift,
    /// s, Unix time.
    wall: f64,
}

impl GpsNoise {
    /// The noise for one run. The drift starts settled (drawn from its spread, east then
    /// north), as a receiver that has been on a while.
    #[must_use]
    pub fn new(model: GpsModel, mut noise: Noise) -> Self {
        let mut east = GaussMarkov::new(model.drift_sigma, model.drift_tau);
        let mut north = east;
        if east.is_on() {
            east.value = noise.gauss(model.drift_sigma);
            north.value = noise.gauss(model.drift_sigma);
        }
        Self {
            drift_sigma: model.drift_sigma,
            model,
            noise,
            east,
            north,
            in_multipath: false,
            no_fix: false,
            jump: None,
            pulled: (0.0, 0.0),
            shared: None,
            has_read: false,
        }
    }

    /// Share the drift with the other virtual cars under one sky (W2): its first reading
    /// is at `wall` (s, Unix time), each next one `dt` later. The shared part's spread is
    /// `sigma √shared`; this receiver's own drift shrinks to `√(max(0, d² − sigma² shared))`,
    /// `d` its model's `drift_sigma`, so its whole drift stays `d` (two receiver models can
    /// share one sky). Its own stream and its order are untouched: the own drift's values
    /// are only scaled down. Refused after the first fix (the fix would jump), and for a
    /// GPS with no drift.
    ///
    /// # Errors
    ///
    /// [`SkyRefusal::AfterFirstFix`], [`SkyRefusal::NoDrift`], or a sky out of range.
    pub fn share(&mut self, sky: &SkySeed, wall: f64) -> Result<(), SkyRefusal> {
        let sky = sky.check()?;
        if self.has_read {
            return Err(SkyRefusal::AfterFirstFix);
        }
        if !self.east.is_on() {
            return Err(SkyRefusal::NoDrift);
        }
        let d = self.model.drift_sigma;
        let shared = sky.shared_sigma();
        let own = libm::sqrt((d * d - shared * shared).max(0.0));
        for axis in [&mut self.east, &mut self.north] {
            axis.value *= own / d;
            axis.sigma = own;
        }
        self.drift_sigma = libm::hypot(own, shared);
        self.shared = Some(Shared {
            drift: SharedDrift::new(&sky),
            wall,
        });
        Ok(())
    }

    /// Whether it shares a sky's drift.
    #[must_use]
    pub fn is_shared(&self) -> bool {
        self.shared.is_some()
    }

    /// The model it runs.
    #[must_use]
    pub fn model(&self) -> &GpsModel {
        &self.model
    }

    /// The next reading, `dt` s after the last (above 0), under `sky`.
    ///
    /// The numbers are drawn in a fixed order each time, so the same seed and the same
    /// skies give the same stream: drift east, north; a jump's start (only while in
    /// multipath with none held) and, if it starts, its size, hold and (both sides
    /// blocked alike) direction; white east, north, up.
    pub fn read(&mut self, sky: SkyView, dt: f64) -> GpsError {
        self.has_read = true;
        let f = sky.blocked;
        let m = self.model.multipath;
        self.in_multipath = m.band.next(self.in_multipath, f);
        self.no_fix = self.model.dropout.next(self.no_fix, f);
        let mut drift = (
            self.east.step(dt, &mut self.noise),
            self.north.step(dt, &mut self.noise),
        );
        // The shared sky's part has its own stream: the own one's order stays as it was.
        if let Some(shared) = self.shared.as_mut() {
            let (east, north) = shared.drift.at(shared.wall);
            shared.wall += dt;
            drift = (drift.0 + east, drift.1 + north);
        }
        self.jump = match self.jump {
            Some(j) if self.in_multipath && j.left > dt => Some(Jump {
                left: j.left - dt,
                ..j
            }),
            Some(_) => None,
            None if self.in_multipath && m.rate > 0.0 => {
                let starts = self.noise.uniform() < 1.0 - libm::exp(-m.rate * dt);
                starts.then(|| self.start_jump(sky))
            }
            None => None,
        };
        let target = self.jump.map_or((0.0, 0.0), |j| j.target);
        let k = if m.settle > 0.0 {
            1.0 - libm::exp(-dt / m.settle)
        } else {
            1.0
        };
        self.pulled = (
            self.pulled.0 + (target.0 - self.pulled.0) * k,
            self.pulled.1 + (target.1 - self.pulled.1) * k,
        );
        let worse = 1.0 + self.model.cov_gain * f;
        let (white, vertical) = (self.model.white * worse, self.model.vertical_white * worse);
        let offset = Vec3::new(
            drift.0 + self.pulled.0 + self.noise.gauss(white),
            drift.1 + self.pulled.1 + self.noise.gauss(white),
            self.noise.gauss(vertical),
        );
        let pulled = libm::hypot(self.pulled.0, self.pulled.1);
        GpsError {
            offset,
            status: if self.no_fix {
                FixStatus::NoFix
            } else {
                FixStatus::Fix
            },
            horizontal_sigma: libm::hypot(white, self.drift_sigma) + pulled,
            vertical_sigma: vertical,
            blocked: f,
        }
    }

    /// A new jump: its size and hold, away from the blocked sky (or any way, when the
    /// buildings stand on both sides alike).
    fn start_jump(&mut self, sky: SkyView) -> Jump {
        let m = self.model.multipath;
        let between = |n: &mut Noise, (lo, hi): (f64, f64)| lo + (hi - lo) * n.uniform();
        let size = between(&mut self.noise, m.size);
        let left = between(&mut self.noise, m.hold);
        let (x, y) = sky.toward;
        let away = libm::hypot(x, y);
        let (east, north) = if away > 0.1 {
            (-x / away, -y / away)
        } else {
            let angle = std::f64::consts::TAU * self.noise.uniform();
            (libm::cos(angle), libm::sin(angle))
        };
        Jump {
            target: (east * size, north * size),
            left,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Pose;
    use crate::scene::Mesh;

    /// zed_f9r.yaml's GUESS numbers.
    fn zed_f9r() -> GpsModel {
        GpsModel {
            white: 0.3,
            vertical_white: 0.6,
            drift_sigma: 1.0,
            drift_tau: 300.0,
            sky: Sky {
                azimuths: 8,
                elevations: vec![25_f64.to_radians(), 50_f64.to_radians()],
                length: 200.0,
            },
            multipath: Multipath {
                band: Hysteresis {
                    enter: 0.5,
                    leave: 0.375,
                },
                rate: 0.1,
                size: (2.0, 8.0),
                hold: (2.0, 20.0),
                settle: 1.0,
            },
            dropout: Hysteresis {
                enter: 0.75,
                leave: 0.625,
            },
            cov_gain: 4.0,
        }
    }

    fn run(model: GpsModel, seed: u64, sky: SkyView, fixes: usize) -> Vec<GpsError> {
        let mut gps = GpsNoise::new(model, Noise::portable(seed));
        (0..fixes).map(|_| gps.read(sky, 0.2)).collect()
    }

    #[test]
    fn the_hysteresis_holds_its_side_of_the_edge() {
        let h = Hysteresis {
            enter: 0.5,
            leave: 0.375,
        };
        assert!(!h.next(false, 0.4375));
        assert!(h.next(false, 0.5));
        assert!(h.next(true, 0.4375), "in stays in above leave");
        assert!(!h.next(true, 0.3125));
        assert!(!Hysteresis::OFF.next(false, 1.0));
    }

    #[test]
    fn sixteen_rays_round_the_sky() {
        let sky = zed_f9r().sky;
        let rays: Vec<Vec3> = sky.directions().collect();
        assert_eq!(rays.len(), 16);
        assert!(rays.iter().all(|r| (r.length() - 1.0).abs() < 1e-12));
        // The first is north, low.
        assert!(rays[0].y > 0.9 && rays[0].x.abs() < 1e-12);
        assert!((rays[1].z - 50_f64.to_radians().sin()).abs() < 1e-12);
        // The third direction is east.
        assert!(rays[4].x > 0.9);
    }

    #[test]
    fn a_wall_to_the_north_blocks_half_and_points_north() {
        let mut scene = Scene::new(Vec::new());
        // A wall 10 m north, 200 m long, 40 m high: every north-ish ray hits it.
        scene.place(
            "wall",
            &Mesh::cuboid(Vec3::new(400.0, 1.0, 40.0)),
            &Pose::from_xyz_rpy([0.0, 10.0, 20.0], [0.0; 3]),
        );
        let view = zed_f9r().sky.look(&scene, Vec3::new(0.0, 0.0, 1.4));
        // North, north-east and north-west, both elevations: 6 of 16; east and west run
        // along it.
        assert_eq!(view.blocked, 6.0 / 16.0);
        assert!(view.toward.1 > 0.5 && view.toward.0.abs() < 1e-9);
        assert_eq!(
            zed_f9r().sky.look(&Scene::new(Vec::new()), Vec3::default()),
            SkyView::OPEN
        );
        assert_eq!(
            Sky::open().look(&scene, Vec3::new(0.0, 0.0, 1.4)),
            SkyView::OPEN
        );
    }

    #[test]
    fn open_sky_drift_wanders_a_metre_over_minutes() {
        // 40 runs x 1 hour: the spread 1 m +- 20 %; the memory 300 s +- 30 %.
        let fixes = 18_000;
        let (mut var, mut lagged, mut n) = (0.0, 0.0, 0.0);
        let lag = (300.0 / 0.2) as usize;
        for seed in 0..40 {
            let model = GpsModel {
                white: 0.0,
                ..zed_f9r()
            };
            let east: Vec<f64> = run(model, seed, SkyView::OPEN, fixes)
                .iter()
                .map(|e| e.offset.x)
                .collect();
            var += east.iter().map(|x| x * x).sum::<f64>();
            n += east.len() as f64;
            lagged += east
                .iter()
                .zip(&east[lag..])
                .map(|(a, b)| a * b)
                .sum::<f64>()
                / (east.len() - lag) as f64;
        }
        let sigma = (var / n).sqrt();
        assert!((sigma - 1.0).abs() < 0.2, "drift spread {sigma}");
        // The correlation one tau apart is exp(-1): tau = -lag dt / ln(c).
        let c = lagged / 40.0 / (var / n);
        let tau = -(lag as f64 * 0.2) / c.ln();
        assert!((tau - 300.0).abs() < 90.0, "drift tau {tau}");
        // Under an open sky the sigma says white and drift, nothing more.
        let first = run(zed_f9r(), 1, SkyView::OPEN, 1)[0];
        assert!((first.horizontal_sigma - 0.3_f64.hypot(1.0)).abs() < 1e-12);
        assert_eq!(first.status, FixStatus::Fix);
    }

    #[test]
    fn half_the_sky_blocked_jumps_away_from_the_wall() {
        // Blocked to the north: jumps of 2-8 m, to the south.
        let sky = SkyView {
            blocked: 0.5,
            toward: (0.0, 0.8),
        };
        let model = GpsModel {
            white: 0.0,
            drift_sigma: 0.0,
            ..zed_f9r()
        };
        let errors = run(model, 3, sky, 30_000);
        let most = errors
            .iter()
            .map(|e| e.offset.x.hypot(e.offset.y))
            .fold(0.0, f64::max);
        assert!((2.0..=8.0).contains(&most), "largest jump {most}");
        assert!(errors.iter().all(|e| e.offset.y <= 1e-12));
        assert!(errors.iter().all(|e| e.offset.x.abs() < 1e-9));
        // Held a while, so some fixes sit off, and the sigma says so.
        let off = errors.iter().filter(|e| e.offset.y < -1.0).count();
        assert!(off > 3000 && off < 27_000, "{off} fixes off");
        assert!(errors
            .iter()
            .all(|e| (e.horizontal_sigma - e.offset.y.abs()).abs() < 1e-9));
        assert!(errors.iter().all(|e| e.status == FixStatus::Fix));
    }

    #[test]
    fn a_jump_moves_on_over_settle_not_in_one_fix() {
        let sky = SkyView {
            blocked: 0.5,
            toward: (1.0, 0.0),
        };
        let model = GpsModel {
            white: 0.0,
            drift_sigma: 0.0,
            ..zed_f9r()
        };
        let errors = run(model, 5, sky, 30_000);
        let biggest_step = errors
            .windows(2)
            .map(|w| (w[1].offset.x - w[0].offset.x).abs())
            .fold(0.0, f64::max);
        // 8 m at most, 1 s settle, 0.2 s a fix: 8 (1 - e^-0.2) = 1.45 m.
        assert!(biggest_step < 1.5, "a step of {biggest_step} m in one fix");
    }

    #[test]
    fn both_sides_blocked_jumps_any_way() {
        let sky = SkyView {
            blocked: 0.625,
            toward: (0.0, 0.0),
        };
        let model = GpsModel {
            white: 0.0,
            drift_sigma: 0.0,
            ..zed_f9r()
        };
        let errors = run(model, 7, sky, 30_000);
        assert!(errors.iter().any(|e| e.offset.x > 1.0));
        assert!(errors.iter().any(|e| e.offset.x < -1.0));
    }

    #[test]
    fn boxed_in_there_is_no_fix_and_the_way_out_has_hysteresis() {
        let mut gps = GpsNoise::new(zed_f9r(), Noise::portable(9));
        let at = |blocked| SkyView {
            blocked,
            toward: (0.0, 0.0),
        };
        assert_eq!(gps.read(at(0.6875), 0.2).status, FixStatus::Fix);
        assert_eq!(gps.read(at(0.75), 0.2).status, FixStatus::NoFix);
        assert_eq!(gps.read(at(0.6875), 0.2).status, FixStatus::NoFix);
        assert_eq!(gps.read(at(0.625), 0.2).status, FixStatus::NoFix);
        assert_eq!(gps.read(at(0.5625), 0.2).status, FixStatus::Fix);
        // Sitting at the edge, 0.5 blocked: once in, multipath doesn't flicker out.
        let mut flips = 0;
        let mut was = false;
        let mut gps = GpsNoise::new(zed_f9r(), Noise::portable(10));
        for _ in 0..100 {
            gps.read(at(0.5), 0.2);
            flips += usize::from(gps.in_multipath != was);
            was = gps.in_multipath;
        }
        assert_eq!(flips, 1);
    }

    #[test]
    fn the_white_and_its_sigma_grow_with_the_blocked_sky() {
        let model = GpsModel {
            drift_sigma: 0.0,
            multipath: Multipath::OFF,
            ..zed_f9r()
        };
        let spread = |blocked: f64| {
            let sky = SkyView {
                blocked,
                toward: (0.0, 0.0),
            };
            let e = run(model.clone(), 11, sky, 20_000);
            let var = e.iter().map(|e| e.offset.x.powi(2)).sum::<f64>() / e.len() as f64;
            (var.sqrt(), e[0].horizontal_sigma)
        };
        let (open, open_sigma) = spread(0.0);
        let (half, half_sigma) = spread(0.5);
        assert!((open - 0.3).abs() < 0.02, "{open}");
        assert!((half - 0.9).abs() < 0.05, "{half}");
        assert!((open_sigma - 0.3).abs() < 1e-12 && (half_sigma - 0.9).abs() < 1e-12);
    }

    #[test]
    fn the_same_seed_the_same_stream_and_a_perfect_gps_reads_nothing() {
        let sky = SkyView {
            blocked: 0.5,
            toward: (0.3, 0.3),
        };
        assert_eq!(run(zed_f9r(), 4, sky, 500), run(zed_f9r(), 4, sky, 500));
        assert_ne!(run(zed_f9r(), 4, sky, 50), run(zed_f9r(), 5, sky, 50));
        let perfect = run(GpsModel::default(), 4, sky, 50);
        assert!(perfect.iter().all(|e| e.offset == Vec3::default()
            && e.horizontal_sigma == 0.0
            && e.status == FixStatus::Fix));
    }
}

//! A to B by counting the wheels alone (dead reckoning): no GPS, no map. The same drive
//! ([`crate::run`]) on `/localization/odom/local`, with the rules a guess that only grows
//! worse needs. No Python twin: written here first.
//!
//! ```text
//!            left                    B is asked from where the car stands:
//!              ^     B               `ahead` m in front, `left` m to its left (- right)
//!              |   .'
//!   car (0,0) >--.'---> ahead        it turns as it goes, then holds the line to B
//! ```
//!
//! | Rule | |
//! |---|---|
//! | B is ahead | beside or behind means a turn round, which spoils the count: [`Refused::Behind`] |
//! | Near | [`MAX_DISTANCE`]: each metre adds error |
//! | Slow, unless it is a simulator or the bench | [`speed_cap`] |
//! | The count must move as the wheels say | [`Steady`]: a restart or a jump stops the drive |
//! | A short way round | [`max_path`]: less than the point driver's, which may turn round |
//! | One driver in the slot | [`Rival`]: a script's command there stops it |

use std::fmt;

use crate::cli::ahead_of;
use crate::line::{wrap, Point, Pose};
use crate::rules::Kind;
use crate::{fmt_g, hypot};

/// m: refuse a B further than this.
pub const MAX_DISTANCE: f64 = 50.0;
/// m: B is at least this far in front of the rear axle.
pub const MIN_AHEAD: f64 = 1.0;
/// m/s: the most on anything that isn't a simulator or the bench.
pub const REAL_SPEED: f64 = 0.5;
/// m: the place may be this far from what the speed says, between two looks.
const JUMP: f64 = 0.3;
/// rad: the heading, the same.
const TURN_JUMP: f64 = 0.3;
/// 1/m: the sharpest a car turns, with room to spare (a 1 m radius).
const SHARPEST: f64 = 1.0;
/// s: a rival's command counts this long.
const RIVAL: f64 = 0.5;

/// Why a B is refused.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Refused {
    /// Its numbers aren't numbers.
    NotANumber,
    /// It isn't in front of the car (m ahead).
    Behind(f64),
    /// It is this far (m).
    TooFar(f64),
    /// Latitude and longitude: the wheels don't know them.
    Gps,
}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Refused::NotANumber => f.write_str("B is not a number"),
            Refused::Behind(ahead) => write!(
                f,
                "B is {ahead:.1} m ahead: by the wheels alone it must be at least {} m in front \
                 (turning round would spoil the count)",
                fmt_g(MIN_AHEAD)
            ),
            Refused::TooFar(d) => write!(
                f,
                "B is {d:.0} m away: at most {} m by the wheels alone, as the error only grows",
                fmt_g(MAX_DISTANCE)
            ),
            Refused::Gps => {
                f.write_str("by the wheels alone there is no GPS: say --ahead and --left")
            }
        }
    }
}

/// B in the odometry's own frame, from `ahead` and `left` of the car at `pose`.
///
/// # Errors
///
/// [`Refused`]: not in front, too far, or no number.
pub fn target(pose: &Pose, ahead: f64, left: f64) -> Result<Point, Refused> {
    if !(ahead.is_finite() && left.is_finite()) {
        return Err(Refused::NotANumber);
    }
    if ahead < MIN_AHEAD {
        return Err(Refused::Behind(ahead));
    }
    let distance = hypot(ahead, left);
    if distance > MAX_DISTANCE {
        return Err(Refused::TooFar(distance));
    }
    Ok(ahead_of((pose.x, pose.y, pose.yaw), ahead, left))
}

/// The most it may ask for (m/s) of the car `/system/source` says this is.
#[must_use]
pub fn speed_cap(kind: Kind) -> Option<f64> {
    match kind {
        Kind::Sim | Kind::Bench => None,
        Kind::Real | Kind::Stands | Kind::Replay | Kind::Unknown => Some(REAL_SPEED),
    }
}

/// m: the furthest it may drive to a B `distance` m off. From facing ahead, no way to a B in
/// front is longer than a half circle over it (π/2 times as far).
#[must_use]
pub fn max_path(distance: f64) -> f64 {
    1.6 * distance + 2.0
}

/// Whether the count moves as the wheels say: a restarted filter or a jump doesn't.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Steady {
    last: Option<(Pose, f64)>,
}

impl Steady {
    /// A new place at `t` (s) and the speed there (m/s). `Some`: it jumped this far (m).
    pub fn hears(&mut self, pose: Pose, speed: f64, t: f64) -> Option<f64> {
        let (was, at) = self.last.replace((pose, t))?;
        let far = speed.abs() * (t - at).max(0.0);
        let moved = hypot(pose.x - was.x, pose.y - was.y);
        // Twice what the speed says, as it may be speeding up between two looks.
        let turned = wrap(pose.yaw - was.yaw).abs();
        (moved > 2.0 * far + JUMP || turned > 2.0 * far * SHARPEST + TURN_JUMP).then_some(moved)
    }
}

/// Someone else's command in the slot this driver shares with the scripted driver: twist_mux
/// can't tell the two apart, so this driver gives way.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Rival {
    at: Option<f64>,
}

impl Rival {
    /// A command in the slot at `t` (s) that isn't ours.
    pub fn hears(&mut self, t: f64) {
        self.at = Some(t);
    }

    /// Whether they drive now.
    #[must_use]
    pub fn drives(&self, t: f64) -> bool {
        self.at.is_some_and(|at| t - at <= RIVAL)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use crate::line::{min_radius, to_car};
    use crate::rules::{Limits, Now, Stop};
    use crate::run::{plan, Caps, Halt, Run, Settings, Status};

    fn now() -> Now {
        Now {
            pose_age: Some(0.0),
            fix_age: None,
            estop: false,
            locked: false,
            kind: Kind::Sim,
            taken_over: false,
            lock_age: None,
        }
    }

    /// A car that does what it is told, its count `slip` times the truth.
    struct Car {
        true_pose: Pose,
        count: Pose,
        speed: f64,
        slip: f64,
    }

    impl Car {
        fn at(start: Pose, slip: f64) -> Self {
            Car {
                true_pose: Pose {
                    x: 0.0,
                    y: 0.0,
                    yaw: 0.0,
                },
                count: start,
                speed: 0.0,
                slip,
            }
        }

        fn step(&mut self, (v, k): (f64, f64), dt: f64) {
            self.speed += (v - self.speed).clamp(-1.5 * dt, 0.5 * dt);
            for (p, d) in [
                (&mut self.true_pose, self.speed * dt),
                (&mut self.count, self.slip * self.speed * dt),
            ] {
                p.x += d * p.yaw.cos();
                p.y += d * p.yaw.sin();
                p.yaw = wrap(p.yaw + d * k);
            }
        }
    }

    fn begin(car: &Car, ahead: f64, left: f64) -> Run {
        let s = Settings::default();
        let limits = Limits {
            require_gps: false,
            watchdog_timeout: 0.0,
            by_wheels: true,
            ..Limits::default()
        };
        let b = target(&car.count, ahead, left).expect("a B in front");
        let approach = plan(0.5, 0.0, 0.0, &Caps::default(), &s, None).expect("a plan");
        let radius = min_radius(1.57, 0.5).expect("a car");
        let mut run =
            Run::new(b, approach, s, limits, radius, &car.count, 0.0).expect("a corridor");
        run.limit_path(max_path(run.distance()));
        run
    }

    /// Drives it to its end: how it ended, and where B's asker sees the car.
    fn drive(start: Pose, ahead: f64, left: f64, slip: f64) -> (crate::run::Outcome, Pose) {
        let mut car = Car::at(start, slip);
        let mut run = begin(&car, ahead, left);
        let mut steady = Steady::default();
        let dt = 0.02;
        for i in 0..100_000_u32 {
            let t = f64::from(i) * dt;
            assert_eq!(steady.hears(car.count, car.speed, t), None, "no jump: {t}");
            let step = run.tick(t, &now(), &car.count, car.speed, false);
            if step.finished {
                return (run.outcome(&car.count, None, false, t), car.true_pose);
            }
            car.step(step.send.unwrap_or((0.0, 0.0)), dt);
        }
        panic!("it never ended");
    }

    #[test]
    fn straight_left_and_right_from_any_count() {
        for start in [
            Pose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            },
            Pose {
                x: -40.0,
                y: 7.0,
                yaw: 2.5,
            },
        ] {
            for (ahead, left) in [
                (10.0, 0.0),
                (10.0, 5.0),
                (10.0, -5.0),
                (8.0, 8.0),
                (30.0, 1.0),
            ] {
                let (end, at) = drive(start, ahead, left, 1.0);
                assert_eq!(end.status, Status::Succeeded, "{}", end.message);
                let off = hypot(at.x - ahead, at.y - left);
                assert!(
                    off < 0.3,
                    "({ahead}, {left}) from {start:?}: {off:.2} m off"
                );
            }
        }
    }

    #[test]
    fn a_wrong_wheel_size_is_a_wrong_place_it_cannot_know() {
        // 5 % too big a wheel: it is sure it is there, and stands 5 % short.
        let (end, at) = drive(
            Pose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            },
            20.0,
            0.0,
            1.05,
        );
        assert!(end.success);
        assert!((at.x - 20.0 / 1.05).abs() < 0.2, "{}", at.x);
    }

    #[test]
    fn behind_beside_too_far_and_no_number_are_refused() {
        let here = Pose {
            x: 3.0,
            y: 4.0,
            yaw: FRAC_PI_2,
        };
        assert_eq!(target(&here, -5.0, 0.0), Err(Refused::Behind(-5.0)));
        assert_eq!(target(&here, 0.0, 9.0), Err(Refused::Behind(0.0)));
        assert_eq!(
            target(&here, 50.0, 1.0),
            Err(Refused::TooFar(hypot(50.0, 1.0)))
        );
        assert_eq!(target(&here, f64::NAN, 1.0), Err(Refused::NotANumber));
        let b = target(&here, 10.0, 2.0).expect("in front");
        let (ahead, left) = to_car(&here, b);
        assert!((ahead - 10.0).abs() < 1e-9 && (left - 2.0).abs() < 1e-9);
    }

    #[test]
    fn a_restarted_or_jumping_count_is_seen_and_driving_is_not() {
        let at = |x: f64, yaw: f64| Pose { x, y: 0.0, yaw };
        let mut s = Steady::default();
        assert_eq!(s.hears(at(12.0, 0.0), 0.5, 0.0), None);
        assert_eq!(s.hears(at(12.01, 0.0), 0.5, 0.02), None);
        // The filter started again at 0.
        assert!(s.hears(at(0.0, 0.0), 0.5, 0.04).is_some_and(|m| m > 12.0));
        assert_eq!(s.hears(at(0.01, 0.0), 0.5, 0.06), None);
        // The heading alone.
        assert!(s.hears(at(0.02, 1.0), 0.5, 0.08).is_some());
        // Over the wrap is no jump; nor a late message at speed.
        let mut s = Steady::default();
        s.hears(at(0.0, PI - 0.01), 1.0, 0.0);
        assert_eq!(s.hears(at(0.02, -PI + 0.01), 1.0, 0.02), None);
        assert_eq!(s.hears(at(0.42, -PI + 0.01), 1.0, 0.42), None);
    }

    #[test]
    fn a_silent_count_stops_it() {
        let car = Car::at(
            Pose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            },
            1.0,
        );
        let mut run = begin(&car, 10.0, 3.0);
        assert!(run
            .tick(0.02, &now(), &car.count, 0.0, false)
            .stopped
            .is_none());
        let old = Now {
            pose_age: Some(0.6),
            ..now()
        };
        let step = run.tick(0.7, &old, &car.count, 0.0, false);
        assert_eq!(step.stopped, Some(Halt::Rule(Stop::StaleCount(0.6))));
        assert!(step.send.is_none());
        assert_eq!(
            run.tick(0.72, &old, &car.count, 0.0, false).send,
            Some((0.0, 0.0))
        );
    }

    #[test]
    fn it_never_wanders_further_than_the_way_can_be() {
        let car = Car::at(
            Pose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            },
            1.0,
        );
        let mut run = begin(&car, 5.0, 0.0);
        assert!((run.max_path() - 10.0).abs() < 1e-9);
        // The speed says it drives; the count stands still.
        let stopped = (1..2_000_u32).find_map(|i| {
            run.tick(f64::from(i) * 0.02, &now(), &car.count, 0.5, false)
                .stopped
        });
        assert!(matches!(stopped, Some(Halt::Path(..))), "{stopped:?}");
    }

    #[test]
    fn slow_unless_nothing_real_moves_and_it_gives_way() {
        assert_eq!(speed_cap(Kind::Sim), None);
        for kind in [Kind::Real, Kind::Stands, Kind::Unknown] {
            assert_eq!(speed_cap(kind), Some(REAL_SPEED));
        }
        let mut rival = Rival::default();
        assert!(!rival.drives(5.0));
        rival.hears(5.0);
        assert!(rival.drives(5.4) && !rival.drives(5.6));
    }
}

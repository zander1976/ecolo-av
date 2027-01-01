//! Can I see that nobody is there? A warning whose place my own lidar sees **past** fades; it
//! never goes (`docs/designs/2026-12-28_hints-between-vehicles.md`).
//!
//! ```text
//!  lidar ●───────────── a beam ──────────────▶ ✕ the road, or a wall, behind the place
//!         ╲            ╎ place ╎
//!          it went through where they would stand, under their waist, and met nobody
//! ```
//!
//! | The lidar | Then |
//! |---|---|
//! | beams went through **all** of where they could stand, and came back from behind it | it fades in [`FADES_IN`] |
//! | something stands in there | at once as strong as before |
//! | the way is blocked, or no beam came back | as strong as before in [`COMES_BACK_IN`] |
//!
//! A beam that never comes back proves nothing: dark clothes swallow it too. And somebody
//! lying down, or a child behind a low wall, is under these beams: so it fades, no more.

use crate::body::{Seconds, State};
use crate::hints::Warning;
use crate::telling::Planar;

/// Seen empty this long, a warning is at its faintest.
pub const FADES_IN: Seconds = Seconds(2.0);
/// Out of sight this long, it is as strong as before: somebody can have walked there.
pub const COMES_BACK_IN: Seconds = Seconds(1.0);
/// The share of its trust a place seen empty leaves a warning. A guess, never 0.
pub const LEFT: f64 = 0.25;
/// m above the road: lower hits are the road's own.
pub const FLOOR: f64 = 0.3;
/// m: a beam this low could miss a foot and hit the road just behind it: no proof.
const LOWEST: f64 = 0.15;
/// The share of its height a beam must pass under: one over somebody's head proves nothing.
const WAIST: f64 = 0.55;
/// m: the place is looked through in strips at most this wide, each with a beam of its own. Anybody
/// 0.3 m wide fills one, so even one who sends no beam back leaves a gap.
const STRIP: f64 = 0.15;
/// Sigmas of doubt about the place that must be empty.
const SIGMAS: f64 = 2.0;
/// m: a place less sure than this (its radius) can't be called empty.
const WIDEST: f64 = 4.0;
/// m: two looks at places this near are at one place.
const SAME_PLACE: f64 = 1.0;
/// s: no look for this long is a place out of sight.
const NO_LOOK: f64 = 0.5;

/// Where the lidar sits on the car (`vehicle.yaml`'s `lidar_link`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount {
    pub xyz: [f64; 3],
    turn: [[f64; 3]; 3],
}

impl Mount {
    /// From its place (m) and its roll, pitch and yaw (rad).
    #[must_use]
    pub fn new(xyz: [f64; 3], [roll, pitch, yaw]: [f64; 3]) -> Self {
        let ((sr, cr), (sp, cp), (sy, cy)) = (roll.sin_cos(), pitch.sin_cos(), yaw.sin_cos());
        Self {
            xyz,
            turn: [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
        }
    }

    /// A point of the lidar's as the car has it: from the lidar, but the car's way round.
    fn turned(&self, p: [f64; 3]) -> [f64; 3] {
        self.turn
            .map(|row| row.iter().zip(p).map(|(a, b)| a * b).sum())
    }
}

/// One turn of the lidar: every beam that came back, from the lidar, the car's way round.
#[derive(Clone, Debug)]
pub struct Sweep {
    beams: Vec<[f64; 3]>,
    /// m: the lidar on the car.
    from: [f64; 3],
}

/// What one turn says of a place.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Look {
    /// Beams went through all of it, and hit what is behind.
    Empty,
    /// Something stands there.
    Taken,
    /// Hidden, too far, or too unsure where: no answer.
    CantTell,
}

impl Sweep {
    /// The lidar's points (x, y, z in its own frame); those that are no number are beams that
    /// never came back.
    #[must_use]
    pub fn new(mount: &Mount, points: impl Iterator<Item = [f64; 3]>) -> Self {
        Self {
            beams: points
                .filter(|p| p.iter().all(|v| v.is_finite()))
                .map(|p| mount.turned(p))
                .collect(),
            from: mount.xyz,
        }
    }

    /// Whether `w` could stand where it is said to, the car being at `car` on the map, unsure
    /// of its own place by `sigma` (m) and `heading_sigma` (rad).
    #[must_use]
    pub fn look(&self, w: &Warning, car: &Planar, sigma: f64, heading_sigma: f64) -> Look {
        let (x, y) = self.place_of(&w.state, car);
        let far = x.hypot(y);
        let doubt = w.sigma.hypot(sigma).hypot(heading_sigma * far);
        let radius = w.size.length.max(w.size.width) / 2.0 + SIGMAS * doubt;
        // `>=` the other way round would let a NaN through.
        if !(radius <= WIDEST && far > radius) {
            return Look::CantTell;
        }
        let waist = WAIST * w.size.height;
        let strips = (2.0 * radius / STRIP).ceil() as usize;
        let mut through = vec![false; strips];
        for &[bx, by, bz] in &self.beams {
            let reach = bx.hypot(by);
            if reach <= far - radius {
                continue; // it stopped short of there
            }
            let (ux, uy) = (bx / reach, by / reach);
            let (along, aside) = (x * ux + y * uy, x * uy - y * ux);
            if along <= 0.0 || aside.abs() > radius {
                continue;
            }
            let inside = (reach - along).hypot(aside) <= radius;
            if inside && self.from[2] + bz > FLOOR {
                return Look::Taken;
            }
            let height = self.from[2] + bz * along / reach;
            if reach >= far + radius && (LOWEST..=waist).contains(&height) {
                let strip = ((aside + radius) / (2.0 * radius) * strips as f64) as usize;
                through[strip.min(strips - 1)] = true;
            }
        }
        if through.iter().all(|t| *t) {
            Look::Empty
        } else {
            Look::CantTell
        }
    }

    /// Where a place on the map is from the lidar, the car's way round.
    fn place_of(&self, at: &State, car: &Planar) -> (f64, f64) {
        let (s, c) = car.yaw.sin_cos();
        let (dx, dy) = (at.x - car.x, at.y - car.y);
        (
            dx * c + dy * s - self.from[0],
            dy * c - dx * s - self.from[1],
        )
    }
}

/// A place somebody warned of, and how sure I am that nobody is there.
#[derive(Clone, Copy, Debug)]
struct Place {
    x: f64,
    y: f64,
    /// 0 (not looked, or can't tell) to 1 (seen empty for [`FADES_IN`]).
    empty: f64,
    /// When it was last looked at.
    looked: Seconds,
}

/// The places I was warned of, over time. By place and not by the other's number: its tracker
/// may lose somebody and find them again under another, and the spot is as empty as before.
#[derive(Clone, Debug, Default)]
pub struct Looking {
    places: Vec<Place>,
    last: Option<Seconds>,
}

impl Looking {
    /// Fade each warning by what the lidar says of its place. `look` is this turn's answer,
    /// `None` if there was no new turn. The strongest come first again.
    pub fn fade(
        &mut self,
        warnings: &mut [Warning],
        look: Option<impl Fn(&Warning) -> Look>,
        now: Seconds,
    ) {
        let passed = self.last.map_or(0.0, |t| (now.0 - t.0).max(0.0));
        self.last = Some(now);
        let mut places = Vec::with_capacity(warnings.len());
        for w in warnings.iter_mut() {
            let away = |p: &Place| (p.x - w.state.x).hypot(p.y - w.state.y);
            let before = self
                .places
                .iter()
                .filter(|p| away(p) <= SAME_PLACE)
                .min_by(|a, b| away(a).total_cmp(&away(b)))
                .copied();
            let mut place = before.unwrap_or(Place {
                x: w.state.x,
                y: w.state.y,
                empty: 0.0,
                looked: now,
            });
            (place.x, place.y) = (w.state.x, w.state.y);
            let answer = look.as_ref().map(|look| look(w));
            if answer.is_some() {
                place.looked = now;
            }
            place.empty = match answer {
                Some(Look::Empty) => (place.empty + passed / FADES_IN.0).min(1.0),
                Some(Look::Taken) => 0.0,
                None if now.0 - place.looked.0 <= NO_LOOK => place.empty,
                Some(Look::CantTell) | None => (place.empty - passed / COMES_BACK_IN.0).max(0.0),
            };
            w.empty = place.empty;
            w.trust *= 1.0 - (1.0 - LEFT) * place.empty;
            places.push(place);
        }
        self.places = places;
        warnings.sort_by(|a, b| b.trust.total_cmp(&a.trust));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{BodyKind, Size};
    use crate::hints::Degree;

    const CAR: Planar = Planar {
        x: 100.0,
        y: 50.0,
        yaw: std::f64::consts::FRAC_PI_2,
    };

    /// A person `ahead` of the car and `left` of it, on the map.
    fn person(ahead: f64, left: f64, sigma: f64) -> Warning {
        Warning {
            number: 1,
            kind: BodyKind::Person,
            state: State::at(CAR.x - left, CAR.y + ahead, 0.0),
            size: Size::PERSON,
            sigma,
            trust: 0.6,
            degree: Degree::Second,
            age: Seconds(0.1),
            observers: vec!["van".into()],
            empty: 0.0,
        }
    }

    /// A box on the road: from (x, y) to (x, y), this high.
    type Block = ([f64; 2], [f64; 2], f64);

    fn mount() -> Mount {
        Mount::new([0.49, 0.0, 1.52], [0.012, 0.033, 0.0])
    }

    /// A VLP-16's turn over a flat road with these boxes on it, in the lidar's own frame.
    fn turn(boxes: &[Block]) -> Sweep {
        let m = mount();
        let mut points = Vec::new();
        for ring in 0..16 {
            let up = (-15.0 + 2.0 * f64::from(ring)).to_radians();
            for step in 0..1800 {
                let round = (f64::from(step) * 0.2).to_radians();
                let own = [up.cos() * round.cos(), up.cos() * round.sin(), up.sin()];
                let d = m.turned(own);
                let mut reach = if d[2] < 0.0 {
                    -m.xyz[2] / d[2]
                } else {
                    f64::NAN
                };
                for (low, high, tall) in boxes {
                    let (mut near, mut far) = (0.0_f64, f64::INFINITY);
                    for (from, way, a, b) in [
                        (m.xyz[0], d[0], low[0], high[0]),
                        (m.xyz[1], d[1], low[1], high[1]),
                        (m.xyz[2], d[2], 0.0, *tall),
                    ] {
                        let (p, q) = ((a - from) / way, (b - from) / way);
                        near = near.max(p.min(q));
                        far = far.min(p.max(q));
                    }
                    if near < far && (reach.is_nan() || near < reach) {
                        reach = near;
                    }
                }
                // Past 100 m nothing comes back.
                let reach = if reach < 100.0 { reach } else { f64::NAN };
                points.push(own.map(|v| v * reach));
            }
        }
        Sweep::new(&m, points.into_iter())
    }

    fn look(sweep: &Sweep, w: &Warning) -> Look {
        sweep.look(w, &CAR, 0.05, 0.005)
    }

    #[test]
    fn an_open_road_is_seen_past() {
        let open = turn(&[]);
        for (ahead, left) in [(5.0, 0.0), (10.0, -3.5), (15.0, 2.0), (-8.0, 1.0)] {
            assert_eq!(
                look(&open, &person(ahead, left, 0.2)),
                Look::Empty,
                "{ahead} m"
            );
        }
    }

    #[test]
    fn behind_a_truck_i_cant_tell() {
        let truck = turn(&[([8.0, -4.5], [14.0, -2.3], 2.5)]);
        assert_eq!(look(&truck, &person(18.0, -3.5, 0.2)), Look::CantTell);
        // Half hidden is hidden: they may stand in the other half.
        let half = turn(&[([8.0, -2.0], [10.0, 0.0], 2.5)]);
        assert_eq!(look(&half, &person(14.0, 0.0, 0.2)), Look::CantTell);
    }

    #[test]
    fn somebody_there_is_never_empty() {
        for (ahead, left) in [(6.0, 0.0), (12.0, -3.0), (20.0, 1.0)] {
            let (x, y) = (ahead, left);
            let there = turn(&[([x - 0.15, y - 0.15], [x + 0.15, y + 0.15], 1.7)]);
            assert_eq!(look(&there, &person(ahead, left, 0.2)), Look::Taken);
            // Nor where the other is half a metre wrong about them.
            assert_ne!(look(&there, &person(ahead + 0.5, left, 0.2)), Look::Empty);
        }
        // The one I see is not the one 3 m on.
        let there = turn(&[([11.85, -3.15], [12.15, -2.85], 1.7)]);
        assert_eq!(look(&there, &person(12.0, 0.0, 0.2)), Look::Empty);
    }

    #[test]
    fn somebody_in_black_who_sends_nothing_back_is_not_empty() {
        for middle in [-0.1, -0.05, 0.0, 0.05, 0.1] {
            let (near, far) = (middle - 0.15, middle + 0.15);
            let mut black = turn(&[]);
            black.beams.retain(|[x, y, _]| {
                let aside = y / x * 11.5;
                *x < 11.5 || !(near..=far).contains(&aside)
            });
            assert_eq!(
                look(&black, &person(12.0, 0.0, 0.2)),
                Look::CantTell,
                "{middle}"
            );
        }
    }

    #[test]
    fn it_can_tell_out_to_about_this_far() {
        let open = turn(&[]);
        let tells =
            |m: i32, left: f64| look(&open, &person(f64::from(m), left, 0.2)) == Look::Empty;
        let furthest = |left: f64| (3..40).take_while(|m| tells(*m, left)).last();
        eprintln!(
            "ahead {:?}, 3.5 m right {:?}",
            furthest(0.0),
            furthest(-3.5)
        );
        assert!(furthest(0.0) >= Some(15) && furthest(-3.5) >= Some(12));
    }

    #[test]
    fn nothing_coming_back_proves_nothing() {
        let silent = Sweep::new(&mount(), std::iter::repeat_n([f64::NAN; 3], 1000));
        assert_eq!(look(&silent, &person(10.0, 0.0, 0.2)), Look::CantTell);
        // So far that the beams are over their head, or the road is out of reach.
        assert_eq!(look(&turn(&[]), &person(60.0, 0.0, 0.2)), Look::CantTell);
    }

    #[test]
    fn a_place_nobody_is_sure_of_is_never_empty() {
        let open = turn(&[]);
        assert_eq!(look(&open, &person(12.0, 0.0, 3.0)), Look::CantTell);
        let lost = open.look(&person(12.0, 0.0, 0.2), &CAR, 3.0, 0.0);
        assert_eq!(lost, Look::CantTell, "I don't know where I am myself");
        assert_eq!(look(&open, &person(12.0, 0.0, f64::NAN)), Look::CantTell);
    }

    /// What is left of a warning after looking `looks` in turn, 0.2 s apart.
    fn after(looking: &mut Looking, from: f64, looks: &[Option<Look>]) -> Warning {
        let mut w = [person(10.0, 0.0, 0.2)];
        for (i, l) in looks.iter().enumerate() {
            w = [person(10.0, 0.0, 0.2)];
            let now = Seconds(from + 0.2 * i as f64);
            looking.fade(&mut w, l.map(|l| move |_: &Warning| l), now);
        }
        let [w] = w;
        w
    }

    #[test]
    fn it_fades_but_never_goes_and_comes_back() {
        let mut looking = Looking::default();
        let first = after(&mut looking, 0.0, &[Some(Look::Empty)]);
        assert!((first.trust - 0.6).abs() < 1e-9, "one look is not enough");
        let faint = after(&mut looking, 0.2, &[Some(Look::Empty); 30]);
        assert!((faint.trust - 0.6 * LEFT).abs() < 1e-9 && faint.trust > 0.0);
        assert!((faint.empty - 1.0).abs() < 1e-9);
        // A turn missed is no answer; many are a place out of sight.
        let missed = after(&mut looking, 6.2, &[None]);
        assert!((missed.empty - 1.0).abs() < 1e-9);
        let blind = after(&mut looking, 6.4, &[None; 12]);
        assert!(blind.empty.abs() < 1e-9 && (blind.trust - 0.6).abs() < 1e-9);
        // Somebody steps in: at once.
        after(&mut looking, 9.0, &[Some(Look::Empty); 30]);
        let back = after(&mut looking, 15.0, &[Some(Look::Taken)]);
        assert!((back.trust - 0.6).abs() < 1e-9);
    }

    #[test]
    fn another_number_at_the_same_place_is_as_faint_and_another_place_is_not() {
        let mut looking = Looking::default();
        after(&mut looking, 0.0, &[Some(Look::Empty); 30]);
        let renamed = Warning {
            number: 99,
            ..person(10.3, 0.0, 0.2)
        };
        let mut both = [renamed, person(16.0, 0.0, 0.2)];
        looking.fade(&mut both, Some(|_: &Warning| Look::Empty), Seconds(6.0));
        assert!(both[0].empty < 0.2, "the strongest first: the new place");
        assert_eq!(both[1].number, 99);
        assert!(both[1].empty > 0.9);
    }
}

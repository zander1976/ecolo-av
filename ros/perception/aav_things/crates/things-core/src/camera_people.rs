//! People only the camera sees: one sensor is enough to slow and stop for a person.
//!
//! The lidar makes the things, and the camera names them. A person the lidar misses was
//! never on the list, so the car drove on (TODO A68). Here they get a place of their own:
//!
//! ```text
//! a box named person ─► where they stand, guessed ─► the lidar has them? ─► yes: nothing
//!                                                              └─► no: 3 looks ─► listed
//! ```
//!
//! | Rule | Why |
//! |---|---|
//! | the distance is the nearer of two guesses: where the feet meet a flat road, and how far off someone 1.7 m tall would look that big | feet cut off by the picture read too far, a child reads too far by height: the nearer is right, or early |
//! | its doubt grows with the distance ([`Shape::doubt`]) | the behaviour's people rule adds the doubt to how far they may reach |
//! | listed after [`Shape::confirm`] looks | one false box doesn't stop the car |
//! | kept [`Shape::keep`] s unseen; [`Shape::keep_near`] s when their feet are below the picture | the camera can't see the road at the bumper: gone from the picture is not gone |
//! | never a speed, and never "still for" long | the place wobbles: no speed can be trusted; and the car must not go round a guess |

use crate::naming::{project, Axes, CameraMount, Lens, PixelBox};

/// The first number a camera-only person has: over the tracker's (from 1) and the shared
/// world's (from 1 000 000), so a screen can say which they are.
pub const FIRST_ID: u32 = 500_000_000;

/// How tall a person is taken to be, m.
pub const TALL: f64 = 1.7;

/// How wide a person is listed, m.
pub const WIDE: f64 = 0.6;

/// The rule's numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// m from `base_link`: farther ones are left out.
    pub max_range: f64,
    /// Looks before one is listed.
    pub confirm: u32,
    /// s: one not yet listed is dropped after this long unseen.
    pub keep_tentative: f64,
    /// s: a listed one unseen, where the camera would see them.
    pub keep: f64,
    /// s: a listed one unseen, their feet below the picture.
    pub keep_near: f64,
    /// m of doubt for each m of distance.
    pub doubt: f64,
}

impl Default for Shape {
    fn default() -> Self {
        Self {
            max_range: 15.0,
            confirm: 3,
            keep_tentative: 0.7,
            keep: 2.0,
            keep_near: 10.0,
            doubt: 0.1,
        }
    }
}

/// Where someone stands, guessed: in `base_link`, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guess {
    /// m ahead.
    pub x: f64,
    /// m to the left.
    pub y: f64,
}

impl Guess {
    fn range(self) -> f64 {
        self.x.hypot(self.y)
    }
}

/// The direction the pixel (u, v) looks along, in `base_link` (not of length 1).
fn look(lens: &Lens, mount: &CameraMount, u: f64, v: f64) -> [f64; 3] {
    let (right, down) = ((u - lens.cx) / lens.fx, (v - lens.cy) / lens.fy);
    let d = match mount.axes {
        Axes::Optical => [right, down, 1.0],
        Axes::Body => [1.0, -right, -down],
    };
    mount
        .rotation
        .map(|row| row.iter().zip(d).map(|(a, b)| a * b).sum())
}

/// Where the person in `area` stands: the nearer of the two guesses (the module's table).
/// `None` for a box with no height.
#[must_use]
pub fn stands(lens: &Lens, mount: &CameraMount, area: &PixelBox) -> Option<Guess> {
    let [u0, v0, u1, v1] = *area;
    let tall_px = v1 - v0;
    if tall_px <= 0.0 {
        return None;
    }
    let foot = look(lens, mount, (u0 + u1) / 2.0, v1.min(f64::from(lens.height)));
    let flat = foot[0].hypot(foot[1]);
    if flat <= 1e-6 {
        return None;
    }
    // The height tells the depth; to the side, they are farther than that.
    let by_height = TALL * lens.fy / tall_px * flat;
    let by_foot = if foot[2] < -1e-9 && mount.position[2] > 0.0 {
        flat * mount.position[2] / -foot[2]
    } else {
        f64::INFINITY
    };
    let far = by_foot.min(by_height);
    Some(Guess {
        x: mount.position[0] + far * foot[0] / flat,
        y: mount.position[1] + far * foot[1] / flat,
    })
}

/// Whether someone's feet at `at` are below the camera's picture: near, and unseen by it.
#[must_use]
pub fn feet_below(lens: &Lens, mount: &CameraMount, at: Guess) -> bool {
    project(lens, mount, [at.x, at.y, 0.0]).is_some_and(|[u, v]| {
        (0.0..=f64::from(lens.width)).contains(&u) && v > f64::from(lens.height)
    })
}

/// A lidar thing, for "does the lidar have them?": in `base_link`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Held {
    /// Its middle.
    pub at: Guess,
    /// m: its longer side.
    pub long: f64,
    /// m above the road.
    pub tall: f64,
    /// The camera named it a person.
    pub person: bool,
    /// Nobody named it.
    pub unnamed: bool,
}

impl Held {
    /// rad: how far off the same bearing may be, over the thing's own half width.
    const BEARING: f64 = 0.14;
    /// The guess may be this many times too far or too near.
    const RATIO: f64 = 1.6;
    /// m: an unnamed thing this size may be the person.
    const PERSON_LONG: f64 = 1.2;
    const PERSON_TALL: f64 = 1.0;

    /// Whether this is the person the camera guessed at `guess`.
    #[must_use]
    pub fn is(&self, guess: Guess) -> bool {
        let like = self.person
            || (self.unnamed && self.long <= Self::PERSON_LONG && self.tall >= Self::PERSON_TALL);
        let (mine, theirs) = (self.at.range().max(0.1), guess.range().max(0.1));
        let turn = self.at.y.atan2(self.at.x) - guess.y.atan2(guess.x);
        let off = turn.sin().atan2(turn.cos()).abs();
        like && off <= Self::BEARING + (self.long / 2.0 / mine).atan()
            && (1.0 / Self::RATIO..=Self::RATIO).contains(&(mine / theirs))
    }
}

/// One person only the camera sees, in odom.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spotted {
    /// Their number, from [`FIRST_ID`].
    pub id: u32,
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m: one sigma.
    pub sigma: f64,
    /// Pictures they were in.
    pub seen: u32,
    /// s: the last of them.
    pub last: f64,
    /// Below the picture now, so kept longer.
    pub below: bool,
}

/// Everyone only the camera sees.
#[derive(Clone, Debug)]
pub struct CameraPeople {
    shape: Shape,
    people: Vec<Spotted>,
    next: u32,
}

impl CameraPeople {
    /// Nobody yet.
    #[must_use]
    pub fn new(shape: Shape) -> Self {
        Self {
            shape,
            people: Vec::new(),
            next: FIRST_ID,
        }
    }

    /// One picture's people: each one's place in odom and how far from the car, at `t` (s).
    /// Only those the lidar doesn't have.
    pub fn look(&mut self, found: &[([f64; 2], f64)], t: f64) {
        // Each person takes one box, the nearest pair first.
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (i, p) in self.people.iter().enumerate() {
            for (j, (at, range)) in found.iter().enumerate() {
                let off = (p.x - at[0]).hypot(p.y - at[1]);
                if off <= 1.0 + 0.3 * range {
                    pairs.push((off, i, j));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut old = vec![false; self.people.len()];
        let mut used = vec![false; found.len()];
        for (_, i, j) in pairs {
            if old[i] || used[j] {
                continue;
            }
            (old[i], used[j]) = (true, true);
            let (at, range) = found[j];
            let p = &mut self.people[i];
            // Half way to the new guess: the box's edges jump about.
            p.x += 0.5 * (at[0] - p.x);
            p.y += 0.5 * (at[1] - p.y);
            p.sigma = self.shape.doubt * range;
            p.seen += 1;
            p.last = t;
        }
        for (&(at, range), _) in found.iter().zip(&used).filter(|(_, &u)| !u) {
            if range > self.shape.max_range {
                continue;
            }
            self.people.push(Spotted {
                id: self.next,
                x: at[0],
                y: at[1],
                sigma: self.shape.doubt * range,
                seen: 1,
                last: t,
                below: false,
            });
            self.next = self.next.checked_add(1).unwrap_or(FIRST_ID);
        }
    }

    /// Forget the lapsed ones at `t` (s) and list the sure ones. `below(x, y)`: whether
    /// someone's feet there (odom) are below a camera's picture; `held(x, y)`: whether the
    /// lidar has them there by now, so its thing stands for them.
    pub fn listed(
        &mut self,
        t: f64,
        below: impl Fn(f64, f64) -> bool,
        held: impl Fn(f64, f64) -> bool,
    ) -> Vec<Spotted> {
        let s = self.shape;
        self.people.retain_mut(|p| {
            p.below = below(p.x, p.y);
            let keep = match (p.seen >= s.confirm, p.below) {
                (false, _) => s.keep_tentative,
                (true, false) => s.keep,
                (true, true) => s.keep_near,
            };
            t - p.last <= keep
        });
        self.people
            .iter()
            .filter(|p| p.seen >= s.confirm && !held(p.x, p.y))
            .copied()
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LENS: Lens = Lens {
        fx: 343.0,
        fy: 343.0,
        cx: 320.0,
        cy: 180.0,
        width: 640,
        height: 360,
    };

    fn mount() -> CameraMount {
        CameraMount {
            position: [0.9, 0.2, 1.5],
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            axes: Axes::Body,
        }
    }

    /// The box round someone `tall` m tall standing at (x, y), cut to the picture.
    fn seen(x: f64, y: f64, tall: f64) -> PixelBox {
        let foot = project(&LENS, &mount(), [x, y, 0.0]).expect("in front");
        let head = project(&LENS, &mount(), [x, y, tall]).expect("in front");
        let half = 0.25 * LENS.fx / (x - 0.9);
        [
            foot[0] - half,
            head[1].max(0.0),
            foot[0] + half,
            foot[1].min(360.0),
        ]
    }

    fn guess(x: f64, y: f64, tall: f64) -> Guess {
        stands(&LENS, &mount(), &seen(x, y, tall)).expect("a guess")
    }

    fn people() -> CameraPeople {
        CameraPeople::new(Shape::default())
    }

    const NO: fn(f64, f64) -> bool = |_, _| false;

    #[test]
    fn a_whole_person_is_put_where_they_stand() {
        for (x, y) in [(5.0, 0.0), (8.0, 2.0), (12.0, -3.0)] {
            let g = guess(x, y, TALL);
            assert!((g.x - x).hypot(g.y - y) < 0.2, "{x} {y}: {g:?}");
        }
    }

    #[test]
    fn a_child_and_a_person_cut_off_are_never_put_farther() {
        let child = guess(6.0, 0.0, 1.1);
        assert!((child.x - 6.0).abs() < 0.1, "{child:?}");
        // At 2 m the feet are below the picture.
        let near = guess(2.0, 0.2, TALL);
        assert!(near.x <= 3.8, "{near:?}");
        // On a tilted camera or a hill the feet read near the horizon: the height still tells.
        let mut b = seen(6.0, 0.0, TALL);
        b[1] -= 60.0;
        b[3] -= 60.0;
        let uphill = stands(&LENS, &mount(), &b).expect("a guess");
        assert!((uphill.x - 6.0).abs() < 0.2, "{uphill:?}");
    }

    #[test]
    fn an_optical_camera_answers_the_same() {
        let optical = CameraMount {
            rotation: [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
            axes: Axes::Optical,
            ..mount()
        };
        let b = seen(7.0, 1.5, TALL);
        let (a, o) = (
            stands(&LENS, &mount(), &b).expect("a guess"),
            stands(&LENS, &optical, &b).expect("a guess"),
        );
        assert!((a.x - o.x).abs() < 1e-9 && (a.y - o.y).abs() < 1e-9);
    }

    #[test]
    fn one_false_box_is_never_listed_and_three_looks_are() {
        let mut p = people();
        p.look(&[([6.0, 0.0], 6.0)], 0.0);
        assert!(p.listed(0.1, NO, NO).is_empty());
        assert!(p.listed(0.8, NO, NO).is_empty());
        p.look(&[([6.0, 0.0], 6.0)], 2.0);
        assert!(
            p.listed(2.0, NO, NO).is_empty(),
            "the first look was dropped"
        );
        p.look(&[([6.2, 0.1], 6.2)], 2.1);
        p.look(&[([5.9, 0.0], 5.9)], 2.2);
        let listed = p.listed(2.2, NO, NO);
        assert_eq!(listed.len(), 1);
        assert!(listed[0].id >= FIRST_ID && (listed[0].x - 6.0).abs() < 0.2);
    }

    #[test]
    fn someone_gone_is_forgotten_and_someone_at_the_bumper_is_not() {
        let mut p = people();
        for k in 0..3 {
            p.look(&[([3.0, 0.0], 3.0)], 0.1 * f64::from(k));
        }
        let mut gone = p.clone();
        assert_eq!(gone.listed(2.0, NO, NO).len(), 1);
        assert!(
            gone.listed(2.5, NO, NO).is_empty(),
            "the camera sees the empty road"
        );
        let below = |_, _| true;
        assert_eq!(
            p.listed(9.0, below, NO).len(),
            1,
            "their feet can't be seen"
        );
        assert!(p.listed(10.5, below, NO).is_empty());
    }

    #[test]
    fn feet_at_the_bumper_are_below_the_picture_and_a_side_step_is_not() {
        let below = |x, y| feet_below(&LENS, &mount(), Guess { x, y });
        assert!(below(2.5, 0.2));
        assert!(!below(6.0, 0.2), "in the picture");
        assert!(!below(2.5, 4.0), "off to the side");
        assert!(!below(-2.0, 0.0), "behind");
    }

    #[test]
    fn the_lidar_has_them_when_a_person_or_their_shape_is_there() {
        let at = Guess { x: 6.0, y: 0.0 };
        let person = Held {
            at,
            long: 0.5,
            tall: 1.75,
            person: true,
            unnamed: false,
        };
        assert!(person.is(Guess { x: 7.0, y: 0.3 }));
        assert!(!person.is(Guess { x: 7.0, y: 3.0 }), "another bearing");
        assert!(!person.is(Guess { x: 3.0, y: 0.0 }), "someone much nearer");
        let shape = Held {
            person: false,
            unnamed: true,
            ..person
        };
        assert!(shape.is(at));
        assert!(!Held { tall: 0.5, ..shape }.is(at), "a kerb or a box");
        assert!(!Held { long: 4.0, ..shape }.is(at), "a wall behind them");
        let car = Held {
            unnamed: false,
            ..shape
        };
        assert!(!car.is(at), "a car is not the person before it");
    }

    #[test]
    fn once_the_lidar_has_them_they_are_listed_once() {
        let mut p = people();
        for k in 0..3 {
            p.look(&[([6.0, 0.0], 6.0)], 0.1 * f64::from(k));
        }
        assert!(p.listed(0.3, NO, |_, _| true).is_empty());
        assert_eq!(
            p.listed(0.4, NO, NO).len(),
            1,
            "the lidar lost them: still there"
        );
    }

    #[test]
    fn two_people_keep_their_numbers() {
        let mut p = people();
        for k in 0..4 {
            let t = 0.1 * f64::from(k);
            let (a, b) = (([6.0, 1.5], 6.2), ([6.0, -1.5], 6.2));
            p.look(&if k % 2 == 0 { [a, b] } else { [b, a] }, t);
        }
        let mut listed = p.listed(0.3, NO, NO);
        listed.sort_by_key(|s| s.id);
        assert_eq!(listed.len(), 2);
        assert!(listed[0].y > 1.0 && listed[1].y < -1.0);
    }
}

//! Lands on a marker: over it, down only while it is in view, up again if it is lost.
//!
//! ```text
//!  Seek ──seen──▶ Centre ──over it──▶ Descend ──low, over it, slow──▶ Touch ──▶ Landed
//!   ▲ │ nowhere    ▲ │                  │ │ off to the side: stop sinking      the last
//!   │ ▼            │ └──── lost ────────┘ │                                    metre, on the
//!   │ GaveUp       └── seen ── Climb ◀────┘                                    marker's place
//!   └─────────────── lost at the top                                           as last seen
//! ```
//!
//! | Rule | |
//! |---|---|
//! | it never sinks on a marker it can't see | [`Settings::lost`] s without it: hold, then climb; only the last [`Settings::touch`] m, where the marker no longer fits the picture, are flown from memory |
//! | it doesn't try for ever | [`Settings::tries`] climbs, then it hovers and says so: a person decides |
//! | it says a velocity, nothing else | the drone's own autopilot flies it |
//!
//! It works from the marker **from the drone** and its own sense of where it is, which may
//! drift: only the last second of it matters.

use sim_core::{
    drone::Fly,
    math::{wrap, Vec3},
};

/// How it lands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// m: the height it looks from.
    pub seek_height: f64,
    /// m: the highest it climbs to find the marker (a 0.8 m one reads from 12 m).
    pub ceiling: f64,
    /// m: under this it is over the marker, or not at all. High enough that leaning 10
    /// degrees into a wind, the marker still fits in the picture.
    pub touch: f64,
    /// m: near enough to the middle to go down, at the ground; more is allowed higher up.
    pub near: f64,
    /// s without the marker: it is lost.
    pub lost: f64,
    /// Climbs to find it again before it gives up.
    pub tries: u32,
    /// Turn to stand as the marker does (its top ahead).
    pub turn: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            seek_height: 8.0,
            ceiling: 12.0,
            touch: 1.8,
            near: 0.12,
            lost: 0.5,
            tries: 3,
            turn: true,
        }
    }
}

/// The drone, as it knows itself.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Own {
    /// m: where it thinks it is; z its height over the ground.
    pub position: Vec3,
    /// m/s, the same axes.
    pub velocity: Vec3,
    /// rad.
    pub yaw: f64,
    /// Its weight is on its legs.
    pub landed: bool,
}

/// The marker in one picture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    /// m: from the drone when the picture was taken, along the map's axes.
    pub from_drone: Vec3,
    /// rad: which way its top points.
    pub yaw: f64,
    /// Where the drone thought it was then.
    pub taken_at: Vec3,
}

/// What it is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// To the rough place, at the height it looks from, looking.
    Seek,
    /// Over it, level.
    Centre,
    /// Down, over it.
    Descend,
    /// Lost: up, to see more.
    Climb,
    /// Straight down, the last of the way: too low to need the marker.
    Touch,
    /// Down.
    Landed,
    /// Hovering: it couldn't find the marker.
    GaveUp,
}

impl Stage {
    /// In words, for a person.
    #[must_use]
    pub fn words(self) -> &'static str {
        match self {
            Stage::Seek => "looking for the marker",
            Stage::Centre => "moving over the marker",
            Stage::Descend => "coming down on the marker",
            Stage::Climb => "lost the marker: climbing to look again",
            Stage::Touch => "straight down, the last of the way",
            Stage::Landed => "landed",
            Stage::GaveUp => "no marker: hovering, a person decides",
        }
    }

    /// Nothing more to do.
    #[must_use]
    pub fn is_over(self) -> bool {
        matches!(self, Stage::Landed | Stage::GaveUp)
    }
}

/// 1/s: an offset into a velocity.
const TOWARD: f64 = 1.2;
/// 1/s: how soon the autopilot closes a velocity error in still air.
const AUTOPILOT: f64 = 2.5;
/// 1/s: a velocity that isn't the one asked (the wind's push) into a trim against it.
const TRIM: f64 = 0.5;
/// m/s: the most the trim may be.
const MOST_TRIM: f64 = 1.5;
/// m/s: down, once it stands. A hover carries its whole weight, and a gust then skids it.
const HOLD_DOWN: f64 = 0.5;
/// m/s: the fastest it goes level, once it sees the marker; and before.
const OVER_SPEED: f64 = 1.5;
const SEEK_SPEED: f64 = 3.0;
/// m/s: its climb, and the last of its way down.
const CLIMB: f64 = 1.0;
const TOUCH_SPEED: f64 = 0.4;
/// m/s: over the marker and slower than this, it may touch down.
const STILL: f64 = 0.25;
/// Of each new look, how much counts.
const NEW: f64 = 0.35;
/// rad/s: how fast it turns to the marker's way.
const TURN: f64 = 0.6;
/// rad: near enough to the marker's way to touch down.
const TURNED: f64 = 0.1;
/// Looks in a row before it believes in a marker.
const SURE: u32 = 3;
/// s at the ceiling, or over the rough place, with nothing seen: it gives up.
const PATIENCE: f64 = 6.0;

#[derive(Debug, Clone, Copy)]
struct Target {
    /// m: the marker, where the drone thinks places are.
    at: Vec3,
    yaw: f64,
    /// s: when last seen.
    seen: f64,
    looks: u32,
}

/// One landing, from the first look to the ground.
#[derive(Debug, Clone)]
pub struct Landing {
    settings: Settings,
    /// Where the marker should be, roughly, in the drone's own places.
    near: Option<Vec3>,
    stage: Stage,
    target: Option<Target>,
    /// m/s, level: what it adds to go where it wants in this wind. Kept when the marker is
    /// lost: the wind hasn't gone.
    trim: Vec3,
    /// m/s, level: how fast it would go by now in still air.
    still_air: Vec3,
    /// m/s, level: what it wanted last, without the trim.
    wanted: Vec3,
    /// s: when it last did what this stage waits for.
    since: f64,
    climbs: u32,
    /// m: where a climb ends.
    climb_to: f64,
    now: f64,
}

/// `v`, no longer than `most`.
fn at_most(v: Vec3, most: f64) -> Vec3 {
    let n = v.length();
    if n > most {
        v * (most / n)
    } else {
        v
    }
}

impl Landing {
    /// Land on a marker thought to be `near`, or right under it with `None`.
    #[must_use]
    pub fn new(settings: Settings, near: Option<Vec3>) -> Self {
        Self {
            settings,
            near,
            stage: Stage::Seek,
            target: None,
            trim: Vec3::ZERO,
            still_air: Vec3::ZERO,
            wanted: Vec3::ZERO,
            since: 0.0,
            climbs: 0,
            climb_to: 0.0,
            now: 0.0,
        }
    }

    /// What it is doing.
    #[must_use]
    pub fn stage(&self) -> Stage {
        self.stage
    }

    /// m: how far to the side the marker is, as last seen; `None` before it is.
    #[must_use]
    pub fn aside(&self, own: &Own) -> Option<f64> {
        let d = self.target?.at - own.position;
        Some(d.x.hypot(d.y))
    }

    /// A picture was read: the marker in it.
    pub fn see(&mut self, seen: &Seen) {
        let at = seen.taken_at + seen.from_drone;
        if !(at.x + at.y + at.z + seen.yaw).is_finite() {
            return;
        }
        self.target = Some(match self.target {
            Some(t) if self.now - t.seen <= self.settings.lost => {
                let jump = at - t.at;
                // Metres away from one picture to the next: a marker doesn't. Start again.
                let new = if jump.length() > 1.0 { 1.0 } else { NEW };
                Target {
                    at: t.at + jump * new,
                    yaw: wrap(t.yaw + wrap(seen.yaw - t.yaw) * new),
                    seen: self.now,
                    looks: if new < 1.0 { t.looks + 1 } else { 1 },
                }
            }
            _ => Target {
                at,
                yaw: seen.yaw,
                seen: self.now,
                looks: 1,
            },
        });
    }

    fn go(&mut self, stage: Stage) {
        self.stage = stage;
        self.since = self.now;
    }

    /// Learns the wind's push: the drone against one told the same in still air.
    fn feel_the_wind(&mut self, own: &Own, dt: f64) {
        if own.landed {
            // The ground holds it: that says nothing of the wind.
            self.still_air = Vec3::ZERO;
            return;
        }
        let follow = (AUTOPILOT * dt).min(1.0);
        self.still_air = self.still_air + (self.wanted - self.still_air) * follow;
        let pushed = own.velocity - self.still_air;
        self.trim = at_most(
            self.trim - Vec3::new(pushed.x, pushed.y, 0.0) * (TRIM * dt),
            MOST_TRIM,
        );
    }

    /// The velocity to fly now, `dt` s after the last time it was asked.
    pub fn fly(&mut self, own: &Own, dt: f64) -> Fly {
        self.now += dt;
        self.feel_the_wind(own, dt);
        let s = self.settings;
        let height = own.position.z;
        let seen = self
            .target
            .filter(|t| self.now - t.seen <= s.lost && t.looks >= SURE);
        let speed = own.velocity.x.hypot(own.velocity.y);
        let offset = self.target.map_or(Vec3::ZERO, |t| t.at - own.position);
        let aside = offset.x.hypot(offset.y);
        // Higher up more is near enough: it still has the way down to close it.
        let over = aside < s.near + 0.12 * (height - s.touch).max(0.0);
        let turned = !s.turn
            || self
                .target
                .is_none_or(|t| wrap(t.yaw - own.yaw).abs() < TURNED);

        match self.stage {
            Stage::Seek | Stage::Climb if seen.is_some() => self.go(Stage::Centre),
            Stage::Centre if seen.is_some() && over => self.go(Stage::Descend),
            Stage::Descend
                if height < s.touch && over && turned && speed < STILL && seen.is_some() =>
            {
                self.go(Stage::Touch);
            }
            Stage::Centre | Stage::Descend if seen.is_none() => {
                self.climbs += 1;
                self.climb_to = (height + 3.0).min(s.ceiling);
                self.go(if self.climbs > s.tries {
                    Stage::GaveUp
                } else {
                    Stage::Climb
                });
            }
            Stage::Climb if height > self.climb_to - 0.2 => {
                if self.climb_to < s.ceiling {
                    self.climb_to = (self.climb_to + 3.0).min(s.ceiling);
                    self.since = self.now;
                } else if self.now - self.since > PATIENCE + 3.0 / CLIMB {
                    self.go(Stage::GaveUp);
                }
            }
            Stage::Seek => {
                let there = self
                    .near
                    .is_none_or(|n| (n.x - own.position.x).hypot(n.y - own.position.y) < 0.5);
                if !(there && (height - s.seek_height).abs() < 0.3) {
                    self.since = self.now; // on its way: it hasn't begun to wait
                } else if self.now - self.since > PATIENCE {
                    self.climb_to = s.ceiling;
                    self.climbs = s.tries;
                    self.go(Stage::Climb);
                }
            }
            Stage::Touch if own.landed => self.go(Stage::Landed),
            _ => {}
        }

        let level = |to: Vec3, most: f64| at_most(Vec3::new(to.x, to.y, 0.0) * TOWARD, most);
        let to_height = |h: f64| (h - height).clamp(-CLIMB, CLIMB);
        self.wanted = match self.stage {
            Stage::Seek => {
                let to = self.near.map_or(Vec3::ZERO, |n| n - own.position);
                level(to, SEEK_SPEED)
            }
            Stage::Climb | Stage::Centre | Stage::Descend | Stage::Touch => {
                level(offset, OVER_SPEED)
            }
            Stage::Landed | Stage::GaveUp => Vec3::ZERO,
        };
        let mut velocity = if self.stage == Stage::Landed {
            Vec3::ZERO
        } else {
            self.wanted + self.trim
        };
        velocity.z = match self.stage {
            Stage::Seek => to_height(s.seek_height),
            Stage::Climb => to_height(self.climb_to),
            // Out to the side, it stops sinking until it is over the marker again.
            Stage::Descend if over => -(0.3 * height).clamp(0.3, 1.0),
            Stage::Touch => -TOUCH_SPEED,
            Stage::Landed => -HOLD_DOWN,
            _ => 0.0,
        };
        if self.stage == Stage::Descend && height < 0.8 * s.touch {
            // Too low to see it and not yet still: back up to where it can.
            velocity.z = 0.3;
        }
        let yaw_rate = match (self.stage, self.target) {
            (Stage::Centre | Stage::Descend, Some(t)) if s.turn => {
                wrap(t.yaw - own.yaw).clamp(-TURN, TURN)
            }
            _ => 0.0,
        };
        let (sin, cos) = own.yaw.sin_cos();
        Fly {
            velocity: Vec3::new(
                cos * velocity.x + sin * velocity.y,
                -sin * velocity.x + cos * velocity.y,
                velocity.z,
            ),
            yaw_rate,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn own(z: f64) -> Own {
        Own {
            position: Vec3::new(0.0, 0.0, z),
            velocity: Vec3::ZERO,
            yaw: 0.0,
            landed: false,
        }
    }

    fn below(z: f64) -> Seen {
        Seen {
            from_drone: Vec3::new(0.0, 0.0, -z),
            yaw: 0.0,
            taken_at: Vec3::new(0.0, 0.0, z),
        }
    }

    #[test]
    fn one_look_is_not_a_marker() {
        let mut l = Landing::new(Settings::default(), None);
        l.see(&below(8.0));
        l.fly(&own(8.0), 0.05);
        assert_eq!(l.stage(), Stage::Seek);
    }

    #[test]
    fn it_never_sinks_on_a_marker_it_cant_see() {
        let mut l = Landing::new(Settings::default(), None);
        for _ in 0..40 {
            l.see(&below(5.0));
            l.fly(&own(5.0), 0.05);
        }
        assert_eq!(l.stage(), Stage::Descend);
        // The marker goes: within half a second it stops sinking, then climbs.
        let mut last = 0.0;
        for _ in 0..12 {
            last = l.fly(&own(5.0), 0.05).velocity.z;
        }
        assert_eq!(l.stage(), Stage::Climb);
        assert!(last > 0.5, "{last}");
    }

    #[test]
    fn down_it_presses_on_the_ground() {
        let mut l = Landing::new(Settings::default(), None);
        l.stage = Stage::Touch;
        let down = Own {
            landed: true,
            ..own(0.0)
        };
        let f = l.fly(&down, 0.02);
        assert_eq!(l.stage(), Stage::Landed);
        assert!(f.velocity.z < 0.0 && f.velocity.x == 0.0, "{f:?}");
    }

    #[test]
    fn it_learns_the_winds_push_and_keeps_it_when_the_marker_goes() {
        let mut l = Landing::new(Settings::default(), None);
        // Blown 0.5 m/s along x whatever it asks, over a marker it sees.
        let mut v = 0.0;
        for _ in 0..500 {
            l.see(&below(5.0));
            let asked = l.fly(
                &Own {
                    velocity: Vec3::new(v, 0.0, 0.0),
                    ..own(5.0)
                },
                0.02,
            );
            v += (asked.velocity.x + 0.5 - v) * AUTOPILOT * 0.02;
        }
        assert!((l.trim.x + 0.5).abs() < 0.03, "{:?}", l.trim);
        for _ in 0..40 {
            l.fly(&own(5.0), 0.02);
        }
        assert_eq!(l.stage(), Stage::Climb);
        assert!(l.trim.x < -0.3, "{:?}", l.trim);
    }

    #[test]
    fn off_to_the_side_it_waits_before_it_sinks() {
        let mut l = Landing::new(Settings::default(), None);
        let aside = Seen {
            from_drone: Vec3::new(2.0, 0.0, -5.0),
            ..below(5.0)
        };
        for _ in 0..40 {
            l.see(&aside);
            let f = l.fly(&own(5.0), 0.05);
            assert!(f.velocity.z >= -0.5, "{f:?}");
        }
        let f = l.fly(&own(5.0), 0.05);
        assert_eq!(l.stage(), Stage::Centre);
        assert!(f.velocity.x > 0.5 && f.velocity.z == 0.0, "{f:?}");
    }

    #[test]
    fn nothing_there_it_looks_from_higher_then_gives_up_and_hovers() {
        let mut l = Landing::new(Settings::default(), None);
        let mut z = 8.0;
        for _ in 0..1200 {
            z += l.fly(&own(z), 0.05).velocity.z * 0.05;
        }
        assert_eq!(l.stage(), Stage::GaveUp);
        assert!((11.0..12.5).contains(&z), "{z}");
        assert_eq!(l.fly(&own(z), 0.05), Fly::default());
    }

    #[test]
    fn a_reading_that_isnt_a_number_is_dropped() {
        let mut l = Landing::new(Settings::default(), None);
        l.see(&Seen {
            yaw: f64::NAN,
            ..below(5.0)
        });
        assert!(l.target.is_none());
    }
}

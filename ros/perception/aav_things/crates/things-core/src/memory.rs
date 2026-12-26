//! Each thing's memory (TODO 0.8 row 5e, Ben, 19 Dec: "if the car is moving and stopps
//! then we don't want to [pass] ... if its setting not moving like something in the way
//! not like traffic"): has it ever really moved, how long it has stood, where it was last
//! moving, and the last name the cameras gave it.
//!
//! ```text
//!   a car ahead:  ──moving──►──moving──►  ■ stops        moved: yes  → traffic, wait behind
//!   a box:                                ■ always still  moved: no   → in the way, go round
//! ```
//!
//! | Field | Means |
//! |---|---|
//! | `moved` | a real move: its speed told apart from standing still and over `move_speed` for `move_time` s on end, and `move_distance` m from where that move began. Tracker jitter (a piece sliding under a second, a box growing into view) is not one |
//! | | a thing named a vehicle: over `creep_speed` and `creep_distance` are enough. A queue that crawls up and stops is traffic (audit 23 Dec) |
//! | `still_since` | s: when its last real move ended (or when it was first seen, never moved) |
//! | `moved_at` | where it was last seen moving (a real move), `None` never |
//! | `named` | the last name the cameras gave it, kept while it is followed ([`crate::UNKNOWN`]: none yet) |
//!
//! A new thing that appears where a followed one was just lost (seen behind something,
//! then found again as a new thing) takes the lost one's memory: [`MemoryShape::inherit_gate`]
//! m and [`MemoryShape::inherit_for`] s.

use ego_core::hypot;

use crate::looks::VEHICLES;
use crate::UNKNOWN;

/// When a move counts, and when a new thing takes a lost one's memory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MemoryShape {
    /// m/s: a speed (told apart from 0) at least this is moving.
    pub move_speed: f64,
    /// s on end it must move for ...
    pub move_time: f64,
    /// m ... and this far from where the move began: a real move.
    pub move_distance: f64,
    /// m/s: the same, for a thing the cameras named a vehicle.
    pub creep_speed: f64,
    /// m: and this far.
    pub creep_distance: f64,
    /// m: a new thing this near a lost (or unseen) one's last place takes its memory.
    pub inherit_gate: f64,
    /// s: ... if that one was lost at most this long ago.
    pub inherit_for: f64,
    /// m: from one that was moving, only straight on along its way, this far to a side
    /// (and this far back).
    pub inherit_across: f64,
}

impl Default for MemoryShape {
    fn default() -> Self {
        Self {
            move_speed: 0.8,
            move_time: 1.0,
            move_distance: 2.0,
            creep_speed: 0.3,
            creep_distance: 1.0,
            inherit_gate: 2.5,
            inherit_for: 5.0,
            inherit_across: 1.0,
        }
    }
}

/// One thing's memory.
#[derive(Clone, Debug, PartialEq)]
pub struct Memory {
    /// It has really moved, at least once.
    pub moved: bool,
    /// s: when it last stopped (or was first seen, never moved).
    pub still_since: f64,
    /// Where it was last seen moving (odom, m).
    pub moved_at: Option<[f64; 2]>,
    /// The last name the cameras gave it.
    pub named: String,
    /// The move now under way: when it began and where.
    moving: Option<(f64, [f64; 2])>,
}

impl Memory {
    /// A thing first seen at `now`.
    #[must_use]
    pub fn new(now: f64) -> Self {
        Self {
            moved: false,
            still_since: now,
            moved_at: None,
            named: UNKNOWN.to_string(),
            moving: None,
        }
    }

    /// s it has stood still at `now` (0 while it moves).
    #[must_use]
    pub fn still_for(&self, now: f64) -> f64 {
        (now - self.still_since).max(0.0)
    }

    /// Whether it is in a real move now (moving long enough; far enough or not).
    #[must_use]
    pub fn moving(&self, now: f64, shape: &MemoryShape) -> bool {
        self.moving
            .is_some_and(|(since, _)| now - since >= shape.move_time)
    }

    /// One look at `now`: it is at `at` (odom), at `velocity`; `sure`: its speed told
    /// apart from standing still (the tracker's `speed_sure`).
    pub fn look(
        &mut self,
        now: f64,
        at: [f64; 2],
        velocity: [f64; 2],
        sure: bool,
        shape: &MemoryShape,
    ) {
        let (least_speed, least_distance) = if VEHICLES.contains(&self.named.as_str()) {
            (shape.creep_speed, shape.creep_distance)
        } else {
            (shape.move_speed, shape.move_distance)
        };
        let fast = sure && hypot(velocity[0], velocity[1]) >= least_speed;
        if !fast {
            self.moving = None;
            return;
        }
        let (since, from) = *self.moving.get_or_insert((now, at));
        if now - since < shape.move_time {
            return;
        }
        // Long enough on end: it is moving now, so it is not standing.
        self.still_since = now;
        if self.moved || hypot(at[0] - from[0], at[1] - from[1]) >= least_distance {
            self.moved = true;
            self.moved_at = Some(at);
        }
    }

    /// The cameras named it `kind`: kept (an unnamed look keeps the last name).
    pub fn name(&mut self, kind: &str) {
        if kind != UNKNOWN && !kind.is_empty() {
            self.named = kind.to_string();
        }
    }
}

/// A thing lost from the list: when, where it was last seen and how fast, its memory.
#[derive(Clone, Debug, PartialEq)]
pub struct Lost {
    /// s: when it was last seen.
    pub at_time: f64,
    /// Where it was last seen (odom, m).
    pub at: [f64; 2],
    /// m/s (odom): its speed then.
    pub velocity: [f64; 2],
    /// Its memory.
    pub memory: Memory,
}

/// The memory a new thing at `at` (now `now`) takes: the nearest of `candidates` (each
/// a thing lost, or unseen, with where and when it was last seen) within the gate, seen
/// within `inherit_for` s. One that was moving gives it only straight on along its way
/// (`inherit_across` m to either side): a car stopping behind something, not a car coming
/// the other way past one parked (19 Dec). A moved one first: a car that stopped behind
/// something outranks a box beside it.
#[must_use]
pub fn inherit<'a>(
    at: [f64; 2],
    now: f64,
    candidates: impl IntoIterator<Item = &'a Lost>,
    still_speed: f64,
    shape: &MemoryShape,
) -> Option<Memory> {
    candidates
        .into_iter()
        .filter(|l| now - l.at_time <= shape.inherit_for)
        .filter_map(|l| {
            let (dx, dy) = (at[0] - l.at[0], at[1] - l.at[1]);
            let d = hypot(dx, dy);
            let speed = hypot(l.velocity[0], l.velocity[1]);
            let near = if speed < still_speed {
                d <= shape.inherit_gate
            } else {
                let (ux, uy) = (l.velocity[0] / speed, l.velocity[1] / speed);
                let along = dx * ux + dy * uy;
                let across = (dy * ux - dx * uy).abs();
                (-shape.inherit_across..=shape.inherit_gate).contains(&along)
                    && across <= shape.inherit_across
            };
            near.then_some((d, &l.memory))
        })
        .min_by(|a, b| {
            (!a.1.moved, a.0)
                .partial_cmp(&(!b.1.moved, b.0))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(_, m)| m.clone())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drive(m: &mut Memory, from: f64, to: f64, speed: f64, x0: f64) -> f64 {
        // Ten looks a second along x at `speed`.
        let shape = MemoryShape::default();
        let mut t = from;
        let mut x = x0;
        while t < to - 1e-9 {
            m.look(t, [x, 0.0], [speed, 0.0], speed > 0.0, &shape);
            t += 0.1;
            x += speed * 0.1;
        }
        x
    }

    #[test]
    fn a_car_that_drives_then_stops_has_moved_and_counts_its_stand() {
        let shape = MemoryShape::default();
        let mut m = Memory::new(0.0);
        let x = drive(&mut m, 0.0, 5.0, 2.0, 0.0);
        assert!(m.moved);
        let last = m.moved_at.expect("moving");
        assert!((last[0] - x).abs() < 0.5, "{last:?} {x}");
        drive(&mut m, 5.0, 15.0, 0.0, x);
        assert!(m.moved);
        assert!(
            (m.still_for(15.0) - 10.1).abs() < 0.2,
            "{}",
            m.still_for(15.0)
        );
        assert!(!m.moving(15.0, &shape));
    }

    #[test]
    fn a_box_never_moves_and_its_stand_is_since_first_seen() {
        let mut m = Memory::new(3.0);
        drive(&mut m, 3.0, 20.0, 0.0, 10.0);
        assert!(!m.moved && m.moved_at.is_none());
        assert!((m.still_for(20.0) - 17.0).abs() < 1e-9);
    }

    #[test]
    fn jitter_is_not_a_move() {
        let shape = MemoryShape::default();
        let mut m = Memory::new(0.0);
        // A piece sliding 3 m/s for 0.6 s, then still: under move_time.
        let x = drive(&mut m, 0.0, 0.6, 3.0, 0.0);
        drive(&mut m, 0.6, 3.0, 0.0, x);
        assert!(!m.moved);
        assert!((m.still_for(3.0) - 3.0).abs() < 1e-9);
        // A slow creep, 1 m/s for 1.5 s: moving long enough, but 1.5 m, not 2.
        let mut m = Memory::new(0.0);
        drive(&mut m, 0.0, 1.5, 1.0, 0.0);
        assert!(!m.moved);
        assert!(m.moving(1.4, &shape));
        // A speed not told apart from 0 never counts.
        let mut m = Memory::new(0.0);
        for k in 0..50 {
            let t = f64::from(k) * 0.1;
            m.look(t, [t * 2.0, 0.0], [2.0, 0.0], false, &shape);
        }
        assert!(!m.moved);
    }

    #[test]
    fn a_car_in_a_crawling_queue_has_moved_and_a_box_creeping_has_not() {
        let mut car = Memory::new(0.0);
        car.name("car");
        let x = drive(&mut car, 0.0, 3.0, 0.4, 0.0);
        assert!(car.moved, "1.2 m at 0.4 m/s");
        drive(&mut car, 3.0, 8.0, 0.0, x);
        assert!(car.moved && car.still_for(8.0) > 4.5);
        let mut unnamed = Memory::new(0.0);
        drive(&mut unnamed, 0.0, 3.0, 0.4, 0.0);
        assert!(!unnamed.moved);
    }

    #[test]
    fn the_last_name_is_kept() {
        let mut m = Memory::new(0.0);
        assert_eq!(m.named, UNKNOWN);
        m.name("car");
        m.name(UNKNOWN);
        m.name("");
        assert_eq!(m.named, "car");
        m.name("truck");
        assert_eq!(m.named, "truck");
    }

    fn lost(at: [f64; 2], at_time: f64, velocity: [f64; 2], memory: &Memory) -> Lost {
        Lost {
            at_time,
            at,
            velocity,
            memory: memory.clone(),
        }
    }

    #[test]
    fn a_new_thing_takes_the_nearest_recent_memory_a_moved_one_first() {
        let shape = MemoryShape::default();
        let mut car = Memory::new(0.0);
        drive(&mut car, 0.0, 4.0, 2.0, 0.0);
        let still = Memory::new(0.0);
        let near = [
            lost([9.0, 0.0], 9.0, [0.0, 0.0], &still),
            lost([11.5, 0.0], 9.5, [0.0, 0.0], &car),
        ];
        let found = inherit([10.0, 0.0], 10.0, &near, 0.5, &shape).expect("one near");
        assert!(found.moved);
        // Too far, or lost too long ago: nothing.
        assert!(inherit([20.0, 0.0], 10.0, &near[1..], 0.5, &shape).is_none());
        assert!(inherit([11.0, 0.0], 20.0, &near[1..], 0.5, &shape).is_none());
        // Only a still one near: its memory (its stand goes on).
        let found = inherit([9.5, 0.0], 10.0, &near[..1], 0.5, &shape).expect("the still one");
        assert!(!found.moved && found.still_since == 0.0);
    }

    #[test]
    fn a_moving_one_gives_its_memory_only_straight_on() {
        let shape = MemoryShape::default();
        let mut car = Memory::new(0.0);
        drive(&mut car, 0.0, 4.0, 1.5, 0.0);
        // Last seen at 30 m doing 1.5 m/s; a new thing 1.8 m on, where it stopped.
        let lead = [lost([30.0, 0.0], 9.5, [1.5, 0.0], &car)];
        assert!(inherit([31.8, 0.1], 10.0, &lead, 0.5, &shape).is_some_and(|m| m.moved));
        // One coming the other way, last seen 2.5 m beside a parked car: not its memory.
        let oncoming = [lost([20.0, 2.5], 9.5, [-1.5, 0.0], &car)];
        assert!(inherit([20.0, 0.0], 10.0, &oncoming, 0.5, &shape).is_none());
    }
}

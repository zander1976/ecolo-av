//! Pass or wait behind (TODO 0.8 row 5e). Ben, 19 Dec: "if the car is moving and stopps
//! then we don't want to [pass] ... if its setting not moving like something in the way
//! not like traffic". The car may always go round something in the way; it never jumps
//! traffic.
//!
//! ```text
//!   our lane ════════════════════════════════════════════════▶
//!        car ▶        ■ box (never moved)       go round (the planner's pass)
//!        car ▶        ▣ car (moved, then stopped)   wait behind it, in the lane
//!        car ▶        ▣ ▣ │ stop line           a queue: wait, though never seen moving
//! ```
//!
//! | Kind | Moved, then stopped | Never seen moving |
//! |---|---|---|
//! | car, truck, bus, bike | traffic: wait behind | in the way: go round |
//! | person | wait | wait; go round after `person_patience` s still, slowly |
//! | animal | wait | wait |
//! | box, cone, any other name | traffic: wait | go round |
//! | not named | by its size: a person's shape is a person; else as a box | |
//!
//! | Also waits | When |
//! |---|---|
//! | not sure yet | never moved, followed under `settle` s: it may still go |
//! | a queue | a vehicle (or anything car-wide, `maybe_vehicle` m or more) never seen moving, with a stop line or a junction from its middle to `mark_ahead` m on (or `mark_behind` m back); or in a row (`row_gap` m apart or less) with one that waits as traffic or a queue |
//!
//! Only what stands in the car's own lane counts: its middle within half the car,
//! `margin` m and half its own size of the lane's centre (`no_lane_margin` without a lane
//! map, where the line is the plan itself), from the front bumper out to the road's end.
//! What moves along the lane is traffic too: the moving stop
//! ([`crate::paths::moving_ahead`]) follows it, and the car never pulls out to pass it
//! (19 Dec, Ravensim: the planner's pass went round a lead car driving 1.5 m/s).
//!
//! The answer is a stop behind the nearest thing that waits, `gap` m short of it; and a
//! slow speed while going round a person, or anything where there is no lane map (a lot:
//! no lanes to keep to). The node also ends the stop before the planner's pass pulls out.

use crate::hypot;
use crate::paths::Point;

/// What a thing is, for this rule (from its camera name, or its shape).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A car, truck, bus, motorcycle or bicycle.
    Vehicle,
    /// A person.
    Person,
    /// An animal.
    Animal,
    /// Any other name: a cone, a box, a sign.
    Static,
    /// Not named.
    Unknown,
}

impl Kind {
    /// The kind of a camera name (COCO's), any case.
    #[must_use]
    pub fn of(name: &str) -> Kind {
        match name.to_ascii_lowercase().as_str() {
            "" | "unknown" => Kind::Unknown,
            "car" | "truck" | "bus" | "motorcycle" | "bicycle" | "cyclist" | "train" => {
                Kind::Vehicle
            }
            "person" => Kind::Person,
            "bird" | "cat" | "dog" | "horse" | "sheep" | "cow" | "elephant" | "bear" | "zebra"
            | "giraffe" | "animal" => Kind::Animal,
            _ => Kind::Static,
        }
    }
}

/// Why the car waits behind something.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Why {
    /// It moved, then stopped: traffic.
    Traffic,
    /// Never seen moving, but at a stop line or junction, or in a row with traffic.
    Queue,
    /// A person standing in the lane.
    Person,
    /// An animal in the lane.
    Animal,
    /// Followed too short a time to tell.
    Unsure,
    /// Standing in the lane, and going round is off (`go_round: false`): wait behind it.
    NoPass,
}

impl Why {
    /// Its words, for the status's warnings.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Why::Traffic => "a stopped vehicle (traffic)",
            Why::Queue => "a queue at a stop line or junction",
            Why::Person => "a person standing in the lane",
            Why::Animal => "an animal in the lane",
            Why::Unsure => "something not yet known",
            Why::NoPass => "something standing in the lane (passing is off)",
        }
    }

    /// Traffic or a queue (the stop's reason `traffic`); else something standing in the
    /// lane (`standing`).
    #[must_use]
    pub fn is_traffic(self) -> bool {
        matches!(self, Why::Traffic | Why::Queue)
    }
}

/// What to do about one thing in the lane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Go round it (the planner's pass, the oncoming-lane hold first).
    GoRound,
    /// Go round it, slowly (a person still a long time).
    GoRoundSlowly,
    /// Wait behind it.
    Wait(Why),
}

/// The rule's numbers. m, s, m/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrafficSettings {
    /// s a thing never seen moving must be followed before it counts as in the way.
    pub settle: f64,
    /// s a person must stand still before the car goes round them.
    pub person_patience: f64,
    /// s behind something before the status says so (a warning).
    pub long_wait: f64,
    /// m from a thing's middle on to a stop line or junction: a queue.
    pub mark_ahead: f64,
    /// m back from its middle.
    pub mark_behind: f64,
    /// m between two things in a row (the far edge to the next's near edge).
    pub row_gap: f64,
    /// m: an unnamed thing this wide or long may be a vehicle (a car seen from behind).
    pub maybe_vehicle: f64,
    /// m: an unnamed thing no wider, and `person_height` tall, is taken as a person.
    pub person_width: f64,
    /// m: (lowest, highest) a person's height. The cubes are 0.25 m: a 1 m box reads
    /// 1.25 m, so the lowest is over that (19 Dec, Ravensim: the box waited as a person).
    /// A shorter person unnamed is a box; the camera's name, or moving, still makes one.
    pub person_height: (f64, f64),
    /// m along the lane between a new thing and one already gone round: a piece of it.
    pub piece_gap: f64,
    /// m beyond half the car and half the thing: still in the lane.
    pub margin: f64,
    /// m behind base_link (the rear axle): a thing gone round slowly keeps the slow speed
    /// until it is this far behind ...
    pub keep_behind: f64,
    /// m ... or this far to a side.
    pub keep_across: f64,
    /// m past the bumper: out in the other lane, a person standing this close is passed
    /// slowly, not stood beside.
    pub out_reach: f64,
    /// Go round what stands in a lane (the planner's pass into the other lane). False: wait
    /// behind it instead, and say so (the real car, Ben 23 Dec: the pass pulls out on
    /// "nothing seen within 30 m" and has no abort; audit 23 Dec, section 9). Where there
    /// is no lane map (a lot), going round is always allowed: there is no other lane.
    pub go_round: bool,
    /// rad: how far the lane's line may be turned (the map's heading): the margin shrinks
    /// by this much a metre ahead, to none (the car's own half width and the thing's).
    pub yaw_doubt: f64,
    /// m, the same without a lane map (the line is the plan, which bends round things; 0.8
    /// until 20 Dec counted a course's gate cones, 1.5 m beside the plan, and slowed the car
    /// through each gate).
    pub no_lane_margin: f64,
    /// m/s: the speed while going round a person.
    pub slow: f64,
    /// m/s: the speed while going round anything where there is no lane map (a lot).
    pub lot_slow: f64,
    /// m before the thing the slow speed begins.
    pub slow_before: f64,
    /// m more lane edge for the thing the car already waits behind: the heading's doubt
    /// (19 Dec, Ravensim: the global pose's yaw swung ±7° standing, so a stopped car 30 m
    /// on slid in and out of the lane and the car went, then stopped, then went).
    pub hold_margin: f64,
}

impl Default for TrafficSettings {
    fn default() -> Self {
        Self {
            settle: 2.0,
            person_patience: 30.0,
            long_wait: 60.0,
            mark_ahead: 6.0,
            mark_behind: 2.0,
            row_gap: 8.0,
            maybe_vehicle: 0.9,
            person_width: 0.8,
            person_height: (1.4, 2.2),
            piece_gap: 1.0,
            yaw_doubt: 0.035,
            out_reach: 3.0,
            keep_behind: 2.0,
            keep_across: 4.0,
            margin: 0.3,
            no_lane_margin: 0.3,
            slow: 0.5,
            lot_slow: 1.0,
            slow_before: 8.0,
            hold_margin: 1.0,
            go_round: true,
        }
    }
}

impl TrafficSettings {
    /// Whether a thing this big (m) has a person's shape: narrow, and as tall as one.
    #[must_use]
    pub fn person_shaped(&self, length: f64, width: f64, height: f64) -> bool {
        length.max(width) <= self.person_width
            && (self.person_height.0..=self.person_height.1).contains(&height)
    }
}

/// One thing that stands (not the moving hold's), in base_link.
#[derive(Debug, Clone, PartialEq)]
pub struct Standing {
    /// Its id on `/world/things`.
    pub id: u32,
    /// Its name (`named`, the last the cameras gave it).
    pub kind: Kind,
    /// m, base_link.
    pub at: Point,
    /// m.
    pub length: f64,
    /// m.
    pub width: f64,
    /// m.
    pub height: f64,
    /// rad: the way its `length` runs, in base_link (the things' boxes lie along odom's
    /// axes: minus the car's yaw).
    pub yaw: f64,
    /// It has really moved (`moved`).
    pub moved: bool,
    /// s it has stood (`still_for`).
    pub still_for: f64,
    /// It moves now (the moving hold's, long enough): followed, never passed.
    pub moving: bool,
    /// The car already waits behind it (last tick's wait): its lane is `hold_margin` wider.
    pub waited: bool,
}

impl Standing {
    /// m: half its longest side.
    /// m: half its box along a line running `heading` (base_link), and across it.
    fn halves(&self, heading: f64) -> (f64, f64) {
        let d = self.yaw - heading;
        let (sin, cos) = (d.sin().abs(), d.cos().abs());
        (
            (self.length * cos + self.width * sin) / 2.0,
            (self.length * sin + self.width * cos) / 2.0,
        )
    }

    /// Its kind for the rule: an unnamed one by its shape.
    fn seen_as(&self, s: &TrafficSettings) -> Kind {
        let side = self.length.max(self.width);
        match self.kind {
            Kind::Unknown if s.person_shaped(self.length, self.width, self.height) => Kind::Person,
            Kind::Unknown if side >= s.maybe_vehicle => Kind::Vehicle,
            kind => kind,
        }
    }
}

/// The road the car will drive, in base_link: the lane's centre (or the plan, without a
/// lane map) from the car, and the stop lines and junctions on it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Road<'a> {
    /// Points from the car on, base_link.
    pub line: &'a [Point],
    /// m along `line`: the stop lines and junctions.
    pub marks: &'a [f64],
    /// The line is a lane's centre from the lane map (else: the plan).
    pub lanes: bool,
    /// The car is out of its lane now (going round something): a thing not yet known
    /// doesn't stop it there; traffic, a queue, a person or an animal still do.
    pub out: bool,
}

/// The car: its front bumper (m ahead of base_link) and half its width, and the gap it
/// keeps behind what it waits for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    /// m ahead of base_link.
    pub front: f64,
    /// m.
    pub half_width: f64,
    /// m between the bumper and what it waits behind.
    pub gap: f64,
}

/// A thing in the lane: m along the line to its near edge, and what to do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InLane {
    /// Its id.
    pub id: u32,
    /// m along the line to its middle.
    pub along: f64,
    /// m along the line to its near edge.
    pub near: f64,
    /// m along the line to its far edge: past the bumper, it is ahead; beside the car
    /// (0 to the bumper) it is only gone round, never waited for.
    pub far: f64,
    /// What to do.
    pub verdict: Verdict,
}

/// The answer.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Answer {
    /// The nearest thing that waits: base_link travel to the stop behind it, and why.
    pub wait: Option<Wait>,
    /// Go round slowly: (m/s, m along where it begins).
    pub slow: Option<(f64, f64)>,
    /// The thing gone round slowly (its id).
    pub slow_for: Option<u32>,
    /// Going round a person: the planner's pass is wider than a box's (20 Dec).
    pub round_person: bool,
}

impl Answer {
    /// The slow speed kept past the thing it was for, until that thing is `keep_behind` m
    /// behind base_link (the rear axle), or gone from the list: beside the car the lane's
    /// line can lose it (19 Dec, Ravensim: the car sped up beside a person).
    #[must_use]
    pub fn kept_slow(
        mut self,
        last: Option<u32>,
        things: &[Standing],
        s: &TrafficSettings,
    ) -> Self {
        if self.slow.is_some() {
            return self;
        }
        let beside = last.filter(|id| {
            things
                .iter()
                .any(|t| t.id == *id && t.at.0 > -s.keep_behind && t.at.1.abs() < s.keep_across)
        });
        if let Some(id) = beside {
            self.slow = Some((s.slow, 0.0));
            self.slow_for = Some(id);
            self.round_person = true;
        }
        self
    }
}

/// A wait behind something.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wait {
    /// Its id.
    pub id: u32,
    /// m base_link travels before the stop (its near edge less the bumper and the gap).
    pub left: f64,
    /// m along the line to its near edge.
    pub near: f64,
    /// Why.
    pub why: Why,
    /// It moves: the moving stop follows it; only the pass's pull-out is stopped.
    pub follow: bool,
}

/// Where a point is against a line: its foot on the nearest segment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Foot {
    /// m along the line.
    pub along: f64,
    /// m off it, + left.
    pub off: f64,
    /// rad: the line's way there.
    pub heading: f64,
}

/// `p`'s foot on `line`. Before the line's start, the first segment runs on back (`along`
/// < 0: beside the car, the line starts at its rear axle); `None` past its end.
#[must_use]
pub fn along_line(line: &[Point], p: Point) -> Option<Foot> {
    let mut walked = 0.0;
    // (distance, the foot, off the line's ends)
    let mut best: Option<(f64, Foot, bool)> = None;
    let last = line.len().saturating_sub(2);
    for (i, w) in line.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len = hypot(dx, dy);
        if len <= 0.0 {
            continue;
        }
        let raw = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (len * len);
        let off_ends = i == last && raw > 1.0;
        let t = if i == 0 && raw < 0.0 {
            raw
        } else {
            raw.clamp(0.0, 1.0)
        };
        let (fx, fy) = (a.0 + t * dx, a.1 + t * dy);
        let d = hypot(p.0 - fx, p.1 - fy);
        if best.is_none_or(|(bd, ..)| d < bd) {
            // + left of the line's way.
            let side = if dx * (p.1 - a.1) - dy * (p.0 - a.0) >= 0.0 {
                d
            } else {
                -d
            };
            let foot = Foot {
                along: walked + t * len,
                off: side,
                heading: dy.atan2(dx),
            };
            best = Some((d, foot, off_ends));
        }
        walked += len;
    }
    best.filter(|b| !b.2).map(|(_, foot, _)| foot)
}

/// What to do about one thing: the table above. `queued`: at a stop line or junction, or
/// in a row with traffic.
#[must_use]
pub fn verdict(t: &Standing, queued: bool, s: &TrafficSettings) -> Verdict {
    let kind = t.seen_as(s);
    if t.moving {
        return Verdict::Wait(Why::Traffic);
    }
    if t.moved {
        return Verdict::Wait(match kind {
            Kind::Person => Why::Person,
            Kind::Animal => Why::Animal,
            _ => Why::Traffic,
        });
    }
    if t.still_for < s.settle {
        return Verdict::Wait(Why::Unsure);
    }
    match kind {
        Kind::Person if t.still_for >= s.person_patience => Verdict::GoRoundSlowly,
        Kind::Person => Verdict::Wait(Why::Person),
        Kind::Animal => Verdict::Wait(Why::Animal),
        Kind::Vehicle if queued => Verdict::Wait(Why::Queue),
        _ => Verdict::GoRound,
    }
}

/// Every standing thing in the car's lane, nearest first, each with its verdict.
#[must_use]
pub fn in_lane(things: &[Standing], road: &Road, body: &Body, s: &TrafficSettings) -> Vec<InLane> {
    let margin = if road.lanes {
        s.margin
    } else {
        s.no_lane_margin
    };
    // Along from the car's own foot (base_link's): the lane's line may start beside or
    // ahead of it.
    let origin = along_line(road.line, (0.0, 0.0)).map_or(0.0, |f| f.along);
    // (the thing, m along to its middle, to its near edge, to its far edge)
    let mut found: Vec<(&Standing, f64, f64, f64)> = things
        .iter()
        .filter_map(|t| {
            let foot = along_line(road.line, t.at)?;
            let (on, across) = t.halves(foot.heading);
            // Traffic waited for keeps its place (a lead's heading swings); a thing that
            // never moved doesn't (19 Dec: a stop sign's post, once read as in the lane,
            // stayed in it).
            let held = if t.waited && t.moved {
                s.hold_margin
            } else {
                0.0
            };
            let along = foot.along - origin;
            // The map's heading wanders a few degrees (the global pose's yaw): far off, the
            // lane's line is that much off sideways, so only what is surely in it counts;
            // near, the whole margin (19 Dec, Ravensim: a stop sign's post 2 m off the
            // centre, 24 m ahead, read as in the lane).
            let doubt = (s.yaw_doubt * along.max(0.0)).min(margin);
            let inside = foot.off.abs() <= body.half_width + margin + held + across - doubt;
            let (near, far) = (along - on, along + on);
            (inside && far > 0.0).then_some((t, along, near, far))
        })
        .collect();
    found.sort_by(|a, b| a.2.total_cmp(&b.2));
    let marked = |along: f64| {
        road.marks
            .iter()
            .any(|&m| m >= along - s.mark_behind && m <= along + s.mark_ahead)
    };
    // First each on its own; then a row takes a queue from any member that is traffic
    // or a queue (the back of a queue we did not see form).
    let mut verdicts: Vec<Verdict> = found
        .iter()
        .map(|(t, along, near, _)| {
            let shaped = matches!(t.seen_as(s), Kind::Person | Kind::Animal);
            // Beside the car or just ahead of its bumper.
            let close = *near <= body.front + s.out_reach;
            match verdict(t, marked(*along + origin), s) {
                // Out in the other lane: stopping there for a new piece of what it
                // passes is worse (19 Dec, Ravensim: a parked car seen anew as the car
                // drew beside).
                Verdict::Wait(Why::Unsure) if road.out && !shaped => Verdict::GoRound,
                // Nor for what looks like a queue only once the car is beside it: the place
                // on the map drifts (26 Dec: a parked car 8 m before the stop line). A
                // queue further on is still waited for.
                Verdict::Wait(Why::Queue) if road.out && close => Verdict::GoRound,
                // A person or animal who never moved, close by: passed slowly from
                // there, not stood beside in the oncoming lane. Further on, still a
                // wait (19 Dec: the car drifted out while it came up behind one).
                Verdict::Wait(Why::Unsure | Why::Person | Why::Animal)
                    if road.out && !t.moved && close =>
                {
                    Verdict::GoRoundSlowly
                }
                v => v,
            }
        })
        .collect();
    // A new piece (not yet settled) beside something already gone round is a piece of it:
    // the side of a parked car coming into view as the car pulls out (19 Dec, Ravensim:
    // the car slowed, once stood 8 s, for each). One shaped like a person there (a slice
    // of a car's cabin is 0.4 m wide and 1.8 m tall; or a person by a parked car) is
    // gone round slowly; a person standing alone is still waited for.
    let settled: Vec<(f64, f64)> = found
        .iter()
        .zip(&verdicts)
        .filter(|(_, v)| matches!(v, Verdict::GoRound))
        .map(|((_, _, near, far), _)| (*near, *far))
        .collect();
    for ((t, _, near, far), v) in found.iter().zip(verdicts.iter_mut()) {
        let piece = settled
            .iter()
            .any(|(n, f)| (near - f).max(n - far) <= s.piece_gap);
        if !piece {
            continue;
        }
        let shaped = matches!(t.seen_as(s), Kind::Person | Kind::Animal);
        *v = match *v {
            Verdict::Wait(Why::Unsure) if !shaped => Verdict::GoRound,
            Verdict::Wait(Why::Unsure | Why::Person) if shaped && !t.moved => {
                Verdict::GoRoundSlowly
            }
            v => v,
        };
    }
    // Going round off on a road with lanes: wait behind what would be gone round.
    if !s.go_round && road.lanes {
        for ((t, ..), v) in found.iter().zip(verdicts.iter_mut()) {
            *v = match (*v, t.seen_as(s)) {
                (Verdict::GoRound | Verdict::GoRoundSlowly, Kind::Person) => {
                    Verdict::Wait(Why::Person)
                }
                (Verdict::GoRound | Verdict::GoRoundSlowly, Kind::Animal) => {
                    Verdict::Wait(Why::Animal)
                }
                (Verdict::GoRound | Verdict::GoRoundSlowly, _) => Verdict::Wait(Why::NoPass),
                (v, _) => v,
            };
        }
    }
    let queues = |v: &Verdict| matches!(v, Verdict::Wait(Why::Traffic | Why::Queue));
    let mut start = 0;
    while start < found.len() {
        let mut end = start + 1;
        while end < found.len() {
            if found[end].2 - found[end - 1].3 > s.row_gap {
                break;
            }
            end += 1;
        }
        if verdicts[start..end].iter().any(queues) {
            for (k, v) in verdicts.iter_mut().enumerate().take(end).skip(start) {
                let vehicle = found[k].0.seen_as(s) == Kind::Vehicle;
                if vehicle && matches!(v, Verdict::GoRound) {
                    *v = Verdict::Wait(Why::Queue);
                }
            }
        }
        start = end;
    }
    found
        .iter()
        .zip(verdicts)
        .map(|((t, along, near, far), verdict)| InLane {
            id: t.id,
            along: *along,
            near: *near,
            far: *far,
            verdict,
        })
        .collect()
}

/// The answer for the things standing in the lane: wait behind the nearest that waits;
/// go round slowly before a person (or, without a lane map, anything) the car passes.
#[must_use]
pub fn decide(things: &[Standing], road: &Road, body: &Body, s: &TrafficSettings) -> Answer {
    let lane = in_lane(things, road, body, s);
    let moving: Vec<u32> = things.iter().filter(|t| t.moving).map(|t| t.id).collect();
    // Waits only for what is ahead of the bumper; beside the car, only the slow speed.
    let wait = lane
        .iter()
        .filter(|t| t.far > body.front)
        .find_map(|t| match t.verdict {
            Verdict::Wait(why) => Some(Wait {
                follow: moving.contains(&t.id),
                id: t.id,
                left: t.near - body.front - body.gap,
                near: t.near,
                why,
            }),
            _ => None,
        });
    let slow = lane
        .iter()
        .take_while(|t| wait.is_none_or(|w| t.near < w.near))
        .find_map(|t| match t.verdict {
            Verdict::GoRoundSlowly => Some(((s.slow, t.near - s.slow_before), t.id, true)),
            Verdict::GoRound if !road.lanes => {
                Some(((s.lot_slow, t.near - s.slow_before), t.id, false))
            }
            _ => None,
        });
    Answer {
        wait,
        slow: slow.map(|(v, _, _)| v),
        slow_for: slow.map(|(_, id, _)| id),
        round_person: slow.is_some_and(|(_, _, person)| person),
    }
}

/// m base_link travels before the stop, cut short where the planner's pass leaves the
/// lane (`pass`: m along the road ahead where it goes out, and where it is back) when that
/// pass goes beside the thing waited for: no pull-out. `back`: m short of the pass's start.
/// A thing that moves (`follow`) is the moving stop's: only the pull-out is stopped
/// (infinity: no stop).
#[must_use]
pub fn before_the_pass(wait: &Wait, pass: Option<(f64, f64)>, back: f64) -> f64 {
    match pass {
        Some((out, back_in)) if out < wait.near && back_in > wait.near => {
            if wait.follow {
                out - back
            } else {
                wait.left.min(out - back)
            }
        }
        _ if wait.follow => f64::INFINITY,
        _ => wait.left,
    }
}

/// The things once taken as people by their shape: one stays a person while it is listed.
/// Near, the lidar sees more of a post or a person (1.1 m across at 3 m off): by its shape
/// alone it turned into a vehicle never seen moving, and was gone round at full speed. If
/// unsure, wait.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct People {
    ids: Vec<u32>,
}

impl People {
    /// None yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// One tick: the unnamed things once person-shaped are named people; the ids no
    /// longer listed are forgotten.
    pub fn keep(&mut self, things: &mut [Standing], s: &TrafficSettings) {
        self.ids.retain(|id| things.iter().any(|t| t.id == *id));
        for t in things.iter_mut().filter(|t| t.kind == Kind::Unknown) {
            if self.ids.contains(&t.id) {
                t.kind = Kind::Person;
            } else if t.seen_as(s) == Kind::Person {
                self.ids.push(t.id);
                t.kind = Kind::Person;
            }
        }
    }
}

/// How long the car has waited behind the same thing; over `long_wait` s it says so.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Patience {
    since: Option<(u32, f64)>,
}

impl Patience {
    /// No wait yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// One tick at `now`: waiting behind `wait` (or not). A warning once it is over
    /// `long_wait` s behind the same thing.
    pub fn update(&mut self, now: f64, wait: Option<&Wait>, long_wait: f64) -> Option<String> {
        let Some(w) = wait else {
            self.since = None;
            return None;
        };
        let since = match self.since {
            Some((id, since)) if id == w.id => since,
            _ => now,
        };
        self.since = Some((w.id, since));
        let waited = now - since;
        (waited >= long_wait).then(|| {
            format!(
                "waiting {waited:.0} s behind {}: not passing (a person may drive round)",
                w.why.as_str()
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_person_seen_wider_near_stays_a_person() {
        let s = TrafficSettings::default();
        let mut people = People::new();
        let mut far = [thing(4, "", 10.0, false, 20.0)];
        far[0].length = 0.5;
        far[0].width = 0.6;
        far[0].height = 1.7;
        people.keep(&mut far, &s);
        assert_eq!(far[0].kind, Kind::Person);
        let mut near = far.clone();
        near[0].kind = Kind::Unknown;
        near[0].length = 1.1;
        near[0].width = 1.0;
        assert_eq!(near[0].seen_as(&s), Kind::Vehicle);
        people.keep(&mut near, &s);
        assert_eq!(near[0].kind, Kind::Person);
        // Gone from the list: forgotten.
        people.keep(&mut [], &s);
        let mut back = far;
        back[0].kind = Kind::Unknown;
        back[0].length = 1.1;
        people.keep(&mut back, &s);
        assert_eq!(back[0].kind, Kind::Unknown);
    }

    fn straight() -> Vec<Point> {
        (0..=80).map(|i| (f64::from(i) * 0.5, 0.0)).collect()
    }

    fn thing(id: u32, kind: &str, x: f64, moved: bool, still_for: f64) -> Standing {
        let (length, width, height) = match Kind::of(kind) {
            Kind::Vehicle => (4.5, 1.8, 1.5),
            Kind::Person => (0.5, 0.5, 1.7),
            _ => (1.0, 1.0, 1.0),
        };
        Standing {
            id,
            kind: Kind::of(kind),
            at: (x, 0.0),
            length,
            width,
            height,
            yaw: 0.0,
            moved,
            still_for,
            moving: false,
            waited: false,
        }
    }

    const BODY: Body = Body {
        front: 2.0,
        half_width: 0.5,
        gap: 2.0,
    };

    fn road<'a>(line: &'a [Point], marks: &'a [f64]) -> Road<'a> {
        Road {
            line,
            marks,
            lanes: true,
            out: false,
        }
    }

    fn one(t: Standing, marks: &[f64]) -> Answer {
        let line = straight();
        decide(
            &[t],
            &road(&line, marks),
            &BODY,
            &TrafficSettings::default(),
        )
    }

    #[test]
    fn kinds_by_name() {
        assert_eq!(Kind::of("Car"), Kind::Vehicle);
        assert_eq!(Kind::of("bicycle"), Kind::Vehicle);
        assert_eq!(Kind::of("person"), Kind::Person);
        assert_eq!(Kind::of("dog"), Kind::Animal);
        assert_eq!(Kind::of("traffic cone"), Kind::Static);
        assert_eq!(Kind::of("unknown"), Kind::Unknown);
    }

    #[test]
    fn the_table() {
        let s = TrafficSettings::default();
        let v = |kind: &str, moved: bool, still: f64| {
            verdict(&thing(1, kind, 20.0, moved, still), false, &s)
        };
        // Moved, then stopped.
        assert_eq!(v("car", true, 10.0), Verdict::Wait(Why::Traffic));
        assert_eq!(v("bicycle", true, 10.0), Verdict::Wait(Why::Traffic));
        assert_eq!(v("person", true, 100.0), Verdict::Wait(Why::Person));
        assert_eq!(v("dog", true, 10.0), Verdict::Wait(Why::Animal));
        assert_eq!(v("unknown", true, 10.0), Verdict::Wait(Why::Traffic));
        // Never seen moving.
        assert_eq!(v("car", false, 10.0), Verdict::GoRound);
        assert_eq!(v("traffic cone", false, 10.0), Verdict::GoRound);
        assert_eq!(v("unknown", false, 10.0), Verdict::GoRound);
        assert_eq!(v("person", false, 10.0), Verdict::Wait(Why::Person));
        assert_eq!(v("person", false, 31.0), Verdict::GoRoundSlowly);
        assert_eq!(v("dog", false, 1000.0), Verdict::Wait(Why::Animal));
        // Not sure yet.
        assert_eq!(v("car", false, 1.0), Verdict::Wait(Why::Unsure));
        // A queue.
        let queued = verdict(&thing(1, "car", 20.0, false, 10.0), true, &s);
        assert_eq!(queued, Verdict::Wait(Why::Queue));
        let cone = verdict(&thing(1, "traffic cone", 20.0, false, 10.0), true, &s);
        assert_eq!(cone, Verdict::GoRound);
    }

    #[test]
    fn an_unnamed_thing_by_its_shape() {
        let s = TrafficSettings::default();
        let mut post = thing(1, "unknown", 20.0, false, 10.0);
        (post.length, post.width, post.height) = (0.5, 0.5, 1.8);
        assert_eq!(verdict(&post, false, &s), Verdict::Wait(Why::Person));
        // A low box that size is not a person.
        post.height = 0.6;
        assert_eq!(verdict(&post, false, &s), Verdict::GoRound);
        // A car seen from behind (1 m wide): maybe a vehicle, so a queue at a stop line.
        let back = thing(1, "unknown", 20.0, false, 10.0);
        assert_eq!(verdict(&back, true, &s), Verdict::Wait(Why::Queue));
        assert_eq!(verdict(&back, false, &s), Verdict::GoRound);
    }

    #[test]
    fn traffic_is_waited_behind_at_the_gap() {
        let a = one(thing(4, "car", 20.0, true, 5.0), &[]);
        let w = a.wait.expect("a wait");
        assert_eq!((w.id, w.why), (4, Why::Traffic));
        // Its near edge 17.75 m along, less the bumper and the gap.
        assert!(
            (w.near - 17.75).abs() < 1e-9 && (w.left - 13.75).abs() < 1e-9,
            "{w:?}"
        );
        assert!(one(thing(4, "car", 20.0, false, 5.0), &[]).wait.is_none());
    }

    #[test]
    fn a_stopped_car_at_a_stop_line_is_a_queue_a_box_short_of_it_is_not() {
        let at_line = one(thing(1, "car", 22.0, false, 20.0), &[25.0]);
        assert_eq!(at_line.wait.map(|w| w.why), Some(Why::Queue));
        // pass-oncoming's box, 7.7 m short of the road world's line: in the way.
        let box_ = one(thing(1, "unknown", 17.3, false, 20.0), &[25.0]);
        assert!(box_.wait.is_none());
    }

    #[test]
    fn the_back_of_a_queue_waits_too() {
        let line = straight();
        let s = TrafficSettings::default();
        // Two parked cars never seen moving, 2 m apart, a stop line at the first: both
        // queue. With no line, both are parked: go round.
        let cars = [
            thing(1, "car", 15.0, false, 30.0),
            thing(2, "car", 21.5, false, 30.0),
        ];
        let lane = in_lane(&cars, &road(&line, &[24.0]), &BODY, &s);
        assert!(
            lane.iter().all(|t| t.verdict == Verdict::Wait(Why::Queue)),
            "{lane:?}"
        );
        let lane = in_lane(&cars, &road(&line, &[]), &BODY, &s);
        assert!(
            lane.iter().all(|t| t.verdict == Verdict::GoRound),
            "{lane:?}"
        );
        // The front one moved then stopped: the one behind it queues.
        let cars = [
            thing(1, "car", 15.0, false, 30.0),
            thing(2, "car", 21.5, true, 30.0),
        ];
        let a = decide(&cars, &road(&line, &[]), &BODY, &s);
        assert_eq!(a.wait.map(|w| (w.id, w.why)), Some((1, Why::Queue)));
        // A long way apart: not a row.
        let cars = [
            thing(1, "car", 10.0, false, 30.0),
            thing(2, "car", 30.0, true, 30.0),
        ];
        let lane = in_lane(&cars, &road(&line, &[]), &BODY, &s);
        assert_eq!(lane[0].verdict, Verdict::GoRound);
    }

    #[test]
    fn with_going_round_off_a_road_waits_behind_what_it_would_pass() {
        let line = straight();
        let on = TrafficSettings::default();
        let off = TrafficSettings {
            go_round: false,
            ..on
        };
        let cone = [thing(1, "traffic cone", 15.0, false, 30.0)];
        let person = [thing(2, "person", 15.0, false, 40.0)];
        let lanes = road(&line, &[]);
        assert_eq!(
            in_lane(&cone, &lanes, &BODY, &on)[0].verdict,
            Verdict::GoRound
        );
        assert_eq!(
            in_lane(&cone, &lanes, &BODY, &off)[0].verdict,
            Verdict::Wait(Why::NoPass)
        );
        assert_eq!(
            in_lane(&person, &lanes, &BODY, &on)[0].verdict,
            Verdict::GoRoundSlowly
        );
        assert_eq!(
            in_lane(&person, &lanes, &BODY, &off)[0].verdict,
            Verdict::Wait(Why::Person)
        );
        let a = decide(&cone, &lanes, &BODY, &off);
        assert_eq!(a.wait.map(|w| (w.id, w.why)), Some((1, Why::NoPass)));
        assert!(a.slow.is_none());
        assert!(!Why::NoPass.is_traffic());
        // No lane map (a lot): going round is still allowed.
        let lot = Road {
            lanes: false,
            ..road(&line, &[])
        };
        assert_eq!(
            in_lane(&cone, &lot, &BODY, &off)[0].verdict,
            Verdict::GoRound
        );
    }

    #[test]
    fn only_the_lane_counts() {
        // Beside the lane (3 m left: the other lane), behind the car, past the road: none.
        let line = straight();
        let mut beside = thing(1, "car", 20.0, true, 5.0);
        beside.at.1 = 3.0;
        let behind = thing(2, "car", -5.0, true, 5.0);
        let far = thing(3, "car", 60.0, true, 5.0);
        // A car stopped across the lane, 2.5 m left of its middle: its 4.5 m reach in.
        let mut across = thing(5, "car", 20.0, true, 5.0);
        (across.at.1, across.yaw) = (2.5, std::f64::consts::FRAC_PI_2);
        let a = decide(
            std::slice::from_ref(&across),
            &road(&line, &[]),
            &BODY,
            &TrafficSettings::default(),
        );
        assert_eq!(a.wait.map(|w| w.id), Some(5));
        let a = decide(
            &[beside, behind, far],
            &road(&line, &[]),
            &BODY,
            &TrafficSettings::default(),
        );
        assert!(a.wait.is_none(), "{a:?}");
    }

    #[test]
    fn a_person_long_still_or_anything_without_lanes_is_passed_slowly() {
        let a = one(thing(1, "person", 20.0, false, 40.0), &[]);
        assert!(a.wait.is_none());
        // Round a person, the planner's pass goes wider (20 Dec).
        assert!(a.round_person);
        let (v, from) = a.slow.expect("slowly");
        assert!(
            (v - 0.5).abs() < 1e-9 && (from - 11.75).abs() < 1e-9,
            "{from}"
        );
        let line = straight();
        let lot = Road {
            line: &line,
            marks: &[],
            lanes: false,
            out: false,
        };
        let s = TrafficSettings::default();
        let a = decide(&[thing(1, "unknown", 20.0, false, 10.0)], &lot, &BODY, &s);
        assert!(a.wait.is_none() && a.slow.is_some_and(|(v, _)| (v - 1.0).abs() < 1e-9));
        assert!(!a.round_person, "a box in a lot is no person");
        // A gate's cone 1.5 m beside the plan: not in the way.
        let mut cone = thing(2, "traffic cone", 20.0, false, 10.0);
        (cone.length, cone.width, cone.at.1) = (0.3, 0.3, 1.5);
        assert_eq!(decide(&[cone], &lot, &BODY, &s), Answer::default());
        // With lanes, a box is passed at the planner's speed.
        assert!(one(thing(1, "unknown", 20.0, false, 10.0), &[])
            .slow
            .is_none());
    }

    #[test]
    fn the_stop_comes_before_the_pass_pulls_out() {
        let w = Wait {
            id: 1,
            left: 13.75,
            near: 17.75,
            why: Why::Traffic,
            follow: false,
        };
        // The pass goes out at 9 m and back at 26: beside it. Stop 1 m short of 9.
        assert!((before_the_pass(&w, Some((9.0, 26.0)), 1.0) - 8.0).abs() < 1e-9);
        // A pass round something else, done before it: the stop stays.
        assert!((before_the_pass(&w, Some((2.0, 12.0)), 1.0) - 13.75).abs() < 1e-9);
        assert!((before_the_pass(&w, None, 1.0) - 13.75).abs() < 1e-9);
        // A lead car driving on: never a stop of its own, but no pull-out beside it.
        let lead = Wait { follow: true, ..w };
        assert!(before_the_pass(&lead, None, 1.0).is_infinite());
        assert!(before_the_pass(&lead, Some((2.0, 12.0)), 1.0).is_infinite());
        assert!((before_the_pass(&lead, Some((9.0, 26.0)), 1.0) - 8.0).abs() < 1e-9);
    }

    #[test]
    fn far_off_only_what_is_surely_in_the_lane_counts() {
        // 0.85 m off the line, 0.4 m wide: near, inside the margin; 25 m on, the map's
        // heading may have turned the line that much, so not.
        let line = straight();
        let s = TrafficSettings::default();
        let post = |x: f64| {
            let mut t = thing(4, "unknown", x, false, 10.0);
            (t.length, t.width, t.at.1) = (0.4, 0.4, 0.85);
            t
        };
        assert_eq!(in_lane(&[post(4.0)], &road(&line, &[]), &BODY, &s).len(), 1);
        assert!(in_lane(&[post(25.0)], &road(&line, &[]), &BODY, &s).is_empty());
    }

    #[test]
    fn what_the_car_waits_behind_keeps_its_place_in_the_lane() {
        // 1.6 m off the line: out of the lane (0.5 + 0.3 + 0.5), unless already waited for.
        let mut car = thing(1, "unknown", 20.0, true, 10.0);
        car.at.1 = 1.6;
        assert!(one(car.clone(), &[]).wait.is_none());
        car.waited = true;
        assert!(one(car, &[]).wait.is_some());
    }

    #[test]
    fn out_in_the_other_lane_a_new_piece_does_not_stop_the_car_traffic_does() {
        let line = straight();
        let out = Road {
            line: &line,
            marks: &[],
            lanes: true,
            out: true,
        };
        let s = TrafficSettings::default();
        let new = thing(1, "unknown", 20.0, false, 0.5);
        assert!(decide(std::slice::from_ref(&new), &out, &BODY, &s)
            .wait
            .is_none());
        assert!(one(new, &[]).wait.is_some());
        let stopped = thing(2, "car", 20.0, true, 5.0);
        assert!(decide(&[stopped], &out, &BODY, &s).wait.is_some());
        // At a stop line: a queue ahead is waited for; what the car is beside is passed.
        let at_line = |x: f64| {
            let out = Road {
                marks: &[x + 3.0],
                ..out
            };
            decide(&[thing(4, "car", x, false, 5.0)], &out, &BODY, &s).wait
        };
        assert!(at_line(20.0).is_some());
        assert!(at_line(3.0).is_none());
        // A person standing close: slowly from there; further on, or one who walked and
        // stopped: wait.
        let person = thing(3, "person", 4.0, false, 5.0);
        let a = decide(std::slice::from_ref(&person), &out, &BODY, &s);
        assert!(a.wait.is_none() && a.slow.is_some());
        let far = thing(3, "person", 20.0, false, 5.0);
        assert!(decide(&[far], &out, &BODY, &s).wait.is_some());
        let walked = thing(4, "person", 20.0, true, 5.0);
        assert!(decide(&[walked], &out, &BODY, &s).wait.is_some());
    }

    #[test]
    fn beside_the_car_a_person_keeps_it_slow_and_never_stops_it() {
        // The bumper 2 m ahead of base_link; the person 1 m ahead of it, beside the car.
        let a = one(thing(1, "person", 1.0, false, 40.0), &[]);
        assert!(a.wait.is_none() && a.slow.is_some());
        let a = one(thing(2, "unknown", 0.8, true, 40.0), &[]);
        assert!(a.wait.is_none() && a.slow.is_none());
        // Out in the other lane, the lane's line starts ahead of the car (its foot on the
        // lane): a person beside the car's rear half still keeps it slow (19 Dec, Ravensim).
        let line: Vec<Point> = (3..=80).map(|i| (f64::from(i) * 0.5, -2.5)).collect();
        let mut person = thing(3, "person", 0.4, false, 40.0);
        person.at.1 = -2.5;
        let a = decide(
            &[person],
            &road(&line, &[]),
            &BODY,
            &TrafficSettings::default(),
        );
        assert!(a.wait.is_none() && a.slow.is_some());
    }

    #[test]
    fn a_new_piece_beside_something_gone_round_is_gone_round_too() {
        let s = TrafficSettings::default();
        let line = straight();
        let car = thing(1, "car", 15.0, false, 20.0);
        let mut piece = thing(2, "unknown", 17.6, false, 0.5);
        piece.length = 0.4;
        piece.width = 0.4;
        let lane = in_lane(&[car.clone(), piece.clone()], &road(&line, &[]), &BODY, &s);
        assert!(
            lane.iter().all(|t| t.verdict == Verdict::GoRound),
            "{lane:?}"
        );
        // Alone: wait. Shaped like a person beside it: slowly; alone, wait.
        let lane = in_lane(&[piece.clone()], &road(&line, &[]), &BODY, &s);
        assert_eq!(lane[0].verdict, Verdict::Wait(Why::Unsure));
        piece.height = 1.7;
        let lane = in_lane(&[car, piece.clone()], &road(&line, &[]), &BODY, &s);
        assert_eq!(lane[1].verdict, Verdict::GoRoundSlowly, "{lane:?}");
        let lane = in_lane(&[piece], &road(&line, &[]), &BODY, &s);
        assert!(matches!(lane[0].verdict, Verdict::Wait(_)), "{lane:?}");
    }

    #[test]
    fn the_slow_speed_lasts_until_the_person_is_behind_the_car() {
        let s = TrafficSettings::default();
        let mut person = thing(6, "person", 0.5, false, 40.0);
        person.at.1 = -2.8;
        let none = Answer::default();
        let kept = none.kept_slow(Some(6), std::slice::from_ref(&person), &s);
        assert_eq!((kept.slow, kept.slow_for), (Some((s.slow, 0.0)), Some(6)));
        // Beside them the pass stays wide: no narrower replan while passing.
        assert!(kept.round_person);
        person.at.0 = -2.5;
        assert!(none.kept_slow(Some(6), &[person], &s).slow.is_none());
        assert!(none.kept_slow(Some(6), &[], &s).slow.is_none());
    }

    #[test]
    fn a_lead_car_driving_on_is_traffic_and_followed() {
        let mut lead = thing(7, "unknown", 20.0, false, 0.0);
        lead.moving = true;
        let a = one(lead, &[]);
        let w = a.wait.expect("followed");
        assert!(w.follow && w.why == Why::Traffic);
    }

    #[test]
    fn a_long_wait_is_said() {
        let w = Wait {
            id: 3,
            left: 1.0,
            near: 5.0,
            why: Why::Traffic,
            follow: false,
        };
        let mut p = Patience::new();
        assert!(p.update(0.0, Some(&w), 60.0).is_none());
        assert!(p.update(59.0, Some(&w), 60.0).is_none());
        let said = p.update(61.0, Some(&w), 60.0).expect("said");
        assert!(said.contains("61 s") && said.contains("traffic"), "{said}");
        // Another thing, or none: from 0 again.
        let other = Wait { id: 4, ..w };
        assert!(p.update(62.0, Some(&other), 60.0).is_none());
        assert!(p.update(63.0, None, 60.0).is_none());
    }

    #[test]
    fn along_a_line() {
        let line = straight();
        let foot = along_line(&line, (10.2, 1.5)).expect("on it");
        assert!((foot.along - 10.2).abs() < 1e-9 && (foot.off - 1.5).abs() < 1e-9);
        assert!(foot.heading.abs() < 1e-12);
        let right = along_line(&line, (10.0, -2.0)).expect("on it");
        assert!((right.off + 2.0).abs() < 1e-9);
        let behind = along_line(&line, (-1.0, 0.5)).expect("the first segment runs back");
        assert!((behind.along + 1.0).abs() < 1e-9 && (behind.off - 0.5).abs() < 1e-9);
        assert!(along_line(&line, (41.0, 0.0)).is_none());
    }
}

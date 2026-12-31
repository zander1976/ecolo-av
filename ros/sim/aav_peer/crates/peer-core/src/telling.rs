//! What this vehicle tells the others it sees, and how its own view gets onto the shared map
//! (`docs/designs/2026-12-28_hints-between-vehicles.md`). [`crate::hints`] is the other half:
//! what it does with what it hears.
//!
//! | Told | Not told |
//! |---|---|
//! | a thing the camera named: a person, a car, a cyclist, a cone | an unnamed thing that never moved: a wall, a bush, a bin |
//! | a thing that really moved, named or not | what it isn't sure of ([`LEAST_CONFIDENCE`]) |
//! | with when it was **last seen**, not now | what it lost sight of over [`STILL_SEEN`] ago |
//! | at most [`crate::hints::MOST_EACH`], the nearest first | another vehicle of the world: it says itself where it is |

use crate::body::{BodyKind, Seconds, Size, State};
use crate::hints::{Degree, Hint, HintBook, Seen, Warning, MOST_EACH};

/// 0 to 1: a thing less sure than this isn't told.
pub const LEAST_CONFIDENCE: f64 = 0.5;
/// A thing not seen for longer than this isn't in view: it is neither told nor "mine". The
/// tracker keeps it a few seconds, but a hint of it is then worth more than my memory.
pub const STILL_SEEN: Seconds = Seconds(0.5);
/// m: a vehicle seen this near a vehicle of the world is that vehicle.
pub const THAT_VEHICLE: f64 = 2.5;

/// A place on the ground and a heading.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Planar {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

/// The way from a vehicle's own frame (odom) onto the shared map: where it is in both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OntoMap {
    pub own: Planar,
    pub map: Planar,
    /// m: one sigma of its own place on the map.
    pub sigma: f64,
    /// rad: one sigma of its own heading on the map.
    pub heading_sigma: f64,
}

/// One thing this vehicle sees, in its own frame (`aav_interfaces/Thing`).
#[derive(Clone, Debug, PartialEq)]
pub struct Sighting {
    pub number: u32,
    /// The camera's name for it, or anything else for none.
    pub name: String,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
    pub size: Size,
    pub sigma: f64,
    pub confidence: f64,
    /// Wall clock.
    pub last_seen: Seconds,
    pub moved: bool,
}

/// A name the cameras give, as a kind of the shared world.
#[must_use]
pub fn kind_of(name: &str) -> BodyKind {
    match name {
        "person" | "pedestrian" => BodyKind::Person,
        "car" | "truck" | "bus" | "motorcycle" | "vehicle" => BodyKind::Car,
        "bicycle" | "cyclist" | "bike" => BodyKind::Cyclist,
        n if n.contains("cone") => BodyKind::Cone,
        _ => BodyKind::Other,
    }
}

impl OntoMap {
    /// A frame that is the map already (the drone's list).
    pub const SAME: Self = Self {
        own: Planar {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        },
        map: Planar {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        },
        sigma: 0.0,
        heading_sigma: 0.0,
    };

    /// A sighting as the first-hand hint `observer` signs. Its doubt is the sighting's own,
    /// the vehicle's about its place, and its heading's, which grows with the distance.
    #[must_use]
    pub fn hint(&self, observer: &str, s: &Sighting) -> Hint {
        let turn = self.map.yaw - self.own.yaw;
        let (sin, cos) = turn.sin_cos();
        let turned = |x: f64, y: f64| (x * cos - y * sin, x * sin + y * cos);
        let (dx, dy) = (s.x - self.own.x, s.y - self.own.y);
        let (x, y) = turned(dx, dy);
        let (vx, vy) = turned(s.vx, s.vy);
        // A slow thing's speed is mostly the tracker's noise, and 5 s of it is a wrong place.
        let walks = s.moved || vx.hypot(vy) > 0.5;
        let (vx, vy) = if walks { (vx, vy) } else { (0.0, 0.0) };
        Hint {
            observer: observer.to_owned(),
            number: s.number,
            kind: kind_of(&s.name),
            seen_at: s.last_seen,
            state: State {
                vx,
                vy,
                ..State::at(self.map.x + x, self.map.y + y, turn)
            },
            size: s.size,
            sigma: s
                .sigma
                .hypot(self.sigma)
                .hypot(self.heading_sigma * dx.hypot(dy)),
            confidence: s.confidence,
            degree: Degree::Second,
        }
    }
}

/// What I see now, on the map, and what of it I tell.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct View {
    /// What I need no hint of.
    pub mine: Vec<Seen>,
    /// First-hand hints to send, the nearest first.
    pub told: Vec<Hint>,
}

/// `sightings` as the vehicle `observer` sees them at `now`. `vehicles` are the bodies of
/// the shared world that are vehicles, this one too (x, y).
#[must_use]
pub fn view(
    observer: &str,
    onto_map: &OntoMap,
    sightings: &[Sighting],
    vehicles: &[(f64, f64)],
    now: Seconds,
) -> View {
    let in_view = sightings
        .iter()
        .filter(|s| now.0 - s.last_seen.0 <= STILL_SEEN.0)
        .map(|s| (s, onto_map.hint(observer, s)));
    let mut view = View::default();
    for (s, hint) in in_view {
        view.mine.push(Seen {
            kind: hint.kind,
            x: hint.state.x,
            y: hint.state.y,
            sigma: hint.sigma,
            size: hint.size,
            yaw: hint.state.yaw,
        });
        let worth_it = hint.kind != BodyKind::Other || s.moved;
        if worth_it
            && s.confidence >= LEAST_CONFIDENCE
            && !is_a_vehicle_of_the_world(hint.kind, &hint.state, vehicles)
        {
            view.told.push(hint);
        }
    }
    let far = |h: &Hint| h.state.distance_to(onto_map.map.x, onto_map.map.y);
    view.told.sort_by(|a, b| far(a).total_cmp(&far(b)));
    view.told.truncate(MOST_EACH);
    view
}

/// What to show of what I was told: not what I see myself, and not a vehicle of the shared
/// world. The one behind me sees my own car, and tells me so.
#[must_use]
pub fn to_show(
    book: &HintBook,
    mine: &[Seen],
    vehicles: &[(f64, f64)],
    now: Seconds,
) -> Vec<Warning> {
    let mut warnings = book.warnings(mine, now);
    warnings.retain(|w| !is_a_vehicle_of_the_world(w.kind, &w.state, vehicles));
    warnings
}

/// Whether a thing of this kind here is a vehicle that already says where it is. Never a
/// person, a cyclist or a cone, however near one: somebody beside a car is news.
#[must_use]
pub fn is_a_vehicle_of_the_world(kind: BodyKind, at: &State, vehicles: &[(f64, f64)]) -> bool {
    matches!(kind, BodyKind::Car | BodyKind::Drone | BodyKind::Other)
        && vehicles
            .iter()
            .any(|&(x, y)| at.distance_to(x, y) <= THAT_VEHICLE)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    const NOW: Seconds = Seconds(1000.0);

    fn thing(number: u32, name: &str, x: f64) -> Sighting {
        Sighting {
            number,
            name: name.into(),
            x,
            y: 0.0,
            vx: 0.0,
            vy: 0.0,
            size: Size::PERSON,
            sigma: 0.3,
            confidence: 0.9,
            last_seen: NOW,
            moved: false,
        }
    }

    #[test]
    fn a_thing_goes_onto_the_map_with_the_cars_own_doubt() {
        // The car is at (2, 0) in odom, at (100, 50) facing north on the map.
        let onto = OntoMap {
            own: Planar {
                x: 2.0,
                ..Planar::default()
            },
            map: Planar {
                x: 100.0,
                y: 50.0,
                yaw: FRAC_PI_2,
            },
            sigma: 0.4,
            heading_sigma: 0.01,
        };
        let walker = Sighting {
            vx: 1.5,
            moved: true,
            ..thing(7, "person", 12.0)
        };
        let h = onto.hint("van", &walker);
        assert!((h.state.x - 100.0).abs() < 1e-9 && (h.state.y - 60.0).abs() < 1e-9);
        assert!(h.state.vx.abs() < 1e-9 && (h.state.vy - 1.5).abs() < 1e-9);
        // 0.3, 0.4 and 10 m of 0.01 rad.
        assert!((h.sigma - 0.26_f64.sqrt()).abs() < 1e-9, "{}", h.sigma);
        assert_eq!((h.kind, h.degree), (BodyKind::Person, Degree::Second));
    }

    #[test]
    fn named_or_moved_is_told_a_bush_is_not() {
        let mut crate_moved = thing(3, "unknown", 9.0);
        crate_moved.moved = true;
        let mut doubted = thing(4, "person", 8.0);
        doubted.confidence = 0.2;
        let all = [
            thing(1, "person", 12.0),
            thing(2, "unknown", 5.0),
            crate_moved,
            doubted,
        ];
        let v = view("van", &OntoMap::SAME, &all, &[], NOW);
        let told: Vec<u32> = v.told.iter().map(|h| h.number).collect();
        assert_eq!(told, [3, 1], "the nearest first");
        assert_eq!(v.mine.len(), 4, "but I see them all");
    }

    #[test]
    fn what_i_lost_sight_of_is_no_longer_mine() {
        let lost = Sighting {
            last_seen: Seconds(NOW.0 - 1.0),
            ..thing(1, "person", 12.0)
        };
        assert_eq!(
            view("van", &OntoMap::SAME, &[lost], &[], NOW),
            View::default()
        );
    }

    #[test]
    fn a_vehicle_of_the_world_is_not_told_but_somebody_beside_it_is() {
        let all = [thing(1, "car", 10.5), thing(2, "person", 11.0)];
        let v = view("van", &OntoMap::SAME, &all, &[(10.0, 0.0)], NOW);
        assert_eq!(v.told.len(), 1);
        assert_eq!(v.told[0].number, 2);
    }

    #[test]
    fn i_am_not_warned_of_my_own_car() {
        let behind = view(
            "van",
            &OntoMap::SAME,
            &[thing(1, "car", 0.5), thing(2, "person", 1.5)],
            &[],
            NOW,
        );
        let mut book = HintBook::new("me");
        for h in behind.told {
            book.hear("van", h, NOW).unwrap();
        }
        let shown = to_show(&book, &[], &[(0.0, 0.0)], NOW);
        assert_eq!(shown.len(), 1);
        assert_eq!(shown[0].kind, BodyKind::Person, "but of somebody beside it");
    }

    #[test]
    fn a_still_things_jitter_is_not_a_speed() {
        let jitter = Sighting {
            vx: 0.2,
            ..thing(1, "person", 12.0)
        };
        let h = OntoMap::SAME.hint("van", &jitter);
        assert_eq!((h.state.vx, h.state.vy), (0.0, 0.0));
    }
}

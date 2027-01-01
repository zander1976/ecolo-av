//! Hints: what other vehicles **see**, passed on as warnings, never as facts
//! (`docs/designs/2026-12-28_hints-between-vehicles.md`).
//!
//! | Degree | Who saw it | Here |
//! |---|---|---|
//! | first | my own sensors | [`Seen`]: goes in only to leave out the hints I don't need |
//! | second | somebody I hear | [`Degree::Second`] |
//! | third | somebody they heard | [`Degree::Third`], trusted less; passed on no further |
//!
//! A [`Warning`] is for showing. Nothing here says a place is clear: no warning only means
//! that nobody told me. There is no joining or leaving either: whoever goes quiet fades.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use crate::body::{BodyKind, Seconds, Size, State};

/// A hint older than this is gone.
pub const FORGET: Seconds = Seconds(5.0);
/// A sighting stamped further ahead of our clock than this is refused (the clock check's).
pub const AHEAD: Seconds = crate::clock::REFUSE;
/// How many hints one sender may have in the book: a babbling peer can't fill it.
pub const MOST_EACH: usize = 100;
/// m/s: how fast the doubt about a place grows while nobody says more. A guess: a person
/// can set off walking.
pub const WANDER: f64 = 1.0;
/// m: two sightings further apart than this are never called one thing.
pub const SAME_THING: f64 = 2.0;
/// m: a vehicle whose middle is this near the box of one I see is that one. Two that look at
/// a truck from its two ends each see an end: their middles can be a truck's length apart.
pub const ON_ITS_BOX: f64 = 0.5;

/// Two stamps of one sighting this close are the same look. Each vehicle that passes a hint
/// on moves its stamp to its own clock, so an echo can seem a few ms newer than the original:
/// it must not take the original's place, nor its trust. Two rounds of `/world/hints`.
pub const SAME_LOOK: Seconds = Seconds(0.4);

/// How far a sighting is from my own eyes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Degree {
    /// The one I hear saw it.
    Second,
    /// The one I hear was told.
    Third,
}

impl Degree {
    /// From a message's `hops`: how often it was passed on. More than once is too far.
    #[must_use]
    pub fn from_hops(hops: u8) -> Option<Self> {
        match hops {
            0 => Some(Self::Second),
            1 => Some(Self::Third),
            _ => None,
        }
    }

    /// For the message.
    #[must_use]
    pub fn hops(self) -> u8 {
        match self {
            Self::Second => 0,
            Self::Third => 1,
        }
    }

    /// The share of the observer's own confidence that is left. Guesses, to be tuned.
    #[must_use]
    pub fn trust(self) -> f64 {
        match self {
            Self::Second => 0.7,
            Self::Third => 0.4,
        }
    }
}

/// One thing somebody saw.
#[derive(Clone, Debug, PartialEq)]
pub struct Hint {
    /// Who saw it with their own sensors: a peer's name.
    pub observer: String,
    /// The observer's number for it: with `observer`, one of a kind.
    pub number: u32,
    pub kind: BodyKind,
    /// Wall clock: when it was last seen.
    pub seen_at: Seconds,
    /// Where it was then, on the shared map.
    pub state: State,
    pub size: Size,
    /// m: one sigma, with the observer's doubt about its own place.
    pub sigma: f64,
    /// 0 to 1: the observer's.
    pub confidence: f64,
    pub degree: Degree,
}

/// Something I see myself, on the shared map.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seen {
    pub kind: BodyKind,
    pub x: f64,
    pub y: f64,
    /// m: one sigma.
    pub sigma: f64,
    /// Its box as I see it, and the way it lies (rad).
    pub size: Size,
    pub yaw: f64,
}

/// Why a hint was not taken.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// My own sighting, come back to me.
    MyOwn,
    /// Sent as seen first-hand by somebody else than its observer.
    NotTheirs,
    TooOld,
    /// Stamped ahead of our clock.
    FromTheFuture,
    /// A number that is no number, or out of its range.
    Nonsense,
    /// Its sender has [`MOST_EACH`] in the book.
    TooMany,
}

/// Something to show: somebody else sees it and I don't.
#[derive(Clone, Debug, PartialEq)]
pub struct Warning {
    /// The most trusted observer's number for it: with `observers[0]`, a screen's key.
    pub number: u32,
    pub kind: BodyKind,
    /// Moved to now.
    pub state: State,
    pub size: Size,
    pub sigma: f64,
    /// 0 to 1: less by degree and age, more for a second witness.
    pub trust: f64,
    /// The nearest degree it came by.
    pub degree: Degree,
    /// Since it was last seen.
    pub age: Seconds,
    /// Who saw it, the most trusted first.
    pub observers: Vec<String>,
    /// 0 to 1: how sure my own lidar is that nobody is there ([`crate::looking`]). It has
    /// taken its share of `trust` already.
    pub empty: f64,
}

#[derive(Clone, Debug)]
struct Entry {
    hint: Hint,
    /// Who told me.
    sender: String,
}

/// What this vehicle was told.
#[derive(Clone, Debug)]
pub struct HintBook {
    me: String,
    told: BTreeMap<(String, u32), Entry>,
}

impl HintBook {
    /// An empty book for the peer `me`.
    #[must_use]
    pub fn new(me: &str) -> Self {
        Self {
            me: me.to_owned(),
            told: BTreeMap::new(),
        }
    }

    /// `sender` says `hint`. Of one sighting told twice, the newer look stays; of the same
    /// look, the one that came the shorter way.
    ///
    /// # Errors
    /// Why it was refused.
    pub fn hear(&mut self, sender: &str, hint: Hint, now: Seconds) -> Result<(), Refusal> {
        if hint.observer == self.me || sender == self.me {
            return Err(Refusal::MyOwn);
        }
        if (hint.degree == Degree::Second) != (hint.observer == sender) {
            return Err(Refusal::NotTheirs);
        }
        if !sound(&hint) {
            return Err(Refusal::Nonsense);
        }
        let age = now.0 - hint.seen_at.0;
        if age > FORGET.0 {
            return Err(Refusal::TooOld);
        }
        if age < -AHEAD.0 {
            return Err(Refusal::FromTheFuture);
        }
        self.forget(now);
        let key = (hint.observer.clone(), hint.number);
        if let Some(old) = self.told.get(&key) {
            let newer = hint.seen_at.0 - old.hint.seen_at.0;
            let better = match hint.degree.cmp(&old.hint.degree) {
                Ordering::Less => newer >= -SAME_LOOK.0,
                Ordering::Equal => newer > 0.0,
                Ordering::Greater => newer > SAME_LOOK.0,
            };
            if !better {
                return Ok(());
            }
        }
        let others = self
            .told
            .iter()
            .filter(|(k, e)| e.sender == sender && **k != key)
            .count();
        if others >= MOST_EACH {
            return Err(Refusal::TooMany);
        }
        let sender = sender.to_owned();
        self.told.insert(key, Entry { hint, sender });
        Ok(())
    }

    /// Whether nobody told me anything.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.told.is_empty()
    }

    /// Drops what is too old.
    pub fn forget(&mut self, now: Seconds) {
        self.told
            .retain(|_, e| now.0 - e.hint.seen_at.0 <= FORGET.0);
    }

    /// What I pass on: what I heard from the one who saw it, a degree further. What I was
    /// told second-hand stops with me.
    #[must_use]
    pub fn pass_on(&self, now: Seconds) -> Vec<Hint> {
        self.told
            .values()
            .filter(|e| e.hint.degree == Degree::Second && fresh(&e.hint, now))
            .map(|e| Hint {
                degree: Degree::Third,
                ..e.hint.clone()
            })
            .collect()
    }

    /// What to show now, the most trusted first: every hint moved to now, two observers'
    /// hints of one thing joined, and what I see myself (`mine`) left out.
    #[must_use]
    pub fn warnings(&self, mine: &[Seen], now: Seconds) -> Vec<Warning> {
        let mut told: Vec<Told> = self
            .told
            .values()
            .filter(|e| fresh(&e.hint, now))
            .map(|e| Told::new(e, now))
            .collect();
        told.sort_by(|a, b| b.trust.total_cmp(&a.trust));
        let mut groups: Vec<Vec<Told>> = Vec::new();
        for t in told {
            // One observer's two numbers are two things: it saw both.
            let nearest = groups
                .iter_mut()
                .filter(|g| g.iter().all(|o| o.observer != t.observer))
                .filter_map(|g| t.gap(&g[0]).map(|gap| (gap, g)))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            match nearest {
                Some((_, group)) => group.push(t),
                None => groups.push(vec![t]),
            }
        }
        let mut warnings: Vec<Warning> = groups.iter().map(|g| join(g)).collect();
        // Each thing I see answers for one warning only: a second person beside the one I
        // see is still somebody I don't.
        for seen in mine {
            let nearest = warnings
                .iter()
                .enumerate()
                .filter_map(|(i, w)| seen_gap(seen, w).map(|gap| (gap, i)))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, i)) = nearest {
                warnings.remove(i);
            }
        }
        warnings.retain(|w| !mine.iter().any(|seen| on_its_box(seen, w)));
        warnings.sort_by(|a, b| b.trust.total_cmp(&a.trust));
        warnings
    }
}

/// One hint, moved to now.
#[derive(Clone, Debug)]
struct Told {
    observer: String,
    number: u32,
    sender: String,
    kind: BodyKind,
    state: State,
    size: Size,
    sigma: f64,
    trust: f64,
    degree: Degree,
    age: Seconds,
}

impl Told {
    fn new(entry: &Entry, now: Seconds) -> Self {
        let hint = &entry.hint;
        let age = Seconds((now.0 - hint.seen_at.0).max(0.0));
        Self {
            observer: hint.observer.clone(),
            number: hint.number,
            sender: entry.sender.clone(),
            kind: hint.kind,
            state: hint.state.advanced(age),
            size: hint.size,
            sigma: hint.sigma + WANDER * age.0,
            trust: hint.confidence * hint.degree.trust() * (1.0 - age.0 / FORGET.0),
            degree: hint.degree,
            age,
        }
    }

    fn gap(&self, other: &Self) -> Option<f64> {
        gap(
            (self.kind, self.state.x, self.state.y, self.sigma),
            (other.kind, other.state.x, other.state.y, other.sigma),
        )
    }
}

fn seen_gap(seen: &Seen, warning: &Warning) -> Option<f64> {
    gap(
        (seen.kind, seen.x, seen.y, seen.sigma),
        (
            warning.kind,
            warning.state.x,
            warning.state.y,
            warning.sigma,
        ),
    )
}

/// Whether a warning is another part of a long thing I see. Never of a person, a cyclist or
/// a cone: somebody against the side of a truck is exactly who I want to hear of.
fn on_its_box(seen: &Seen, w: &Warning) -> bool {
    let long = |k: BodyKind| matches!(k, BodyKind::Car | BodyKind::Other);
    if !(long(seen.kind) && long(w.kind)) {
        return false;
    }
    let (sx, sy, wx, wy) = (seen.x, seen.y, w.state.x, w.state.y);
    off_box((sx, sy, seen.yaw), seen.size, (wx, wy)) <= ON_ITS_BOX
        || off_box((wx, wy, w.state.yaw), w.size, (sx, sy)) <= ON_ITS_BOX
}

/// How far a point is from a box lying at (x, y, yaw), m; 0 on it.
fn off_box((x, y, yaw): (f64, f64, f64), size: Size, point: (f64, f64)) -> f64 {
    let (s, c) = yaw.sin_cos();
    let (dx, dy) = (point.0 - x, point.1 - y);
    let along = (dx * c + dy * s).abs() - size.length / 2.0;
    let across = (dy * c - dx * s).abs() - size.width / 2.0;
    along.max(0.0).hypot(across.max(0.0))
}

/// How far apart two sightings (kind, x, y, sigma) are, if they may be one thing.
fn gap(a: (BodyKind, f64, f64, f64), b: (BodyKind, f64, f64, f64)) -> Option<f64> {
    let named = a.0 == b.0 || a.0 == BodyKind::Other || b.0 == BodyKind::Other;
    let apart = (a.1 - b.1).hypot(a.2 - b.2);
    // Half a metre at least: a thing has a size.
    let near = (2.0 * a.3.hypot(b.3)).clamp(0.5, SAME_THING);
    (named && apart <= near).then_some(apart)
}

/// One warning from several observers' hints of one thing (never none), the most trusted
/// first.
///
/// The place is the surest one's. That is covariance intersection when each doubt is a
/// circle: with no way to know whether two observers err together, joining may not claim
/// to be surer than the better of them.
fn join(group: &[Told]) -> Warning {
    let surest = group
        .iter()
        .min_by(|a, b| a.sigma.total_cmp(&b.sigma))
        .unwrap_or(&group[0]);
    // Witnesses add up, but one sender counts once, however many names it passes on.
    let mut by_sender: BTreeMap<&str, f64> = BTreeMap::new();
    for t in group {
        let best = by_sender.entry(&t.sender).or_insert(0.0);
        *best = best.max(t.trust);
    }
    let doubt: f64 = by_sender.values().map(|trust| 1.0 - trust).product();
    let named = group
        .iter()
        .map(|t| t.kind)
        .find(|k| *k != BodyKind::Other)
        .unwrap_or(BodyKind::Other);
    Warning {
        number: group[0].number,
        kind: named,
        state: surest.state,
        size: surest.size,
        sigma: surest.sigma,
        trust: 1.0 - doubt,
        degree: group
            .iter()
            .map(|t| t.degree)
            .min()
            .unwrap_or(Degree::Third),
        age: group
            .iter()
            .map(|t| t.age)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or_default(),
        observers: group.iter().map(|t| t.observer.clone()).collect(),
        empty: 0.0,
    }
}

fn fresh(hint: &Hint, now: Seconds) -> bool {
    now.0 - hint.seen_at.0 <= FORGET.0
}

fn sound(hint: &Hint) -> bool {
    let s = &hint.state;
    [
        hint.seen_at.0,
        s.x,
        s.y,
        s.z,
        s.yaw,
        s.vx,
        s.vy,
        s.vz,
        s.wz,
        hint.size.length,
        hint.size.width,
        hint.size.height,
    ]
    .iter()
    .all(|n| n.is_finite())
        && hint.sigma.is_finite()
        && hint.sigma >= 0.0
        && (0.0..=1.0).contains(&hint.confidence)
        && !hint.observer.is_empty()
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOW: Seconds = Seconds(1000.0);

    /// A person `observer` sees at (x, 0), just now.
    fn person(observer: &str, number: u32, x: f64) -> Hint {
        Hint {
            observer: observer.into(),
            number,
            kind: BodyKind::Person,
            seen_at: NOW,
            state: State::at(x, 0.0, 0.0),
            size: Size::PERSON,
            sigma: 0.3,
            confidence: 0.9,
            degree: Degree::Second,
        }
    }

    fn third(hint: Hint) -> Hint {
        Hint {
            degree: Degree::Third,
            ..hint
        }
    }

    fn seen(x: f64) -> Seen {
        Seen {
            kind: BodyKind::Person,
            x,
            y: 0.0,
            sigma: 0.2,
            size: Size::PERSON,
            yaw: 0.0,
        }
    }

    fn book() -> HintBook {
        HintBook::new("car")
    }

    #[test]
    fn a_hidden_person_is_shown_until_i_see_them_myself() {
        let mut b = book();
        assert_eq!(
            b.warnings(&[], NOW),
            [],
            "nobody told me: nothing, not 'clear'"
        );
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        let w = b.warnings(&[], NOW);
        assert_eq!(w.len(), 1);
        assert_eq!(w[0].observers, ["drone"]);
        assert_eq!(w[0].degree, Degree::Second);
        assert_eq!(b.warnings(&[seen(20.3)], NOW), []);
    }

    #[test]
    fn a_second_person_beside_the_one_i_see_is_still_shown() {
        let mut b = book();
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        b.hear("drone", person("drone", 2, 20.6), NOW).unwrap();
        let w = b.warnings(&[seen(20.0)], NOW);
        assert_eq!(w.len(), 1);
        assert!((w[0].state.x - 20.6).abs() < 1e-9);
    }

    #[test]
    fn a_car_i_see_does_not_hide_a_person() {
        let mut b = book();
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        let car = Seen {
            kind: BodyKind::Car,
            ..seen(20.0)
        };
        assert_eq!(b.warnings(&[car], NOW).len(), 1);
    }

    #[test]
    fn the_other_end_of_a_truck_i_see_is_not_a_second_one() {
        // The van sees the truck's front; I see its side, 6 m long, its middle at 13.
        let front = Hint {
            kind: BodyKind::Car,
            size: Size {
                length: 0.9,
                width: 1.5,
                height: 2.5,
            },
            ..person("van", 17, 15.9)
        };
        let truck = Seen {
            kind: BodyKind::Other,
            size: Size {
                length: 6.0,
                width: 2.2,
                height: 2.5,
            },
            ..seen(13.0)
        };
        let mut b = book();
        b.hear("van", front.clone(), NOW).unwrap();
        assert_eq!(b.warnings(&[], NOW).len(), 1);
        assert_eq!(b.warnings(&[truck], NOW), []);
        // Somebody against its front is still shown, and so is the car parked beyond it.
        b.hear("van", person("van", 18, 16.2), NOW).unwrap();
        let next = Hint {
            number: 19,
            state: State::at(19.0, 0.0, 0.0),
            ..front
        };
        b.hear("van", next, NOW).unwrap();
        let left: Vec<BodyKind> = b.warnings(&[truck], NOW).iter().map(|w| w.kind).collect();
        assert_eq!(left.len(), 2, "{left:?}");
        assert!(left.contains(&BodyKind::Person));
    }

    #[test]
    fn each_degree_is_trusted_less() {
        let mut near = book();
        near.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        let mut far = book();
        far.hear("van", third(person("drone", 1, 20.0)), NOW)
            .unwrap();
        let (near, far) = (near.warnings(&[], NOW), far.warnings(&[], NOW));
        assert!(near[0].trust < 0.9, "less than the observer's own");
        assert!(far[0].trust < near[0].trust);
        assert_eq!(far[0].observers, ["drone"], "still signed by who saw it");
    }

    #[test]
    fn it_is_passed_on_once_and_no_further() {
        let mut van = HintBook::new("van");
        van.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        let passed = van.pass_on(NOW);
        assert_eq!(passed, [third(person("drone", 1, 20.0))]);
        let mut car = book();
        car.hear("van", passed[0].clone(), NOW).unwrap();
        assert_eq!(car.pass_on(NOW), []);
        assert_eq!(Degree::from_hops(2), None);
        for d in [Degree::Second, Degree::Third] {
            assert_eq!(Degree::from_hops(d.hops()), Some(d));
        }
    }

    #[test]
    fn an_echo_is_not_a_second_witness() {
        let mut b = book();
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        let once = b.warnings(&[], NOW);
        b.hear("van", third(person("drone", 1, 20.0)), NOW).unwrap();
        b.hear("bus", third(person("drone", 1, 20.0)), NOW).unwrap();
        assert_eq!(b.warnings(&[], NOW), once);
        let mine = person("car", 1, 20.0);
        assert_eq!(b.hear("van", third(mine), NOW), Err(Refusal::MyOwn));
    }

    #[test]
    fn a_real_second_witness_adds_trust_but_not_a_second_person() {
        let mut b = book();
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        let once = b.warnings(&[], NOW)[0].clone();
        let surer = Hint {
            sigma: 0.1,
            ..person("van", 7, 20.4)
        };
        b.hear("van", surer, NOW).unwrap();
        let w = b.warnings(&[], NOW);
        assert_eq!(w.len(), 1);
        assert!(w[0].trust > once.trust && w[0].trust < 1.0);
        assert!((w[0].state.x - 20.4).abs() < 1e-9, "the surer one's place");
        assert!(
            (w[0].sigma - 0.1).abs() < 1e-9,
            "no surer than the better one"
        );
    }

    #[test]
    fn one_sender_with_many_names_counts_once() {
        let mut b = book();
        for name in ["a", "b", "c", "d"] {
            b.hear("liar", third(person(name, 1, 20.0)), NOW).unwrap();
        }
        let w = b.warnings(&[], NOW);
        assert_eq!(w.len(), 1);
        assert!((w[0].trust - 0.9 * Degree::Third.trust()).abs() < 1e-9);
    }

    #[test]
    fn whoever_goes_quiet_fades_and_is_gone() {
        let mut b = book();
        let walking = Hint {
            state: State {
                vx: 1.5,
                ..State::at(20.0, 0.0, 0.0)
            },
            ..person("drone", 1, 20.0)
        };
        b.hear("drone", walking, NOW).unwrap();
        let first = b.warnings(&[], NOW)[0].clone();
        let later = b.warnings(&[], Seconds(NOW.0 + 2.0))[0].clone();
        assert!(later.trust < first.trust);
        assert!(later.sigma > first.sigma);
        assert!((later.state.x - 23.0).abs() < 1e-9, "moved to now");
        let gone = Seconds(NOW.0 + FORGET.0 + 0.1);
        assert_eq!(b.warnings(&[], gone), []);
        assert_eq!(b.pass_on(gone), []);
    }

    #[test]
    fn the_newer_look_stays_and_the_shorter_way_wins() {
        let mut b = book();
        let older = Hint {
            seen_at: Seconds(NOW.0 - 1.0),
            ..person("drone", 1, 10.0)
        };
        b.hear("van", third(person("drone", 1, 20.0)), NOW).unwrap();
        b.hear("drone", older, NOW).unwrap();
        assert!((b.warnings(&[], NOW)[0].state.x - 20.0).abs() < 1e-9);
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        assert_eq!(b.warnings(&[], NOW)[0].degree, Degree::Second);
    }

    #[test]
    fn an_echo_a_little_newer_does_not_take_the_originals_place() {
        let mut b = book();
        b.hear("drone", person("drone", 1, 20.0), NOW).unwrap();
        // The van's clock is 20 ms ahead of the drone's as we work them out.
        let echo = Hint {
            seen_at: Seconds(NOW.0 + 0.02),
            ..third(person("drone", 1, 20.0))
        };
        b.hear("van", echo, NOW).unwrap();
        let w = &b.warnings(&[], NOW)[0];
        assert_eq!(w.degree, Degree::Second);
        assert_eq!(b.pass_on(NOW).len(), 1, "and it is still mine to pass on");
        // The original out of reach: the echo's later looks do take over.
        let later = Seconds(NOW.0 + 1.0);
        let echo = Hint {
            seen_at: later,
            ..third(person("drone", 1, 20.0))
        };
        b.hear("van", echo, later).unwrap();
        assert_eq!(b.warnings(&[], later)[0].degree, Degree::Third);
    }

    #[test]
    fn what_cannot_be_true_is_refused() {
        let mut b = book();
        let mut refuses = |sender: &str, hint: Hint, why: Refusal| {
            assert_eq!(b.hear(sender, hint, NOW), Err(why));
        };
        let p = person("drone", 1, 20.0);
        refuses("van", p.clone(), Refusal::NotTheirs);
        refuses("drone", third(p.clone()), Refusal::NotTheirs);
        let at = |t: f64| Hint {
            seen_at: Seconds(NOW.0 + t),
            ..p.clone()
        };
        refuses("drone", at(-5.1), Refusal::TooOld);
        refuses("drone", at(0.3), Refusal::FromTheFuture);
        refuses("drone", at(f64::NAN), Refusal::Nonsense);
        let sure = Hint {
            confidence: 1.1,
            ..p.clone()
        };
        refuses("drone", sure, Refusal::Nonsense);
        assert_eq!(b.warnings(&[], NOW), []);
    }

    #[test]
    fn a_babbling_peer_fills_only_its_own_share() {
        let mut b = book();
        for n in 0..MOST_EACH as u32 {
            b.hear("liar", person("liar", n, f64::from(n) * 10.0), NOW)
                .unwrap();
        }
        let more = person("liar", 9999, 5.0);
        assert_eq!(b.hear("liar", more, NOW), Err(Refusal::TooMany));
        b.hear("drone", person("drone", 1, 5.0), NOW).unwrap();
    }
}

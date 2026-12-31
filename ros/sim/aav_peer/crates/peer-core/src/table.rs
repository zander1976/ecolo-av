//! Every other peer's bodies, as one peer keeps them (section 2, "Others' bodies").
//!
//! | Rule | Value |
//! |---|---|
//! | refused | another datum (DQ5); our own peer; clock off more than 250 ms (DQ4); not on the allow-list (the real car only, DQ3); a duplicate `peer` with another `boot` while the first still talks; a body whose id isn't `<peer>/...` |
//! | warned | another map hash; clock off 50-250 ms; a slow peer |
//! | moved to now | constant speed and turn rate from the newest message, at most 0.5 s ahead |
//! | held | 0.5-2 s old: kept where the 0.5 s took it |
//! | dropped | over 2 s old, or `leaving` |
//! | limits | at most 200 bodies, the nearest first, only within 150 m of our car |

use std::collections::BTreeMap;
use std::fmt;

use crate::body::{owns, Body, Message, Seconds};
use crate::clock::{self, ClockVerdict, Ping};
use crate::map_id::{self, Datum, MapCheck, MapId};

/// Moved to now at most this far.
pub const MOVE_AHEAD: Seconds = Seconds(0.5);
/// Dropped when older than this.
pub const DROP_AFTER: Seconds = Seconds(2.0);
/// At most this many bodies.
pub const MAX_BODIES: usize = 200;
/// Only within this of our car, m.
pub const RADIUS: f64 = 150.0;
/// A peer silent this long is forgotten (its status too).
pub const FORGET_AFTER: Seconds = Seconds(10.0);

/// What kind of peer (`PeerInfo.kind`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PeerKind {
    RealCar,
    VirtualCar,
    Crowd,
    Drone,
    Watcher,
    Other,
}

impl PeerKind {
    #[must_use]
    pub fn from_code(code: u8) -> Self {
        match code {
            0 => Self::RealCar,
            1 => Self::VirtualCar,
            2 => Self::Crowd,
            3 => Self::Drone,
            4 => Self::Watcher,
            _ => Self::Other,
        }
    }

    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::RealCar => 0,
            Self::VirtualCar => 1,
            Self::Crowd => 2,
            Self::Drone => 3,
            Self::Watcher => 4,
            Self::Other => 5,
        }
    }
}

/// One `PeerInfo`, as heard.
#[derive(Clone, Debug, PartialEq)]
pub struct Note {
    /// Wall clock (theirs), when sent.
    pub stamp: Seconds,
    pub peer: String,
    pub boot: u32,
    pub kind: PeerKind,
    pub map_id: String,
    pub datum: Datum,
    pub physics: String,
    pub contract: u8,
    pub slow: bool,
    pub leaving: bool,
    pub pings: Vec<Ping>,
}

/// Who may add bodies.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Accept {
    /// A virtual car: every peer.
    Everyone,
    /// The real car: only these peers (its car file's `world.accept`; empty: nobody).
    Only(Vec<String>),
}

impl Accept {
    #[must_use]
    pub fn allows(&self, peer: &str) -> bool {
        match self {
            Self::Everyone => true,
            Self::Only(list) => list.iter().any(|p| p == peer),
        }
    }
}

/// This peer's own rules.
#[derive(Clone, Debug)]
pub struct Rules {
    pub own_peer: String,
    pub datum: Datum,
    pub map_id: MapId,
    pub accept: Accept,
}

/// Why a peer's bodies were refused.
#[derive(Clone, Debug, PartialEq)]
pub enum Refusal {
    OwnPeer,
    NotAllowed,
    /// Its `PeerInfo` not heard yet: its datum is unknown.
    NoNote,
    OtherDatum,
    ClockOff(Seconds),
    /// Its stamps are from the future: a clock ahead (before any round trip).
    ClockAhead,
    /// Another process says it is this peer (another boot) while the first still talks.
    Duplicate {
        boot: u32,
    },
    /// A body whose id doesn't start with `<peer>/`.
    NotOwned(String),
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OwnPeer => f.write_str("our own peer"),
            Self::NotAllowed => f.write_str("not on the allow-list"),
            Self::NoNote => f.write_str("no PeerInfo yet"),
            Self::OtherDatum => f.write_str("other map (datum)"),
            Self::ClockOff(o) => write!(f, "clock off {:.0} ms", o.0 * 1e3),
            Self::ClockAhead => f.write_str("clock ahead"),
            Self::Duplicate { boot } => write!(f, "duplicate peer (boot {boot})"),
            Self::NotOwned(id) => write!(f, "body {id} isn't its own"),
        }
    }
}

/// A warning about a peer that is still accepted.
#[derive(Clone, Debug, PartialEq)]
pub enum Warning {
    OtherHash(String),
    Clock(Seconds),
    Slow,
}

impl fmt::Display for Warning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OtherHash(theirs) => write!(f, "map {theirs}"),
            Self::Clock(o) => write!(f, "clock off {:.0} ms", o.0 * 1e3),
            Self::Slow => f.write_str("slow"),
        }
    }
}

/// One peer, as a screen shows it.
#[derive(Clone, Debug, PartialEq)]
pub struct PeerStatus {
    pub peer: String,
    pub kind: Option<PeerKind>,
    pub refused: Option<Refusal>,
    pub warnings: Vec<Warning>,
    pub offset: Option<Seconds>,
    /// Its bodies placed now.
    pub bodies: usize,
    /// The newest bodies' age, s (our clock).
    pub age: Option<Seconds>,
}

#[derive(Clone, Debug)]
struct Peer {
    boot: u32,
    note: Option<Note>,
    /// Its last note's stamp (theirs) and when we heard it (ours): our next ping.
    note_heard: Option<(Seconds, Seconds)>,
    clock: ClockVerdict,
    last_heard: Seconds,
    latest: Option<Message>,
    refused: Option<Refusal>,
}

impl Peer {
    fn new(boot: u32, now: Seconds) -> Self {
        Self {
            boot,
            note: None,
            note_heard: None,
            clock: ClockVerdict::Unknown,
            last_heard: now,
            latest: None,
            refused: None,
        }
    }
}

/// Every other peer, by name.
#[derive(Clone, Debug)]
pub struct Table {
    rules: Rules,
    peers: BTreeMap<String, Peer>,
}

impl Table {
    #[must_use]
    pub fn new(rules: Rules) -> Self {
        Self {
            rules,
            peers: BTreeMap::new(),
        }
    }

    #[must_use]
    pub fn rules(&self) -> &Rules {
        &self.rules
    }

    /// The entry for `peer` with `boot`, or why not: a duplicate while the first talks.
    fn entry(&mut self, peer: &str, boot: u32, now: Seconds) -> Result<&mut Peer, Refusal> {
        let fresh = |p: &Peer| now.0 - p.last_heard.0 <= DROP_AFTER.0;
        match self.peers.get(peer) {
            Some(p) if p.boot != boot && fresh(p) => {
                return Err(Refusal::Duplicate { boot });
            }
            Some(p) if p.boot == boot => {}
            _ => {
                self.peers.insert(peer.to_owned(), Peer::new(boot, now));
            }
        }
        self.peers.get_mut(peer).ok_or(Refusal::NoNote) // inserted above: never
    }

    /// A `PeerInfo` heard at `arrived` (our wall clock).
    ///
    /// # Errors
    ///
    /// Our own, or a duplicate peer.
    pub fn hear_note(&mut self, note: Note, arrived: Seconds) -> Result<(), Refusal> {
        if note.peer == self.rules.own_peer {
            return Err(Refusal::OwnPeer);
        }
        let own = self.rules.own_peer.clone();
        let peer = self.entry(&note.peer, note.boot, arrived)?;
        peer.last_heard = arrived;
        peer.note_heard = Some((note.stamp, arrived));
        // The round trip: our PeerInfo (sent t1) heard by them at t2; theirs sent t3, heard t4.
        if let Some(ping) = note.pings.iter().find(|p| p.peer == own) {
            let o = clock::round_trip(ping.sent, ping.heard, note.stamp, arrived);
            peer.clock = ClockVerdict::of(o.offset);
        }
        if note.leaving {
            peer.latest = None;
        }
        peer.note = Some(note);
        Ok(())
    }

    /// One peer's bodies heard at `arrived` (our wall clock).
    ///
    /// # Errors
    ///
    /// Why they were refused; the peer's status says it too.
    pub fn hear_bodies(&mut self, message: Message, arrived: Seconds) -> Result<(), Refusal> {
        if message.peer == self.rules.own_peer {
            return Err(Refusal::OwnPeer);
        }
        let rules = self.rules.clone();
        let peer = self.entry(&message.peer, message.boot, arrived)?;
        peer.last_heard = arrived;
        let verdict = judge(&rules, peer, &message, arrived);
        peer.refused.clone_from(&verdict.as_ref().err().cloned());
        match verdict {
            Ok(()) => {
                if peer
                    .latest
                    .as_ref()
                    .is_none_or(|m| m.seq <= message.seq || m.boot != message.boot)
                {
                    peer.latest = Some(message);
                }
                Ok(())
            }
            Err(why) => {
                peer.latest = None;
                Err(why)
            }
        }
    }

    /// Whether anything `peer` sends may be taken: the rules of its bodies, for its other
    /// messages (`/world/hints`). Gives how far its clock is ahead of ours: take that from
    /// every stamp in the message.
    ///
    /// # Errors
    ///
    /// Why it is refused.
    pub fn admit(
        &mut self,
        peer: &str,
        stamp: Seconds,
        arrived: Seconds,
    ) -> Result<Seconds, Refusal> {
        if peer == self.rules.own_peer {
            return Err(Refusal::OwnPeer);
        }
        let rules = self.rules.clone();
        let entry = self.peers.get_mut(peer).ok_or(Refusal::NoNote)?;
        entry.last_heard = arrived;
        let verdict = judge_sender(&rules, entry, peer, stamp, arrived);
        entry.refused.clone_from(&verdict.as_ref().err().cloned());
        verdict.map(|()| entry.clock.offset().unwrap_or_default())
    }

    /// Our next `PeerInfo`'s ping list: each peer heard, its last note's stamp, and when.
    #[must_use]
    pub fn pings(&self) -> Vec<Ping> {
        self.peers
            .iter()
            .filter_map(|(name, p)| {
                p.note_heard.map(|(sent, heard)| Ping {
                    peer: name.clone(),
                    sent,
                    heard,
                })
            })
            .collect()
    }

    /// The message's stamp on our clock: less the peer's offset, when known.
    fn local_stamp(peer: &Peer, stamp: Seconds) -> Seconds {
        Seconds(stamp.0 - peer.clock.offset().map_or(0.0, |o| o.0))
    }

    /// Every accepted body, moved to `now` (our wall clock): at most 0.5 s ahead, held
    /// to 2 s, then dropped. Only within [`RADIUS`] of `near` (our car), nearest first, at
    /// most [`MAX_BODIES`].
    #[must_use]
    pub fn bodies(&self, now: Seconds, near: Option<(f64, f64)>) -> Vec<Body> {
        let mut all: Vec<(f64, Body)> = Vec::new();
        for peer in self.peers.values() {
            let Some(message) = &peer.latest else {
                continue;
            };
            if peer.note.as_ref().is_some_and(|n| n.leaving) {
                continue;
            }
            let age = now.0 - Self::local_stamp(peer, message.stamp).0;
            if age > DROP_AFTER.0 {
                continue;
            }
            let ahead = Seconds(age.clamp(0.0, MOVE_AHEAD.0));
            for body in &message.bodies {
                let state = body.state.advanced(ahead);
                let distance = near.map_or(0.0, |(x, y)| state.distance_to(x, y));
                if distance > RADIUS {
                    continue;
                }
                all.push((
                    distance,
                    Body {
                        state,
                        ..body.clone()
                    },
                ));
            }
        }
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        all.into_iter().take(MAX_BODIES).map(|(_, b)| b).collect()
    }

    /// Forget peers silent for [`FORGET_AFTER`].
    pub fn forget(&mut self, now: Seconds) {
        self.peers
            .retain(|_, p| now.0 - p.last_heard.0 <= FORGET_AFTER.0);
    }

    /// Every peer heard, for `/system/world_link` and the screens.
    #[must_use]
    pub fn status(&self, now: Seconds) -> Vec<PeerStatus> {
        let placed = self.bodies(now, None);
        self.peers
            .iter()
            .map(|(name, p)| {
                let mut warnings = Vec::new();
                if let Some(note) = &p.note {
                    if let MapCheck::OtherHash { theirs } = map_id::compare(
                        (&self.rules.datum, &self.rules.map_id),
                        (&note.datum, &MapId::parse(&note.map_id)),
                    ) {
                        warnings.push(Warning::OtherHash(theirs));
                    }
                    if note.slow {
                        warnings.push(Warning::Slow);
                    }
                }
                if let ClockVerdict::Warn(o) = p.clock {
                    warnings.push(Warning::Clock(o));
                }
                let prefix = format!("{name}/");
                PeerStatus {
                    peer: name.clone(),
                    kind: p.note.as_ref().map(|n| n.kind),
                    refused: p.refused.clone(),
                    warnings,
                    offset: p.clock.offset(),
                    bodies: placed.iter().filter(|b| b.id.starts_with(&prefix)).count(),
                    age: p
                        .latest
                        .as_ref()
                        .map(|m| Seconds(now.0 - Self::local_stamp(p, m.stamp).0)),
                }
            })
            .collect()
    }
}

/// The rules for one message of bodies from a known peer.
fn judge(rules: &Rules, peer: &Peer, message: &Message, arrived: Seconds) -> Result<(), Refusal> {
    judge_sender(rules, peer, &message.peer, message.stamp, arrived)?;
    if let Some(body) = message.bodies.iter().find(|b| !owns(&message.peer, &b.id)) {
        return Err(Refusal::NotOwned(body.id.clone()));
    }
    Ok(())
}

/// The rules for a known peer, whatever it sends.
fn judge_sender(
    rules: &Rules,
    peer: &Peer,
    name: &str,
    stamp: Seconds,
    arrived: Seconds,
) -> Result<(), Refusal> {
    if !rules.accept.allows(name) {
        return Err(Refusal::NotAllowed);
    }
    let note = peer.note.as_ref().ok_or(Refusal::NoNote)?;
    if !rules.datum.same(&note.datum) {
        return Err(Refusal::OtherDatum);
    }
    match peer.clock {
        ClockVerdict::Refuse(o) => Err(Refusal::ClockOff(o)),
        ClockVerdict::Unknown if clock::ahead(stamp, arrived) => Err(Refusal::ClockAhead),
        _ => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{BodyKind, Shape, Size, State};

    const DATUM: Datum = Datum {
        lat: 45.386,
        lon: -75.696,
    };

    fn table(accept: Accept) -> Table {
        Table::new(Rules {
            own_peer: "ben-mbp/twin-1".into(),
            datum: DATUM,
            map_id: MapId::parse("test_lot@aaaa0000"),
            accept,
        })
    }

    fn note(peer: &str, stamp: f64) -> Note {
        Note {
            stamp: Seconds(stamp),
            peer: peer.into(),
            boot: 7,
            kind: PeerKind::VirtualCar,
            map_id: "test_lot@aaaa0000".into(),
            datum: DATUM,
            physics: "ravensim".into(),
            contract: 1,
            slow: false,
            leaving: false,
            pings: Vec::new(),
        }
    }

    fn car(peer: &str, state: State) -> Body {
        Body {
            id: format!("{peer}/car"),
            kind: BodyKind::Car,
            shape: Shape::Box,
            size: Size {
                length: 2.1,
                width: 1.0,
                height: 1.7,
            },
            state,
            colour: "#3cb44b".into(),
        }
    }

    fn message(peer: &str, stamp: f64, seq: u32, bodies: Vec<Body>) -> Message {
        Message {
            stamp: Seconds(stamp),
            peer: peer.into(),
            boot: 7,
            seq,
            map_id: "test_lot@aaaa0000".into(),
            bodies,
        }
    }

    const OTHER: &str = "ben-mbp/mpc-2";

    fn heard(t: &mut Table, state: State, stamp: f64) {
        t.hear_note(note(OTHER, stamp), Seconds(stamp)).unwrap();
        t.hear_bodies(
            message(OTHER, stamp, 1, vec![car(OTHER, state)]),
            Seconds(stamp),
        )
        .unwrap();
    }

    #[test]
    fn moved_half_a_second_on_a_3_m_s_arc_under_half_a_metre_off() {
        let mut t = table(Accept::Everyone);
        let start = State {
            vx: 3.0,
            wz: 0.3,
            ..State::default()
        };
        heard(&mut t, start, 100.0);
        let placed = t.bodies(Seconds(100.5), None);
        let truth = start.advanced(Seconds(0.5));
        assert_eq!(placed.len(), 1);
        let off = placed[0].state.distance_to(truth.x, truth.y);
        assert!(off < 0.5, "{off}");
    }

    #[test]
    fn held_then_dropped_at_two_seconds() {
        let mut t = table(Accept::Everyone);
        heard(
            &mut t,
            State {
                vx: 2.0,
                ..State::default()
            },
            100.0,
        );
        let at = |s| t.bodies(Seconds(s), None).first().map(|b| b.state.x);
        assert!((at(100.4).unwrap() - 0.8).abs() < 1e-9);
        // Held where the 0.5 s took it.
        assert!((at(101.0).unwrap() - 1.0).abs() < 1e-9);
        assert!((at(101.9).unwrap() - 1.0).abs() < 1e-9);
        assert!(at(102.1).is_none(), "dropped after 2 s");
    }

    #[test]
    fn a_leaving_peer_is_dropped_at_once() {
        let mut t = table(Accept::Everyone);
        heard(&mut t, State::default(), 100.0);
        let mut bye = note(OTHER, 100.1);
        bye.leaving = true;
        t.hear_note(bye, Seconds(100.1)).unwrap();
        assert!(t.bodies(Seconds(100.1), None).is_empty());
    }

    #[test]
    fn another_datum_is_refused() {
        let mut t = table(Accept::Everyone);
        let mut elsewhere = note(OTHER, 100.0);
        elsewhere.datum.lat = 45.0;
        t.hear_note(elsewhere, Seconds(100.0)).unwrap();
        let r = t.hear_bodies(
            message(OTHER, 100.0, 1, vec![car(OTHER, State::default())]),
            Seconds(100.0),
        );
        assert_eq!(r, Err(Refusal::OtherDatum));
        assert!(t.bodies(Seconds(100.0), None).is_empty());
        assert_eq!(
            t.status(Seconds(100.0))[0].refused,
            Some(Refusal::OtherDatum)
        );
    }

    #[test]
    fn another_hash_only_warns() {
        let mut t = table(Accept::Everyone);
        let mut edited = note(OTHER, 100.0);
        edited.map_id = "test_lot@bbbb1111".into();
        t.hear_note(edited, Seconds(100.0)).unwrap();
        t.hear_bodies(
            message(OTHER, 100.0, 1, vec![car(OTHER, State::default())]),
            Seconds(100.0),
        )
        .unwrap();
        let s = &t.status(Seconds(100.0))[0];
        assert!(s.refused.is_none() && s.bodies == 1);
        assert!(matches!(s.warnings[0], Warning::OtherHash(_)));
    }

    /// A round trip with a clock `skew` off ours, then bodies.
    fn skewed(skew: f64) -> Result<(), Refusal> {
        let mut t = table(Accept::Everyone);
        // We sent our PeerInfo at 100.0 (ours); they heard it at 100.01 + skew (theirs) and
        // sent theirs at 101.0 + skew (theirs); it reached us at 101.01 (ours).
        let mut theirs = note(OTHER, 101.0 + skew);
        theirs.pings = vec![Ping {
            peer: "ben-mbp/twin-1".into(),
            sent: Seconds(100.0),
            heard: Seconds(100.01 + skew),
        }];
        t.hear_note(theirs, Seconds(101.01)).unwrap();
        t.hear_bodies(
            message(OTHER, 101.1 + skew, 1, vec![car(OTHER, State::default())]),
            Seconds(101.11),
        )
    }

    #[test]
    fn a_clock_300_ms_ahead_or_behind_is_refused() {
        assert!(matches!(skewed(0.3), Err(Refusal::ClockOff(_))));
        assert!(matches!(skewed(-0.3), Err(Refusal::ClockOff(_))));
        assert_eq!(skewed(0.02), Ok(()));
    }

    #[test]
    fn a_known_offset_is_taken_out_of_the_age() {
        let mut t = table(Accept::Everyone);
        let skew = 0.1; // a warning, still accepted
        let mut theirs = note(OTHER, 101.0 + skew);
        theirs.pings = vec![Ping {
            peer: "ben-mbp/twin-1".into(),
            sent: Seconds(100.0),
            heard: Seconds(100.0 + skew),
        }];
        t.hear_note(theirs, Seconds(101.0)).unwrap();
        let moving = State {
            vx: 1.0,
            ..State::default()
        };
        t.hear_bodies(
            message(OTHER, 101.0 + skew, 1, vec![car(OTHER, moving)]),
            Seconds(101.0),
        )
        .unwrap();
        // Their stamp is 101.0 on our clock: 0.2 s later it has gone 0.2 m.
        let x = t.bodies(Seconds(101.2), None)[0].state.x;
        assert!((x - 0.2).abs() < 1e-9, "{x}");
        assert!(matches!(
            t.status(Seconds(101.2))[0].warnings[0],
            Warning::Clock(_)
        ));
    }

    #[test]
    fn before_a_round_trip_a_clock_ahead_is_still_caught() {
        let mut t = table(Accept::Everyone);
        t.hear_note(note(OTHER, 100.0), Seconds(100.0)).unwrap();
        let r = t.hear_bodies(message(OTHER, 101.0, 1, vec![]), Seconds(100.0));
        assert_eq!(r, Err(Refusal::ClockAhead));
    }

    #[test]
    fn a_body_that_isnt_its_peers_is_refused() {
        let mut t = table(Accept::Everyone);
        t.hear_note(note(OTHER, 100.0), Seconds(100.0)).unwrap();
        let stolen = car("orin/real", State::default());
        let r = t.hear_bodies(message(OTHER, 100.0, 1, vec![stolen]), Seconds(100.0));
        assert_eq!(r, Err(Refusal::NotOwned("orin/real/car".into())));
    }

    #[test]
    fn a_duplicate_peer_is_refused_while_the_first_talks() {
        let mut t = table(Accept::Everyone);
        heard(&mut t, State::default(), 100.0);
        let mut twin = note(OTHER, 100.5);
        twin.boot = 8;
        assert_eq!(
            t.hear_note(twin.clone(), Seconds(100.5)),
            Err(Refusal::Duplicate { boot: 8 })
        );
        // The first went quiet: a restart is a new boot, welcome.
        assert_eq!(t.hear_note(twin, Seconds(103.0)), Ok(()));
    }

    #[test]
    fn our_own_peer_and_the_allow_list() {
        let mut t = table(Accept::Only(vec!["ben-mbp/crowd".into()]));
        assert_eq!(
            t.hear_note(note("ben-mbp/twin-1", 100.0), Seconds(100.0)),
            Err(Refusal::OwnPeer)
        );
        t.hear_note(note(OTHER, 100.0), Seconds(100.0)).unwrap();
        let r = t.hear_bodies(message(OTHER, 100.0, 1, vec![]), Seconds(100.0));
        assert_eq!(r, Err(Refusal::NotAllowed));
        t.hear_note(note("ben-mbp/crowd", 100.0), Seconds(100.0))
            .unwrap();
        let ok = t.hear_bodies(
            message(
                "ben-mbp/crowd",
                100.0,
                1,
                vec![car("ben-mbp/crowd", State::default())],
            ),
            Seconds(100.0),
        );
        assert_eq!(ok, Ok(()));
        assert!(
            Accept::Only(Vec::new()).allows("x").eq(&false),
            "empty: nobody"
        );
    }

    #[test]
    fn two_hundred_bodies_kept_nearest_first_within_150_m() {
        let mut t = table(Accept::Everyone);
        t.hear_note(note(OTHER, 100.0), Seconds(100.0)).unwrap();
        let bodies = (0..300)
            .map(|i| Body {
                id: format!("{OTHER}/p{i}"),
                ..car(OTHER, State::at(f64::from(i) * 0.4, 0.0, 0.0))
            })
            .chain(std::iter::once(Body {
                id: format!("{OTHER}/far"),
                ..car(OTHER, State::at(0.0, 151.0, 0.0))
            }))
            .collect();
        t.hear_bodies(message(OTHER, 100.0, 1, bodies), Seconds(100.0))
            .unwrap();
        let kept = t.bodies(Seconds(100.0), Some((0.0, 0.0)));
        assert_eq!(kept.len(), MAX_BODIES);
        assert_eq!(kept[0].id, format!("{OTHER}/p0"));
        assert!(kept.iter().all(|b| b.state.distance_to(0.0, 0.0) <= RADIUS));
        assert!(kept.windows(2).all(|w| w[0].state.x <= w[1].state.x));
    }

    #[test]
    fn other_messages_are_taken_by_the_same_rules() {
        let at = |t: f64| Seconds(t);
        let mut t = table(Accept::Everyone);
        assert_eq!(t.admit(OTHER, at(10.0), at(10.0)), Err(Refusal::NoNote));
        t.hear_note(note(OTHER, 10.0), at(10.0)).unwrap();
        assert_eq!(t.admit(OTHER, at(10.1), at(10.1)), Ok(Seconds(0.0)));
        assert_eq!(
            t.admit("ben-mbp/twin-1", at(10.1), at(10.1)),
            Err(Refusal::OwnPeer)
        );
        let mut nobody = table(Accept::Only(Vec::new()));
        nobody.hear_note(note(OTHER, 10.0), at(10.0)).unwrap();
        assert_eq!(
            nobody.admit(OTHER, at(10.0), at(10.0)),
            Err(Refusal::NotAllowed)
        );
    }

    #[test]
    fn our_pings_echo_each_peers_last_note() {
        let mut t = table(Accept::Everyone);
        t.hear_note(note(OTHER, 100.0), Seconds(100.02)).unwrap();
        assert_eq!(
            t.pings(),
            vec![Ping {
                peer: OTHER.into(),
                sent: Seconds(100.0),
                heard: Seconds(100.02)
            }]
        );
    }
}

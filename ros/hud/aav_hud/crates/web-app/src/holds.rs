//! Whose hold it is, for every held button of the page: GO, the Lab's pedals, the Hall's
//! moves (the audit of 23 Dec, 9 web 2).
//!
//! A held button beats every 50 ms, each beat its own POST. Before, a beat was fresh when it
//! *arrived*, so beats queued by a stalled WiFi drove the car on after the person had let
//! go, and two phones could hold the same button. Now each press has a number of its own:
//!
//! ```text
//!   do=go&hold=k3x9ab&n=1, n=2, n=3 ...    the page picks `hold` anew for every press
//!   a gap over GAP, a let-go or an E-STOP ─> that hold is over for good
//! ```
//!
//! | A beat | Answer |
//! |---|---|
//! | of the live hold, `n` higher than before | passed on |
//! | of the live hold, `n` not higher (overtaken on the way) | dropped, quietly |
//! | of a hold that is over | refused: let go, then press again |
//! | of another hold while one is live | refused: another page holds a button |
//! | with no `hold` or `n` | refused |
//!
//! A let-go from anyone ends the live hold: stopping never needs an owner.

use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

/// The live hold is over after this long without a beat (the page's own rule: `lab::HOLD`).
pub const GAP: Duration = crate::lab::HOLD;
/// How many holds that are over it remembers: queued beats come seconds late, not hours.
const OVER: usize = 64;
/// The longest `hold` taken.
const ID_LEN: usize = 32;

/// The buttons that are held, by their `do=`.
const HELD: [&str; 7] = [
    "go",
    "accelerate",
    "brake",
    "hold_brake",
    "steer_steps",
    "straight",
    "profile",
];
/// What ends a hold, by its `do=`.
const ENDS: [&str; 5] = ["up", "let_go", "stop", "estop", "disarm"];

/// What to do with one write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Pass it on.
    Pass,
    /// Drop it, and say all is well: a later beat came first.
    Drop,
    /// Refuse it, with why.
    Refuse(&'static str),
}

#[derive(Debug, Clone)]
struct Live {
    id: String,
    n: u64,
    at: Instant,
}

/// The one hold the page may have.
#[derive(Debug, Clone, Default)]
pub struct Holds {
    live: Option<Live>,
    over: VecDeque<String>,
}

impl Holds {
    /// Judges one write by its query, at `now`.
    pub fn judge(&mut self, query: Option<&str>, now: Instant) -> Verdict {
        let value = |key: &str| {
            query?
                .split('&')
                .find_map(|pair| pair.strip_prefix(key)?.strip_prefix('='))
        };
        let Some(what) = value("do") else {
            return Verdict::Pass;
        };
        if self
            .live
            .as_ref()
            .is_some_and(|l| now.saturating_duration_since(l.at) > GAP)
        {
            self.end();
        }
        if ENDS.contains(&what) {
            self.end();
            // A let-go that overtook its own first beats: they must not start it.
            if let Some(id) = value("hold").and_then(plain) {
                self.remember(id.to_owned());
            }
            return Verdict::Pass;
        }
        if !HELD.contains(&what) {
            return Verdict::Pass;
        }
        let (Some(id), Some(n)) = (
            value("hold").and_then(plain),
            value("n").and_then(|n| n.parse::<u64>().ok()),
        ) else {
            return Verdict::Refuse("a held button needs its hold and n: reload the page");
        };
        if self.over.iter().any(|o| o == id) {
            return Verdict::Refuse("this hold is over: let go, then press again");
        }
        match self.live.as_mut() {
            Some(live) if live.id != id => {
                Verdict::Refuse("another page holds a button: one at a time")
            }
            Some(live) if n <= live.n => Verdict::Drop,
            Some(live) => {
                (live.n, live.at) = (n, now);
                Verdict::Pass
            }
            None => {
                self.live = Some(Live {
                    id: id.to_owned(),
                    n,
                    at: now,
                });
                Verdict::Pass
            }
        }
    }

    fn end(&mut self) {
        if let Some(live) = self.live.take() {
            self.remember(live.id);
        }
    }

    fn remember(&mut self, id: String) {
        if self.over.len() == OVER {
            self.over.pop_front();
        }
        self.over.push_back(id);
    }
}

/// A hold's number as the page writes it: short, letters and digits.
fn plain(id: &str) -> Option<&str> {
    let good =
        !id.is_empty() && id.len() <= ID_LEN && id.bytes().all(|b| b.is_ascii_alphanumeric());
    good.then_some(id)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(t0: Instant, ms: u64) -> Instant {
        t0 + Duration::from_millis(ms)
    }

    fn refused(v: Verdict) -> bool {
        matches!(v, Verdict::Refuse(_))
    }

    #[test]
    fn a_hold_beats_on_and_a_let_go_ends_it() {
        let (mut h, t) = (Holds::default(), Instant::now());
        for n in 1..10 {
            let q = format!("do=go&car=61&hold=a1&n={n}");
            assert_eq!(h.judge(Some(&q), at(t, n * 50)), Verdict::Pass);
        }
        assert_eq!(h.judge(Some("do=up&hold=a1"), at(t, 460)), Verdict::Pass);
        assert!(refused(h.judge(Some("do=go&hold=a1&n=10"), at(t, 470))));
        assert_eq!(
            h.judge(Some("do=go&hold=b2&n=1"), at(t, 480)),
            Verdict::Pass,
            "a new press is a new hold"
        );
    }

    #[test]
    fn beats_queued_by_a_stall_never_restart_the_car() {
        let (mut h, t) = (Holds::default(), Instant::now());
        assert_eq!(h.judge(Some("do=straight&hold=a&n=1"), t), Verdict::Pass);
        // 1 s of dead WiFi, then the queue arrives in one burst, the let-go last.
        for n in 2..20 {
            let q = format!("do=straight&hold=a&n={n}");
            assert!(refused(h.judge(Some(&q), at(t, 1000 + n))));
        }
    }

    #[test]
    fn a_second_phone_waits_and_a_let_go_that_overtook_its_beats_wins() {
        let (mut h, t) = (Holds::default(), Instant::now());
        assert_eq!(h.judge(Some("do=go&hold=a&n=1"), t), Verdict::Pass);
        assert!(refused(h.judge(Some("do=brake&hold=b&n=1"), at(t, 10))));
        assert_eq!(h.judge(Some("do=go&hold=a&n=3"), at(t, 100)), Verdict::Pass);
        assert_eq!(h.judge(Some("do=go&hold=a&n=2"), at(t, 110)), Verdict::Drop);
        assert_eq!(h.judge(Some("do=let_go&hold=c"), at(t, 120)), Verdict::Pass);
        assert!(refused(h.judge(Some("do=go&hold=c&n=1"), at(t, 130))));
        assert!(refused(h.judge(Some("do=go&hold=a&n=4"), at(t, 140))));
    }

    #[test]
    fn only_held_buttons_need_one() {
        let (mut h, t) = (Holds::default(), Instant::now());
        assert_eq!(h.judge(Some("do=speed_up"), t), Verdict::Pass);
        assert_eq!(h.judge(None, t), Verdict::Pass);
        assert!(refused(h.judge(Some("do=go"), t)));
        assert!(refused(h.judge(Some("do=go&hold=a%20b&n=1"), t)));
        assert_eq!(h.judge(Some("do=estop"), t), Verdict::Pass);
    }
}

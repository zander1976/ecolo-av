//! The goal leash (TODO 116): a goal's owner that goes quiet loses its goals. The Rust
//! twin of `aav_safety`'s `leash.py`.
//!
//! ```text
//! beats (1, 2, 3...) ─► armed ─► silent over `timeout` s ─► tripped: cancel the goals,
//!                                                           and again at every check
//! beat 0 (goodbye: the owner closed cleanly, cancelling its own) ─► disarmed
//! ```
//!
//! Tripped, it cancels at every check, not once: a goal that reaches the server after the
//! first cancel (a second goal, or one sent just before the owner went quiet) is
//! cancelled too. A trip is a cancel, so the car slows to a stop the driver's own way: not
//! an e-stop. The next beat re-arms it; a goodbye beat clears it.

/// The beat that says goodbye.
pub const GOODBYE: u64 = 0;

/// Watches one owner's beats. `timeout` s of silence while armed trips it, until the
/// next beat.
#[derive(Debug, Clone, PartialEq)]
pub struct Leash {
    timeout: f64,
    last: Option<f64>,
    tripped: bool,
}

impl Leash {
    /// A leash that trips after `timeout` s of silence (as `leash.py`, any number).
    #[must_use]
    pub fn new(timeout: f64) -> Self {
        Self {
            timeout,
            last: None,
            tripped: false,
        }
    }

    /// The seconds of silence it allows.
    #[must_use]
    pub fn timeout(&self) -> f64 {
        self.timeout
    }

    /// Whether an owner is beating.
    #[must_use]
    pub fn armed(&self) -> bool {
        self.last.is_some()
    }

    /// Whether it has tripped and no beat has come since: every check cancels.
    #[must_use]
    pub fn tripped(&self) -> bool {
        self.tripped
    }

    /// Take a beat: a count arms it, [`GOODBYE`] disarms it (nothing cancelled). Either
    /// clears a trip.
    pub fn beat(&mut self, value: u64, now: f64) {
        self.last = if value == GOODBYE { None } else { Some(now) };
        self.tripped = false;
    }

    /// True if the goals must be cancelled now: the moment an armed owner has been silent
    /// over `timeout` s, and at every check after, until the next beat.
    pub fn check(&mut self, now: f64) -> bool {
        if self.tripped {
            return true;
        }
        match self.last {
            Some(last)
                if now - last > self.timeout || (now - last).is_nan() || self.timeout.is_nan() =>
            {
                self.last = None;
                self.tripped = true;
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trips_then_rearms() {
        let mut l = Leash::new(1.0);
        assert!(!l.check(10.0));
        l.beat(1, 0.0);
        assert!(!l.check(1.0));
        assert!(l.check(1.01));
        assert!(l.tripped() && !l.armed());
        l.beat(2, 3.0);
        assert!(!l.tripped() && !l.check(3.5));
        l.beat(GOODBYE, 3.6);
        assert!(!l.check(9.0));
    }

    /// The owner goes quiet: the first goal is cancelled at the trip, and a second goal
    /// that reaches the server after that cancel is cancelled too, at every check.
    #[test]
    fn two_goals_in_a_row_are_both_cancelled() {
        let mut l = Leash::new(1.0);
        l.beat(1, 0.0);
        assert!(l.check(1.1), "the first goal");
        assert!(l.check(1.2), "the second goal, after the first cancel");
        assert!([2.0, 5.0, 60.0].iter().all(|&t| l.check(t)));
        l.beat(GOODBYE, 61.0);
        assert!(!l.check(62.0), "a goodbye clears the trip");
    }

    /// A timeout that isn't a number can't hold the goal: it fails safe, at once.
    #[test]
    fn a_timeout_that_is_not_a_number_trips() {
        let mut l = Leash::new(f64::NAN);
        assert!(l.timeout().is_nan());
        l.beat(1, 0.0);
        assert!(l.check(0.0));
        assert_eq!(Leash::new(2.5).timeout(), 2.5);
    }
}

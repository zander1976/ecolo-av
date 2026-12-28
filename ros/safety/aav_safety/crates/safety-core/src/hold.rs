//! The stop hold: once the stop zone stops the car, keep it stopped until the way stays
//! clear. The Rust twin of `aav_safety`'s `hold.py`.
//!
//! The stop zone decides afresh on every command, so an obstacle at its box's edge
//! flickers it between stop and go, and each go lets the car creep on. [`StopHold`] is
//! locked from the moment the zone says STOP, and lets go only once it has said something
//! else for `clear_time` s without a break.

use std::fmt;

/// A `clear_time` (or a zone's timeout) that is not a finite number of seconds >= 0.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BadClearTime(pub f64);

impl fmt::Display for BadClearTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("clear_time must be a number of seconds >= 0")
    }
}

impl std::error::Error for BadClearTime {}

/// Locked from a stop until `clear_time` s of no stop.
#[derive(Debug, Clone, PartialEq)]
pub struct StopHold {
    clear_time: f64,
    stopped: bool,
    /// When the last stop ended; `None` while stopped.
    clear_since: Option<f64>,
}

impl StopHold {
    /// A hold that lets go after `clear_time` s clear.
    ///
    /// # Errors
    /// [`BadClearTime`] unless `clear_time` is finite and >= 0.
    pub fn new(clear_time: f64) -> Result<Self, BadClearTime> {
        // As hold.py: NaN and infinity refused.
        if clear_time.is_nan() || clear_time < 0.0 || clear_time.is_infinite() {
            return Err(BadClearTime(clear_time));
        }
        Ok(Self {
            clear_time,
            stopped: false,
            clear_since: None,
        })
    }

    /// The seconds clear it waits for.
    #[must_use]
    pub fn clear_time(&self) -> f64 {
        self.clear_time
    }

    /// Take the stop zone's state at `now`: `stop` while it stops the car.
    pub fn update(&mut self, now: f64, stop: bool) {
        if stop {
            self.stopped = true;
            self.clear_since = None;
        } else if self.stopped && self.clear_since.is_none() {
            self.clear_since = Some(now);
        }
    }

    /// Whether the hold is on at `now`.
    pub fn locked(&mut self, now: f64) -> bool {
        if !self.stopped {
            return false;
        }
        if let Some(since) = self.clear_since {
            if now - since >= self.clear_time {
                self.stopped = false;
                self.clear_since = None;
                return false;
            }
        }
        true
    }
}

/// Whether the stop zone still speaks, counted in the hold's own ticks (so slow or jumping
/// simulated time counts the same for both). Silent until its first word.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ZoneWatch {
    /// Ticks without a word that make it silent.
    limit: u32,
    quiet: u32,
}

impl ZoneWatch {
    /// A watch for a zone that may be quiet for `timeout` s, ticked at `rate` Hz; `None`
    /// for a timeout of 0: a zone that speaks only on a change, whose silence says nothing.
    ///
    /// # Errors
    /// [`BadClearTime`] unless `timeout` is finite and >= 0.
    pub fn new(timeout: f64, rate: f64) -> Result<Option<Self>, BadClearTime> {
        if !timeout.is_finite() || timeout < 0.0 {
            return Err(BadClearTime(timeout));
        }
        let limit = (timeout * rate).ceil().max(1.0) as u32;
        Ok((timeout > 0.0).then_some(Self {
            limit,
            quiet: limit,
        }))
    }

    /// The zone spoke.
    pub fn heard(&mut self) {
        self.quiet = 0;
    }

    /// One tick went by.
    pub fn tick(&mut self) {
        self.quiet = self.quiet.saturating_add(1);
    }

    /// Whether the zone has been quiet too long.
    #[must_use]
    pub fn silent(&self) -> bool {
        self.quiet >= self.limit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_zone_is_silent_until_it_speaks_and_after_its_timeout() {
        let mut w = ZoneWatch::new(1.0, 10.0).expect("ok").expect("on");
        assert!(w.silent(), "never heard: not clear");
        w.heard();
        for _ in 0..9 {
            w.tick();
        }
        assert!(!w.silent());
        w.tick();
        assert!(w.silent());
        w.heard();
        assert!(!w.silent());
    }

    #[test]
    fn no_timeout_is_no_watch_and_a_bad_one_is_refused() {
        assert_eq!(ZoneWatch::new(0.0, 10.0), Ok(None));
        assert!(ZoneWatch::new(-1.0, 10.0).is_err());
        assert!(ZoneWatch::new(f64::NAN, 10.0).is_err());
    }

    #[test]
    fn keeps_its_clear_time_and_says_why_it_refuses_one() {
        assert_eq!(StopHold::new(1.5).expect("ok").clear_time(), 1.5);
        let bad = StopHold::new(-1.0).expect_err("a negative time is refused");
        assert_eq!(
            bad.to_string(),
            "clear_time must be a number of seconds >= 0"
        );
    }

    #[test]
    fn holds_until_clear_long_enough() {
        let mut h = StopHold::new(1.0).expect("ok");
        assert!(!h.locked(0.0));
        h.update(0.0, true);
        assert!(h.locked(0.5));
        h.update(0.6, false);
        assert!(h.locked(1.5));
        h.update(1.55, true);
        h.update(1.7, false);
        assert!(h.locked(2.6));
        assert!(!h.locked(2.7));
    }

    #[test]
    fn refuses_bad_times() {
        assert!(StopHold::new(f64::NAN).is_err());
        assert!(StopHold::new(f64::INFINITY).is_err());
        assert!(StopHold::new(-0.1).is_err());
        assert!(StopHold::new(0.0).is_ok());
    }
}

//! The open mode's brake (`open_loop.py`): slow down when ego slows down.
//!
//! The 2025-26 mapping only ever sent less throttle, and a light brake below `stop_speed`:
//! asked to stop from 1 m/s, the car coasted. Here the car's speed is the wheels'
//! (/vehicle/odom) while they turn, else a guess that falls by `coast_decel` from the last
//! speed asked.
//!
//! | Then | It sends |
//! |---|---|
//! | too fast by `brake_band`, until within `release` | throttle off, `slow_brake` |
//! | asked to stop while the car rolls | the same, to a stand; then `hold_brake` |
//! | asked the other way | the same, to a stand; then that way |

use crate::py_max;
use crate::relay::STANDSTILL;

/// The open mode's brake (the bridge's `open.*` parameters). All GUESSES until test 4.3.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpenConfig {
    /// The brake while slowing, 0..1. 0: never, the 2025-26 mapping.
    pub slow_brake: f64,
    /// m/s too fast before it brakes.
    pub brake_band: f64,
    /// m/s too fast at which it lets go again.
    pub release: f64,
    /// m/s²: how fast the guess falls with no wheel speed.
    pub coast_decel: f64,
}

impl Default for OpenConfig {
    fn default() -> Self {
        OpenConfig {
            slow_brake: 0.5,
            brake_band: 0.25,
            release: 0.05,
            coast_decel: 0.7,
        }
    }
}

/// The car's speed as far as it is known, and whether to brake.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpenLoop {
    cfg: OpenConfig,
    /// m/s, its size.
    speed: f64,
    /// +1 forward, -1 back.
    way: f64,
    braking: bool,
}

impl OpenLoop {
    /// Standing still, the brake off.
    #[must_use]
    pub fn new(cfg: OpenConfig) -> Self {
        OpenLoop {
            cfg,
            speed: 0.0,
            way: 1.0,
            braking: false,
        }
    }

    /// The settings it runs with.
    #[must_use]
    pub fn config(&self) -> &OpenConfig {
        &self.cfg
    }

    /// Forgets: a stop it didn't make.
    pub fn reset(&mut self) {
        *self = OpenLoop::new(self.cfg);
    }

    /// True to brake this tick: ego asks `target` m/s, the wheels read `measured`.
    pub fn update(&mut self, target: f64, measured: Option<f64>, dt: f64, stop_speed: f64) -> bool {
        if self.speed < STANDSTILL && target.abs() >= stop_speed {
            self.way = if target < 0.0 { -1.0 } else { 1.0 };
        }
        let want = py_max(0.0, target * self.way);
        self.speed = match measured.map(f64::abs).filter(|&m| m >= STANDSTILL) {
            Some(m) => m,
            None => py_max(want, self.speed - self.cfg.coast_decel * dt),
        };
        if self.cfg.slow_brake <= 0.0 {
            return false;
        }
        let over = self.speed - want;
        if want < stop_speed {
            self.braking = self.speed >= STANDSTILL;
        } else if over > self.cfg.brake_band {
            self.braking = true;
        } else if over <= self.cfg.release {
            self.braking = false;
        }
        self.braking
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.02;

    fn at(speed: f64) -> OpenLoop {
        let mut o = OpenLoop::new(OpenConfig::default());
        for _ in 0..50 {
            assert!(!o.update(speed, Some(speed), DT, 0.05));
        }
        o
    }

    #[test]
    fn slowing_brakes_until_the_wheels_are_there() {
        let mut o = at(1.0);
        assert!(o.update(0.5, Some(1.0), DT, 0.05));
        assert!(o.update(0.5, Some(0.6), DT, 0.05));
        assert!(!o.update(0.5, Some(0.54), DT, 0.05));
        // A little too fast is the throttle's work.
        assert!(!o.update(0.5, Some(0.7), DT, 0.05));
    }

    #[test]
    fn a_stop_brakes_to_a_stand_with_or_without_a_wheel_speed() {
        let mut o = at(1.0);
        assert!(o.update(0.0, Some(0.3), DT, 0.05));
        // On stands, or with no wheel speed: the guess, about 1 / 0.7 s.
        for blind in [None, Some(0.0)] {
            let mut o = at(1.0);
            let ticks = (0..500)
                .take_while(|_| o.update(0.0, blind, DT, 0.05))
                .count();
            assert!((60..80).contains(&ticks), "{ticks}");
        }
    }

    #[test]
    fn the_other_way_waits_for_a_stand() {
        let mut o = at(1.0);
        assert!(o.update(-0.5, Some(0.8), DT, 0.05));
        assert!(o.update(-0.5, Some(0.1), DT, 0.05));
        while o.update(-0.5, Some(0.0), DT, 0.05) {}
        assert!(!o.update(-0.5, Some(0.0), DT, 0.05), "now backwards");
        // Backwards, the wheels give only a size.
        assert!(!o.update(-0.5, Some(0.5), DT, 0.05));
        assert!(o.update(-0.1, Some(0.5), DT, 0.05));
    }
}

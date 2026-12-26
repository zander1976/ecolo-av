//! The car's own wheel odometry (audit 23 Dec: the simulator's was better than the car's).
//!
//! | | Ravensim's (`exact`) | the real car's (`car`) |
//! |---|---|---|
//! | read at | the rear axle | the two front wheels, their mean: faster in a turn |
//! | sign | its own | none: the way the car was last told to go |
//! | turn rate | the true one | none |
//!
//! The steps of the wheels' pulses are Ravensim's own (`sensor_noise:=measured`).

use std::str::FromStr;

/// Which odometry the car gives.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Odometry {
    /// Ravensim's speed and turn rate.
    #[default]
    Exact,
    /// As the real car's front wheels give it.
    Car,
}

impl FromStr for Odometry {
    type Err = String;

    fn from_str(word: &str) -> Result<Self, String> {
        match word {
            "exact" => Ok(Odometry::Exact),
            "car" => Ok(Odometry::Car),
            other => Err(format!("odometry:={other}: exact or car")),
        }
    }
}

/// (rad/s)²: no turn rate at all, so nothing should lean on the 0 sent.
pub const NO_TURN_RATE: f64 = 1e3;

/// m/s: what the front wheels read at `speed` (the rear axle's, m/s) and `steering` (rad),
/// with the sign of `told` (m/s, the last command; 0: forward).
#[must_use]
pub fn front_wheels(speed: f64, steering: f64, told: f64) -> f64 {
    let size = speed.abs() / steering.cos().max(0.1);
    if told < 0.0 {
        -size
    } else {
        size
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_front_wheels_are_faster_in_a_turn() {
        assert!((front_wheels(1.0, 0.0, 1.0) - 1.0).abs() < 1e-12);
        assert!((front_wheels(1.0, 0.5, 1.0) - 1.1395).abs() < 1e-3);
    }

    #[test]
    fn they_take_the_commands_sign_right_or_wrong() {
        assert!(front_wheels(-1.0, 0.0, -0.5) < 0.0);
        // Rolling back down a hill while told to go forward: it reads forward.
        assert!(front_wheels(-1.0, 0.0, 0.5) > 0.0);
    }

    #[test]
    fn words() {
        assert_eq!("car".parse(), Ok(Odometry::Car));
        assert_eq!("exact".parse(), Ok(Odometry::Exact));
        assert!("truth".parse::<Odometry>().is_err());
    }
}

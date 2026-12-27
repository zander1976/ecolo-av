//! Which of navsat_transform's GPS positions reach the global EKF (4 Dec), without ROS.
//!
//! robot_localization's navsat_transform (3.8, Jazzy) turns each fix into the car's place
//! on the map. To take the antenna's offset off it looks up `map -> base_link`; when that
//! isn't in TF yet (the EKFs still starting, a busy computer), it logs "Could not obtain
//! map -> base_link transform" and publishes the **identity**: the car at the map's origin,
//! the datum, with the fix's own small spread (`getRobotOriginWorldPose` starts from
//! `setIdentity()` and keeps it when either lookup fails).
//!
//! ```text
//!   fix at (49.2, -70.8) ─▶ navsat_transform ─┬─ TF found:   (49.2, -70.8)  ─▶ passed on
//!                                             └─ TF missing: (0, 0) exactly ─▶ held back
//! ```
//!
//! The global EKF starts 100 m unsure, so the first position it gets is taken whole: a
//! placeholder first put the car at the datum, 86 m from where it stood, sure of it, and
//! every true fix after was refused as a 10-sigma jump. The planner then found the car
//! off the road ("the car doesn't fit at the start", error 205): 7 of the 30 virtual cars
//! in the 4 Dec two-car runs. A real fix exactly on the datum, to the nanometre, doesn't
//! happen.
//!
//! [`CovScale`] (12 Dec, `docs/designs/2026-12-12_world-systems.md`, league choice C):
//! trust the GPS less. Each position's covariance on its way to the EKF is multiplied by the
//! scale's square, so a 0.49 m drift reads as about 1.5 m at 3. 1 changes nothing.
//!
//! Why 3 (the launch files' default since 26 Dec): a receiver's error drifts over minutes,
//! while a Kalman filter takes each fix's error for new noise. So the filter averages the
//! fixes and grows far too sure of a place that is half a metre off, and while the heading
//! is still in doubt (setting off) it turns the car to explain the drift.

/// What to do with one GPS position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// A place on the map: on to the EKF.
    Pass,
    /// navsat_transform's identity, put out when it couldn't find the car in TF: held back.
    Placeholder,
}

/// The verdict on a position `(x, y)`, m in the map frame, and its orientation `(x, y, z,
/// w)` (navsat_transform always gives the identity there).
#[must_use]
pub fn check(position: (f64, f64), orientation: (f64, f64, f64, f64)) -> Verdict {
    let identity = orientation == (0.0, 0.0, 0.0, 1.0);
    if identity && position == (0.0, 0.0) {
        Verdict::Placeholder
    } else {
        Verdict::Pass
    }
}

/// How much less the EKF should trust each GPS position: its sigma times this.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CovScale(f64);

/// A scale that isn't a finite number of at least 1 (it can only trust the GPS less).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BadScale(pub f64);

impl std::fmt::Display for BadScale {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "cov_scale:={}: must be a finite number of at least 1 (1: as navsat says)",
            self.0
        )
    }
}

impl std::error::Error for BadScale {}

impl CovScale {
    /// As navsat_transform says: nothing changes.
    pub const ONE: Self = Self(1.0);

    /// A scale on the sigma, at least 1.
    ///
    /// # Errors
    ///
    /// [`BadScale`] below 1, or not finite.
    pub fn new(scale: f64) -> Result<Self, BadScale> {
        if scale.is_finite() && scale >= 1.0 {
            Ok(Self(scale))
        } else {
            Err(BadScale(scale))
        }
    }

    /// The scale on the sigma.
    #[must_use]
    pub fn get(self) -> f64 {
        self.0
    }

    /// A pose's 6x6 covariance, row by row, scaled by the square. At 1 it is left as it
    /// was, bit for bit.
    pub fn apply(self, covariance: &mut [f64; 36]) {
        if self == Self::ONE {
            return;
        }
        let k = self.0 * self.0;
        covariance.iter_mut().for_each(|c| *c *= k);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn navsat_covariance() -> [f64; 36] {
        let mut c = [0.0; 36];
        c[0] = 0.2401;
        c[7] = 0.2401;
        c[14] = 0.36;
        c[1] = 1e-3;
        c[6] = 1e-3;
        c[21] = f64::MIN_POSITIVE;
        c
    }

    #[test]
    fn a_scale_of_one_leaves_the_covariance_bit_for_bit() {
        let mut c = navsat_covariance();
        CovScale::new(1.0).unwrap().apply(&mut c);
        assert!(c
            .iter()
            .zip(navsat_covariance())
            .all(|(a, b)| a.to_bits() == b.to_bits()));
    }

    #[test]
    fn three_multiplies_the_covariance_by_nine() {
        let mut c = navsat_covariance();
        CovScale::new(3.0).unwrap().apply(&mut c);
        for (a, b) in c.iter().zip(navsat_covariance()) {
            assert!(
                (a - 9.0 * b).abs() <= 1e-15 * b.abs().max(1.0),
                "{a} vs 9 x {b}"
            );
        }
        // A 0.49 m sigma now reads 1.47 m.
        assert!((c[0].sqrt() - 1.47).abs() < 1e-12);
    }

    #[test]
    fn it_only_ever_trusts_the_gps_less() {
        for bad in [0.5, 0.0, -3.0, f64::NAN, f64::INFINITY] {
            let e = CovScale::new(bad).unwrap_err();
            assert!(e.to_string().contains("at least 1"), "{e}");
        }
        assert_eq!(CovScale::new(1.0), Ok(CovScale::ONE));
        assert!((CovScale::new(2.5).unwrap().get() - 2.5).abs() < f64::EPSILON);
    }

    const LEVEL: (f64, f64, f64, f64) = (0.0, 0.0, 0.0, 1.0);

    #[test]
    fn the_identity_navsat_puts_out_without_tf_is_held_back() {
        // Two-car runs, 4 Dec: the bad cars' first GPS position, exactly the map's origin.
        assert_eq!(check((0.0, 0.0), LEVEL), Verdict::Placeholder);
        assert_eq!(check((-0.0, 0.0), LEVEL), Verdict::Placeholder);
    }

    #[test]
    fn real_places_pass_even_next_to_the_datum() {
        assert_eq!(check((49.22, -70.79), LEVEL), Verdict::Pass);
        assert_eq!(check((1e-9, 0.0), LEVEL), Verdict::Pass);
        assert_eq!(check((0.0, -0.003), LEVEL), Verdict::Pass);
        // Not navsat's identity: someone else's message, passed as it is.
        assert_eq!(check((0.0, 0.0), (0.0, 0.0, 0.6, 0.8)), Verdict::Pass);
    }
}

//! Noise that repeats from a seed: the same seed gives the same sensor streams.
//!
//! SplitMix64 for the numbers and Box-Muller for the bell curve: small, fast and with no
//! dependency, which is all a simulated sensor needs (not cryptography).
//!
//! | Stream | Maths | Repeats |
//! |---|---|---|
//! | [`Noise::new`] (`sensor_noise:=plain`, the stands model) | the platform's `ln`, `sin_cos` | bit-for-bit on one machine type: today's streams, unchanged |
//! | [`Noise::portable`] (`sensor_noise:=measured`) | `libm`'s, in software | bit-for-bit on a Mac and on Linux too |
//!
//! The platform's `ln` and `libm`'s differ in the last bit for about 7 % of numbers (6 Dec,
//! measured on a Mac), so plain keeps the platform's: switching would change today's
//! streams. The slow parts of a measured sensor, from Gazebo's `GaussianNoiseModel.cc` and
//! Kalibr's IMU noise model: [`RandomWalk`] and [`GaussMarkov`].

/// Which maths turns uniform numbers into normal ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Maths {
    /// The platform's own (`f64::ln`, `f64::sin_cos`): today's streams.
    Platform,
    /// `libm`'s, in software: the same numbers on every platform.
    Portable,
}

/// A seeded source of random numbers.
#[derive(Debug, Clone)]
pub struct Noise {
    state: u64,
    spare: Option<f64>,
    maths: Maths,
}

impl Noise {
    /// A stream that starts from `seed`: the same seed, the same numbers (the platform's
    /// maths: today's streams).
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed,
            spare: None,
            maths: Maths::Platform,
        }
    }

    /// A stream that starts from `seed` and gives the same numbers on every platform.
    #[must_use]
    pub fn portable(seed: u64) -> Self {
        Self {
            maths: Maths::Portable,
            ..Self::new(seed)
        }
    }

    /// The maths this stream uses.
    #[must_use]
    pub fn maths(&self) -> Maths {
        self.maths
    }

    /// Another stream, its own seed taken from this one: one per sensor, so adding a
    /// sensor doesn't change another's noise. It keeps this stream's maths.
    #[must_use]
    pub fn fork(&mut self) -> Noise {
        Noise {
            maths: self.maths,
            ..Noise::new(self.next_u64())
        }
    }

    /// The next random 64-bit number (SplitMix64).
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        mix(self.state)
    }

    /// A number in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    /// A normal number: mean 0, standard deviation 1.
    pub fn standard_normal(&mut self) -> f64 {
        if let Some(z) = self.spare.take() {
            return z;
        }
        // 1 - uniform is in (0, 1], so the log is finite.
        let u = 1.0 - self.uniform();
        let angle = std::f64::consts::TAU * self.uniform();
        let (r, (s, c)) = match self.maths {
            Maths::Platform => ((-2.0 * u.ln()).sqrt(), angle.sin_cos()),
            Maths::Portable => (libm::sqrt(-2.0 * libm::log(u)), libm::sincos(angle)),
        };
        self.spare = Some(r * s);
        r * c
    }

    /// Gaussian noise with this standard deviation (0: none, and no number drawn).
    pub fn gauss(&mut self, stddev: f64) -> f64 {
        if stddev > 0.0 {
            stddev * self.standard_normal()
        } else {
            0.0
        }
    }
}

/// SplitMix64's mixing step: a number whose bits all depend on all of `z`'s.
#[must_use]
pub fn mix(z: u64) -> u64 {
    let z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// FNV-1a, 64 bits: a name as a number (a slot's, for its seed).
#[must_use]
pub fn fnv1a(text: &str) -> u64 {
    text.bytes().fold(0xCBF2_9CE4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01B3)
    })
}

/// A sensor component's own seed (`sensor_noise:=measured`): the run's seed, the slot's
/// name and the component's own number, mixed. Adding or removing another sensor never
/// changes this one's noise.
#[must_use]
pub fn component_seed(run_seed: u64, slot: &str, seed: u64) -> u64 {
    mix(run_seed ^ fnv1a(slot) ^ seed)
}

/// A bias that wanders: each step adds a small normal number (Kalibr's random walk).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RandomWalk {
    /// The walk's density, units/s/√Hz (rad/s² /√Hz for a gyro): 0, none.
    pub density: f64,
    /// Where it has wandered to.
    pub value: f64,
}

impl RandomWalk {
    /// A walk of this density, from 0.
    #[must_use]
    pub fn new(density: f64) -> Self {
        Self {
            density,
            value: 0.0,
        }
    }

    /// One step of `dt` s: `value += density * sqrt(dt) * N(0, 1)`. No number drawn at
    /// density 0.
    pub fn step(&mut self, dt: f64, noise: &mut Noise) -> f64 {
        self.value += noise.gauss(self.density * dt.sqrt());
        self.value
    }
}

/// A bias that wanders but is pulled back to 0 over `tau` (a first-order Gauss-Markov
/// process; Gazebo's "dynamic bias", `GaussianNoiseModel.cc`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GaussMarkov {
    /// Its spread once settled (units).
    pub sigma: f64,
    /// s: how long it remembers. 0: off.
    pub tau: f64,
    /// Where it is.
    pub value: f64,
}

impl GaussMarkov {
    /// A process with this settled spread and memory, from 0.
    #[must_use]
    pub fn new(sigma: f64, tau: f64) -> Self {
        Self {
            sigma,
            tau,
            value: 0.0,
        }
    }

    /// Whether it adds anything.
    #[must_use]
    pub fn is_on(&self) -> bool {
        self.sigma > 0.0 && self.tau > 0.0
    }

    /// One step of `dt` s: `value = phi * value + sigma * sqrt(1 - phi²) * N(0, 1)`,
    /// `phi = exp(-dt / tau)`. Off (sigma or tau 0): 0, and no number drawn.
    pub fn step(&mut self, dt: f64, noise: &mut Noise) -> f64 {
        if !self.is_on() {
            return 0.0;
        }
        let phi = libm::exp(-dt / self.tau);
        self.value = phi * self.value + noise.gauss(self.sigma * libm::sqrt(1.0 - phi * phi));
        self.value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_same_seed_repeats() {
        let (mut a, mut b) = (Noise::new(7), Noise::new(7));
        assert!((0..100).all(|_| a.gauss(1.0) == b.gauss(1.0)));
        let (mut a, mut b) = (Noise::portable(7), Noise::portable(7));
        assert!((0..100).all(|_| a.gauss(1.0) == b.gauss(1.0)));
    }

    #[test]
    fn gaussian_has_the_right_spread() {
        for mut n in [Noise::new(1), Noise::portable(1)] {
            let samples: Vec<f64> = (0..200_000).map(|_| n.gauss(0.5)).collect();
            let mean = samples.iter().sum::<f64>() / samples.len() as f64;
            let var =
                samples.iter().map(|s| (s - mean).powi(2)).sum::<f64>() / samples.len() as f64;
            assert!(mean.abs() < 0.01, "mean {mean}");
            assert!((var.sqrt() - 0.5).abs() < 0.01, "stddev {}", var.sqrt());
        }
    }

    #[test]
    fn a_fork_keeps_its_maths() {
        assert_eq!(Noise::portable(3).fork().maths(), Maths::Portable);
        assert_eq!(Noise::new(3).fork().maths(), Maths::Platform);
    }

    /// The portable stream for seed 7, hashed: the same on a Mac and on Linux (G8). Saved
    /// on 6 Dec 2026 on a Mac (aarch64); CI checks it on Linux x86_64 and aarch64.
    #[test]
    fn the_portable_stream_is_the_same_everywhere() {
        let mut n = Noise::portable(7);
        let hash = (0..100_000).fold(0xCBF2_9CE4_8422_2325_u64, |h, _| {
            (h ^ n.gauss(1.0).to_bits()).wrapping_mul(0x0000_0100_0000_01B3)
        });
        assert_eq!(hash, PORTABLE_SEED_7, "{hash:#018x}");
    }

    const PORTABLE_SEED_7: u64 = 0x30b6_f644_f56f_67a5;

    #[test]
    fn a_components_seed_depends_on_its_slot_and_number_only() {
        let imu = component_seed(1, "imu", 11);
        assert_eq!(imu, component_seed(1, "imu", 11));
        assert_ne!(imu, component_seed(1, "gps", 11));
        assert_ne!(imu, component_seed(1, "imu", 12));
        assert_ne!(imu, component_seed(2, "imu", 11));
        assert_eq!(fnv1a(""), 0xCBF2_9CE4_8422_2325);
        assert_eq!(fnv1a("a"), 0xAF63_DC4C_8601_EC8C);
    }

    #[test]
    fn a_random_walks_spread_grows_with_the_root_of_time() {
        // After T s a walk of density K has spread K sqrt(T).
        let mut noise = Noise::portable(5);
        let ends: Vec<f64> = (0..2000)
            .map(|_| {
                let mut w = RandomWalk::new(0.1);
                (0..100).for_each(|_| {
                    w.step(0.01, &mut noise);
                });
                w.value
            })
            .collect();
        let var = ends.iter().map(|e| e * e).sum::<f64>() / ends.len() as f64;
        assert!((var.sqrt() - 0.1).abs() < 0.01, "spread {}", var.sqrt());
        let mut none = RandomWalk::new(0.0);
        let before = noise.clone().next_u64();
        assert_eq!(none.step(0.01, &mut noise), 0.0);
        assert_eq!(noise.next_u64(), before, "no number drawn at density 0");
    }

    #[test]
    fn a_gauss_markov_settles_at_its_sigma_and_forgets_over_tau() {
        let mut noise = Noise::portable(9);
        let mut gm = GaussMarkov::new(0.5, 2.0);
        let dt = 0.01;
        // Warm up, then 2000 s.
        (0..1000).for_each(|_| {
            gm.step(dt, &mut noise);
        });
        let xs: Vec<f64> = (0..200_000).map(|_| gm.step(dt, &mut noise)).collect();
        let var = xs.iter().map(|x| x * x).sum::<f64>() / xs.len() as f64;
        assert!((var.sqrt() - 0.5).abs() < 0.05, "spread {}", var.sqrt());
        // The correlation one tau apart: exp(-1).
        let lag = (2.0 / dt) as usize;
        let c = xs.iter().zip(&xs[lag..]).map(|(a, b)| a * b).sum::<f64>()
            / (xs.len() - lag) as f64
            / var;
        assert!((c - (-1.0f64).exp()).abs() < 0.08, "correlation at tau {c}");
        assert_eq!(GaussMarkov::new(0.5, 0.0).step(dt, &mut noise), 0.0);
    }
}

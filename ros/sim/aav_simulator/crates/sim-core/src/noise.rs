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

/// One sky for every virtual car (`aav_interfaces/SkySeed`, the world sim's): the GPS
/// drift nearby receivers share (the air's delay), from one seed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkySeed {
    /// The shared drift's own stream.
    pub seed: u64,
    /// m, east and north each: the whole drift's settled spread.
    pub sigma: f64,
    /// s: how long it remembers.
    pub tau: f64,
    /// 0-1: the part of `sigma²` every receiver shares.
    pub shared: f64,
    /// s, wall clock (Unix time): the drift's 1 s grid starts here.
    pub epoch: f64,
}

/// Why a sky seed isn't used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SkyRefusal {
    /// It came after the first fix: taking it now would make the fix jump.
    AfterFirstFix,
    /// The simulator isn't at real time, so its seconds aren't the others'.
    NotRealTime,
    /// No measured GPS (`sensor_noise:=plain`): no drift to share.
    NoDrift,
    /// A number out of range, by name.
    Invalid(&'static str),
}

impl std::fmt::Display for SkyRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SkyRefusal::AfterFirstFix => write!(f, "it came after the first fix"),
            SkyRefusal::NotRealTime => write!(f, "the simulator isn't at real time"),
            SkyRefusal::NoDrift => write!(f, "no measured GPS (sensor_noise plain)"),
            SkyRefusal::Invalid(what) => write!(f, "{what} is out of range"),
        }
    }
}

impl std::error::Error for SkyRefusal {}

impl SkySeed {
    /// Its numbers checked: sigma 0 or more, tau above 0, shared 0-1, every one finite.
    ///
    /// # Errors
    ///
    /// [`SkyRefusal::Invalid`], naming the first number out of range.
    pub fn check(self) -> Result<Self, SkyRefusal> {
        if !(self.sigma.is_finite() && self.sigma >= 0.0) {
            return Err(SkyRefusal::Invalid("sigma"));
        }
        if !(self.tau.is_finite() && self.tau > 0.0) {
            return Err(SkyRefusal::Invalid("tau"));
        }
        if !(0.0..=1.0).contains(&self.shared) {
            return Err(SkyRefusal::Invalid("shared"));
        }
        if !self.epoch.is_finite() {
            return Err(SkyRefusal::Invalid("epoch"));
        }
        Ok(self)
    }

    /// m, east and north each: the shared part's settled spread, `sigma √shared`.
    #[must_use]
    pub fn shared_sigma(&self) -> f64 {
        self.sigma * libm::sqrt(self.shared)
    }
}

/// The shared GPS drift (W2): a Gauss-Markov, east and north, stepped on a 1 s grid from
/// the sky's epoch with its own stream from the sky's seed (portable maths), and joined
/// linearly between the two grid points either side. Every simulator with the same sky
/// gets the same value at the same wall-clock second, whenever it started.
#[derive(Debug, Clone)]
pub struct SharedDrift {
    sky: SkySeed,
    noise: Noise,
    east: GaussMarkov,
    north: GaussMarkov,
    /// The grid point `at` reached last: its index and value, and the next one's.
    k: u64,
    here: (f64, f64),
    next: (f64, f64),
}

impl SharedDrift {
    /// The drift of this sky, settled at its epoch (drawn from its spread, east then north).
    #[must_use]
    pub fn new(sky: &SkySeed) -> Self {
        let sigma = sky.shared_sigma();
        let mut noise = Noise::portable(mix(sky.seed ^ fnv1a("sky")));
        let mut east = GaussMarkov::new(sigma, sky.tau);
        let mut north = east;
        if east.is_on() {
            east.value = noise.gauss(sigma);
            north.value = noise.gauss(sigma);
        }
        let here = (east.value, north.value);
        let mut drift = Self {
            sky: *sky,
            noise,
            east,
            north,
            k: 0,
            here,
            next: here,
        };
        drift.next = drift.advance();
        drift
    }

    /// m, east and north each: its settled spread.
    #[must_use]
    pub fn sigma(&self) -> f64 {
        self.east.sigma
    }

    /// m, east and north: the shared drift at `wall` (s, Unix time). Before the epoch: its
    /// value there. Going back in time starts again from the epoch (the same numbers).
    pub fn at(&mut self, wall: f64) -> (f64, f64) {
        let t = (wall - self.sky.epoch).max(0.0);
        let k = libm::floor(t) as u64;
        if k < self.k {
            *self = Self::new(&self.sky);
        }
        while self.k < k {
            self.here = self.next;
            self.next = self.advance();
            self.k += 1;
        }
        let w = t - self.k as f64;
        (
            self.here.0 + (self.next.0 - self.here.0) * w,
            self.here.1 + (self.next.1 - self.here.1) * w,
        )
    }

    /// The next grid point, one second on.
    fn advance(&mut self) -> (f64, f64) {
        (
            self.east.step(1.0, &mut self.noise),
            self.north.step(1.0, &mut self.noise),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sky(seed: u64) -> SkySeed {
        SkySeed {
            seed,
            sigma: 0.49,
            tau: 300.0,
            shared: 0.7,
            epoch: 1000.0,
        }
    }

    #[test]
    fn every_simulator_gets_the_same_shared_drift_at_the_same_second() {
        // One stepped along from the epoch, one joining 2 hours later, one going back.
        let mut early = SharedDrift::new(&sky(3));
        let along: Vec<(f64, f64)> = (0..80_000)
            .map(|i| early.at(1000.0 + f64::from(i) * 0.1))
            .collect();
        let mut late = SharedDrift::new(&sky(3));
        let at = |d: &mut SharedDrift, i: usize| d.at(1000.0 + i as f64 * 0.1);
        assert_eq!(at(&mut late, 72_000), along[72_000]);
        assert_eq!(at(&mut late, 79_999), along[79_999]);
        assert_eq!(
            at(&mut late, 10),
            along[10],
            "back in time: the same numbers"
        );
        // Before the epoch: its value there.
        assert_eq!(late.at(0.0), along[0]);
        // Another seed, another drift.
        assert_ne!(SharedDrift::new(&sky(4)).at(1500.0), along[5000]);
        // Joined linearly: no step between fixes bigger than the drift moves in a second.
        let biggest = along
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).abs())
            .fold(0.0, f64::max);
        assert!(biggest < 0.05, "a step of {biggest} m in 0.1 s");
    }

    #[test]
    fn the_shared_drift_settles_at_sigma_root_shared() {
        // 40 skies x 1 hour: the spread 0.49 √0.7 = 0.41 m.
        let (mut sum, mut n) = (0.0, 0.0);
        for seed in 0..40 {
            let mut d = SharedDrift::new(&sky(seed));
            assert!((d.sigma() - 0.49 * 0.7_f64.sqrt()).abs() < 1e-12);
            for s in 0..3600 {
                let (e, north) = d.at(1000.0 + f64::from(s));
                sum += e * e + north * north;
                n += 2.0;
            }
        }
        let spread = (sum / n).sqrt();
        assert!((spread - 0.41).abs() < 0.06, "spread {spread:.3}");
    }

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

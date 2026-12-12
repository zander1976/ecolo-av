//! One sky for every virtual car (`docs/designs/2026-12-12_world-systems.md`, W2): the GPS
//! drift nearby receivers share. Its numbers are `aav_description`'s
//! `config/sensors/sky.yaml` (compiled in: [`Sky::default_file`]); the world sim
//! (`--sky`) sends them once, latched, on [`crate::guard::SKY`] in each virtual car's
//! domain, with its own start as the epoch. Each car's Ravensim works out the shared drift
//! from them (sim-core `noise.rs` `SharedDrift`).

use std::fmt;

/// `sky.yaml`, as built.
const DEFAULT_FILE: &str =
    include_str!("../../../../../bringup/aav_description/config/sensors/sky.yaml");

/// The sky's numbers, without the epoch (the world sim's start).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sky {
    /// The shared drift's own stream.
    pub seed: u64,
    /// m, east and north each: the whole drift's settled spread.
    pub sigma: f64,
    /// s: how long it remembers.
    pub tau: f64,
    /// 0-1: the part of `sigma²` every receiver shares.
    pub shared: f64,
}

/// Why a sky file was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SkyError {
    /// A line that isn't `key: value` (its number, from 1).
    Line(usize),
    /// A key it doesn't know.
    Unknown(String),
    /// A key it needs, missing.
    Missing(&'static str),
    /// A value that isn't a number, or out of its range (the key).
    Value(&'static str),
    /// Not a sky file (`kind:` isn't `sky`).
    Kind(String),
}

impl fmt::Display for SkyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SkyError::Line(n) => write!(f, "sky file, line {n}: not `key: value`"),
            SkyError::Unknown(key) => write!(f, "sky file: unknown key {key}"),
            SkyError::Missing(key) => write!(f, "sky file: no {key}"),
            SkyError::Value(key) => write!(
                f,
                "sky file: {key} out of range (sigma 0 or more, tau above 0, shared 0-1)"
            ),
            SkyError::Kind(kind) => write!(f, "sky file: kind {kind}, not sky"),
        }
    }
}

impl std::error::Error for SkyError {}

impl Sky {
    /// `sky.yaml` as it was when the world sim was built.
    ///
    /// # Errors
    ///
    /// A [`SkyError`] if the file in the repository is broken (a test checks it isn't).
    pub fn default_file() -> Result<Sky, SkyError> {
        Sky::parse(DEFAULT_FILE)
    }

    /// A sky file's numbers: flat `key: value` lines, `#` comments; `kind: sky`, `source`
    /// (words), `seed`, `sigma`, `tau`, `shared`.
    ///
    /// # Errors
    ///
    /// A [`SkyError`] naming the first thing wrong.
    pub fn parse(text: &str) -> Result<Sky, SkyError> {
        let (mut seed, mut sigma, mut tau, mut shared) = (None, None, None, None);
        let lines = text
            .lines()
            .enumerate()
            .map(|(i, line)| (i + 1, line.split('#').next().unwrap_or("").trim()))
            .filter(|(_, line)| !line.is_empty());
        for (n, line) in lines {
            let (key, value) = line.split_once(':').ok_or(SkyError::Line(n))?;
            let value = value.trim().trim_matches('"');
            let number = |key: &'static str| value.parse::<f64>().map_err(|_| SkyError::Value(key));
            match key.trim() {
                "kind" if value == "sky" => {}
                "kind" => return Err(SkyError::Kind(value.to_owned())),
                "source" => {}
                "seed" => {
                    seed = Some(value.parse::<u64>().map_err(|_| SkyError::Value("seed"))?);
                }
                "sigma" => sigma = Some(number("sigma")?),
                "tau" => tau = Some(number("tau")?),
                "shared" => shared = Some(number("shared")?),
                other => return Err(SkyError::Unknown(other.to_owned())),
            }
        }
        let sky = Sky {
            seed: seed.ok_or(SkyError::Missing("seed"))?,
            sigma: sigma.ok_or(SkyError::Missing("sigma"))?,
            tau: tau.ok_or(SkyError::Missing("tau"))?,
            shared: shared.ok_or(SkyError::Missing("shared"))?,
        };
        if !(sky.sigma.is_finite() && sky.sigma >= 0.0) {
            return Err(SkyError::Value("sigma"));
        }
        if !(sky.tau.is_finite() && sky.tau > 0.0) {
            return Err(SkyError::Value("tau"));
        }
        if !(0.0..=1.0).contains(&sky.shared) {
            return Err(SkyError::Value("shared"));
        }
        Ok(sky)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_repositorys_sky_is_the_neo_m9ns_drift_seventy_percent_shared() {
        let sky = Sky::default_file().unwrap();
        assert_eq!(sky.seed, 1);
        assert_eq!(sky.sigma, 0.49);
        assert_eq!(sky.tau, 300.0);
        assert_eq!(sky.shared, 0.7);
    }

    #[test]
    fn a_broken_sky_file_says_what_is_wrong() {
        let good = "kind: sky\nseed: 2\nsigma: 1\ntau: 60\nshared: 0.5 # a guess\n";
        assert_eq!(
            Sky::parse(good),
            Ok(Sky {
                seed: 2,
                sigma: 1.0,
                tau: 60.0,
                shared: 0.5
            })
        );
        assert_eq!(
            Sky::parse("kind: gps\n"),
            Err(SkyError::Kind("gps".to_owned()))
        );
        assert_eq!(Sky::parse("seed 2\n"), Err(SkyError::Line(1)));
        assert_eq!(
            Sky::parse("colour: blue\n"),
            Err(SkyError::Unknown("colour".to_owned()))
        );
        assert_eq!(
            Sky::parse("seed: 2\nsigma: 1\ntau: 60\n"),
            Err(SkyError::Missing("shared"))
        );
        assert_eq!(
            Sky::parse(&good.replace("0.5", "1.5")),
            Err(SkyError::Value("shared"))
        );
        assert_eq!(
            Sky::parse(&good.replace("tau: 60", "tau: 0")),
            Err(SkyError::Value("tau"))
        );
        assert_eq!(
            Sky::parse(&good.replace("seed: 2", "seed: -1")),
            Err(SkyError::Value("seed"))
        );
    }
}

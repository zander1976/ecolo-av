//! Plain verdicts for the Lab (Ben, 19 Dec): a fit's numbers set against what we hold,
//! in one line a person can act on. Nothing here writes a file.
//!
//! | Verdict | From | Against |
//! |---|---|---|
//! | [`imu_against`] | a still recording's [`Model`] (`car-fit allan`) | `imu_yahboom.yaml`'s measured keys (Betsi's, 2 h still, 17 Dec) |
//! | [`steer_verdict`] | `car-fit lag --what steer` (lag + dead time) | RUN ALL's turn-arounds: a slow steering trails a sweeping command and trips the stuck-steering rule |
//!
//! The IMU's verdict is keyed on the white noise (gyro and accelerometer): a 10-minute
//! recording gives it well. The bias walk needs far longer (Betsi's 2 hours gave it
//! roughly), so it is shown, with a wider band, and never decides the verdict.

use crate::allan::Model;

/// A white noise within this factor of the file's (either way) is the same.
pub const WHITE_BAND: f64 = 1.5;
/// A bias walk within this factor is the same: a short recording reads it roughly.
pub const WALK_BAND: f64 = 3.0;

/// How a measured number sits against the file's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Within the band.
    Same,
    /// Above it.
    Noisier,
    /// Below it.
    Quieter,
}

impl Verdict {
    /// Its word.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Same => "same",
            Self::Noisier => "noisier",
            Self::Quieter => "quieter",
        }
    }

    /// `found` against `held`, within a factor `band` either way.
    #[must_use]
    pub fn of(found: f64, held: f64, band: f64) -> Self {
        let ratio = found / held;
        if ratio > band {
            Self::Noisier
        } else if ratio < 1.0 / band {
            Self::Quieter
        } else {
            Self::Same
        }
    }
}

/// The IMU file's measured keys.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuFile {
    /// rad/s/√Hz.
    pub gyro_white: f64,
    /// rad/s²/√Hz.
    pub gyro_bias_walk: f64,
    /// m/s²/√Hz.
    pub accel_white: f64,
    /// m/s³/√Hz.
    pub accel_bias_walk: f64,
}

impl ImuFile {
    /// The four keys from `imu_yahboom.yaml`'s text (top level, `key: number  # note`).
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        let key = |name: &str| {
            text.lines().find_map(|l| {
                let rest = l.strip_prefix(name)?.strip_prefix(':')?;
                rest.split('#').next()?.trim().parse::<f64>().ok()
            })
        };
        Some(Self {
            gyro_white: key("gyro_white")?,
            gyro_bias_walk: key("gyro_bias_walk")?,
            accel_white: key("accel_white")?,
            accel_bias_walk: key("accel_bias_walk")?,
        })
    }
}

/// One number against the file's.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    /// Which: `gyro white`, `accel walk`...
    pub what: &'static str,
    /// Measured now.
    pub found: f64,
    /// In the file.
    pub held: f64,
    /// Where it sits.
    pub verdict: Verdict,
    /// It decides the overall verdict (the white noise does; the walk doesn't).
    pub decides: bool,
}

impl Row {
    /// The row as a line: `gyro white  6.70e-05 vs 6.60e-05  1.02x  same`.
    #[must_use]
    pub fn line(&self) -> String {
        format!(
            "{:<12} {:.2e} vs {:.2e}  {:.2}x  {}{}",
            self.what,
            self.found,
            self.held,
            self.found / self.held,
            self.verdict.word(),
            if self.decides {
                ""
            } else {
                " (rough: shown, not judged)"
            }
        )
    }
}

/// The measured noise against the file's, row by row, and the one verdict: the worse of
/// the white noises (noisier beats quieter beats same).
#[must_use]
pub fn imu_against(found: &Model, held: &ImuFile) -> (Vec<Row>, Option<Verdict>) {
    let mut rows = Vec::new();
    if let Some(g) = &found.gyro {
        rows.push(row("gyro white", g.white, held.gyro_white, true));
        rows.push(row("gyro walk", g.bias_walk, held.gyro_bias_walk, false));
    }
    if let Some(a) = &found.accel {
        rows.push(row("accel white", a.white, held.accel_white, true));
        rows.push(row("accel walk", a.bias_walk, held.accel_bias_walk, false));
    }
    let judged = rows.iter().filter(|r| r.decides).map(|r| r.verdict);
    let overall = judged.fold(None, |worst: Option<Verdict>, v| {
        Some(match (worst, v) {
            (Some(Verdict::Noisier), _) | (_, Verdict::Noisier) => Verdict::Noisier,
            (Some(Verdict::Quieter), _) | (_, Verdict::Quieter) => Verdict::Quieter,
            _ => Verdict::Same,
        })
    });
    (rows, overall)
}

fn row(what: &'static str, found: f64, held: f64, decides: bool) -> Row {
    let band = if decides { WHITE_BAND } else { WALK_BAND };
    Row {
        what,
        found,
        held,
        verdict: Verdict::of(found, held, band),
        decides,
    }
}

/// What the overall IMU verdict means, in a line.
#[must_use]
pub fn imu_words(v: Verdict) -> &'static str {
    match v {
        Verdict::Same => "the same as Betsi's: the simulator's measured noise stands",
        Verdict::Noisier => {
            "noisier than Betsi's: look for vibration (a fan, the stands, a motor on) or a loose mount, then record again"
        }
        Verdict::Quieter => {
            "quieter than Betsi's: is the module's still filter on (gyro z held at 0)? Check the IMU's settings"
        }
    }
}

/// s: lag and dead time together up to this, the steering keeps up (vehicle.yaml's 0.1 s).
pub const STEER_FINE: f64 = 0.15;
/// s: up to this, slower sweeps on the turn-arounds are enough.
pub const STEER_SWEEPS: f64 = 0.35;

/// The steering's lag against RUN ALL's turn-arounds (TODO "At the car" row 7).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SteerVerdict {
    /// About 0.1 s: nothing to do.
    Fine,
    /// 0.2-0.3 s: slower steering sweeps when turning around; the stuck rule stays.
    SlowerSweeps,
    /// Slower still: the steering itself (hardware).
    Steering,
}

/// The verdict on a steering lag `tau` and dead time `dead` (s): what a sweeping command
/// trails by is about the sweep rate times the two together.
#[must_use]
pub fn steer_verdict(tau: f64, dead: f64) -> SteerVerdict {
    let total = tau + dead;
    if total <= STEER_FINE {
        SteerVerdict::Fine
    } else if total <= STEER_SWEEPS {
        SteerVerdict::SlowerSweeps
    } else {
        SteerVerdict::Steering
    }
}

impl SteerVerdict {
    /// Its short word.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Fine => "fine",
            Self::SlowerSweeps => "slower sweeps",
            Self::Steering => "the steering itself",
        }
    }

    /// What it means, in a line.
    #[must_use]
    pub fn words(self) -> &'static str {
        match self {
            Self::Fine => {
                "about vehicle.yaml's 0.1 s: RUN ALL's turn-arounds keep up; nothing to do"
            }
            Self::SlowerSweeps => {
                "slower steering sweeps when turning around (TODO \"At the car\" row 7); the stuck-steering rule stays as it is"
            }
            Self::Steering => {
                "too slow for any sweep: the steering itself (the actuator, its gearing or its loop), for the hardware lead"
            }
        }
    }
}

/// The steering's verdict lines, and the command that takes the numbers through the
/// checks (three runs; never written by this line itself).
#[must_use]
pub fn steer_lines(
    tau: f64,
    dead: f64,
    bags: &[String],
    vehicle: &str,
    stamp: &str,
) -> Vec<String> {
    let v = steer_verdict(tau, dead);
    let mut out = vec![format!(
        "# verdict: {} ({:.2} s lag + dead time): {}",
        v.word(),
        tau + dead,
        v.words()
    )];
    let named: Vec<String> = match bags.len() {
        0 => vec![
            "bags/<run 1>".into(),
            "bags/<run 2>".into(),
            "bags/<run 3>".into(),
        ],
        _ => bags.to_vec(),
    };
    out.push(format!(
        "# to take it (3 runs, the five checks): car-fit check {} --what steer --vehicle {vehicle} --take {stamp}",
        named.join(" ")
    ));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::allan::SensorModel;

    const BETSI: &str =
        "kind: imu\ngyro_white: 6.6e-05          # rad/s\ngyro_bias_walk: 2.0e-06\n\
        accel_white: 5.0e-04  # m/s^2\naccel_bias_walk: 6.4e-05\nmeasured:\n  gyro_white: 1\n";

    fn model(gw: f64, aw: f64) -> Model {
        let s = |white, bias_walk| SensorModel {
            white,
            bias_walk,
            notes: String::new(),
        };
        Model {
            gyro: Some(s(gw, 2.5e-6)),
            accel: Some(s(aw, 1e-3)),
        }
    }

    #[test]
    fn the_file_is_read_at_its_top_level() {
        let f = ImuFile::parse(BETSI).expect("keys");
        assert_eq!(f.gyro_white, 6.6e-5);
        assert_eq!(f.accel_bias_walk, 6.4e-5);
        assert!(ImuFile::parse("gyro_white: 1\n").is_none());
    }

    #[test]
    fn the_white_noise_decides_the_walk_never_does() {
        let f = ImuFile::parse(BETSI).expect("keys");
        // The accel's walk is 15x Betsi's: shown as noisier, but the verdict is the white's.
        let (rows, v) = imu_against(&model(6.9e-5, 4.8e-4), &f);
        assert_eq!(v, Some(Verdict::Same));
        let walk = rows.iter().find(|r| r.what == "accel walk").expect("row");
        assert_eq!(walk.verdict, Verdict::Noisier);
        assert!(walk.line().contains("not judged"));
        assert_eq!(
            imu_against(&model(2e-4, 4.8e-4), &f).1,
            Some(Verdict::Noisier)
        );
        assert_eq!(
            imu_against(&model(6.6e-5, 1e-4), &f).1,
            Some(Verdict::Quieter)
        );
        // Noisier wins over quieter.
        assert_eq!(
            imu_against(&model(2e-4, 1e-4), &f).1,
            Some(Verdict::Noisier)
        );
        let none = Model {
            gyro: None,
            accel: None,
        };
        assert_eq!(imu_against(&none, &f).1, None);
    }

    #[test]
    fn the_steering_bands_follow_todo_row_7() {
        assert_eq!(steer_verdict(0.1, 0.0), SteerVerdict::Fine);
        assert_eq!(steer_verdict(0.12, 0.02), SteerVerdict::Fine);
        assert_eq!(steer_verdict(0.2, 0.0), SteerVerdict::SlowerSweeps);
        assert_eq!(steer_verdict(0.3, 0.04), SteerVerdict::SlowerSweeps);
        assert_eq!(steer_verdict(0.4, 0.05), SteerVerdict::Steering);
        let lines = steer_lines(0.25, 0.04, &[], "V", "2026-12-20");
        assert!(lines[0].contains("slower sweeps") && lines[0].contains("0.29 s"));
        assert!(
            lines[1].contains("car-fit check bags/<run 1>")
                && lines[1].contains("--take 2026-12-20")
        );
    }
}

//! The `simulator` node's decisions, with no ROS (S5, 18 Nov): its parameter checks, what
//! its services accept, its time stamps and its pace against the wall clock. `sim-node`
//! turns ROS's messages into these plain values and the answers back into ROS's codes,
//! so everything it decides is tested here, on any laptop.

use std::fmt;
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::math::{Pose, Rot3, Vec3};
use crate::noise::{SkyRefusal, SkySeed};
use crate::sensors::gps::{GpsModel, Hysteresis, Multipath, Sky};
use crate::sensors::imu::{AxisNoise, ImuModel};
use crate::sim::Velocity;

/// The car's entity name, as Gazebo's spawn gave it (`-name aav`).
pub const CAR: &str = "aav";

/// A parameter out of its range.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamError {
    /// `wheel_noise`: between 0 and 1 m/s.
    WheelNoise(f64),
    /// `wheel_slip`: between -0.5 and 0.5.
    WheelSlip(f64),
    /// `step`: above 0, at most 0.01 s.
    Step(f64),
    /// `real_time_factor`: 0 (as fast as it can) or more.
    RealTimeFactor(f64),
    /// A sensor's mount: three numbers each (which, how many).
    Mount(&'static str, usize),
    /// An `imu_model.*` number (its name): 0 or more, at most [`MOST_IMU_NOISE`].
    ImuModel(String, f64),
    /// `imu_rate`: 1 to 1000 Hz.
    ImuRate(f64),
    /// `imu_mount_error_xyz` (at most 0.5 m each) or `_rpy` (at most 0.5 rad each).
    MountError(&'static str, f64),
    /// A `gps_model.*` number (its name, its value): out of its range ([`GPS_MODEL_KEYS`]).
    GpsModel(String, f64),
    /// Two `gps_model.*` numbers the wrong way round (what must hold).
    GpsOrder(&'static str),
    /// `gps_rate`: 1 to 20 Hz.
    GpsRate(f64),
    /// `gps_mount_error_xyz`: three numbers, each at most 0.5 m.
    GpsMountError(f64),
    /// `sky_wait`: 0 to 10 s.
    SkyWait(f64),
}

impl fmt::Display for ParamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParamError::WheelNoise(v) => write!(f, "wheel_noise:={v}: between 0 and 1 m/s"),
            ParamError::WheelSlip(v) => {
                write!(f, "wheel_slip:={v}: between -0.5 and 0.5 (a fraction)")
            }
            ParamError::Step(v) => write!(f, "step:={v}: between 0 and 0.01 s"),
            ParamError::RealTimeFactor(v) => {
                write!(f, "real_time_factor:={v}: 0 (as fast as it can) or more")
            }
            ParamError::Mount(what, n) => write!(f, "{what}: three numbers, not {n}"),
            ParamError::ImuModel(name, v) => {
                write!(f, "imu_model.{name}:={v}: between 0 and {MOST_IMU_NOISE}")
            }
            ParamError::ImuRate(v) => write!(f, "imu_rate:={v}: between 1 and 1000 Hz"),
            ParamError::MountError(what, v) => write!(
                f,
                "imu_mount_error_{what}: {v} is more than {MOST_MOUNT_ERROR} (m or rad)"
            ),
            ParamError::GpsModel(name, v) => {
                let most = gps_most(name).unwrap_or(0.0);
                write!(f, "gps_model.{name}:={v}: between 0 and {most}")
            }
            ParamError::GpsOrder(what) => write!(f, "gps_model: {what}"),
            ParamError::GpsRate(v) => write!(f, "gps_rate:={v}: between 1 and 20 Hz"),
            ParamError::GpsMountError(v) => write!(
                f,
                "gps_mount_error_xyz: {v} is more than {MOST_MOUNT_ERROR} m (three numbers)"
            ),
            ParamError::SkyWait(v) => write!(f, "sky_wait:={v}: between 0 and 10 s"),
        }
    }
}

impl std::error::Error for ParamError {}

/// `wheel_noise` (m/s), checked.
///
/// # Errors
///
/// [`ParamError::WheelNoise`] outside 0 to 1 (or NaN).
pub fn wheel_noise(v: f64) -> Result<f64, ParamError> {
    if (0.0..=1.0).contains(&v) {
        Ok(v)
    } else {
        Err(ParamError::WheelNoise(v))
    }
}

/// `wheel_slip` (a fraction), checked.
///
/// # Errors
///
/// [`ParamError::WheelSlip`] outside -0.5 to 0.5 (or NaN).
pub fn wheel_slip(v: f64) -> Result<f64, ParamError> {
    if (-0.5..=0.5).contains(&v) {
        Ok(v)
    } else {
        Err(ParamError::WheelSlip(v))
    }
}

/// `step` (s), checked, as whole nanoseconds.
///
/// # Errors
///
/// [`ParamError::Step`] unless above 0 and at most 0.01 s.
pub fn step_ns(step: f64) -> Result<u64, ParamError> {
    if step > 0.0 && step <= 0.01 {
        Ok((step * 1e9).round() as u64)
    } else {
        Err(ParamError::Step(step))
    }
}

/// `real_time_factor`, checked.
///
/// # Errors
///
/// [`ParamError::RealTimeFactor`] below 0 (or NaN).
pub fn real_time_factor(v: f64) -> Result<f64, ParamError> {
    if v >= 0.0 {
        Ok(v)
    } else {
        Err(ParamError::RealTimeFactor(v))
    }
}

/// What became of a sky seed (`/vehicle/sim/sky`, W2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SkyOffer {
    /// Take it: hand it to `Simulator::set_sky` before the first fix.
    Take(SkySeed),
    /// The one already taken, sent again (latched, a world sim restarted): nothing to do.
    Again,
    /// Not used.
    Refused {
        /// Why not.
        why: SkyRefusal,
        /// True the first time only, so the log says it once.
        say: bool,
    },
}

/// The door the sky seed comes through (W2): open until the simulator starts, only at
/// real time (`real_time_factor` 1 and no camera lockstep: otherwise its seconds aren't
/// the other cars'), and only with a measured GPS (`sensor_noise:=measured`: plain has no
/// drift). Once shut, that car keeps its own full drift for the whole run.
#[derive(Debug, Clone, PartialEq)]
pub struct SkyDoor {
    real_time: bool,
    measured: bool,
    started: bool,
    taken: Option<SkySeed>,
    told: bool,
}

impl SkyDoor {
    /// A door for a simulator at this `real_time_factor`, with or without camera lockstep,
    /// with a measured GPS or not.
    #[must_use]
    pub fn new(rtf: f64, camera_lockstep: bool, measured: bool) -> Self {
        Self {
            real_time: rtf == 1.0 && !camera_lockstep,
            measured,
            started: false,
            taken: None,
            told: false,
        }
    }

    /// Whether to wait for a sky at the start: only at real time with a measured GPS, and
    /// `wait` s at most (the `sky_wait` parameter; 0: never).
    ///
    /// # Errors
    ///
    /// [`ParamError::SkyWait`] outside 0-10 s.
    pub fn wait(&self, wait: f64) -> Result<Option<Duration>, ParamError> {
        if !(0.0..=10.0).contains(&wait) {
            return Err(ParamError::SkyWait(wait));
        }
        Ok((self.real_time && self.measured && wait > 0.0).then(|| Duration::from_secs_f64(wait)))
    }

    /// The simulator started: its first fix is out, so any sky now comes too late.
    pub fn start(&mut self) {
        self.started = true;
    }

    /// A sky seed arrived.
    pub fn offer(&mut self, sky: SkySeed) -> SkyOffer {
        if self.taken == Some(sky) {
            return SkyOffer::Again;
        }
        let why = match sky.check() {
            Err(why) => why,
            Ok(_) if !self.measured => SkyRefusal::NoDrift,
            Ok(_) if !self.real_time => SkyRefusal::NotRealTime,
            Ok(_) if self.started || self.taken.is_some() => SkyRefusal::AfterFirstFix,
            Ok(sky) => {
                self.taken = Some(sky);
                return SkyOffer::Take(sky);
            }
        };
        let say = !self.told;
        self.told = true;
        SkyOffer::Refused { why, say }
    }

    /// The simulator refused the sky it was handed (no measured GPS): said once too.
    pub fn refused(&mut self, why: SkyRefusal) -> SkyOffer {
        self.taken = None;
        let say = !self.told;
        self.told = true;
        SkyOffer::Refused { why, say }
    }
}

/// The most any `imu_model.*` number may be: a gyro or accelerometer that bad is a typo.
pub const MOST_IMU_NOISE: f64 = 10.0;

/// The most a mount error may be, each axis: m and rad.
pub const MOST_MOUNT_ERROR: f64 = 0.5;

/// One `imu_model.*` number (`name`), checked.
///
/// # Errors
///
/// [`ParamError::ImuModel`] below 0, above [`MOST_IMU_NOISE`], or NaN.
pub fn imu_noise(name: &str, v: f64) -> Result<f64, ParamError> {
    if (0.0..=MOST_IMU_NOISE).contains(&v) {
        Ok(v)
    } else {
        Err(ParamError::ImuModel(name.to_owned(), v))
    }
}

/// `imu_rate` (Hz), checked.
///
/// # Errors
///
/// [`ParamError::ImuRate`] outside 1 to 1000 Hz (or NaN).
pub fn imu_rate(v: f64) -> Result<f64, ParamError> {
    if (1.0..=1000.0).contains(&v) {
        Ok(v)
    } else {
        Err(ParamError::ImuRate(v))
    }
}

/// The IMU component's mount error from `imu_mount_error_xyz` (m) and `_rpy` (rad).
///
/// # Errors
///
/// [`ParamError::Mount`] if either isn't three numbers; [`ParamError::MountError`] if a
/// number is more than [`MOST_MOUNT_ERROR`] either way (or NaN).
pub fn mount_error(xyz: &[f64], rpy: &[f64]) -> Result<Pose, ParamError> {
    for (what, values) in [("xyz", xyz), ("rpy", rpy)] {
        if let Some(&v) = values
            .iter()
            .find(|v| v.is_nan() || v.abs() > MOST_MOUNT_ERROR)
        {
            return Err(ParamError::MountError(what, v));
        }
    }
    mount(xyz, rpy)
}

/// The IMU model from its parameters, each checked: gyro then accel, each `white`,
/// `bias_walk`, `bias_start`, `bias_gm_sigma`, `bias_gm_tau` (`get` reads one by its name
/// after `imu_model.`, such as `gyro_white`), and the mount error.
///
/// # Errors
///
/// [`ParamError::ImuModel`] for a number out of range.
pub fn imu_model(get: impl Fn(&str) -> f64, mount_error: Pose) -> Result<ImuModel, ParamError> {
    let axis = |kind: &str| -> Result<AxisNoise, ParamError> {
        let read = |key: &str| {
            let name = format!("{kind}_{key}");
            imu_noise(&name, get(&name))
        };
        Ok(AxisNoise {
            white: read("white")?,
            bias_walk: read("bias_walk")?,
            bias_start: read("bias_start")?,
            bias_gm_sigma: read("bias_gm_sigma")?,
            bias_gm_tau: read("bias_gm_tau")?,
        })
    };
    Ok(ImuModel {
        gyro: axis("gyro")?,
        accel: axis("accel")?,
        mount_error,
    })
}

/// The `imu_model.*` parameters' names, after `imu_model.`: gyro's then accel's.
pub const IMU_MODEL_KEYS: [&str; 10] = [
    "gyro_white",
    "gyro_bias_walk",
    "gyro_bias_start",
    "gyro_bias_gm_sigma",
    "gyro_bias_gm_tau",
    "accel_white",
    "accel_bias_walk",
    "accel_bias_start",
    "accel_bias_gm_sigma",
    "accel_bias_gm_tau",
];

/// The `gps_model.*` parameters' names, after `gps_model.`, and the most each may be
/// (all 0 or more). A fraction of the sky above 1 never comes: `multipath_enter` 2 turns
/// multipath off. `gps_model.sky_elevations` (rad, a list) is apart: [`gps_model`].
pub const GPS_MODEL_KEYS: [(&str, f64); 17] = [
    ("white", 50.0),
    ("vertical_white", 100.0),
    ("drift_sigma", 50.0),
    ("drift_tau", 100_000.0),
    ("sky_azimuths", 64.0),
    ("sky_length", 2000.0),
    ("multipath_enter", 2.0),
    ("multipath_leave", 2.0),
    ("multipath_rate", 10.0),
    ("multipath_size_min", 100.0),
    ("multipath_size_max", 100.0),
    ("multipath_hold_min", 600.0),
    ("multipath_hold_max", 600.0),
    ("multipath_settle", 60.0),
    ("dropout_enter", 2.0),
    ("dropout_leave", 2.0),
    ("cov_gain", 100.0),
];

/// The most `gps_model.<name>` may be; None for a name it doesn't have.
#[must_use]
pub fn gps_most(name: &str) -> Option<f64> {
    GPS_MODEL_KEYS
        .iter()
        .find(|(key, _)| *key == name)
        .map(|&(_, most)| most)
}

/// The value `gps_model.<name>` has when not given: a perfect GPS (no noise, no rays,
/// never multipath, never a dropout).
#[must_use]
pub fn gps_unset(name: &str) -> f64 {
    match name {
        "multipath_enter" | "multipath_leave" | "dropout_enter" | "dropout_leave" => 2.0,
        _ => 0.0,
    }
}

/// The GPS model from its parameters, each checked: `get` reads one by its name after
/// `gps_model.` ([`GPS_MODEL_KEYS`]); `elevations` is `gps_model.sky_elevations` (rad,
/// each 0 to pi/2).
///
/// # Errors
///
/// [`ParamError::GpsModel`] for a number out of range, an elevation outside 0 to pi/2 or
/// an azimuth count that isn't whole; [`ParamError::GpsOrder`] for a leave above its
/// enter, or a min above its max.
pub fn gps_model(get: impl Fn(&str) -> f64, elevations: &[f64]) -> Result<GpsModel, ParamError> {
    let read = |name: &str| -> Result<f64, ParamError> {
        let v = get(name);
        let most = gps_most(name).unwrap_or(0.0);
        if (0.0..=most).contains(&v) {
            Ok(v)
        } else {
            Err(ParamError::GpsModel(name.to_owned(), v))
        }
    };
    let azimuths = read("sky_azimuths")?;
    if azimuths.fract() != 0.0 {
        return Err(ParamError::GpsModel("sky_azimuths".into(), azimuths));
    }
    if let Some(&e) = elevations
        .iter()
        .find(|e| !(0.0..=std::f64::consts::FRAC_PI_2).contains(*e))
    {
        return Err(ParamError::GpsModel("sky_elevations".into(), e));
    }
    let band = |enter: &str, leave: &str, what| -> Result<Hysteresis, ParamError> {
        let h = Hysteresis {
            enter: read(enter)?,
            leave: read(leave)?,
        };
        if h.leave > h.enter {
            return Err(ParamError::GpsOrder(what));
        }
        Ok(h)
    };
    let span = |lo: &str, hi: &str, what| -> Result<(f64, f64), ParamError> {
        let s = (read(lo)?, read(hi)?);
        if s.0 > s.1 {
            return Err(ParamError::GpsOrder(what));
        }
        Ok(s)
    };
    Ok(GpsModel {
        white: read("white")?,
        vertical_white: read("vertical_white")?,
        drift_sigma: read("drift_sigma")?,
        drift_tau: read("drift_tau")?,
        sky: Sky {
            azimuths: azimuths as usize,
            elevations: elevations.to_vec(),
            length: read("sky_length")?,
        },
        multipath: Multipath {
            band: band(
                "multipath_enter",
                "multipath_leave",
                "multipath_leave above multipath_enter",
            )?,
            rate: read("multipath_rate")?,
            size: span(
                "multipath_size_min",
                "multipath_size_max",
                "multipath_size_min above multipath_size_max",
            )?,
            hold: span(
                "multipath_hold_min",
                "multipath_hold_max",
                "multipath_hold_min above multipath_hold_max",
            )?,
            settle: read("multipath_settle")?,
        },
        dropout: band(
            "dropout_enter",
            "dropout_leave",
            "dropout_leave above dropout_enter",
        )?,
        cov_gain: read("cov_gain")?,
    })
}

/// `gps_rate` (Hz), checked.
///
/// # Errors
///
/// [`ParamError::GpsRate`] outside 1 to 20 Hz (or NaN).
pub fn gps_rate(v: f64) -> Result<f64, ParamError> {
    if (1.0..=20.0).contains(&v) {
        Ok(v)
    } else {
        Err(ParamError::GpsRate(v))
    }
}

/// `gps_mount_error_xyz` (m, in `base_link`): where the antenna really is against
/// `gps_link`.
///
/// # Errors
///
/// [`ParamError::Mount`] unless three numbers; [`ParamError::GpsMountError`] for one more
/// than [`MOST_MOUNT_ERROR`] either way (or NaN).
pub fn gps_mount_error(xyz: &[f64]) -> Result<Vec3, ParamError> {
    if let Some(&v) = xyz
        .iter()
        .find(|v| v.is_nan() || v.abs() > MOST_MOUNT_ERROR)
    {
        return Err(ParamError::GpsMountError(v));
    }
    let [x, y, z]: [f64; 3] = xyz
        .try_into()
        .map_err(|_| ParamError::Mount("gps_mount_error_xyz", xyz.len()))?;
    Ok(Vec3::new(x, y, z))
}

/// A sensor's mount from vehicle.yaml's xyz (m) and rpy (rad).
///
/// # Errors
///
/// [`ParamError::Mount`] if either isn't three numbers.
pub fn mount(xyz: &[f64], rpy: &[f64]) -> Result<Pose, ParamError> {
    let three = |v: &[f64], what| -> Result<[f64; 3], ParamError> {
        v.try_into().map_err(|_| ParamError::Mount(what, v.len()))
    };
    Ok(Pose::from_xyz_rpy(three(xyz, "xyz")?, three(rpy, "rpy")?))
}

/// ns on the simulated clock as ROS's (sec, nanosec).
#[must_use]
pub fn stamp(ns: u64) -> (i32, u32) {
    ((ns / 1_000_000_000) as i32, (ns % 1_000_000_000) as u32)
}

/// ROS's (sec, nanosec) as ns; a time before 0 is 0.
#[must_use]
pub fn nanoseconds(sec: i32, nanosec: u32) -> u64 {
    u64::try_from(sec).unwrap_or(0) * 1_000_000_000 + u64::from(nanosec)
}

/// The turn about z (rad) of a quaternion (x, y, z, w).
#[must_use]
pub fn yaw(q: [f64; 4]) -> f64 {
    let [x, y, z, w] = q;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

/// A pose as a service gives it: the position (m) and the orientation (x, y, z, w).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// m, in the map.
    pub position: [f64; 3],
    /// (x, y, z, w).
    pub orientation: [f64; 4],
}

/// A twist as a service gives it: linear (m/s) then angular (rad/s), x, y, z each.
pub type Twist6 = [f64; 6];

/// Why a service says no.
#[derive(Debug, Clone, PartialEq)]
pub enum Refusal {
    /// The pose isn't in the map (the world): its frame.
    Frame(String),
    /// The car is placed standing still.
    CarMoving,
    /// A model moves on the ground only: linear x, y and angular z.
    OffTheGround,
    /// The position isn't finite, or the quaternion isn't a unit one.
    BadPose,
    /// The pose or the twist isn't finite.
    NotFinite,
    /// No uri.
    NoUri,
    /// `model://<name>` in none of the model folders: the uri, the folders.
    NoModel(String, Vec<PathBuf>),
    /// Nothing of this name was placed (spawn it first).
    NotPlaced(String),
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Refusal::Frame(frame) => {
                write!(f, "the pose must be in the map (the world), not {frame}")
            }
            Refusal::CarMoving => {
                f.write_str("the car is placed standing still: give a zero twist")
            }
            Refusal::OffTheGround => {
                f.write_str("a model moves on the ground: linear x, y and angular z only")
            }
            Refusal::BadPose => {
                f.write_str("the position must be finite and the quaternion a unit one")
            }
            Refusal::NotFinite => f.write_str("the pose and the twist must be finite"),
            Refusal::NoUri => f.write_str("no uri: give an SDF model file"),
            Refusal::NoModel(uri, models) => write!(f, "no {uri} in {models:?}"),
            Refusal::NotPlaced(name) => {
                write!(f, "nothing called {name} was placed (the car is {CAR})")
            }
        }
    }
}

impl std::error::Error for Refusal {}

/// What a SetEntityState asks for, once checked.
#[derive(Debug, Clone, PartialEq)]
pub enum SetState {
    /// The car, put at (x, y, yaw) in the map, standing still.
    Car {
        /// m.
        x: f64,
        /// m.
        y: f64,
        /// rad.
        yaw: f64,
    },
    /// A placed model (its name), put at a pose, then moving at a velocity.
    Model {
        /// Its name.
        name: String,
        /// Where (x, y, z and yaw).
        pose: Pose,
        /// Still, or walking on.
        velocity: Velocity,
    },
}

/// A SetEntityState request checked: the car at a pose, standing still (Gazebo's
/// `set_pose`), or a placed model at a pose, then moving on the ground (TODO 170).
///
/// # Errors
///
/// A [`Refusal`]: the frame, a moving car, a model off the ground, a bad pose.
pub fn set_state(
    entity: &str,
    frame: &str,
    at: &Placement,
    twist: &Twist6,
) -> Result<SetState, Refusal> {
    let frame = frame.trim_start_matches('/');
    if !matches!(frame, "" | "world" | "map") {
        return Err(Refusal::Frame(frame.to_string()));
    }
    let [px, py, pz] = at.position;
    let yaw = yaw(at.orientation);
    if entity == CAR {
        if twist.iter().any(|v| *v != 0.0) {
            return Err(Refusal::CarMoving);
        }
        let norm = at.orientation.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !(px.is_finite() && py.is_finite() && (norm - 1.0).abs() < 0.01) {
            return Err(Refusal::BadPose);
        }
        return Ok(SetState::Car { x: px, y: py, yaw });
    }
    let [vx, vy, vz, wx, wy, wz] = *twist;
    if [vz, wx, wy].iter().any(|v| *v != 0.0) {
        return Err(Refusal::OffTheGround);
    }
    if ![px, py, pz, vx, vy, wz].iter().all(|v| v.is_finite()) {
        return Err(Refusal::NotFinite);
    }
    Ok(SetState::Model {
        name: entity.to_string(),
        pose: Pose::new(Vec3::new(px, py, pz), Rot3::from_yaw(yaw)),
        velocity: Velocity {
            x: vx,
            y: vy,
            yaw_rate: wz,
        },
    })
}

/// A SpawnEntity's uri as a model file: `model://<name>` found in the model folders (its
/// `model.sdf`), `file://<path>`, or a plain path.
///
/// # Errors
///
/// [`Refusal::NoUri`] for an empty uri, [`Refusal::NoModel`] for a `model://` in none of
/// the folders.
pub fn model_file(uri: &str, models: &[PathBuf]) -> Result<PathBuf, Refusal> {
    if uri.is_empty() {
        return Err(Refusal::NoUri);
    }
    match uri.strip_prefix("model://") {
        Some(name) => models
            .iter()
            .map(|m| m.join(name).join("model.sdf"))
            .find(|p| p.is_file())
            .ok_or_else(|| Refusal::NoModel(uri.to_string(), models.to_vec())),
        None => Ok(PathBuf::from(uri.strip_prefix("file://").unwrap_or(uri))),
    }
}

/// A spawned model's name: the one asked for, else its folder's (`.../post/model.sdf`:
/// post), else `model`.
#[must_use]
pub fn model_name(asked: &str, file: &Path) -> String {
    if !asked.is_empty() {
        return asked.to_string();
    }
    file.parent()
        .and_then(Path::file_name)
        .map_or_else(|| "model".into(), |n| n.to_string_lossy().into_owned())
}

/// The pose a SpawnEntity's initial_pose gives: x, y, z and its yaw only.
#[must_use]
pub fn spawn_pose(at: &Placement) -> Pose {
    let [x, y, z] = at.position;
    Pose::new(Vec3::new(x, y, z), Rot3::from_yaw(yaw(at.orientation)))
}

/// What the cameras must hear after a change to the placed models (the digital twin, step
/// 5: the world sim moves the other cars at 10 Hz, and a camera that rebuilt its whole world
/// for each move would fall behind).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tell {
    /// A model came or went: the whole list again (`vehicle/sim/entities`, latched), and the
    /// poses with it.
    List,
    /// Only where they are now (`vehicle/sim/entity_poses`, in the list's order).
    Poses,
}

/// One placed model: its SDF file, its pose, and what the rays meet (read once, at spawn).
#[derive(Debug, Clone, PartialEq)]
pub struct Model<M> {
    /// The SDF file it was read from.
    pub file: PathBuf,
    /// Where it was put last, in the map.
    pub pose: Pose,
    /// Its shape, kept so a move never reads the file again.
    pub mesh: M,
}

/// Every model placed while running, by name (so the list and the poses share one order).
#[derive(Debug, Clone, PartialEq)]
pub struct Placed<M> {
    models: std::collections::BTreeMap<String, Model<M>>,
}

impl<M> Default for Placed<M> {
    fn default() -> Self {
        Placed {
            models: std::collections::BTreeMap::new(),
        }
    }
}

impl<M: Clone> Placed<M> {
    /// Puts a model in (or replaces one of the same name): the list changes.
    pub fn spawn(&mut self, name: &str, file: PathBuf, pose: Pose, mesh: M) -> Tell {
        self.models
            .insert(name.to_string(), Model { file, pose, mesh });
        Tell::List
    }

    /// Moves a placed model: only the poses change. Its shape comes back, for the world.
    ///
    /// # Errors
    ///
    /// [`Refusal::NotPlaced`] if nothing of that name was placed.
    pub fn place(&mut self, name: &str, pose: Pose) -> Result<(M, Tell), Refusal> {
        let model = self
            .models
            .get_mut(name)
            .ok_or_else(|| Refusal::NotPlaced(name.to_string()))?;
        model.pose = pose;
        Ok((model.mesh.clone(), Tell::Poses))
    }

    /// Takes a model away: the list changes. `None` if there was none of that name.
    pub fn delete(&mut self, name: &str) -> Option<Tell> {
        self.models.remove(name).map(|_| Tell::List)
    }

    /// Whether a model of that name is placed.
    #[must_use]
    pub fn contains(&self, name: &str) -> bool {
        self.models.contains_key(name)
    }

    /// Each model's name and its model, in the one order the list and the poses share.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &Model<M>)> {
        self.models.iter().map(|(n, m)| (n.as_str(), m))
    }

    /// Each model's pose, in the list's order.
    #[must_use]
    pub fn poses(&self) -> Vec<Pose> {
        self.models.values().map(|m| m.pose).collect()
    }
}

/// Keeps the simulated time with the wall's, at `real_time_factor`.
#[derive(Debug, Clone, PartialEq)]
pub struct Pace {
    rtf: f64,
    /// The wall time and the simulated time (ns) the pace counts from.
    origin: (Duration, u64),
}

/// What to do after a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// Run on: as fast as it can, or behind but catching up.
    Go,
    /// Sleep this long: ahead of the wall.
    Sleep(Duration),
    /// Too far behind (over [`Pace::GIVE_UP`]): run on from here, slower than asked, as
    /// Gazebo does, rather than rush a burst of steps.
    Rebase,
}

impl Pace {
    /// Behind more than this, the pace starts again from now.
    pub const GIVE_UP: Duration = Duration::from_millis(100);

    /// A pace from `wall` (the wall clock's time now, from any fixed start) and the
    /// simulated `sim_ns` now; `rtf` 0: as fast as it can.
    #[must_use]
    pub fn new(rtf: f64, wall: Duration, sim_ns: u64) -> Self {
        Pace {
            rtf,
            origin: (wall, sim_ns),
        }
    }

    /// After a step: the simulated time is `sim_ns`, the wall's `wall`.
    pub fn after_step(&mut self, sim_ns: u64, wall: Duration) -> Wait {
        if self.rtf <= 0.0 {
            return Wait::Go;
        }
        let (wall0, sim0) = self.origin;
        let simulated = sim_ns.saturating_sub(sim0) as f64 * 1e-9;
        let due = wall0 + Duration::from_secs_f64(simulated / self.rtf);
        if due > wall {
            Wait::Sleep(due - wall)
        } else if wall - due > Self::GIVE_UP {
            self.origin = (wall, sim_ns);
            Wait::Rebase
        } else {
            Wait::Go
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sky() -> SkySeed {
        SkySeed {
            seed: 7,
            sigma: 0.49,
            tau: 300.0,
            shared: 0.7,
            epoch: 1.8e9,
        }
    }

    #[test]
    fn a_sky_counts_only_before_the_start_and_at_real_time() {
        let mut door = SkyDoor::new(1.0, false, true);
        assert_eq!(door.wait(1.0), Ok(Some(Duration::from_secs(1))));
        assert_eq!(door.offer(sky()), SkyOffer::Take(sky()));
        // Latched, sent again: nothing; a new one after it: refused, said once.
        assert_eq!(door.offer(sky()), SkyOffer::Again);
        let other = SkySeed { seed: 8, ..sky() };
        let late = SkyOffer::Refused {
            why: SkyRefusal::AfterFirstFix,
            say: true,
        };
        assert_eq!(door.offer(other), late);
        assert_eq!(
            door.offer(other),
            SkyOffer::Refused {
                why: SkyRefusal::AfterFirstFix,
                say: false
            }
        );

        let mut started = SkyDoor::new(1.0, false, true);
        started.start();
        assert_eq!(started.offer(sky()), late);

        for (rtf, lockstep) in [(0.0, false), (2.0, false), (1.0, true)] {
            let mut door = SkyDoor::new(rtf, lockstep, true);
            assert_eq!(door.wait(1.0), Ok(None), "no wait off real time");
            assert_eq!(
                door.offer(sky()),
                SkyOffer::Refused {
                    why: SkyRefusal::NotRealTime,
                    say: true
                }
            );
        }
        assert_eq!(SkyDoor::new(1.0, false, true).wait(0.0), Ok(None));
        // Plain noise: no drift to share, so no wait either.
        let mut plain = SkyDoor::new(1.0, false, false);
        assert_eq!(plain.wait(1.0), Ok(None));
        assert_eq!(
            plain.offer(sky()),
            SkyOffer::Refused {
                why: SkyRefusal::NoDrift,
                say: true
            }
        );
        assert!(SkyDoor::new(1.0, false, true).wait(-1.0).is_err());
    }

    #[test]
    fn a_sky_out_of_range_is_refused_by_name() {
        let mut door = SkyDoor::new(1.0, false, true);
        let bad = SkySeed {
            shared: 1.5,
            ..sky()
        };
        assert_eq!(
            door.offer(bad),
            SkyOffer::Refused {
                why: SkyRefusal::Invalid("shared"),
                say: true
            }
        );
        for (bad, name) in [
            (
                SkySeed {
                    sigma: -1.0,
                    ..sky()
                },
                "sigma",
            ),
            (SkySeed { tau: 0.0, ..sky() }, "tau"),
            (
                SkySeed {
                    epoch: f64::NAN,
                    ..sky()
                },
                "epoch",
            ),
        ] {
            assert_eq!(bad.check(), Err(SkyRefusal::Invalid(name)));
        }
        // Still open for a good one.
        assert_eq!(door.offer(sky()), SkyOffer::Take(sky()));
    }

    const LEVEL: [f64; 4] = [0.0, 0.0, 0.0, 1.0];

    fn at(x: f64, y: f64, yaw: f64) -> Placement {
        Placement {
            position: [x, y, 0.0],
            orientation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
        }
    }

    #[test]
    fn parameters_out_of_range_are_refused_with_their_name() {
        assert_eq!(wheel_noise(0.05), Ok(0.05));
        assert_eq!(imu_noise("gyro_white", 0.01), Ok(0.01));
        assert!(imu_noise("gyro_white", -0.01).is_err());
        assert!(imu_noise("gyro_white", f64::NAN).is_err());
        assert_eq!(
            imu_noise("accel_white", 11.0),
            Err(ParamError::ImuModel("accel_white".into(), 11.0))
        );
        assert_eq!(imu_rate(200.0), Ok(200.0));
        assert!(imu_rate(0.0).is_err() && imu_rate(2000.0).is_err());
        assert!(mount_error(&[0.0, 0.0, -0.05], &[0.0, 0.02, 0.0]).is_ok());
        assert_eq!(
            mount_error(&[0.0, 0.0, 0.6], &[0.0; 3]),
            Err(ParamError::MountError("xyz", 0.6))
        );
        assert!(mount_error(&[0.0; 3], &[f64::NAN, 0.0, 0.0]).is_err());
        assert!(mount_error(&[0.0; 2], &[0.0; 3]).is_err());
        let model = imu_model(
            |name| if name == "gyro_white" { 0.01 } else { 0.0 },
            Pose::IDENTITY,
        )
        .expect("in range");
        assert_eq!(model.gyro.white, 0.01);
        assert_eq!(model.accel, AxisNoise::default());
        assert!(imu_model(|_| -1.0, Pose::IDENTITY).is_err());
        assert_eq!(IMU_MODEL_KEYS.len(), 10);
        assert_eq!(wheel_noise(1.5), Err(ParamError::WheelNoise(1.5)));
        assert!(wheel_noise(f64::NAN).is_err());
        assert_eq!(wheel_slip(-0.02), Ok(-0.02));
        assert!(wheel_slip(0.6).is_err());
        assert_eq!(step_ns(0.001), Ok(1_000_000));
        assert!(step_ns(0.0).is_err() && step_ns(0.02).is_err());
        assert_eq!(real_time_factor(0.0), Ok(0.0));
        assert!(real_time_factor(-1.0).is_err());
        let words = ParamError::WheelSlip(0.6).to_string();
        assert!(words.starts_with("wheel_slip:=0.6"), "{words}");
    }

    #[test]
    fn the_gps_model_is_checked_and_unset_is_perfect() {
        let perfect = gps_model(gps_unset, &[]).expect("unset");
        assert_eq!(
            perfect,
            GpsModel {
                multipath: Multipath {
                    band: Hysteresis {
                        enter: 2.0,
                        leave: 2.0
                    },
                    ..Multipath::OFF
                },
                dropout: Hysteresis {
                    enter: 2.0,
                    leave: 2.0
                },
                ..GpsModel::default()
            }
        );
        let ublox = |name: &str| match name {
            "white" => 0.3,
            "drift_sigma" => 1.0,
            "drift_tau" => 300.0,
            "sky_azimuths" => 8.0,
            "sky_length" => 200.0,
            "multipath_enter" => 0.5,
            "multipath_leave" => 0.375,
            "multipath_size_min" => 2.0,
            "multipath_size_max" => 8.0,
            other => gps_unset(other),
        };
        let elevations = [0.436, 0.873];
        let m = gps_model(ublox, &elevations).expect("in range");
        assert_eq!((m.sky.azimuths, m.sky.elevations.len()), (8, 2));
        assert_eq!(m.multipath.size, (2.0, 8.0));
        assert_eq!(
            gps_model(|n| if n == "white" { -1.0 } else { ublox(n) }, &elevations),
            Err(ParamError::GpsModel("white".into(), -1.0))
        );
        assert!(gps_model(|n| if n == "sky_azimuths" { 7.5 } else { ublox(n) }, &[]).is_err());
        assert!(gps_model(ublox, &[2.0]).is_err());
        assert_eq!(
            gps_model(
                |n| if n == "multipath_leave" {
                    0.6
                } else {
                    ublox(n)
                },
                &[]
            ),
            Err(ParamError::GpsOrder(
                "multipath_leave above multipath_enter"
            ))
        );
        assert!(gps_model(
            |n| if n == "multipath_size_min" {
                9.0
            } else {
                ublox(n)
            },
            &[]
        )
        .is_err());
        let words = ParamError::GpsModel("white".into(), -1.0).to_string();
        assert!(words.starts_with("gps_model.white:=-1"), "{words}");
        assert_eq!(gps_rate(5.0), Ok(5.0));
        assert!(gps_rate(0.5).is_err() && gps_rate(f64::NAN).is_err());
        assert_eq!(
            gps_mount_error(&[0.0, 0.1, 0.0]),
            Ok(Vec3::new(0.0, 0.1, 0.0))
        );
        assert!(gps_mount_error(&[0.0, 0.6, 0.0]).is_err());
        assert!(gps_mount_error(&[0.0; 2]).is_err());
        assert_eq!(GPS_MODEL_KEYS.len(), 17);
    }

    #[test]
    fn a_mount_is_three_numbers_and_three_angles() {
        let m = mount(&[1.0, 0.0, 1.4], &[0.0, 0.0, 0.0]).expect("a mount");
        assert_eq!(m.position, Vec3::new(1.0, 0.0, 1.4));
        assert_eq!(
            mount(&[1.0, 2.0], &[0.0; 3]),
            Err(ParamError::Mount("xyz", 2))
        );
        assert_eq!(mount(&[0.0; 3], &[]), Err(ParamError::Mount("rpy", 0)));
    }

    #[test]
    fn stamps_split_and_join_whole_seconds() {
        assert_eq!(stamp(0), (0, 0));
        assert_eq!(stamp(12_345_678_901), (12, 345_678_901));
        assert_eq!(nanoseconds(12, 345_678_901), 12_345_678_901);
        assert_eq!(nanoseconds(-1, 5), 5, "before 0 counts as 0");
    }

    #[test]
    fn a_quaternions_yaw() {
        for yaw_in in [0.0, 1.0, -2.5, 3.0] {
            assert!((yaw(at(0.0, 0.0, yaw_in).orientation) - yaw_in).abs() < 1e-12);
        }
    }

    #[test]
    fn the_car_is_placed_standing_still_in_the_map() {
        let still = [0.0; 6];
        assert_eq!(
            set_state(CAR, "map", &at(3.0, -4.0, 1.0), &still),
            Ok(SetState::Car {
                x: 3.0,
                y: -4.0,
                yaw: yaw(at(0.0, 0.0, 1.0).orientation)
            })
        );
        for frame in ["", "/world", "world"] {
            assert!(set_state(CAR, frame, &at(0.0, 0.0, 0.0), &still).is_ok());
        }
        assert_eq!(
            set_state(CAR, "odom", &at(0.0, 0.0, 0.0), &still),
            Err(Refusal::Frame("odom".into()))
        );
        let moving = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(
            set_state(CAR, "map", &at(0.0, 0.0, 0.0), &moving),
            Err(Refusal::CarMoving)
        );
        let squashed = Placement {
            position: [0.0; 3],
            orientation: [0.0, 0.0, 0.0, 0.5],
        };
        assert_eq!(
            set_state(CAR, "map", &squashed, &still),
            Err(Refusal::BadPose)
        );
        let lost = Placement {
            position: [f64::NAN, 0.0, 0.0],
            orientation: LEVEL,
        };
        assert_eq!(set_state(CAR, "map", &lost, &still), Err(Refusal::BadPose));
    }

    #[test]
    fn a_model_walks_on_the_ground_only() {
        let walk = [0.8, -0.2, 0.0, 0.0, 0.0, 0.1];
        let Ok(SetState::Model {
            name,
            pose,
            velocity,
        }) = set_state("walker", "map", &at(5.0, 1.0, 0.0), &walk)
        else {
            panic!("a walker is placed");
        };
        assert_eq!(name, "walker");
        assert_eq!(pose.position, Vec3::new(5.0, 1.0, 0.0));
        assert_eq!(
            velocity,
            Velocity {
                x: 0.8,
                y: -0.2,
                yaw_rate: 0.1
            }
        );
        let flying = [0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
        assert_eq!(
            set_state("walker", "map", &at(0.0, 0.0, 0.0), &flying),
            Err(Refusal::OffTheGround)
        );
        let wild = [f64::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(
            set_state("walker", "map", &at(0.0, 0.0, 0.0), &wild),
            Err(Refusal::NotFinite)
        );
    }

    #[test]
    fn a_spawned_models_file_and_name() {
        let here = std::env::temp_dir().join(format!("sim-core-node-{}", std::process::id()));
        let post = here.join("post");
        std::fs::create_dir_all(&post).expect("a folder");
        std::fs::write(post.join("model.sdf"), "<sdf/>").expect("a file");
        let models = vec![PathBuf::from("/nowhere"), here.clone()];
        let found = model_file("model://post", &models).expect("found");
        assert_eq!(found, post.join("model.sdf"));
        assert_eq!(model_name("", &found), "post");
        assert_eq!(model_name("box1", &found), "box1");
        assert_eq!(model_name("", Path::new("/")), "model");
        assert_eq!(
            model_file("file:///a/b.sdf", &models),
            Ok(PathBuf::from("/a/b.sdf"))
        );
        assert_eq!(model_file("b.sdf", &models), Ok(PathBuf::from("b.sdf")));
        assert_eq!(model_file("", &models), Err(Refusal::NoUri));
        assert!(matches!(
            model_file("model://kerb", &models),
            Err(Refusal::NoModel(..))
        ));
        std::fs::remove_dir_all(&here).ok();
    }

    #[test]
    fn a_placed_model_with_zero_twist_holds_still() {
        let still = [0.0; 6];
        let Ok(SetState::Model { velocity, pose, .. }) =
            set_state("other-car", "map", &at(12.0, -3.0, 0.5), &still)
        else {
            panic!("another car is placed");
        };
        assert!(velocity.is_still(), "no twist: it stands where it was put");
        assert_eq!(pose.position, Vec3::new(12.0, -3.0, 0.0));
    }

    #[test]
    fn the_list_goes_out_only_on_spawn_and_delete_the_poses_on_each_move() {
        let mut placed = Placed::<u8>::default();
        let here = |x| Pose::new(Vec3::new(x, 0.0, 0.0), Rot3::from_yaw(0.0));
        assert_eq!(placed.spawn("b", "b.sdf".into(), here(1.0), 7), Tell::List);
        assert_eq!(placed.spawn("a", "a.sdf".into(), here(2.0), 8), Tell::List);
        assert_eq!(placed.place("b", here(5.0)), Ok((7, Tell::Poses)));
        assert_eq!(placed.place("b", here(6.0)), Ok((7, Tell::Poses)));
        assert_eq!(
            placed.place("c", here(0.0)),
            Err(Refusal::NotPlaced("c".into()))
        );
        // The poses in the list's order: a, then b.
        let names: Vec<&str> = placed.iter().map(|(n, _)| n).collect();
        assert_eq!(names, ["a", "b"]);
        let xs: Vec<f64> = placed.poses().iter().map(|p| p.position.x).collect();
        assert_eq!(xs, [2.0, 6.0]);
        // A delete takes it away and the list changes; a second delete finds none.
        assert_eq!(placed.delete("b"), Some(Tell::List));
        assert!(!placed.contains("b"));
        assert_eq!(placed.delete("b"), None);
        assert_eq!(placed.poses().len(), 1);
    }

    #[test]
    fn the_pace_sleeps_ahead_runs_behind_and_gives_up_far_behind() {
        let ms = Duration::from_millis;
        let mut pace = Pace::new(1.0, ms(1000), 0);
        assert_eq!(pace.after_step(10_000_000, ms(1000)), Wait::Sleep(ms(10)));
        assert_eq!(
            pace.after_step(10_000_000, ms(1050)),
            Wait::Go,
            "a little behind"
        );
        assert_eq!(pace.after_step(10_000_000, ms(1200)), Wait::Rebase);
        // From there: 1200 ms on the wall is 10 ms simulated.
        assert_eq!(pace.after_step(20_000_000, ms(1200)), Wait::Sleep(ms(10)));
        // Half real time: 10 ms simulated takes 20 ms.
        let mut slow = Pace::new(0.5, ms(0), 0);
        assert_eq!(slow.after_step(10_000_000, ms(0)), Wait::Sleep(ms(20)));
        let mut flat_out = Pace::new(0.0, ms(0), 0);
        assert_eq!(flat_out.after_step(10_000_000_000, ms(0)), Wait::Go);
    }
}

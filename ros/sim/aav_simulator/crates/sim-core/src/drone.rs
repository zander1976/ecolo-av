//! A multirotor drone (RavenBody step 8, `physics: drone`; the P2P world's DQ8): thrust and
//! attitude, under gravity (9.81), with an autopilot on top and a mission to fly.
//!
//! ```text
//!  Mission (take off, hold, go to, land) ──▶ a velocity wanted (forward, left, up), turn rate
//!  or a twist on /control/sim/cmd_vel    ──┘
//!         │
//!  Autopilot: velocity error ─▶ acceleration wanted ─▶ thrust (N) and roll, pitch (rad)
//!         │
//!  Multirotor: roll, pitch follow theirs (a lag, tilt_tau); thrust along the body's up;
//!              a = thrust / mass · up − g ẑ − drag · (v − wind);  the ground stops it (z ≥ 0)
//! ```
//!
//! With [`Rotors`] (`Airframe::rotors`) there is no lag to assume: four rotors push, each a
//! little late, and the body turns as its weight lets it. With [`Wind`] the air moves: the
//! drag is against the air, and the autopilot doesn't know.
//!
//! Behind the car model's [`CarModel`] trait, so the loop, the walls and the publishers
//! treat it as a vehicle: its [`CarState`] is the drone seen from above (x, y, yaw, the
//! forward speed). Its height and tilt come from [`Drone::pose`]. The ground is flat at
//! z = 0 (the world's ground plane); a drone sits on it until its thrust lifts it.
//! Units: m, m/s, rad, s, kg, N. REP-103: x forward, y left, z up.

use std::fmt;
use std::str::FromStr;

use crate::car::{CarModel, CarState, Command};
use crate::math::{wrap, Pose, Rot3, Vec3};
use crate::noise::{GaussMarkov, Noise};
use crate::urdf::Robot;
use crate::world::GRAVITY;

/// A multirotor's build: what it weighs and what its rotors can do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Airframe {
    /// kg.
    pub mass: f64,
    /// N: all rotors at full power (twice the weight: a typical quadrotor).
    pub max_thrust: f64,
    /// rad: the most it tilts, roll or pitch.
    pub max_tilt: f64,
    /// s: how fast roll and pitch follow what the autopilot asks (a first-order lag).
    pub tilt_tau: f64,
    /// rad/s: the fastest it turns.
    pub max_yaw_rate: f64,
    /// 1/s: air drag, per m/s of speed.
    pub drag: f64,
    /// Its four rotors and how hard it is to turn; `None`: roll and pitch just lag.
    pub rotors: Option<Rotors>,
}

/// Four rotors at the corners, and the body they turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotors {
    /// kg m²: about x, y and z.
    pub inertia: Vec3,
    /// m: each rotor this far ahead or behind, and this far left or right.
    pub arm: f64,
    /// s: how late a rotor's push follows what it is asked.
    pub lag: f64,
    /// m: a rotor's twist about its own shaft, per newton of push (it turns the drone).
    pub twist: f64,
}

/// 1/s: a tilt error into a turn rate, and a turn rate error into a turning push.
const TILT_GAIN: f64 = 6.0;
const RATE_GAIN: f64 = 18.0;
/// rad/s: the fastest it tips.
const MAX_TIP: f64 = 4.0;

impl Rotors {
    /// The sample's motors on a body this hard to turn, its rotors `arm` m out each way.
    #[must_use]
    pub fn new(inertia: Vec3, arm: f64) -> Self {
        Self {
            inertia,
            arm,
            lag: 0.04,
            twist: 0.016,
        }
    }

    /// N: what each rotor is asked (front left, front right, rear left, rear right) for this
    /// much thrust and these turning pushes (N m, about x, y, z).
    fn share(&self, thrust: f64, turn: Vec3) -> [f64; 4] {
        let (x, y, z) = (
            turn.x / (4.0 * self.arm),
            turn.y / (4.0 * self.arm),
            turn.z / (4.0 * self.twist),
        );
        let each = thrust / 4.0;
        [
            each + x - y + z,
            each - x - y - z,
            each + x + y - z,
            each - x + y + z,
        ]
    }

    /// The thrust (N) and turning pushes (N m) four rotors make together.
    fn together(&self, [fl, fr, rl, rr]: [f64; 4]) -> (f64, Vec3) {
        (
            fl + fr + rl + rr,
            Vec3::new(
                self.arm * (fl + rl - fr - rr),
                self.arm * (rl + rr - fl - fr),
                self.twist * (fl + rr - fr - rl),
            ),
        )
    }
}

/// The air's own motion: a steady wind, and gusts round it.
#[derive(Debug, Clone)]
pub struct Wind {
    /// m/s, map frame.
    pub steady: Vec3,
    gusts: [GaussMarkov; 3],
    noise: Noise,
}

/// s: how long a gust lasts, about.
const GUST_TAU: f64 = 1.5;

impl Wind {
    /// `steady` m/s, and gusts of `gust` m/s (one deviation; a third of it up and down).
    #[must_use]
    pub fn new(steady: Vec3, gust: f64, seed: u64) -> Self {
        let level = GaussMarkov::new(gust, GUST_TAU);
        Self {
            steady,
            gusts: [level, level, GaussMarkov::new(gust / 3.0, GUST_TAU)],
            noise: Noise::portable(seed),
        }
    }

    /// The air `dt` s on.
    fn step(&mut self, dt: f64) -> Vec3 {
        let noise = &mut self.noise;
        let [x, y, z] = self.gusts.each_mut().map(|g| g.step(dt, noise));
        self.steady + Vec3::new(x, y, z)
    }
}

impl Airframe {
    /// A small quadrotor of `mass` kg: thrust twice its weight, 35° of tilt.
    #[must_use]
    pub fn quad(mass: f64) -> Self {
        Self {
            mass,
            max_thrust: 2.0 * mass * GRAVITY,
            max_tilt: 0.6,
            tilt_tau: 0.1,
            max_yaw_rate: 2.0,
            drag: 0.3,
            rotors: None,
        }
    }

    /// The drone a URDF describes: its mass, and turned by its four rotors against its own
    /// inertia if it gives them (every link's `<inertia>`; four joints that spin about z).
    #[must_use]
    pub fn of(robot: &Robot) -> Self {
        let frame = Self::quad(robot.mass);
        match (robot.inertia, robot.rotors.as_slice()) {
            (Some(inertia), [a, b, c, d]) => {
                let out: f64 = [a, b, c, d].iter().map(|r| r.x.abs() + r.y.abs()).sum();
                frame.with_rotors(Rotors::new(inertia, out / 8.0))
            }
            _ => frame,
        }
    }

    /// The same, turned by four rotors against its own inertia.
    #[must_use]
    pub fn with_rotors(self, rotors: Rotors) -> Self {
        Self {
            rotors: Some(rotors),
            ..self
        }
    }
}

/// The rotors' command: total thrust and the attitude wanted.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Attitude {
    /// N, along the body's up.
    pub thrust: f64,
    /// rad, + right side down (REP-103: about x).
    pub roll: f64,
    /// rad, + nose down (about y).
    pub pitch: f64,
    /// rad/s, + left.
    pub yaw_rate: f64,
}

/// What a drone is told: a velocity in its own heading's frame and a turn rate, as a
/// `TwistStamped` on `/control/sim/cmd_vel` says it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Fly {
    /// m/s: forward, left, up (yaw only: level, whatever the tilt).
    pub velocity: Vec3,
    /// rad/s, + left.
    pub yaw_rate: f64,
}

/// A drone's state in the map frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DroneState {
    /// m: x, y, and z, the height above the ground.
    pub position: Vec3,
    /// m/s, map frame.
    pub velocity: Vec3,
    /// rad.
    pub roll: f64,
    /// rad.
    pub pitch: f64,
    /// rad.
    pub yaw: f64,
    /// rad/s.
    pub yaw_rate: f64,
    /// rad/s, about the body's own x, y and z (only with [`Rotors`]).
    pub turning: Vec3,
    /// m/s, map frame: the air round it.
    pub wind: Vec3,
    /// N, now.
    pub thrust: f64,
    /// On the ground, its weight on its legs.
    pub landed: bool,
}

impl DroneState {
    /// Its pose: `base_link` at the drone's centre bottom.
    #[must_use]
    pub fn pose(&self) -> Pose {
        Pose::new(
            self.position,
            Rot3::from_rpy(self.roll, self.pitch, self.yaw),
        )
    }
}

/// The body's up axis in the map frame for roll, pitch, yaw (ZYX).
fn up_axis(roll: f64, pitch: f64, yaw: f64) -> Vec3 {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    Vec3::new(cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr)
}

/// The airframe in the air: thrust and attitude in, motion out.
#[derive(Debug, Clone)]
pub struct Multirotor {
    frame: Airframe,
    gravity: f64,
    state: DroneState,
    /// N: each rotor's push now (only with [`Rotors`]).
    pushes: [f64; 4],
    wind: Option<Wind>,
}

impl Multirotor {
    /// One standing on the ground at the origin.
    #[must_use]
    pub fn new(frame: Airframe) -> Self {
        Self {
            frame,
            gravity: GRAVITY,
            state: DroneState {
                landed: true,
                ..DroneState::default()
            },
            pushes: [0.0; 4],
            wind: None,
        }
    }

    /// Its build.
    #[must_use]
    pub fn frame(&self) -> &Airframe {
        &self.frame
    }

    /// Where it is and how it moves.
    #[must_use]
    pub fn state(&self) -> &DroneState {
        &self.state
    }

    /// m/s²: the acceleration its thrust and tilt give now, without drag.
    #[must_use]
    pub fn thrust_accel(&self) -> Vec3 {
        let s = &self.state;
        up_axis(s.roll, s.pitch, s.yaw) * (s.thrust / self.frame.mass)
    }

    /// Move on by `dt` s under `cmd`: the tilt lags toward the one asked, the thrust is
    /// what it is asked (within 0 and the most), and the ground holds it up.
    pub fn step(&mut self, cmd: Attitude, dt: f64) {
        let f = self.frame;
        let s = &mut self.state;
        if let Some(wind) = &mut self.wind {
            s.wind = wind.step(dt);
        }
        let cmd = Attitude {
            thrust: cmd.thrust.clamp(0.0, f.max_thrust),
            roll: cmd.roll.clamp(-f.max_tilt, f.max_tilt),
            pitch: cmd.pitch.clamp(-f.max_tilt, f.max_tilt),
            yaw_rate: cmd.yaw_rate.clamp(-f.max_yaw_rate, f.max_yaw_rate),
        };
        if let Some(rotors) = &f.rotors {
            turn(rotors, f.max_thrust / 4.0, &mut self.pushes, s, cmd, dt);
        } else {
            let follow = (dt / f.tilt_tau).min(1.0);
            s.roll += (cmd.roll - s.roll) * follow;
            s.pitch += (cmd.pitch - s.pitch) * follow;
            s.thrust = cmd.thrust;
            s.yaw_rate = cmd.yaw_rate;
        }
        let up = up_axis(s.roll, s.pitch, s.yaw);
        let accel = up * (s.thrust / f.mass)
            - Vec3::new(0.0, 0.0, self.gravity)
            - (s.velocity - s.wind) * f.drag;
        if s.landed && accel.z <= 0.0 {
            // On its legs: the ground takes the weight; it neither slides nor turns.
            s.velocity = Vec3::default();
            s.yaw_rate = 0.0;
            s.turning = Vec3::default();
            (s.roll, s.pitch) = if f.rotors.is_some() {
                (0.0, 0.0)
            } else {
                (s.roll, s.pitch)
            };
            return;
        }
        s.landed = false;
        s.velocity = s.velocity + accel * dt;
        s.position = s.position + s.velocity * dt;
        s.yaw = wrap(s.yaw + s.yaw_rate * dt);
        if s.position.z <= 0.0 {
            // Touch down: the ground stops it, level.
            s.position.z = 0.0;
            s.velocity = Vec3::default();
            s.roll = 0.0;
            s.pitch = 0.0;
            s.turning = Vec3::default();
            s.landed = true;
        }
    }
}

/// `dt` s of turning: the tilt asked into turn rates, those into turning pushes, shared
/// over four rotors that follow a little late; then the body turns as its inertia lets it.
fn turn(r: &Rotors, most: f64, pushes: &mut [f64; 4], s: &mut DroneState, cmd: Attitude, dt: f64) {
    let w = s.turning;
    let i = r.inertia;
    let wanted = Vec3::new(
        (TILT_GAIN * (cmd.roll - s.roll)).clamp(-MAX_TIP, MAX_TIP),
        (TILT_GAIN * (cmd.pitch - s.pitch)).clamp(-MAX_TIP, MAX_TIP),
        cmd.yaw_rate,
    );
    // A spinning body's own pull on its axes: what it would take to hold them.
    let spun = Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
    let own = w.cross(spun);
    let e = (wanted - w) * RATE_GAIN;
    let asked = r.share(cmd.thrust, Vec3::new(i.x * e.x, i.y * e.y, i.z * e.z) + own);
    let follow = (dt / r.lag).min(1.0);
    for (push, ask) in pushes.iter_mut().zip(asked) {
        *push += (ask.clamp(0.0, most) - *push) * follow;
    }
    let (thrust, torque) = r.together(*pushes);
    s.thrust = thrust;
    let t = torque - own;
    s.turning = w + Vec3::new(t.x / i.x, t.y / i.y, t.z / i.z) * dt;
    // The body's own turn rates into roll, pitch and yaw's.
    let w = s.turning;
    let (sr, cr) = s.roll.sin_cos();
    let level = w.y * sr + w.z * cr;
    s.yaw_rate = level / s.pitch.cos();
    s.roll += (w.x + level * s.pitch.tan()) * dt;
    s.pitch += (w.y * cr - w.z * sr) * dt;
}

/// The autopilot: a velocity wanted into thrust and attitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Autopilot {
    /// 1/s: how hard it closes a velocity error (m/s² per m/s).
    pub gain: f64,
    /// m/s: the fastest it flies level.
    pub max_speed: f64,
    /// m/s: the fastest it climbs or sinks.
    pub max_climb: f64,
}

impl Default for Autopilot {
    fn default() -> Self {
        Self {
            gain: 2.5,
            max_speed: 5.0,
            max_climb: 2.0,
        }
    }
}

impl Autopilot {
    /// The rotors' command that brings `state` toward `want`, for `frame` under `gravity`.
    #[must_use]
    pub fn attitude(
        &self,
        frame: &Airframe,
        gravity: f64,
        state: &DroneState,
        want: Fly,
    ) -> Attitude {
        let (sy, cy) = state.yaw.sin_cos();
        let v = want.velocity;
        let (mut fwd, mut left) = (v.x, v.y);
        let level = fwd.hypot(left);
        if level > self.max_speed {
            fwd *= self.max_speed / level;
            left *= self.max_speed / level;
        }
        let wanted = Vec3::new(
            cy * fwd - sy * left,
            sy * fwd + cy * left,
            v.z.clamp(-self.max_climb, self.max_climb),
        );
        // The force asked: close the velocity error, carry the weight, cancel the drag.
        let mut a = (wanted - state.velocity) * self.gain + state.velocity * frame.drag;
        let most = gravity * frame.max_tilt.tan();
        let side = a.x.hypot(a.y);
        if side > most {
            a.x *= most / side;
            a.y *= most / side;
        }
        let force = Vec3::new(a.x, a.y, a.z + gravity) * frame.mass;
        // Into the heading's frame: pitch tips it forward, roll to the right.
        let fx = cy * force.x + sy * force.y;
        let fy = -sy * force.x + cy * force.y;
        let fz = force.z.max(0.0);
        let thrust = (fx * fx + fy * fy + fz * fz).sqrt();
        let (roll, pitch) = if thrust > 1e-9 {
            ((-fy / thrust).clamp(-1.0, 1.0).asin(), fx.atan2(fz))
        } else {
            (0.0, 0.0)
        };
        Attitude {
            thrust,
            roll,
            pitch,
            yaw_rate: want.yaw_rate,
        }
    }
}

/// One step of a mission.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Leg {
    /// Climb straight up to this height (m).
    TakeOff(f64),
    /// Stay where it is this long (s).
    Hold(f64),
    /// Fly level to this point (map x, y, m), at its height.
    GoTo(f64, f64),
    /// Come straight down and stand.
    Land,
}

/// A mission that can't be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BadMission(pub String);

impl fmt::Display for BadMission {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "mission: {}: legs as 'takeoff 3; hold 2; goto 10 5; land'",
            self.0
        )
    }
}

impl std::error::Error for BadMission {}

impl FromStr for Leg {
    type Err = BadMission;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let words: Vec<&str> = s.split_whitespace().collect();
        let bad = || BadMission(s.trim().to_owned());
        let number = |w: &str| -> Result<f64, BadMission> {
            w.parse::<f64>()
                .ok()
                .filter(|n| n.is_finite())
                .ok_or_else(bad)
        };
        match words.as_slice() {
            ["takeoff", h] => {
                let h = number(h)?;
                if h > 0.0 && h <= 120.0 {
                    Ok(Leg::TakeOff(h))
                } else {
                    Err(bad())
                }
            }
            ["hold", t] => {
                let t = number(t)?;
                if t >= 0.0 {
                    Ok(Leg::Hold(t))
                } else {
                    Err(bad())
                }
            }
            ["goto", x, y] => Ok(Leg::GoTo(number(x)?, number(y)?)),
            ["land"] => Ok(Leg::Land),
            _ => Err(bad()),
        }
    }
}

/// m: close enough to a height or a point.
const NEAR: f64 = 0.05;
/// m/s: slow enough to call it there.
const SETTLED: f64 = 0.1;
/// 1/s: a position error into a velocity.
const POSITION_GAIN: f64 = 1.0;
/// m/s: the speed it lands at (the last metre).
const LAND_SPEED: f64 = 0.5;

/// Legs flown one after another; then nothing more.
#[derive(Debug, Clone, PartialEq)]
pub struct Mission {
    legs: Vec<Leg>,
    at: usize,
    /// s on this leg so far.
    leg_time: f64,
    /// Where to stay: set when a leg starts (x, y, z).
    anchor: Option<Vec3>,
}

impl FromStr for Mission {
    type Err = BadMission;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let legs = s
            .split(';')
            .filter(|leg| !leg.trim().is_empty())
            .map(str::parse)
            .collect::<Result<Vec<Leg>, _>>()?;
        if legs.is_empty() {
            return Err(BadMission(s.trim().to_owned()));
        }
        Ok(Mission::new(legs))
    }
}

impl Mission {
    /// The legs, from the first.
    #[must_use]
    pub fn new(legs: Vec<Leg>) -> Self {
        Self {
            legs,
            at: 0,
            leg_time: 0.0,
            anchor: None,
        }
    }

    /// The leg it flies now; None once done.
    #[must_use]
    pub fn leg(&self) -> Option<Leg> {
        self.legs.get(self.at).copied()
    }

    /// Every leg flown.
    #[must_use]
    pub fn is_done(&self) -> bool {
        self.at >= self.legs.len()
    }

    fn next(&mut self) {
        self.at += 1;
        self.leg_time = 0.0;
        self.anchor = None;
    }

    /// The velocity (map frame) that flies the mission from `state`, after `dt` more on
    /// this leg; None once done.
    pub fn velocity(&mut self, state: &DroneState, dt: f64) -> Option<Vec3> {
        let leg = self.leg()?;
        let p = state.position;
        let anchor = *self.anchor.get_or_insert(p);
        self.leg_time += dt;
        let speed = state.velocity.length();
        let toward = |target: Vec3, limit: f64| {
            let d = target - p;
            let v = d * POSITION_GAIN;
            let n = v.length();
            if n > limit {
                v * (limit / n)
            } else {
                v
            }
        };
        let (velocity, done) = match leg {
            Leg::TakeOff(h) => {
                let target = Vec3::new(anchor.x, anchor.y, h);
                (
                    toward(target, 2.0),
                    (p.z - h).abs() < NEAR && speed < SETTLED,
                )
            }
            Leg::Hold(t) => (toward(anchor, 2.0), self.leg_time >= t),
            Leg::GoTo(x, y) => {
                let target = Vec3::new(x, y, anchor.z);
                let d = target - p;
                (
                    toward(target, 3.0),
                    d.x.hypot(d.y) < NEAR && speed < SETTLED,
                )
            }
            Leg::Land => {
                let over = toward(Vec3::new(anchor.x, anchor.y, p.z), 1.0);
                let down = -(p.z * POSITION_GAIN).clamp(LAND_SPEED, 1.5);
                (Vec3::new(over.x, over.y, down), state.landed)
            }
        };
        if done {
            self.next();
        }
        Some(velocity)
    }
}

/// A drone in the loop: the airframe, its autopilot, and a mission if it has one.
#[derive(Debug, Clone)]
pub struct Drone {
    rotor: Multirotor,
    autopilot: Autopilot,
    mission: Option<Mission>,
    /// m/s², forward: the last step's, for [`CarState::accel`].
    accel: f64,
}

impl Drone {
    /// A drone of `frame` standing at the origin, flying only what it is told.
    #[must_use]
    pub fn new(frame: Airframe) -> Self {
        Self {
            rotor: Multirotor::new(frame),
            autopilot: Autopilot::default(),
            mission: None,
            accel: 0.0,
        }
    }

    /// The same, flying `mission` first; its twists count once that is done.
    #[must_use]
    pub fn with_mission(mut self, mission: Mission) -> Self {
        self.mission = Some(mission);
        self
    }

    /// The same, in moving air.
    #[must_use]
    pub fn in_wind(mut self, wind: Wind) -> Self {
        self.rotor.wind = Some(wind);
        self
    }

    /// Its full state: height and tilt too.
    #[must_use]
    pub fn drone_state(&self) -> &DroneState {
        self.rotor.state()
    }

    /// Its pose in the map frame (height, roll, pitch, yaw).
    #[must_use]
    pub fn pose(&self) -> Pose {
        self.rotor.state().pose()
    }

    /// The mission, if it has one.
    #[must_use]
    pub fn mission(&self) -> Option<&Mission> {
        self.mission.as_ref()
    }

    /// m/s², map frame: what its rotors push now, per kg (an IMU on it feels this).
    #[must_use]
    pub fn specific_force(&self) -> Vec3 {
        let s = self.rotor.state();
        if s.landed {
            Vec3::new(0.0, 0.0, GRAVITY)
        } else {
            self.rotor.thrust_accel() - (s.velocity - s.wind) * self.rotor.frame().drag
        }
    }

    /// Fly toward `want` for `dt` s.
    pub fn fly(&mut self, want: Fly, dt: f64) {
        let before = self.state().speed;
        let cmd = self.autopilot.attitude(
            self.rotor.frame(),
            self.rotor.gravity,
            self.rotor.state(),
            want,
        );
        self.rotor.step(cmd, dt);
        self.accel = (self.state().speed - before) / dt;
    }

    fn want(&mut self, command: &Command, dt: f64) -> Fly {
        let state = *self.rotor.state();
        if let Some(mission) = self.mission.as_mut() {
            if let Some(v) = mission.velocity(&state, dt) {
                let (sy, cy) = state.yaw.sin_cos();
                return Fly {
                    velocity: Vec3::new(cy * v.x + sy * v.y, -sy * v.x + cy * v.y, v.z),
                    yaw_rate: 0.0,
                };
            }
        }
        match *command {
            Command::Fly(f) => f,
            Command::Twist { speed, yaw_rate } => Fly {
                velocity: Vec3::new(speed, 0.0, 0.0),
                yaw_rate,
            },
            // The actuators' demands mean nothing to rotors: hover where it is.
            Command::Drive(_) => Fly::default(),
        }
    }
}

impl CarModel for Drone {
    fn step(&mut self, command: &Command, dt: f64) -> CarState {
        let want = self.want(command, dt);
        self.fly(want, dt);
        self.state()
    }

    fn state(&self) -> CarState {
        let s = self.rotor.state();
        let (sy, cy) = s.yaw.sin_cos();
        CarState {
            x: s.position.x,
            y: s.position.y,
            yaw: s.yaw,
            speed: cy * s.velocity.x + sy * s.velocity.y,
            accel: self.accel,
            yaw_rate: s.yaw_rate,
            steering: 0.0,
        }
    }

    fn reset(&mut self, x: f64, y: f64, yaw: f64) {
        let frame = *self.rotor.frame();
        let wind = self.rotor.wind.take();
        self.rotor = Multirotor::new(frame);
        self.rotor.wind = wind;
        let s = &mut self.rotor.state;
        s.position = Vec3::new(x, y, 0.0);
        s.yaw = wrap(yaw);
        self.accel = 0.0;
    }

    fn hold(&mut self, at: &CarState) {
        // A wall stops it where it was, hovering.
        let s = &mut self.rotor.state;
        s.position.x = at.x;
        s.position.y = at.y;
        s.yaw = at.yaw;
        s.velocity = Vec3::new(0.0, 0.0, 0.0);
        s.yaw_rate = 0.0;
        self.accel = 0.0;
    }

    fn pin(&mut self, x: f64, y: f64, yaw: f64) {
        let s = &mut self.rotor.state;
        s.position.x = x;
        s.position.y = y;
        s.yaw = yaw;
        s.velocity.x = 0.0;
        s.velocity.y = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.001;

    /// The sample quad's: its URDF's inertia, about.
    fn rotors() -> Rotors {
        Rotors::new(Vec3::new(0.024, 0.024, 0.044), 0.17)
    }

    #[test]
    fn four_rotors_give_what_they_are_asked() {
        let r = rotors();
        let (thrust, turn) = (14.0, Vec3::new(0.2, -0.3, 0.02));
        let (t, w) = r.together(r.share(thrust, turn));
        assert!((t - thrust).abs() < 1e-9 && (w - turn).length() < 1e-9);
        // More push at the back tips the nose down: a pitch forward.
        assert!(r.together([1.0, 1.0, 2.0, 2.0]).1.y > 0.0);
        // More on the left tips it right.
        assert!(r.together([2.0, 1.0, 2.0, 1.0]).1.x > 0.0);
    }

    #[test]
    fn with_inertia_it_tips_late_and_settles_where_it_was_asked() {
        let frame = Airframe::quad(1.5).with_rotors(rotors());
        let mut m = Multirotor::new(frame);
        let hover = Attitude {
            thrust: 1.5 * GRAVITY * 1.05,
            ..Attitude::default()
        };
        for _ in 0..1000 {
            m.step(hover, DT);
        }
        let tip = Attitude {
            pitch: 0.2,
            ..hover
        };
        m.step(tip, DT);
        // A lag would have tipped 1/100 of the way at once; a body has to start turning.
        assert!(m.state().pitch.abs() < 1e-4, "{}", m.state().pitch);
        let mut most = 0.0f64;
        for _ in 0..1500 {
            m.step(tip, DT);
            most = most.max(m.state().pitch);
        }
        assert!((m.state().pitch - 0.2).abs() < 0.005, "{}", m.state().pitch);
        assert!(most < 0.24, "it swings past: {most}");
        assert!(m.state().roll.abs() < 1e-6);
    }

    #[test]
    fn a_heavier_body_to_turn_takes_longer() {
        // The same motors against ten times the inertia: they can't push that hard.
        let after = |times: f64| {
            let r = rotors();
            let r = Rotors {
                inertia: r.inertia * times,
                ..r
            };
            let mut m = Multirotor::new(Airframe::quad(1.5).with_rotors(r));
            let up = Attitude {
                thrust: 1.6 * GRAVITY,
                ..Attitude::default()
            };
            for _ in 0..500 {
                m.step(up, DT);
            }
            for _ in 0..150 {
                m.step(Attitude { roll: 0.5, ..up }, DT);
            }
            m.state().roll
        };
        assert!(
            after(10.0) < 0.8 * after(1.0),
            "{} {}",
            after(10.0),
            after(1.0)
        );
    }

    #[test]
    fn it_flies_as_told_with_inertia_too() {
        let mut drone = Drone::new(Airframe::quad(1.5).with_rotors(rotors()));
        fly_for(&mut drone, up(1.0), 3.0);
        let want = Fly {
            velocity: Vec3::new(2.0, -1.0, 0.0),
            yaw_rate: 0.5,
        };
        fly_for(&mut drone, want, 4.0);
        let s = drone.drone_state();
        let (sy, cy) = s.yaw.sin_cos();
        let ahead = cy * s.velocity.x + sy * s.velocity.y;
        assert!((ahead - 2.0).abs() < 0.3, "{ahead}");
        assert!((s.yaw_rate - 0.5).abs() < 0.02, "{}", s.yaw_rate);
        assert!(s.velocity.z.abs() < 0.05, "{}", s.velocity.z);
    }

    #[test]
    fn wind_carries_it_and_the_ground_holds_it() {
        let wind = Wind::new(Vec3::new(5.0, 0.0, 0.0), 0.0, 1);
        let mut drone = Drone::new(Airframe::quad(1.5)).in_wind(wind);
        fly_for(&mut drone, Fly::default(), 2.0);
        assert_eq!(drone.drone_state().position, Vec3::ZERO, "on its legs");
        fly_for(&mut drone, up(1.0), 2.0);
        fly_for(&mut drone, Fly::default(), 5.0);
        // Told to stand still, it drifts: 0.3 x 5 m/s² of push against a gain of 2.5.
        let v = drone.drone_state().velocity.x;
        assert!((v - 0.6).abs() < 0.05, "{v}");
    }

    #[test]
    fn gusts_are_the_same_for_the_same_seed() {
        let fly = |seed| {
            let wind = Wind::new(Vec3::ZERO, 2.0, seed);
            let mut d = Drone::new(Airframe::quad(1.5)).in_wind(wind);
            fly_for(&mut d, up(1.0), 3.0);
            d.drone_state().position
        };
        assert_eq!(fly(3), fly(3));
        assert_ne!(fly(3), fly(4));
    }

    fn fly_for(drone: &mut Drone, want: Fly, seconds: f64) {
        for _ in 0..(seconds / DT).round() as usize {
            drone.fly(want, DT);
        }
    }

    fn up(speed: f64) -> Fly {
        Fly {
            velocity: Vec3::new(0.0, 0.0, speed),
            yaw_rate: 0.0,
        }
    }

    #[test]
    fn it_sits_on_the_ground_until_its_thrust_lifts_it() {
        let mut drone = Drone::new(Airframe::quad(1.5));
        fly_for(&mut drone, Fly::default(), 1.0);
        let s = drone.drone_state();
        assert!(s.landed);
        assert_eq!(s.position.z, 0.0);
        // Hovering asks for exactly its weight: no more, so it stays put.
        assert!((s.thrust - 1.5 * GRAVITY).abs() < 1e-6, "{}", s.thrust);
    }

    #[test]
    fn it_climbs_then_hovers_on_its_weight() {
        let mut drone = Drone::new(Airframe::quad(1.5));
        fly_for(&mut drone, up(1.0), 3.0);
        let z = drone.drone_state().position.z;
        assert!((2.4..3.0).contains(&z), "climbed to {z}");
        fly_for(&mut drone, Fly::default(), 3.0);
        let s = *drone.drone_state();
        assert!(s.velocity.length() < 0.01, "{:?}", s.velocity);
        assert!((s.thrust - 1.5 * GRAVITY).abs() < 0.05, "{}", s.thrust);
        // Its rotors hold it up: the specific force is g, up.
        assert!((drone.specific_force().z - GRAVITY).abs() < 0.05);
    }

    #[test]
    fn it_tips_forward_to_fly_forward_within_its_tilt() {
        let mut drone = Drone::new(Airframe::quad(1.5));
        fly_for(&mut drone, up(1.0), 2.0);
        let ahead = Fly {
            velocity: Vec3::new(4.0, 0.0, 0.0),
            yaw_rate: 0.0,
        };
        fly_for(&mut drone, ahead, 0.3);
        let s = *drone.drone_state();
        assert!(s.pitch > 0.2, "nose down to go forward: {}", s.pitch);
        assert!(s.pitch <= 0.6 + 1e-9);
        fly_for(&mut drone, ahead, 5.0);
        let s = *drone.drone_state();
        assert!((s.velocity.x - 4.0).abs() < 0.05, "{:?}", s.velocity);
        assert!(s.velocity.y.abs() < 0.01 && s.velocity.z.abs() < 0.05);
    }

    #[test]
    fn left_is_left_whatever_its_heading() {
        let mut drone = Drone::new(Airframe::quad(1.5));
        drone.reset(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        fly_for(&mut drone, up(1.0), 2.0);
        let left = Fly {
            velocity: Vec3::new(0.0, 2.0, 0.0),
            yaw_rate: 0.0,
        };
        fly_for(&mut drone, left, 4.0);
        // Facing +y, its left is -x.
        let v = drone.drone_state().velocity;
        assert!((v.x + 2.0).abs() < 0.05 && v.y.abs() < 0.05, "{v:?}");
        assert!(
            drone.drone_state().roll < 0.01,
            "roll stays small once there"
        );
    }

    #[test]
    fn the_mission_takes_off_holds_flies_to_a_point_and_lands() {
        let mission: Mission = "takeoff 3; hold 2; goto 10 5; land".parse().unwrap();
        let mut drone = Drone::new(Airframe::quad(1.5)).with_mission(mission);
        let still = Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        let mut highest = 0.0_f64;
        let mut legs = Vec::new();
        let mut held_heights = Vec::new();
        for _ in 0..(60.0 / DT) as usize {
            let leg = drone.mission().and_then(Mission::leg);
            if legs.last() != Some(&leg) {
                legs.push(leg);
            }
            drone.step(&still, DT);
            let s = drone.drone_state();
            highest = highest.max(s.position.z);
            if leg == Some(Leg::Hold(2.0)) {
                held_heights.push(s.position.z);
            }
            if drone.mission().is_some_and(Mission::is_done) {
                break;
            }
        }
        assert_eq!(
            legs,
            [
                Some(Leg::TakeOff(3.0)),
                Some(Leg::Hold(2.0)),
                Some(Leg::GoTo(10.0, 5.0)),
                Some(Leg::Land)
            ]
        );
        let s = drone.drone_state();
        assert!(drone.mission().is_some_and(Mission::is_done), "{s:?}");
        assert!(s.landed);
        assert!((s.position.x - 10.0).abs() < 0.2 && (s.position.y - 5.0).abs() < 0.2);
        assert!(highest < 3.3, "overshot to {highest}");
        let (lo, hi) = held_heights
            .iter()
            .fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(*z), hi.max(*z)));
        assert!(lo > 2.8 && hi < 3.2, "held between {lo} and {hi}");
    }

    #[test]
    fn a_wall_stops_it_hovering_where_it_was() {
        let mut drone = Drone::new(Airframe::quad(1.5));
        fly_for(&mut drone, up(1.0), 2.0);
        let before = drone.state();
        let z = drone.drone_state().position.z;
        drone.hold(&before);
        assert_eq!(drone.drone_state().velocity, Vec3::default());
        assert_eq!(drone.drone_state().position.z, z);
    }

    #[test]
    fn missions_read_and_refuse() {
        let m: Mission = "takeoff 2;goto -3 4 ; land;".parse().unwrap();
        assert_eq!(m.legs, [Leg::TakeOff(2.0), Leg::GoTo(-3.0, 4.0), Leg::Land]);
        for bad in [
            "",
            "fly 3",
            "takeoff -1",
            "takeoff 500",
            "hold x",
            "goto 1",
            "land 2",
        ] {
            assert!(bad.parse::<Mission>().is_err(), "{bad}");
        }
    }

    #[test]
    fn a_twist_flies_it_forward_and_turns_it() {
        let mut drone = Drone::new(Airframe::quad(1.5));
        fly_for(&mut drone, up(1.0), 2.0);
        let turn = Command::Twist {
            speed: 2.0,
            yaw_rate: 0.5,
        };
        for _ in 0..3000 {
            drone.step(&turn, DT);
        }
        let s = drone.state();
        assert!((s.yaw - 1.5).abs() < 0.01, "{}", s.yaw);
        assert!(s.speed > 1.5, "{}", s.speed);
    }
}

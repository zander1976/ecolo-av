//! The simulator's loop, with no ROS: step the car, and say which sensor speaks when.
//!
//! Time is whole nanoseconds from the start, stepped by a fixed `step` (1 ms, as Gazebo's
//! worlds). A stream with period p speaks at every multiple of p, so the rates are exact on
//! the simulated clock, whatever the computer's speed. What it says is an [`Output`]: the
//! node turns each into a message, stamped with [`Simulator::time_ns`].
//!
//! Cameras are not here: they plug in through [`SensorPlugin`] (see its notes).

use std::collections::VecDeque;
use std::path::PathBuf;

use crate::car::{CarModel, CarState, Command};
use crate::contact::{
    knock, Ahead, Contact, ContactKind, Memory, ModelKind, Outline, Slider, FEEL_HEIGHT, WORLD,
};
use crate::drone::Drone;
use crate::geo::Geodetic;
use crate::ground::Ground;
use crate::jacks::{FreeWheels, SpeedWheels, Stance};
use crate::lidar::{LidarSpec, Scan};
use crate::math::{Pose, Rot3, Vec3};
use crate::noise::{component_seed, Noise};
use crate::scene::{Mesh, Ray, Scene};
use crate::sensors::gps::{FixStatus, GpsFix, GpsNoise};
use crate::sensors::imu::ImuNoise;
use crate::sensors::wheels::WheelEncoder;
use crate::sensors::{Components, NoiseProfile};
use crate::springs::{Ride, Suspension};
use crate::vehicle::Vehicle;
use crate::world::World;

/// The car's size, for the wheels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geometry {
    /// m: rear axle to front axle.
    pub wheelbase: f64,
    /// m: left wheel to right wheel.
    pub track: f64,
    /// m.
    pub wheel_radius: f64,
}

/// The car's outline, for hitting things (vehicle.yaml's `body:`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    /// m, bumper to bumper.
    pub length: f64,
    /// m, side to side.
    pub width: f64,
    /// m from the rear bumper to the rear axle (base_link).
    pub rear_overhang: f64,
    /// m, ground to roof.
    pub height: f64,
}

impl Body {
    /// Heights (m) the outline is felt at: over a 0.30 m kerb, which the wheels climb in
    /// Gazebo or not; a wall, a post, a box or a parked car meets one of them.
    const FEELERS: [f64; 3] = [0.35, 0.8, 1.3];

    /// The outline's four corners in base_link, anticlockwise from the rear right.
    fn corners(&self) -> [Vec3; 4] {
        let (back, front) = (-self.rear_overhang, self.length - self.rear_overhang);
        let half = self.width / 2.0;
        [
            Vec3::new(back, -half, 0.0),
            Vec3::new(front, -half, 0.0),
            Vec3::new(front, half, 0.0),
            Vec3::new(back, half, 0.0),
        ]
    }

    /// Whether anything in the scene crosses the outline, with the car at `base`.
    #[must_use]
    pub fn touches(&self, scene: &crate::scene::Scene, base: &Pose) -> bool {
        self.touching(scene, base, |_| false).is_some()
    }

    /// What in the scene crosses the outline first, with the car at `base`, passing
    /// through the placed objects `skip` names (pushed things: `contact.rs`).
    ///
    /// Rays along each side and across both diagonals, at each feeler height: something
    /// that reaches into the car crosses one of them first. The diagonals catch a thing
    /// exactly as wide as the car and in line with it, whose faces lie along the sides.
    /// Cheap (18 short rays a step), and enough to stop at a wall.
    #[must_use]
    pub fn touching<'s>(
        &self,
        scene: &'s crate::scene::Scene,
        base: &Pose,
        skip: impl Fn(&str) -> bool,
    ) -> Option<Touched<'s>> {
        let c = self.corners();
        const LINES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 3), (3, 0), (0, 2), (1, 3)];
        // A body lower than every feeler (a small robot, RavenBody step 7) is felt at half
        // its height; our car's feelers stay as they were.
        let low = [self.height / 2.0];
        let feelers: &[f64] = if self.height > Self::FEELERS[0] {
            &Self::FEELERS
        } else {
            &low
        };
        feelers.iter().filter(|&&z| z < self.height).find_map(|&z| {
            LINES.iter().find_map(|&(i, j)| {
                let a = base.apply(Vec3::new(c[i].x, c[i].y, z));
                let b = base.apply(Vec3::new(c[j].x, c[j].y, z));
                let line = b - a;
                let length = line.length();
                let ray = crate::scene::Ray {
                    origin: a,
                    direction: line * (1.0 / length),
                };
                scene
                    .cast_named_but(&ray, length, &skip)
                    .map(|(d, name)| Touched {
                        name,
                        at: ray.origin + ray.direction * d,
                    })
            })
        })
    }

    /// The outline on the ground with `base_link` at (x, y, yaw), for pushing things.
    #[must_use]
    pub fn outline(&self, x: f64, y: f64, yaw: f64) -> Outline {
        Outline {
            x,
            y,
            yaw,
            back: -self.rear_overhang,
            front: self.length - self.rear_overhang,
            half_width: self.width / 2.0,
        }
    }
}

/// What the outline met ([`Body::touching`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Touched<'s> {
    /// The placed model's name; `None`: the fixed world.
    pub name: Option<&'s str>,
    /// m, in the map: where.
    pub at: Vec3,
}

/// Where each sensor sits on the car, from `base_link` (vehicle.yaml's `sensors:`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mounts {
    /// The IMU (`imu_link`).
    pub imu: Pose,
    /// The GPS antenna.
    pub gps: Pose,
    /// The roof lidar.
    pub lidar: Pose,
    /// The radar.
    pub radar: Pose,
}

/// How often each stream speaks, Hz. The defaults are Gazebo's (its URDF, until 16 Nov).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rates {
    /// `/clock`: one per physics step, 1 kHz, as Gazebo (its clock is not
    /// throttled), so a sensor's stamp is never ahead of the nodes' clocks by more than a step.
    pub clock: f64,
    /// The AckermannSteering system's odometry (`odom_publish_frequency`).
    pub odom: f64,
    /// The OdometryPublisher's truth.
    pub truth: f64,
    /// The IMU.
    pub imu: f64,
    /// The GPS fix.
    pub navsat: f64,
    /// The wheels' joint states. Gazebo sends them every physics step; the car's wheel
    /// nodes, 100 Hz.
    pub joints: f64,
}

impl Default for Rates {
    fn default() -> Self {
        Self {
            clock: 1000.0,
            odom: 50.0,
            truth: 50.0,
            imu: 50.0,
            navsat: 5.0,
            joints: 100.0,
        }
    }
}

/// The IMU's, GPS's and wheels' noise (Gazebo's URDF's until 16 Nov, standard deviations). The
/// wheels' is ours (Gazebo's odometry has none), off by default (Ben, 14 Nov). These are
/// `sensor_noise:=plain`'s numbers, per reading at the IMU's 50 Hz; under `measured` the
/// IMU's and the GPS's come from their components ([`Settings::components`]) instead.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorNoise {
    /// rad/s.
    pub gyro: f64,
    /// m/s².
    pub accel: f64,
    /// Degrees, added to latitude and longitude each (4.5e-6: about 0.5 m).
    pub gps_horizontal_deg: f64,
    /// m.
    pub gps_vertical: f64,
    /// m/s, on each wheel speed reading while the wheels turn (0: none). The odometry
    /// then integrates the readings and drifts, as on the car.
    pub wheel_speed: f64,
    /// A fraction: the wheels read this much more than the ground moved (slip, worn
    /// tyres, a wrong radius; 0: none, 0.02: 2 % too far).
    pub wheel_slip: f64,
}

impl SensorNoise {
    /// Whether the wheels' odometry is read from noisy wheels rather than the truth.
    #[must_use]
    pub fn wheels_noisy(&self) -> bool {
        self.wheel_speed > 0.0 || self.wheel_slip != 0.0
    }
}

impl Default for SensorNoise {
    fn default() -> Self {
        Self {
            gyro: 0.02,
            accel: 0.2,
            gps_horizontal_deg: 4.5e-6,
            gps_vertical: 1.0,
            wheel_speed: 0.0,
            wheel_slip: 0.0,
        }
    }
}

/// Everything the loop needs besides the world and the car.
#[derive(Debug, Clone, PartialEq)]
pub struct Settings {
    /// ns per step.
    pub step_ns: u64,
    /// The car's size, for the wheels.
    pub geometry: Geometry,
    /// Where each sensor sits on the car.
    pub mounts: Mounts,
    /// How often each stream speaks.
    pub rates: Rates,
    /// How noisy each sensor is (`plain`; the wheels under `measured` too, until step
    /// 3).
    pub noise: SensorNoise,
    /// `sensor_noise:=`: today's white noise (`Plain`, the default, and always the stands
    /// model's), or each component's own model (`Measured`).
    pub profile: NoiseProfile,
    /// The sensor components, read under [`NoiseProfile::Measured`] only.
    pub components: Components,
    /// The roof lidar, if the car has one in this run.
    pub lidar: Option<LidarSpec>,
    /// The radar stand-in, if it runs.
    pub radar: Option<LidarSpec>,
    /// The noise's seed: the same seed, the same sensor streams.
    pub seed: u64,
    /// Workers for the lidar's rays.
    pub threads: usize,
    /// The world file, for plug-ins that draw it themselves (cameras).
    pub world_file: Option<PathBuf>,
    /// The car's outline: it stops at what it hits, as Gazebo's does. None: it drives
    /// through everything.
    pub body: Option<Body>,
    /// m: the highest step a wheel rolls up (`ground::Ground`): the car rides the world's
    /// ground, tilts on slopes, and stops at a higher kerb. None: flat ground at z = 0.
    pub ground_step: Option<f64>,
}

/// One IMU reading, in `imu_link`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuReading {
    /// The sensor's orientation in the world, (x, y, z, w).
    pub orientation: [f64; 4],
    /// rad/s.
    pub angular_velocity: Vec3,
    /// m/s²: what an accelerometer reads, gravity included (+g up at rest, `World::gravity`).
    pub linear_acceleration: Vec3,
}

/// The wheels' joints, in the URDF's names (aav.urdf.xacro).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Joints {
    /// rad and rad/s: rear_left, rear_right, front_left, front_right wheel joints.
    pub wheel_angle: [f64; 4],
    /// rad/s: the same wheels, in the same order.
    pub wheel_rate: [f64; 4],
    /// rad: front_left, front_right steering joints (Ackermann).
    pub steering: [f64; 2],
}

impl Joints {
    /// The wheel joints' names, in `wheel_angle`'s order.
    pub const WHEELS: [&'static str; 4] = [
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
        "front_left_wheel_joint",
        "front_right_wheel_joint",
    ];
    /// The steering joints' names, in `steering`'s order.
    pub const STEERING: [&'static str; 2] =
        ["front_left_steering_joint", "front_right_steering_joint"];
}

/// The car's motion as an odometry message carries it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Odometry {
    /// The pose in the message's frame.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, + left.
    pub yaw: f64,
    /// m/s and rad/s, in base_link.
    pub speed: f64,
    /// rad/s, + left.
    pub yaw_rate: f64,
    /// m and rad: the height and tilt on the ground (0 for the wheels' odometry).
    pub z: f64,
    /// rad.
    pub roll: f64,
    /// rad.
    pub pitch: f64,
}

/// Something to publish now.
#[derive(Debug, Clone, PartialEq)]
pub enum Output {
    /// The clock has moved on a step (`/clock`).
    Clock,
    /// The wheels' odometry, from where the car started (`/vehicle/sim/odom`, odom frame).
    Odom(Odometry),
    /// Where the car really is, in the map (`/vehicle/sim/truth`).
    Truth(Odometry),
    /// Where the sprung body is, in the map, beside each truth: `base_link` moved by the
    /// springs (`/vehicle/sim/sprung`, the cameras' pose). Only with a [`Suspension`].
    Body(Odometry),
    /// An IMU reading.
    Imu(ImuReading),
    /// A GPS fix (`sensor_noise:=plain`: today's, always a fix, no covariance).
    NavSat(Geodetic),
    /// A measured GPS fix (`sensor_noise:=measured`): fix or no fix, with its sigma.
    GpsFix(GpsFix),
    /// The wheels' joint states.
    Joints(Joints),
    /// A lidar scan.
    Lidar(Scan),
    /// A radar scan.
    Radar(Scan),
    /// The vehicle has just touched something (`/vehicle/sim/contacts`): a wall or a
    /// person, and stopped; or a light thing, and pushed it (`contact.rs`).
    Contact(Contact),
    /// A placed model the loop itself moved (a pushed cone sliding, a person stopped where
    /// they were touched): where it is now, at the truth's rate while it moves.
    Moved {
        /// The model's name.
        name: String,
        /// Where it stands, in the map.
        pose: Pose,
    },
}

/// What a plug-in sees when it's its turn.
#[derive(Debug)]
pub struct Frame<'a> {
    /// ns on the simulator's clock.
    pub time_ns: u64,
    /// The world, as it is now.
    pub world: &'a World,
    /// The world file, for a plug-in that loads its own copy (with colours).
    pub world_file: Option<&'a std::path::Path>,
    /// Where the car is and what it's doing.
    pub car: CarState,
    /// `base_link` in the world (= map) frame; a sensor's pose is this then its mount.
    pub base_link: Pose,
}

/// A sensor the simulator doesn't make itself: the cameras (0.3: another crate).
///
/// The simulator calls `sample` at every multiple of `period_ns` on its clock, after the
/// car has moved, with the world and the car's pose. The plug-in makes its picture and
/// publishes it itself (it owns its publishers), so sim-core needs no ROS and no Bevy.
/// It runs inside the loop: a slow one slows the clock, so keep it quick or hand the work
/// to a thread of its own and drop frames, as a real camera would.
pub trait SensorPlugin: Send {
    /// The plug-in's name, for logs.
    fn name(&self) -> &str;
    /// ns between two samples.
    fn period_ns(&self) -> u64;
    /// Make one sample of the world as it is in `frame`.
    fn sample(&mut self, frame: &Frame<'_>);
}

fn period_ns(hz: f64, step_ns: u64) -> u64 {
    if hz <= 0.0 {
        return 0;
    }
    // A whole number of steps, at least one.
    let steps = ((1e9 / hz) / step_ns as f64).round().max(1.0) as u64;
    steps * step_ns
}

/// The loop's state.
// Debug by hand: the vehicle and the plug-ins are trait objects, shown by name.
pub struct Simulator {
    settings: Settings,
    world: World,
    vehicle: Vehicle,
    plugins: Vec<Box<dyn SensorPlugin>>,
    time_ns: u64,
    start: CarState,
    odom: Odometry,
    joints: Joints,
    imu_noise: Noise,
    /// The IMU component's noise under `sensor_noise:=measured`, with its own stream.
    imu_measured: Option<ImuNoise>,
    gps_noise: Noise,
    /// The GPS component's noise under `sensor_noise:=measured`, with its own stream.
    gps_measured: Option<GpsNoise>,
    lidar_noise: Noise,
    radar_noise: Noise,
    wheel_noise: Noise,
    /// The wheels' encoder under `sensor_noise:=measured` with a wheels component.
    wheels_measured: Option<WheelEncoder>,
    /// m, m, rad: how far the wheels' odometry has drifted from the truth's (noisy
    /// wheels only), in the odometry's frame.
    drift: [f64; 3],
    /// What the vehicle touched lately, by name: a new contact is one after a second clear
    /// of it, not each step it keeps pushing.
    contacts: Memory,
    /// Each placed model's kind (`contact.rs`), by name: fixed unless said.
    kinds: std::collections::BTreeMap<String, ModelKind>,
    /// The pushed things placed (cones), in the order placed.
    sliders: Vec<Pushed>,
    /// The people touched: they stand where they were, whatever they are told after.
    struck: std::collections::BTreeSet<String>,
    /// Models the loop moved since the last [`Output::Moved`]s.
    moved: std::collections::BTreeSet<String>,
    /// Where each placed model (not a pushed thing) stands now.
    placed_at: std::collections::BTreeMap<String, Pose>,
    /// Each wheel's ground height (m): rear right, rear left, front right, front left.
    wheel_heights: [f64; 4],
    /// Placed models that move on their own (`set_motion`): a person walking.
    movers: Vec<Mover>,
    /// The car's motion at the last IMU reading: the next one averages over the time
    /// between, as a real IMU's filter does (None: the first, or the car was placed).
    imu_last: Option<ImuMemory>,
    /// `sensor_noise:=measured`: the readings of the last [`IMU_FILTER_NS`], oldest first,
    /// for the acceleration.
    imu_recent: VecDeque<ImuMemory>,
    /// On the ground, or on stands: the wheels spin and the body stays put (`jacks`).
    stance: Stance,
    /// Which wheels the odometry reads: on stands only the driven rear ones turn.
    speed_wheels: SpeedWheels,
    /// The body on springs (`body_springs:=true`): the sensors ride it. None: the body is
    /// `base_link`, flat, as before.
    springs: Option<Box<dyn Suspension>>,
    /// `base_link`'s height and up speed at the last step, for the ground's push on the
    /// springs (None after a jump).
    ground_z: Option<(f64, f64)>,
}

/// m: a pushed thing's foot as a disc: half its widest side on the ground.
fn footprint(mesh: &Mesh) -> f64 {
    let (mut low, mut high) = (
        Vec3::new(f64::MAX, f64::MAX, 0.0),
        Vec3::new(f64::MIN, f64::MIN, 0.0),
    );
    for t in &mesh.triangles {
        for p in [t.a, t.b, t.c] {
            low = low.min(p);
            high = high.max(p);
        }
    }
    if mesh.triangles.is_empty() {
        return 0.0;
    }
    ((high.x - low.x).max(high.y - low.y) / 2.0).max(0.0)
}

/// What the IMU remembers from its last reading.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ImuMemory {
    time_ns: u64,
    /// m/s, forward.
    speed: f64,
    /// rad/s.
    yaw_rate: f64,
    /// `base_link`'s rotation in the world.
    rotation: Rot3,
    /// m, in the world: where the springs have moved the IMU off where a flat body holds
    /// it, and that point's speed (m/s) from the reading before. Zero without springs.
    sway: Vec3,
    sway_rate: Vec3,
}

impl std::fmt::Debug for Simulator {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let plugins: Vec<&str> = self.plugins.iter().map(|p| p.name()).collect();
        f.debug_struct("Simulator")
            .field("settings", &self.settings)
            .field("time_ns", &self.time_ns)
            .field("plugins", &plugins)
            .field("movers", &self.movers.len())
            .finish_non_exhaustive()
    }
}

/// A placed model moving at a steady velocity in the world: a person crossing, a car
/// going by (TODO 170). The lidar, the radar and the car's body meet it where it is now.
#[derive(Debug, Clone)]
struct Mover {
    name: String,
    mesh: Mesh,
    /// m and rad, in the world: where it is now.
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    /// m/s and rad/s, in the world.
    velocity: Velocity,
}

/// A light placed model the vehicle pushes (a cone): its shape, and its disc on the ground.
#[derive(Debug, Clone)]
struct Pushed {
    name: String,
    mesh: Mesh,
    /// m and rad: its height and heading, which a push leaves alone.
    z: f64,
    yaw: f64,
    /// m over `z` where it feels the walls it slides into ([`feel_height`]).
    feel: f64,
    slider: Slider,
}

impl Pushed {
    fn pose(&self) -> Pose {
        Pose::new(
            Vec3::new(self.slider.x, self.slider.y, self.z),
            Rot3::from_yaw(self.yaw),
        )
    }

    /// What it meets this step if it slides `dt` on: three rays along its way at its feel
    /// height, from its middle and from both sides of its foot, through the pushed things
    /// (they meet each other by [`knock`]). The nearest gap, and that surface's normal.
    fn ahead(&self, scene: &Scene, dt: f64, pushed: impl Fn(&str) -> bool) -> Option<Ahead> {
        let s = &self.slider;
        let v = s.speed();
        if v == 0.0 {
            return None;
        }
        let way = Vec3::new(s.vx / v, s.vy / v, 0.0);
        let side = Vec3::new(-way.y, way.x, 0.0) * s.radius;
        let middle = Vec3::new(s.x, s.y, self.z + self.feel);
        let limit = v * dt + s.radius;
        // From the middle, the foot's edge is a radius ahead; from its sides, level with it.
        [
            (middle, s.radius),
            (middle + side, 0.0),
            (middle - side, 0.0),
        ]
        .into_iter()
        .filter_map(|(origin, edge)| {
            let ray = Ray {
                origin,
                direction: way,
            };
            scene.cast_hit_but(&ray, limit, &pushed).map(|h| Ahead {
                gap: h.distance - edge,
                normal: h.normal,
            })
        })
        .min_by(|a, b| a.gap.total_cmp(&b.gap))
    }
}

/// m over a pushed thing's origin where it feels walls: [`FEEL_HEIGHT`] over its lowest
/// point, or halfway up it if it is lower than that.
fn feel_height(mesh: &Mesh) -> f64 {
    let (low, high) = mesh
        .triangles
        .iter()
        .flat_map(|t| [t.a.z, t.b.z, t.c.z])
        .fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)));
    if low > high {
        return FEEL_HEIGHT; // no shape
    }
    low + FEEL_HEIGHT.min((high - low) / 2.0)
}

/// A placed model's steady motion, in the world frame (Gazebo's SetEntityState twist).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Velocity {
    /// m/s, east and north.
    pub x: f64,
    /// m/s, north.
    pub y: f64,
    /// rad/s, turning left.
    pub yaw_rate: f64,
}

impl Velocity {
    /// Whether it moves at all.
    #[must_use]
    pub fn is_still(&self) -> bool {
        self.x == 0.0 && self.y == 0.0 && self.yaw_rate == 0.0
    }
}

impl Simulator {
    /// A simulator with the car at (x, y, yaw) in the world.
    #[must_use]
    pub fn new(
        settings: Settings,
        world: World,
        car: Box<dyn CarModel>,
        start: (f64, f64, f64),
    ) -> Self {
        Self::with_vehicle(settings, world, Vehicle::Car(car), start)
    }

    /// A simulator moving any kind of [`Vehicle`], at (x, y, yaw) in the world.
    #[must_use]
    pub fn with_vehicle(
        mut settings: Settings,
        world: World,
        mut vehicle: Vehicle,
        start: (f64, f64, f64),
    ) -> Self {
        vehicle.model_mut().reset(start.0, start.1, start.2);
        let mut seed = Noise::new(settings.seed);
        let state = vehicle.model().state();
        // Measured: the IMU's own stream, from its slot and seed; the forks below stay in
        // today's order, so the other sensors' noise is as it was.
        let imu_measured = (settings.profile == NoiseProfile::Measured).then(|| {
            let imu = settings.components.imu;
            ImuNoise::new(
                imu.model,
                Noise::portable(component_seed(settings.seed, "imu", imu.seed)),
            )
        });
        let gps_measured = (settings.profile == NoiseProfile::Measured).then(|| {
            let gps = &settings.components.gps;
            GpsNoise::new(
                gps.model.clone(),
                Noise::portable(component_seed(settings.seed, "gps", gps.seed)),
            )
        });
        let imu_noise = seed.fork();
        let gps_noise = seed.fork();
        let mut lidar_noise = seed.fork();
        let mut radar_noise = seed.fork();
        // Forked last: the other sensors' noise stays as it was.
        let wheel_noise = seed.fork();
        let mut wheels_measured = None;
        if settings.profile == NoiseProfile::Measured {
            // RavenBody step 4: the lidar's, the radar's and the wheels' components, each
            // on its own stream; a sensor without one stays today's.
            let run = settings.seed;
            let c = settings.components.clone();
            if let Some(lidar) = c.lidar {
                settings.lidar = settings.lidar.map(|spec| lidar.spec(spec));
                // Where it really sits: the stack still believes vehicle.yaml's mount.
                settings.mounts.lidar = settings.mounts.lidar.then(&lidar.mount_error);
                lidar_noise = Noise::portable(component_seed(run, "lidar", lidar.seed));
            }
            if let Some(radar) = c.radar {
                settings.radar = settings.radar.map(|spec| radar.spec(spec));
                settings.mounts.radar = settings.mounts.radar.then(&radar.mount_error);
                radar_noise = Noise::portable(component_seed(run, "radar", radar.seed));
            }
            wheels_measured = c.wheels.map(|w| {
                WheelEncoder::new(
                    w.model,
                    Noise::portable(component_seed(run, "wheels", w.seed)),
                )
            });
        }
        Self {
            imu_noise,
            imu_measured,
            gps_noise,
            gps_measured,
            lidar_noise,
            radar_noise,
            wheel_noise,
            wheels_measured,
            drift: [0.0; 3],
            movers: Vec::new(),
            imu_last: None,
            imu_recent: VecDeque::new(),
            settings,
            world,
            vehicle,
            plugins: Vec::new(),
            time_ns: 0,
            start: state,
            odom: Odometry {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
                speed: 0.0,
                yaw_rate: 0.0,
                z: 0.0,
                roll: 0.0,
                pitch: 0.0,
            },
            joints: Joints::default(),
            contacts: Memory::default(),
            kinds: std::collections::BTreeMap::new(),
            sliders: Vec::new(),
            struck: std::collections::BTreeSet::new(),
            moved: std::collections::BTreeSet::new(),
            placed_at: std::collections::BTreeMap::new(),
            wheel_heights: [0.0; 4],
            stance: Stance::OnGround,
            speed_wheels: SpeedWheels::default(),
            springs: None,
            ground_z: None,
        }
    }

    /// Put the body on springs from now on (`body_springs:=true`): the lidar, radar, IMU
    /// and GPS ride it, and [`Output::Body`] says where it is for the cameras.
    pub fn set_springs(&mut self, springs: Box<dyn Suspension>) {
        self.springs = Some(springs);
    }

    /// The body on springs, if any.
    #[must_use]
    pub fn springs(&self) -> Option<&dyn Suspension> {
        self.springs.as_deref()
    }

    /// Where a sensor's mount is bolted, in the world: `base` itself without springs (no
    /// sum at all, so the streams stay bit for bit), else the sprung body and the mast.
    fn carrier(&self, base: &Pose, link: &str, mount: &Pose) -> Pose {
        match &self.springs {
            None => *base,
            Some(springs) => base.then(&springs.carrier(link, mount)),
        }
    }

    /// The springs' step: pushed by the body's motion and the ground's rise.
    fn sway(&mut self, dt: f64) {
        if self.springs.is_none() {
            return;
        }
        let s = self.body();
        let z = self.base_link().position.z;
        let (rise, vertical) = match self.ground_z {
            Some((z0, rise0)) => {
                let rise = (z - z0) / dt;
                (rise, (rise - rise0) / dt)
            }
            None => (0.0, 0.0),
        };
        self.ground_z = Some((z, rise));
        let ride = Ride {
            accel: s.accel,
            lateral: s.speed * s.yaw_rate,
            vertical,
        };
        if let Some(springs) = self.springs.as_mut() {
            springs.step(ride, dt);
        }
    }

    /// Whether the car is on the ground or on stands.
    #[must_use]
    pub fn stance(&self) -> Stance {
        self.stance
    }

    /// Put the car on stands, or back on the ground, where it is. Either way it starts
    /// standing still: the body, and the wheels too, so it can't leap off the stands.
    /// Whether it may is the caller's question first (`jacks::switch`).
    pub fn set_stance(&mut self, stance: Stance) {
        if stance == self.stance {
            return;
        }
        self.stance = stance;
        let here = self.vehicle.model().state();
        self.vehicle.model_mut().hold(&here);
        // Not a motion: the IMU starts afresh.
        self.imu_last = None;
        self.imu_recent.clear();
    }

    /// Which wheels the odometry reads (vehicle.yaml `speed_wheels`): it matters on stands.
    pub fn set_speed_wheels(&mut self, wheels: SpeedWheels) {
        self.speed_wheels = wheels;
    }

    /// The wheels' speed at the tyre (m/s): on the ground the car's own; on stands the
    /// driven wheels', while the car stands.
    #[must_use]
    pub fn wheel_speed(&self) -> f64 {
        self.vehicle.model().state().speed
    }

    /// The body's motion: the car model's on the ground; on stands it stands still where
    /// it is, whatever the wheels do. The steering is the wheels' own either way.
    #[must_use]
    pub fn body(&self) -> CarState {
        let s = self.vehicle.model().state();
        match self.stance {
            Stance::OnGround => s,
            Stance::OnStands => CarState {
                speed: 0.0,
                accel: 0.0,
                yaw_rate: 0.0,
                ..s
            },
        }
    }

    /// Add a sensor plug-in (a camera).
    pub fn add_plugin(&mut self, plugin: Box<dyn SensorPlugin>) {
        self.plugins.push(plugin);
    }

    /// ns since the simulator started.
    #[must_use]
    pub fn time_ns(&self) -> u64 {
        self.time_ns
    }

    /// Where the car is and what it's doing.
    #[must_use]
    pub fn car(&self) -> CarState {
        self.vehicle.model().state()
    }

    /// The car model it drives (any vehicle's motion in the plane).
    #[must_use]
    pub fn car_model(&self) -> &dyn CarModel {
        self.vehicle.model()
    }

    /// The vehicle it moves.
    #[must_use]
    pub fn vehicle(&self) -> &Vehicle {
        &self.vehicle
    }

    /// The world, as it is now.
    #[must_use]
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world, to place or remove an object while running.
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// The settings it runs with.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// `base_link` in the world: on the ground under the rear axle, tilted to the wheels
    /// (flat at z = 0 without `ground_step`).
    #[must_use]
    pub fn base_link(&self) -> Pose {
        if let Some(drone) = self.vehicle.drone() {
            // In the air: its own height and tilt, over flat ground.
            return drone.pose();
        }
        let s = self.vehicle.model().state();
        match self.ground() {
            Some(g) => g.pose(s.x, s.y, s.yaw, self.wheel_heights),
            None => Pose::new(Vec3::new(s.x, s.y, 0.0), Rot3::from_yaw(s.yaw)),
        }
    }

    fn ground(&self) -> Option<Ground> {
        let g = self.settings.geometry;
        self.settings.ground_step.map(|max_step| Ground {
            max_step,
            wheelbase: g.wheelbase,
            track: g.track,
        })
    }

    /// Put a model in the world at `pose` (x, y, z and yaw used), moving at `velocity` from
    /// now on (still: it stands there). Replaces any model of the same name.
    ///
    /// A person touched stays where they were: a later place or walk is ignored. A pushed
    /// thing ([`Simulator::set_model_kind`]) stands still where put, until pushed.
    pub fn place_model(&mut self, name: &str, mesh: Mesh, pose: &Pose, velocity: Velocity) {
        if self.struck.contains(name) {
            return;
        }
        self.movers.retain(|m| m.name != name);
        self.sliders.retain(|m| m.name != name);
        self.world.scene.place(name, &mesh, pose);
        self.placed_at.insert(name.to_string(), *pose);
        let at = pose.position;
        let f = pose.rotation.apply(Vec3::new(1.0, 0.0, 0.0));
        if let Some(ModelKind::Pushed { mass }) = self.kinds.get(name).copied() {
            self.sliders.push(Pushed {
                name: name.to_string(),
                z: at.z,
                yaw: f.y.atan2(f.x),
                feel: feel_height(&mesh),
                slider: Slider::at(at.x, at.y, mass, footprint(&mesh)),
                mesh,
            });
        } else if !velocity.is_still() {
            self.movers.push(Mover {
                name: name.to_string(),
                mesh,
                x: at.x,
                y: at.y,
                z: at.z,
                yaw: f.y.atan2(f.x),
                velocity,
            });
        }
    }

    /// Take a placed model away; false if there was none of that name.
    pub fn remove_model(&mut self, name: &str) -> bool {
        self.movers.retain(|m| m.name != name);
        self.sliders.retain(|m| m.name != name);
        self.kinds.remove(name);
        self.struck.remove(name);
        self.moved.remove(name);
        self.placed_at.remove(name);
        self.contacts.forget(name);
        self.world.scene.remove(name)
    }

    /// Say what a placed model is, for touching (`contact.rs`), before placing it: the
    /// node reads it from the model's SDF at spawn. Unsaid: [`ModelKind::Fixed`].
    pub fn set_model_kind(&mut self, name: &str, kind: ModelKind) {
        self.kinds.insert(name.to_string(), kind);
    }

    /// Where a pushed thing is now (x, y in the world) and how fast it slides (m/s).
    #[must_use]
    pub fn pushed(&self, name: &str) -> Option<(f64, f64, f64)> {
        self.sliders
            .iter()
            .find(|m| m.name == name)
            .map(|m| (m.slider.x, m.slider.y, m.slider.speed()))
    }

    /// Whether a person was touched and stands where they were.
    #[must_use]
    pub fn is_struck(&self, name: &str) -> bool {
        self.struck.contains(name)
    }

    /// Where a moving model is now (x, y, yaw in the world), if it moves.
    #[must_use]
    pub fn mover(&self, name: &str) -> Option<(f64, f64, f64)> {
        self.movers
            .iter()
            .find(|m| m.name == name)
            .map(|m| (m.x, m.y, m.yaw))
    }

    /// Move each moving model on by dt.
    fn move_models(&mut self, dt: f64) {
        for m in &mut self.movers {
            m.x += m.velocity.x * dt;
            m.y += m.velocity.y * dt;
            m.yaw = crate::math::wrap(m.yaw + m.velocity.yaw_rate * dt);
            let pose = Pose::new(Vec3::new(m.x, m.y, m.z), Rot3::from_yaw(m.yaw));
            self.world.scene.place(&m.name, &m.mesh, &pose);
            self.placed_at.insert(m.name.clone(), pose);
        }
        self.slide_things(dt);
    }

    /// Slide each pushed thing on by dt: it stops at the walls it meets, and knocks the
    /// other pushed things it meets (`contact.rs`).
    fn slide_things(&mut self, dt: f64) {
        if self.sliders.iter().all(|m| m.slider.speed() == 0.0) {
            return;
        }
        let g = self.world.gravity;
        let aheads: Vec<Option<Ahead>> = {
            let sliders = &self.sliders;
            let pushed = |name: &str| sliders.iter().any(|m| m.name == name);
            sliders
                .iter()
                .map(|m| m.ahead(&self.world.scene, dt, pushed))
                .collect()
        };
        let mut moved = vec![false; self.sliders.len()];
        for ((m, ahead), moved) in self.sliders.iter_mut().zip(aheads).zip(&mut moved) {
            *moved = m.slider.slide_until(dt, g, ahead);
        }
        // Each pair once, while one of them moves; things at rest stay as placed.
        for i in 1..self.sliders.len() {
            let (before, rest) = self.sliders.split_at_mut(i);
            let Some(b) = rest.first_mut() else {
                continue;
            };
            let (moved_before, moved_rest) = moved.split_at_mut(i);
            for (a, a_moved) in before.iter_mut().zip(moved_before) {
                if a.slider.speed() == 0.0 && b.slider.speed() == 0.0 {
                    continue;
                }
                if knock(&mut a.slider, &mut b.slider).is_some() {
                    *a_moved = true;
                    if let Some(b_moved) = moved_rest.first_mut() {
                        *b_moved = true;
                    }
                }
            }
        }
        for (m, moved) in self.sliders.iter().zip(moved) {
            if moved {
                self.world.scene.place(&m.name, &m.mesh, &m.pose());
                self.moved.insert(m.name.clone());
            }
        }
    }

    /// The vehicle touched a person: they stop where they are, and stay.
    fn strike(&mut self, name: &str) {
        if let Some(i) = self.movers.iter().position(|m| m.name == name) {
            self.movers.remove(i);
        }
        if self.struck.insert(name.to_string()) {
            self.moved.insert(name.to_string());
        }
    }

    /// The vehicle at `s` pushes the light things its outline touches (not a drone: it
    /// flies over them).
    fn push_things(&mut self, s: &CarState, out: &mut Vec<Output>) {
        let Some(body) = self.settings.body else {
            return;
        };
        if self.sliders.is_empty() || self.vehicle.drone().is_some() {
            return;
        }
        let outline: Outline = body.outline(s.x, s.y, s.yaw);
        for m in &mut self.sliders {
            let centre = Vec3::new(m.slider.x, m.slider.y, 0.0);
            let Some(touch) = outline.touch(centre, m.slider.radius) else {
                continue;
            };
            let pushing = outline.velocity_at(touch.point, s.speed, s.yaw_rate);
            let impulse = m.slider.push(&touch, pushing);
            self.world.scene.place(&m.name, &m.mesh, &m.pose());
            self.moved.insert(m.name.clone());
            if self.contacts.touch(&m.name, self.time_ns) {
                out.push(Output::Contact(Contact {
                    other: m.name.clone(),
                    kind: ContactKind::Pushed,
                    x: touch.point.x,
                    y: touch.point.y,
                    speed: s.speed.abs(),
                    impulse,
                }));
            }
        }
    }

    /// Where each model the loop moved now stands, once each.
    fn say_moved(&mut self, out: &mut Vec<Output>) {
        for name in std::mem::take(&mut self.moved) {
            let pose = match self.sliders.iter().find(|m| m.name == name) {
                Some(m) => m.pose(),
                None => match self.placed_at.get(&name).copied() {
                    Some(pose) => pose,
                    None => continue,
                },
            };
            out.push(Output::Moved { name, pose });
        }
    }

    /// Put the car at (x, y, yaw), standing still, its actuators at rest (Gazebo's
    /// `set_pose`; the node's SetEntityState). The truth and wheel odometry jump with it,
    /// as in Gazebo; on a ground with steps the wheels settle again.
    pub fn place_car(&mut self, x: f64, y: f64, yaw: f64) {
        self.vehicle.model_mut().reset(x, y, yaw);
        self.settle();
        // A jump, not a motion: the IMU and the springs' ground start afresh.
        self.imu_last = None;
        self.imu_recent.clear();
        self.ground_z = None;
    }

    /// The wheels' heights where the car stands, found from a little up.
    fn settle(&mut self) {
        if let Some(g) = self.ground() {
            let s = self.vehicle.model().state();
            let anywhere = Ground {
                max_step: f64::INFINITY,
                ..g
            };
            if let Ok(h) = anywhere.settle(&self.world.scene, s.x, s.y, s.yaw, [0.4; 4]) {
                self.wheel_heights = h;
            }
        }
    }

    /// The first outputs, at time 0: the clock and where the car stands.
    pub fn start(&mut self) -> Vec<Output> {
        // Find the ground from a little up: the car may start on a raised lot.
        self.settle();
        let mut out = vec![Output::Clock];
        self.speak(&mut out, true);
        out
    }

    /// Move on one step under `command`; return what is due now.
    pub fn step(&mut self, command: &Command) -> Vec<Output> {
        let dt = self.settings.step_ns as f64 * 1e-9;
        self.move_models(dt);
        if self.stance.is_on_stands() {
            return self.step_on_stands(command, dt);
        }
        let before = self.vehicle.model().state();
        let mut s = self.vehicle.model_mut().step(command, dt);
        self.time_ns += self.settings.step_ns;
        let mut out = Vec::new();
        let mut heights = self.wheel_heights;
        let mut blocked = false;
        let mut touched = None;
        let flying = self.vehicle.drone().map(Drone::pose);
        if let (Some(g), None) = (self.ground(), flying) {
            match g.settle(&self.world.scene, s.x, s.y, s.yaw, self.wheel_heights) {
                Ok(h) => heights = h,
                Err(_) => blocked = true,
            }
        }
        if let Some(body) = self.settings.body {
            let at = match (flying, self.ground()) {
                (Some(pose), _) => pose,
                (None, Some(g)) => g.pose(s.x, s.y, s.yaw, heights),
                (None, None) => Pose::new(Vec3::new(s.x, s.y, 0.0), Rot3::from_yaw(s.yaw)),
            };
            let sliders = &self.sliders;
            let pushed = |name: &str| sliders.iter().any(|m| m.name == name);
            if let Some(t) = body.touching(&self.world.scene, &at, pushed) {
                touched = Some((t.name.map(str::to_string), t.at));
            }
        }
        if blocked || touched.is_some() {
            // Back to where it was, standing: a wall stops the car, its speed into the
            // wall gone (the car can't slide sideways).
            self.vehicle.model_mut().hold(&before);
            s = self.vehicle.model().state();
            let (name, at) = touched.unwrap_or((None, Vec3::new(s.x, s.y, 0.0)));
            let kind = name
                .as_deref()
                .and_then(|n| self.kinds.get(n))
                .map_or(ContactKind::Wall, |k| k.contact());
            let other = name.unwrap_or_else(|| WORLD.to_string());
            if kind == ContactKind::Person {
                self.strike(&other);
            }
            if self.contacts.touch(&other, self.time_ns) {
                out.push(Output::Contact(Contact {
                    other,
                    kind,
                    x: at.x,
                    y: at.y,
                    speed: before.speed.abs(),
                    impulse: 0.0,
                }));
            }
        } else {
            self.wheel_heights = heights;
            self.push_things(&s, &mut out);
        }
        if self.due(self.settings.rates.truth) {
            self.say_moved(&mut out);
        }
        self.integrate(&s, dt);
        self.sway(dt);
        self.speak(&mut out, false);
        out
    }

    /// One step on stands: the car model answers the command as ever (the wheels' speed,
    /// the steering, through the same limits), and the body is put back where it stood.
    /// Nothing can be hit and no ground is felt: the car doesn't move.
    fn step_on_stands(&mut self, command: &Command, dt: f64) -> Vec<Output> {
        let stood = self.vehicle.model().state();
        let car = self.vehicle.model_mut();
        car.step(command, dt);
        car.pin(stood.x, stood.y, stood.yaw);
        self.time_ns += self.settings.step_ns;
        let s = self.vehicle.model().state();
        self.integrate(&s, dt);
        self.sway(dt);
        let mut out = Vec::new();
        self.speak(&mut out, false);
        out
    }

    fn due(&self, hz: f64) -> bool {
        let p = period_ns(hz, self.settings.step_ns);
        p > 0 && self.time_ns.is_multiple_of(p)
    }

    fn speak(&mut self, out: &mut Vec<Output>, at_start: bool) {
        let r = self.settings.rates;
        if !at_start && self.due(r.clock) {
            out.push(Output::Clock);
        }
        if self.due(r.odom) {
            out.push(Output::Odom(self.odom));
        }
        if self.due(r.truth) {
            let s = self.body();
            let base = self.base_link();
            let (roll, pitch, _) = base.rotation.rpy();
            out.push(Output::Truth(Odometry {
                x: s.x,
                y: s.y,
                yaw: s.yaw,
                speed: s.speed,
                yaw_rate: s.yaw_rate,
                z: base.position.z,
                roll,
                pitch,
            }));
            if let Some(springs) = &self.springs {
                let body = base.then(&springs.body());
                let (roll, pitch, yaw) = body.rotation.rpy();
                out.push(Output::Body(Odometry {
                    x: body.position.x,
                    y: body.position.y,
                    yaw,
                    speed: s.speed,
                    yaw_rate: s.yaw_rate,
                    z: body.position.z,
                    roll,
                    pitch,
                }));
            }
        }
        if self.due(self.imu_rate()) {
            out.push(Output::Imu(self.imu()));
        }
        if self.due(self.gps_rate()) {
            out.push(match self.gps_measured {
                None => Output::NavSat(self.navsat()),
                Some(_) => Output::GpsFix(self.gps_fix()),
            });
        }
        if self.due(r.joints) {
            out.push(Output::Joints(self.joints));
        }
        let base = self.base_link();
        let threads = self.settings.threads;
        // What a ray hits moving (a person walking) gives the radar its own speed (TODO 194).
        let movers = &self.movers;
        let motion = |name: &str| {
            movers
                .iter()
                .find(|m| m.name == name)
                .map(|m| Vec3::new(m.velocity.x, m.velocity.y, 0.0))
        };
        if let Some(spec) = self.settings.lidar {
            if self.due(spec.rate) {
                let mount = self.settings.mounts.lidar;
                let pose = self.carrier(&base, "lidar_link", &mount).then(&mount);
                out.push(Output::Lidar(Scan::cast_moving(
                    &spec,
                    &self.world.scene,
                    &pose,
                    &mut self.lidar_noise,
                    threads,
                    &motion,
                )));
            }
        }
        if let Some(spec) = self.settings.radar {
            if self.due(spec.rate) {
                let mount = self.settings.mounts.radar;
                let pose = self.carrier(&base, "radar_link", &mount).then(&mount);
                out.push(Output::Radar(Scan::cast_moving(
                    &spec,
                    &self.world.scene,
                    &pose,
                    &mut self.radar_noise,
                    threads,
                    &motion,
                )));
            }
        }
        let frame = Frame {
            time_ns: self.time_ns,
            world: &self.world,
            world_file: self.settings.world_file.as_deref(),
            car: self.body(),
            base_link: base,
        };
        for p in &mut self.plugins {
            let period = p.period_ns();
            if period > 0 && frame.time_ns.is_multiple_of(period) {
                p.sample(&frame);
            }
        }
    }

    /// The wheels' odometry and the joints, after the car model moved by a step.
    fn integrate(&mut self, s: &CarState, dt: f64) {
        // How the body moved: on stands, not at all.
        let body = self.body();
        // The odometry: the car's motion from where it started, in its start heading.
        let (dx, dy) = (body.x - self.start.x, body.y - self.start.y);
        let (sin0, cos0) = self.start.yaw.sin_cos();
        self.odom = Odometry {
            x: cos0 * dx + sin0 * dy,
            y: -sin0 * dx + cos0 * dy,
            yaw: crate::math::wrap(body.yaw - self.start.yaw),
            speed: body.speed,
            yaw_rate: body.yaw_rate,
            z: 0.0,
            roll: 0.0,
            pitch: 0.0,
        };
        let g = self.settings.geometry;
        let tyres = match self.stance {
            Stance::OnGround => {
                if let Some(encoder) = self.wheels_measured.as_mut() {
                    // Measured: whole edges and slip with acceleration (RavenBody step 4).
                    let read = encoder.read(s.speed, s.accel, dt);
                    let yaw_rate = if s.speed.abs() > 0.01 {
                        s.yaw_rate * read / s.speed
                    } else {
                        0.0
                    };
                    self.read(read, yaw_rate, &body, dt);
                } else if self.settings.noise.wheels_noisy() {
                    self.read_wheels(s.speed, s.yaw_rate, &body, dt);
                } else if self.drift != [0.0; 3] {
                    // What the wheels counted on stands stays counted.
                    self.read(body.speed, body.yaw_rate, &body, dt);
                }
                let half = g.track / 2.0;
                // Each wheel's ground speed along its own heading.
                let rear = [s.speed - s.yaw_rate * half, s.speed + s.yaw_rate * half];
                let side = s.yaw_rate * g.wheelbase;
                let front = [
                    (rear[0].powi(2) + side.powi(2)).sqrt().copysign(s.speed),
                    (rear[1].powi(2) + side.powi(2)).sqrt().copysign(s.speed),
                ];
                [rear[0], rear[1], front[0], front[1]]
            }
            Stance::OnStands => {
                // The wheels count turns; the body stands. Ackermann odometry turns by
                // the wheels' speed and the steering, so it "drives" a curve in the air.
                let free = FreeWheels::at(s.speed, self.speed_wheels);
                let turn = free.sensed_speed * s.steering.tan() / g.wheelbase;
                self.read_wheels(free.sensed_speed, turn, &body, dt);
                free.tyre_speeds
            }
        };
        for (i, v) in tyres.iter().enumerate() {
            let rate = v / g.wheel_radius;
            self.joints.wheel_rate[i] = rate;
            self.joints.wheel_angle[i] = crate::math::wrap(self.joints.wheel_angle[i] + rate * dt);
        }
        self.joints.steering = wheel_angles(s.steering, g.wheelbase, g.track);
    }

    /// The wheels' odometry from wheels that turn at `speed` (m/s) and `yaw_rate`, with
    /// their noise and slip, while the body moves as `body`.
    fn read_wheels(&mut self, speed: f64, yaw_rate: f64, body: &CarState, dt: f64) {
        let n = self.settings.noise;
        // A wheel that doesn't turn reads nothing: no noise standing still.
        let turning = speed.abs() > 0.01;
        let read = if turning && n.wheels_noisy() {
            speed * (1.0 + n.wheel_slip) + self.wheel_noise.gauss(n.wheel_speed)
        } else if turning {
            speed
        } else {
            0.0
        };
        // Ackermann odometry turns by the wheels' speed and the steering: the same error.
        let read_yaw_rate = if turning {
            yaw_rate * read / speed
        } else {
            yaw_rate
        };
        self.read(read, read_yaw_rate, body, dt);
    }

    /// The odometry as the wheels read it: the body's own plus a drift that grows from
    /// the gap between what the wheels read and how the body moved.
    fn read(&mut self, speed: f64, yaw_rate: f64, body: &CarState, dt: f64) {
        let true_yaw = self.odom.yaw;
        let read_yaw = true_yaw + self.drift[2];
        self.drift[0] += (speed * read_yaw.cos() - body.speed * true_yaw.cos()) * dt;
        self.drift[1] += (speed * read_yaw.sin() - body.speed * true_yaw.sin()) * dt;
        self.drift[2] += (yaw_rate - body.yaw_rate) * dt;
        self.odom.x += self.drift[0];
        self.odom.y += self.drift[1];
        self.odom.yaw = crate::math::wrap(self.odom.yaw + self.drift[2]);
        self.odom.speed = speed;
        self.odom.yaw_rate = yaw_rate;
    }

    /// Hz: the IMU's rate, `plain`'s (50, Gazebo's) or its component's (`measured`).
    #[must_use]
    pub fn imu_rate(&self) -> f64 {
        match self.settings.profile {
            NoiseProfile::Plain => self.settings.rates.imu,
            NoiseProfile::Measured => self.settings.components.imu.rate,
        }
    }

    /// Hz: the GPS's rate, `plain`'s (5) or its component's (`measured`).
    #[must_use]
    pub fn gps_rate(&self) -> f64 {
        match self.settings.profile {
            NoiseProfile::Plain => self.settings.rates.navsat,
            NoiseProfile::Measured => self.settings.components.gps.rate,
        }
    }

    /// The IMU: what a real one on the car feels (S3, 18 Nov). Its turn rates on all three
    /// axes come from how `base_link` turned since the last reading (slopes too); its
    /// acceleration from how the speed and the turn rate changed since then, the turn's
    /// pull at the sensor's place, and gravity as the tilted car feels it. Averaging over
    /// the time between readings is what a real IMU's low-pass filter does; an
    /// instant's acceleration would alias the car model's 1 ms steps (it catches each new
    /// command in a step or two at up to 10 m/s²).
    ///
    /// `plain`: today's code, its white noise per reading. `measured`: the component's
    /// model, at the component's rate, from where it really sits (`vehicle.yaml`'s mount,
    /// then its mount error).
    fn imu(&mut self) -> ImuReading {
        let s = self.body();
        let mount = match self.imu_measured {
            Some(ref m) => self.settings.mounts.imu.then(&m.model().mount_error),
            None => self.settings.mounts.imu,
        };
        // Where it is bolted: base_link, or the sprung body and its mast.
        let flat = self.base_link();
        let base = self.carrier(&flat, "imu_link", &mount);
        let world = base.then(&mount);
        let into_imu = mount.rotation.transpose();
        // The springs move the IMU's point off the flat body's: its acceleration from that
        // (the body's own turn and lift, the mast's swing) is felt too. Zero without
        // springs, so today's streams stay bit for bit.
        let sway = if self.springs.is_some() {
            world.position - flat.then(&mount).position
        } else {
            Vec3::ZERO
        };
        let mut now = ImuMemory {
            time_ns: self.time_ns,
            speed: s.speed,
            yaw_rate: s.yaw_rate,
            rotation: base.rotation,
            sway,
            sway_rate: Vec3::ZERO,
        };
        let mut sway_accel = Vec3::ZERO;
        if let Some(before) = self.imu_last {
            if now.time_ns > before.time_ns && self.springs.is_some() {
                let dt = (now.time_ns - before.time_ns) as f64 * 1e-9;
                now.sway_rate = (sway - before.sway) * (1.0 / dt);
                sway_accel = (now.sway_rate - before.sway_rate) * (1.0 / dt);
            }
        }
        let last = self.imu_last.replace(now);
        let mut motion = match last {
            Some(before) if now.time_ns > before.time_ns => {
                Motion::between(&before, &now, (now.time_ns - before.time_ns) as f64 * 1e-9)
            }
            _ => Motion {
                accel: s.accel,
                yaw_accel: 0.0,
                rate: Vec3::new(0.0, 0.0, s.yaw_rate),
            },
        };
        if self.imu_measured.is_some() {
            // At 200 Hz the time since the last reading holds a whole step of the 50 Hz
            // command or none: 0, 0, 0, then four times the braking (31 Dec: one spike
            // handled late, and the watchdog said the wheels and the IMU disagree). A real
            // IMU's low-pass filter spreads each over its neighbours.
            while self
                .imu_recent
                .front()
                .is_some_and(|m| now.time_ns.saturating_sub(m.time_ns) > IMU_FILTER_NS)
            {
                self.imu_recent.pop_front();
            }
            if let Some(m) = self.imu_recent.front().filter(|m| now.time_ns > m.time_ns) {
                let over = Motion::between(m, &now, (now.time_ns - m.time_ns) as f64 * 1e-9);
                (motion.accel, motion.yaw_accel) = (over.accel, over.yaw_accel);
            }
            self.imu_recent.push_back(now);
        }
        // Gravity's pull, as the tilted car feels it (straight up on flat ground).
        let up = base
            .rotation
            .transpose()
            .apply(Vec3::new(0.0, 0.0, self.world.gravity));
        let accel = match self.vehicle.drone() {
            // A drone feels its rotors' push (thrust less drag), not the ground's.
            Some(drone) => base.rotation.transpose().apply(drone.specific_force()),
            None => {
                let felt = sensor_acceleration(
                    motion.accel,
                    s.speed,
                    s.yaw_rate,
                    motion.yaw_accel,
                    mount.position,
                ) + up;
                if self.springs.is_some() {
                    felt + base.rotation.transpose().apply(sway_accel)
                } else {
                    felt
                }
            }
        };
        let rate = into_imu.apply(motion.rate);
        let accel = into_imu.apply(accel);
        if let Some(measured) = self.imu_measured.as_mut() {
            // The time since the last reading (the first: one period).
            let dt = match last {
                Some(before) if now.time_ns > before.time_ns => {
                    (now.time_ns - before.time_ns) as f64 * 1e-9
                }
                _ => {
                    period_ns(self.settings.components.imu.rate, self.settings.step_ns) as f64
                        * 1e-9
                }
            };
            let (angular_velocity, linear_acceleration) = measured.read(rate, accel, dt);
            return ImuReading {
                orientation: world.rotation.quaternion(),
                angular_velocity,
                linear_acceleration,
            };
        }
        let n = self.settings.noise;
        let g = &mut self.imu_noise;
        ImuReading {
            orientation: world.rotation.quaternion(),
            angular_velocity: Vec3::new(
                rate.x + g.gauss(n.gyro),
                rate.y + g.gauss(n.gyro),
                rate.z + g.gauss(n.gyro),
            ),
            linear_acceleration: Vec3::new(
                accel.x + g.gauss(n.accel),
                accel.y + g.gauss(n.accel),
                accel.z + g.gauss(n.accel),
            ),
        }
    }

    fn navsat(&mut self) -> Geodetic {
        let mount = self.settings.mounts.gps;
        let antenna = self
            .carrier(&self.base_link(), "gps_link", &mount)
            .apply(mount.position);
        let mut fix = self.world.datum.to_geodetic(antenna);
        let n = self.settings.noise;
        let g = &mut self.gps_noise;
        fix.latitude += g.gauss(n.gps_horizontal_deg);
        fix.longitude += g.gauss(n.gps_horizontal_deg);
        fix.altitude += g.gauss(n.gps_vertical);
        fix
    }

    /// `sensor_noise:=measured`'s fix: the antenna where it really sits (its mount, then
    /// its mount error), the sky its rays find in the world's scene (the buildings), and
    /// the component's drift, multipath, dropout and white noise (`sensors/gps.rs`).
    fn gps_fix(&mut self) -> GpsFix {
        let gps = &self.settings.components.gps;
        let mount = self.settings.mounts.gps;
        let antenna = self
            .carrier(&self.base_link(), "gps_link", &mount)
            .apply(mount.position + gps.mount_error);
        let dt = period_ns(gps.rate, self.settings.step_ns) as f64 * 1e-9;
        let datum = self.world.datum;
        match self.gps_measured.as_mut() {
            Some(noise) => {
                let sky = noise.model().sky.look(&self.world.scene, antenna);
                let error = noise.read(sky, dt);
                GpsFix {
                    position: datum.to_geodetic(antenna + error.offset),
                    status: error.status,
                    horizontal_sigma: error.horizontal_sigma,
                    vertical_sigma: error.vertical_sigma,
                    blocked: error.blocked,
                }
            }
            // Only called with a measured GPS: a perfect fix otherwise.
            None => GpsFix {
                position: datum.to_geodetic(antenna),
                status: FixStatus::Fix,
                horizontal_sigma: 0.0,
                vertical_sigma: 0.0,
                blocked: 0.0,
            },
        }
    }
}

/// ns: the measured IMU's acceleration is the mean over this: two of `sim_adapter`'s 50 Hz
/// commands, about a real IMU's low-pass filter at 11 Hz.
const IMU_FILTER_NS: u64 = 40_000_000;

/// The car's motion between two IMU readings, in `base_link`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Motion {
    /// m/s², forward: the mean over the time between.
    accel: f64,
    /// rad/s².
    yaw_accel: f64,
    /// rad/s, about x, y and z: the mean turn.
    rate: Vec3,
}

impl Motion {
    fn between(before: &ImuMemory, now: &ImuMemory, dt: f64) -> Motion {
        Motion {
            accel: (now.speed - before.speed) / dt,
            yaw_accel: (now.yaw_rate - before.yaw_rate) / dt,
            rate: body_rate(&before.rotation, &now.rotation, dt),
        }
    }
}

/// rad/s about the body's own x, y and z: the turn from `before` to `now` (both the body's
/// rotation in the world) over `dt` s. A gyro's reading.
#[must_use]
pub fn body_rate(before: &Rot3, now: &Rot3, dt: f64) -> Vec3 {
    // The turn in the body's frame, as an axis and an angle.
    let r = before.transpose().then(now).m;
    let skew = Vec3::new(r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]) * 0.5;
    let sin = skew.length();
    let cos = ((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let angle = sin.atan2(cos);
    let scale = if sin > 1e-12 { angle / sin } else { 1.0 };
    skew * (scale / dt)
}

/// m/s² at a point `at` (m, in `base_link`) of a car on the ground whose rear axle speeds
/// up at `accel` while it drives at `speed` and turns at `yaw_rate`, itself changing at
/// `yaw_accel`: a rigid body's a + α × r + ω × (ω × r), without gravity.
#[must_use]
pub fn sensor_acceleration(
    accel: f64,
    speed: f64,
    yaw_rate: f64,
    yaw_accel: f64,
    at: Vec3,
) -> Vec3 {
    let w2 = yaw_rate * yaw_rate;
    Vec3::new(
        accel - yaw_accel * at.y - w2 * at.x,
        speed * yaw_rate + yaw_accel * at.x - w2 * at.y,
        0.0,
    )
}

/// Each front wheel's angle for the centre wheel's `steering` (Ackermann), left then right:
/// both point at the same turning centre.
#[must_use]
pub fn wheel_angles(steering: f64, wheelbase: f64, track: f64) -> [f64; 2] {
    if steering.abs() < 1e-9 {
        return [0.0, 0.0];
    }
    let radius = wheelbase / steering.tan();
    let half = track / 2.0;
    [
        (wheelbase / (radius - half)).atan(),
        (wheelbase / (radius + half)).atan(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car::TwistFollower;
    use crate::world::GRAVITY;

    fn settings() -> Settings {
        let at = |x, z| Pose::from_xyz_rpy([x, 0.0, z], [0.0; 3]);
        Settings {
            step_ns: 1_000_000,
            geometry: Geometry {
                wheelbase: 1.561,
                track: 0.75,
                wheel_radius: 0.18,
            },
            mounts: Mounts {
                imu: at(0.49, 1.44),
                gps: at(0.0, 1.4),
                lidar: at(0.49, 1.52),
                radar: at(1.8, 0.45),
            },
            rates: Rates::default(),
            noise: SensorNoise::default(),
            profile: NoiseProfile::Plain,
            components: Components::default(),
            lidar: Some(LidarSpec::ROOF),
            radar: None,
            seed: 1,
            threads: 2,
            world_file: None,
            body: Some(Body {
                length: 2.0,
                width: 1.0,
                rear_overhang: 0.2,
                height: 1.5,
            }),
            ground_step: None,
        }
    }

    #[test]
    fn a_box_as_wide_as_the_car_and_in_line_still_stops_it() {
        let body = settings().body.expect("a body");
        let mut scene = crate::scene::Scene::new(Vec::new());
        // The bench's 1 m box, its near face 0.1 m inside the front bumper (x = 1.8).
        scene.place(
            "box",
            &crate::scene::Mesh::cuboid(Vec3::new(1.0, 1.0, 1.0)),
            &Pose::new(Vec3::new(2.2, 0.0, 0.5), Rot3::IDENTITY),
        );
        assert!(body.touches(&scene, &Pose::IDENTITY));
        let back = Pose::new(Vec3::new(-0.2, 0.0, 0.0), Rot3::IDENTITY);
        assert!(!body.touches(&scene, &back));
    }

    /// Run `steps` on a flat world; return the last of each output seen.
    fn last_outputs(
        sim: &mut Simulator,
        command: &Command,
        steps: usize,
    ) -> (Odometry, Odometry, ImuReading, Joints, Geodetic) {
        let (mut odom, mut truth, mut imu, mut joints, mut fix) = (None, None, None, None, None);
        for _ in 0..steps {
            for o in sim.step(command) {
                match o {
                    Output::Odom(v) => odom = Some(v),
                    Output::Truth(v) => truth = Some(v),
                    Output::Imu(v) => imu = Some(v),
                    Output::Joints(v) => joints = Some(v),
                    Output::NavSat(v) => fix = Some(v),
                    _ => {}
                }
            }
        }
        (
            odom.expect("odom"),
            truth.expect("truth"),
            imu.expect("imu"),
            joints.expect("joints"),
            fix.expect("navsat"),
        )
    }

    #[test]
    fn on_stands_the_wheels_spin_and_steer_and_the_body_stays_put() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(quiet(), World::flat(400.0), car, (3.0, -2.0, 0.5));
        let still = Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        let (_, _, _, _, fix_before) = last_outputs(&mut sim, &still, 300);
        sim.set_stance(Stance::OnStands);
        // 0.3 m/s, turning left: on the ground an arc.
        let go = Command::Twist {
            speed: 0.3,
            yaw_rate: 0.08,
        };
        let (odom, truth, imu, joints, fix) = last_outputs(&mut sim, &go, 3000);
        // The truth, the IMU and the GPS: still, exactly where it stood.
        assert_eq!((truth.x, truth.y, truth.yaw), (3.0, -2.0, 0.5));
        assert_eq!((truth.speed, truth.yaw_rate), (0.0, 0.0));
        assert_eq!(imu.angular_velocity, Vec3::new(0.0, 0.0, 0.0));
        assert!(imu.linear_acceleration.x.abs() < 1e-9 && imu.linear_acceleration.y.abs() < 1e-9);
        assert!((imu.linear_acceleration.z - GRAVITY).abs() < 1e-9);
        assert_eq!(fix, fix_before);
        // The driven rear wheels spin at the commanded speed; the free front ones stand.
        let rate = 0.3 / 0.18;
        assert!((joints.wheel_rate[0] - rate).abs() < 1e-6, "{joints:?}");
        assert!((joints.wheel_rate[1] - rate).abs() < 1e-6);
        assert_eq!(&joints.wheel_rate[2..], &[0.0, 0.0]);
        // The steering turned as told (atan(L x yaw rate / speed) at the centre wheel).
        let centre = (1.561_f64 * 0.08 / 0.3).atan();
        assert!((sim.body().steering - centre).abs() < 1e-3);
        assert!(joints.steering[0] > joints.steering[1] && joints.steering[1] > 0.3);
        // The wheels' odometry says it drives, and counts the distance.
        assert!((odom.speed - 0.3).abs() < 1e-6 && odom.yaw_rate > 0.07);
        assert!(odom.x.hypot(odom.y) > 0.5, "{odom:?}");
        assert!((sim.wheel_speed() - 0.3).abs() < 1e-6);
    }

    #[test]
    fn speed_sensors_on_the_front_wheels_read_nothing_on_stands() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(quiet(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        sim.set_speed_wheels(SpeedWheels::Front);
        sim.set_stance(Stance::OnStands);
        let go = Command::Twist {
            speed: 0.3,
            yaw_rate: 0.0,
        };
        let (odom, _, _, joints, _) = last_outputs(&mut sim, &go, 1000);
        assert!(
            joints.wheel_rate[0] > 1.0,
            "the motor still spins the rear wheels"
        );
        assert_eq!((odom.speed, odom.x), (0.0, 0.0));
    }

    #[test]
    fn lowered_the_car_starts_from_rest_and_drives_as_before() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(quiet(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        sim.set_stance(Stance::OnStands);
        let go = Command::Twist {
            speed: 1.0,
            yaw_rate: 0.0,
        };
        let (on_stands, _, _, _, _) = last_outputs(&mut sim, &go, 2000);
        assert!(on_stands.x > 1.5, "the wheels counted about 2 m in the air");
        // Lowered with the wheels still spinning (the node refuses this; the loop makes
        // it safe anyway): the car starts from rest, it doesn't leap.
        sim.set_stance(Stance::OnGround);
        assert_eq!(sim.wheel_speed(), 0.0);
        assert_eq!(sim.car().x, 0.0);
        let (odom, truth, _, joints, _) = last_outputs(&mut sim, &go, 2000);
        assert!((truth.speed - 1.0).abs() < 1e-6 && truth.x > 1.5 && truth.x < 2.0);
        // All four wheels roll again, and the odometry carries on from what it counted.
        assert!(joints
            .wheel_rate
            .iter()
            .all(|r| (r - 1.0 / 0.18).abs() < 1e-6));
        assert!((odom.x - (on_stands.x + truth.x)).abs() < 1e-6, "{odom:?}");
        assert_eq!(sim.stance(), Stance::OnGround);
    }

    #[test]
    fn the_car_can_be_placed_anywhere_and_stands_still_there() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(settings(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let go = Command::Twist {
            speed: 1.0,
            yaw_rate: 0.0,
        };
        for _ in 0..1000 {
            sim.step(&go);
        }
        assert!(sim.car().speed > 0.5);
        sim.place_car(10.0, -4.0, 1.0);
        let s = sim.car();
        assert_eq!((s.x, s.y, s.yaw), (10.0, -4.0, 1.0));
        assert_eq!(s.speed, 0.0);
        let stop = Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        for _ in 0..100 {
            sim.step(&stop);
        }
        assert!((sim.car().x - 10.0).abs() < 1e-6);
    }

    #[test]
    fn the_car_stops_at_a_wall_and_says_so() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut world = World::flat(400.0);
        // A wall whose near face is 3 m ahead of the front bumper (at x = 1.8).
        world.scene.place(
            "wall",
            &crate::scene::Mesh::cuboid(Vec3::new(1.0, 10.0, 2.0)),
            &Pose::new(Vec3::new(5.3, 0.0, 1.0), Rot3::IDENTITY),
        );
        let mut sim = Simulator::new(settings(), world, car, (0.0, 0.0, 0.0));
        let go = Command::Twist {
            speed: 1.0,
            yaw_rate: 0.0,
        };
        let mut hits = 0;
        for _ in 0..6000 {
            hits += sim
                .step(&go)
                .iter()
                .filter(|o| matches!(o, Output::Contact(_)))
                .count();
        }
        let s = sim.car();
        assert!(
            s.x > 2.9 && s.x <= 3.0,
            "the bumper at the wall: x = {}",
            s.x
        );
        assert_eq!(s.speed, 0.0);
        assert_eq!(hits, 1, "one hit, however long it pushes");
    }

    #[test]
    fn a_kerb_stops_the_wheels_and_a_step_onto_a_mat_lifts_the_truth() {
        let mut s = settings();
        s.body = None; // only the wheels feel the ground
        s.ground_step = Some(0.1);
        let mut world = World::flat(400.0);
        // A 5 cm mat from 3 m on, then a 0.3 m kerb from 10 m on.
        world.scene.place(
            "mat",
            &crate::scene::Mesh::cuboid(Vec3::new(4.0, 10.0, 0.05)),
            &Pose::new(Vec3::new(5.0, 0.0, 0.025), Rot3::IDENTITY),
        );
        world.scene.place(
            "kerb",
            &crate::scene::Mesh::cuboid(Vec3::new(10.0, 10.0, 0.3)),
            &Pose::new(Vec3::new(15.0, 0.0, 0.15), Rot3::IDENTITY),
        );
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(s, world, car, (0.0, 0.0, 0.0));
        sim.start();
        let go = Command::Twist {
            speed: 1.0,
            yaw_rate: 0.0,
        };
        let mut on_mat = None;
        let mut hits = 0;
        for _ in 0..12_000 {
            for o in sim.step(&go) {
                match o {
                    Output::Truth(t) if (4.0..5.0).contains(&t.x) => on_mat = Some(t),
                    Output::Contact(_) => hits += 1,
                    _ => {}
                }
            }
        }
        let t = on_mat.expect("the car crossed the mat");
        assert!((t.z - 0.05).abs() < 1e-9 && t.pitch.abs() < 1e-9, "{t:?}");
        // The front wheels (1.561 m ahead) stop at the kerb's face, at x = 10.
        let x = sim.car().x;
        assert!(x > 8.4 && x < 8.44, "the front wheels at the kerb: x = {x}");
        assert_eq!(hits, 1);
    }

    #[test]
    fn each_stream_speaks_at_its_rate() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(settings(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let mut counts = std::collections::HashMap::new();
        let still = Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        for _ in 0..1000 {
            for o in sim.step(&still) {
                let name = match o {
                    Output::Clock => "clock",
                    Output::Odom(_) => "odom",
                    Output::Truth(_) => "truth",
                    Output::Body(_) => "body",
                    Output::Imu(_) => "imu",
                    Output::NavSat(_) | Output::GpsFix(_) => "navsat",
                    Output::Joints(_) => "joints",
                    Output::Lidar(_) => "lidar",
                    Output::Radar(_) => "radar",
                    Output::Contact(_) => "hit",
                    Output::Moved { .. } => "moved",
                };
                *counts.entry(name).or_insert(0) += 1;
            }
        }
        assert_eq!(sim.time_ns(), 1_000_000_000);
        for (name, n) in [
            ("clock", 1000),
            ("odom", 50),
            ("truth", 50),
            ("imu", 50),
            ("navsat", 5),
            ("joints", 100),
            ("lidar", 10),
        ] {
            assert_eq!(counts.get(name), Some(&n), "{name}");
        }
        assert!(!counts.contains_key("radar"));
    }

    #[test]
    fn at_rest_the_imu_feels_gravity_and_the_gps_is_at_the_datum() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut s = settings();
        s.noise = SensorNoise {
            gyro: 0.0,
            accel: 0.0,
            gps_horizontal_deg: 0.0,
            gps_vertical: 0.0,
            ..SensorNoise::default()
        };
        let mut sim = Simulator::new(s, World::flat(400.0), car, (0.0, 0.0, 0.0));
        let imu = sim.imu();
        assert!((imu.linear_acceleration.z - GRAVITY).abs() < 1e-12);
        let fix = sim.navsat();
        assert!((fix.latitude - 45.386).abs() < 1e-9);
        assert!((fix.altitude - 71.4).abs() < 1e-6);
    }

    fn quiet() -> Settings {
        let mut s = settings();
        s.noise = SensorNoise {
            gyro: 0.0,
            accel: 0.0,
            gps_horizontal_deg: 0.0,
            gps_vertical: 0.0,
            ..SensorNoise::default()
        };
        s.lidar = None;
        s
    }

    /// Run `secs` s, the command from `command(t)` changed every 20 ms (sim_adapter's
    /// 50 Hz); return every IMU reading with its time (s).
    fn imu_readings(
        sim: &mut Simulator,
        secs: f64,
        command: impl Fn(f64) -> Command,
    ) -> Vec<(f64, ImuReading)> {
        let mut out = Vec::new();
        let mut now = command(0.0);
        for k in 0..(secs * 1000.0) as usize {
            if k % 20 == 0 {
                now = command(k as f64 * 1e-3);
            }
            for o in sim.step(&now) {
                if let Output::Imu(r) = o {
                    out.push((sim.time_ns() as f64 * 1e-9, r));
                }
            }
        }
        out
    }

    #[test]
    fn speeding_up_the_imu_reads_the_cars_acceleration_not_the_steps() {
        // sim_adapter ramps 1 m/s² at 50 Hz; the follower catches each new speed within
        // 2 ms at 10 m/s². A real IMU reads 1 m/s² all along (S3).
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(quiet(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let ramp = |t: f64| Command::Twist {
            speed: t.min(2.0),
            yaw_rate: 0.0,
        };
        let readings = imu_readings(&mut sim, 1.5, ramp);
        for (t, r) in readings.iter().filter(|(t, _)| (0.1..1.4).contains(t)) {
            let a = r.linear_acceleration;
            assert!((a.x - 1.0).abs() < 1e-6, "at {t:.2} s: {a:?}");
            assert!(a.y.abs() < 1e-9 && (a.z - GRAVITY).abs() < 1e-9, "{a:?}");
        }
    }

    #[test]
    fn in_a_steady_turn_the_imu_feels_the_pull_and_the_turn() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(quiet(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let (v, r) = (2.0, 0.4);
        let turn = |_| Command::Twist {
            speed: v,
            yaw_rate: r,
        };
        let readings = imu_readings(&mut sim, 3.0, turn);
        let (_, last) = readings.last().expect("readings");
        let w = last.angular_velocity;
        let a = last.linear_acceleration;
        let x = 0.49; // the IMU's place ahead of the rear axle (settings())
        assert!(
            (w.z - r).abs() < 1e-3 && w.x.abs() < 1e-9 && w.y.abs() < 1e-9,
            "{w:?}"
        );
        assert!(
            (a.y - v * r).abs() < 1e-2,
            "the pull toward the centre: {a:?}"
        );
        assert!(
            (a.x + r * r * x).abs() < 1e-2,
            "ahead of the axle, pulled in: {a:?}"
        );
    }

    #[test]
    fn a_gyro_reads_each_axis_of_a_turn() {
        let dt = 0.02;
        let level = Rot3::from_yaw(1.0);
        let pitched = Rot3::from_rpy(0.0, 0.01, 1.0);
        let w = body_rate(&level, &pitched, dt);
        assert!(
            (w.y - 0.5).abs() < 1e-3 && w.x.abs() < 1e-3 && w.z.abs() < 1e-3,
            "{w:?}"
        );
        let turned = Rot3::from_yaw(1.0 + 0.008);
        let w = body_rate(&level, &turned, dt);
        assert!((w.z - 0.4).abs() < 1e-9 && w.x.abs() < 1e-12, "{w:?}");
        let w = body_rate(&level, &level, dt);
        assert_eq!(w, Vec3::new(0.0, 0.0, 0.0));
        // A big turn (nearly half a circle) is still read by its angle.
        let far = Rot3::from_yaw(1.0 + 3.0);
        assert!((body_rate(&level, &far, 1.0).z - 3.0).abs() < 1e-9);
    }

    #[test]
    fn the_acceleration_at_the_sensor_is_a_rigid_bodys() {
        let at = Vec3::new(0.5, 0.2, 1.4);
        let a = sensor_acceleration(1.0, 2.0, 0.0, 0.0, at);
        assert_eq!(a, Vec3::new(1.0, 0.0, 0.0));
        // Turning: the pull toward the centre, v r, and the point's own circle.
        let a = sensor_acceleration(0.0, 2.0, 0.5, 0.0, at);
        assert!((a.x + 0.25 * 0.5).abs() < 1e-12 && (a.y - (1.0 - 0.25 * 0.2)).abs() < 1e-12);
        // Turning faster: a point ahead of the axle swings left.
        let a = sensor_acceleration(0.0, 0.0, 0.0, 1.0, at);
        assert!((a.y - 0.5).abs() < 1e-12 && (a.x + 0.2).abs() < 1e-12);
    }

    #[test]
    fn a_placed_car_gives_the_imu_no_jolt() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(quiet(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let go = |_| Command::Twist {
            speed: 1.0,
            yaw_rate: 0.2,
        };
        imu_readings(&mut sim, 2.0, go);
        sim.place_car(30.0, 5.0, -2.0);
        let still = |_| Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        for (t, r) in imu_readings(&mut sim, 0.5, still) {
            let (a, w) = (r.linear_acceleration, r.angular_velocity);
            assert!(
                a.x.abs() < 1e-9 && w.z.abs() < 1e-9,
                "at {t:.2} s: {a:?} {w:?}"
            );
        }
    }

    #[test]
    fn rolling_onto_a_mat_the_gyro_feels_the_pitch() {
        let mut s = quiet();
        s.body = None;
        s.ground_step = Some(0.1);
        let mut world = World::flat(400.0);
        world.scene.place(
            "mat",
            &crate::scene::Mesh::cuboid(Vec3::new(4.0, 10.0, 0.05)),
            &Pose::new(Vec3::new(5.0, 0.0, 0.025), Rot3::IDENTITY),
        );
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(s, world, car, (0.0, 0.0, 0.0));
        sim.start();
        let go = |_| Command::Twist {
            speed: 1.0,
            yaw_rate: 0.0,
        };
        let readings = imu_readings(&mut sim, 6.0, go);
        let most = readings
            .iter()
            .map(|(_, r)| r.angular_velocity.y.abs())
            .fold(0.0, f64::max);
        // The front wheels step up 5 cm, then the rear: the nose goes up, then down.
        assert!(most > 0.1, "the pitch rate on the mat's edge: {most}");
        let (_, end) = readings.last().expect("readings");
        assert!(
            end.angular_velocity.y.abs() < 1e-9,
            "level again on the mat"
        );
    }

    #[test]
    fn driving_east_moves_the_truth_and_the_odometry_alike() {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(
            settings(),
            World::flat(400.0),
            car,
            (2.0, 3.0, std::f64::consts::FRAC_PI_2),
        );
        let go = Command::Twist {
            speed: 1.0,
            yaw_rate: 0.0,
        };
        let mut last = None;
        for _ in 0..2000 {
            for o in sim.step(&go) {
                if let Output::Odom(odom) = o {
                    last = Some(odom);
                }
            }
        }
        let s = sim.car();
        assert!(
            (s.x - 2.0).abs() < 1e-6 && s.y > 4.8,
            "facing north: ({}, {})",
            s.x,
            s.y
        );
        let odom = last.expect("odometry");
        assert!((odom.x - (s.y - 3.0)).abs() < 1e-6 && odom.y.abs() < 1e-6);
    }

    /// Drive a curve for `secs` s; return the truth's distance and the last odometry.
    fn drive_with_wheels(noise: SensorNoise, seed: u64, secs: usize) -> (f64, Odometry) {
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut s = settings();
        s.noise = noise;
        s.seed = seed;
        let mut sim = Simulator::new(s, World::flat(400.0), car, (0.0, 0.0, 0.0));
        let go = Command::Twist {
            speed: 1.0,
            yaw_rate: 0.1,
        };
        let mut last = None;
        let mut travelled = 0.0;
        for _ in 0..secs * 1000 {
            for o in sim.step(&go) {
                if let Output::Odom(odom) = o {
                    last = Some(odom);
                }
            }
            travelled += sim.car().speed.abs() * 0.001;
        }
        (travelled, last.expect("odometry"))
    }

    #[test]
    fn a_walker_crosses_and_the_world_meets_it_where_it_is() {
        use crate::scene::{Mesh, Ray};
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(settings(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let post = Mesh::cuboid(Vec3::new(0.5, 0.5, 1.8));
        let start = Pose::new(Vec3::new(10.0, -3.0, 0.9), Rot3::from_yaw(0.0));
        let walk = Velocity {
            x: 0.0,
            y: 1.5,
            yaw_rate: 0.0,
        };
        sim.place_model("walker", post, &start, walk);
        let ahead = Ray {
            origin: Vec3::new(0.0, 0.0, 1.0),
            direction: Vec3::new(1.0, 0.0, 0.0),
        };
        assert!(
            sim.world().scene.cast(&ahead, 50.0).is_none(),
            "not in the lane yet"
        );
        let still = Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        for _ in 0..2000 {
            sim.step(&still);
        }
        let (x, y, _) = sim.mover("walker").expect("it moves");
        assert!(
            (x - 10.0).abs() < 1e-9 && (y - 0.0).abs() < 1e-6,
            "at ({x}, {y})"
        );
        let hit = sim
            .world()
            .scene
            .cast(&ahead, 50.0)
            .expect("in the lane now");
        assert!((hit - 9.75).abs() < 1e-6, "its near face: {hit}");
        assert!(sim.remove_model("walker"));
        assert!(sim.mover("walker").is_none());
        assert!(sim.world().scene.cast(&ahead, 50.0).is_none());
    }

    #[test]
    fn a_still_model_is_placed_once_and_never_moves() {
        use crate::scene::Mesh;
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut sim = Simulator::new(settings(), World::flat(400.0), car, (0.0, 0.0, 0.0));
        let at = Pose::new(Vec3::new(5.0, 0.0, 0.5), Rot3::from_yaw(0.0));
        sim.place_model(
            "box",
            Mesh::cuboid(Vec3::new(1.0, 1.0, 1.0)),
            &at,
            Velocity::default(),
        );
        assert!(sim.mover("box").is_none());
    }

    #[test]
    fn slipping_wheels_read_too_far() {
        let slip = SensorNoise {
            wheel_slip: 0.05,
            ..SensorNoise::default()
        };
        let (_, truth) = drive_with_wheels(SensorNoise::default(), 1, 10);
        let (travelled, read) = drive_with_wheels(slip, 1, 10);
        assert!(
            read.speed > 1.04 && read.speed < 1.06,
            "speed {}",
            read.speed
        );
        let (dx, dy) = (read.x - truth.x, read.y - truth.y);
        let gap = (dx * dx + dy * dy).sqrt();
        // About 5 % of the way, give or take the turn's own error.
        assert!(
            gap > 0.03 * travelled && gap < 0.08 * travelled,
            "drift {gap} m"
        );
    }

    #[test]
    fn noisy_wheels_drift_the_same_way_for_the_same_seed() {
        let noisy = SensorNoise {
            wheel_speed: 0.1,
            ..SensorNoise::default()
        };
        let (_, truth) = drive_with_wheels(SensorNoise::default(), 1, 10);
        let (_, a) = drive_with_wheels(noisy, 7, 10);
        let (_, b) = drive_with_wheels(noisy, 7, 10);
        let (_, c) = drive_with_wheels(noisy, 8, 10);
        assert_eq!(a, b);
        assert_ne!(a, c);
        assert!(a != truth, "noise on, the odometry is not the truth");
    }

    #[test]
    fn wheels_standing_still_read_nothing() {
        let noisy = SensorNoise {
            wheel_speed: 0.1,
            wheel_slip: 0.05,
            ..SensorNoise::default()
        };
        let car = Box::new(TwistFollower::new(1.561, 0.5));
        let mut s = settings();
        s.noise = noisy;
        let mut sim = Simulator::new(s, World::flat(400.0), car, (0.0, 0.0, 0.0));
        let still = Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        };
        for _ in 0..1000 {
            for o in sim.step(&still) {
                if let Output::Odom(odom) = o {
                    assert_eq!((odom.x, odom.y, odom.speed), (0.0, 0.0, 0.0));
                }
            }
        }
    }

    #[test]
    fn ackermann_inner_wheel_turns_more() {
        let [left, right] = wheel_angles(0.3, 1.561, 0.75);
        assert!(left > 0.3 && right < 0.3 && right > 0.0);
    }
}

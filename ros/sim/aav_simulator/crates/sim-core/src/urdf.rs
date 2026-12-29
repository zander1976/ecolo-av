//! A robot's URDF, read for Ravensim (RavenBody step 7; physics and sensor parts, section 9):
//! its links' collision shapes (its body), its joints (where each link sits), its drive
//! wheels, and its Gazebo `<sensor>` blocks (IMU, GPS, lidar) with their noise.
//!
//! ```text
//!  robot.urdf ──▶ Urdf::parse ──▶ links, joints, sensors
//!                                   │
//!        Robot::from_urdf ◀─────────┘   the outline (sim::Body), the wheels (track, radius),
//!                                       each sensor's mount, rate and noise, ground at z = 0
//! ```
//!
//! Read with `roxmltree` (already the SDF reader's): a URDF is small XML, and a crate for it
//! would add its dependencies to every workspace that builds `sim-core` (the stands model
//! on the Orin among them). What is read:
//!
//! | URDF | Read as |
//! |---|---|
//! | `<link>` `<collision>` box, cylinder, sphere | the body's shapes (a mesh is skipped, with a warning) |
//! | `<link>` `<inertial><mass>` | the robot's mass |
//! | `<joint>` origin, parent, child, type, axis | each link's pose at rest (every joint at 0) |
//! | two `continuous` joints with an axis along y and a cylinder | the drive wheels: track, radius |
//! | `<gazebo reference=...><sensor type=...>` imu, navsat/gps, ray/gpu_ray/lidar/gpu_lidar | a sensor at that link: rate, noise |
//!
//! Gazebo's `<noise>` maps to ours as section 9 says: `stddev` is per reading, so its
//! density is `stddev / sqrt(rate)`; `bias_stddev` is the bias drawn once;
//! `dynamic_bias_stddev` and `dynamic_bias_correlation_time` the Gauss-Markov bias.
//! `Settings` holds one sensor of each kind: a second is refused, with a message.

use std::collections::BTreeMap;
use std::fmt;

use roxmltree::{Document, Node};

use crate::lidar::LidarSpec;
use crate::math::{Pose, Vec3};
use crate::sensors::imu::{AxisNoise, ImuComponent, ImuModel};
use crate::sensors::{Components, NoiseProfile};
use crate::sim::{Body, Geometry, Mounts, Settings};

/// A URDF that can't be used, in words.
#[derive(Debug, Clone, PartialEq)]
pub enum UrdfError {
    /// Not XML, or no `<robot>`.
    NotUrdf(String),
    /// A number that isn't one (the element, the text).
    Number(String, String),
    /// A joint names a link that isn't there.
    NoLink(String),
    /// No link is every other's ancestor, or one has two parents.
    Tree(String),
    /// Two sensors of one kind (`Settings` holds one of each).
    TwoSensors(SensorKind, String, String),
    /// A shape with no size, or a negative one.
    Shape(String),
}

impl fmt::Display for UrdfError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            UrdfError::NotUrdf(why) => write!(f, "not a URDF: {why}"),
            UrdfError::Number(what, text) => write!(f, "{what}: {text:?} is not a number"),
            UrdfError::NoLink(name) => write!(f, "a joint names link {name:?}, which isn't there"),
            UrdfError::Tree(why) => write!(f, "the links are not one tree: {why}"),
            UrdfError::TwoSensors(kind, a, b) => write!(
                f,
                "two {kind} sensors ({a}, {b}): Ravensim holds one of each kind; take one out"
            ),
            UrdfError::Shape(why) => write!(f, "a shape: {why}"),
        }
    }
}

impl std::error::Error for UrdfError {}

/// A collision shape, in its link's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// x, y, z sizes (m).
    Box(Vec3),
    /// Along its z axis (m).
    Cylinder {
        /// m.
        radius: f64,
        /// m.
        length: f64,
    },
    /// m.
    Sphere(f64),
}

impl Shape {
    /// The shape's half sizes along its own x, y, z.
    fn half(&self) -> Vec3 {
        match *self {
            Shape::Box(size) => size * 0.5,
            Shape::Cylinder { radius, length } => Vec3::new(radius, radius, length / 2.0),
            Shape::Sphere(r) => Vec3::new(r, r, r),
        }
    }
}

/// One link.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Link {
    /// Its name.
    pub name: String,
    /// Its collision shapes and where each sits in the link.
    pub collisions: Vec<(Shape, Pose)>,
    /// kg, if given.
    pub mass: Option<f64>,
    /// kg m²: `<inertia>`'s ixx, iyy, izz, if given (the rest is left out).
    pub inertia: Option<Vec3>,
}

/// How a joint moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointKind {
    /// Doesn't.
    Fixed,
    /// Turns without end (a wheel).
    Continuous,
    /// Turns between limits.
    Revolute,
    /// Slides.
    Prismatic,
    /// Anything else (floating, planar): read at rest.
    Other,
}

/// One joint.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    /// Its name.
    pub name: String,
    /// How it moves.
    pub kind: JointKind,
    /// The parent link.
    pub parent: String,
    /// The child link.
    pub child: String,
    /// The child's frame in the parent's, at rest.
    pub origin: Pose,
    /// The axis it moves about, in the child's frame.
    pub axis: Vec3,
}

/// A sensor's kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SensorKind {
    /// Turn rates and accelerations.
    Imu,
    /// A satellite fix.
    Gps,
    /// A scanning range finder.
    Lidar,
}

impl fmt::Display for SensorKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            SensorKind::Imu => "imu",
            SensorKind::Gps => "gps",
            SensorKind::Lidar => "lidar",
        })
    }
}

/// Gazebo's `<noise>`: what we read of it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GazeboNoise {
    /// Per reading.
    pub stddev: f64,
    /// The bias drawn once, 1 sigma.
    pub bias_stddev: f64,
    /// The Gauss-Markov bias's sigma.
    pub dynamic_bias_stddev: f64,
    /// Its correlation time, s.
    pub dynamic_bias_correlation_time: f64,
}

impl GazeboNoise {
    /// Ours: white as a density at `rate` Hz, the bias drawn once, the Gauss-Markov bias.
    #[must_use]
    pub fn axis(&self, rate: f64) -> AxisNoise {
        AxisNoise {
            white: self.stddev / rate.max(1e-9).sqrt(),
            bias_walk: 0.0,
            bias_start: self.bias_stddev,
            bias_gm_sigma: self.dynamic_bias_stddev,
            bias_gm_tau: self.dynamic_bias_correlation_time,
        }
    }
}

/// A Gazebo sensor block on a link.
#[derive(Debug, Clone, PartialEq)]
pub struct Sensor {
    /// The sensor's name.
    pub name: String,
    /// Its kind.
    pub kind: SensorKind,
    /// The link it sits on.
    pub link: String,
    /// Hz (`<update_rate>`; 10 when not given).
    pub rate: f64,
    /// The gyro's noise (an IMU), or the range's (a lidar), or the fix's (a GPS).
    pub noise: GazeboNoise,
    /// The accelerometer's noise (an IMU only).
    pub accel_noise: GazeboNoise,
    /// A lidar's pattern and range, from its `<scan>` and `<range>`.
    pub lidar: Option<LidarSpec>,
}

/// A URDF, read.
#[derive(Debug, Clone, PartialEq)]
pub struct Urdf {
    /// `<robot name=...>`.
    pub name: String,
    /// Every link, in the file's order.
    pub links: Vec<Link>,
    /// Every joint, in the file's order.
    pub joints: Vec<Joint>,
    /// The Gazebo sensors, one of each kind at most.
    pub sensors: Vec<Sensor>,
    /// What was skipped, in words.
    pub warnings: Vec<String>,
}

fn number(node: Node<'_, '_>, attribute: &str, default: f64) -> Result<f64, UrdfError> {
    match node.attribute(attribute) {
        None => Ok(default),
        Some(text) => text.trim().parse().map_err(|_| {
            UrdfError::Number(
                format!("{} {attribute}", node.tag_name().name()),
                text.into(),
            )
        }),
    }
}

fn numbers(text: &str, what: &str) -> Result<Vec<f64>, UrdfError> {
    text.split_whitespace()
        .map(|t| {
            t.parse()
                .map_err(|_| UrdfError::Number(what.into(), text.into()))
        })
        .collect()
}

fn three(text: Option<&str>, what: &str, default: [f64; 3]) -> Result<[f64; 3], UrdfError> {
    match text {
        None => Ok(default),
        Some(text) => numbers(text, what)?
            .try_into()
            .map_err(|_| UrdfError::Number(what.into(), text.into())),
    }
}

fn child<'a, 'i>(node: Node<'a, 'i>, name: &str) -> Option<Node<'a, 'i>> {
    node.children().find(|n| n.has_tag_name(name))
}

fn origin(node: Node<'_, '_>) -> Result<Pose, UrdfError> {
    match child(node, "origin") {
        None => Ok(Pose::IDENTITY),
        Some(o) => Ok(Pose::from_xyz_rpy(
            three(o.attribute("xyz"), "origin xyz", [0.0; 3])?,
            three(o.attribute("rpy"), "origin rpy", [0.0; 3])?,
        )),
    }
}

fn text_number(node: Option<Node<'_, '_>>, what: &str, default: f64) -> Result<f64, UrdfError> {
    match node.and_then(|n| n.text()) {
        None => Ok(default),
        Some(t) => t
            .trim()
            .parse()
            .map_err(|_| UrdfError::Number(what.into(), t.into())),
    }
}

fn shape(geometry: Node<'_, '_>, link: &str) -> Result<Option<Shape>, UrdfError> {
    let positive = |v: f64, what: &str| {
        if v > 0.0 {
            Ok(v)
        } else {
            Err(UrdfError::Shape(format!("{link}: {what} {v}")))
        }
    };
    let Some(kind) = geometry.children().find(Node::is_element) else {
        return Ok(None);
    };
    Ok(match kind.tag_name().name() {
        "box" => {
            let [x, y, z] = three(kind.attribute("size"), "box size", [0.0; 3])?;
            Some(Shape::Box(Vec3::new(
                positive(x, "box x")?,
                positive(y, "box y")?,
                positive(z, "box z")?,
            )))
        }
        "cylinder" => Some(Shape::Cylinder {
            radius: positive(number(kind, "radius", 0.0)?, "cylinder radius")?,
            length: positive(number(kind, "length", 0.0)?, "cylinder length")?,
        }),
        "sphere" => Some(Shape::Sphere(positive(
            number(kind, "radius", 0.0)?,
            "sphere radius",
        )?)),
        _ => None,
    })
}

fn noise(node: Option<Node<'_, '_>>) -> Result<GazeboNoise, UrdfError> {
    let Some(n) = node.and_then(|n| n.descendants().find(|d| d.has_tag_name("noise"))) else {
        return Ok(GazeboNoise::default());
    };
    let value = |name: &str| text_number(child(n, name), name, 0.0);
    Ok(GazeboNoise {
        stddev: value("stddev")?,
        bias_stddev: value("bias_stddev")?,
        dynamic_bias_stddev: value("dynamic_bias_stddev")?,
        dynamic_bias_correlation_time: value("dynamic_bias_correlation_time")?,
    })
}

fn lidar_spec(sensor: Node<'_, '_>, rate: f64) -> Result<LidarSpec, UrdfError> {
    let block = sensor
        .children()
        .find(|n| n.has_tag_name("lidar") || n.has_tag_name("ray"));
    let scan = block.and_then(|b| child(b, "scan"));
    let axis = |name: &str, default: (usize, f64, f64)| -> Result<(usize, f64, f64), UrdfError> {
        let Some(a) = scan.and_then(|s| child(s, name)) else {
            return Ok(default);
        };
        let samples = text_number(child(a, "samples"), "samples", default.0 as f64)?;
        Ok((
            samples.max(1.0) as usize,
            text_number(child(a, "min_angle"), "min_angle", default.1)?,
            text_number(child(a, "max_angle"), "max_angle", default.2)?,
        ))
    };
    let (h_samples, h_min, h_max) = axis(
        "horizontal",
        (360, -std::f64::consts::PI, std::f64::consts::PI),
    )?;
    let (v_samples, v_min, v_max) = axis("vertical", (1, 0.0, 0.0))?;
    let range = block.and_then(|b| child(b, "range"));
    Ok(LidarSpec {
        h_samples,
        h_min,
        h_max,
        v_samples,
        v_min,
        v_max,
        range_min: text_number(range.and_then(|r| child(r, "min")), "range min", 0.1)?,
        range_max: text_number(range.and_then(|r| child(r, "max")), "range max", 30.0)?,
        noise: noise(block)?.stddev,
        rate,
        dropout: None,
    })
}

impl Urdf {
    /// Read a URDF's text.
    ///
    /// # Errors
    ///
    /// [`UrdfError`] if it isn't a URDF, a number isn't one, or it has two sensors of one kind.
    pub fn parse(text: &str) -> Result<Urdf, UrdfError> {
        let doc = Document::parse(text).map_err(|e| UrdfError::NotUrdf(e.to_string()))?;
        let robot = doc.root_element();
        if !robot.has_tag_name("robot") {
            return Err(UrdfError::NotUrdf("no <robot>".into()));
        }
        let mut warnings = Vec::new();
        let mut links = Vec::new();
        for l in robot.children().filter(|n| n.has_tag_name("link")) {
            let name = l.attribute("name").unwrap_or_default().to_owned();
            let mut collisions = Vec::new();
            for c in l.children().filter(|n| n.has_tag_name("collision")) {
                let Some(g) = child(c, "geometry") else {
                    continue;
                };
                match shape(g, &name)? {
                    Some(s) => collisions.push((s, origin(c)?)),
                    None => warnings.push(format!(
                        "{name}: a collision shape that isn't a box, cylinder or sphere \
                         (a mesh): left out of the body"
                    )),
                }
            }
            let mass = match child(l, "inertial").and_then(|i| child(i, "mass")) {
                Some(m) => Some(number(m, "value", 0.0)?),
                None => None,
            };
            let inertia = match child(l, "inertial").and_then(|i| child(i, "inertia")) {
                Some(i) => Some(Vec3::new(
                    number(i, "ixx", 0.0)?,
                    number(i, "iyy", 0.0)?,
                    number(i, "izz", 0.0)?,
                )),
                None => None,
            };
            links.push(Link {
                name,
                collisions,
                mass,
                inertia,
            });
        }
        let mut joints = Vec::new();
        for j in robot.children().filter(|n| n.has_tag_name("joint")) {
            let link = |tag: &str| {
                child(j, tag)
                    .and_then(|n| n.attribute("link"))
                    .unwrap_or_default()
                    .to_owned()
            };
            let kind = match j.attribute("type").unwrap_or_default() {
                "fixed" => JointKind::Fixed,
                "continuous" => JointKind::Continuous,
                "revolute" => JointKind::Revolute,
                "prismatic" => JointKind::Prismatic,
                _ => JointKind::Other,
            };
            let [ax, ay, az] = three(
                child(j, "axis").and_then(|a| a.attribute("xyz")),
                "axis xyz",
                [1.0, 0.0, 0.0],
            )?;
            joints.push(Joint {
                name: j.attribute("name").unwrap_or_default().to_owned(),
                kind,
                parent: link("parent"),
                child: link("child"),
                origin: origin(j)?,
                axis: Vec3::new(ax, ay, az),
            });
        }
        for j in &joints {
            for name in [&j.parent, &j.child] {
                if !links.iter().any(|l| &l.name == name) {
                    return Err(UrdfError::NoLink(name.clone()));
                }
            }
        }
        let mut sensors: Vec<Sensor> = Vec::new();
        for g in robot.children().filter(|n| n.has_tag_name("gazebo")) {
            let link = g.attribute("reference").unwrap_or_default().to_owned();
            for s in g.children().filter(|n| n.has_tag_name("sensor")) {
                let kind = match s.attribute("type").unwrap_or_default() {
                    "imu" => SensorKind::Imu,
                    "navsat" | "gps" => SensorKind::Gps,
                    "ray" | "gpu_ray" | "lidar" | "gpu_lidar" => SensorKind::Lidar,
                    other => {
                        warnings.push(format!("{link}: a {other} sensor: not read"));
                        continue;
                    }
                };
                let name = s.attribute("name").unwrap_or_default().to_owned();
                if let Some(first) = sensors.iter().find(|o| o.kind == kind) {
                    return Err(UrdfError::TwoSensors(kind, first.name.clone(), name));
                }
                let rate = text_number(child(s, "update_rate"), "update_rate", 10.0)?;
                let imu = s.children().find(|n| n.has_tag_name("imu"));
                let (noise_of, accel_noise) = match kind {
                    SensorKind::Imu => (
                        noise(imu.and_then(|i| child(i, "angular_velocity")))?,
                        noise(imu.and_then(|i| child(i, "linear_acceleration")))?,
                    ),
                    SensorKind::Lidar => (GazeboNoise::default(), GazeboNoise::default()),
                    SensorKind::Gps => (noise(Some(s))?, GazeboNoise::default()),
                };
                let lidar = match kind {
                    SensorKind::Lidar => Some(lidar_spec(s, rate)?),
                    _ => None,
                };
                let noise = match &lidar {
                    Some(spec) => GazeboNoise {
                        stddev: spec.noise,
                        ..GazeboNoise::default()
                    },
                    None => noise_of,
                };
                if !links.iter().any(|l| l.name == link) {
                    return Err(UrdfError::NoLink(link));
                }
                sensors.push(Sensor {
                    name,
                    kind,
                    link: link.clone(),
                    rate,
                    noise,
                    accel_noise,
                    lidar,
                });
            }
        }
        Ok(Urdf {
            name: robot.attribute("name").unwrap_or_default().to_owned(),
            links,
            joints,
            sensors,
            warnings,
        })
    }

    /// The root link: the one that is no joint's child.
    ///
    /// # Errors
    ///
    /// [`UrdfError::Tree`] unless exactly one link is.
    pub fn root(&self) -> Result<&str, UrdfError> {
        let roots: Vec<&str> = self
            .links
            .iter()
            .map(|l| l.name.as_str())
            .filter(|n| !self.joints.iter().any(|j| j.child == *n))
            .collect();
        match roots.as_slice() {
            [one] => Ok(one),
            [] => Err(UrdfError::Tree("every link has a parent".into())),
            many => Err(UrdfError::Tree(format!(
                "{} roots: {}",
                many.len(),
                many.join(", ")
            ))),
        }
    }

    /// Each link's pose in the root link's frame, every joint at rest.
    ///
    /// # Errors
    ///
    /// [`UrdfError::Tree`] unless the links make one tree.
    pub fn poses(&self) -> Result<BTreeMap<String, Pose>, UrdfError> {
        let root = self.root()?;
        let mut poses = BTreeMap::from([(root.to_owned(), Pose::IDENTITY)]);
        // Each pass places the children of what is placed; a tree needs at most one pass
        // a link.
        for _ in 0..self.links.len() {
            for j in &self.joints {
                if poses.contains_key(&j.child) {
                    continue;
                }
                if let Some(parent) = poses.get(&j.parent).copied() {
                    poses.insert(j.child.clone(), parent.then(&j.origin));
                }
            }
        }
        if poses.len() != self.links.len() {
            return Err(UrdfError::Tree(format!(
                "{} of {} links reach the root",
                poses.len(),
                self.links.len()
            )));
        }
        Ok(poses)
    }
}

/// The drive wheels: two wheels turning about the robot's y axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheels {
    /// m between the two wheels' middles.
    pub track: f64,
    /// m.
    pub radius: f64,
    /// m: the axle's x, in the root's frame.
    pub axle_x: f64,
}

/// A robot as Ravensim moves it: its body and sensors in `base_link`, the ground at z = 0.
#[derive(Debug, Clone, PartialEq)]
pub struct Robot {
    /// Its name.
    pub name: String,
    /// Its outline, for hitting things.
    pub body: Body,
    /// The drive wheels, if it has two.
    pub wheels: Option<Wheels>,
    /// kg: every link's mass added up.
    pub mass: f64,
    /// Each sensor and its mount in `base_link`.
    pub sensors: Vec<(Sensor, Pose)>,
    /// m: from the root link down to the ground (the lowest shape's bottom).
    pub root_height: f64,
    /// The root link's name: the TF tree's top, `root_height` over `base_link`'s ground.
    pub root: String,
    /// The drive wheels' joint names, left then right (two wheels only).
    pub wheel_joints: Option<[String; 2]>,
    /// kg m²: how hard it is to turn about x, y and z through its middle of mass, every
    /// link's own and its distance from there; `None` unless every link with a mass says.
    pub inertia: Option<Vec3>,
    /// m, in the root link: where its upright rotors are (joints that turn about z without
    /// end).
    pub rotors: Vec<Vec3>,
}

/// kg m²: the whole body's, about its middle of mass, each link's mass at `place` (the
/// links' own turns are left out: a drone's rotors and body are level).
fn inertia(urdf: &Urdf, place: impl Fn(&str) -> Vec3) -> Option<Vec3> {
    let heavy: Vec<(f64, Vec3, Vec3)> = urdf
        .links
        .iter()
        .filter_map(|l| Some((l.mass.filter(|m| *m > 0.0)?, l)))
        .map(|(m, l)| Some((m, place(&l.name), l.inertia?)))
        .collect::<Option<_>>()?;
    let mass: f64 = heavy.iter().map(|(m, ..)| m).sum();
    if mass <= 0.0 {
        return None;
    }
    let middle = heavy
        .iter()
        .fold(Vec3::ZERO, |sum, (m, at, _)| sum + *at * (m / mass));
    let whole = heavy.iter().fold(Vec3::ZERO, |sum, (m, at, own)| {
        let d = *at - middle;
        let (xx, yy, zz) = (d.x * d.x, d.y * d.y, d.z * d.z);
        sum + *own + Vec3::new(yy + zz, xx + zz, xx + yy) * *m
    });
    (whole.x > 0.0 && whole.y > 0.0 && whole.z > 0.0).then_some(whole)
}

impl Robot {
    /// The robot of a URDF: `base_link` on the ground under the root link's origin
    /// (REP-105's base_footprint), x forward.
    ///
    /// # Errors
    ///
    /// [`UrdfError`] if the links aren't one tree or no shape gives the body a size.
    pub fn from_urdf(urdf: &Urdf) -> Result<Robot, UrdfError> {
        let poses = urdf.poses()?;
        let (mut low, mut high) = (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        );
        for link in &urdf.links {
            let at = poses.get(&link.name).copied().unwrap_or(Pose::IDENTITY);
            for (shape, local) in &link.collisions {
                let pose = at.then(local);
                let h = shape.half();
                for sx in [-1.0, 1.0] {
                    for sy in [-1.0, 1.0] {
                        for sz in [-1.0, 1.0] {
                            let p = pose.apply(Vec3::new(sx * h.x, sy * h.y, sz * h.z));
                            low = low.min(p);
                            high = high.max(p);
                        }
                    }
                }
            }
        }
        if low.x > high.x {
            return Err(UrdfError::Shape(format!(
                "{}: no box, cylinder or sphere to give it a body",
                urdf.name
            )));
        }
        // The ground is under the lowest shape: base_link sits there.
        let ground = Pose::new(Vec3::new(0.0, 0.0, -low.z), crate::math::Rot3::IDENTITY);
        let wheels = urdf
            .joints
            .iter()
            .filter(|j| j.kind == JointKind::Continuous && j.axis.y.abs() > 0.9)
            .filter_map(|j| {
                let at = poses.get(&j.child)?;
                let radius = urdf
                    .links
                    .iter()
                    .find(|l| l.name == j.child)?
                    .collisions
                    .iter()
                    .find_map(|(s, _)| match *s {
                        Shape::Cylinder { radius, .. } | Shape::Sphere(radius) => Some(radius),
                        Shape::Box(_) => None,
                    })?;
                Some((at.position, radius, j.name.clone()))
            })
            .collect::<Vec<_>>();
        let (wheels, wheel_joints) = match wheels.as_slice() {
            [(a, r, na), (b, _, nb)] => {
                let (left, right) = if a.y >= b.y { (na, nb) } else { (nb, na) };
                (
                    Some(Wheels {
                        track: (a.y - b.y).abs(),
                        radius: *r,
                        axle_x: (a.x + b.x) / 2.0,
                    }),
                    Some([left.clone(), right.clone()]),
                )
            }
            _ => (None, None),
        };
        let sensors = urdf
            .sensors
            .iter()
            .map(|s| {
                let at = poses.get(&s.link).copied().unwrap_or(Pose::IDENTITY);
                (s.clone(), ground.then(&at))
            })
            .collect();
        Ok(Robot {
            name: urdf.name.clone(),
            body: Body {
                length: high.x - low.x,
                width: high.y - low.y,
                rear_overhang: -low.x,
                height: high.z - low.z,
            },
            wheels,
            mass: urdf.links.iter().filter_map(|l| l.mass).sum(),
            sensors,
            root_height: -low.z,
            root: urdf.root()?.to_owned(),
            wheel_joints,
            inertia: inertia(urdf, |link| {
                poses.get(link).copied().unwrap_or(Pose::IDENTITY).position
            }),
            rotors: urdf
                .joints
                .iter()
                .filter(|j| j.kind == JointKind::Continuous && j.axis.z.abs() > 0.9)
                .filter_map(|j| Some(poses.get(&j.child)?.position))
                .collect(),
        })
    }

    /// The mount of its sensor of `kind`, if it has one.
    #[must_use]
    pub fn mount(&self, kind: SensorKind) -> Option<Pose> {
        self.sensors
            .iter()
            .find(|(s, _)| s.kind == kind)
            .map(|(_, p)| *p)
    }

    /// Its sensor of `kind`, if it has one.
    #[must_use]
    pub fn sensor(&self, kind: SensorKind) -> Option<&Sensor> {
        self.sensors.iter().map(|(s, _)| s).find(|s| s.kind == kind)
    }

    /// Ravensim's settings for this robot, from `base` (the node's): its wheels, body and
    /// sensor mounts; its lidar's pattern (none without one); its IMU's noise from the URDF
    /// (`measured`: the URDF's `<noise>` is its own model), a perfect GPS; no radar.
    #[must_use]
    pub fn settings(&self, base: &Settings, seed: u64) -> Settings {
        let (track, radius) = self
            .wheels
            .map_or((self.body.width, 0.1), |w| (w.track, w.radius));
        let mount = |kind| self.mount(kind).unwrap_or(Pose::IDENTITY);
        let imu = self.sensor(SensorKind::Imu);
        Settings {
            geometry: Geometry {
                // The ground is felt from base_link to the body's front.
                wheelbase: (self.body.length - self.body.rear_overhang).max(0.1),
                track,
                wheel_radius: radius,
            },
            mounts: Mounts {
                imu: mount(SensorKind::Imu),
                gps: mount(SensorKind::Gps),
                lidar: mount(SensorKind::Lidar),
                radar: Pose::IDENTITY,
            },
            profile: NoiseProfile::Measured,
            components: Components {
                imu: ImuComponent {
                    model: self.imu_model().unwrap_or_default(),
                    rate: imu.map_or(50.0, |s| s.rate),
                    seed,
                },
                ..Components::default()
            },
            lidar: self.sensor(SensorKind::Lidar).and_then(|s| s.lidar),
            radar: None,
            body: Some(self.body),
            ..base.clone()
        }
    }

    /// Its IMU's noise as our model (Gazebo's `<noise>` mapped, section 9), if it has one.
    #[must_use]
    pub fn imu_model(&self) -> Option<ImuModel> {
        self.sensor(SensorKind::Imu).map(|s| ImuModel {
            gyro: s.noise.axis(s.rate),
            accel: s.accel_noise.axis(s.rate),
            mount_error: Pose::IDENTITY,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A two-wheeled robot: a 0.6 x 0.4 x 0.2 m box on two 0.1 m wheels and a caster, a
    /// lidar on top, an IMU inside.
    pub(crate) const ROVER: &str = r#"<?xml version="1.0"?>
<robot name="rover">
  <link name="base_link">
    <inertial><mass value="8.0"/></inertial>
    <collision><origin xyz="0 0 0.05"/><geometry><box size="0.6 0.4 0.2"/></geometry></collision>
  </link>
  <link name="left_wheel">
    <inertial><mass value="0.5"/></inertial>
    <collision><origin rpy="1.5707963267948966 0 0"/><geometry><cylinder radius="0.1" length="0.05"/></geometry></collision>
  </link>
  <link name="right_wheel">
    <inertial><mass value="0.5"/></inertial>
    <collision><origin rpy="1.5707963267948966 0 0"/><geometry><cylinder radius="0.1" length="0.05"/></geometry></collision>
  </link>
  <link name="caster"><collision><geometry><sphere radius="0.05"/></geometry></collision></link>
  <link name="lidar_link"><collision><geometry><cylinder radius="0.04" length="0.05"/></geometry></collision></link>
  <link name="imu_link"/>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel"/>
    <origin xyz="0 0.225 0"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel"/>
    <origin xyz="0 -0.225 0"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="caster_joint" type="fixed">
    <parent link="base_link"/><child link="caster"/><origin xyz="-0.25 0 -0.05"/>
  </joint>
  <joint name="lidar_joint" type="fixed">
    <parent link="base_link"/><child link="lidar_link"/><origin xyz="0.1 0 0.175"/>
  </joint>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/><child link="imu_link"/><origin xyz="0 0 0.05"/>
  </joint>
  <gazebo reference="lidar_link">
    <sensor type="gpu_lidar" name="lidar">
      <update_rate>10</update_rate>
      <lidar>
        <scan><horizontal><samples>360</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
        <range><min>0.12</min><max>12.0</max></range>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
      </lidar>
    </sensor>
  </gazebo>
  <gazebo reference="imu_link">
    <sensor type="imu" name="imu">
      <update_rate>100</update_rate>
      <imu>
        <angular_velocity><x><noise type="gaussian"><stddev>0.002</stddev><bias_stddev>0.001</bias_stddev></noise></x></angular_velocity>
        <linear_acceleration><x><noise type="gaussian"><stddev>0.02</stddev><dynamic_bias_stddev>0.01</dynamic_bias_stddev><dynamic_bias_correlation_time>300</dynamic_bias_correlation_time></noise></x></linear_acceleration>
      </imu>
    </sensor>
  </gazebo>
</robot>"#;

    #[test]
    fn a_two_wheeled_robot_reads() {
        let urdf = Urdf::parse(ROVER).expect("reads");
        assert_eq!(
            (urdf.name.as_str(), urdf.links.len(), urdf.joints.len()),
            ("rover", 6, 5)
        );
        assert_eq!(urdf.root(), Ok("base_link"));
        let robot = Robot::from_urdf(&urdf).expect("a robot");
        // The wheels and the caster reach 0.1 m below the root: the ground.
        assert!(
            (robot.root_height - 0.1).abs() < 1e-9,
            "{}",
            robot.root_height
        );
        let w = robot.wheels.expect("two wheels");
        assert!((w.track - 0.45).abs() < 1e-6 && (w.radius - 0.1).abs() < 1e-9);
        assert!((robot.body.length - 0.6).abs() < 1e-9);
        assert!((robot.body.rear_overhang - 0.3).abs() < 1e-9);
        assert!(
            (robot.body.height - 0.3).abs() < 1e-3,
            "{}",
            robot.body.height
        );
        assert!((robot.mass - 9.0).abs() < 1e-9);
    }

    #[test]
    fn its_sensors_sit_where_the_joints_put_them_over_the_ground() {
        let robot = Robot::from_urdf(&Urdf::parse(ROVER).expect("reads")).expect("a robot");
        let lidar = robot.mount(SensorKind::Lidar).expect("a lidar");
        assert!((lidar.position.x - 0.1).abs() < 1e-9);
        assert!(
            (lidar.position.z - 0.275).abs() < 1e-9,
            "{:?}",
            lidar.position
        );
        let spec = robot
            .sensor(SensorKind::Lidar)
            .and_then(|s| s.lidar)
            .expect("a spec");
        assert_eq!((spec.h_samples, spec.v_samples), (360, 1));
        assert_eq!(
            (spec.range_min, spec.range_max, spec.noise),
            (0.12, 12.0, 0.01)
        );
        assert_eq!(robot.mount(SensorKind::Gps), None);
    }

    #[test]
    fn gazebos_noise_becomes_ours() {
        let robot = Robot::from_urdf(&Urdf::parse(ROVER).expect("reads")).expect("a robot");
        let imu = robot.imu_model().expect("an IMU");
        // stddev a reading at 100 Hz is a density of stddev / 10.
        assert!((imu.gyro.white - 0.0002).abs() < 1e-12);
        assert_eq!(imu.gyro.bias_start, 0.001);
        assert!((imu.accel.white - 0.002).abs() < 1e-12);
        assert_eq!(
            (imu.accel.bias_gm_sigma, imu.accel.bias_gm_tau),
            (0.01, 300.0)
        );
    }

    #[test]
    fn two_sensors_of_a_kind_are_refused_with_a_message() {
        let two = ROVER.replace(
            "</robot>",
            r#"<gazebo reference="base_link"><sensor type="ray" name="front"/></gazebo></robot>"#,
        );
        let err = Urdf::parse(&two).expect_err("two lidars");
        assert_eq!(
            err,
            UrdfError::TwoSensors(SensorKind::Lidar, "lidar".into(), "front".into())
        );
        assert!(err.to_string().contains("one of each kind"));
    }

    #[test]
    fn a_bad_urdf_is_refused() {
        assert!(matches!(Urdf::parse("<sdf/>"), Err(UrdfError::NotUrdf(_))));
        let orphan = ROVER.replace(r#"<child link="caster"/>"#, r#"<child link="nowhere"/>"#);
        assert_eq!(
            Urdf::parse(&orphan),
            Err(UrdfError::NoLink("nowhere".into()))
        );
        let bad = ROVER.replace(r#"radius="0.05""#, r#"radius="wide""#);
        assert!(matches!(Urdf::parse(&bad), Err(UrdfError::Number(..))));
        let mesh = ROVER.replace(
            r#"<sphere radius="0.05"/>"#,
            r#"<mesh filename="caster.stl"/>"#,
        );
        let urdf = Urdf::parse(&mesh).expect("reads, the mesh left out");
        assert_eq!(urdf.warnings.len(), 1);
    }
}

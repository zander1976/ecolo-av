//! `--demo --face campus`: pretend news for the campus face, with no ROS and no car.
//!
//! The car drives up University Drive. Scenes ([`Scene`]), one after the other, or the one
//! `--scene` names again and again:
//!
//! | Scene | What happens |
//! |---|---|
//! | `drive` | the navigator drives, the road clear, a stop sign far ahead |
//! | `person` | a person stands on the road: the car slows, stops, waits, they walk off |
//! | `estop` | the e-stop comes on while driving |
//! | `silent` | every topic goes quiet after a second |
//! | `parked` | the car stands, all well: the little robot (only when asked for) |
//!
//! The e-stop button stops the pretend car in any scene; a pretend laptop clears it 10 s
//! later. Nothing here is news about a real car.

use std::{
    str::FromStr,
    time::{Duration, Instant},
};

use hud_core::{
    ahead::{Body, Road, Summary},
    behaviour::Report,
    estop::EstopButton,
    gps::{Fix, RawFix},
    state::{Battery, EstopReport, Update},
    things::Thing,
    units::{Fraction, MetresPerSecond, Radians},
    vehicle::{Faults, Mode, VehicleStatus},
};
use map_core::{
    car::CarShape,
    debug::MuxReport,
    geom::{Point, Pose},
    route::Route,
    state::{self as map, Car},
};

use crate::source::DataSource;

/// The right lane of University Drive, from our lane map.
const ROAD: [(f64, f64); 10] = [
    (141.5, -192.4),
    (106.5, -110.1),
    (68.1, -18.2),
    (60.6, 4.1),
    (53.0, 33.5),
    (46.8, 65.5),
    (33.8, 148.7),
    (17.1, 250.3),
    (17.8, 264.4),
    (17.1, 275.3),
];
/// Where along it each scene begins, metres.
const START_M: f64 = 205.0;
const CRUISE: f64 = 0.9;
/// The pretend brake, m/s^2.
const BRAKE: f64 = 0.15;
const HARD_BRAKE: f64 = 1.5;
/// The person stands this far up the road when the scene begins, and this far to the left.
const PERSON_M: f64 = 12.0;
const PERSON_LEFT_M: f64 = 0.7;
/// Room the car leaves before them, metres.
const BEFORE_PERSON_M: f64 = 1.5;
/// How long the car waits before they walk off.
const WAIT: Duration = Duration::from_secs(5);
/// The stop sign of the `drive` scene, metres up the road.
const SIGN_M: f64 = 42.0;
const ESTOP_HOLD: Duration = Duration::from_secs(10);
const TICK: Duration = Duration::from_millis(50);

/// One of the demo's scenes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scene {
    /// Just driving.
    Drive,
    /// Slowing for a person.
    Person,
    /// Stopped by the e-stop.
    EStop,
    /// No news at all.
    Silent,
    /// Standing, all well: where the little robot shows. Not in the round of scenes.
    Parked,
}

impl Scene {
    const ALL: [(&'static str, Self); 5] = [
        ("drive", Self::Drive),
        ("person", Self::Person),
        ("estop", Self::EStop),
        ("silent", Self::Silent),
        ("parked", Self::Parked),
    ];

    fn lasts(self) -> Duration {
        Duration::from_secs(match self {
            Self::Drive => 12,
            Self::Person => 24,
            Self::EStop => 9,
            Self::Silent => 8,
            Self::Parked => 3600,
        })
    }

    /// The car's speed as the scene begins.
    fn speed(self) -> f64 {
        if self == Self::Parked {
            0.0
        } else {
            CRUISE
        }
    }

    fn next(self) -> Self {
        match self {
            Self::Drive => Self::Person,
            Self::Person => Self::EStop,
            Self::EStop => Self::Silent,
            Self::Silent | Self::Parked => Self::Drive,
        }
    }
}

impl FromStr for Scene {
    type Err = anyhow::Error;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|(name, _)| *name == s)
            .map(|(_, scene)| scene)
            .ok_or_else(|| {
                anyhow::anyhow!("--scene: drive, person, estop, silent or parked, not {s:?}")
            })
    }
}

/// The demo source.
pub struct FaceDemo {
    scene: Scene,
    /// The scene to play again and again.
    only: Option<Scene>,
    since: Instant,
    last: Instant,
    /// How far up the road the car is (its rear axle), and how fast.
    along: f64,
    speed: f64,
    /// When the car came to a stand before the person.
    stood: Option<Instant>,
    button: EstopButton,
    pressed: Option<Instant>,
    map_news: Vec<map::Update>,
}

impl FaceDemo {
    /// A demo that starts now: every scene in turn, or only one.
    pub fn new(now: Instant, only: Option<Scene>) -> Self {
        let scene = only.unwrap_or(Scene::Drive);
        Self {
            scene,
            only,
            since: now,
            last: now.checked_sub(TICK).unwrap_or(now),
            along: START_M,
            speed: scene.speed(),
            stood: None,
            button: EstopButton::default(),
            pressed: None,
            map_news: Vec::new(),
        }
    }

    fn in_scene(&self, now: Instant) -> Duration {
        now.saturating_duration_since(self.since)
    }

    /// Where the person's scene stops the rear axle.
    fn stop_at() -> f64 {
        START_M + PERSON_M - front() - BEFORE_PERSON_M
    }

    /// Has the person walked off?
    fn cleared(&self, now: Instant) -> bool {
        self.stood
            .is_some_and(|at| now.saturating_duration_since(at) > WAIT)
    }

    fn step(&mut self, now: Instant) {
        let dt = now.saturating_duration_since(self.last).as_secs_f64();
        self.last = now;
        if self.in_scene(now) > self.scene.lasts() {
            self.scene = self.only.unwrap_or(self.scene.next());
            self.since = now;
            self.along = START_M;
            self.speed = self.scene.speed();
            self.stood = None;
        }
        if self
            .pressed
            .is_some_and(|at| now.saturating_duration_since(at) > ESTOP_HOLD)
        {
            self.pressed = None;
        }
        let (target, brake) = if self.estop_on(now) {
            (0.0, HARD_BRAKE)
        } else if self.scene == Scene::Person && !self.cleared(now) {
            let room = (Self::stop_at() - self.along).max(0.0);
            ((2.0 * BRAKE * room).sqrt().min(CRUISE), f64::INFINITY)
        } else {
            (self.scene.speed(), f64::INFINITY)
        };
        self.speed = if target < self.speed {
            (self.speed - brake * dt).max(target)
        } else {
            (self.speed + 0.3 * dt).min(target)
        };
        self.along += self.speed * dt;
        if self.scene == Scene::Person && self.speed < 0.04 && self.stood.is_none() {
            self.stood = Some(now);
        }
    }

    fn estop_on(&self, now: Instant) -> bool {
        self.pressed.is_some()
            || (self.scene == Scene::EStop && self.in_scene(now) > Duration::from_secs(1))
    }

    fn news(&mut self, now: Instant) -> Vec<Update> {
        let estop = self.estop_on(now);
        let pose = pose_at(self.along);
        let person = self.scene == Scene::Person;
        let held = person && !self.cleared(now);
        let room = Self::stop_at() - self.along;
        let moving = self.speed > 0.05;
        let (state, reason) = match (estop, held, moving) {
            (true, ..) => ("WAIT", "estop"),
            (false, true, true) => ("APPROACH", "person"),
            (false, true, false) => ("WAIT", "person"),
            (false, false, _) if person && self.speed < 0.5 => ("GO", "-"),
            (false, false, _) => ("DRIVE", "-"),
        };
        let road = if held {
            (room, "person")
        } else {
            (START_M + SIGN_M - self.along, "sign")
        };
        let steering = 0.6 * turn(pose_at(self.along + 3.0).yaw - pose.yaw);
        let (throttle, brake) = match (estop, held) {
            (true, _) => (0.0, 1.0),
            (_, true) => (0.0, 0.45),
            _ => (0.35, 0.0),
        };
        let trace = (0..=20).map(|i| {
            let ahead = self.speed * 0.1 * f64::from(i);
            let ahead = if held {
                ahead.min(room.max(0.0))
            } else {
                ahead
            };
            let p = (pose_at(self.along + ahead).position - pose.position).rotated(-pose.yaw);
            (p.x, p.y)
        });
        let mut out = vec![
            Update::Vehicle(VehicleStatus {
                mode: Mode::Computer,
                armed: !estop,
                estop_active: estop,
                speed: MetresPerSecond(self.speed as f32),
                steering_angle: Radians(steering as f32),
                throttle: Fraction::new(throttle),
                brake: Fraction::new(brake),
                faults: Faults(0),
            }),
            Update::OutputMux("OPEN - car: every source REAL".into()),
            Update::Watchdog("OK".into()),
            Update::Trace(trace.collect()),
            Update::Behaviour(Report::from_values([("state", state), ("reason", reason)])),
            Update::Ahead(summary(road)),
            Update::Gps(Fix::from(RawFix::default())),
            Update::Battery(Battery::from_message(51.2, 0.87, -12.0)),
            Update::CarPose((pose.position.x, pose.position.y, pose.yaw)),
        ];
        let mut things = Vec::new();
        if person {
            // They walk off to the left once the car has waited.
            let gone = self.stood.map_or(0.0, |at| {
                (now.saturating_duration_since(at).as_secs_f64() - WAIT.as_secs_f64()).max(0.0)
            });
            let road = pose_at(START_M + PERSON_M);
            let at = road.transform(Point::new(0.0, PERSON_LEFT_M + 1.2 * gone));
            things.push(Thing {
                id: 3,
                name: "person".into(),
                x: at.x,
                y: at.y,
                length: 0.5,
                width: 0.5,
                height: 1.7,
                ..Thing::default()
            });
        }
        out.push(Update::Things(things));
        self.map_news = map_news(self.along, self.speed, pose, estop);
        out
    }
}

/// What the map's state hears.
fn map_news(along: f64, speed: f64, pose: Pose, estop: bool) -> Vec<map::Update> {
    let frame = || "map".to_owned();
    let end = length();
    let points = (0..)
        .map(|i| along + f64::from(i))
        .take_while(|s| *s < end)
        .chain([end]);
    vec![
        map::Update::MuxState(MuxReport::from_values(
            "",
            [
                ("driver", "nav"),
                ("locks", if estop { "estop 255" } else { "none" }),
            ],
        )),
        map::Update::Car(Car {
            pose,
            speed: MetresPerSecond(speed as f32),
            frame: frame(),
        }),
        map::Update::Plan {
            route: Route::new(points.map(|s| pose_at(s).position)),
            frame: frame(),
        },
    ]
}

fn summary((room, why): (f64, &str)) -> Summary {
    let shape = CarShape::default();
    Summary {
        body: Some(Body {
            front: front(),
            rear: -shape.rear_overhang,
            half_width: shape.width / 2.0,
        }),
        road: Some(Road {
            limit: CRUISE,
            room: room.max(0.0),
            why: why.into(),
        }),
        ..Summary::default()
    }
}

/// The front bumper ahead of the rear axle, metres.
fn front() -> f64 {
    let shape = CarShape::default();
    shape.length - shape.rear_overhang
}

/// An angle between -pi and pi.
fn turn(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

fn length() -> f64 {
    Route::new(ROAD.map(|(x, y)| Point::new(x, y))).length().0
}

/// The point `s` metres up the road.
fn point_at(s: f64) -> Point {
    hud_core::ahead::point_along(&ROAD, s).map_or(Point::default(), |(x, y)| Point::new(x, y))
}

/// The car `s` metres up the road, its corners rounded: the middle of the stretch round it,
/// facing along that stretch.
fn pose_at(s: f64) -> Pose {
    const ROUND_M: f64 = 8.0;
    let (from, to) = (point_at(s - ROUND_M), point_at(s + ROUND_M));
    let way = to - from;
    Pose {
        position: (from + to + point_at(s) * 2.0) * 0.25,
        yaw: way.y.atan2(way.x),
    }
}

impl DataSource for FaceDemo {
    fn label(&self) -> &'static str {
        "DEMO"
    }

    fn drain(&mut self, now: Instant) -> Vec<Update> {
        let mut out = Vec::new();
        while self.button.poll(now).is_some() {
            self.pressed.get_or_insert(now);
            out.push(Update::Estop(EstopReport::Sent { subscribers: 2 }));
        }
        if now.saturating_duration_since(self.last) < TICK {
            return out;
        }
        self.step(now);
        let quiet = self.scene == Scene::Silent && self.in_scene(now) > Duration::from_secs(1);
        if !quiet {
            out.extend(self.news(now));
        }
        out
    }

    fn drain_map(&mut self) -> Vec<map::Update> {
        std::mem::take(&mut self.map_news)
    }

    fn press_estop(&mut self) {
        self.button.press(Instant::now());
    }
}

#[cfg(test)]
mod tests {
    use hud_core::{config::HudConfig, state::HudState};
    use map_core::{
        config::MapConfig,
        face::{self, Look, Panel},
        state::MapState,
    };

    use super::*;

    /// Plays a scene for `seconds`, as the window does, and says what it shows then.
    fn after(scene: &str, seconds: u64) -> Panel {
        let start = Instant::now();
        let mut demo = FaceDemo::new(start, scene.parse().ok());
        let mut hud = HudState::new(HudConfig::default());
        let mut map = MapState::new(MapConfig::default());
        let mut now = start;
        while now < start + Duration::from_secs(seconds) {
            now += Duration::from_millis(33);
            for update in demo.drain(now) {
                if let Some(u) = face::echo(&update) {
                    map.apply(u, now);
                }
                hud.apply(update, now);
            }
            for update in demo.drain_map() {
                map.apply(update, now);
            }
        }
        face::panel(&hud, &map, now)
    }

    #[test]
    fn each_scene_shows_what_it_is_for() {
        for (scene, seconds, look, headline) in [
            ("drive", 4, Look::Clear, "DRIVING"),
            ("person", 5, Look::Reacting, "SLOWING"),
            ("person", 15, Look::Reacting, "WAITING"),
            ("estop", 4, Look::Held, "E-STOP ON"),
            ("silent", 4, Look::Quiet, "NO DATA"),
        ] {
            let p = after(scene, seconds);
            assert_eq!((p.look, p.headline.as_str()), (look, headline), "{scene}");
        }
        assert!("nothing".parse::<Scene>().is_err());
    }
}

//! The HUD's settings: every topic name, when a topic counts as stale, the car's top
//! speed (the gauge's redline) and the colours.
//!
//! They live in `config/hud.yaml`, a ROS parameters file. The program carries a copy of
//! it as its defaults ([`HudConfig::default`]), so no topic name is written in the code.
//! ROS parameters (`--ros-args -p gps_topic:=/sensors/gps/fix`) and `--config <file>` override it.

use std::{str::FromStr, time::Duration};

use serde::Deserialize;
use thiserror::Error;

use crate::{
    gauge::{BadMaxSpeed, Scale},
    robot::EggSettings,
    theme::ThemeName,
    units::MetresPerSecond,
};

/// `config/hud.yaml`, built in.
pub const BUILT_IN_YAML: &str = include_str!("../../../config/hud.yaml");

/// The node's name, and the top key of its parameters file.
pub const NODE_NAME: &str = "hud";

/// Which face the window wears (Ben, 10 Dec; TODO 329).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Face {
    /// The instrument cluster: the gauge, the camera, the topics.
    Classic,
    /// The campus round the car, close up, with what it does and why. The default (Ben,
    /// 10 Dec).
    #[default]
    Campus,
}

impl Face {
    /// The name as written in the settings.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Classic => "classic",
            Self::Campus => "campus",
        }
    }

    /// The theme this face is drawn in. The campus face needs an illustrated one: any
    /// other gives its own default, the light one. It never goes dark by itself.
    #[must_use]
    pub fn theme(self, asked: ThemeName) -> ThemeName {
        match self {
            Self::Campus if asked.theme().illustrated.is_none() => ThemeName::Campus,
            Self::Classic | Self::Campus => asked,
        }
    }
}

/// A face that isn't one.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[error("no face called {0:?}: classic or campus")]
pub struct UnknownFace(pub String);

impl FromStr for Face {
    type Err = UnknownFace;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        [Self::Classic, Self::Campus]
            .into_iter()
            .find(|f| f.as_str() == s.trim())
            .ok_or_else(|| UnknownFace(s.to_owned()))
    }
}

/// Each topic the HUD listens to or sends on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Topic {
    /// The car's status (`/vehicle/status`).
    VehicleStatus,
    /// The GPS receiver's own fix.
    Gps,
    /// The EKF's position, as a GPS fix.
    GpsFiltered,
    /// Whether the camera sees a stop sign.
    StopSign,
    /// The battery.
    Battery,
    /// The camera's picture.
    Camera,
    /// `/safety/estop`, sent by the e-stop button.
    Estop,
    /// `/system/source`: where the data comes from. Not listed under TOPICS: it's
    /// latched and sent once, so its age means nothing.
    Source,
    /// `/system/virtual_things`, latched: the purple VIRTUAL bar while virtual things are on.
    VirtualThings,
    /// The sensor watchdog's verdict (aav_safety): a banner over the camera unless OK.
    Watchdog,
    /// The output mux's gate (aav_io_mux): OPEN, WAIT or STOP, in the GO / STOP panel.
    OutputMux,
    /// The boot self-test (aav_self_test): READY, or a banner with why not.
    SelfTest,
    /// Whether the cameras look for stop signs (`/perception/camera/status`, latched):
    /// NO CAMERA in red when not.
    CameraStatus,
    /// `/hud/heartbeat`, sent: the screen is alive (hud_core::heartbeat).
    Heartbeat,
    /// The trajectory line (hud_core::ahead): ego's trace, the bold line.
    Trace,
    /// Its faint line: the plan ahead, in base_link.
    PlanAhead,
    /// Its stop bar: where a full brake now stops the car.
    StopPoint,
    /// Its numbers: the gap, the room, the goal.
    Ahead,
    /// The things near the car (`/world/things`, odom), named by the camera: drawn in
    /// AHEAD (hud_core::things).
    Things,
    /// The virtual things (`/world/virtual/things`, odom: the crowd's walkers), drawn
    /// with the real ones, as the web views do.
    VirtualThingList,
    /// The car's pose in odom (the local EKF), to place the things in AHEAD.
    Odom,
    /// Who drives, and the locks (`/control/command_mux/state`): the campus face.
    MuxState,
    /// The car's pose on the map (the global EKF): the campus face.
    MapPose,
    /// The planned path, on the map: the campus face.
    Plan,
    /// The goal someone sent, on the map: the campus face.
    Goal,
    /// What the car is reacting to ([`crate::behaviour`]): the campus face.
    Behaviour,
}

impl Topic {
    /// The topics the HUD listens to, in the order the screen lists them.
    pub const LISTENED: [Topic; 6] = [
        Topic::VehicleStatus,
        Topic::Gps,
        Topic::GpsFiltered,
        Topic::StopSign,
        Topic::Battery,
        Topic::Camera,
    ];

    /// The topics that aren't listed: the e-stop and the heartbeat (sent), the source
    /// (latched), the watchdog and the self-test (banners of their own) and the output mux
    /// (its own panel). The trajectory line's four, the things and the car's pose have their
    /// own panel, AHEAD. The last five are only the campus face's ([`Topic::CAMPUS`]).
    pub const UNLISTED: [Topic; 20] = [
        Topic::Estop,
        Topic::Source,
        Topic::VirtualThings,
        Topic::Watchdog,
        Topic::OutputMux,
        Topic::SelfTest,
        Topic::CameraStatus,
        Topic::Heartbeat,
        Topic::Trace,
        Topic::PlanAhead,
        Topic::StopPoint,
        Topic::Ahead,
        Topic::Things,
        Topic::VirtualThingList,
        Topic::Odom,
        Topic::MuxState,
        Topic::MapPose,
        Topic::Plan,
        Topic::Goal,
        Topic::Behaviour,
    ];

    /// What only the campus face listens to.
    pub const CAMPUS: [Topic; 5] = [
        Topic::MuxState,
        Topic::MapPose,
        Topic::Plan,
        Topic::Goal,
        Topic::Behaviour,
    ];

    /// The ROS parameter that holds this topic's name.
    #[must_use]
    pub fn parameter(self) -> &'static str {
        match self {
            Self::VehicleStatus => "vehicle_status_topic",
            Self::Gps => "gps_topic",
            Self::GpsFiltered => "gps_filtered_topic",
            Self::StopSign => "stop_sign_topic",
            Self::Battery => "battery_topic",
            Self::Camera => "camera_topic",
            Self::Estop => "estop_topic",
            Self::Source => "source_topic",
            Self::VirtualThings => "virtual_things_topic",
            Self::Watchdog => "watchdog_topic",
            Self::OutputMux => "output_mux_topic",
            Self::SelfTest => "self_test_topic",
            Self::CameraStatus => "camera_status_topic",
            Self::Heartbeat => "heartbeat_topic",
            Self::Trace => "trace_topic",
            Self::PlanAhead => "plan_ahead_topic",
            Self::StopPoint => "stop_point_topic",
            Self::Ahead => "ahead_topic",
            Self::Things => "things_topic",
            Self::VirtualThingList => "virtual_thing_list_topic",
            Self::Odom => "odom_topic",
            Self::MuxState => "mux_state_topic",
            Self::MapPose => "map_pose_topic",
            Self::Plan => "plan_topic",
            Self::Goal => "goal_topic",
            Self::Behaviour => "behaviour_topic",
        }
    }
}

/// The settings.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct HudConfig {
    /// [`Topic::VehicleStatus`]'s topic.
    pub vehicle_status_topic: String,
    /// [`Topic::Gps`]'s topic.
    pub gps_topic: String,
    /// [`Topic::GpsFiltered`]'s topic.
    pub gps_filtered_topic: String,
    /// [`Topic::StopSign`]'s topic.
    pub stop_sign_topic: String,
    /// [`Topic::Battery`]'s topic.
    pub battery_topic: String,
    /// [`Topic::Camera`]'s topic.
    pub camera_topic: String,
    /// [`Topic::Estop`]'s topic.
    pub estop_topic: String,
    /// [`Topic::Source`]'s topic.
    pub source_topic: String,
    /// [`Topic::VirtualThings`]'s topic.
    pub virtual_things_topic: String,
    /// [`Topic::Watchdog`]'s topic.
    pub watchdog_topic: String,
    /// [`Topic::OutputMux`]'s topic.
    pub output_mux_topic: String,
    /// [`Topic::SelfTest`]'s topic.
    pub self_test_topic: String,
    /// [`Topic::CameraStatus`]'s topic.
    pub camera_status_topic: String,
    /// [`Topic::Heartbeat`]'s topic.
    pub heartbeat_topic: String,
    /// [`Topic::Trace`]'s topic.
    pub trace_topic: String,
    /// [`Topic::PlanAhead`]'s topic.
    pub plan_ahead_topic: String,
    /// [`Topic::StopPoint`]'s topic.
    pub stop_point_topic: String,
    /// [`Topic::Ahead`]'s topic.
    pub ahead_topic: String,
    /// [`Topic::Things`]'s topic.
    pub things_topic: String,
    /// [`Topic::VirtualThingList`]'s topic.
    pub virtual_thing_list_topic: String,
    /// [`Topic::Odom`]'s topic.
    pub odom_topic: String,
    /// [`Topic::MuxState`]'s topic.
    pub mux_state_topic: String,
    /// [`Topic::MapPose`]'s topic.
    pub map_pose_topic: String,
    /// [`Topic::Plan`]'s topic.
    pub plan_topic: String,
    /// [`Topic::Goal`]'s topic.
    pub goal_topic: String,
    /// [`Topic::Behaviour`]'s topic.
    pub behaviour_topic: String,
    /// Seconds without a message before a topic shows STALE.
    pub stale_after: f64,
    /// m/s: the car's forward cap, ego's `max_speed`. The arcade gauge's redline starts
    /// here and its scale fits it (`hud_core::gauge`). hud.launch.py sets it from
    /// aav_ego's ego.yaml.
    pub max_speed: f64,
    /// The colours (`hud_core::theme`).
    pub theme: ThemeName,
    /// Which face the window wears.
    pub face: Face,
    /// The little robot (`hud_core::robot`) on the campus face: it drives across at
    /// start-up, and its eyes peek after `easter_egg_after` seconds of quiet.
    pub easter_egg: bool,
    /// Seconds without a touch, a change or movement before the eyes peek.
    pub easter_egg_after: f64,
}

/// Why a settings file can't be used.
#[derive(Debug, Error)]
pub enum ConfigError {
    /// The text isn't a HUD parameters file.
    #[error("not a HUD settings file (it needs hud: ros__parameters: ...): {0}")]
    Yaml(#[from] serde_saphyr::Error),
    /// `stale_after` isn't a positive number of seconds.
    #[error("stale_after must be a positive number of seconds, not {0}")]
    StaleAfter(f64),
    /// `easter_egg_after` isn't a number of seconds.
    #[error("easter_egg_after must be a number of seconds from 0, not {0}")]
    EasterEggAfter(f64),
    /// `max_speed` can't make a gauge.
    #[error(transparent)]
    MaxSpeed(#[from] BadMaxSpeed),
}

#[derive(Deserialize)]
struct ParamsFile {
    hud: NodeSection,
}

#[derive(Deserialize)]
struct NodeSection {
    #[serde(rename = "ros__parameters")]
    params: HudConfig,
}

impl HudConfig {
    /// Reads a ROS parameters file whose top key is `hud`. Every setting must be there.
    ///
    /// # Errors
    ///
    /// [`ConfigError`] if the text isn't a HUD parameters file, or a number can't work.
    pub fn from_yaml(text: &str) -> Result<Self, ConfigError> {
        let file: ParamsFile = serde_saphyr::from_str(text)?;
        let config = file.hud.params;
        config.validate()?;
        Ok(config)
    }

    /// The little robot's settings (`validate` has checked the number: a bad one is 60 s).
    #[must_use]
    pub fn easter_egg_settings(&self) -> EggSettings {
        EggSettings {
            on: self.easter_egg,
            idle_after: Duration::try_from_secs_f64(self.easter_egg_after)
                .unwrap_or(Duration::from_secs(60)),
        }
    }

    /// Checks the numbers. Call it after changing a setting by hand.
    ///
    /// # Errors
    ///
    /// [`ConfigError`] if `stale_after` or `max_speed` can't work.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !(self.stale_after.is_finite() && self.stale_after > 0.0) {
            return Err(ConfigError::StaleAfter(self.stale_after));
        }
        if Duration::try_from_secs_f64(self.easter_egg_after).is_err() {
            return Err(ConfigError::EasterEggAfter(self.easter_egg_after));
        }
        self.gauge()?;
        Ok(())
    }

    /// [`HudConfig::max_speed`] in its type.
    #[must_use]
    pub fn max_speed(&self) -> MetresPerSecond {
        MetresPerSecond(self.max_speed as f32)
    }

    /// The arcade gauge's scale, for [`HudConfig::max_speed`].
    ///
    /// # Errors
    ///
    /// [`BadMaxSpeed`] if `max_speed` isn't a positive number.
    pub fn gauge(&self) -> Result<Scale, BadMaxSpeed> {
        Scale::for_max_speed(self.max_speed())
    }

    /// The name of one topic.
    #[must_use]
    pub fn topic(&self, topic: Topic) -> &str {
        match topic {
            Topic::VehicleStatus => &self.vehicle_status_topic,
            Topic::Gps => &self.gps_topic,
            Topic::GpsFiltered => &self.gps_filtered_topic,
            Topic::StopSign => &self.stop_sign_topic,
            Topic::Battery => &self.battery_topic,
            Topic::Camera => &self.camera_topic,
            Topic::Estop => &self.estop_topic,
            Topic::Source => &self.source_topic,
            Topic::VirtualThings => &self.virtual_things_topic,
            Topic::Watchdog => &self.watchdog_topic,
            Topic::OutputMux => &self.output_mux_topic,
            Topic::SelfTest => &self.self_test_topic,
            Topic::CameraStatus => &self.camera_status_topic,
            Topic::Heartbeat => &self.heartbeat_topic,
            Topic::Trace => &self.trace_topic,
            Topic::PlanAhead => &self.plan_ahead_topic,
            Topic::StopPoint => &self.stop_point_topic,
            Topic::Ahead => &self.ahead_topic,
            Topic::Things => &self.things_topic,
            Topic::VirtualThingList => &self.virtual_thing_list_topic,
            Topic::Odom => &self.odom_topic,
            Topic::MuxState => &self.mux_state_topic,
            Topic::MapPose => &self.map_pose_topic,
            Topic::Plan => &self.plan_topic,
            Topic::Goal => &self.goal_topic,
            Topic::Behaviour => &self.behaviour_topic,
        }
    }

    /// Sets the name of one topic (from a ROS parameter).
    pub fn set_topic(&mut self, topic: Topic, name: String) {
        let slot = match topic {
            Topic::VehicleStatus => &mut self.vehicle_status_topic,
            Topic::Gps => &mut self.gps_topic,
            Topic::GpsFiltered => &mut self.gps_filtered_topic,
            Topic::StopSign => &mut self.stop_sign_topic,
            Topic::Battery => &mut self.battery_topic,
            Topic::Camera => &mut self.camera_topic,
            Topic::Estop => &mut self.estop_topic,
            Topic::Source => &mut self.source_topic,
            Topic::VirtualThings => &mut self.virtual_things_topic,
            Topic::Watchdog => &mut self.watchdog_topic,
            Topic::OutputMux => &mut self.output_mux_topic,
            Topic::SelfTest => &mut self.self_test_topic,
            Topic::CameraStatus => &mut self.camera_status_topic,
            Topic::Heartbeat => &mut self.heartbeat_topic,
            Topic::Trace => &mut self.trace_topic,
            Topic::PlanAhead => &mut self.plan_ahead_topic,
            Topic::StopPoint => &mut self.stop_point_topic,
            Topic::Ahead => &mut self.ahead_topic,
            Topic::Things => &mut self.things_topic,
            Topic::VirtualThingList => &mut self.virtual_thing_list_topic,
            Topic::Odom => &mut self.odom_topic,
            Topic::MuxState => &mut self.mux_state_topic,
            Topic::MapPose => &mut self.map_pose_topic,
            Topic::Plan => &mut self.plan_topic,
            Topic::Goal => &mut self.goal_topic,
            Topic::Behaviour => &mut self.behaviour_topic,
        };
        *slot = name;
    }

    /// [`HudConfig::stale_after`] as a Duration.
    #[must_use]
    pub fn stale_after(&self) -> Duration {
        Duration::from_secs_f64(self.stale_after)
    }
}

impl Default for HudConfig {
    /// `config/hud.yaml` as it was built in.
    fn default() -> Self {
        Self::from_yaml(BUILT_IN_YAML).expect("config/hud.yaml is checked by a unit test")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_built_in_file_reads() {
        let c = HudConfig::from_yaml(BUILT_IN_YAML).expect("config/hud.yaml must parse");
        assert!(c.stale_after() > Duration::ZERO);
        assert_eq!(c.theme, ThemeName::InitialD);
        assert_eq!(c.face, Face::Campus);
        assert_eq!(c.face, Face::default());
        assert!(c.easter_egg);
        assert_eq!(c.easter_egg_settings().idle_after, Duration::from_secs(60));
        assert_eq!(c.max_speed(), MetresPerSecond(1.0));
        assert_eq!(c.gauge().map(|g| g.full_scale()), Ok(5.0));
        // Every name is absolute (docs/conventions.md), and none is empty.
        for t in Topic::LISTENED.into_iter().chain(Topic::UNLISTED) {
            assert!(c.topic(t).starts_with('/'), "{t:?}: {}", c.topic(t));
        }
    }

    #[test]
    fn a_topic_can_be_renamed() {
        let mut c = HudConfig::default();
        c.set_topic(Topic::Gps, "/sensors/gps/fix".into());
        assert_eq!(c.topic(Topic::Gps), "/sensors/gps/fix");
        assert_eq!(c.gps_topic, "/sensors/gps/fix");
    }

    #[test]
    fn bad_files_are_refused() {
        assert!(matches!(
            HudConfig::from_yaml("other:\n  x: 1\n"),
            Err(ConfigError::Yaml(_))
        ));
        let bad = BUILT_IN_YAML.replace("stale_after: 1.0", "stale_after: -1.0");
        assert!(matches!(
            HudConfig::from_yaml(&bad),
            Err(ConfigError::StaleAfter(_))
        ));
        let bad = BUILT_IN_YAML.replace("max_speed: 1.0", "max_speed: 0.0");
        assert!(matches!(
            HudConfig::from_yaml(&bad),
            Err(ConfigError::MaxSpeed(_))
        ));
        let bad = BUILT_IN_YAML.replace("theme: initial_d", "theme: purple");
        assert!(matches!(
            HudConfig::from_yaml(&bad),
            Err(ConfigError::Yaml(_))
        ));
        let light = BUILT_IN_YAML.replace("theme: initial_d", "theme: latte");
        let c = HudConfig::from_yaml(&light).expect("latte is a theme");
        assert_eq!(c.theme, ThemeName::Latte);
    }

    #[test]
    fn the_campus_face_is_light_unless_asked() {
        assert_eq!("campus".parse(), Ok(Face::Campus));
        assert!("new".parse::<Face>().is_err());
        for (asked, shown) in [
            (ThemeName::InitialD, ThemeName::Campus),
            (ThemeName::Mocha, ThemeName::Campus),
            (ThemeName::Campus, ThemeName::Campus),
            (ThemeName::CampusDark, ThemeName::CampusDark),
        ] {
            assert_eq!(Face::Campus.theme(asked), shown);
            assert_eq!(Face::Classic.theme(asked), asked);
        }
    }
}

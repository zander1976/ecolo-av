//! SEE & HEAR: who the window draws and whose words the console shows (Ben, 28 Dec: "the
//! ability to say what sensors we want to see or hear from"). It changes this window only:
//! the car keeps every sensor. No Bevy, no egui, no ROS.
//!
//! A warning or an error is always shown, whoever says it: a switch here hides chatter, never
//! a fault.

use std::time::{Duration, Instant};

use crate::{feed::Level, lens::SeenBox};

/// A part of the car that can be seen, heard or both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Talker {
    /// The cameras, the detector and the stop signs.
    Camera,
    /// The lidar, its cubes and the things made of them.
    Lidar,
    /// The radar.
    Radar,
    /// The lane finder.
    Lanes,
    /// The localizers.
    WhereAmI,
    /// Navigation, the follower, ego.
    Driving,
    /// The watchdogs, the muxes, the stop zone.
    Safety,
    /// Everyone else, the simulator too.
    System,
}

impl Talker {
    /// Every one, in the page's order.
    pub const ALL: [Self; 8] = [
        Self::Camera,
        Self::Lidar,
        Self::Radar,
        Self::Lanes,
        Self::WhereAmI,
        Self::Driving,
        Self::Safety,
        Self::System,
    ];

    /// Its name on the page.
    #[must_use]
    pub fn title(self) -> &'static str {
        match self {
            Self::Camera => "Camera",
            Self::Lidar => "Lidar",
            Self::Radar => "Radar",
            Self::Lanes => "Lanes",
            Self::WhereAmI => "Where am I",
            Self::Driving => "Driving",
            Self::Safety => "Safety",
            Self::System => "The rest",
        }
    }

    /// What its SEE switch draws; `None`: nothing of its own.
    #[must_use]
    pub fn draws(self) -> Option<&'static str> {
        match self {
            Self::Camera => Some("the camera's picture (E)"),
            Self::Lidar => Some("the cubes on the map (S), the things (K)"),
            Self::Radar => Some("the radar's points (X)"),
            Self::Lanes => Some("the lane lines (L)"),
            Self::WhereAmI => Some("each localizer's car (W)"),
            Self::Driving => Some("the plan (P), the trajectory line (T)"),
            Self::Safety => Some("the stop zone, the ghost (Z)"),
            Self::System => None,
        }
    }

    /// Who the node `name` belongs to.
    #[must_use]
    pub fn of_node(name: &str) -> Self {
        let has = |words: &[&str]| words.iter().any(|w| name.contains(w));
        // Lanes first: lane_pose is the lanes', though it localizes.
        if has(&["lane"]) {
            Self::Lanes
        } else if has(&[
            "watchdog",
            "output_mux",
            "sensor_mux",
            "stop_zone",
            "self_test",
        ]) || has(&["estop", "twist_mux", "ghost", "stop_hold"])
        {
            Self::Safety
        } else if has(&["camera", "detector", "stop_sign"]) {
            Self::Camera
        } else if has(&["radar"]) {
            Self::Radar
        } else if has(&["ekf", "ndt", "amcl", "localiz", "gps", "navsat"]) {
            Self::WhereAmI
        } else if has(&["lidar", "voxel", "things", "velodyne"]) {
            Self::Lidar
        } else if has(&["navigator", "planner", "behaviour", "mpc", "ego", "router"])
            || has(&["driver", "costmap", "smoother"])
        {
            Self::Driving
        } else {
            Self::System
        }
    }

    /// Who said a console line: `[node] words`. The window's own lines are the system's.
    #[must_use]
    pub fn of_line(line: &str) -> Self {
        line.strip_prefix('[')
            .and_then(|rest| rest.split_once(']'))
            .map_or(Self::System, |(name, _)| Self::of_node(name))
    }
}

/// Lines that say only "still working", every 10 s or so: how many pictures, how fast.
/// (Ben, 28 Dec: "the object detector and other stuff seem to be noise".)
#[must_use]
pub fn is_routine(line: &str) -> bool {
    ["in 10 s", "real-time factor", "background: ", "chunks "]
        .iter()
        .any(|words| line.contains(words))
}

/// Whose words the console shows.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Hearing {
    who: [bool; Talker::ALL.len()],
    /// The [`is_routine`] lines too; off to begin with.
    pub routine: bool,
}

impl Default for Hearing {
    /// Everyone but the lanes, whose every glimpse of a line was two thirds of the console.
    fn default() -> Self {
        Self {
            who: Talker::ALL.map(|t| t != Talker::Lanes),
            routine: false,
        }
    }
}

impl Hearing {
    /// The switch for `who`.
    pub fn switch(&mut self, who: Talker) -> &mut bool {
        &mut self.who[who as usize]
    }

    /// Whether the console shows a line of this level.
    #[must_use]
    pub fn shows(&self, level: Level, line: &str) -> bool {
        level > Level::Info
            || (self.who[Talker::of_line(line) as usize] && (self.routine || !is_routine(line)))
    }

    /// Only `who`, or everyone when it already is only `who`.
    pub fn only(&mut self, who: Talker) {
        let alone = Talker::ALL.map(|t| t == who);
        self.who = if self.who == alone {
            [true; Talker::ALL.len()]
        } else {
            alone
        };
    }
}

/// Seen this long: said. Shorter is a flicker.
const COMES: Duration = Duration::from_millis(300);
/// Unseen this long: gone.
const GOES: Duration = Duration::from_secs(1);

/// One name the camera sees, or saw a moment ago.
#[derive(Debug)]
struct Sighting {
    label: String,
    first: Instant,
    last: Instant,
    said: bool,
}

/// The camera's comings and goings, as words for the console: "person seen", "person gone".
#[derive(Debug, Default)]
pub struct Sightings(Vec<Sighting>);

impl Sightings {
    /// One picture's boxes came at `now`: what there is to say about them.
    pub fn picture(&mut self, boxes: &[SeenBox], now: Instant) -> Vec<String> {
        for b in boxes.iter().filter(|b| b.sure()) {
            match self.0.iter_mut().find(|s| s.label == b.label) {
                Some(s) => s.last = now,
                None => self.0.push(Sighting {
                    label: b.label.clone(),
                    first: now,
                    last: now,
                    said: false,
                }),
            }
        }
        let mut words = Vec::new();
        for s in &mut self.0 {
            if !s.said && s.last.duration_since(s.first) >= COMES {
                s.said = true;
                words.push(format!("[camera] {} seen", s.label));
            }
        }
        self.0.retain(|s| {
            let gone = now.duration_since(s.last) >= GOES;
            if gone && s.said {
                words.push(format!("[camera] {} gone", s.label));
            }
            !gone
        });
        words
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_node_has_its_talker() {
        for (name, who) in [
            ("lane_finder", Talker::Lanes),
            ("lane_pose", Talker::Lanes),
            ("object_detector", Talker::Camera),
            ("real_camera", Talker::Camera),
            ("stop_sign_watcher", Talker::Camera),
            ("things", Talker::Lidar),
            ("radar_clusters", Talker::Radar),
            ("ekf_local", Talker::WhereAmI),
            ("navigator", Talker::Driving),
            ("sensor_watchdog", Talker::Safety),
            ("twist_mux", Talker::Safety),
            ("simulator", Talker::System),
        ] {
            assert_eq!(Talker::of_node(name), who, "{name}");
        }
        assert_eq!(Talker::of_line("[camera] person seen"), Talker::Camera);
        assert_eq!(Talker::of_line("no goal: too far"), Talker::System);
    }

    #[test]
    fn a_muted_talker_still_warns() {
        let hearing = Hearing::default();
        let line = "[lane_finder] lines seen: none";
        assert!(!hearing.shows(Level::Info, line));
        assert!(hearing.shows(Level::Warn, line));
        assert!(hearing.shows(Level::Error, line));
        assert!(hearing.shows(Level::Info, "[camera] person seen"));
    }

    #[test]
    fn routine_lines_wait_to_be_asked_for_but_never_a_warning() {
        let mut hearing = Hearing::default();
        for line in [
            "[object_detector] 100 frames in 10 s, 11.5 ms each",
            "[things] background: 0 cubes on the saved map so far, not things",
            "[simulator] real-time factor 0.94 over the last 30 s",
            "[costmap] local costmap: 3x3 chunks from (9, 11); read 3, dropped 3, redo 0; 0.2 ms",
        ] {
            assert!(!hearing.shows(Level::Info, line), "{line}");
            assert!(hearing.shows(Level::Warn, line), "{line}");
        }
        hearing.routine = true;
        assert!(hearing.shows(Level::Info, "[simulator] real-time factor 0.94"));
    }

    #[test]
    fn only_one_then_everyone() {
        let mut hearing = Hearing::default();
        hearing.only(Talker::Camera);
        assert!(hearing.shows(Level::Info, "[camera] person seen"));
        assert!(!hearing.shows(Level::Info, "[simulator] a new world"));
        hearing.only(Talker::Camera);
        assert!(hearing.shows(Level::Info, "[lane_finder] lines seen: none"));
    }

    #[test]
    fn a_person_comes_and_goes_once_and_a_flicker_is_not_said() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let person = [SeenBox {
            label: "person".to_owned(),
            score: 0.9,
            centre: [0.0; 2],
            size: [1.0; 2],
        }];
        let mut seen = Sightings::default();
        assert!(seen.picture(&person, at(0)).is_empty());
        assert_eq!(seen.picture(&person, at(300)), ["[camera] person seen"]);
        assert!(seen.picture(&person, at(400)).is_empty());
        // Missed for a moment: still there.
        assert!(seen.picture(&[], at(900)).is_empty());
        assert_eq!(seen.picture(&[], at(1400)), ["[camera] person gone"]);
        // A guess is never "seen", however long it stays.
        let mut guess = person.clone();
        guess[0].score = 0.42;
        assert!(seen.picture(&guess, at(1500)).is_empty());
        assert!(seen.picture(&guess, at(1900)).is_empty());
        // One picture only: nothing to say, coming or going.
        assert!(seen.picture(&person, at(2000)).is_empty());
        assert!(seen.picture(&[], at(3000)).is_empty());
    }
}

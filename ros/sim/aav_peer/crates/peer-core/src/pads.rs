//! Which controller drives this virtual car (the Garage, step 6;
//! `docs/designs/2026-12-28_the-garage.md`, 4). A pad on any computer says its sticks on the
//! world domain, `/world/controllers/<computer>/joy`; **the car picks its pad**, never the
//! other way round, so one bump of a stick moves only the cars that chose it.

/// Where every pad's topic starts.
pub const CONTROLLERS: &str = "/world/controllers/";

/// The computer whose pad this topic is: `/world/controllers/<computer>/joy`.
#[must_use]
pub fn pad_of(topic: &str) -> Option<&str> {
    let name = topic.strip_prefix(CONTROLLERS)?.strip_suffix("/joy")?;
    is_name(name).then_some(name)
}

/// A pad's topic. `None`: that is no computer's name on ROS.
#[must_use]
pub fn topic_of(pad: &str) -> Option<String> {
    is_name(pad).then(|| format!("{CONTROLLERS}{pad}/joy"))
}

/// A sensor on another computer that a virtual car may use (`sensor_link`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sensor {
    /// Its pictures, as JPEG: a raw one is ten times the network.
    Camera,
    /// Its points.
    Lidar,
}

/// Where `computer` says that sensor on the world domain. `None`: that is no computer's
/// name on ROS.
#[must_use]
pub fn sensor_topic(computer: &str, sensor: Sensor) -> Option<String> {
    let what = match sensor {
        Sensor::Camera => "camera/image_raw/compressed",
        Sensor::Lidar => "lidar/points",
    };
    is_name(computer).then(|| format!("/world/sensors/{computer}/{what}"))
}

/// Letters, digits and `_`, as ROS wants a part of a name.
fn is_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 64
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// What the car was told to listen to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Pick {
    /// This pad.
    Pad(String),
    /// None any more.
    Nobody,
}

/// Why a pick is not taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoPad {
    /// Not a name.
    BadName,
    /// No such pad on the world domain now.
    NotThere,
}

impl std::fmt::Display for NoPad {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::BadName => "that is no controller's name",
            Self::NotThere => "no such controller here now",
        })
    }
}

impl std::error::Error for NoPad {}

/// The pads there are, and the one this car listens to.
#[derive(Debug, Default)]
pub struct Pads {
    there: Vec<String>,
    picked: Option<String>,
}

impl Pads {
    /// The world domain's topics now.
    pub fn look<'t>(&mut self, topics: impl IntoIterator<Item = &'t str>) {
        self.there = topics
            .into_iter()
            .filter_map(pad_of)
            .map(str::to_owned)
            .collect();
        self.there.sort();
        self.there.dedup();
    }

    /// The pads there now, by name.
    #[must_use]
    pub fn there(&self) -> &[String] {
        &self.there
    }

    /// The one this car listens to. It stays picked while its computer is away: the car
    /// stops at once (`joy_alive`), and drives again only once the trigger was let go.
    #[must_use]
    pub fn picked(&self) -> Option<&str> {
        self.picked.as_deref()
    }

    /// Pick `name`; empty: nobody.
    ///
    /// # Errors
    ///
    /// [`NoPad`]: what was picked stays.
    pub fn pick(&mut self, name: &str) -> Result<Pick, NoPad> {
        if name.is_empty() {
            self.picked = None;
            return Ok(Pick::Nobody);
        }
        if !is_name(name) {
            return Err(NoPad::BadName);
        }
        if !self.there.iter().any(|p| p == name) {
            return Err(NoPad::NotThere);
        }
        self.picked = Some(name.to_owned());
        Ok(Pick::Pad(name.to_owned()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sensor_is_named_by_its_computer() {
        assert_eq!(
            sensor_topic("lab_mac", Sensor::Camera).as_deref(),
            Some("/world/sensors/lab_mac/camera/image_raw/compressed")
        );
        assert_eq!(
            sensor_topic("lab_mac", Sensor::Lidar).as_deref(),
            Some("/world/sensors/lab_mac/lidar/points")
        );
        for bad in ["", "lab-mac", "a/b", "../x"] {
            assert_eq!(sensor_topic(bad, Sensor::Lidar), None);
        }
    }

    #[test]
    fn only_a_pads_own_topic_is_one() {
        assert_eq!(pad_of("/world/controllers/ben_mbp/joy"), Some("ben_mbp"));
        for other in [
            "/world/bodies",
            "/world/controllers/joy",
            "/world/controllers//joy",
            "/world/controllers/a/b/joy",
            "/world/controllers/ben_mbp/joy/set_feedback",
            "/drivers/joy/joy",
        ] {
            assert_eq!(pad_of(other), None, "{other}");
        }
        let topic = topic_of("ben_mbp").expect("a name");
        assert_eq!(pad_of(&topic), Some("ben_mbp"));
        assert_eq!(topic_of("a/../b"), None);
    }

    #[test]
    fn the_car_picks_and_only_what_is_there() {
        let mut pads = Pads::default();
        assert_eq!(pads.picked(), None, "nobody's pad until a person picks");
        assert_eq!(pads.pick("lab"), Err(NoPad::NotThere));
        pads.look([
            "/world/controllers/lab/joy",
            "/clock",
            "/world/controllers/ben/joy",
        ]);
        assert_eq!(pads.there(), ["ben", "lab"]);
        assert_eq!(pads.pick("lab"), Ok(Pick::Pad("lab".into())));
        assert_eq!(pads.pick("x;y"), Err(NoPad::BadName));
        assert_eq!(pads.picked(), Some("lab"), "a bad pick changes nothing");
        pads.look(["/world/controllers/ben/joy"]);
        assert_eq!(pads.picked(), Some("lab"), "away, not forgotten");
        assert_eq!(pads.pick(""), Ok(Pick::Nobody));
        assert_eq!(pads.picked(), None);
    }
}

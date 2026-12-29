//! A node says which map it really loaded: `/system/maps_loaded`, latched.
//!
//! The launch knows which map it *gave* a node. Only the node knows which one it *has*. The
//! web page's Places tab holds the two side by side, so a car on yesterday's map is seen
//! before it drives.
//!
//! ```ignore
//! let map = read(&path)?;                       // first the map, then the word
//! keep.push(Box::new(map_loaded::say(node, Kind::Ndt, &path, "54321 points")?));
//! ```
//!
//! The publisher must be kept: a latched word goes with it, so a node that ends takes its
//! word back for whoever asks later.

use rclrs::{IntoPrimitiveOptions, Node, Publisher, RclrsError};
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};

/// The topic: every map node on it, one word each.
pub const TOPIC: &str = "/system/maps_loaded";

/// What the map is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// NDT's cloud, whole or in tiles.
    Ndt,
    /// The planner's map of walls.
    Occupancy,
    /// AMCL's own map.
    Amcl,
    /// The lanes and stop lines.
    Lanes,
    /// The baked empty room.
    Scene,
}

impl Kind {
    /// Its name on the wire, as `aav_description` `place.py` has it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Ndt => "ndt",
            Self::Occupancy => "occupancy",
            Self::Amcl => "amcl",
            Self::Lanes => "lanes",
            Self::Scene => "scene",
        }
    }
}

/// The word itself: `node` loaded `path`, `what` was in it.
#[must_use]
pub fn word(node: &str, kind: Kind, path: &str, what: &str) -> DiagnosticStatus {
    let value = |key: &str, value: &str| KeyValue {
        key: key.to_owned(),
        value: value.to_owned(),
    };
    DiagnosticStatus {
        level: DiagnosticStatus::OK,
        name: kind.name().to_owned(),
        message: what.to_owned(),
        hardware_id: node.to_owned(),
        values: vec![value("path", path)],
    }
}

/// One node's place on [`TOPIC`]: for a node that may load its map again.
pub struct Speaker {
    node: String,
    kind: Kind,
    out: Publisher<DiagnosticStatus>,
}

impl Speaker {
    /// The publisher, with nothing said yet.
    ///
    /// # Errors
    ///
    /// rclrs couldn't make the publisher.
    pub fn new(node: &Node, kind: Kind) -> Result<Self, RclrsError> {
        Ok(Self {
            node: node.name(),
            kind,
            out: node.create_publisher(TOPIC.keep_last(1).reliable().transient_local())?,
        })
    }

    /// `path` is loaded.
    ///
    /// # Errors
    ///
    /// rclrs couldn't publish.
    pub fn loaded(&self, path: &str, what: &str) -> Result<(), RclrsError> {
        self.out.publish(word(&self.node, self.kind, path, what))
    }

    /// `path` was asked for, and there is no map now: `why`.
    ///
    /// # Errors
    ///
    /// rclrs couldn't publish.
    pub fn failed(&self, path: &str, why: &str) -> Result<(), RclrsError> {
        self.out.publish(DiagnosticStatus {
            level: DiagnosticStatus::ERROR,
            ..word(&self.node, self.kind, path, why)
        })
    }
}

/// Says that `node` has loaded `path`. Call it after the load worked, and keep what it
/// returns.
///
/// # Errors
///
/// rclrs couldn't make the publisher, or publish.
pub fn say(node: &Node, kind: Kind, path: &str, what: &str) -> Result<Speaker, RclrsError> {
    let speaker = Speaker::new(node, kind)?;
    speaker.loaded(path, what)?;
    Ok(speaker)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_says_the_file_the_node_and_what_was_in_it() {
        let w = word("ndt", Kind::Ndt, "/maps/lot/ndt.pcd", "12 points");
        assert_eq!((w.name.as_str(), w.hardware_id.as_str()), ("ndt", "ndt"));
        assert_eq!(w.message, "12 points");
        assert_eq!(w.values[0].value, "/maps/lot/ndt.pcd");
    }
}

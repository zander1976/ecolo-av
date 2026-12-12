//! The stops and objects layers: small YAML files, one per chunk.
//!
//! ```yaml
//! # stops/3_2.yaml: each stop line whose middle is in the chunk
//! version: 1
//! stops:
//! - {x: 270.48, y: 550.49, heading: -1.0314, road: Fulton Avenue}
//!
//! # objects/3_2.yaml: each object whose outline touches the chunk (so one may be in two)
//! version: 1
//! objects:
//! - id: 17
//!   class: building              # tree, building, parked_car, pole, other
//!   ring: [[1.0, 2.0], [9.0, 2.0], [9.0, 7.0], [1.0, 7.0]]   # its outline, m, map frame
//!   height_m: 12.5               # optional
//!   band_m: [0.0, 2.0]           # optional: the heights a label covered
//!   source: map                  # map (OpenStreetMap), person, camera, passes
//! ```

use std::collections::BTreeMap;

use map_chunks::{ChunkKey, Grid, Point};
use serde::{Deserialize, Serialize};

use crate::geom::ring_chunks;

/// A stop line: where its middle is, and the way the traffic that stops there drives.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Stop {
    /// m, map frame.
    pub x: f64,
    /// m, map frame.
    pub y: f64,
    /// The way the stopping traffic drives (rad, from x, counter-clockwise).
    pub heading: f64,
    /// The road's name, if it has one.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub road: String,
}

/// What an object is: the map editor's label classes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObjectClass {
    /// A tree.
    Tree,
    /// A building.
    Building,
    /// A parked car: it may be gone next time.
    ParkedCar,
    /// A pole, a sign, a light.
    Pole,
    /// Anything else (a fence, a wall).
    Other,
}

/// Where an object came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObjectSource {
    /// A map: OpenStreetMap's shapes (`pixi run campus`).
    #[default]
    Map,
    /// A person, in the map editor.
    Person,
    /// The camera's detector on the lidar points.
    Camera,
    /// Occupancy across passes (`map-area`).
    Passes,
}

/// A static object.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Object {
    /// Its number, unique in the folder: the same object in two chunks has one id.
    pub id: u64,
    /// What it is.
    pub class: ObjectClass,
    /// Its outline (m, map frame), closed.
    pub ring: Vec<[f64; 2]>,
    /// How tall (m), if known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height_m: Option<f64>,
    /// The heights it covers (m), if only some.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub band_m: Option<[f64; 2]>,
    /// Who made it.
    #[serde(default)]
    pub source: ObjectSource,
}

impl Object {
    /// Its outline as points.
    #[must_use]
    pub fn points(&self) -> Vec<Point> {
        self.ring.iter().map(|&[x, y]| Point::new(x, y)).collect()
    }
}

/// A stops file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StopsFile {
    /// 1.
    pub version: u32,
    /// The stop lines.
    #[serde(default)]
    pub stops: Vec<Stop>,
}

/// An objects file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObjectsFile {
    /// 1.
    pub version: u32,
    /// The objects.
    #[serde(default)]
    pub objects: Vec<Object>,
}

/// The version of the stops and objects files.
pub const ITEMS_VERSION: u32 = 1;

/// Each stop in the chunk its middle is in.
#[must_use]
pub fn cut_stops(grid: &Grid, stops: &[Stop]) -> BTreeMap<ChunkKey, Vec<Stop>> {
    let mut out: BTreeMap<ChunkKey, Vec<Stop>> = BTreeMap::new();
    for stop in stops {
        out.entry(grid.key_at(Point::new(stop.x, stop.y)))
            .or_default()
            .push(stop.clone());
    }
    out
}

/// Each object in every chunk its outline touches.
#[must_use]
pub fn cut_objects(grid: &Grid, objects: &[Object]) -> BTreeMap<ChunkKey, Vec<Object>> {
    let mut out: BTreeMap<ChunkKey, Vec<Object>> = BTreeMap::new();
    for object in objects {
        for key in ring_chunks(grid, &object.points()) {
            out.entry(key).or_default().push(object.clone());
        }
    }
    out
}

/// The most nodes one of our own map files may hold: the campus's `objects.yaml` has about
/// 270,000 (12 Dec), so serde-saphyr's default, 250,000 for files from anyone, refused it.
pub const MAP_NODES: usize = 20_000_000;

/// Read one of our own map files (`pixi run campus`'s, a drive's): serde-saphyr with its
/// budget raised to [`MAP_NODES`], its other limits as they are.
///
/// # Errors
///
/// Why the text isn't a `T`.
pub fn map_yaml<T: serde::de::DeserializeOwned>(text: &str) -> Result<T, serde_saphyr::Error> {
    serde_saphyr::from_str_with_options(
        text,
        serde_saphyr::options! {
            budget: serde_saphyr::budget! { max_nodes: MAP_NODES, max_events: 4 * MAP_NODES },
        },
    )
}

/// The stops of a `lanes.yaml` (`pixi run campus`'s: `stops:` beside `roads:`).
///
/// # Errors
///
/// Why the text isn't such a file.
pub fn stops_from_lanes_yaml(text: &str) -> Result<Vec<Stop>, String> {
    #[derive(Deserialize)]
    struct LanesYaml {
        #[serde(default)]
        stops: Vec<Stop>,
    }
    map_yaml::<LanesYaml>(text)
        .map(|f| f.stops)
        .map_err(|e| e.to_string())
}

/// The objects of a world's `objects.yaml` (`pixi run campus`'s: `class`, `ring`,
/// `height`), numbered from 1 in the file's order.
///
/// # Errors
///
/// Why the text isn't such a file (an unknown class too).
pub fn objects_from_world_yaml(text: &str) -> Result<Vec<Object>, String> {
    #[derive(Deserialize)]
    struct WorldObject {
        class: ObjectClass,
        ring: Vec<[f64; 2]>,
        #[serde(default)]
        height: Option<f64>,
    }
    #[derive(Deserialize)]
    struct WorldYaml {
        #[serde(default)]
        objects: Vec<WorldObject>,
    }
    let file: WorldYaml = map_yaml(text).map_err(|e| e.to_string())?;
    Ok((1..)
        .zip(file.objects)
        .map(|(id, o)| Object {
            id,
            class: o.class,
            ring: o.ring,
            height_m: o.height,
            band_m: None,
            source: ObjectSource::Map,
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fmt::Write as _;

    #[test]
    fn a_campus_sized_objects_file_reads() {
        // 12 Dec: the campus's objects.yaml (about 270,000 nodes) breached serde-saphyr's
        // default 250,000. This one has about 500,000.
        let mut text = String::from("objects:\n");
        for k in 0..28_000 {
            let x = f64::from(k % 500);
            let y = f64::from(k / 500);
            writeln!(
                text,
                "- class: building\n  height: 6.0\n  ring: [[{x}, {y}], [{}, {y}], [{}, {}], [{x}, {}]]",
                x + 0.5,
                x + 0.5,
                y + 0.5,
                y + 0.5
            )
            .expect("a String takes it");
        }
        let objects = objects_from_world_yaml(&text).expect("reads");
        assert_eq!(objects.len(), 28_000);
        #[derive(Deserialize)]
        struct Any {
            #[allow(dead_code)]
            objects: Vec<serde::de::IgnoredAny>,
        }
        assert!(
            serde_saphyr::from_str::<Any>(&text).is_err(),
            "the default budget's"
        );
    }
}

//! Where a world's road paint comes from: its lane layer, else its `lanes.yaml`, chosen
//! as `aav_description`'s `lane_map.lane_layer` chooses the lane parts' map (the lane
//! layer plan's step 11).
//!
//! | `--paint-from` | Lane layer found | Paint |
//! |---|---|---|
//! | `lanemap` (the default) | `--lanemap DIR`, else the world's own: `<world>.lanemap/` beside it (the road world's), else `chunks/` beside it (the campus's) | the layer's ([`crate::paint::from_road_paint`]), and `lanes.yaml`'s stall lines (the layer has no lots' paint) |
//! | `lanemap` | none, or it won't read | `lanes.yaml`, and the reason in the one log line |
//! | `lanes_yaml` | not looked for | `lanes.yaml`: `<world>.lanes.yaml` beside it, else `lanes.yaml` |
//!
//! A `--lanemap` given by hand with no lane layer is refused, as `lanemap:=` is.

use std::fmt;
use std::path::{Path, PathBuf};
use std::str::FromStr;

use lanelet_map::LaneLayer;

use crate::paint::{self, Marking};

/// Which map the paint is read from (`--paint-from`, `lane_graph:=`'s words).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PaintFrom {
    /// The lane layer, else `lanes.yaml`.
    #[default]
    LaneLayer,
    /// `lanes.yaml` alone.
    LanesYaml,
}

impl FromStr for PaintFrom {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "lanemap" => Ok(Self::LaneLayer),
            "lanes_yaml" => Ok(Self::LanesYaml),
            other => Err(format!("--paint-from {other}: lanemap or lanes_yaml")),
        }
    }
}

/// Where the paint came from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Source {
    /// A tiles folder's lane layer.
    LaneLayer(PathBuf),
    /// A `lanes.yaml`.
    LanesYaml(PathBuf),
    /// Nowhere: the world's own paint shapes stay.
    None,
}

/// A world's road paint, where it came from, and the one log line that says so.
#[derive(Debug, Clone, PartialEq)]
pub struct WorldPaint {
    /// The paint.
    pub marks: Vec<Marking>,
    /// Its source.
    pub source: Source,
    /// The log line: which, and why not the layer.
    pub said: String,
}

/// The world's own `lanes.yaml`: `<world>.lanes.yaml` beside it (the road world's), else
/// `lanes.yaml` beside it (the campus's). Not checked to exist.
#[must_use]
pub fn lanes_yaml_for(world: &Path) -> PathBuf {
    world
        .file_stem()
        .map(|stem| world.with_file_name(format!("{}.lanes.yaml", stem.to_string_lossy())))
        .filter(|p| p.is_file())
        .unwrap_or_else(|| world.with_file_name("lanes.yaml"))
}

/// Whether a tiles folder lists a lane layer (`layers.lanemap` above 0 in `chunks.yaml`).
#[must_use]
pub fn has_layer(dir: &Path) -> bool {
    lanelet_map::yaml::read_manifest(dir).is_ok_and(|(_, files, _)| files > 0)
}

/// The world's own lane layer: `<world>.lanemap/` beside it, else `chunks/` beside it,
/// whichever has a layer.
#[must_use]
pub fn lanemap_for(world: &Path) -> Option<PathBuf> {
    let own = world
        .file_stem()
        .map(|stem| world.with_file_name(format!("{}.lanemap", stem.to_string_lossy())));
    own.into_iter()
        .chain([world.with_file_name("chunks")])
        .find(|dir| has_layer(dir))
}

/// Why the lane layer isn't the paint's source.
#[derive(Debug, Clone, PartialEq, Eq)]
enum NoLayer {
    /// `--paint-from lanes_yaml`.
    NotAsked,
    /// None beside the world.
    NoneFound(PathBuf),
    /// It wouldn't read.
    Unread(String),
}

impl fmt::Display for NoLayer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotAsked => f.write_str("--paint-from lanes_yaml"),
            Self::NoneFound(world) => write!(
                f,
                "no lane layer beside {} (<world>.lanemap/ or chunks/ with layers.lanemap)",
                world.display()
            ),
            Self::Unread(e) => write!(f, "the lane layer won't read: {e}"),
        }
    }
}

/// A world's road paint (the module's table).
///
/// # Errors
///
/// A `lanemap` given by hand that has no lane layer, or whose layer won't read.
pub fn world_paint(
    world: &Path,
    from: PaintFrom,
    lanemap: Option<&Path>,
) -> Result<WorldPaint, String> {
    let lanes_yaml = lanes_yaml_for(world);
    let why = match (from, lanemap) {
        (PaintFrom::LanesYaml, _) => NoLayer::NotAsked,
        (PaintFrom::LaneLayer, Some(dir)) => {
            if !has_layer(dir) {
                return Err(format!(
                    "--lanemap {}: no lane layer there (layers.lanemap in its chunks.yaml)",
                    dir.display()
                ));
            }
            let layer = LaneLayer::load(dir).map_err(|e| format!("--lanemap: {e}"))?;
            return Ok(layer_paint(&layer.0, dir, &lanes_yaml));
        }
        (PaintFrom::LaneLayer, None) => match lanemap_for(world) {
            None => NoLayer::NoneFound(world.to_path_buf()),
            Some(dir) => match LaneLayer::load(&dir) {
                Ok((layer, _)) => return Ok(layer_paint(&layer, &dir, &lanes_yaml)),
                Err(e) => NoLayer::Unread(e.to_string()),
            },
        },
    };
    let Ok(text) = std::fs::read_to_string(&lanes_yaml) else {
        return Ok(WorldPaint {
            marks: Vec::new(),
            source: Source::None,
            said: format!(
                "road paint: none ({why}; no {}): the world's own",
                lanes_yaml.display()
            ),
        });
    };
    let marks =
        paint::from_lanes_yaml(&text).map_err(|e| format!("{}: {e}", lanes_yaml.display()))?;
    Ok(WorldPaint {
        said: format!(
            "road paint: {} ({why}): {} pieces",
            lanes_yaml.display(),
            marks.len()
        ),
        marks,
        source: Source::LanesYaml(lanes_yaml),
    })
}

/// The layer's paint, with `lanes.yaml`'s stall lines if it has any.
fn layer_paint(layer: &LaneLayer, dir: &Path, lanes_yaml: &Path) -> WorldPaint {
    let road = layer.road_paint();
    let mut marks = paint::from_road_paint(&road);
    let stalls = std::fs::read_to_string(lanes_yaml)
        .ok()
        .and_then(|text| paint::stalls_from_lanes_yaml(&text).ok())
        .unwrap_or_default();
    let stall_note = if stalls.is_empty() {
        String::new()
    } else {
        format!(
            ", {} stall lines from {}",
            stalls.len(),
            lanes_yaml.display()
        )
    };
    marks.extend(stalls);
    WorldPaint {
        said: format!(
            "road paint: the lane layer {}: {} lines, {} stop lines{stall_note}",
            dir.display(),
            road.lines.len(),
            road.stops.len()
        ),
        marks,
        source: Source::LaneLayer(dir.to_path_buf()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    /// A scratch folder of its own under the target dir's temp.
    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("paint-source-{}-{name}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("a scratch folder");
        dir
    }

    const LANES_YAML: &str = "roads:\n- {width: 7.0, points: [[0, 0], [30, 0]]}\n\
                              stalls:\n- [0, 10, 0, 15.5]\n";
    const TILE: &str = "version: 1\nlines:\n\
        - {id: 1, paint: solid, points: [[0.0, -1.75], [30.0, -1.75]]}\n\
        - {id: 2, paint: dashed, points: [[0.0, 1.75], [30.0, 1.75]]}\n\
        - {id: 3, paint: solid, points: [[0.0, 5.25], [30.0, 5.25]]}\n\
        lanes:\n- {id: 10, left: 2, right: 1, opposite: 11}\n\
        - {id: 11, left: 2, right: 3, reversed: true, opposite: 10}\nstops: []\n";

    fn with_layer(dir: &Path) {
        fs::create_dir_all(dir.join("lanemap")).expect("lanemap/");
        fs::write(
            dir.join("chunks.yaml"),
            "version: 3\norigin: [-64.0, -64.0]\nsize: 64.0\nlayers:\n  lanemap: 1\n",
        )
        .expect("chunks.yaml");
        fs::write(dir.join("lanemap/1_1.yaml"), TILE).expect("a tile");
    }

    #[test]
    fn the_layer_beside_the_world_wins_and_keeps_lanes_yamls_stalls() {
        let dir = scratch("layer");
        let world = dir.join("road.sdf");
        fs::write(dir.join("road.lanes.yaml"), LANES_YAML).expect("lanes.yaml");
        with_layer(&dir.join("road.lanemap"));
        let paint = world_paint(&world, PaintFrom::LaneLayer, None).expect("paint");
        assert_eq!(paint.source, Source::LaneLayer(dir.join("road.lanemap")));
        assert!(
            paint.said.contains("3 lines") && paint.said.contains("1 stall lines"),
            "{}",
            paint.said
        );
        let yellow = paint
            .marks
            .iter()
            .filter(|m| m.colour == paint::PaintColour::Yellow)
            .count();
        assert_eq!(yellow, 4, "the dashed middle: 30 m at 3 on, 6 off");
        // lanes_yaml asked for: the layer isn't read.
        let old = world_paint(&world, PaintFrom::LanesYaml, None).expect("paint");
        assert_eq!(old.source, Source::LanesYaml(dir.join("road.lanes.yaml")));
        assert!(old.said.contains("--paint-from lanes_yaml"), "{}", old.said);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn no_layer_falls_back_to_lanes_yaml_and_says_why() {
        let dir = scratch("none");
        let world = dir.join("campus.sdf");
        fs::write(dir.join("lanes.yaml"), LANES_YAML).expect("lanes.yaml");
        // A tiles folder made before the layer: no layers.lanemap.
        fs::create_dir_all(dir.join("chunks")).expect("chunks/");
        fs::write(
            dir.join("chunks/chunks.yaml"),
            "version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers:\n  scene: 3\n",
        )
        .expect("chunks.yaml");
        let paint = world_paint(&world, PaintFrom::LaneLayer, None).expect("paint");
        assert_eq!(paint.source, Source::LanesYaml(dir.join("lanes.yaml")));
        assert!(
            paint.said.contains("no lane layer beside"),
            "{}",
            paint.said
        );
        // Given by hand, the same folder is refused.
        assert!(world_paint(&world, PaintFrom::LaneLayer, Some(&dir.join("chunks"))).is_err());
        // Neither: no paint, the world's own shapes.
        let bare =
            world_paint(&dir.join("x/empty.sdf"), PaintFrom::LaneLayer, None).expect("paint");
        assert_eq!(bare.source, Source::None);
        assert!(bare.marks.is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_campus_tiles_are_the_layer_beside_its_world() {
        let dir = scratch("campus");
        with_layer(&dir.join("chunks"));
        assert_eq!(
            lanemap_for(&dir.join("campus.sdf")),
            Some(dir.join("chunks"))
        );
        assert_eq!("lanes_yaml".parse(), Ok(PaintFrom::LanesYaml));
        assert!("lanelet2".parse::<PaintFrom>().is_err());
        let _ = fs::remove_dir_all(&dir);
    }
}

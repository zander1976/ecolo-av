//! A save's chunks get every layer (map-tiles, `docs/map-tiles.md`): the labels as the
//! `objects` layer and, when the folder has a lane map, the lane layer.
//!
//! ```text
//!  labels (map frame) ─▶ object_of ─▶ chunks/objects/i_j.yaml
//!  <map>/lanes.osm    ─▶ copied    ─▶ <out>/lanes.osm
//!                     ─▶ imported (LaneLayer::import, as lanemap-import) ─▶ chunks/lanemap/
//! ```
//!
//! The lane map is copied as it is: it is in the map frame, placed by its datum (from
//! OpenStreetMap or drawn on the street map), not moved with the drive. Lanelet2 only as
//! an importer (the lane layer plan's step 10, 18 Dec): the chunks hold the lane layer,
//! never `lanes/` (`.osm`).
//!
//! And the other way: [`MapFolder::from_tiles`] opens some chunks of a tiles folder (the
//! campus's) as a map to look at and edit, their costmap as the 2D map and their NDT
//! points as NDT's.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::{LaneLayer, LaneletMap, Origin};
use map_chunks::{ChunkKey, Detail};
use map_tiles::write::{write_layers, Sources};
use map_tiles::{all_at, Layer, Object, ObjectClass, ObjectSource, Tiles};
use serde_json::{Map, Value};

use crate::folder::{Cell, Grid2d, LoadError, MapFolder};
use crate::geom::Point;
use crate::labels::{Label, LabelClass, LabelSource};

impl MapFolder {
    /// Some chunks of a tiles folder as a map: the costmap (0.25 m cells if the folder has
    /// them, else 1 m) as the 2D map, NDT's points, no path, no labels. `placed:` says
    /// `tiles`, with the manifest's datum, so the street map lines up.
    ///
    /// # Errors
    ///
    /// [`LoadError`]: no manifest, none of the chunks there, or a chunk that can't be read.
    pub fn from_tiles(dir: &Path, keys: &BTreeSet<ChunkKey>) -> Result<Self, LoadError> {
        let manifest = dir.join(map_tiles::manifest::FILE);
        let bad = |why: String| LoadError::Bad(manifest.clone(), why);
        let tiles = Tiles::open(dir).map_err(|e| bad(e.to_string()))?;
        let detail = if tiles.manifest().has(Layer::Fine) {
            Detail::Fine
        } else {
            Detail::Coarse
        };
        let loaded = tiles
            .load(&all_at(keys.iter().copied(), detail))
            .map_err(|e| bad(e.to_string()))?;
        let (Some(i0), Some(i1), Some(j0), Some(j1)) = (
            keys.iter().map(|k| k.i).min(),
            keys.iter().map(|k| k.i).max(),
            keys.iter().map(|k| k.j).min(),
            keys.iter().map(|k| k.j).max(),
        ) else {
            return Err(bad("no chunks asked for".into()));
        };
        let grid = tiles.manifest().grid;
        let side = grid.cells_per_side(detail);
        let width = (i1 - i0 + 1) as usize * side;
        let height = (j1 - j0 + 1) as usize * side;
        let mut cells = vec![Cell::Unknown; width * height];
        for (key, chunk) in loaded.costmap.iter().flatten() {
            if chunk.detail != detail {
                continue;
            }
            let (col0, row0) = ((key.i - i0) as usize * side, (key.j - j0) as usize * side);
            for (row, line) in chunk.cells().chunks(side).enumerate() {
                let start = (row0 + row) * width + col0;
                for (cell, &v) in cells[start..start + side].iter_mut().zip(line) {
                    *cell = Cell::from_ros(v);
                }
            }
        }
        let points: Vec<_> = loaded
            .ndt
            .into_iter()
            .flatten()
            .flat_map(|(_, p)| p)
            .collect();
        if points.is_empty() && cells.iter().all(|c| *c == Cell::Unknown) {
            return Err(bad(format!(
                "nothing in chunks {i0}_{j0} to {i1}_{j1}: try --around nearer the map"
            )));
        }
        let corner = grid.corner(ChunkKey::new(i0, j0));
        let mut placed = Map::new();
        placed.insert("method".into(), "tiles".into());
        if let Some([lat, lon]) = tiles.manifest().datum {
            placed.insert("datum".into(), Value::Array(vec![lat.into(), lon.into()]));
        }
        let mut yaml = Map::new();
        yaml.insert("placed".into(), Value::Object(placed));
        Ok(Self {
            dir: dir.to_path_buf(),
            points,
            ndt_yaml: yaml.clone(),
            grid: Grid2d {
                origin: Point::new(corner.x, corner.y),
                resolution: detail.cell(),
                width,
                height,
                cells,
            },
            grid_yaml: yaml,
            path: Vec::new(),
            labels: Vec::new(),
            // A tiles folder's lanes are the lane editor's (`lanes.rs`).
            roads: crate::roads::Roads::default(),
        })
    }
}

/// The lane map's file name, if a map folder has one.
pub const LANE_MAP: &str = "lanes.osm";

/// A label as a static object: its box's corners as the outline.
#[must_use]
pub fn object_of(label: &Label) -> Object {
    Object {
        id: u64::from(label.id),
        class: match label.class {
            LabelClass::Tree => ObjectClass::Tree,
            LabelClass::Building => ObjectClass::Building,
            LabelClass::ParkedCar => ObjectClass::ParkedCar,
            LabelClass::Pole => ObjectClass::Pole,
            LabelClass::Other => ObjectClass::Other,
        },
        ring: label.region.corners().map(|p| [p.x, p.y]).to_vec(),
        height_m: None,
        band_m: label.band.map(|b| [b.min_m, b.max_m]),
        source: match label.source {
            LabelSource::Person => ObjectSource::Person,
            LabelSource::Camera => ObjectSource::Camera,
            LabelSource::Passes => ObjectSource::Passes,
        },
    }
}

/// The folder's lane map: `lanes.osm`, else its only `.osm` file.
#[must_use]
pub fn lane_map_in(dir: &Path) -> Option<PathBuf> {
    let named = dir.join(LANE_MAP);
    if named.is_file() {
        return Some(named);
    }
    let osm: Vec<PathBuf> = fs::read_dir(dir)
        .ok()?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.extension().is_some_and(|e| e == "osm"))
        .collect();
    match osm.as_slice() {
        [only] => Some(only.clone()),
        _ => None,
    }
}

/// Write the objects (and the lane layer, with a lane map) into `<dir>/chunks/`, which
/// must already have its `chunks.yaml`. The lane map is copied into `dir` as `lanes.osm`
/// and imported into the lane layer. Returns how many chunk files each wrote (objects,
/// lane layer).
///
/// # Errors
///
/// Why a layer couldn't be written, in words.
pub fn write_tile_layers(
    dir: &Path,
    labels: &[Label],
    lane_map: Option<&Path>,
    datum: Option<[f64; 2]>,
) -> Result<(usize, usize), String> {
    let objects: Vec<Object> = labels.iter().map(object_of).collect();
    let origin = datum.map_or_else(Origin::default, |[lat, lon]| Origin { lat, lon });
    let lanemap = match lane_map {
        Some(from) => {
            let to = dir.join(LANE_MAP);
            fs::copy(from, &to).map_err(|e| format!("{}: {e}", to.display()))?;
            let text = fs::read_to_string(&to).map_err(|e| format!("{}: {e}", to.display()))?;
            let map = LaneletMap::from_osm(&text, origin)
                .map_err(|e| format!("{}: {e}", to.display()))?;
            Some(LaneLayer::import(&map).0)
        }
        None => None,
    };
    let manifest = write_layers(
        &dir.join("chunks"),
        &Sources {
            stops: None,
            objects: Some(&objects),
            scene: None,
            lanemap: lanemap.as_ref(),
            datum,
        },
    )
    .map_err(|e| e.to_string())?;
    let count = |layer| manifest.layers.get(&layer).copied().unwrap_or(0);
    Ok((
        count(map_tiles::Layer::Objects),
        count(map_tiles::Layer::Lanemap),
    ))
}

/// How a line of the lanes layer is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Stroke {
    /// A solid painted line: no lane change over it.
    Solid,
    /// A dashed painted line: a lane change allowed.
    Dashed,
    /// A kerb.
    Curb,
    /// A stop line.
    StopLine,
    /// The middle of a lane, the way it is driven (where routes run).
    Centre,
}

/// The stop line's half length across the road (m), for a stop with no line drawn.
pub const STOP_HALF: f64 = 1.75;

/// What the editor draws of some chunks' lanes, stops and objects, in the map frame.
#[derive(Debug, Clone, Default)]
pub struct TileView {
    /// Each lane line and centre line, with how it is drawn.
    pub lines: Vec<(Stroke, Vec<Point>)>,
    /// Each stop: its bar across the road.
    pub stops: Vec<[Point; 2]>,
    /// The static objects.
    pub objects: Vec<Object>,
}

impl TileView {
    /// The lanes, stops and objects of these chunks (none of a layer the folder hasn't).
    ///
    /// # Errors
    ///
    /// Why the chunks couldn't be read, in words.
    pub fn load(tiles: &Tiles, keys: &BTreeSet<ChunkKey>) -> Result<Self, String> {
        let loaded = tiles
            .load(&all_at(keys.iter().copied(), Detail::Coarse))
            .map_err(|e| e.to_string())?;
        let mut view = Self {
            objects: loaded.objects.unwrap_or_default(),
            stops: loaded
                .stops
                .unwrap_or_default()
                .iter()
                .map(stop_bar)
                .collect(),
            lines: Vec::new(),
        };
        if tiles.manifest().has(Layer::Lanemap) {
            let (layer, _) = LaneLayer::load(tiles.dir()).map_err(|e| e.to_string())?;
            view.with_lane_layer(&layer);
        }
        Ok(view)
    }
}

impl TileView {
    /// Draw a lane layer's lines (each by its paint; `none`, a junction's join, not drawn),
    /// its stop lines and its lanes' centres, in place of any drawn before (the lane layer
    /// plan, step 8: the editor draws what it edits).
    pub fn with_lane_layer(&mut self, layer: &lanelet_map::LaneLayer) {
        let map = layer.map();
        let to = |p: &[f64; 2]| Point::new(p[0], p[1]);
        self.lines = layer
            .lines
            .iter()
            .filter_map(|line| {
                let stroke = match line.paint {
                    lanelet_map::Paint::Solid => Stroke::Solid,
                    lanelet_map::Paint::Dashed => Stroke::Dashed,
                    lanelet_map::Paint::Kerb => Stroke::Curb,
                    lanelet_map::Paint::None => return None,
                };
                Some((stroke, line.points.iter().map(to).collect()))
            })
            .chain(
                layer
                    .stops
                    .iter()
                    .map(|s| (Stroke::StopLine, s.points.iter().map(to).collect())),
            )
            .chain(map.lanelets().map(|l| {
                (
                    Stroke::Centre,
                    l.centre.iter().map(|p| Point::new(p.x, p.y)).collect(),
                )
            }))
            .collect();
    }
}

/// A stop's bar: across the way the traffic drives, through its middle.
#[must_use]
pub fn stop_bar(stop: &map_tiles::Stop) -> [Point; 2] {
    let (s, c) = stop.heading.sin_cos();
    let (dx, dy) = (-s * STOP_HALF, c * STOP_HALF);
    [
        Point::new(stop.x - dx, stop.y - dy),
        Point::new(stop.x + dx, stop.y + dy),
    ]
}

/// The chunks within `reach` of the chunk holding `around`, if the folder has more than
/// `most`; else every chunk it has. The editor opens this much of a big folder.
#[must_use]
pub fn keys_to_open(tiles: &Tiles, around: Point, reach: i32, most: usize) -> BTreeSet<ChunkKey> {
    let all = tiles.all_keys();
    if all.len() <= most {
        return all;
    }
    let centre = tiles
        .manifest()
        .grid
        .key_at(map_chunks::Point::new(around.x, around.y));
    centre.around(reach).filter(|k| all.contains(k)).collect()
}

/// What made a tiles folder `chunks-<n>`: a join, or a lane save.
#[derive(Debug, Clone, PartialEq)]
pub enum Made {
    /// `tile-join`: its newest `joined:` record.
    Join(Box<map_tiles::join::Joined>),
    /// The editor's lane save: how many lane edits (`edits.yaml`).
    LaneSave(usize),
    /// Neither says so (`pixi run campus`'s own folder, or an old one).
    Unknown,
}

/// The join view (the map joiner, step 5): what a new `chunks-<n>` folder changed against
/// the folder it was made from, and whether it may be approved. Joins and lane saves
/// share it, and the one Approve (one history).
#[derive(Debug, Clone)]
pub struct JoinView {
    /// The folder, resolved.
    pub folder: PathBuf,
    /// What made it.
    pub made: Made,
    /// The folder it was made from (its name), if it says.
    pub from: Option<String>,
    /// The folder the link names now (its name).
    pub linked: Option<String>,
    /// Its approval, if it has one.
    pub approval: Option<map_tiles::link::Approval>,
    /// NDT points the join added inside its footprint (blue), thinned to [`SHOWN_CELL_M`].
    pub added: Vec<Point>,
    /// NDT points it removed there (red), thinned the same.
    pub removed: Vec<Point>,
}

/// The join view's points: one a cell of this side (m), so the picture stays light.
pub const SHOWN_CELL_M: f64 = 0.25;

impl JoinView {
    /// Read a tiles folder's join (or lane save) and compare its NDT points with the
    /// folder it was made from, chunk by chunk in the footprint (a hard-linked chunk is
    /// the same file: skipped).
    ///
    /// # Errors
    ///
    /// Why the folder or its record couldn't be read, in words.
    pub fn load(folder: &Path) -> Result<Self, String> {
        let folder = fs::canonicalize(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
        let parent = folder.parent().unwrap_or_else(|| Path::new("."));
        let manifest = map_tiles::Manifest::read(&folder).map_err(|e| e.to_string())?;
        let edits = folder.join(map_tiles::link::EDITS);
        let made = if edits.is_file() {
            let text =
                fs::read_to_string(&edits).map_err(|e| format!("{}: {e}", edits.display()))?;
            let value: Value =
                serde_saphyr::from_str(&text).map_err(|e| format!("{}: {e}", edits.display()))?;
            Made::LaneSave(value["edits"].as_array().map_or(0, Vec::len))
        } else {
            manifest
                .joined
                .last()
                .map_or(Made::Unknown, |j| Made::Join(Box::new(j.clone())))
        };
        let from = map_tiles::link::made_from(&folder).map_err(|e| e.to_string())?;
        let linked = if map_tiles::link::is_link(parent) {
            map_tiles::link::linked(parent)
                .and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned()))
        } else {
            parent
                .join(map_tiles::link::LINK)
                .is_dir()
                .then(|| map_tiles::link::FIRST.to_owned())
        };
        let approval = map_tiles::link::approval(&folder).map_err(|e| e.to_string())?;
        let mut view = Self {
            folder: folder.clone(),
            made,
            from,
            linked,
            approval,
            added: Vec::new(),
            removed: Vec::new(),
        };
        if let (Made::Join(record), Some(from)) = (&view.made, &view.from) {
            let mut source = parent.join(from);
            if !source.is_dir() && from == map_tiles::link::FIRST {
                // Joined before the first move: chunks-0 is still the real chunks/.
                source = parent.join(map_tiles::link::LINK);
            }
            let (added, removed) =
                ndt_changes(&source, &folder, &manifest.grid, &record.footprint)?;
            view.added = added;
            view.removed = removed;
        }
        Ok(view)
    }

    /// Is it made from the folder the link names now? Approve needs it (one history).
    #[must_use]
    pub fn current(&self) -> bool {
        self.from.is_some() && self.from == self.linked
    }

    /// Why Approve can't be pressed, in words; `None` if it can.
    #[must_use]
    pub fn blocked(&self) -> Option<String> {
        if let Some(a) = &self.approval {
            return Some(format!("approved by {} ({})", a.approved_by, a.at));
        }
        match (&self.from, &self.linked) {
            (None, _) => Some("no record of what it was made from: nothing to approve".into()),
            (Some(from), Some(now)) if from != now => Some(format!(
                "made from {from}, but the link names {now}: re-join (or save the lanes again) on the current map"
            )),
            (Some(_), None) => Some("no maps/campus/chunks beside it".into()),
            _ => None,
        }
    }

    /// The footprint's outline to draw: a lot's ring, or a road's centre line.
    #[must_use]
    pub fn outline(&self) -> Vec<Point> {
        match &self.made {
            Made::Join(record) => match record.footprint.shape() {
                map_tiles::join::Shape::Ring(ring) => ring.clone(),
                map_tiles::join::Shape::Line { points, .. } => points.clone(),
            },
            _ => Vec::new(),
        }
    }

    /// The yellow warning: lined up on GPS alone (nothing joined round it).
    #[must_use]
    pub fn warning(&self) -> Option<String> {
        let Made::Join(record) = &self.made else {
            return None;
        };
        (record.lined_up == map_tiles::join::LinedUp::Gps).then(|| match record.on_guess {
            Some(g) => format!(
                "GPS alone: nothing joined round it. The match onto the OpenStreetMap guess \
                 ({:.2} m, {:.2} m, {:.2}°; fit {:.2} m) is recorded, not applied",
                g.moved.x_m, g.moved.y_m, g.moved.yaw_deg, g.fit_m
            ),
            None => "GPS alone: nothing joined round it".into(),
        })
    }

    /// Approve: `approval.yaml` with `approved_by` and now (UTC), then the link moved to
    /// this folder (map-tiles' `link::approve`: refused for a stale `from:`).
    ///
    /// # Errors
    ///
    /// Why not, in words: stale, approved already, no name, a file that failed.
    pub fn approve(&mut self, approved_by: &str) -> Result<(), String> {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let record =
            map_tiles::link::approve(&self.folder, approved_by, &map_tiles::join::utc_stamp(now))
                .map_err(|e| e.to_string())?;
        self.approval = Some(record);
        self.linked = self
            .folder
            .file_name()
            .map(|n| n.to_string_lossy().into_owned());
        Ok(())
    }
}

/// NDT's points added and removed inside the footprint (with the seam), `from` → `to`.
fn ndt_changes(
    from: &Path,
    to: &Path,
    grid: &map_chunks::Grid,
    footprint: &map_tiles::join::Footprint,
) -> Result<(Vec<Point>, Vec<Point>), String> {
    let read = |dir: &Path, key: ChunkKey| -> Result<Vec<ndt_core::Point>, String> {
        let path = Layer::Ndt.path(dir, key);
        match fs::File::open(&path) {
            Ok(file) => ndt_core::pcd::read(std::io::BufReader::new(file))
                .map_err(|e| format!("{}: {e}", path.display())),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Vec::new()),
            Err(e) => Err(format!("{}: {e}", path.display())),
        }
    };
    // Millimetres, as bits: the join copies points as read, so equal points are equal here.
    let mm = |p: &ndt_core::Point| [p.x, p.y, p.z].map(|v| (v * 1e3).round().to_bits());
    let (mut added, mut removed) = (Thin::default(), Thin::default());
    for key in footprint.chunks_within(grid, map_tiles::join::SEAM_M) {
        let (a, b) = (Layer::Ndt.path(from, key), Layer::Ndt.path(to, key));
        if same_file(&a, &b) {
            continue;
        }
        let (old, new) = (read(from, key)?, read(to, key)?);
        let old_set: BTreeSet<[u64; 3]> = old.iter().map(mm).collect();
        let new_set: BTreeSet<[u64; 3]> = new.iter().map(mm).collect();
        new.iter()
            .filter(|p| !old_set.contains(&mm(p)))
            .for_each(|p| added.push(p));
        old.iter()
            .filter(|p| !new_set.contains(&mm(p)))
            .for_each(|p| removed.push(p));
    }
    Ok((added.points, removed.points))
}

/// Points kept one a [`SHOWN_CELL_M`] cell.
#[derive(Default)]
struct Thin {
    seen: BTreeSet<(u64, u64)>,
    points: Vec<Point>,
}

impl Thin {
    fn push(&mut self, p: &ndt_core::Point) {
        let cell = |v: f64| (v / SHOWN_CELL_M).floor().to_bits();
        let key = (cell(p.x), cell(p.y));
        if self.seen.insert(key) {
            self.points.push(Point::new(p.x, p.y));
        }
    }
}

/// Are two paths one file (a hard link), or both missing?
fn same_file(a: &Path, b: &Path) -> bool {
    match (fs::metadata(a), fs::metadata(b)) {
        #[cfg(unix)]
        (Ok(x), Ok(y)) => {
            use std::os::unix::fs::MetadataExt;
            x.dev() == y.dev() && x.ino() == y.ino()
        }
        #[cfg(not(unix))]
        (Ok(_), Ok(_)) => false,
        (Err(_), Err(_)) => true,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{HeightBand, Region};

    #[test]
    fn a_lane_layer_is_drawn_by_its_paint_with_its_centres() {
        let layer = lanelet_map::LaneLayer::from_yaml(
            "version: 1\nlines:\n\
             - {id: 1, paint: kerb, points: [[0.0, -1.75], [50.0, -1.75]]}\n\
             - {id: 2, paint: dashed, points: [[0.0, 1.75], [50.0, 1.75]]}\n\
             - {id: 3, paint: none, points: [[50.0, 0.0], [60.0, 5.0]]}\n\
             lanes:\n- {id: 10, left: 2, right: 1, dead_end: true, stop: 9}\n\
             stops:\n- {id: 9, lanes: [10], points: [[50.0, -1.75], [50.0, 1.75]]}\n",
            Path::new("t.yaml"),
        )
        .expect("a layer");
        let mut view = TileView::default();
        view.with_lane_layer(&layer);
        let strokes: Vec<Stroke> = view.lines.iter().map(|(s, _)| *s).collect();
        assert_eq!(
            strokes,
            [
                Stroke::Curb,
                Stroke::Dashed,
                Stroke::StopLine,
                Stroke::Centre
            ]
        );
        // Its centre between the dashed line and the edge line EDGE_INSET inside the kerb:
        // 0.25 m left of the lines' middle (19 Dec).
        assert!(view.lines[3].1.iter().all(|p| (p.y - 0.25).abs() < 1e-9));
    }

    #[test]
    fn a_stop_bar_lies_across_the_road() {
        let stop = map_tiles::Stop {
            x: 10.0,
            y: 5.0,
            heading: std::f64::consts::FRAC_PI_2, // driving north
            road: String::new(),
        };
        let [a, b] = stop_bar(&stop);
        assert!((a.y - 5.0).abs() < 1e-9 && (b.y - 5.0).abs() < 1e-9);
        assert!(((b.x - a.x).abs() - 2.0 * STOP_HALF).abs() < 1e-9);
    }

    #[test]
    fn a_label_becomes_an_object() {
        let label = Label {
            id: 7,
            class: LabelClass::ParkedCar,
            region: Region {
                centre_m: [51.0, 15.0],
                size_m: [3.0, 32.0],
                yaw_rad: 0.0,
            },
            band: Some(HeightBand::new(0.0, 2.0)),
            source: LabelSource::Person,
            confidence: None,
            seen_in: Vec::new(),
        };
        let object = object_of(&label);
        assert_eq!(object.id, 7);
        assert_eq!(object.class, ObjectClass::ParkedCar);
        assert_eq!(object.source, ObjectSource::Person);
        assert_eq!(object.band_m, Some([0.0, 2.0]));
        assert_eq!(object.ring.len(), 4);
        assert!(object.ring.contains(&[49.5, -1.0]) && object.ring.contains(&[52.5, 31.0]));
    }
}

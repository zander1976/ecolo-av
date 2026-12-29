//! What a person draws on a drive's map: lanes, stop lines, signs and crossings.
//!
//! ```text
//!  <map>/chunks/lanemap/ (or lanes.osm) ─▶ Roads ─ apply(RoadEdit) ─▶ <new map>/chunks/lanemap/, stops/
//!  <map>/marks.yaml ───────────────────▶       (inside the Editor)   <new map>/marks.yaml
//! ```
//!
//! Lanes and stop lines are the lane layer (`lanelet-map`), which the car's planner reads. Every
//! change is run through its validator: one that adds an error is refused, so a broken map is
//! never saved. Signs and crossings have no place in that layer yet: they are written beside
//! it, in [`MARKS`], and **nothing on the car reads them** (a stop line stops the car).
//!
//! Everything here is in the map frame, and a hand alignment doesn't move it (the lane map's
//! rule already).

use std::collections::BTreeSet;
use std::fs;
use std::io;
use std::path::Path;

use lanelet_map::yaml::{LaneItem, LineItem, StopItem};
use lanelet_map::{Checks, LaneLayer, LaneletMap, Origin, Paint};
use map_tiles::Stop;
use serde::{Deserialize, Serialize};

use crate::folder::LoadError;
use crate::geom::{Point, Region};
use crate::lanes::Id;
use crate::tiles::{lane_map_in, STOP_HALF};

/// The signs and crossings, in a map folder.
pub const MARKS: &str = "marks.yaml";
/// m: a new lane whose middle starts or ends this near another's, going its way, is joined
/// to it.
pub const JOIN_WITHIN: f64 = 1.5;
/// m: a stop line put this near a lane's end goes on the end.
const STOP_AT_END: f64 = 3.0;
/// m: how far from a lane's middle a stop line may be put.
const STOP_NEAR: f64 = 3.0;
/// m: lanes this narrow or wide are refused.
const WIDTHS: std::ops::RangeInclusive<f64> = 2.0..=6.0;
/// m: the shortest lane.
const SHORTEST: f64 = 2.0;

/// What a sign says.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SignKind {
    /// STOP.
    Stop,
    /// Give way.
    Yield,
    /// A speed limit.
    SpeedLimit,
    /// Any other.
    Other,
}

/// A sign on its post.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Sign {
    /// Its number.
    pub id: u32,
    /// What it says.
    pub kind: SignKind,
    /// Where its post stands (m, map frame).
    pub at_m: [f64; 2],
}

/// Where people cross: a box on the road.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Crossing {
    /// Its number.
    pub id: u32,
    /// The painted area.
    pub region: Region,
}

/// `marks.yaml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct MarksFile {
    version: u32,
    frame: String,
    #[serde(default)]
    signs: Vec<Sign>,
    #[serde(default)]
    crossings: Vec<Crossing>,
}

/// One change to the road.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "road", rename_all = "snake_case")]
pub enum RoadEdit {
    /// A new lane along `points`, driven from the first to the last. Two ways: the points are
    /// the middle, with a lane on each side.
    AddLane {
        /// m, map frame.
        points: Vec<[f64; 2]>,
        /// One lane's width (m).
        width_m: f64,
        /// A lane each way.
        two_way: bool,
    },
    /// A lane moved whole, the lane beside it going the other way with it.
    MoveLane {
        /// The lane.
        id: Id,
        /// How far (m).
        by: [f64; 2],
    },
    /// A point of a lane's edge dragged. Lanes that meet there stay joined.
    MovePoint {
        /// The line.
        line: Id,
        /// Which point.
        index: usize,
        /// Where to.
        to: [f64; 2],
    },
    /// A lane taken away, with a stop line only it had.
    DeleteLane {
        /// The lane.
        id: Id,
    },
    /// A stop line across the lane nearest `at`.
    AddStop {
        /// Where.
        at: [f64; 2],
    },
    /// A stop line put somewhere else.
    MoveStop {
        /// The stop line.
        id: Id,
        /// Where.
        to: [f64; 2],
    },
    /// A stop line taken away.
    DeleteStop {
        /// The stop line.
        id: Id,
    },
    /// A sign put up.
    AddSign {
        /// What it says.
        kind: SignKind,
        /// Where.
        at: [f64; 2],
    },
    /// A sign moved.
    MoveSign {
        /// The sign.
        id: u32,
        /// Where to.
        to: [f64; 2],
    },
    /// A sign taken away.
    DeleteSign {
        /// The sign.
        id: u32,
    },
    /// A crossing.
    AddCrossing {
        /// The painted area.
        region: Region,
    },
    /// A crossing moved.
    MoveCrossing {
        /// The crossing.
        id: u32,
        /// Its new middle.
        to: [f64; 2],
    },
    /// A crossing taken away.
    DeleteCrossing {
        /// The crossing.
        id: u32,
    },
}

impl RoadEdit {
    /// It in words, for the list of edits.
    #[must_use]
    pub fn describe(&self) -> String {
        match self {
            Self::AddLane { two_way: true, .. } => "new lanes, both ways".into(),
            Self::AddLane { .. } => "new lane".into(),
            Self::MoveLane { id, .. } => format!("lane {id} moved"),
            Self::MovePoint { line, .. } => format!("a point of line {line} moved"),
            Self::DeleteLane { id } => format!("lane {id} deleted"),
            Self::AddStop { .. } => "new stop line".into(),
            Self::MoveStop { id, .. } => format!("stop line {id} moved"),
            Self::DeleteStop { id } => format!("stop line {id} deleted"),
            Self::AddSign { .. } => "new sign".into(),
            Self::MoveSign { id, .. } => format!("sign {id} moved"),
            Self::DeleteSign { id } => format!("sign {id} deleted"),
            Self::AddCrossing { .. } => "new crossing".into(),
            Self::MoveCrossing { id, .. } => format!("crossing {id} moved"),
            Self::DeleteCrossing { id } => format!("crossing {id} deleted"),
        }
    }
}

/// The road on a map.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Roads {
    /// The lanes, their edges and the stop lines.
    pub layer: LaneLayer,
    /// The signs.
    pub signs: Vec<Sign>,
    /// The crossings.
    pub crossings: Vec<Crossing>,
}

fn p(at: [f64; 2]) -> Point {
    Point::new(at[0], at[1])
}

fn apart(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// To the millimetre, as the lane layer's file holds it.
fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn finite(points: &[[f64; 2]]) -> bool {
    points.iter().flatten().all(|v| v.is_finite())
}

/// The line `side` m to the left of `line` (minus: right), its corners mitred.
fn beside(line: &[[f64; 2]], side: f64) -> Vec<[f64; 2]> {
    let way = |a: [f64; 2], b: [f64; 2]| {
        let d = apart(a, b).max(1e-9);
        [(b[0] - a[0]) / d, (b[1] - a[1]) / d]
    };
    (0..line.len())
        .map(|i| {
            let before = (i > 0).then(|| way(line[i - 1], line[i]));
            let after = (i + 1 < line.len()).then(|| way(line[i], line[i + 1]));
            let (a, b) = match (before, after) {
                (Some(a), Some(b)) => (a, b),
                (Some(a), None) => (a, a),
                (None, Some(b)) => (b, b),
                (None, None) => ([1.0, 0.0], [1.0, 0.0]),
            };
            let mid = [a[0] + b[0], a[1] + b[1]];
            let length = mid[0].hypot(mid[1]);
            let (dir, stretch) = if length < 1e-6 {
                (a, 1.0)
            } else {
                let dir = [mid[0] / length, mid[1] / length];
                // A sharp corner's miter runs away: 2 times the width at most.
                (dir, 1.0 / (dir[0] * a[0] + dir[1] * a[1]).max(0.5))
            };
            [
                round(line[i][0] - dir[1] * side * stretch),
                round(line[i][1] + dir[0] * side * stretch),
            ]
        })
        .collect()
}

/// Do these two lane ends (left and right edge each) meet: near, and going the same way?
fn meets(a: &[(Id, usize, [f64; 2]); 2], b: &[(Id, usize, [f64; 2]); 2]) -> bool {
    let middle = |e: &[(Id, usize, [f64; 2]); 2]| {
        [(e[0].2[0] + e[1].2[0]) / 2.0, (e[0].2[1] + e[1].2[1]) / 2.0]
    };
    let across = |e: &[(Id, usize, [f64; 2]); 2]| {
        let d = apart(e[0].2, e[1].2).max(1e-9);
        [(e[0].2[0] - e[1].2[0]) / d, (e[0].2[1] - e[1].2[1]) / d]
    };
    let (u, v) = (across(a), across(b));
    apart(middle(a), middle(b)) <= JOIN_WITHIN && u[0] * v[0] + u[1] * v[1] > 0.5
}

/// Which end of a lane.
#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    Start,
    Finish,
}

impl Roads {
    /// A map folder's road: the lane layer in its `chunks/`, else its `lanes.osm` imported,
    /// else nothing; and its [`MARKS`].
    ///
    /// # Errors
    ///
    /// [`LoadError`]: a file is there and isn't what it should be.
    pub fn load(dir: &Path, datum: Option<[f64; 2]>) -> Result<Self, LoadError> {
        let chunks = dir.join("chunks");
        let has_lanes = lanelet_map::yaml::read_manifest(&chunks).is_ok_and(|(_, n, _)| n > 0);
        let layer = if has_lanes {
            LaneLayer::load(&chunks)
                .map_err(|e| LoadError::Bad(chunks, e.to_string()))?
                .0
        } else if let Some(osm) = lane_map_in(dir) {
            let text = fs::read_to_string(&osm).map_err(|e| LoadError::Io(osm.clone(), e))?;
            let origin = datum.map_or_else(Origin::default, |[lat, lon]| Origin { lat, lon });
            let map = LaneletMap::from_osm(&text, origin)
                .map_err(|e| LoadError::Bad(osm, e.to_string()))?;
            LaneLayer::import(&map).0
        } else {
            LaneLayer::default()
        };
        let path = dir.join(MARKS);
        let (signs, crossings) = match fs::read_to_string(&path) {
            Ok(text) => {
                let file: MarksFile = serde_saphyr::from_str(&text)
                    .map_err(|e| LoadError::Bad(path, e.to_string()))?;
                (file.signs, file.crossings)
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => (Vec::new(), Vec::new()),
            Err(e) => return Err(LoadError::Io(path, e)),
        };
        Ok(Self {
            layer,
            signs,
            crossings,
        })
    }

    /// `marks.yaml`'s text; `None` with no signs and no crossings.
    ///
    /// # Errors
    ///
    /// Why it couldn't be written, in words.
    pub fn marks_yaml(&self) -> Result<Option<String>, String> {
        if self.signs.is_empty() && self.crossings.is_empty() {
            return Ok(None);
        }
        let file = MarksFile {
            version: 1,
            frame: "map".into(),
            signs: self.signs.clone(),
            crossings: self.crossings.clone(),
        };
        let text = serde_saphyr::to_string(&file).map_err(|e| e.to_string())?;
        Ok(Some(format!(
            "# Signs and crossings a person drew (docs/map-editor.md). Nothing on the car reads \
             them yet.\n{text}"
        )))
    }

    /// The stop lines as the tiles' `stops/` layer holds them.
    #[must_use]
    pub fn stops(&self) -> Vec<Stop> {
        let map = self.layer.map();
        self.layer
            .stops
            .iter()
            .filter_map(|s| {
                let lane = map.lanelet(*s.lanes.first()?)?;
                let centre: Vec<[f64; 2]> = lane.centre.iter().map(|q| [q.x, q.y]).collect();
                let (a, b) = (s.points.first()?, s.points.last()?);
                let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                let (_, _, way) = nearest(&centre, mid)?;
                Some(Stop {
                    x: mid[0],
                    y: mid[1],
                    heading: way[1].atan2(way[0]),
                    road: lane.road.clone().unwrap_or_default(),
                })
            })
            .collect()
    }

    /// Make a change; nothing changes when it is refused.
    ///
    /// # Errors
    ///
    /// Why not, in words.
    pub fn apply(&mut self, edit: &RoadEdit) -> Result<(), String> {
        let mut next = self.clone();
        next.change(edit)?;
        if next.layer != self.layer {
            let errors = |layer: &LaneLayer| -> BTreeSet<String> {
                lanelet_map::validate::validate(layer, &Checks::default())
                    .errors()
                    .map(|e| e.message.clone())
                    .collect()
            };
            let before = errors(&self.layer);
            if let Some(why) = errors(&next.layer).difference(&before).next() {
                return Err(why.clone());
            }
        }
        *self = next;
        Ok(())
    }

    fn change(&mut self, edit: &RoadEdit) -> Result<(), String> {
        match edit {
            RoadEdit::AddLane {
                points,
                width_m,
                two_way,
            } => self.add_lane(points, *width_m, *two_way),
            RoadEdit::MoveLane { id, by } => self.move_lane(*id, *by),
            RoadEdit::MovePoint { line, index, to } => {
                if !finite(&[*to]) {
                    return Err("a place must be numbers".into());
                }
                self.move_point(*line, *index, *to)?;
                self.stops_onto_ends();
                Ok(())
            }
            RoadEdit::DeleteLane { id } => self.delete_lane(*id),
            RoadEdit::AddStop { at } => {
                let id = self.layer.next_free_id();
                self.put_stop(id, *at)
            }
            RoadEdit::MoveStop { id, to } => {
                self.take_stop(*id)?;
                self.put_stop(*id, *to)
            }
            RoadEdit::DeleteStop { id } => self.take_stop(*id),
            RoadEdit::AddSign { kind, at } => {
                if !finite(&[*at]) {
                    return Err("a place must be numbers".into());
                }
                let id = self.signs.iter().map(|s| s.id).max().unwrap_or(0) + 1;
                self.signs.push(Sign {
                    id,
                    kind: *kind,
                    at_m: at.map(round),
                });
                Ok(())
            }
            RoadEdit::MoveSign { id, to } => {
                if !finite(&[*to]) {
                    return Err("a place must be numbers".into());
                }
                let sign = self.signs.iter_mut().find(|s| s.id == *id);
                sign.ok_or_else(|| format!("no sign {id}"))?.at_m = to.map(round);
                Ok(())
            }
            RoadEdit::DeleteSign { id } => {
                let before = self.signs.len();
                self.signs.retain(|s| s.id != *id);
                there(before != self.signs.len(), "sign", *id)
            }
            RoadEdit::AddCrossing { region } => {
                if !region.is_valid() {
                    return Err("the box has no area".into());
                }
                let id = self.crossings.iter().map(|c| c.id).max().unwrap_or(0) + 1;
                self.crossings.push(Crossing {
                    id,
                    region: *region,
                });
                Ok(())
            }
            RoadEdit::MoveCrossing { id, to } => {
                if !finite(&[*to]) {
                    return Err("a place must be numbers".into());
                }
                let crossing = self.crossings.iter_mut().find(|c| c.id == *id);
                crossing
                    .ok_or_else(|| format!("no crossing {id}"))?
                    .region
                    .centre_m = to.map(round);
                Ok(())
            }
            RoadEdit::DeleteCrossing { id } => {
                let before = self.crossings.len();
                self.crossings.retain(|c| c.id != *id);
                there(before != self.crossings.len(), "crossing", *id)
            }
        }
    }

    fn add_lane(&mut self, points: &[[f64; 2]], width: f64, two_way: bool) -> Result<(), String> {
        if !WIDTHS.contains(&width) {
            return Err(format!(
                "a lane is {} to {} m wide",
                WIDTHS.start(),
                WIDTHS.end()
            ));
        }
        if !finite(points) || points.len() > 2000 {
            return Err("a lane's points must be numbers, 2000 at most".into());
        }
        let mut drawn: Vec<[f64; 2]> = Vec::new();
        for &q in points {
            if drawn.last().is_none_or(|&last| apart(last, q) > 0.2) {
                drawn.push(q);
            }
        }
        let long: f64 = drawn.windows(2).map(|w| apart(w[0], w[1])).sum();
        if drawn.len() < 2 || long < SHORTEST {
            return Err(format!("a lane is {SHORTEST} m long at least"));
        }
        let first = self.layer.next_free_id();
        let line = |id, paint, points| LineItem { id, paint, points };
        let mut new = Vec::new();
        if two_way {
            // The middle, the right edge, the left edge; each lane has the middle on its left.
            self.layer.lines.extend([
                line(first, Paint::Dashed, beside(&drawn, 0.0)),
                line(first + 1, Paint::Solid, beside(&drawn, -width)),
                line(first + 2, Paint::Solid, beside(&drawn, width)),
            ]);
            for (k, reversed) in [(0, false), (1, true)] {
                self.layer.lanes.push(LaneItem {
                    id: first + 3 + k,
                    left: first,
                    right: first + 1 + k,
                    reversed,
                    opposite: Some(first + 4 - k),
                    dead_end: true,
                    ..LaneItem::default()
                });
                new.push(first + 3 + k);
            }
        } else {
            self.layer.lines.extend([
                line(first, Paint::Solid, beside(&drawn, width / 2.0)),
                line(first + 1, Paint::Solid, beside(&drawn, -width / 2.0)),
            ]);
            self.layer.lanes.push(LaneItem {
                id: first + 2,
                left: first,
                right: first + 1,
                dead_end: true,
                ..LaneItem::default()
            });
            new.push(first + 2);
        }
        for id in new {
            self.join(id);
        }
        Ok(())
    }

    /// Where a lane's two edges are at one end, as driven: (line, index, place), left first.
    fn edges(&self, lane: &LaneItem, end: End) -> Option<[(Id, usize, [f64; 2]); 2]> {
        let at = |id: Id| {
            let points = &self.layer.line(id)?.points;
            let last = (end == End::Finish) != lane.reversed;
            let index = if last {
                points.len().checked_sub(1)?
            } else {
                0
            };
            Some((id, index, *points.get(index)?))
        };
        Some([at(lane.left)?, at(lane.right)?])
    }

    /// Join a new lane to the lanes it starts from and runs into: its edges go onto theirs.
    fn join(&mut self, id: Id) {
        for end in [End::Start, End::Finish] {
            let theirs = if end == End::Start {
                End::Finish
            } else {
                End::Start
            };
            let others: Vec<LaneItem> = self
                .layer
                .lanes
                .iter()
                .filter(|l| l.id != id)
                .cloned()
                .collect();
            for other in others {
                let Some(lane) = self.layer.lane(id).cloned() else {
                    return;
                };
                if lane.opposite == Some(other.id) {
                    continue;
                }
                let (Some(mine), Some(there)) =
                    (self.edges(&lane, end), self.edges(&other, theirs))
                else {
                    continue;
                };
                if !meets(&mine, &there) {
                    continue;
                }
                for (a, b) in mine.iter().zip(&there) {
                    self.set(a.0, a.1, b.2);
                }
                let (from, to) = if end == End::Start {
                    (other.id, id)
                } else {
                    (id, other.id)
                };
                if let Some(from) = self.layer.lanes.iter_mut().find(|l| l.id == from) {
                    if !from.next.contains(&to) {
                        from.next.push(to);
                    }
                    from.dead_end = false;
                }
            }
        }
    }

    fn set(&mut self, line: Id, index: usize, to: [f64; 2]) {
        if let Some(at) = self
            .layer
            .lines
            .iter_mut()
            .find(|l| l.id == line)
            .and_then(|l| l.points.get_mut(index))
        {
            *at = to.map(round);
        }
    }

    /// Move one point; at a line's end, every other line's end that meets it goes along.
    fn move_point(&mut self, line: Id, index: usize, to: [f64; 2]) -> Result<(), String> {
        let points = &self
            .layer
            .line(line)
            .ok_or_else(|| format!("no line {line}"))?
            .points;
        let from = *points
            .get(index)
            .ok_or_else(|| format!("line {line} has no point {index}"))?;
        let at_end = index == 0 || index + 1 == points.len();
        self.set(line, index, to);
        if at_end {
            let meeting: Vec<(Id, usize)> = self
                .layer
                .lines
                .iter()
                .filter(|l| l.id != line)
                .flat_map(|l| [(l.id, 0), (l.id, l.points.len().saturating_sub(1))])
                .filter(|&(id, i)| {
                    self.layer
                        .line(id)
                        .and_then(|l| l.points.get(i))
                        .is_some_and(|&q| apart(q, from) <= lanelet_map::validate::MEET)
                })
                .collect();
            for (id, i) in meeting {
                self.set(id, i, to);
            }
        }
        Ok(())
    }

    fn move_lane(&mut self, id: Id, by: [f64; 2]) -> Result<(), String> {
        if !finite(&[by]) {
            return Err("a move must be numbers".into());
        }
        let lane = self
            .layer
            .lane(id)
            .ok_or_else(|| format!("no lane {id}"))?
            .clone();
        let mut group = vec![lane.clone()];
        group.extend(lane.opposite.and_then(|o| self.layer.lane(o)).cloned());
        let lines: BTreeSet<Id> = group.iter().flat_map(|l| [l.left, l.right]).collect();
        let ids: BTreeSet<Id> = group.iter().map(|l| l.id).collect();
        // The places first: a point moved with its neighbour must not move twice.
        let moves: Vec<(Id, usize, [f64; 2])> = lines
            .iter()
            .filter_map(|&l| self.layer.line(l))
            .flat_map(|l| {
                l.points
                    .iter()
                    .enumerate()
                    .map(|(i, q)| (l.id, i, [q[0] + by[0], q[1] + by[1]]))
            })
            .collect();
        for (line, index, to) in moves {
            self.move_point(line, index, to)?;
        }
        for stop in &mut self.layer.stops {
            if stop.lanes.iter().any(|l| ids.contains(l)) {
                for q in &mut stop.points {
                    *q = [round(q[0] + by[0]), round(q[1] + by[1])];
                }
            }
        }
        Ok(())
    }

    fn delete_lane(&mut self, id: Id) -> Result<(), String> {
        let lane = self
            .layer
            .lane(id)
            .ok_or_else(|| format!("no lane {id}"))?
            .clone();
        self.layer.lanes.retain(|l| l.id != id);
        for l in &mut self.layer.lanes {
            l.next.retain(|&n| n != id);
            l.gives_way_to.retain(|&n| n != id);
            for side in [&mut l.left_lane, &mut l.right_lane, &mut l.opposite] {
                if *side == Some(id) {
                    *side = None;
                }
            }
            if l.next.is_empty() {
                l.dead_end = true;
            }
        }
        for line in [lane.left, lane.right] {
            if !self
                .layer
                .lanes
                .iter()
                .any(|l| l.left == line || l.right == line)
            {
                self.layer.lines.retain(|l| l.id != line);
            }
        }
        for s in &mut self.layer.stops {
            s.lanes.retain(|&l| l != id);
        }
        self.layer.stops.retain(|s| !s.lanes.is_empty());
        Ok(())
    }

    fn take_stop(&mut self, id: Id) -> Result<(), String> {
        let before = self.layer.stops.len();
        self.layer.stops.retain(|s| s.id != id);
        for l in &mut self.layer.lanes {
            if l.stop == Some(id) {
                l.stop = None;
            }
        }
        there(before != self.layer.stops.len(), "stop line", id)
    }

    /// A stop line across the lane nearest `at`: on the lane's end when near it.
    fn put_stop(&mut self, id: Id, at: [f64; 2]) -> Result<(), String> {
        if !finite(&[at]) {
            return Err("a place must be numbers".into());
        }
        let map = self.layer.map();
        let (lane, centre, place, way, _) = map
            .lanelets()
            .filter_map(|l| {
                let centre: Vec<[f64; 2]> = l.centre.iter().map(|q| [q.x, q.y]).collect();
                let (off, place, way) = nearest(&centre, at)?;
                Some((l.id, centre, place, way, off))
            })
            .min_by(|a, b| a.4.total_cmp(&b.4))
            .filter(|n| n.4 <= STOP_NEAR)
            .ok_or("no lane here: draw the lane first, then its stop line")?;
        let item = self.layer.lane(lane).ok_or("no such lane")?.clone();
        if let Some(stop) = item.stop {
            return Err(format!("lane {lane} has a stop line already ({stop})"));
        }
        let near_end = centre
            .last()
            .is_some_and(|&e| apart(e, place) <= STOP_AT_END);
        let points = match self.edges(&item, End::Finish) {
            Some([left, right]) if near_end => vec![left.2, right.2],
            _ => [1.0, -1.0]
                .map(|side| {
                    [
                        round(place[0] - way[1] * STOP_HALF * side),
                        round(place[1] + way[0] * STOP_HALF * side),
                    ]
                })
                .to_vec(),
        };
        self.layer.stops.push(StopItem {
            id,
            lanes: vec![lane],
            points,
        });
        if let Some(l) = self.layer.lanes.iter_mut().find(|l| l.id == lane) {
            l.stop = Some(id);
        }
        Ok(())
    }

    /// A stop line drawn from edge to edge at its lane's end follows that end.
    fn stops_onto_ends(&mut self) {
        let bars: Vec<(usize, Vec<[f64; 2]>)> = self
            .layer
            .stops
            .iter()
            .enumerate()
            .filter_map(|(k, s)| {
                let lane = self.layer.lane(*s.lanes.first()?)?;
                let [left, right] = self.edges(lane, End::Finish)?;
                // One end still there: it was on this end, and the other end moved.
                let held = [left.2, right.2]
                    .iter()
                    .zip(&s.points)
                    .any(|(a, b)| apart(*a, *b) <= lanelet_map::validate::MEET);
                (held && s.points.len() == 2 && s.lanes.len() == 1)
                    .then(|| (k, vec![left.2, right.2]))
            })
            .collect();
        for (k, points) in bars {
            self.layer.stops[k].points = points;
        }
    }
}

fn there(found: bool, what: &str, id: impl std::fmt::Display) -> Result<(), String> {
    found.then_some(()).ok_or_else(|| format!("no {what} {id}"))
}

/// The nearest place on a line: (how far, where, the way the line runs there).
fn nearest(line: &[[f64; 2]], at: [f64; 2]) -> Option<(f64, [f64; 2], [f64; 2])> {
    line.windows(2)
        .filter_map(|w| {
            let (a, b) = (p(w[0]), p(w[1]));
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let long = dx.hypot(dy);
            if long < 1e-6 {
                return None;
            }
            let t = (((at[0] - a.x) * dx + (at[1] - a.y) * dy) / (long * long)).clamp(0.0, 1.0);
            let place = [a.x + t * dx, a.y + t * dy];
            Some((apart(place, at), place, [dx / long, dy / long]))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lane(points: &[[f64; 2]], two_way: bool) -> RoadEdit {
        RoadEdit::AddLane {
            points: points.to_vec(),
            width_m: 3.0,
            two_way,
        }
    }

    fn errors(r: &Roads) -> usize {
        lanelet_map::validate::validate(&r.layer, &Checks::default())
            .errors()
            .count()
    }

    #[test]
    fn a_lane_has_its_edges_on_its_own_left_and_right() {
        let mut r = Roads::default();
        r.apply(&lane(&[[0.0, 0.0], [20.0, 0.0]], false))
            .expect("drawn");
        let l = &r.layer.lanes[0];
        assert_eq!(r.layer.line(l.left).expect("left").points[0], [0.0, 1.5]);
        assert_eq!(
            r.layer.line(l.right).expect("right").points[1],
            [20.0, -1.5]
        );
        assert!(l.dead_end);
        let map = r.layer.map();
        assert_eq!(map.nearest(10.0, 0.0), Some(l.id));
    }

    #[test]
    fn two_ways_share_the_middle_and_run_against_each_other() {
        let mut r = Roads::default();
        r.apply(&lane(&[[0.0, 0.0], [20.0, 0.0]], true))
            .expect("drawn");
        let map = r.layer.map();
        let ends: Vec<(f64, f64, f64)> = map
            .lanelets()
            .map(|l| {
                let (a, b) = (l.centre[0], l.centre[l.centre.len() - 1]);
                (a.x, b.x, a.y)
            })
            .collect();
        // Driving on the right: the one going east is on the south side.
        assert_eq!(ends, [(0.0, 20.0, -1.5), (20.0, 0.0, 1.5)]);
        assert_eq!(errors(&r), 0);
    }

    #[test]
    fn a_road_drawn_in_two_pieces_is_one_road_both_ways() {
        let mut r = Roads::default();
        r.apply(&lane(&[[0.0, 0.0], [20.0, 0.0]], true))
            .expect("first");
        r.apply(&lane(&[[20.6, 0.4], [40.0, 10.0]], true))
            .expect("second");
        let ids: Vec<Id> = r.layer.lanes.iter().map(|l| l.id).collect();
        assert_eq!(r.layer.lanes[0].next, [ids[2]]);
        assert_eq!(r.layer.lanes[3].next, [ids[1]]);
        let map = r.layer.map();
        assert_eq!(map.route(ids[0], ids[2]), Some(vec![ids[0], ids[2]]));
        // Its middle's joint dragged: both pieces follow, still no gap.
        let middle = r.layer.lanes[0].left;
        r.apply(&RoadEdit::MovePoint {
            line: middle,
            index: 1,
            to: [21.0, 0.5],
        })
        .expect("moved");
        assert_eq!(errors(&r), 0);
        // Far from everything: not joined.
        r.apply(&lane(&[[100.0, 0.0], [120.0, 0.0]], false))
            .expect("third");
        assert!(r.layer.lanes[4].dead_end);
    }

    #[test]
    fn a_stop_line_goes_on_the_lanes_end_and_follows_it() {
        let mut r = Roads::default();
        assert!(r.apply(&RoadEdit::AddStop { at: [18.0, 0.0] }).is_err());
        r.apply(&lane(&[[0.0, 0.0], [20.0, 0.0]], false))
            .expect("lane");
        r.apply(&RoadEdit::AddStop { at: [18.0, 0.5] })
            .expect("stop");
        let id = r.layer.stops[0].id;
        assert_eq!(r.layer.stops[0].points, [[20.0, 1.5], [20.0, -1.5]]);
        let stops = r.stops();
        assert_eq!((stops[0].x, stops[0].y, stops[0].heading), (20.0, 0.0, 0.0));
        assert!(
            r.apply(&RoadEdit::AddStop { at: [5.0, 0.0] }).is_err(),
            "one a lane"
        );
        let lane = r.layer.lanes[0].clone();
        r.apply(&RoadEdit::MoveLane {
            id: lane.id,
            by: [1.0, 2.0],
        })
        .expect("moved");
        assert_eq!(r.layer.stops[0].points[0], [21.0, 3.5]);
        r.apply(&RoadEdit::MovePoint {
            line: lane.left,
            index: 1,
            to: [22.0, 3.5],
        })
        .expect("dragged");
        assert_eq!(r.layer.stops[0].points[0], [22.0, 3.5]);
        // Halfway along: across the lane, which runs on.
        r.apply(&RoadEdit::MoveStop {
            id,
            to: [10.0, 2.0],
        })
        .expect("moved");
        assert_eq!(errors(&r), 0);
        r.apply(&RoadEdit::DeleteStop { id }).expect("gone");
        assert!(r.layer.lanes[0].stop.is_none() && r.layer.stops.is_empty());
    }

    #[test]
    fn a_lane_deleted_leaves_no_loose_ends() {
        let mut r = Roads::default();
        r.apply(&lane(&[[0.0, 0.0], [20.0, 0.0]], true))
            .expect("lane");
        r.apply(&lane(&[[20.0, 0.0], [40.0, 0.0]], true))
            .expect("lane");
        r.apply(&RoadEdit::AddStop { at: [39.0, -1.5] })
            .expect("stop");
        let gone = r.layer.lanes[2].id;
        r.apply(&RoadEdit::DeleteLane { id: gone })
            .expect("deleted");
        assert_eq!(errors(&r), 0);
        assert!(r.layer.stops.is_empty());
        assert_eq!((r.layer.lanes.len(), r.layer.lines.len()), (3, 5));
        assert!(r.layer.lanes[0].dead_end);
        assert!(r.apply(&RoadEdit::DeleteLane { id: gone }).is_err());
    }

    #[test]
    fn what_makes_no_sense_changes_nothing() {
        let mut r = Roads::default();
        r.apply(&lane(&[[0.0, 0.0], [20.0, 0.0]], false))
            .expect("lane");
        let was = r.clone();
        for bad in [
            lane(&[[0.0, 0.0]], false),
            lane(&[[0.0, 0.0], [f64::NAN, 0.0]], false),
            RoadEdit::AddLane {
                points: vec![[0.0, 0.0], [9.0, 0.0]],
                width_m: 30.0,
                two_way: false,
            },
            // Its left edge dragged over its right one.
            RoadEdit::MovePoint {
                line: r.layer.lanes[0].left,
                index: 1,
                to: [20.0, -9.0],
            },
            RoadEdit::DeleteSign { id: 4 },
        ] {
            assert!(r.apply(&bad).is_err(), "{bad:?}");
            assert_eq!(r, was);
        }
    }
}

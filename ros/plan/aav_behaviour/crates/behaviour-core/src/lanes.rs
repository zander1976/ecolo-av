//! The lane map: which lane the car drives in, so the road ahead's line is the lane's
//! centre (`aav_description/lane_map.py`: the parts the behaviour node uses).
//!
//! ```text
//!    ══════════════════════════════  left kerb   ─┐
//!    ── ── ── ── ── ── ── ── ── ──   centre line  │ left_hard
//!    ● ──────── the car's lane centre ───────►    ┼─ left_soft = right_soft = lane / 2
//!    ─────────────────────────────   edge line  ──┤ right_soft
//!    ══════════════════════════════  right kerb ──┘ right_hard
//! ```
//!
//! | The road | The car's lane |
//! |---|---|
//! | one lane | the whole lane: the road's centre |
//! | two-way, `n` lanes | the rightmost of the `n / 2` its way, as the car faces |
//! | one-way, `n` lanes | the rightmost |

use std::collections::HashMap;
use std::f64::consts::PI;
use std::fmt;
use std::path::Path;

use lanelet_map::{LaneLayer, LaneletMap, LayerError};
use serde_json::Value;

use crate::paths::Point;
use crate::road::{resample, RoadError, Strip};
use crate::stop_lines::MapStop;
use crate::{hypot, py_max, py_min, py_sum};

/// m: one lane, when the file doesn't say how many.
pub const LANE_WIDTH: f64 = 3.5;
/// m: kerb to edge line.
pub const EDGE_INSET: f64 = 0.5;
/// rad: the route and the road agree within this, or it's not that road (45°, as
/// Python's `math.radians`).
pub const MAX_TURN: f64 = 45.0 * (PI / 180.0);
/// m: the index's squares.
pub const CELL: f64 = 20.0;
/// m each side: the lane line eases from one road to the next over this.
pub const SMOOTH: f64 = 3.0;
/// m beyond the kerb a route point may be and still be on the road.
pub const MARGIN: f64 = 0.5;
/// m left of its lane's centre a route point is, while the planner passes something
/// parked, before it counts as the pass.
pub const PASS_LEFT: f64 = 0.2;

/// One road: its centre line (map frame, m), its width kerb to kerb, how its lanes run.
#[derive(Debug, Clone, PartialEq)]
pub struct Road {
    /// Its name (or its kind).
    pub name: String,
    /// The centre line.
    pub points: Vec<Point>,
    /// m, kerb to kerb.
    pub width: f64,
    /// Every lane, both ways; 0: width / LANE_WIDTH, rounded.
    pub lanes: i64,
    /// One way.
    pub oneway: bool,
    /// m from the kerb to the edge line.
    pub edge_inset: f64,
}

impl Road {
    /// How many lanes, both ways.
    #[must_use]
    pub fn lane_count(&self) -> i64 {
        if self.lanes > 0 {
            self.lanes
        } else {
            // Python's round(): halves to even.
            ((self.width / LANE_WIDTH).round_ties_even() as i64).max(1)
        }
    }
}

/// The car's lane at one place: where its centre is, and its edges (m, all positive).
#[derive(Debug, Clone, PartialEq)]
pub struct Lane {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad: the way the car drives it.
    pub heading: f64,
    /// m.
    pub left_soft: f64,
    /// m.
    pub right_soft: f64,
    /// m.
    pub left_hard: f64,
    /// m.
    pub right_hard: f64,
    /// The road's name.
    pub road: String,
}

impl Lane {
    fn edge(&self, edge: Edge) -> f64 {
        match edge {
            Edge::LeftHard => self.left_hard,
            Edge::RightHard => self.right_hard,
            Edge::LeftSoft => self.left_soft,
            Edge::RightSoft => self.right_soft,
        }
    }
}

/// (the car's lane centre, its width): metres right of the road's centre (+ = right).
#[must_use]
pub fn lane_offset(road: &Road) -> (f64, f64) {
    let painted = road.width - 2.0 * road.edge_inset;
    let n = road.lane_count();
    if n <= 1 {
        return (0.0, painted);
    }
    let width = if road.oneway {
        painted / n as f64
    } else {
        (painted / 2.0) / (n / 2).max(1) as f64
    };
    (painted / 2.0 - width / 2.0, width)
}

fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

fn cell(v: f64) -> i64 {
    (v / CELL).floor() as i64
}

/// The roads, with a grid index so a lookup reads only the segments near a point; or the
/// lane layer's lanes (`lanemap:=`, [`LaneMap::from_lanemap`]): each lane its own bounds.
#[derive(Debug, Clone, Default)]
pub struct LaneMap {
    roads: Vec<Road>,
    /// (i, j) -> (road, segment), in the order they were added.
    cells: HashMap<(i64, i64), Vec<(usize, usize)>>,
    /// The lane layer's lanes, when it came from one (then `roads` is empty).
    lanes: Option<Box<LaneletMap>>,
}

impl LaneMap {
    /// The map of these roads (a road with fewer than two points, or no width, is left out).
    #[must_use]
    pub fn new(roads: Vec<Road>) -> Self {
        let roads: Vec<Road> = roads
            .into_iter()
            .filter(|r| r.points.len() >= 2 && r.width > 0.0)
            .collect();
        let mut cells: HashMap<(i64, i64), Vec<(usize, usize)>> = HashMap::new();
        for (ri, road) in roads.iter().enumerate() {
            let pad = road.width / 2.0 + MARGIN;
            for (si, w) in road.points.windows(2).enumerate() {
                let (a, b) = (w[0], w[1]);
                let (x0, x1) = (py_min(a.0, b.0), py_max(a.0, b.0));
                let (y0, y1) = (py_min(a.1, b.1), py_max(a.1, b.1));
                for i in cell(x0 - pad)..=cell(x1 + pad) {
                    for j in cell(y0 - pad)..=cell(y1 + pad) {
                        cells.entry((i, j)).or_default().push((ri, si));
                    }
                }
            }
        }
        LaneMap {
            roads,
            cells,
            lanes: None,
        }
    }

    /// The map of a lane layer's lanes (`lanelet_map::LaneLayer::map`): the car's lane is
    /// the lane it is in driven its way (`LaneletMap::lane_at`), its soft edges its own
    /// lines, its hard ones across the lanes beside to a kerb (the lane layer plan, step 4).
    #[must_use]
    pub fn from_lanemap(map: LaneletMap) -> Self {
        LaneMap {
            roads: Vec::new(),
            cells: HashMap::new(),
            lanes: Some(Box::new(map)),
        }
    }

    /// The lane layer's lanes, if it came from one.
    #[must_use]
    pub fn lanemap(&self) -> Option<&LaneletMap> {
        self.lanes.as_deref()
    }

    /// What it holds, for a log line: "N roads (lanes.yaml)" or "N lanes (the lane layer)".
    #[must_use]
    pub fn describe(&self) -> String {
        match &self.lanes {
            Some(m) => format!("{} lanes (the lane layer)", m.lanelets().count()),
            None => format!("{} roads (lanes.yaml)", self.roads.len()),
        }
    }

    /// The names of the roads whose tarmac holds (x, y) ([`LaneMap::roads_at`]'s), or of
    /// the streets whose lanes hold it (the lane layer): two or more is a junction.
    #[must_use]
    pub fn road_names_at(&self, x: f64, y: f64) -> Vec<String> {
        match &self.lanes {
            Some(m) => m.roads_at(x, y, MARGIN),
            None => self
                .roads_at(x, y)
                .into_iter()
                .map(|r| r.name.clone())
                .collect(),
        }
    }

    /// The roads.
    #[must_use]
    pub fn roads(&self) -> &[Road] {
        &self.roads
    }

    /// Every road whose tarmac (plus MARGIN) holds (x, y), whichever way it runs, each once,
    /// in the index's order (lane_map.py's `roads_at`). Two or more: a junction, or roads
    /// drawn over each other.
    #[must_use]
    pub fn roads_at(&self, x: f64, y: f64) -> Vec<&Road> {
        let mut found: Vec<&Road> = Vec::new();
        let Some(near) = self.cells.get(&(cell(x), cell(y))) else {
            return found;
        };
        for &(ri, si) in near {
            let road = &self.roads[ri];
            if found.iter().any(|r| std::ptr::eq(*r, road)) {
                continue;
            }
            let (a, b) = (road.points[si], road.points[si + 1]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let n2 = dx * dx + dy * dy;
            let along = if n2 > 1e-12 {
                ((x - a.0) * dx + (y - a.1) * dy) / n2
            } else {
                0.0
            };
            let t = py_max(0.0, py_min(1.0, along));
            if hypot(x - a.0 - t * dx, y - a.1 - t * dy) <= road.width / 2.0 + MARGIN {
                found.push(road);
            }
        }
        found
    }

    /// Whether the car's lane at (x, y), driving at `heading`, has traffic beside it going
    /// the other way: lanes.yaml's road `road` isn't one-way; on the lane layer, the lane
    /// has an `opposite` (22 Dec: the layer has no roads list, so with it the pass never
    /// found the oncoming lane, and the car pulled out without waiting for its gap).
    #[must_use]
    pub fn two_way_at(&self, x: f64, y: f64, heading: f64, road: &str) -> bool {
        match &self.lanes {
            Some(m) => m
                .lane_at(x, y, heading, MAX_TURN, MARGIN)
                .is_some_and(|l| m.sides(l.lanelet).opposite.is_some()),
            None => self.roads.iter().any(|r| r.name == road && !r.oneway),
        }
    }

    /// The car's lane at (x, y), driving at `heading` (rad), or `None` off every road.
    ///
    /// The road is the nearest whose tarmac (plus MARGIN) holds the point and that runs
    /// within MAX_TURN of `heading`, either way along it.
    #[must_use]
    pub fn lane_at(&self, x: f64, y: f64, heading: f64) -> Option<Lane> {
        if let Some(m) = &self.lanes {
            return m.lane_at(x, y, heading, MAX_TURN, MARGIN).map(|l| Lane {
                x: l.x,
                y: l.y,
                heading: l.heading,
                left_soft: l.left_soft,
                right_soft: l.right_soft,
                left_hard: l.left_hard,
                right_hard: l.right_hard,
                road: l.road,
            });
        }
        let mut best: Option<(f64, &Road, f64, f64, f64)> = None;
        for &(ri, si) in self.cells.get(&(cell(x), cell(y)))? {
            let road = &self.roads[ri];
            let (a, b) = (road.points[si], road.points[si + 1]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let n2 = dx * dx + dy * dy;
            if n2 < 1e-12 {
                continue;
            }
            let t = py_max(0.0, py_min(1.0, ((x - a.0) * dx + (y - a.1) * dy) / n2));
            let (fx, fy) = (a.0 + t * dx, a.1 + t * dy);
            let d = hypot(x - fx, y - fy);
            if d > road.width / 2.0 + MARGIN {
                continue;
            }
            let direction = dy.atan2(dx);
            let turn = wrap(heading - direction);
            let along = if turn.abs() <= MAX_TURN {
                true
            } else if turn.abs() >= PI - MAX_TURN {
                false
            } else {
                continue;
            };
            if best.is_none_or(|b| d < b.0) {
                let way = if along {
                    direction
                } else {
                    wrap(direction + PI)
                };
                best = Some((d, road, fx, fy, way));
            }
        }
        let (_, road, fx, fy, way) = best?;
        let (right, width) = lane_offset(road);
        // Right of the way the car drives: (sin, -cos) of its heading.
        let (cx, cy) = (fx + right * way.sin(), fy - right * way.cos());
        let half = road.width / 2.0;
        Some(Lane {
            x: cx,
            y: cy,
            heading: way,
            left_soft: width / 2.0,
            right_soft: width / 2.0,
            left_hard: half + right,
            right_hard: half - right,
            road: road.name.clone(),
        })
    }
}

/// A lanes.yaml that can't be read.
#[derive(Debug)]
pub enum LanesError {
    /// The file.
    Read(std::io::Error),
    /// Its YAML.
    Yaml(serde_saphyr::Error),
    /// A road's field.
    Field {
        /// Which road (0 the first).
        road: usize,
        /// What is wrong.
        what: String,
    },
    /// A stop's field (`stops`: x, y, heading).
    Stop {
        /// Which stop (0 the first).
        stop: usize,
        /// What is missing.
        what: String,
    },
}

impl fmt::Display for LanesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LanesError::Read(e) => write!(f, "lanes.yaml: {e}"),
            LanesError::Yaml(e) => write!(f, "lanes.yaml: {e}"),
            LanesError::Field { road, what } => write!(f, "lanes.yaml, road {road}: {what}"),
            LanesError::Stop { stop, what } => write!(f, "lanes.yaml, stop {stop}: {what}"),
        }
    }
}

impl std::error::Error for LanesError {}

fn number(v: &Value) -> Option<f64> {
    v.as_f64().or_else(|| v.as_i64().map(|i| i as f64))
}

/// The lane map in a lanes.yaml (the format in lane_map.py's docstring).
///
/// # Errors
///
/// [`LanesError`] if the file can't be read, isn't YAML, or a road lacks its points or width.
pub fn load(path: impl AsRef<Path>) -> Result<LaneMap, LanesError> {
    let text = std::fs::read_to_string(path).map_err(LanesError::Read)?;
    from_yaml(&text)
}

/// The lane map from lanes.yaml's text.
///
/// # Errors
///
/// As [`load`].
pub fn from_yaml(text: &str) -> Result<LaneMap, LanesError> {
    let data: Value = serde_saphyr::from_str(text).map_err(LanesError::Yaml)?;
    let mut roads = Vec::new();
    let list = match data.get("roads") {
        Some(Value::Array(list)) => list.as_slice(),
        _ => &[],
    };
    for (i, r) in list.iter().enumerate() {
        let field = |what: &str| LanesError::Field {
            road: i,
            what: what.to_string(),
        };
        // str(r.get('name') or r.get('kind', '')).
        let text_of = |v: Option<&Value>| match v {
            Some(Value::String(s)) => s.clone(),
            Some(Value::Number(n)) => n.to_string(),
            _ => String::new(),
        };
        let mut name = text_of(r.get("name"));
        if name.is_empty() {
            name = text_of(r.get("kind"));
        }
        let points = r
            .get("points")
            .and_then(Value::as_array)
            .ok_or_else(|| field("no points"))?
            .iter()
            .map(|p| {
                let xy = p.as_array()?;
                Some((number(xy.first()?)?, number(xy.get(1)?)?))
            })
            .collect::<Option<Vec<Point>>>()
            .ok_or_else(|| field("a point isn't [x, y]"))?;
        let width = r
            .get("width")
            .and_then(number)
            .ok_or_else(|| field("no width"))?;
        let lanes = match r.get("lanes") {
            None | Some(Value::Null) => 0,
            Some(v) => number(v)
                .ok_or_else(|| field("lanes isn't a number"))?
                .trunc() as i64,
        };
        let oneway = r.get("oneway").and_then(Value::as_bool).unwrap_or(false);
        let edge_inset = match r.get("edge_inset") {
            None | Some(Value::Null) => EDGE_INSET,
            Some(v) => number(v).ok_or_else(|| field("edge_inset isn't a number"))?,
        };
        roads.push(Road {
            name,
            points,
            width,
            lanes,
            oneway,
            edge_inset,
        });
    }
    Ok(LaneMap::new(roads))
}

/// The lane layer in a tiles folder (`lanemap:=`): its lanes as a [`LaneMap`], and its
/// stop lines as map stops (each line's middle, the way its first lane runs at its end).
/// A lot's aisles (`kind: parking_aisle`) are left out of the lanes; their stop lines stay.
/// Loaded whole and validated: a folder without the layer, a tile missing or bad, or a
/// validator error is an error (the node refuses to start); the warnings come back.
///
/// # Errors
///
/// [`LayerError`], as `lanelet_map::LaneLayer::load_checked`.
pub fn load_lanemap(
    dir: impl AsRef<Path>,
) -> Result<(LaneMap, Vec<MapStop>, lanelet_map::Report), LayerError> {
    let (mut layer, report) =
        LaneLayer::load_checked(dir.as_ref(), &lanelet_map::Checks::default())?;
    let whole = layer.map();
    let stops = layer
        .stops
        .iter()
        .filter_map(|s| {
            let (a, b) = (s.points.first()?, s.points.last()?);
            let lane = whole.lanelet(*s.lanes.first()?)?;
            let heading = match lane.centre.as_slice() {
                [.., p, q] => (q.y - p.y).atan2(q.x - p.x),
                _ => return None,
            };
            Some(MapStop {
                at: ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0),
                heading,
            })
        })
        .collect();
    // A lot's aisles are the lattice's to drive, as in the planner (`LaneRouter::from_layer`):
    // the car isn't in a lane there, and an aisle's end must not end the road ahead. Its
    // stop lines (a lot's way out) stay.
    layer.lanes.retain(|lane| !lane.is_parking_aisle());
    Ok((LaneMap::from_lanemap(layer.map()), stops, report))
}

/// The stop lines in a lanes.yaml (`stops`: x, y in m, heading in rad, the way the
/// traffic that stops drives; `tools/campus_world.py` writes the campus's). None: empty.
///
/// # Errors
///
/// [`LanesError`] if the file can't be read, isn't YAML, or a stop lacks x, y or heading.
pub fn load_stops(path: impl AsRef<Path>) -> Result<Vec<MapStop>, LanesError> {
    let text = std::fs::read_to_string(path).map_err(LanesError::Read)?;
    stops_from_yaml(&text)
}

/// The stop lines from lanes.yaml's text.
///
/// # Errors
///
/// As [`load_stops`].
pub fn stops_from_yaml(text: &str) -> Result<Vec<MapStop>, LanesError> {
    let data: Value = serde_saphyr::from_str(text).map_err(LanesError::Yaml)?;
    let list = match data.get("stops") {
        Some(Value::Array(list)) => list.as_slice(),
        _ => &[],
    };
    list.iter()
        .enumerate()
        .map(|(i, s)| {
            let get = |key: &str| {
                s.get(key).and_then(number).ok_or_else(|| LanesError::Stop {
                    stop: i,
                    what: format!("no {key}"),
                })
            };
            Ok(MapStop {
                at: (get("x")?, get("y")?),
                heading: get("heading")?,
            })
        })
        .collect()
}

/// m (x, y) is left of the lane's centre (+ left), the way the lane runs.
fn left_of(lane: &Lane, x: f64, y: f64) -> f64 {
    (x - lane.x) * -lane.heading.sin() + (y - lane.y) * lane.heading.cos()
}

/// Where a route point goes in [`lane_line`].
#[derive(Debug, Clone, PartialEq)]
enum Target {
    /// Off every road: it stays.
    Off,
    /// Part of a pass: it stays.
    Passing,
    /// On this road's lane centre.
    Road(String),
}

/// The car's lane centre along the route ahead of the car: points, map frame.
///
/// Each route point ahead (from the car's foot, every `spacing` m, `smooth` m past
/// `length`) moves onto its lane's centre. Off every road it stays where the route is.
/// Where the road changes, the points are averaged over `smooth` m each side (less near
/// the line's ends, as much each side). `passing`:
/// a point more than PASS_LEFT left of its lane's centre stays where the route is.
///
/// # Errors
///
/// [`RoadError::Spacing`] unless `spacing` > 0.
pub fn lane_line(
    lanes: &LaneMap,
    route: &[Point],
    car: Point,
    spacing: f64,
    length: f64,
    smooth: f64,
    passing: bool,
) -> Result<Vec<Point>, RoadError> {
    let ahead = resample(route, car.0, car.1, spacing, length + smooth)?;
    let targets: Vec<(f64, f64, Target)> = ahead
        .iter()
        .map(|&(x, y, h)| match lanes.lane_at(x, y, h) {
            None => (x, y, Target::Off),
            Some(lane) if passing && left_of(&lane, x, y) > PASS_LEFT => (x, y, Target::Passing),
            Some(lane) => (lane.x, lane.y, Target::Road(lane.road)),
        })
        .collect();
    let k = (smooth / spacing).round_ties_even().max(0.0) as usize;
    let out = targets
        .iter()
        .enumerate()
        .map(|(i, (x, y, road))| {
            // As wide each side, so the line still starts at the car and ends at the
            // route's end (22 Dec: one-sided at the end, it pulled a goal off every road
            // 1.5 m back, and the car stopped short of it).
            let half = k.min(i).min(targets.len() - 1 - i);
            let window = &targets[i - half..=i + half];
            if window.iter().all(|w| w.2 == *road) {
                (*x, *y)
            } else {
                let n = window.len() as f64;
                (
                    py_sum(window.iter().map(|w| w.0)) / n,
                    py_sum(window.iter().map(|w| w.1)) / n,
                )
            }
        })
        .collect();
    Ok(out)
}

/// m the point (x, y) is left of its lane's centre, the car heading `heading` (right: -), or
/// `None` off every road.
#[must_use]
pub fn left_of_lane(lanes: &LaneMap, x: f64, y: f64, heading: f64) -> Option<f64> {
    lanes
        .lane_at(x, y, heading)
        .map(|lane| left_of(&lane, x, y))
}

/// Where a line leaves its lane into the oncoming one: (m along the line from its first
/// point, where it goes out, where it is back), or `None`.
///
/// A point counts where it is more than PASS_LEFT left of its lane's centre on a two-way
/// road (lane_line's test); on a one-way road there is no oncoming lane. The heading at each
/// point is the line's own.
#[must_use]
pub fn pass_stretch(lanes: &LaneMap, line: &[Point]) -> Option<(f64, f64)> {
    let mut along = 0.0;
    let mut stretch: Option<(f64, f64)> = None;
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let heading = (b.1 - a.1).atan2(b.0 - a.0);
        let out = lanes.lane_at(a.0, a.1, heading).is_some_and(|lane| {
            lanes.two_way_at(a.0, a.1, heading, &lane.road) && left_of(&lane, a.0, a.1) > PASS_LEFT
        });
        if out {
            stretch = Some(stretch.map_or((along, along), |(s0, _)| (s0, along)));
        }
        along += hypot(b.0 - a.0, b.1 - a.1);
    }
    stretch
}

/// The most (m) a line moves left along itself, against its lane's centre: 0 for one that
/// only comes back into its lane, a pass's width for one that pulls out.
#[must_use]
pub fn pulls_out(lanes: &LaneMap, line: &[Point]) -> f64 {
    let mut least = f64::INFINITY;
    line.windows(2)
        .filter_map(|w| {
            let (a, b) = (w[0], w[1]);
            left_of_lane(lanes, a.0, a.1, (b.1 - a.1).atan2(b.0 - a.0))
        })
        .fold(0.0, |most, left| {
            least = least.min(left);
            f64::max(most, left - least)
        })
}

/// Whether a line (the plan ahead, from the car) is on no road of the map for its first
/// `upto` m: a lot's, not a road's, from where the car is (22 Dec). Each point's heading
/// is the line's own there. An empty line is on none.
#[must_use]
pub fn off_every_road(lanes: &LaneMap, line: &[Point], upto: f64) -> bool {
    let mut along = 0.0;
    for w in line.windows(2) {
        if along > upto {
            break;
        }
        let (a, b) = (w[0], w[1]);
        let heading = (b.1 - a.1).atan2(b.0 - a.0);
        if lanes.lane_at(a.0, a.1, heading).is_some() {
            return false;
        }
        along += hypot(b.0 - a.0, b.1 - a.1);
    }
    true
}

/// Where a line (the plan ahead, from the car) leaves its lane: (m along where it goes
/// out, where it is back), or `None` (TODO 0.8 5e: the wait behind traffic ends before
/// it, whichever way the planner goes round: its pass or the lattice).
///
/// A point is out more than `out` m from its lane's centre either side, or on no road (or
/// on none running its way). A stretch out from the line's start (the car already out)
/// is skipped: once out, the car carries on.
#[must_use]
pub fn leaves_lane(lanes: &LaneMap, line: &[Point], out: f64) -> Option<(f64, f64)> {
    let mut along = 0.0;
    let mut began_in = false;
    let mut stretch: Option<(f64, f64)> = None;
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let heading = (b.1 - a.1).atan2(b.0 - a.0);
        let is_out = lanes
            .lane_at(a.0, a.1, heading)
            .is_none_or(|lane| left_of(&lane, a.0, a.1).abs() > out);
        if !is_out {
            began_in = true;
        } else if began_in {
            stretch = Some(stretch.map_or((along, along), |(s0, _)| (s0, along)));
        }
        if !is_out && stretch.is_some() {
            break;
        }
        along += hypot(b.0 - a.0, b.1 - a.1);
    }
    stretch
}

/// The car's lane ahead, walked along the lane map itself from `start` (map, m) heading
/// `heading` (rad): a point every `spacing` m for `length` m, each the lane's centre a
/// step on along the lane's own way. It ends where the lane does (no road). Where the
/// plan leaves the lane (a pass, the lattice), this is where the lane goes on (TODO 0.8
/// 5e: what stands there is still in the lane).
#[must_use]
pub fn follow_lane(
    lanes: &LaneMap,
    start: Point,
    heading: f64,
    spacing: f64,
    length: f64,
) -> Vec<Point> {
    let mut out = Vec::new();
    if spacing <= 0.0 {
        return out;
    }
    let (mut at, mut way) = (start, heading);
    let mut walked = 0.0;
    while walked <= length {
        let Some(lane) = lanes.lane_at(at.0, at.1, way) else {
            break;
        };
        // On the lane's centre, the lane's way (either way along it: the nearer to ours).
        let turn = wrap(lane.heading - way);
        way = if turn.abs() <= PI / 2.0 {
            lane.heading
        } else {
            wrap(lane.heading + PI)
        };
        out.push((lane.x, lane.y));
        at = (lane.x + spacing * way.cos(), lane.y + spacing * way.sin());
        walked += spacing;
    }
    out
}

/// The four edges, in the Python's order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Edge {
    LeftHard,
    RightHard,
    LeftSoft,
    RightSoft,
}

/// The strip with its edges from the lane map: NaN where a point is on no road.
///
/// `passing`: a point more than PASS_LEFT left of its lane's centre has its left soft edge
/// opened to the hard one (the kerb).
#[must_use]
pub fn with_edges(mut strip: Strip, lanes: &LaneMap, passing: bool) -> Strip {
    if strip.is_empty() {
        return strip;
    }
    let n = strip.len();
    let mut edges = [
        Vec::with_capacity(n),
        Vec::with_capacity(n),
        Vec::with_capacity(n),
        Vec::with_capacity(n),
    ];
    let names = [
        Edge::LeftHard,
        Edge::RightHard,
        Edge::LeftSoft,
        Edge::RightSoft,
    ];
    for i in 0..n {
        let (x, y, h) = (strip.x[i], strip.y[i], strip.heading[i]);
        let lane = lanes.lane_at(x, y, h);
        for (k, name) in names.into_iter().enumerate() {
            let Some(lane) = &lane else {
                edges[k].push(f64::NAN);
                continue;
            };
            // The point may sit off the lane's centre: its edges are measured from where it is.
            let (nx, ny) = (-lane.heading.sin(), lane.heading.cos());
            let left = (x - lane.x) * nx + (y - lane.y) * ny;
            let edge = if passing && name == Edge::LeftSoft && left > PASS_LEFT {
                Edge::LeftHard
            } else {
                name
            };
            let is_left = matches!(name, Edge::LeftHard | Edge::LeftSoft);
            let value = lane.edge(edge) + if is_left { -left } else { left };
            edges[k].push(py_max(0.0, value));
        }
    }
    let [lh, rh, ls, rs] = edges;
    strip.left_hard = lh;
    strip.right_hard = rh;
    strip.left_soft = ls;
    strip.right_soft = rs;
    strip
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lanes_yaml_may_carry_its_stop_lines() {
        let text = "roads: []\nstops:\n- {x: 45.5, y: 0, heading: 1.25, road: East}\n";
        let stops = stops_from_yaml(text).expect("read");
        assert_eq!(stops.len(), 1);
        assert!((stops[0].at.0 - 45.5).abs() < 1e-12 && stops[0].at.1 == 0.0);
        assert!((stops[0].heading - 1.25).abs() < 1e-12);
        assert!(stops_from_yaml("roads: []\n").expect("none").is_empty());
        let bad = stops_from_yaml("stops:\n- {x: 1, y: 2}\n");
        assert!(
            matches!(bad, Err(LanesError::Stop { stop: 0, .. })),
            "{bad:?}"
        );
    }

    const TWO_WAY: &str =
        "roads:\n- name: road\n  width: 8.0\n  lanes: 2\n  points: [[-20.0, 0.0], [100.0, 0.0]]\n";

    /// TWO_WAY as a lane layer in a tiles folder: edge lines 3.5 m each side of a dashed
    /// middle, no kerbs drawn (so the hard edges sit EDGE_INSET past the edge lines, as
    /// lanes.yaml's kerbs do); east's lane stops at a line at x = 90.
    fn two_way_lanemap(name: &str) -> std::path::PathBuf {
        two_way_lanemap_kind(name, None)
    }

    /// TWO_WAY's lane layer, east's lane (the one with the stop) of `kind`.
    fn two_way_lanemap_kind(name: &str, kind: Option<&str>) -> std::path::PathBuf {
        use lanelet_map::yaml::{Grid, LaneItem, LineItem, StopItem};
        use lanelet_map::Paint;
        let dir = std::env::temp_dir().join(format!("behaviour-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let line = |id, paint, y: f64| LineItem {
            id,
            paint,
            points: vec![[-20.0, y], [100.0, y]],
        };
        let layer = LaneLayer {
            lines: vec![
                line(1, Paint::Solid, -3.5),
                line(2, Paint::Dashed, 0.0),
                line(3, Paint::Solid, 3.5),
            ],
            lanes: vec![
                LaneItem {
                    id: 10,
                    left: 2,
                    right: 1,
                    opposite: Some(11),
                    dead_end: true,
                    stop: Some(90),
                    road: Some("road".into()),
                    kind: kind.map(Into::into),
                    ..LaneItem::default()
                },
                LaneItem {
                    id: 11,
                    left: 2,
                    right: 3,
                    reversed: true,
                    opposite: Some(10),
                    dead_end: true,
                    road: Some("road".into()),
                    ..LaneItem::default()
                },
            ],
            stops: vec![StopItem {
                id: 90,
                lanes: vec![10],
                points: vec![[90.0, -3.5], [90.0, 0.0]],
            }],
        };
        let grid = Grid {
            origin: [-64.0, -64.0],
            size: 64.0,
        };
        let files = layer.write_folder(&dir, &grid).unwrap();
        std::fs::write(
            dir.join("chunks.yaml"),
            format!("version: 3\norigin: [-64.0, -64.0]\nsize: 64.0\nlayers: {{lanemap: {files}}}\nnext_id: 100\njoined: []\n"),
        )
        .unwrap();
        dir
    }

    #[test]
    fn the_lane_layer_gives_the_same_lane_edges_and_stops_as_lanes_yaml() {
        let yaml = from_yaml(TWO_WAY).unwrap();
        let dir = two_way_lanemap("same");
        let (layer, stops, report) = load_lanemap(&dir).expect("the lane layer loads");
        assert!(report.ok(), "{:?}", report.problems);
        assert!(layer.lanemap().is_some() && layer.describe().starts_with("2 lanes"));
        for (x, y, heading) in [
            (10.0, -1.0, 0.0),
            (50.0, -2.5, 0.2),
            (10.0, 1.0, PI),
            (60.0, 2.0, -3.0),
        ] {
            let (a, b) = (
                yaml.lane_at(x, y, heading).unwrap(),
                layer.lane_at(x, y, heading).unwrap(),
            );
            let close = |p: f64, q: f64| (p - q).abs() < 1e-9;
            assert!(close(a.x, b.x) && close(a.y, b.y), "{a:?} {b:?}");
            assert!(close(a.heading, b.heading), "{a:?} {b:?}");
            for (p, q) in [
                (a.left_soft, b.left_soft),
                (a.right_soft, b.right_soft),
                (a.left_hard, b.left_hard),
                (a.right_hard, b.right_hard),
            ] {
                assert!(close(p, q), "{a:?} {b:?}");
            }
            assert_eq!(b.road, "road");
        }
        assert!(layer.lane_at(10.0, 9.0, 0.0).is_none());
        assert_eq!(layer.road_names_at(10.0, -1.0), vec!["road".to_string()]);
        // The stop line's middle, the way east's lane runs.
        assert_eq!(stops.len(), 1);
        assert!((stops[0].at.0 - 90.0).abs() < 1e-9 && (stops[0].at.1 + 1.75).abs() < 1e-9);
        assert!(stops[0].heading.abs() < 1e-9);
        let empty = std::env::temp_dir().join(format!("behaviour-none-{}", std::process::id()));
        std::fs::create_dir_all(&empty).unwrap();
        assert!(
            load_lanemap(&empty).is_err(),
            "a folder without the layer is refused"
        );
    }

    #[test]
    fn off_every_road_the_line_is_the_route_to_its_end() {
        // 22 Dec: a goal 2.9 m ahead in a lot; averaged one-sided, the line's end came 1.5 m
        // back and its start 1 m ahead of the car, and the car stopped short of the goal.
        let lanes = from_yaml(TWO_WAY).unwrap();
        let route = [(0.0, 50.0), (1.5, 50.5), (2.9, 51.0)];
        let line = lane_line(&lanes, &route, (0.0, 50.0), 0.5, 40.0, SMOOTH, false).unwrap();
        let ahead = resample(&route, 0.0, 50.0, 0.5, 40.0 + SMOOTH).unwrap();
        assert_eq!(line.len(), ahead.len());
        for (p, q) in line.iter().zip(&ahead) {
            assert!(
                (p.0 - q.0).abs() < 1e-12 && (p.1 - q.1).abs() < 1e-12,
                "{p:?} {q:?}"
            );
        }
    }

    #[test]
    fn where_the_route_leaves_its_road_the_line_still_ends_at_the_routes_end() {
        // East along the road's right lane, then off it to the north, ending there.
        let lanes = from_yaml(TWO_WAY).unwrap();
        let route = [(0.0, -1.0), (10.0, -1.0), (12.0, 10.0)];
        let line = lane_line(&lanes, &route, (0.0, -1.0), 0.5, 40.0, SMOOTH, false).unwrap();
        let (first, last) = (line[0], line[line.len() - 1]);
        assert!(
            (first.1 + 1.75).abs() < 1e-9,
            "starts on the lane's centre: {first:?}"
        );
        assert!(
            (last.0 - 12.0).abs() < 1e-9 && (last.1 - 10.0).abs() < 1e-9,
            "{last:?}"
        );
    }

    #[test]
    fn a_line_off_every_road_for_its_first_metres_is_a_lots() {
        let lanes = from_yaml(TWO_WAY).unwrap();
        // North of the road, from 40 m up: 20 m on no road.
        let north: Vec<Point> = (0..=20).map(|i| (10.0, 40.0 - f64::from(i))).collect();
        assert!(off_every_road(&lanes, &north, 10.0));
        // From 6 m above the road, down at 30 degrees onto it, then east along it.
        let (dx, dy) = (30f64.to_radians().cos(), -30f64.to_radians().sin());
        let mut join: Vec<Point> = (0..=15)
            .map(|i| (f64::from(i) * dx, 6.0 + f64::from(i) * dy))
            .take_while(|p| p.1 >= -1.75)
            .collect();
        let (x0, _) = *join.last().unwrap();
        join.extend((1..=10).map(|i| (x0 + f64::from(i), -1.75)));
        // Not a lot's within 10 m: it reaches the road.
        assert!(!off_every_road(&lanes, &join, 10.0));
        // ... but it is, looking only 2 m on (the road's 8 m wide tarmac is 2 m down it).
        assert!(off_every_road(&lanes, &join, 2.0));
        // Along the road: on it.
        let east: Vec<Point> = (0..20).map(|i| (f64::from(i), -1.75)).collect();
        assert!(!off_every_road(&lanes, &east, 10.0));
        assert!(off_every_road(&lanes, &[], 10.0));
    }

    #[test]
    fn a_lots_aisles_are_left_out_but_not_their_stops() {
        let dir = two_way_lanemap_kind("aisle", Some(lanelet_map::PARKING_AISLE));
        let (layer, stops, _) = load_lanemap(&dir).expect("the lane layer loads");
        // East's lane is an aisle: no lane there (the planner's lattice drives it), but its
        // stop line (a lot's way out) stays.
        assert!(layer.lane_at(10.0, -1.0, 0.0).is_none());
        assert_eq!(stops.len(), 1, "{stops:?}");
        // West's lane is a road's: still there.
        assert!(layer.lane_at(10.0, 1.0, PI).is_some());
    }

    #[test]
    fn the_car_drives_in_the_right_lane_whichever_way_it_goes() {
        let map = from_yaml(TWO_WAY).unwrap();
        let east = map.lane_at(10.0, 0.5, 0.0).unwrap();
        // Painted 7 m, two lanes of 3.5 m: the right one's centre 1.75 m right.
        assert!((east.y + 1.75).abs() < 1e-12 && east.heading == 0.0);
        let west = map.lane_at(10.0, 0.5, PI).unwrap();
        assert!((west.y - 1.75).abs() < 1e-12);
        assert!(map.lane_at(10.0, 0.5, PI / 2.0).is_none());
        assert!(map.lane_at(10.0, 9.0, 0.0).is_none());
    }

    #[test]
    fn the_line_moves_onto_the_lane_and_the_edges_follow() {
        let map = from_yaml(TWO_WAY).unwrap();
        let route = [(0.0, 0.0), (30.0, 0.0)];
        let line = lane_line(&map, &route, (0.0, 0.0), 0.5, 10.0, SMOOTH, false).unwrap();
        assert!(line.iter().all(|p| (p.1 + 1.75).abs() < 1e-12));
        let strip = Strip {
            spacing: 0.5,
            x: vec![5.0],
            y: vec![-1.75],
            heading: vec![0.0],
            ..Strip::default()
        };
        let s = with_edges(strip, &map, false);
        assert!((s.left_soft[0] - 1.75).abs() < 1e-12);
        assert!((s.left_hard[0] - 5.75).abs() < 1e-12 && (s.right_hard[0] - 2.25).abs() < 1e-12);
    }

    #[test]
    fn the_lane_layer_finds_the_pass_into_the_oncoming_lane_too() {
        let (layer, _, _) = load_lanemap(two_way_lanemap("pass")).unwrap();
        // In east's lane (y -1.75), over into west's from 6 m to 10 m, back 20-24 m.
        let line: Vec<Point> = (0..=30)
            .map(|i| {
                let x = f64::from(i);
                let over = py_min(py_max(x - 6.0, 0.0), 4.0) - py_min(py_max(x - 20.0, 0.0), 4.0);
                (x, -1.75 + 3.5 * over / 4.0)
            })
            .collect();
        let (s0, s1) = pass_stretch(&layer, &line).expect("the pass, on the lane layer");
        assert!(s0 > 6.0 && s0 < 9.0 && s1 > 20.0 && s1 < 26.0, "{s0} {s1}");
        assert!(layer.two_way_at(10.0, -1.75, 0.0, ""));
    }

    #[test]
    fn a_pass_stretch_is_where_the_line_is_left_of_its_lane_on_a_two_way_road() {
        let map = from_yaml(TWO_WAY).unwrap();
        // In the right lane (y -1.75), over to the left one from 6 m to 10 m, back from
        // 20 m to 24 m: out from 7 m (along the line, a little more) to 23 m.
        let line: Vec<Point> = (0..=30)
            .map(|i| {
                let x = f64::from(i);
                let over = py_min(py_max(x - 6.0, 0.0), 4.0) - py_min(py_max(x - 20.0, 0.0), 4.0);
                (x, -1.75 + 3.5 * over / 4.0)
            })
            .collect();
        let ramp = hypot(1.0, 0.875);
        // It pulls out once; the way back in alone does not.
        assert!(pulls_out(&map, &line) > 1.0);
        let back = line.len() * 2 / 3;
        assert!(pulls_out(&map, &line[back..]) < 0.05);
        let (s0, s1) = pass_stretch(&map, &line).unwrap();
        assert!((s0 - (6.0 + ramp)).abs() < 1e-9, "{s0}");
        assert!(
            (s1 - (6.0 + 4.0 * ramp + 10.0 + 3.0 * ramp)).abs() < 1e-9,
            "{s1}"
        );
        let kept: Vec<Point> = (0..=30).map(|i| (f64::from(i), -1.75)).collect();
        assert!(pass_stretch(&map, &kept).is_none());
        let one_way = TWO_WAY.replace("lanes: 2", "lanes: 1\n  oneway: true");
        let map = from_yaml(&one_way).unwrap();
        assert!(pass_stretch(&map, &line).is_none());
        let map = from_yaml(TWO_WAY).unwrap();
        // Leaving the lane either way, or the road: the first stretch, from in the lane.
        let (o0, o1) = leaves_lane(&map, &line, 0.5).unwrap();
        assert!(o0 > 6.0 && o0 < 8.0 && o1 > 22.0 && o1 < 26.0, "{o0} {o1}");
        assert!(leaves_lane(&map, &kept, 0.5).is_none());
        let off: Vec<Point> = (0..=30)
            .map(|i| (f64::from(i), if i >= 10 { -30.0 } else { -1.75 }))
            .collect();
        assert!(leaves_lane(&map, &off, 0.5).is_some_and(|(o, _)| (o - 9.0).abs() < 1.0));
        let started_out: Vec<Point> = (0..=30)
            .map(|i| (f64::from(i), if i < 5 { 1.75 } else { -1.75 }))
            .collect();
        assert!(leaves_lane(&map, &started_out, 0.5).is_none());
        // The lane walked on from a point, whatever the plan does: on its centre (y -1.75
        // going east), ending at the road's end.
        let walked = follow_lane(&map, (10.0, -1.0), 0.1, 0.5, 20.0);
        assert_eq!(walked.len(), 41);
        assert!(
            walked.iter().all(|p| (p.1 + 1.75).abs() < 1e-9),
            "{walked:?}"
        );
        assert!((walked[40].0 - 30.0).abs() < 0.1, "{:?}", walked[40]);
        let to_end = follow_lane(&map, (90.0, -1.75), 0.0, 1.0, 50.0);
        assert!(
            to_end.last().is_some_and(|p| p.0 <= 100.5 + MARGIN),
            "{to_end:?}"
        );
        let out = left_of_lane(&map, 10.0, 0.25, 0.0).unwrap();
        assert!((out - 2.0).abs() < 1e-12, "{out}");
        assert!(left_of_lane(&map, 10.0, 30.0, 0.0).is_none());
    }

    #[test]
    fn roads_at_finds_each_road_once_either_way() {
        let text = format!(
            "{TWO_WAY}- name: cross\n  width: 7.0\n  points: [[40.0, -30.0], [40.0, 0.0], [40.0, 30.0]]\n"
        );
        let map = from_yaml(&text).unwrap();
        let names =
            |x, y| -> Vec<String> { map.roads_at(x, y).iter().map(|r| r.name.clone()).collect() };
        assert_eq!(names(10.0, 3.0), ["road"]);
        assert_eq!(names(40.0, 0.0), ["road", "cross"]);
        assert_eq!(names(40.0, 10.0), ["cross"]);
        assert!(names(10.0, 9.0).is_empty());
        assert!(names(500.0, 500.0).is_empty());
    }

    #[test]
    fn a_bad_file_says_which_road() {
        let e = from_yaml("roads:\n- name: x\n  points: [[0, 0], [1, 0]]\n").unwrap_err();
        assert!(e.to_string().contains("road 0: no width"));
        assert!(from_yaml("{}").unwrap().roads().is_empty());
    }
}

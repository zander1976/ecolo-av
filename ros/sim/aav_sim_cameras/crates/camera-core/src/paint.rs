//! The road paint the pretty pictures draw: with no engine. From the lane layer
//! ([`from_road_paint`], `lanelet_map::paint`'s lines; which one a world takes:
//! [`crate::paint_source`]), or the lane map (`maps/campus/lanes.yaml`, written by
//! `tools/campus_world.py` from OpenStreetMap; [`from_lanes_yaml`]), as this table says.
//!
//! | Line | Where | Look |
//! |---|---|---|
//! | centre | a two-way road's middle | yellow: dashed, solid or a double solid line, as the road's `centre` says (`none`: no line) |
//! | lane lines | between lanes going the same way | white, dashed 3 m on, 6 m off |
//! | edge lines | [`EDGE_INSET`] in from each edge | white, solid; broken across each side road's mouth, painted or not (`sides:`: service roads, lot aisles, driveways) |
//! | stop lines | each stop's line, across the lanes that stop | white, [`STOP_DEPTH`] deep |
//! | stall lines | a lot's stalls, square off its aisles (`stalls:`) | white, [`STALL_LINE`] wide |
//!
//! The campus's own paint meshes (`paint.obj`, `edge.obj`) stay what the simple pictures
//! and every test draw; the pretty pictures draw these in their place (`world-look`), so a
//! one-way road loses the yellow centre line it never had.

use serde::Deserialize;

/// m: every painted line's width.
pub const LINE_WIDTH: f64 = 0.15;
/// m: from a road's edge to its edge line's middle (`tools/campus_world.py`'s EDGE_INSET).
pub const EDGE_INSET: f64 = 0.5;
/// m: a lot's stall line's width (`tools/campus_world.py`'s STALL_LINE).
pub const STALL_LINE: f64 = 0.10;
/// m: a stop line's depth along the road.
pub const STOP_DEPTH: f64 = 0.45;
/// m: a dash, and the gap after it (Ontario's lane lines: 3 m on, 6 m off).
pub const DASH: (f64, f64) = (3.0, 6.0);
/// m: between the middles of a double centre line's two lines.
pub const DOUBLE_GAP: f64 = 0.27;
/// m: a lane, where a road doesn't say how many it has.
const LANE: f64 = 3.5;

/// A line's paint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum PaintColour {
    /// Edge, lane and stop lines.
    White,
    /// A two-way road's centre.
    Yellow,
}

impl PaintColour {
    /// Its colour (linear RGB), worn a little.
    #[must_use]
    pub fn rgb(self) -> [f32; 3] {
        match self {
            Self::White => [0.80, 0.80, 0.78],
            Self::Yellow => [0.82, 0.58, 0.08],
        }
    }
}

/// One painted piece: a convex outline (m, the map frame, anticlockwise from above).
#[derive(Clone, Debug, PartialEq)]
pub struct Marking {
    /// Its corners.
    pub outline: Vec<[f64; 2]>,
    /// Its paint.
    pub colour: PaintColour,
}

/// A road's centre line.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Centre {
    /// Broken: overtaking allowed (the default on a two-way road).
    #[default]
    Dashed,
    /// One solid line: no overtaking.
    Solid,
    /// Two solid lines: an arterial road (four lanes or more).
    Double,
    /// No centre line: a one-way road, or no paint at all.
    None,
}

/// One road of the lane map, as `lanes.yaml` writes it.
#[derive(Clone, Debug, Deserialize)]
pub struct Road {
    /// Its centre line (m).
    pub points: Vec<[f64; 2]>,
    /// From edge to edge (m).
    pub width: f64,
    /// One way: no yellow, every lane line white.
    #[serde(default)]
    pub oneway: bool,
    /// Lanes, both ways together (0: unknown, a guess from the width).
    #[serde(default)]
    pub lanes: u32,
    /// Its centre line; none given: dashed on a two-way road, none on a one-way one.
    #[serde(default)]
    pub centre: Option<Centre>,
    /// False: OpenStreetMap says no paint (`lane_markings=no`).
    #[serde(default = "yes")]
    pub markings: bool,
}

fn yes() -> bool {
    true
}

/// One stop line, as `lanes.yaml` writes it.
#[derive(Clone, Debug, Deserialize)]
pub struct Stop {
    /// The line's middle across the lanes that stop (m).
    pub x: f64,
    /// The same, north.
    pub y: f64,
    /// The way the traffic that stops drives (rad).
    pub heading: f64,
    /// Across the lanes that stop (m); none given: a lane.
    #[serde(default)]
    pub across: Option<f64>,
}

#[derive(Deserialize)]
struct LaneMap {
    #[serde(default)]
    roads: Vec<Road>,
    #[serde(default)]
    stops: Vec<Stop>,
    /// The drivable roads with no paint (service roads, lot aisles, driveways, links):
    /// never painted, only so the painted roads' lines break across their mouths.
    #[serde(default)]
    sides: Vec<Road>,
    /// The lots' stall lines, each `[x0, y0, x1, y1]`.
    #[serde(default)]
    stalls: Vec<[f64; 4]>,
}

/// The paint of a lane map's text (`lanes.yaml`): every road's lines, then the stop lines.
///
/// # Errors
///
/// The YAML's own error, in words, if the text isn't a lane map.
pub fn from_lanes_yaml(text: &str) -> Result<Vec<Marking>, String> {
    let map: LaneMap = serde_saphyr::from_str(text).map_err(|e| format!("lanes.yaml: {e}"))?;
    // Every carriageway: the painted roads first (their index is theirs), then the
    // unpainted side roads, whose mouths break the painted roads' edge lines too.
    let all: Vec<Road> = map.roads.iter().chain(&map.sides).cloned().collect();
    let ways = Carriageways::new(&all);
    Ok(map
        .roads
        .iter()
        .enumerate()
        .flat_map(|(i, road)| road_paint_among(road, &|p| ways.crosses(i, p)))
        .chain(map.stops.iter().map(stop_line))
        .chain(stall_marks(&map.stalls))
        .collect())
}

/// The paint of the lane layer's lines and stop lines ([`lanelet_map::RoadPaint`]): each
/// line widened to [`LINE_WIDTH`], a dashed one cut [`DASH`]; each stop line as
/// [`stop_line`] draws `lanes.yaml`'s. No stall lines: the layer has none
/// ([`stalls_from_lanes_yaml`]).
#[must_use]
pub fn from_road_paint(paint: &lanelet_map::RoadPaint) -> Vec<Marking> {
    let lines = paint.lines.iter().flat_map(|line| {
        let colour = match line.colour {
            lanelet_map::LineColour::White => PaintColour::White,
            lanelet_map::LineColour::Yellow => PaintColour::Yellow,
        };
        let pieces = if line.dashed {
            dashes(&line.points, DASH)
        } else {
            vec![line.points.clone()]
        };
        pieces
            .into_iter()
            .flat_map(move |p| strip(&p, LINE_WIDTH, !line.dashed))
            .map(move |outline| Marking { outline, colour })
    });
    let stops = paint.stops.iter().map(|s| {
        stop_line(&Stop {
            x: s.middle[0],
            y: s.middle[1],
            heading: s.heading,
            across: Some(s.across),
        })
    });
    lines.chain(stops).collect()
}

/// The stall lines alone of a lane map's text (`lanes.yaml`'s `stalls:`): the lots' paint,
/// which the lane layer doesn't hold.
///
/// # Errors
///
/// The YAML's own error, in words, if the text isn't a lane map.
pub fn stalls_from_lanes_yaml(text: &str) -> Result<Vec<Marking>, String> {
    let map: LaneMap = serde_saphyr::from_str(text).map_err(|e| format!("lanes.yaml: {e}"))?;
    Ok(stall_marks(&map.stalls))
}

fn stall_marks(stalls: &[[f64; 4]]) -> Vec<Marking> {
    stalls
        .iter()
        .flat_map(|&[x0, y0, x1, y1]| {
            strip(&[[x0, y0], [x1, y1]], STALL_LINE, false)
                .into_iter()
                .map(|outline| Marking {
                    outline,
                    colour: PaintColour::White,
                })
        })
        .collect()
}

/// m: the cell of [`Carriageways`]' index.
const WAY_CELL: f64 = 16.0;
/// m: a line is tested for crossing another road this often along it.
const GAP_STEP: f64 = 0.5;
/// Where two roads that meet end to end turn by less than this (rad), one runs on into the
/// other (OpenStreetMap cuts a road into ways at its junctions and bends): no gap there.
const RUNS_ON: f64 = 0.6;

/// Every road's carriageway, indexed by 16 m cell, so a road's paint can stop where it
/// crosses another road (Ben, 6 Dec: road paint ran on across the junctions): a side
/// road's lines end at the road it meets, and the edge line along a road breaks across a
/// side road's mouth. A carriageway here is each segment's rectangle out to the road's
/// edges, but not its first and last [`GAP_STEP`]: a side road begins on the middle of
/// the road it meets, and that road's centre line and its far edge line run on.
struct Carriageways<'a> {
    roads: &'a [Road],
    cells: std::collections::HashMap<(i32, i32), Vec<(usize, usize)>>,
}

impl<'a> Carriageways<'a> {
    fn new(roads: &'a [Road]) -> Self {
        let mut cells: std::collections::HashMap<(i32, i32), Vec<(usize, usize)>> =
            std::collections::HashMap::new();
        for (i, road) in roads.iter().enumerate() {
            let half = road.width / 2.0;
            for (j, w) in road.points.windows(2).enumerate() {
                let lo = [w[0][0].min(w[1][0]) - half, w[0][1].min(w[1][1]) - half];
                let hi = [w[0][0].max(w[1][0]) + half, w[0][1].max(w[1][1]) + half];
                let (c0, c1) = (way_cell(lo), way_cell(hi));
                for cx in c0.0..=c1.0 {
                    for cy in c0.1..=c1.1 {
                        cells.entry((cx, cy)).or_default().push((i, j));
                    }
                }
            }
        }
        Self { roads, cells }
    }

    /// Whether a point of road `own`'s paint lies on another road's carriageway, one it
    /// doesn't simply run on into.
    fn crosses(&self, own: usize, p: [f64; 2]) -> bool {
        self.cells.get(&way_cell(p)).is_some_and(|near| {
            near.iter().any(|&(i, j)| {
                i != own
                    && on_segment(&self.roads[i], j, p)
                    && !runs_on(&self.roads[own], &self.roads[i])
            })
        })
    }
}

fn way_cell(p: [f64; 2]) -> (i32, i32) {
    (
        (p[0] / WAY_CELL).floor() as i32,
        (p[1] / WAY_CELL).floor() as i32,
    )
}

/// Whether `p` is on road's segment `j`: inside its edges, past its very ends.
fn on_segment(road: &Road, j: usize, p: [f64; 2]) -> bool {
    let (a, b) = (road.points[j], road.points[j + 1]);
    let length = dist(a, b);
    if length < 1e-6 {
        return false;
    }
    let u = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
    let d = [p[0] - a[0], p[1] - a[1]];
    let t = d[0] * u[0] + d[1] * u[1];
    let first = if j == 0 { GAP_STEP } else { 0.0 };
    let last = if j + 2 == road.points.len() {
        length - GAP_STEP
    } else {
        length
    };
    (first..=last).contains(&t) && (d[0] * u[1] - d[1] * u[0]).abs() < road.width / 2.0
}

/// Whether two roads meet end to end and one runs on into the other.
fn runs_on(a: &Road, b: &Road) -> bool {
    // Each road's ends: the end point, and the way into the road from it.
    let ends = |r: &Road| -> Vec<([f64; 2], [f64; 2])> {
        let n = r.points.len();
        if n < 2 {
            return Vec::new();
        }
        let into = |from: [f64; 2], to: [f64; 2]| {
            let l = dist(from, to).max(1e-9);
            [(to[0] - from[0]) / l, (to[1] - from[1]) / l]
        };
        vec![
            (r.points[0], into(r.points[0], r.points[1])),
            (r.points[n - 1], into(r.points[n - 1], r.points[n - 2])),
        ]
    };
    ends(a).iter().any(|(pa, ua)| {
        ends(b).iter().any(|(pb, ub)| {
            // Running on: from the shared end the two go nearly opposite ways.
            dist(*pa, *pb) < 1.0 && ua[0] * ub[0] + ua[1] * ub[1] < -RUNS_ON.cos()
        })
    })
}

/// A line's runs that stay off other roads (`crosses`), each a line again: its own
/// corners kept, a new end where it meets another road and a new start where it leaves.
fn clear_runs(line: &[[f64; 2]], crosses: &dyn Fn([f64; 2]) -> bool) -> Vec<Vec<[f64; 2]>> {
    let mut runs = Vec::new();
    let mut run: Vec<[f64; 2]> = Vec::new();
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let steps = ((dist(a, b) / GAP_STEP).ceil() as usize).max(1);
        let at = |k: usize| {
            let t = k as f64 / steps as f64;
            [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
        };
        for k in 0..steps {
            let (p0, p1) = (at(k), at(k + 1));
            if crosses([(p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0]) {
                if run.len() >= 2 {
                    runs.push(std::mem::take(&mut run));
                }
                run.clear();
                continue;
            }
            if run.is_empty() {
                run.push(p0);
            }
            // Only the segment's end and a run's end are corners: the rest lie on the way.
            let next_crosses = k + 1 < steps && {
                let p2 = at(k + 2);
                crosses([(p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0])
            };
            if k + 1 == steps || next_crosses {
                run.push(p1);
            }
        }
    }
    if run.len() >= 2 {
        runs.push(run);
    }
    runs
}

/// Every lane's centre line of a lane map's text (`lanes.yaml`), each in the way its
/// traffic drives (right-hand traffic): the road information of the browser's CUBES view.
///
/// # Errors
///
/// The YAML's own error, in words, if the text isn't a lane map.
pub fn lane_centres_from_yaml(text: &str) -> Result<Vec<Vec<[f64; 2]>>, String> {
    let map: LaneMap = serde_saphyr::from_str(text).map_err(|e| format!("lanes.yaml: {e}"))?;
    Ok(map.roads.iter().flat_map(lane_centres).collect())
}

/// A road's lanes' centre lines, each in its traffic's way: a one-way road's all along its
/// points; a two-way road's right half along them, its left half the other way.
#[must_use]
pub fn lane_centres(road: &Road) -> Vec<Vec<[f64; 2]>> {
    if road.points.len() < 2 {
        return Vec::new();
    }
    let lanes = road.lane_count();
    let half = road.width / 2.0;
    if road.oneway {
        let lane = road.width / f64::from(lanes);
        return (0..lanes)
            .map(|k| offset_line(&road.points, -half + (f64::from(k) + 0.5) * lane))
            .collect();
    }
    let each_way = (lanes / 2).max(1);
    let lane = half / f64::from(each_way);
    (0..each_way)
        .flat_map(|k| {
            let d = (f64::from(k) + 0.5) * lane;
            let ahead = offset_line(&road.points, -d);
            let mut back = offset_line(&road.points, d);
            back.reverse();
            [ahead, back]
        })
        .collect()
}

/// Points every `every` m along a line (from `every / 2`), each with the line's heading
/// there (rad): where the CUBES view draws its direction arrows.
#[must_use]
pub fn along(line: &[[f64; 2]], every: f64) -> Vec<([f64; 2], f64)> {
    let mut out = Vec::new();
    let mut next = every / 2.0;
    let mut gone = 0.0;
    for pair in line.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let len = dist(a, b);
        if len < 1e-9 {
            continue;
        }
        let heading = (b[1] - a[1]).atan2(b[0] - a[0]);
        while next <= gone + len {
            let t = (next - gone) / len;
            out.push((
                [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t],
                heading,
            ));
            next += every;
        }
        gone += len;
    }
    out
}

impl Road {
    /// Its lanes, both ways: as it says, or one for every 3.5 m (at least one each way).
    #[must_use]
    pub fn lane_count(&self) -> u32 {
        if self.lanes > 0 {
            return self.lanes;
        }
        let guess = (self.width / LANE).round().max(1.0) as u32;
        if self.oneway {
            guess
        } else {
            guess.max(2)
        }
    }

    /// Its centre line: as it says; else dashed if two-way, none if one-way.
    #[must_use]
    pub fn centre_line(&self) -> Centre {
        if self.oneway || !self.markings {
            return Centre::None;
        }
        self.centre.unwrap_or_default()
    }
}

/// One road's lines: its centre, its lane lines, its edge lines.
#[must_use]
pub fn road_paint(road: &Road) -> Vec<Marking> {
    road_paint_among(road, &|_| false)
}

/// One road's lines, left off wherever `crosses` says a point is on another road.
fn road_paint_among(road: &Road, crosses: &dyn Fn([f64; 2]) -> bool) -> Vec<Marking> {
    if !road.markings || road.points.len() < 2 {
        return Vec::new();
    }
    let half = road.width / 2.0;
    let mut out = Vec::new();
    let mut add = |offset: f64, dashed: bool, colour: PaintColour| {
        let line = offset_line(&road.points, offset);
        let pieces = if dashed {
            dashes(&line, DASH)
        } else {
            vec![line]
        };
        out.extend(
            pieces
                .iter()
                .flat_map(|p| clear_runs(p, crosses))
                .flat_map(|p| strip(&p, LINE_WIDTH, !dashed))
                .map(|outline| Marking { outline, colour }),
        );
    };
    match road.centre_line() {
        Centre::Dashed => add(0.0, true, PaintColour::Yellow),
        Centre::Solid => add(0.0, false, PaintColour::Yellow),
        Centre::Double => {
            add(DOUBLE_GAP / 2.0, false, PaintColour::Yellow);
            add(-DOUBLE_GAP / 2.0, false, PaintColour::Yellow);
        }
        Centre::None => {}
    }
    // Lane lines: between lanes going the same way.
    let lanes = road.lane_count();
    let lane = road.width / f64::from(lanes);
    if road.oneway {
        for k in 1..lanes {
            add(-half + f64::from(k) * lane, true, PaintColour::White);
        }
    } else {
        for k in 1..lanes / 2 {
            let d = f64::from(k) * lane;
            add(d, true, PaintColour::White);
            add(-d, true, PaintColour::White);
        }
    }
    for side in [1.0, -1.0] {
        add(side * (half - EDGE_INSET), false, PaintColour::White);
    }
    out
}

/// A stop's line: [`STOP_DEPTH`] deep, its far edge on the line, across the lanes that stop.
#[must_use]
pub fn stop_line(stop: &Stop) -> Marking {
    let across = stop.across.unwrap_or(LANE) / 2.0;
    let (u, n) = (
        [stop.heading.cos(), stop.heading.sin()],
        [-stop.heading.sin(), stop.heading.cos()],
    );
    let at = |a: f64, b: f64| [stop.x + u[0] * a + n[0] * b, stop.y + u[1] * a + n[1] * b];
    Marking {
        outline: vec![
            at(-STOP_DEPTH, -across),
            at(0.0, -across),
            at(0.0, across),
            at(-STOP_DEPTH, across),
        ],
        colour: PaintColour::White,
    }
}

/// Whether a world's shape is road paint the lane map's paint replaces: the campus's
/// `paint` (centre lines) and `edge` (edge and stop lines).
#[must_use]
pub fn replaces(name: &str) -> bool {
    matches!(crate::winter::own_name(name).as_str(), "paint" | "edge")
}

/// A line moved `d` m to its left (right if `d < 0`), corner by corner: each corner along
/// its two segments' mean normal, scaled so both stay `d` away (at most 3 `d` at a sharp
/// bend), as `tools/campus_world.py`'s `offset_line`.
#[must_use]
pub fn offset_line(points: &[[f64; 2]], d: f64) -> Vec<[f64; 2]> {
    let pts: Vec<[f64; 2]> = points
        .iter()
        .enumerate()
        .filter(|&(i, p)| i == 0 || dist(*p, points[i - 1]) > 1e-6)
        .map(|(_, p)| *p)
        .collect();
    if pts.len() < 2 || d == 0.0 {
        return pts;
    }
    let normals: Vec<[f64; 2]> = pts.windows(2).map(|w| left(w[0], w[1])).collect();
    pts.iter()
        .enumerate()
        .map(|(i, p)| {
            let before = normals[i.saturating_sub(1)];
            let after = normals[i.min(normals.len() - 1)];
            let (mut mx, mut my) = (before[0] + after[0], before[1] + after[1]);
            let mut length = mx.hypot(my);
            if length < 1e-6 {
                (mx, my, length) = (before[0], before[1], 1.0);
            }
            (mx, my) = (mx / length, my / length);
            let scale = (1.0 / (mx * after[0] + my * after[1]).max(1e-6)).min(3.0);
            [p[0] + mx * d * scale, p[1] + my * d * scale]
        })
        .collect()
}

/// A line's dashes: `on` m painted, then `off` m not, carried on round its corners.
#[must_use]
pub fn dashes(points: &[[f64; 2]], (on, off): (f64, f64)) -> Vec<Vec<[f64; 2]>> {
    let period = on + off;
    let mut out = Vec::new();
    let mut gone = 0.0;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let length = dist(a, b);
        if length < 1e-6 {
            continue;
        }
        let u = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
        let mut start = (period - gone % period) % period;
        // A dash begun on the segment before ends on this one.
        let carried = gone % period;
        if carried > 1e-9 && carried < on {
            let end = (on - carried).min(length);
            out.push(vec![a, [a[0] + u[0] * end, a[1] + u[1] * end]]);
        }
        while start < length {
            let end = (start + on).min(length);
            out.push(vec![
                [a[0] + u[0] * start, a[1] + u[1] * start],
                [a[0] + u[0] * end, a[1] + u[1] * end],
            ]);
            start += period;
        }
        gone += length;
    }
    out
}

/// A line widened into one outline per segment; `joints`: an eight-sided disc at each
/// bend too, so a solid line has no notch at its corners.
#[must_use]
pub fn strip(points: &[[f64; 2]], width: f64, joints: bool) -> Vec<Vec<[f64; 2]>> {
    let half = width / 2.0;
    let segments = points.windows(2).filter_map(|w| {
        let (a, b) = (w[0], w[1]);
        let length = dist(a, b);
        (length > 1e-6).then(|| {
            let n = left(a, b);
            let (nx, ny) = (n[0] * half, n[1] * half);
            vec![
                [a[0] + nx, a[1] + ny],
                [a[0] - nx, a[1] - ny],
                [b[0] - nx, b[1] - ny],
                [b[0] + nx, b[1] + ny],
            ]
        })
    });
    let bends = points
        .get(1..points.len().saturating_sub(1))
        .unwrap_or_default()
        .iter()
        .filter(move |_| joints)
        .map(move |p| {
            (0..8)
                .map(|k| {
                    let t = f64::from(k) * std::f64::consts::FRAC_PI_4;
                    [p[0] + half * t.cos(), p[1] + half * t.sin()]
                })
                .collect()
        });
    segments.chain(bends).collect()
}

/// The paint as triangles (three corners each, anticlockwise from above) at height `z`,
/// by colour: each outline a fan.
#[must_use]
pub fn triangles(marks: &[Marking], colour: PaintColour, z: f64) -> Vec<[f32; 3]> {
    marks
        .iter()
        .filter(|m| m.colour == colour && m.outline.len() >= 3)
        .flat_map(|m| {
            let o = &m.outline;
            let p = |q: [f64; 2]| [q[0] as f32, q[1] as f32, z as f32];
            // Each outline's own turn: flip a clockwise one so every face looks up.
            let clockwise = area(o) < 0.0;
            (1..o.len() - 1).flat_map(move |k| {
                if clockwise {
                    [p(o[0]), p(o[k + 1]), p(o[k])]
                } else {
                    [p(o[0]), p(o[k]), p(o[k + 1])]
                }
            })
        })
        .collect()
}

fn area(o: &[[f64; 2]]) -> f64 {
    o.iter()
        .zip(o.iter().cycle().skip(1))
        .map(|(a, b)| a[0] * b[1] - b[0] * a[1])
        .sum::<f64>()
        / 2.0
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

/// The unit normal to a segment's left.
fn left(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let length = dist(a, b).max(1e-12);
    [-(b[1] - a[1]) / length, (b[0] - a[0]) / length]
}

#[cfg(test)]
mod tests {
    use super::*;

    const TWO_WAY: &str = "roads:\n- {kind: tertiary, name: A, oneway: false, width: 7.0, \
                           points: [[0, 0], [30, 0]]}\n";

    fn colours(marks: &[Marking], c: PaintColour) -> usize {
        marks.iter().filter(|m| m.colour == c).count()
    }

    /// Whether any white paint covers a point.
    fn painted(marks: &[Marking], p: [f64; 2]) -> bool {
        marks.iter().any(|m| {
            m.colour == PaintColour::White
                && m.outline.len() == 4
                && (0..4).all(|k| {
                    let (a, b) = (m.outline[k], m.outline[(k + 1) % 4]);
                    let s = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
                    s.signum() == area(&m.outline).signum() || s.abs() < 1e-9
                })
        })
    }

    #[test]
    fn paint_stops_at_a_junction() {
        // A through road west to east, a side road off it to the north, a T. And the
        // through road's next piece, running on east: no gap where they meet.
        let text = "roads:\n\
            - {kind: tertiary, oneway: false, width: 7.0, points: [[-50, 0], [0, 0], [50, 0]]}\n\
            - {kind: tertiary, oneway: false, width: 7.0, points: [[0, 0], [0, 50]]}\n\
            - {kind: tertiary, oneway: false, width: 7.0, points: [[50, 0], [90, 5]]}\n";
        let marks = from_lanes_yaml(text).unwrap();
        // The through road's north edge line breaks across the side road's mouth...
        assert!(painted(&marks, [-10.0, 3.0]) && painted(&marks, [10.0, 3.0]));
        assert!(
            !painted(&marks, [0.0, 3.0]),
            "no edge line across the mouth"
        );
        // ...its south edge line runs on, and so does its centre line's yellow.
        assert!(painted(&marks, [0.0, -3.0]));
        // The side road's edge lines stop at the through road's edge.
        assert!(painted(&marks, [3.0, 10.0]) && painted(&marks, [-3.0, 10.0]));
        assert!(!painted(&marks, [3.0, 1.0]) && !painted(&marks, [-3.0, -1.0]));
        // Where the through road runs on into its next piece, its edge lines go on.
        assert!(painted(&marks, [50.0, 3.0]) && painted(&marks, [50.0, -3.0]));
        // Alone, a road keeps all its paint.
        let alone = road_paint(&Road {
            points: vec![[-50.0, 0.0], [50.0, 0.0]],
            width: 7.0,
            oneway: false,
            lanes: 0,
            centre: None,
            markings: true,
        });
        assert!(painted(&alone, [0.0, 3.0]));
    }

    #[test]
    fn edge_lines_break_across_an_unpainted_side_roads_mouth() {
        // A lot's service road off a painted road to the north: never painted, but
        // the painted road's north edge line stops at its kerbs (Ben, 6 Dec: the paint
        // ran on across the lots' and service roads' mouths).
        let text = "roads:\n\
            - {kind: tertiary, oneway: false, width: 7.0, points: [[-50, 0], [50, 0]]}\n\
            sides:\n\
            - {kind: service, width: 5.0, markings: false, points: [[0, 0], [0, 40]]}\n";
        let marks = from_lanes_yaml(text).unwrap();
        assert!(
            !painted(&marks, [0.0, 3.0]),
            "no edge line across the mouth"
        );
        assert!(painted(&marks, [-10.0, 3.0]) && painted(&marks, [10.0, 3.0]));
        // The far edge line runs on; the side road itself has no paint at all.
        assert!(painted(&marks, [0.0, -3.0]));
        assert!(!painted(&marks, [2.0, 20.0]) && !painted(&marks, [-2.0, 20.0]));
        // Without `sides:` (an older lane map) the line runs on, as before.
        let old = from_lanes_yaml(text.split("sides:").next().unwrap()).unwrap();
        assert!(painted(&old, [0.0, 3.0]));
    }

    #[test]
    fn a_lots_stall_lines_are_white_paint() {
        let text = "stalls:\n- [0, 0, 0, 5.5]\n- [2.7, 0, 2.7, 5.5]\n";
        let marks = from_lanes_yaml(text).unwrap();
        assert_eq!(colours(&marks, PaintColour::White), 2);
        assert!(painted(&marks, [0.0, 3.0]) && painted(&marks, [2.7, 1.0]));
        assert!(!painted(&marks, [1.3, 3.0]) && !painted(&marks, [0.0, 6.0]));
    }

    #[test]
    fn a_two_way_road_has_a_dashed_yellow_middle_and_white_edges() {
        let marks = from_lanes_yaml(TWO_WAY).unwrap();
        // 30 m at 3 on, 6 off: dashes at 0, 9, 18, 27 (the last cut at 30 m).
        assert_eq!(colours(&marks, PaintColour::Yellow), 4);
        assert_eq!(colours(&marks, PaintColour::White), 2);
        let edge = marks
            .iter()
            .find(|m| m.colour == PaintColour::White)
            .unwrap();
        let ys: Vec<f64> = edge.outline.iter().map(|p| p[1]).collect();
        let mid = ys.iter().sum::<f64>() / ys.len() as f64;
        assert!((mid.abs() - (3.5 - EDGE_INSET)).abs() < 1e-9, "{mid}");
    }

    #[test]
    fn a_one_way_road_has_no_yellow_and_white_lane_lines() {
        let text = "roads:\n- {oneway: true, width: 10.5, lanes: 3, points: [[0, 0], [9, 0]]}\n";
        let marks = from_lanes_yaml(text).unwrap();
        assert_eq!(colours(&marks, PaintColour::Yellow), 0);
        // Two lane lines (one dash each over 9 m) and two edges.
        assert_eq!(colours(&marks, PaintColour::White), 4);
    }

    #[test]
    fn a_double_centre_is_two_solid_lines_and_no_markings_is_nothing() {
        let text = "roads:\n- {width: 14, lanes: 4, centre: double, points: [[0, 0], [20, 0]]}\n\
                    - {width: 7, markings: false, points: [[0, 50], [20, 50]]}\n";
        let marks = from_lanes_yaml(text).unwrap();
        assert_eq!(colours(&marks, PaintColour::Yellow), 2);
        // Four lanes: one lane line each way (3 dashes over 20 m), and the edges.
        assert_eq!(colours(&marks, PaintColour::White), 2 * 3 + 2);
    }

    #[test]
    fn a_stop_line_lies_across_the_road_behind_its_line() {
        let text = "stops:\n- {x: 10, y: -1.75, heading: 0, across: 3.5}\n";
        let marks = from_lanes_yaml(text).unwrap();
        let o = &marks[0].outline;
        let xs: Vec<f64> = o.iter().map(|p| p[0]).collect();
        let ys: Vec<f64> = o.iter().map(|p| p[1]).collect();
        let span = |v: &[f64]| {
            v.iter().copied().fold(f64::MIN, f64::max) - v.iter().copied().fold(f64::MAX, f64::min)
        };
        assert!((span(&xs) - STOP_DEPTH).abs() < 1e-9);
        assert!((span(&ys) - 3.5).abs() < 1e-9);
        assert!(xs.iter().all(|&x| x <= 10.0 + 1e-9));
    }

    #[test]
    fn dashes_carry_round_a_corner() {
        let line = [[0.0, 0.0], [2.0, 0.0], [2.0, 10.0]];
        let d = dashes(&line, (3.0, 6.0));
        // 2 m on the first leg, the last 1 m of that dash on the second, then the next
        // dash 7 m up it (cut at its end, 3 m on).
        let painted: f64 = d.iter().map(|p| dist(p[0], p[1])).sum();
        assert!((painted - (2.0 + 1.0 + 3.0)).abs() < 1e-9, "{painted}");
    }

    #[test]
    fn an_offset_line_keeps_its_distance_and_faces_up() {
        let line = offset_line(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]], 1.0);
        assert!((line[0][1] - 1.0).abs() < 1e-9);
        // The corner moves in along the mitre: 1 m from both legs.
        assert!((line[1][0] - 9.0).abs() < 1e-9 && (line[1][1] - 1.0).abs() < 1e-9);
        let marks = from_lanes_yaml(TWO_WAY).unwrap();
        let tris = triangles(&marks, PaintColour::White, 0.0);
        for t in tris.as_chunks::<3>().0 {
            let [a, b, c] = *t;
            let up = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            assert!(up > 0.0);
        }
    }

    #[test]
    fn the_campus_paint_shapes_are_replaced() {
        assert!(replaces("campus/link/visual/paint") && replaces("campus/link/edge"));
        assert!(!replaces("campus/link/hedge") && !replaces("road/left_line"));
    }

    #[test]
    fn an_old_lane_map_still_reads() {
        // Before 5 Dec: no lanes, centre or across.
        let text = "roads:\n- {kind: primary, name: B, oneway: true, width: 10.5, \
                    points: [[0, 0], [10, 0]]}\nstops:\n- {heading: 1.0, road: B, x: 1, y: 2}\n";
        let marks = from_lanes_yaml(text).unwrap();
        assert_eq!(colours(&marks, PaintColour::Yellow), 0);
        assert!(!marks.is_empty());
        assert!(from_lanes_yaml("roads: 3").is_err());
    }

    #[test]
    fn a_two_way_roads_lanes_run_both_ways_on_the_right() {
        let road = Road {
            points: vec![[0.0, 0.0], [100.0, 0.0]],
            width: 7.0,
            oneway: false,
            lanes: 2,
            centre: None,
            markings: true,
        };
        let lanes = lane_centres(&road);
        assert_eq!(lanes.len(), 2);
        // Eastbound on the right (south), westbound on the left, reversed.
        assert!((lanes[0][0][1] + 1.75).abs() < 1e-9 && lanes[0][1][0] > lanes[0][0][0]);
        assert!((lanes[1][0][1] - 1.75).abs() < 1e-9 && lanes[1][1][0] < lanes[1][0][0]);
    }

    #[test]
    fn a_one_way_roads_lanes_all_run_its_way() {
        let road = Road {
            points: vec![[0.0, 0.0], [0.0, 50.0]],
            width: 6.0,
            oneway: true,
            lanes: 2,
            centre: None,
            markings: true,
        };
        let lanes = lane_centres(&road);
        assert_eq!(lanes.len(), 2);
        assert!(lanes.iter().all(|l| l[1][1] > l[0][1]));
        let xs: Vec<f64> = lanes.iter().map(|l| l[0][0]).collect();
        assert!(
            (xs[0] - 1.5).abs() < 1e-9 && (xs[1] + 1.5).abs() < 1e-9,
            "{xs:?}"
        );
    }

    #[test]
    fn arrows_come_every_so_often_along_the_line_with_its_heading() {
        let marks = along(&[[0.0, 0.0], [10.0, 0.0], [10.0, 40.0]], 20.0);
        assert_eq!(marks.len(), 3, "at 10, 30 and 50 m");
        assert!((marks[0].0[0] - 10.0).abs() < 1e-9 && marks[0].0[1].abs() < 1e-9);
        assert!((marks[1].0[1] - 20.0).abs() < 1e-9);
        assert!((marks[1].1 - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }
}

//! The road paint from the lane layer: which lines are painted, where, in what colour,
//! solid or dashed; and the stop lines. What `lanes.yaml`'s roads and `sides:` gave the
//! pictures (`camera_core::paint`), from the lanes and their lines' paint instead.
//!
//! | Line in the layer | Paint |
//! |---|---|
//! | `kerb` | a white solid edge line, [`EDGE_INSET`] inside it, toward its lane |
//! | `solid`, `dashed` with a lane the other way beyond it (a two-way road's middle) | yellow, as drawn |
//! | `solid`, `dashed`, any other | white, as drawn (between lanes going the same way; the road world's edges) |
//! | `none` (a join through a junction) | nothing |
//! | a stop line | across its lane, its far edge on the line |
//!
//! Only a painted lane's lines: a lane whose `kind` is a painted road's
//! ([`PAINTED_KINDS`], as `tools/campus_world.py`'s `PAINTED`), or that has no kind (a
//! world drawn by hand, the road world). A service road, a lot's aisle or a driveway is
//! a lane with no paint, as `lanes.yaml`'s `sides:` were. Their mouths need no gaps cut:
//! the layer's lanes already stop short of every junction (the importer's setback), so
//! the edge lines end there. A line drawn twice (the campus's two ways each have their own
//! middle line, on the same place) is painted once: where a line lies within
//! [`SAME_LINE`] of one already painted, that stretch is left out.

use std::collections::{BTreeMap, HashMap};

use crate::yaml::{LaneItem, LaneLayer, Paint};
use crate::{Id, LaneletMap, EDGE_INSET};

/// OpenStreetMap's `highway=` kinds that have paint (`tools/campus_world.py`'s `PAINTED`).
pub const PAINTED_KINDS: [&str; 4] = ["trunk", "primary", "secondary", "tertiary"];
/// m: a line this near one already painted lies on it.
pub const SAME_LINE: f64 = 0.2;
/// m: a line is checked against the painted ones this often along it.
const STEP: f64 = 0.25;
/// m: the cell of the painted lines' index.
const CELL: f64 = 8.0;

/// A painted line's colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum LineColour {
    /// Edge lines, lines between lanes going the same way.
    White,
    /// A two-way road's middle.
    Yellow,
}

/// One painted line, along its middle (m, the map frame).
#[derive(Debug, Clone, PartialEq)]
pub struct PaintedLine {
    /// Its middle, in order.
    pub points: Vec<[f64; 2]>,
    /// Its colour.
    pub colour: LineColour,
    /// Dashed, not solid.
    pub dashed: bool,
    /// The layer's line it is painted from.
    pub line: Id,
}

/// One stop line's paint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StopMark {
    /// The line's middle (m): the paint's far edge.
    pub middle: [f64; 2],
    /// The way the traffic that stops drives (rad).
    pub heading: f64,
    /// Its length across the lane (m).
    pub across: f64,
}

/// The whole layer's paint.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RoadPaint {
    /// The lines, by the layer's line id (each a line's stretches not painted already).
    pub lines: Vec<PaintedLine>,
    /// The stop lines.
    pub stops: Vec<StopMark>,
}

impl LaneItem {
    /// Does this lane's road have paint: its `kind` one of [`PAINTED_KINDS`], or none
    /// given?
    #[must_use]
    pub fn is_painted(&self) -> bool {
        self.kind
            .as_deref()
            .is_none_or(|kind| PAINTED_KINDS.contains(&kind))
    }
}

/// Which side of a lane a line is, as stored (not as driven).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Toward {
    /// The lane lies to the line's left, its points as stored.
    Left,
    /// To its right.
    Right,
}

impl LaneLayer {
    /// The road paint of the whole layer (see the module's table).
    #[must_use]
    pub fn road_paint(&self) -> RoadPaint {
        self.road_paint_on(&self.map())
    }

    /// [`LaneLayer::road_paint`], with the layer's routing model already made.
    #[must_use]
    pub fn road_paint_on(&self, map: &LaneletMap) -> RoadPaint {
        // Each painted line once: a kerb's inset toward each lane it bounds; a soft line's
        // colour yellow if any lane it bounds on its left has traffic the other way beyond.
        let mut kerbs: BTreeMap<(Id, Toward), ()> = BTreeMap::new();
        let mut soft: BTreeMap<Id, LineColour> = BTreeMap::new();
        for lane in self.lanes.iter().filter(|l| l.is_painted()) {
            let oncoming = oncoming_on_left(map, lane.id);
            for (line, on_left) in [(lane.left, true), (lane.right, false)] {
                let Some(item) = self.line(line) else {
                    continue;
                };
                match item.paint {
                    Paint::None => {}
                    Paint::Kerb => {
                        // As driven, a lane lies right of its left line and left of its
                        // right one; a reversed lane's lines are stored the other way.
                        let toward = if on_left == lane.reversed {
                            Toward::Left
                        } else {
                            Toward::Right
                        };
                        kerbs.insert((line, toward), ());
                    }
                    Paint::Solid | Paint::Dashed => {
                        let colour = if on_left && oncoming {
                            LineColour::Yellow
                        } else {
                            LineColour::White
                        };
                        let c = soft.entry(line).or_insert(colour);
                        *c = (*c).max(colour);
                    }
                }
            }
        }
        let mut wanted: Vec<PaintedLine> = Vec::new();
        for (line, colour) in soft {
            if let Some(item) = self.line(line) {
                wanted.push(PaintedLine {
                    points: item.points.clone(),
                    colour,
                    dashed: item.paint == Paint::Dashed,
                    line,
                });
            }
        }
        for (line, toward) in kerbs.into_keys() {
            if let Some(item) = self.line(line) {
                let d = match toward {
                    Toward::Left => EDGE_INSET,
                    Toward::Right => -EDGE_INSET,
                };
                wanted.push(PaintedLine {
                    points: offset_line(&item.points, d),
                    colour: LineColour::White,
                    dashed: false,
                    line,
                });
            }
        }
        // In the layer's id order, then each line's stretches not painted already.
        wanted.sort_by_key(|p| p.line);
        let mut painted = Painted::default();
        let mut lines = Vec::new();
        for want in wanted {
            for run in painted.clear_runs(&want.points) {
                painted.add(&run);
                lines.push(PaintedLine {
                    points: run,
                    ..want.clone()
                });
            }
        }
        let stops = self
            .stops
            .iter()
            .filter_map(|s| stop_mark(map, s.lanes.first().copied(), &s.points))
            .collect();
        RoadPaint { lines, stops }
    }
}

/// Whether a lane going the other way lies beyond lane `id`'s left line, halfway along
/// it (lanemap-json's `two_way`, there by length, not by point: a straight lane has two).
fn oncoming_on_left(map: &LaneletMap, id: Id) -> bool {
    let Some(lane) = map.lanelet(id) else {
        return false;
    };
    let along = lane.length() / 2.0;
    let Some(place) = map
        .point_at(id, along)
        .and_then(|p| map.place_on(id, p.x, p.y))
    else {
        return false;
    };
    map.half_widths(id, along).is_some_and(|(left, _)| {
        map.oncoming_beside(id, place.foot.x, place.foot.y, place.heading, left)
    })
}

/// A stop line's paint: across its two ends, the traffic's way square to it, the way its
/// lane runs at its end (none: the ends read right to left, as the importer writes them).
fn stop_mark(map: &LaneletMap, lane: Option<Id>, points: &[[f64; 2]]) -> Option<StopMark> {
    let (a, b) = (*points.first()?, *points.last()?);
    let across = dist(a, b);
    if across < 1e-6 {
        return None;
    }
    // Square to the line, right end to left end turned a quarter clockwise.
    let mut heading = (-(b[0] - a[0])).atan2(b[1] - a[1]);
    let lane_heading =
        lane.and_then(|id| map.lanelet(id))
            .and_then(|l| match l.centre.as_slice() {
                [.., p, q] => Some((q.y - p.y).atan2(q.x - p.x)),
                _ => None,
            });
    if let Some(h) = lane_heading {
        if (heading - h).cos() < 0.0 {
            heading += std::f64::consts::PI;
        }
    }
    Some(StopMark {
        middle: [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0],
        heading: heading.rem_euclid(std::f64::consts::TAU),
        across,
    })
}

/// The lines painted so far, by cell, for [`Painted::clear_runs`].
#[derive(Default)]
struct Painted {
    cells: HashMap<(i32, i32), Vec<[[f64; 2]; 2]>>,
}

impl Painted {
    fn add(&mut self, line: &[[f64; 2]]) {
        for w in line.windows(2) {
            let (lo, hi) = (
                cell(min2(w[0], w[1], -SAME_LINE)),
                cell(max2(w[0], w[1], SAME_LINE)),
            );
            for cx in lo.0..=hi.0 {
                for cy in lo.1..=hi.1 {
                    self.cells.entry((cx, cy)).or_default().push([w[0], w[1]]);
                }
            }
        }
    }

    /// Whether a point lies within [`SAME_LINE`] of a painted line.
    fn covers(&self, p: [f64; 2]) -> bool {
        self.cells
            .get(&cell(p))
            .is_some_and(|segs| segs.iter().any(|&[a, b]| to_segment(p, a, b) <= SAME_LINE))
    }

    /// A line's stretches that lie on no painted line, each a line again: its own corners
    /// kept, cut where it meets a painted one. Stretches shorter than a step are dropped.
    fn clear_runs(&self, line: &[[f64; 2]]) -> Vec<Vec<[f64; 2]>> {
        let mut runs = Vec::new();
        let mut run: Vec<[f64; 2]> = Vec::new();
        let finish = |run: &mut Vec<[f64; 2]>, runs: &mut Vec<Vec<[f64; 2]>>| {
            let length: f64 = run.windows(2).map(|w| dist(w[0], w[1])).sum();
            let taken = std::mem::take(run);
            if length >= STEP {
                runs.push(taken);
            }
        };
        for w in line.windows(2) {
            let (a, b) = (w[0], w[1]);
            let steps = ((dist(a, b) / STEP).ceil() as usize).max(1);
            let at = |k: usize| {
                let t = k as f64 / steps as f64;
                [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
            };
            for k in 0..steps {
                let (p0, p1) = (at(k), at(k + 1));
                if self.covers([(p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0]) {
                    finish(&mut run, &mut runs);
                    continue;
                }
                if run.is_empty() {
                    run.push(p0);
                }
                // Only the segment's end and a run's last point are corners.
                let next_covered = k + 1 < steps && {
                    let p2 = at(k + 2);
                    self.covers([(p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0])
                };
                if k + 1 == steps || next_covered {
                    run.push(p1);
                }
            }
        }
        finish(&mut run, &mut runs);
        runs
    }
}

fn cell(p: [f64; 2]) -> (i32, i32) {
    ((p[0] / CELL).floor() as i32, (p[1] / CELL).floor() as i32)
}

fn min2(a: [f64; 2], b: [f64; 2], pad: f64) -> [f64; 2] {
    [a[0].min(b[0]) + pad, a[1].min(b[1]) + pad]
}

fn max2(a: [f64; 2], b: [f64; 2], pad: f64) -> [f64; 2] {
    [a[0].max(b[0]) + pad, a[1].max(b[1]) + pad]
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

/// m from `p` to the segment `a`-`b`.
#[must_use]
pub fn to_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 < 1e-12 {
        0.0
    } else {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    };
    dist(p, [a[0] + dx * t, a[1] + dy * t])
}

/// A line moved `d` m to its left (right if `d < 0`), corner by corner: each corner along
/// its two segments' mean normal, scaled so both stay `d` away (at most 3 `d` at a sharp
/// bend): `tools/campus_world.py`'s `offset_line`, as `camera_core::paint`'s.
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
    let left = |a: [f64; 2], b: [f64; 2]| {
        let l = dist(a, b).max(1e-12);
        [-(b[1] - a[1]) / l, (b[0] - a[0]) / l]
    };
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::yaml::{LineItem, StopItem};

    fn line(id: Id, paint: Paint, points: &[[f64; 2]]) -> LineItem {
        LineItem {
            id,
            paint,
            points: points.to_vec(),
        }
    }

    fn lane(id: Id, left: Id, right: Id) -> LaneItem {
        LaneItem {
            id,
            left,
            right,
            ..LaneItem::default()
        }
    }

    /// The road world's layer (tools/road_world.py): one lane each way, the middle dashed
    /// and shared, solid edges, a stop line for the east lane at x = 25.
    fn road_world() -> LaneLayer {
        LaneLayer {
            lines: vec![
                line(1, Paint::Solid, &[[-20.0, -1.75], [25.0, -1.75]]),
                line(2, Paint::Dashed, &[[-20.0, 1.75], [25.0, 1.75]]),
                line(5, Paint::Solid, &[[-20.0, 5.25], [25.0, 5.25]]),
            ],
            lanes: vec![
                LaneItem {
                    opposite: Some(11),
                    stop: Some(90),
                    ..lane(10, 2, 1)
                },
                LaneItem {
                    reversed: true,
                    opposite: Some(10),
                    ..lane(11, 2, 5)
                },
            ],
            stops: vec![StopItem {
                id: 90,
                lanes: vec![10],
                points: vec![[25.0, -1.75], [25.0, 1.75]],
            }],
        }
    }

    /// The campus's way: each way its own middle line on the same place, kerbs at the
    /// tarmac's edges; `kind` from OpenStreetMap.
    fn campus_road(kind: &str) -> LaneLayer {
        let k = Some(kind.to_string());
        LaneLayer {
            lines: vec![
                line(1, Paint::Kerb, &[[0.0, -3.5], [60.0, -3.5]]),
                line(2, Paint::Solid, &[[0.0, 0.0], [60.0, 0.0]]),
                line(3, Paint::Kerb, &[[50.0, 3.5], [-10.0, 3.5]]),
                line(4, Paint::Solid, &[[50.0, 0.0], [-10.0, 0.0]]),
            ],
            lanes: vec![
                LaneItem {
                    kind: k.clone(),
                    ..lane(10, 2, 1)
                },
                LaneItem {
                    kind: k,
                    ..lane(11, 4, 3)
                },
            ],
            stops: Vec::new(),
        }
    }

    fn ys(paint: &RoadPaint, colour: LineColour) -> Vec<f64> {
        paint
            .lines
            .iter()
            .filter(|l| l.colour == colour)
            .map(|l| l.points[0][1])
            .collect()
    }

    #[test]
    fn the_road_worlds_middle_is_yellow_and_dashed_its_edges_white() {
        let paint = road_world().road_paint();
        let yellow: Vec<&PaintedLine> = paint
            .lines
            .iter()
            .filter(|l| l.colour == LineColour::Yellow)
            .collect();
        assert_eq!(yellow.len(), 1, "the shared middle, once");
        assert!(yellow[0].dashed && (yellow[0].points[0][1] - 1.75).abs() < 1e-9);
        let mut white = ys(&paint, LineColour::White);
        white.sort_by(f64::total_cmp);
        // The road world's edges are painted lines, not kerbs: no inset.
        assert_eq!(white, vec![-1.75, 5.25]);
        assert!(paint
            .lines
            .iter()
            .filter(|l| l.colour == LineColour::White)
            .all(|l| !l.dashed));
    }

    #[test]
    fn a_stop_line_faces_its_lanes_traffic() {
        let paint = road_world().road_paint();
        let [stop] = paint.stops.as_slice() else {
            panic!("one stop line: {:?}", paint.stops);
        };
        assert!((stop.middle[0] - 25.0).abs() < 1e-9 && stop.middle[1].abs() < 1e-9);
        assert!(
            stop.heading.sin().abs() < 1e-9 && stop.heading.cos() > 0.0,
            "east"
        );
        assert!((stop.across - 3.5).abs() < 1e-9);
        // Its ends written the other way round: still east, from the lane.
        let mut flipped = road_world();
        flipped.stops[0].points.reverse();
        let s = flipped.road_paint().stops[0];
        assert!(s.heading.cos() > 0.99, "{}", s.heading);
    }

    #[test]
    fn kerbs_paint_an_edge_line_inside_them_and_a_middle_drawn_twice_is_painted_once() {
        let paint = campus_road("tertiary").road_paint();
        let mut white = ys(&paint, LineColour::White);
        white.sort_by(f64::total_cmp);
        assert_eq!(white, vec![-3.5 + EDGE_INSET, 3.5 - EDGE_INSET]);
        // The middle: line 2 whole (0 to 60 m), and of line 4 (50 to -10 m) only the
        // stretch beyond line 2's start; both yellow, solid.
        let yellow: Vec<&PaintedLine> = paint
            .lines
            .iter()
            .filter(|l| l.colour == LineColour::Yellow)
            .collect();
        assert_eq!(yellow.len(), 2, "{yellow:?}");
        assert!(yellow
            .iter()
            .all(|l| !l.dashed && l.points.iter().all(|p| p[1].abs() < 1e-9)));
        let xs: Vec<f64> = yellow[1].points.iter().map(|p| p[0]).collect();
        let (lo, hi) = (
            xs.iter().copied().fold(f64::MAX, f64::min),
            xs.iter().copied().fold(f64::MIN, f64::max),
        );
        assert!((lo + 10.0).abs() < 1e-9 && hi <= SAME_LINE + STEP, "{xs:?}");
    }

    #[test]
    fn a_service_roads_and_an_aisles_lanes_have_no_paint() {
        assert!(campus_road("service").road_paint().lines.is_empty());
        assert!(campus_road(crate::PARKING_AISLE)
            .road_paint()
            .lines
            .is_empty());
        assert_eq!(campus_road("secondary").road_paint().lines.len(), 4);
    }

    #[test]
    fn a_one_way_roads_lane_line_is_white_and_a_join_unpainted() {
        let layer = LaneLayer {
            lines: vec![
                line(1, Paint::Kerb, &[[0.0, -3.5], [40.0, -3.5]]),
                line(2, Paint::Dashed, &[[0.0, 0.0], [40.0, 0.0]]),
                line(3, Paint::Kerb, &[[0.0, 3.5], [40.0, 3.5]]),
                line(4, Paint::None, &[[40.0, 0.0], [50.0, 5.0]]),
                line(5, Paint::None, &[[40.0, -3.5], [50.0, 1.5]]),
            ],
            lanes: vec![
                LaneItem {
                    left_lane: Some(11),
                    ..lane(10, 2, 1)
                },
                LaneItem {
                    right_lane: Some(10),
                    ..lane(11, 3, 2)
                },
                lane(12, 4, 5),
            ],
            stops: Vec::new(),
        };
        let paint = layer.road_paint();
        assert!(paint.lines.iter().all(|l| l.colour == LineColour::White));
        let dashed: Vec<&PaintedLine> = paint.lines.iter().filter(|l| l.dashed).collect();
        assert_eq!(dashed.len(), 1);
        assert_eq!(dashed[0].line, 2);
        assert!(paint.lines.iter().all(|l| l.line != 4 && l.line != 5));
        assert_eq!(paint.lines.len(), 3);
    }

    #[test]
    fn a_reversed_lanes_kerb_inset_goes_toward_it() {
        // Lane 11 is driven west, its lines stored east: its right kerb (y = 3.5) is
        // stored west to east, so the lane lies on its right as stored.
        let mut layer = road_world();
        layer.lines[2].paint = Paint::Kerb;
        let paint = layer.road_paint();
        let edge = paint
            .lines
            .iter()
            .find(|l| l.line == 5)
            .expect("the kerb's edge line");
        assert!(
            (edge.points[0][1] - (5.25 - EDGE_INSET)).abs() < 1e-9,
            "{:?}",
            edge.points
        );
    }

    #[test]
    fn an_offset_line_keeps_its_distance() {
        let line = offset_line(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]], 1.0);
        assert!((line[0][1] - 1.0).abs() < 1e-9);
        assert!((line[1][0] - 9.0).abs() < 1e-9 && (line[1][1] - 1.0).abs() < 1e-9);
        assert!((to_segment([5.0, 2.0], [0.0, 0.0], [10.0, 0.0]) - 2.0).abs() < 1e-12);
    }
}

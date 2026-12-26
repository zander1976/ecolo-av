//! Group the lidar's cubes into things: plain Euclidean clustering on a flat grid.
//!
//! `aav_voxels_py` sends the centre of every 0.25 m cube that holds an obstacle point. Seen
//! from above, cubes closer than `gap` belong to the same thing:
//!
//! ```text
//!     · · ■ ■ · · · · ■          two things: the gap between them is wider than `gap`
//!     · · ■ ■ ■ · · · ■
//!     · · · ■ · · · · ■
//! ```
//!
//! A group with too few cubes is noise; one larger than `max_size` across is a wall or a
//! building, which the map holds, not the list of things. With `split_gap`, a person beside
//! it stays a thing ([`GroupShape::split_gap`]; a challenger, off by default).
//!
//! Far off, `gap` reaches further along the line of sight (TODO 0.8 row 5a, 19 Dec). The
//! lidar's beams are `beam_step` apart round; on a surface seen at a glancing angle `g`
//! (a parked car's side 25 m ahead: 4-5°), two beams side by side land
//! `r · beam_step / sin g` apart along the line of sight: 1.1 m at 25 m. With `gap` alone
//! the side fell apart into 1-2 cube pieces, hit in a new place on each look, which the
//! tracker took as things moving 1-5 m/s. So two cubes join when they are within `gap`
//! across the line of sight and within `r · beam_step / sin graze` along it (an ellipse,
//! `max_reach` at most; never less than `gap`):
//!
//! ```text
//!   sensor ●- - - - - - - - - - - - - - - ■  ■   ■    ■      one side, beams 0.2° apart:
//!                                         └──────────┘      one group, not four
//! ```
//!
//! Across the line of sight the beams are dense (9 cm at 25 m), so a person beside a car
//! stays apart from it; only cubes lined up along one bearing join, and there the farther
//! is mostly hidden by the nearer anyway. The bearing is from the cubes' frame's origin
//! (`base_link`; the lidar is 0.5 m ahead of it, nothing at the ranges where this counts).

use std::collections::HashMap;

use crate::Pose2;

/// How cubes become groups.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroupShape {
    /// m: one cube's edge (`aav_voxels_py`' size).
    pub size: f64,
    /// m: cubes this close (centre to centre, flat) join a group.
    pub gap: f64,
    /// Fewer cubes is noise.
    pub min_cubes: usize,
    /// m: a group longer than this is a wall, not a thing.
    pub max_size: f64,
    /// rad: the lidar's step round, between two beams side by side (the VLP-16 and
    /// Ravensim's roof lidar at 10 Hz: 0.2°).
    pub beam_step: f64,
    /// rad: a surface seen at this angle or steeper stays one group along the line of
    /// sight (π/2: `gap` alone, as the Python's `groups.py`).
    pub graze: f64,
    /// m: the most the gap may reach along the line of sight.
    pub max_reach: f64,
    /// m: a group too big to be one thing is joined again with this gap, and what stands
    /// apart from it by more, a person's size, is a thing (0: the whole group is a wall).
    pub split_gap: f64,
}

impl Default for GroupShape {
    fn default() -> Self {
        Self {
            size: 0.25,
            gap: 0.6,
            min_cubes: 2,
            max_size: 8.0,
            beam_step: 0.2_f64.to_radians(),
            graze: 3.5_f64.to_radians(),
            max_reach: 2.0,
            split_gap: 0.0,
        }
    }
}

/// One group of cubes, in the frame the cubes came in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Group {
    /// m: the middle of its outline.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m along x: the outline of the cubes' centres, plus one cube.
    pub length: f64,
    /// m along y.
    pub width: f64,
    /// m: the highest cube's top.
    pub height: f64,
    /// How many cubes.
    pub cubes: usize,
}

/// The groups among `points` (each cube's centre, x y z in m), in the order their first
/// cube comes.
///
/// Cubes join when their flat distance is at most `gap`, or further along the line of
/// sight far off ([`GroupShape::along_sight`]): a flood fill over the grid cells within
/// reach, so the cost grows with the cube count, not the area. Points with a NaN or
/// infinity are left out.
#[must_use]
pub fn group(points: &[[f64; 3]], shape: &GroupShape) -> Vec<Group> {
    let points: Vec<[f64; 3]> = points
        .iter()
        .copied()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .collect();
    // Each grid cell's cubes, the cells in the order they first come.
    let cell_of = |p: &[f64; 3]| {
        (
            (p[0] / shape.size).floor() as i64,
            (p[1] / shape.size).floor() as i64,
        )
    };
    let mut slot: HashMap<(i64, i64), usize> = HashMap::new();
    let mut cells: Vec<((i64, i64), Vec<usize>)> = Vec::new();
    for (i, p) in points.iter().enumerate() {
        let key = cell_of(p);
        let at = *slot.entry(key).or_insert_with(|| {
            cells.push((key, Vec::new()));
            cells.len() - 1
        });
        cells[at].1.push(i);
    }
    let cells_for = |m: f64| ((m / shape.size).ceil() as i64).max(1);
    // The neighbours to look at, nearest rings first: a cell far off looks further (its
    // reach along the line of sight, one cell more for the pair's middle being nearer).
    let per_metre = shape.per_metre();
    let farthest = points.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
    let most = cells_for(shape.reach(farthest, per_metre)) + 1;
    let mut steps: Vec<(i64, i64)> = (-most..=most)
        .flat_map(|dx| (-most..=most).map(move |dy| (dx, dy)))
        .filter(|&d| d != (0, 0))
        .collect();
    steps.sort_by_key(|(dx, dy)| dx.abs().max(dy.abs()));
    let first = |c: usize| points[cells[c].1[0]];
    let mut label: Vec<Option<usize>> = vec![None; cells.len()];
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for start in 0..cells.len() {
        if label[start].is_some() {
            continue;
        }
        let id = groups.len();
        label[start] = Some(id);
        let (mut members, mut todo) = (vec![start], vec![start]);
        while let Some(cell) = todo.pop() {
            let (key, here) = (cells[cell].0, first(cell));
            let along = shape.reach(here[0].hypot(here[1]), per_metre);
            let far = along > shape.gap;
            let reach = cells_for(along) + i64::from(far);
            // Far off, only the cells near the line of sight can join: the others are
            // passed over before the look-up (two cells' slack for the bearing).
            let range = here[0].hypot(here[1]).max(1e-9);
            let (ux, uy) = (here[0] / range, here[1] / range);
            let across_cells = shape.gap / shape.size + 2.0;
            for (dx, dy) in steps
                .iter()
                .take_while(|(dx, dy)| dx.abs().max(dy.abs()) <= reach)
                .filter(|(dx, dy)| {
                    !far || (*dx as f64 * uy - *dy as f64 * ux).abs() <= across_cells
                })
            {
                let Some(&near) = slot.get(&(key.0 + dx, key.1 + dy)) else {
                    continue;
                };
                if label[near].is_some() {
                    continue;
                }
                if shape.joins_by(here, first(near), per_metre) {
                    label[near] = Some(id);
                    members.push(near);
                    todo.push(near);
                }
            }
        }
        groups.push(members);
    }
    groups
        .iter()
        .flat_map(|members| {
            let rows: Vec<[f64; 3]> = members
                .iter()
                .flat_map(|&c| cells[c].1.iter().map(|&i| points[i]))
                .collect();
            if rows.len() < shape.min_cubes {
                return Vec::new();
            }
            let whole = outline(&rows, shape);
            if whole.length.max(whole.width) <= shape.max_size {
                return vec![whole];
            }
            if shape.split_gap <= 0.0 {
                return Vec::new();
            }
            small_pieces(&rows, shape)
        })
        .collect()
}

/// The box round `rows` (at least one cube).
fn outline(rows: &[[f64; 3]], shape: &GroupShape) -> Group {
    let fold = |init: f64, pick: fn(f64, f64) -> f64, axis: usize| {
        rows.iter().map(|p| p[axis]).fold(init, pick)
    };
    let low = |axis| fold(f64::INFINITY, f64::min, axis);
    let high = |axis| fold(f64::NEG_INFINITY, f64::max, axis);
    Group {
        x: (low(0) + high(0)) / 2.0,
        y: (low(1) + high(1)) / 2.0,
        length: high(0) - low(0) + shape.size,
        width: high(1) - low(1) + shape.size,
        height: high(2) + shape.size / 2.0,
        cubes: rows.len(),
    }
}

/// A person's size: what is let out of a group too big to be one thing.
const PERSON_WIDE: f64 = 1.2;
/// m: and as tall.
const PERSON_TALL: (f64, f64) = (1.0, 2.25);

/// The person-sized pieces of a group too big to be one thing (a wall, a hedge, a row of
/// cars), joined again by `split_gap` alone: someone standing beside it (audit 23 Dec: they
/// went out with the wall). The rest, and every piece of any other size, stays the wall's.
fn small_pieces(rows: &[[f64; 3]], shape: &GroupShape) -> Vec<Group> {
    let closer = GroupShape {
        gap: shape.split_gap,
        // No longer reach along the sight: a wall seen at a graze would fall to pieces.
        max_reach: shape.split_gap,
        max_size: f64::INFINITY,
        split_gap: 0.0,
        ..*shape
    };
    group(rows, &closer)
        .into_iter()
        .filter(|g| {
            g.length.max(g.width) <= PERSON_WIDE
                && (PERSON_TALL.0..=PERSON_TALL.1).contains(&g.height)
        })
        .collect()
}

impl GroupShape {
    /// m along the line of sight per m of range: two beams side by side on a surface at
    /// the angle `graze`.
    fn per_metre(&self) -> f64 {
        self.beam_step.tan() / self.graze.sin()
    }

    /// m: how far `gap` reaches along the line of sight at `range` m: two beams side by
    /// side on a surface at the angle `graze`, `gap` at least, `max_reach` at most.
    #[must_use]
    pub fn along_sight(&self, range: f64) -> f64 {
        self.reach(range, self.per_metre())
    }

    fn reach(&self, range: f64, per_metre: f64) -> f64 {
        let reach = range * per_metre;
        if reach.is_nan() {
            self.gap
        } else {
            reach.clamp(self.gap, self.max_reach.max(self.gap))
        }
    }

    /// Whether cubes `a` and `b` (x, y from the sensor, m) are one thing: within `gap`
    /// across the line of sight to their middle and [`GroupShape::along_sight`] along it.
    #[must_use]
    pub fn joins(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        self.joins_by(a, b, self.per_metre())
    }

    fn joins_by(&self, a: [f64; 3], b: [f64; 3], per_metre: f64) -> bool {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let d2 = dx * dx + dy * dy;
        if d2 <= self.gap * self.gap {
            return true;
        }
        let (mx, my) = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0);
        let range = mx.hypot(my);
        let along = self.reach(range, per_metre);
        if along <= self.gap || range == 0.0 || d2 > along * along {
            return false;
        }
        // The offset along the bearing to the middle, and across it.
        let (ux, uy) = (mx / range, my / range);
        let radial = dx * ux + dy * uy;
        let across = dx * uy - dy * ux;
        (across / self.gap).powi(2) + (radial / along).powi(2) <= 1.0
    }
}

/// The groups moved into another frame, given the cubes' frame's pose in it.
///
/// Only the middle turns; length and width stay along the new frame's axes as the outline
/// of the turned box (an upright box that holds the turned one).
#[must_use]
pub fn to_frame(groups: &[Group], pose: Pose2) -> Vec<Group> {
    let (s, c) = pose.yaw.sin_cos();
    groups
        .iter()
        .map(|g| Group {
            x: pose.x + c * g.x - s * g.y,
            y: pose.y + s * g.x + c * g.y,
            length: c.abs() * g.length + s.abs() * g.width,
            width: s.abs() * g.length + c.abs() * g.width,
            ..*g
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box of cubes' centres, 0.25 m apart.
    fn cubes(x: (f64, f64), y: (f64, f64), top: f64) -> Vec<[f64; 3]> {
        let steps = |(from, to): (f64, f64)| {
            let n = ((to - from) / 0.25).round() as usize;
            (0..=n).map(move |i| from + 0.25 * i as f64)
        };
        steps(x)
            .flat_map(|x| steps(y).map(move |y| (x, y)))
            .flat_map(|(x, y)| steps((0.375, top - 0.125)).map(move |z| [x, y, z]))
            .collect()
    }

    #[test]
    fn a_person_beside_a_long_wall_is_a_thing() {
        // A 12 m hedge 3 m to the left, someone 0.5 m from it.
        let mut points = cubes((4.0, 16.0), (3.0, 3.25), 1.5);
        points.extend(cubes((9.0, 9.25), (2.25, 2.5), 1.75));
        let shape = GroupShape::default();
        assert!(
            group(&points, &shape).is_empty(),
            "today: gone with the hedge"
        );
        let split = GroupShape {
            split_gap: 0.4,
            ..shape
        };
        let found = group(&points, &split);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - 9.125).abs() < 1e-9 && (found[0].y - 2.375).abs() < 1e-9);
        // The hedge alone, or something low beside it: still a wall.
        assert!(group(&cubes((4.0, 16.0), (3.0, 3.25), 1.5), &split).is_empty());
        let mut bin = cubes((4.0, 16.0), (3.0, 3.25), 1.5);
        bin.extend(cubes((9.0, 9.25), (2.25, 2.5), 0.75));
        assert!(group(&bin, &split).is_empty());
    }
}

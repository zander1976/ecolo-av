//! Reads a printed AprilTag in a grey picture: our own small reader, one family
//! (tag36h11), the first eight markers.
//!
//! ```text
//! dark against its surroundings ─▶ joined patches ─▶ four corners ─▶ edges to a part of a
//! pixel ─▶ the 8 x 8 cells, straightened ─▶ 36 bits ─▶ the marker nearest, and its turn
//! ```
//!
//! The family (E. Olson, "AprilTag: A robust and flexible visual fiducial system", ICRA
//! 2011; J. Wang, E. Olson, IROS 2016): 6 x 6 cells inside a black border one cell wide, on
//! white. Any two markers, any way round, differ in at least 11 cells, so two misread cells
//! still name the right one. The numbers and the turn are OpenCV's `DICT_APRILTAG_36h11`,
//! so any reader of that family reads our print too. No code taken.

use crate::eye::Pixel;

/// The markers' cells, row by row from the top left, white 1: OpenCV's first eight.
const CODES: [u64; 8] = [
    0x0002_1a14_6bab,
    0x0009_2d18_fe9b,
    0x0007_0890_14bb,
    0x0001_9397_9e27,
    0x0004_4153_d3d7,
    0x0003_5cd5_b8cf,
    0x000a_10ba_56a0,
    0x0002_b874_a608,
];
/// Misread cells it still takes.
const MISREAD: u32 = 2;
/// Cells across, the black border in.
const CELLS: usize = 8;
/// px: the smallest marker it tries, a side.
const SMALLEST: usize = 14;
/// Greys: black and white must differ by this.
const CONTRAST: f64 = 25.0;

/// How many markers it knows.
pub const KNOWN: usize = CODES.len();

/// Whether the cell at `row`, `col` of marker `id` is black: 0 to 7 with the border, and
/// anything outside is the white round it.
#[must_use]
pub fn dark(id: usize, row: i32, col: i32) -> bool {
    match (row, col) {
        (0..=7, 0 | 7) | (0 | 7, 0..=7) => true,
        (1..=6, 1..=6) => {
            let bit = 35 - ((row - 1) * 6 + col - 1);
            CODES[id % KNOWN] >> bit & 1 == 0
        }
        _ => false,
    }
}

/// A marker read.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Marker {
    /// Which.
    pub id: usize,
    /// Its black square's corners: its own top left, then clockwise.
    pub corners: [Pixel; 4],
    /// Cells misread, 0 to 2.
    pub misread: u32,
}

impl Marker {
    /// px: the mean of its sides.
    #[must_use]
    pub fn side(&self) -> f64 {
        (0..4)
            .map(|i| {
                let (a, b) = (self.corners[i], self.corners[(i + 1) % 4]);
                (a.u - b.u).hypot(a.v - b.v)
            })
            .sum::<f64>()
            / 4.0
    }
}

/// A grey picture to read: `data` row by row, `width` x `height`.
#[derive(Debug, Clone, Copy)]
pub struct Picture<'a> {
    width: usize,
    height: usize,
    data: &'a [u8],
}

impl<'a> Picture<'a> {
    /// `None` if `data` isn't `width` x `height` bytes.
    #[must_use]
    pub fn new(width: usize, height: usize, data: &'a [u8]) -> Option<Self> {
        (width > 0 && height > 0 && data.len() == width * height).then_some(Self {
            width,
            height,
            data,
        })
    }

    /// The grey between pixels' middles (a pixel's middle is at .5).
    fn at(&self, p: Pixel) -> Option<f64> {
        let (x, y) = (p.u - 0.5, p.v - 0.5);
        if !(x >= 0.0 && y >= 0.0) {
            return None;
        }
        let (i, j) = (x as usize, y as usize);
        if i + 1 >= self.width || j + 1 >= self.height {
            return None;
        }
        let (fx, fy) = (x - i as f64, y - j as f64);
        let g = |i: usize, j: usize| f64::from(self.data[j * self.width + i]);
        Some(
            (g(i, j) * (1.0 - fx) + g(i + 1, j) * fx) * (1.0 - fy)
                + (g(i, j + 1) * (1.0 - fx) + g(i + 1, j + 1) * fx) * fy,
        )
    }

    /// Every marker in it, each once, the biggest first.
    #[must_use]
    pub fn markers(&self) -> Vec<Marker> {
        let sums = self.sums();
        let mut found: Vec<Marker> = Vec::new();
        // Near, the marker fills the picture; far, it is a few pixels: a window for each.
        for window in [self.width / 40, self.width / 12, self.width / 4] {
            let dark = self.darker(&sums, window.max(4));
            for quad in patches(&dark, self.width, self.height) {
                let marker = self.refine(quad).and_then(|q| self.read(q));
                let Some(m) = marker else { continue };
                match found.iter_mut().find(|f| f.id == m.id) {
                    None => found.push(m),
                    Some(f) if m.misread < f.misread => *f = m,
                    Some(_) => {}
                }
            }
        }
        found.sort_by(|a, b| b.side().total_cmp(&a.side()));
        found
    }

    /// The sum of every pixel above and left of each: a window's mean in four reads.
    fn sums(&self) -> Vec<u32> {
        let w = self.width + 1;
        let mut sums = vec![0u32; w * (self.height + 1)];
        for (j, row) in self.data.chunks_exact(self.width).enumerate() {
            let mut line = 0;
            for (i, &g) in row.iter().enumerate() {
                line += u32::from(g);
                sums[(j + 1) * w + i + 1] = sums[j * w + i + 1] + line;
            }
        }
        sums
    }

    /// Which pixels are darker than the mean of the square of half-side `r` round them.
    fn darker(&self, sums: &[u32], r: usize) -> Vec<bool> {
        let w = self.width + 1;
        let mut dark = Vec::with_capacity(self.data.len());
        for j in 0..self.height {
            let (top, bottom) = (j.saturating_sub(r), (j + r + 1).min(self.height));
            for i in 0..self.width {
                let (left, right) = (i.saturating_sub(r), (i + r + 1).min(self.width));
                let sum = sums[bottom * w + right] + sums[top * w + left]
                    - sums[top * w + right]
                    - sums[bottom * w + left];
                let n = ((bottom - top) * (right - left)) as u32;
                // Darker by 6 greys at least: noise on bare ground isn't an edge.
                dark.push((u32::from(self.data[j * self.width + i]) + 6) * n < sum);
            }
        }
        dark
    }

    /// The same four corners to a part of a pixel: along each side, where the grey crosses
    /// half way; a line through those; the lines' crossings.
    fn refine(&self, quad: [Pixel; 4]) -> Option<[Pixel; 4]> {
        let mut lines = [Line::default(); 4];
        for (i, line) in lines.iter_mut().enumerate() {
            let (a, b) = (quad[i], quad[(i + 1) % 4]);
            let (du, dv) = (b.u - a.u, b.v - a.v);
            let long = du.hypot(dv);
            // Clockwise in a picture (v down): outside is on the left of the way we go.
            let (nu, nv) = (dv / long, -du / long);
            let reach = (long / 16.0).clamp(1.5, 6.0);
            let looks = (long as usize).clamp(8, 60);
            let crossings: Vec<Pixel> = (0..looks)
                .filter_map(|k| {
                    // Not the corners' own ends, where two edges blur together.
                    let t = 0.1 + 0.8 * (k as f64 + 0.5) / looks as f64;
                    let on = Pixel::new(a.u + t * du, a.v + t * dv);
                    let look = |s: f64| self.at(Pixel::new(on.u + s * nu, on.v + s * nv));
                    let half = (look(-reach)? + look(reach)?) / 2.0;
                    if look(reach)? - look(-reach)? < CONTRAST {
                        return None;
                    }
                    let steps = (reach * 8.0) as i32;
                    let mut before = look(-reach)?;
                    for k in 1..=steps {
                        let s = -reach + 2.0 * reach * f64::from(k) / f64::from(steps);
                        let now = look(s)?;
                        if before < half && now >= half {
                            let back = (now - half) / (now - before);
                            let s = s - back * 2.0 * reach / f64::from(steps);
                            return Some(Pixel::new(on.u + s * nu, on.v + s * nv));
                        }
                        before = now;
                    }
                    None
                })
                .collect();
            if crossings.len() * 2 < looks {
                return None;
            }
            *line = Line::through(&crossings)?;
        }
        let mut corners = quad;
        for (i, corner) in corners.iter_mut().enumerate() {
            let better = lines[(i + 3) % 4].crossing(&lines[i])?;
            if (better.u - corner.u).hypot(better.v - corner.v) > 6.0 {
                return None;
            }
            *corner = better;
        }
        Some(corners)
    }

    /// The marker inside four corners (clockwise), if its cells are one we know.
    fn read(&self, quad: [Pixel; 4]) -> Option<Marker> {
        let cells = Straight::new(&quad)?;
        let grey = |row: f64, col: f64| -> Option<f64> {
            let at = |dr: f64, dc: f64| self.at(cells.cell(row + 0.5 + dr, col + 0.5 + dc));
            Some(
                (at(0.0, 0.0)? * 2.0
                    + at(-0.2, -0.2)?
                    + at(-0.2, 0.2)?
                    + at(0.2, -0.2)?
                    + at(0.2, 0.2)?)
                    / 6.0,
            )
        };
        // The border is black and what is round it is white: what those are here and now.
        let (mut black, mut white) = (Vec::new(), Vec::new());
        for k in 0..CELLS {
            let k = k as f64;
            for (row, col) in [(0.0, k), (7.0, k), (k, 0.0), (k, 7.0)] {
                black.push(grey(row, col)?);
            }
            // Just outside, so a narrow white rim is enough.
            for (row, col) in [(-0.8, k), (7.8, k), (k, -0.8), (k, 7.8)] {
                white.extend(self.at(cells.cell(row + 0.5, col + 0.5)));
            }
        }
        if white.len() < 2 * CELLS {
            return None;
        }
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let (b, w) = (mean(&black), mean(&white));
        let half = (b + w) / 2.0;
        if w - b < CONTRAST || black.iter().filter(|&&g| g > half).count() > 2 {
            return None;
        }
        let mut bits = 0u64;
        for row in 1..=6 {
            for col in 1..=6 {
                bits = bits << 1 | u64::from(grey(f64::from(row), f64::from(col))? > half);
            }
        }
        for turn in 0..4 {
            for (id, code) in CODES.iter().enumerate() {
                let misread = (bits ^ code).count_ones();
                if misread <= MISREAD {
                    // Turned `turn` quarter turns left to stand upright: its top left was
                    // `turn` corners further on.
                    let corners = std::array::from_fn(|k| quad[(k + turn) % 4]);
                    return Some(Marker {
                        id,
                        corners,
                        misread,
                    });
                }
            }
            bits = quarter_left(bits);
        }
        None
    }
}

/// The 6 x 6 cells turned a quarter left: what was the right column is the top row.
fn quarter_left(bits: u64) -> u64 {
    (0..36).fold(0, |out, k| {
        let (row, col) = (k / 6, k % 6);
        out << 1 | bits >> (35 - (col * 6 + 5 - row)) & 1
    })
}

/// A line in the picture: `nu u + nv v = d`.
#[derive(Debug, Clone, Copy, Default)]
struct Line {
    nu: f64,
    nv: f64,
    d: f64,
}

impl Line {
    /// The best through the points; those over 1.5 deviations off are left out once.
    fn through(points: &[Pixel]) -> Option<Self> {
        let first = Self::fit(points)?;
        let off = |p: &Pixel| (first.nu * p.u + first.nv * p.v - first.d).abs();
        let spread = (points.iter().map(|p| off(p).powi(2)).sum::<f64>() / points.len() as f64)
            .sqrt()
            .max(0.05);
        let kept: Vec<Pixel> = points
            .iter()
            .filter(|p| off(p) <= 1.5 * spread)
            .copied()
            .collect();
        Self::fit(&kept).or(Some(first))
    }

    fn fit(points: &[Pixel]) -> Option<Self> {
        if points.len() < 3 {
            return None;
        }
        let n = points.len() as f64;
        let (mu, mv) = (
            points.iter().map(|p| p.u).sum::<f64>() / n,
            points.iter().map(|p| p.v).sum::<f64>() / n,
        );
        let (mut uu, mut uv, mut vv) = (0.0, 0.0, 0.0);
        for p in points {
            let (u, v) = (p.u - mu, p.v - mv);
            uu += u * u;
            uv += u * v;
            vv += v * v;
        }
        // Along it: the direction of the most spread.
        let along = 0.5 * (2.0 * uv).atan2(uu - vv);
        let (nu, nv) = (-along.sin(), along.cos());
        Some(Self {
            nu,
            nv,
            d: nu * mu + nv * mv,
        })
    }

    fn crossing(&self, o: &Line) -> Option<Pixel> {
        let det = self.nu * o.nv - self.nv * o.nu;
        (det.abs() > 0.1).then(|| {
            Pixel::new(
                (self.d * o.nv - self.nv * o.d) / det,
                (self.nu * o.d - self.d * o.nu) / det,
            )
        })
    }
}

/// The 8 x 8 cells laid over four corners: the straight-line map between two views of a
/// flat thing (Heckbert's square to quadrilateral).
struct Straight {
    m: [f64; 8],
}

impl Straight {
    fn new(q: &[Pixel; 4]) -> Option<Self> {
        let (du1, du2) = (q[1].u - q[2].u, q[3].u - q[2].u);
        let (dv1, dv2) = (q[1].v - q[2].v, q[3].v - q[2].v);
        let su = q[0].u - q[1].u + q[2].u - q[3].u;
        let sv = q[0].v - q[1].v + q[2].v - q[3].v;
        let det = du1 * dv2 - du2 * dv1;
        if det.abs() < 1e-9 {
            return None;
        }
        let g = (su * dv2 - du2 * sv) / det;
        let h = (du1 * sv - su * dv1) / det;
        Some(Self {
            m: [
                q[1].u - q[0].u + g * q[1].u,
                q[3].u - q[0].u + h * q[3].u,
                q[0].u,
                q[1].v - q[0].v + g * q[1].v,
                q[3].v - q[0].v + h * q[3].v,
                q[0].v,
                g,
                h,
            ],
        })
    }

    /// Where `row`, `col` (in cells, from its top left corner) is in the picture.
    fn cell(&self, row: f64, col: f64) -> Pixel {
        let (x, y) = (col / CELLS as f64, row / CELLS as f64);
        let m = &self.m;
        let w = m[6] * x + m[7] * y + 1.0;
        Pixel::new(
            (m[0] * x + m[1] * y + m[2]) / w,
            (m[3] * x + m[4] * y + m[5]) / w,
        )
    }
}

/// The dark patches with four straight sides: their corners, clockwise in the picture.
fn patches(dark: &[bool], width: usize, height: usize) -> Vec<[Pixel; 4]> {
    let mut seen = vec![false; dark.len()];
    let mut out = Vec::new();
    let mut todo = Vec::new();
    // Each row's first and last pixel of the patch: enough for its outline's hull.
    let mut ends: Vec<(usize, usize)> = Vec::new();
    for start in 0..dark.len() {
        if !dark[start] || seen[start] {
            continue;
        }
        seen[start] = true;
        todo.push(start);
        ends.clear();
        let top = start / width;
        let (mut left, mut right, mut edge) = (width, 0, false);
        while let Some(p) = todo.pop() {
            let (i, j) = (p % width, p / width);
            // The scan starts at a patch's highest row, so j is never above it.
            if ends.len() <= j - top {
                ends.resize(j - top + 1, (width, 0));
            }
            let row = &mut ends[j - top];
            *row = (row.0.min(i), row.1.max(i));
            (left, right) = (left.min(i), right.max(i));
            edge |= i == 0 || j == 0 || i + 1 == width || j + 1 == height;
            let mut join = |q: usize| {
                if dark[q] && !seen[q] {
                    seen[q] = true;
                    todo.push(q);
                }
            };
            if i > 0 {
                join(p - 1);
            }
            if i + 1 < width {
                join(p + 1);
            }
            if j > 0 {
                join(p - width);
            }
            if j + 1 < height {
                join(p + width);
            }
        }
        if edge || right < left + SMALLEST || ends.len() < SMALLEST {
            continue;
        }
        let outline: Vec<Pixel> = ends
            .iter()
            .enumerate()
            .filter(|(_, e)| e.0 <= e.1)
            .flat_map(|(k, &(a, b))| {
                let v = (top + k) as f64;
                let (a, b) = (a as f64, (b + 1) as f64);
                [
                    Pixel::new(a, v),
                    Pixel::new(b, v),
                    Pixel::new(a, v + 1.0),
                    Pixel::new(b, v + 1.0),
                ]
            })
            .collect();
        out.extend(four_corners(&hull(outline)));
    }
    out
}

fn cross(o: Pixel, a: Pixel, b: Pixel) -> f64 {
    (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u)
}

/// The points' hull, clockwise in the picture (v down).
fn hull(mut points: Vec<Pixel>) -> Vec<Pixel> {
    points.sort_by(|a, b| a.u.total_cmp(&b.u).then(a.v.total_cmp(&b.v)));
    points.dedup();
    let half = |points: &mut dyn Iterator<Item = Pixel>| {
        let mut h: Vec<Pixel> = Vec::new();
        for p in points {
            while h.len() > 1 && cross(h[h.len() - 2], h[h.len() - 1], p) <= 0.0 {
                h.pop();
            }
            h.push(p);
        }
        h.pop();
        h
    };
    let mut hull = half(&mut points.iter().copied());
    hull.extend(half(&mut points.iter().rev().copied()));
    hull
}

fn area(points: &[Pixel]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            a.u * b.v - b.u * a.v
        })
        .sum::<f64>()
        / 2.0
}

/// The four corners of a hull that is nearly a quadrilateral, in the hull's order.
fn four_corners(hull: &[Pixel]) -> Option<[Pixel; 4]> {
    if hull.len() < 4 {
        return None;
    }
    let far = |from: Pixel| {
        hull.iter()
            .copied()
            .max_by(|a, b| {
                let d = |p: &Pixel| (p.u - from.u).hypot(p.v - from.v);
                d(a).total_cmp(&d(b))
            })
            .unwrap_or(from)
    };
    let n = hull.len() as f64;
    let middle = Pixel::new(
        hull.iter().map(|p| p.u).sum::<f64>() / n,
        hull.iter().map(|p| p.v).sum::<f64>() / n,
    );
    let a = far(middle);
    let c = far(a);
    let side = |s: f64| {
        hull.iter()
            .copied()
            .max_by(|p, q| (s * cross(a, c, *p)).total_cmp(&(s * cross(a, c, *q))))
    };
    // Clockwise with v down is a positive cross: b before c is on the negative side.
    let (b, d) = (side(-1.0)?, side(1.0)?);
    let quad = [a, b, c, d];
    let (whole, ours) = (area(hull), area(&quad));
    (ours > 0.0 && ours > 0.82 * whole).then_some(quad)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        draw::{picture, Grey, Light, Noise, Pad},
        eye::Eye,
    };
    use sim_core::math::{wrap, Pose, Vec3};

    fn read(g: &Grey) -> Vec<Marker> {
        Picture::new(g.width, g.height, &g.data)
            .expect("its size")
            .markers()
    }

    fn pad(id: usize, yaw: f64) -> Pad {
        Pad {
            id,
            side: 0.8,
            middle: Vec3::new(0.3, -0.2, 0.0),
            yaw,
        }
    }

    #[test]
    fn a_quarter_turn_four_times_is_none() {
        for code in CODES {
            let once = quarter_left(code);
            assert_ne!(once, code);
            assert_eq!(quarter_left(quarter_left(quarter_left(once))), code);
        }
    }

    #[test]
    fn any_two_markers_differ_in_11_cells_any_way_round() {
        for (i, a) in CODES.iter().enumerate() {
            for (j, b) in CODES.iter().enumerate() {
                let mut b = *b;
                for turn in 0..4 {
                    if (i, 0) != (j, turn) {
                        assert!((a ^ b).count_ones() >= 11, "{i} {j} {turn}");
                    }
                    b = quarter_left(b);
                }
            }
        }
    }

    /// Every marker, high and low, tilted and turned: the right one, in the right place.
    #[test]
    fn it_reads_every_marker_from_any_side_and_height() {
        let eye = Eye::under_the_quad();
        let mut noise = Noise::new(1);
        for id in 0..KNOWN {
            for (k, z) in [1.2, 3.0, 6.0, 10.0].into_iter().enumerate() {
                let yaw = id as f64 * 0.77 + k as f64 * 1.3;
                let tilt = [0.06 * k as f64, -0.05 * k as f64, -0.4 * id as f64];
                // Low down it only fits the picture from nearly over it.
                let aside = 0.05 * z;
                let drone = Pose::from_xyz_rpy([0.3 - aside, -0.2 + aside, z], tilt);
                let p = pad(id, yaw);
                let seen = read(&picture(&eye, &drone, &[p], &Light::default(), &mut noise));
                assert_eq!(seen.len(), 1, "marker {id} from {z} m");
                assert_eq!(seen[0].id, id);
                let s = eye
                    .flat_square(&drone.rotation, &seen[0].corners, p.side)
                    .expect("down");
                let off = s.from_drone - (p.middle - drone.position);
                let near = 0.01 + 0.012 * z;
                assert!(off.x.hypot(off.y) < near, "{off:?} from {z} m");
                assert!(off.z.abs() < 0.03 * z, "{off:?} from {z} m");
                assert!(wrap(s.yaw - yaw).abs() < 0.05, "{} for {yaw}", s.yaw);
                assert!(s.misfit < 0.06, "{}", s.misfit);
            }
        }
    }

    #[test]
    fn it_reads_two_at_once() {
        let eye = Eye::under_the_quad();
        let other = Pad {
            id: 6,
            middle: Vec3::new(-1.0, 1.0, 0.0),
            ..pad(6, 1.0)
        };
        let drone = Pose::from_xyz_rpy([0.0, 0.0, 5.0], [0.0; 3]);
        let g = picture(
            &eye,
            &drone,
            &[pad(2, 0.0), other],
            &Light::default(),
            &mut Noise::new(2),
        );
        let mut ids: Vec<usize> = read(&g).iter().map(|m| m.id).collect();
        ids.sort_unstable();
        assert_eq!(ids, [2, 6]);
    }

    #[test]
    fn in_poor_light_with_a_shadow_and_noise() {
        let eye = Eye::under_the_quad();
        let light = Light {
            greys: [25.0, 90.0, 55.0],
            slope: 0.8,
            noise: 6.0,
        };
        let drone = Pose::from_xyz_rpy([0.0, 0.0, 4.0], [0.1, 0.1, 0.0]);
        let g = picture(&eye, &drone, &[pad(3, 0.5)], &light, &mut Noise::new(3));
        assert_eq!(read(&g).first().map(|m| m.id), Some(3));
    }

    #[test]
    fn half_out_of_the_picture_it_isnt_read() {
        let eye = Eye::under_the_quad();
        let drone = Pose::from_xyz_rpy([0.0, 2.4, 3.0], [0.0; 3]);
        let p = Pad {
            middle: Vec3::ZERO,
            ..pad(0, 0.0)
        };
        let g = picture(&eye, &drone, &[p], &Light::default(), &mut Noise::new(4));
        assert_eq!(read(&g), []);
    }

    /// Bare ground and pure noise name no marker, 40 pictures.
    #[test]
    fn it_names_nothing_that_isnt_there() {
        let eye = Eye::under_the_quad();
        let mut noise = Noise::new(9);
        for k in 0..20 {
            let drone = Pose::from_xyz_rpy([f64::from(k), 0.0, 3.0], [0.0; 3]);
            let ground = picture(&eye, &drone, &[], &Light::default(), &mut noise);
            assert_eq!(read(&ground), []);
            let snow = Grey {
                data: (0..640 * 480)
                    .map(|_| (noise.even() * 255.0) as u8)
                    .collect(),
                ..ground
            };
            assert_eq!(read(&snow), []);
        }
    }

    #[test]
    fn a_picture_of_the_wrong_size_is_refused() {
        assert!(Picture::new(4, 4, &[0; 15]).is_none());
        assert!(Picture::new(0, 0, &[]).is_none());
    }
}

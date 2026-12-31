//! A QP solved exactly: Goldfarb and Idnani's dual active set method ("A numerically
//! stable dual method for solving strictly convex quadratic programs", Mathematical
//! Programming 27, 1983). For the plan with barriers (31 Dec).
//!
//! It starts at the cheapest answer with no limits at all, then takes in the limit broken
//! most, one at a time, letting go of any that no longer binds, until none is broken. So
//! it ends at the answer itself after about as many steps as limits bind, where the ADMM
//! ([`crate::qp`]) creeps up on it: beside a long thing its rows are nearly parallel, the
//! ADMM ran out of iterations tick after tick, and the car stood beside a parked truck.
//!
//! P must be positive definite (the plan's is: every input and slack has a cost).

use crate::qp::{cholesky, Problem, QpError, Solution};

/// How far a limit may be missed, on its row scaled to length 1.
const MISSED: f64 = 1e-8;
/// Steps at most, for each unknown: far more than it takes, a stop for rounding's sake.
const STEPS_EACH: usize = 20;

/// One side of one row: `sign * row . z >= bound`.
#[derive(Clone, Copy)]
struct Side {
    row: usize,
    sign: f64,
    bound: f64,
}

/// The limits held as equalities, and the factors that say how to move along them.
struct Held {
    n: usize,
    /// J, by columns: J' P J = I. Its first `sides.len()` columns span the held limits.
    j: Vec<f64>,
    /// R, upper triangular, by columns of `n`: J' N = [R; 0], N the held limits' rows.
    r: Vec<f64>,
    sides: Vec<Side>,
    /// Each held limit's multiplier (at or above 0).
    force: Vec<f64>,
}

impl Held {
    fn new(p: &[f64], n: usize) -> Result<Self, QpError> {
        let l = cholesky(p, n)?;
        // J = L^-T: column c of J is row c of L^-1.
        let mut j = vec![0.0; n * n];
        for col in 0..n {
            // L x = e_col, forwards; x_i goes to J's (row col, column i).
            let mut x = vec![0.0; n];
            for i in col..n {
                let dot: f64 = (col..i).map(|k| l[i * n + k] * x[k]).sum();
                x[i] = (f64::from(u8::from(i == col)) - dot) / l[i * n + i];
                j[i * n + col] = x[i];
            }
        }
        Ok(Held {
            n,
            j,
            r: vec![0.0; n * n],
            sides: Vec::new(),
            force: Vec::new(),
        })
    }

    fn column(&self, c: usize) -> &[f64] {
        &self.j[c * self.n..(c + 1) * self.n]
    }

    /// Turn J's columns `c` and `c + 1` by a rotation that takes (a, b) to (|(a, b)|, 0).
    fn turn(&mut self, c: usize, a: f64, b: f64) -> (f64, f64, f64) {
        let size = a.hypot(b);
        if size == 0.0 {
            return (1.0, 0.0, 0.0);
        }
        let (cos, sin) = (a / size, b / size);
        let (left, right) = self.j[c * self.n..(c + 2) * self.n].split_at_mut(self.n);
        for (x, y) in left.iter_mut().zip(right) {
            (*x, *y) = (cos * *x + sin * *y, cos * *y - sin * *x);
        }
        (cos, sin, size)
    }

    /// Hold `side` too; `d` is J' times its row.
    fn take(&mut self, side: Side, force: f64, mut d: Vec<f64>) {
        let q = self.sides.len();
        for c in (q..self.n - 1).rev() {
            let (.., size) = self.turn(c, d[c], d[c + 1]);
            (d[c], d[c + 1]) = (size, 0.0);
        }
        self.r[q * self.n..=q * self.n + q].copy_from_slice(&d[..=q]);
        self.sides.push(side);
        self.force.push(force);
    }

    /// Let go of held limit `k`.
    fn drop(&mut self, k: usize) {
        let n = self.n;
        self.sides.remove(k);
        self.force.remove(k);
        let left = self.sides.len();
        // R's later columns move one left, and a rotation each makes it triangular again.
        for c in k..left {
            self.r.copy_within((c + 1) * n..(c + 1) * n + c + 2, c * n);
        }
        for c in k..left {
            let (a, b) = (self.r[c * n + c], self.r[c * n + c + 1]);
            let (cos, sin, _) = self.turn(c, a, b);
            for later in c..left {
                let (x, y) = (self.r[later * n + c], self.r[later * n + c + 1]);
                self.r[later * n + c] = cos * x + sin * y;
                self.r[later * n + c + 1] = cos * y - sin * x;
            }
        }
    }

    /// How the held limits' forces give way to a new one's: R^-1 d.
    fn give(&self, d: &[f64]) -> Vec<f64> {
        let q = self.sides.len();
        let mut out = d[..q].to_vec();
        for i in (0..q).rev() {
            let dot: f64 = (i + 1..q).map(|c| self.r[c * self.n + i] * out[c]).sum();
            out[i] = (out[i] - dot) / self.r[i * self.n + i];
        }
        out
    }
}

/// The exact answer of `problem`, or `None` when its limits can't all be held (or
/// rounding kept it from an end): [`Problem::solve`] then gives its best.
///
/// # Errors
///
/// [`QpError`]: the sizes don't fit, a bound is crossed, or P isn't positive definite.
pub fn solve(problem: &Problem<'_>) -> Result<Option<Solution>, QpError> {
    problem.check()?;
    let Problem { p, q, a, lo, hi } = *problem;
    let (n, m) = (q.len(), a.rows());
    let mut held = Held::new(p, n)?;
    // No limits: z = -P^-1 q = -J J' q.
    let mut z = vec![0.0; n];
    for c in 0..n {
        let column = held.column(c);
        let along: f64 = column.iter().zip(q).map(|(j, q)| j * q).sum();
        z.iter_mut().zip(column).for_each(|(z, j)| *z -= along * j);
    }
    let size: Vec<f64> = (0..m)
        .map(|r| a.row(r).map(|(_, v)| v * v).sum::<f64>().sqrt())
        .collect();
    let mut az = vec![0.0; m];
    let mut steps = 0;
    loop {
        // The limit missed by most.
        a.mul_into(&z, &mut az);
        if !z.iter().chain(&az).all(|v| v.is_finite()) {
            return Ok(None);
        }
        let missed = (0..m)
            .filter(|&r| size[r] > 0.0)
            .flat_map(|r| {
                let below = (
                    lo[r] - az[r],
                    Side {
                        row: r,
                        sign: 1.0,
                        bound: lo[r],
                    },
                );
                let above = (
                    az[r] - hi[r],
                    Side {
                        row: r,
                        sign: -1.0,
                        bound: -hi[r],
                    },
                );
                [below, above].map(|(by, side)| (by / size[r], side))
            })
            .max_by(|(a, _), (b, _)| a.total_cmp(b))
            .filter(|(by, _)| *by > MISSED);
        let Some((_, side)) = missed else {
            let mut y = vec![0.0; m];
            for (s, f) in held.sides.iter().zip(&held.force) {
                y[s.row] -= s.sign * f;
            }
            return Ok(Some(Solution {
                z,
                y,
                iterations: steps,
                solved: true,
            }));
        };
        // Push on it until it holds; a held limit whose force runs out goes on the way.
        let mut force = 0.0;
        loop {
            steps += 1;
            if steps > STEPS_EACH * n {
                return Ok(None);
            }
            let d: Vec<f64> = (0..n)
                .map(|c| {
                    let column = held.column(c);
                    side.sign * a.row(side.row).map(|(i, v)| v * column[i]).sum::<f64>()
                })
                .collect();
            let free = held.sides.len();
            // |the way left to move|², against the row's own: 0 when the held limits pin it.
            let room: f64 = d[free..].iter().map(|v| v * v).sum();
            let whole: f64 = d.iter().map(|v| v * v).sum();
            let pinned = room <= 1e-14 * whole;
            let give = held.give(&d);
            let first_out = give
                .iter()
                .zip(&held.force)
                .enumerate()
                .filter(|(_, (g, _))| **g > 0.0)
                .map(|(k, (g, f))| (f / g, k))
                .min_by(|(a, _), (b, _)| a.total_cmp(b));
            let now: f64 = side.sign * a.row(side.row).map(|(i, v)| v * z[i]).sum::<f64>();
            let whole_way = if pinned {
                f64::INFINITY
            } else {
                (side.bound - now) / room
            };
            let (push, out) = match first_out {
                Some((t, k)) if t < whole_way => (t, Some(k)),
                _ if pinned => return Ok(None),
                _ => (whole_way, None),
            };
            if !pinned {
                for (c, dc) in d.iter().enumerate().skip(free) {
                    let by = push * dc;
                    z.iter_mut()
                        .zip(held.column(c))
                        .for_each(|(z, j)| *z += by * j);
                }
            }
            for (f, g) in held.force.iter_mut().zip(&give) {
                *f = (*f - push * g).max(0.0);
            }
            force += push;
            match out {
                Some(k) => held.drop(k),
                None => {
                    held.take(side, force, d);
                    break;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::qp::{RowMatrix, Settings};

    /// A small, repeatable source of numbers in -1..1.
    struct Dice(u64);
    impl Dice {
        fn roll(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let unit = f64::from(u32::try_from(self.0 >> 32).unwrap_or(0)) / f64::from(u32::MAX);
            2.0 * unit - 1.0
        }
    }

    #[test]
    fn a_box_holds_the_answer_at_its_edge() {
        // min (x - 3)^2, 0 <= x <= 1: x = 1, its multiplier 4, as qp.rs's.
        let mut a = RowMatrix::new(1);
        a.push_row([(0, 1.0)]);
        let s = solve(&Problem {
            p: &[2.0],
            q: &[-6.0],
            a: &a,
            lo: &[0.0],
            hi: &[1.0],
        })
        .unwrap()
        .unwrap();
        assert!((s.z[0] - 1.0).abs() < 1e-12 && (s.y[0] - 4.0).abs() < 1e-12);
    }

    #[test]
    fn limits_that_cannot_all_hold_have_no_answer() {
        let mut a = RowMatrix::new(1);
        a.push_row([(0, 1.0)]);
        a.push_row([(0, 1.0)]);
        let inf = f64::INFINITY;
        let none = solve(&Problem {
            p: &[1.0],
            q: &[0.0],
            a: &a,
            lo: &[2.0, -inf],
            hi: &[inf, 1.0],
        });
        assert_eq!(none, Ok(None));
        let crossed = solve(&Problem {
            p: &[1.0],
            q: &[0.0],
            a: &a,
            lo: &[2.0, 0.0],
            hi: &[1.0, 1.0],
        });
        assert_eq!(crossed, Err(QpError::BoundsCrossed));
    }

    #[test]
    fn it_is_the_cheapest_answer_within_the_limits() {
        // 200 random problems with nearly parallel rows (a long thing's): what makes an
        // answer the best one (Karush, Kuhn and Tucker) is checked, not another solver.
        let mut dice = Dice(7);
        for _ in 0..200 {
            let (n, m) = (12, 40);
            let root: Vec<f64> = (0..n * n).map(|_| dice.roll()).collect();
            let mut p = vec![0.0; n * n];
            for i in 0..n {
                for j in 0..n {
                    p[i * n + j] = (0..n).map(|k| root[k * n + i] * root[k * n + j]).sum();
                }
                p[i * n + i] += 0.1;
            }
            let q: Vec<f64> = (0..n).map(|_| 5.0 * dice.roll()).collect();
            let inside: Vec<f64> = (0..n).map(|_| dice.roll()).collect();
            let base: Vec<f64> = (0..n).map(|_| dice.roll()).collect();
            let (mut a, mut lo, mut hi) = (RowMatrix::new(n), vec![], vec![]);
            for r in 0..m {
                let near = if r % 2 == 0 { 0.01 } else { 1.0 };
                let row: Vec<f64> = base.iter().map(|b| b + near * dice.roll()).collect();
                let at: f64 = row.iter().zip(&inside).map(|(r, x)| r * x).sum();
                a.push_row(row.into_iter().enumerate());
                lo.push(at - 0.1 * dice.roll().abs());
                hi.push(if r % 3 == 0 {
                    f64::INFINITY
                } else {
                    at + 0.1 * dice.roll().abs()
                });
            }
            let s = solve(&Problem {
                p: &p,
                q: &q,
                a: &a,
                lo: &lo,
                hi: &hi,
            })
            .unwrap()
            .unwrap();
            let mut az = vec![0.0; m];
            a.mul_into(&s.z, &mut az);
            let mut pull = vec![0.0; n];
            a.mul_t_into(&s.y, &mut pull);
            for i in 0..n {
                let slope: f64 =
                    (0..n).map(|j| p[i * n + j] * s.z[j]).sum::<f64>() + q[i] + pull[i];
                assert!(slope.abs() < 1e-6, "the slope {slope}");
            }
            for r in 0..m {
                assert!(az[r] > lo[r] - 1e-6 && az[r] < hi[r] + 1e-6);
                // A force only from the side that is touched.
                assert!(s.y[r] <= 1e-9 || (az[r] - hi[r]).abs() < 1e-6);
                assert!(s.y[r] >= -1e-9 || (az[r] - lo[r]).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn a_number_that_is_not_one_is_never_an_answer() {
        let mut a = RowMatrix::new(1);
        a.push_row([(0, 1.0)]);
        let none = solve(&Problem {
            p: &[1.0],
            q: &[f64::NAN],
            a: &a,
            lo: &[0.0],
            hi: &[1.0],
        });
        assert_eq!(none, Ok(None));
    }

    #[test]
    fn it_agrees_with_the_admm() {
        let mut a = RowMatrix::new(2);
        a.push_row([(0, 1.0), (1, 1.0)]);
        a.push_row([(1, 1.0)]);
        let problem = Problem {
            p: &[2.0, 0.0, 0.0, 2.0],
            q: &[0.0, 0.0],
            a: &a,
            lo: &[1.0, f64::NEG_INFINITY],
            hi: &[1.0, 0.2],
        };
        let exact = solve(&problem).unwrap().unwrap();
        let admm = problem
            .solve(
                None,
                None,
                &Settings {
                    eps: 1e-9,
                    max_iter: 9000,
                    ..Settings::default()
                },
            )
            .unwrap();
        for (e, a) in exact.z.iter().zip(&admm.z) {
            assert!((e - a).abs() < 1e-6, "{e} against {a}");
        }
    }
}

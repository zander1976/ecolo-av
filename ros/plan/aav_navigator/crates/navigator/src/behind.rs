//! Is there room behind the car? The BackUp recovery's straight line, checked against the
//! local costmap before the car takes it (the audit of 23 Dec, 6; Ben, 24 Dec: reversing
//! stays, never blind).

use crate::Pose;

/// A cell with something in it (Nav2's `LETHAL_OBSTACLE`). The inflation round it isn't.
const LETHAL: u8 = 254;

/// The local costmap: raw costs in the odometry's frame, never turned.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Costs {
    /// m, a cell's side.
    pub resolution: f64,
    /// m: the first cell's corner.
    pub origin: (f64, f64),
    /// Cells a row.
    pub width: usize,
    /// Row by row from the origin.
    pub cells: Vec<u8>,
}

impl Costs {
    /// The cost at a point; `None` off the grid.
    #[must_use]
    pub fn at(&self, x: f64, y: f64) -> Option<u8> {
        let col = ((x - self.origin.0) / self.resolution).floor();
        let row = ((y - self.origin.1) / self.resolution).floor();
        if col < 0.0 || row < 0.0 || col >= self.width as f64 {
            return None;
        }
        self.cells
            .get(row as usize * self.width + col as usize)
            .copied()
    }
}

/// The car's body, for the strip it sweeps going straight back.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    /// m: the rear bumper behind base_link.
    pub rear: f64,
    /// m: half the width, with the room to keep at each side.
    pub half_width: f64,
}

/// m the car (`car`, in the costmap's frame) can go straight back before its bumper meets
/// something, at most `distance`. Off the grid counts as something: nobody has looked there.
#[must_use]
pub fn clear_behind(costs: &Costs, car: &Pose, body: &Body, distance: f64) -> f64 {
    if !(costs.resolution > 0.0 && distance > 0.0) {
        return 0.0;
    }
    let step = costs.resolution / 2.0;
    let across = (body.half_width / step).ceil() as i64;
    let (sin, cos) = car.yaw.sin_cos();
    let mut back = 0.0;
    while back < distance {
        let x = -(body.rear + back);
        let hit = (-across..=across).any(|i| {
            let y = (i as f64 * step).clamp(-body.half_width, body.half_width);
            costs
                .at(car.x + x * cos - y * sin, car.y + x * sin + y * cos)
                .is_none_or(|cost| cost == LETHAL)
        });
        if hit {
            return back;
        }
        back += step;
    }
    distance
}

#[cfg(test)]
mod tests {
    use super::*;

    const BODY: Body = Body {
        rear: 0.4,
        half_width: 0.6,
    };

    /// 20 m x 20 m round the origin, something at each point.
    fn with(things: &[(f64, f64)]) -> Costs {
        let mut c = Costs {
            resolution: 0.1,
            origin: (-10.0, -10.0),
            width: 200,
            cells: vec![0; 200 * 200],
        };
        for &(x, y) in things {
            let i = ((y + 10.0) / 0.1) as usize * 200 + ((x + 10.0) / 0.1) as usize;
            c.cells[i] = LETHAL;
        }
        c
    }

    #[test]
    fn an_empty_road_is_clear_and_a_post_ends_it() {
        let car = Pose::new(0.0, 0.0, 0.0);
        assert_eq!(clear_behind(&with(&[]), &car, &BODY, 4.94), 4.94);
        let room = clear_behind(&with(&[(-3.0, 0.5)]), &car, &BODY, 4.94);
        assert!((room - 2.6).abs() < 0.15, "{room}");
        // Beside the strip, or in front: no matter.
        let beside = with(&[(-3.0, 0.8), (2.5, 0.0)]);
        assert_eq!(clear_behind(&beside, &car, &BODY, 4.94), 4.94);
    }

    #[test]
    fn it_turns_with_the_car_and_stops_at_the_maps_edge() {
        let up = Pose::new(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        let room = clear_behind(&with(&[(0.0, -2.0)]), &up, &BODY, 4.94);
        assert!((room - 1.6).abs() < 0.15, "{room}");
        let edge = Pose::new(-8.0, 0.0, 0.0);
        let room = clear_behind(&with(&[]), &edge, &BODY, 4.94);
        assert!((room - 1.6).abs() < 0.1, "{room}");
        assert_eq!(clear_behind(&Costs::default(), &up, &BODY, 1.0), 0.0);
    }
}

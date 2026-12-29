//! The detector's boxes, from above, as people standing on the map.
//!
//! From above a person's box is their head and shoulders, or, off to the side, the whole of
//! them leaning away from the middle of the picture. The box's middle is their middle, half
//! their height up: so its sight line is met at that height, not on the ground.

use crate::eye::{Doubt, Eye, Ground, Pixel};
use sim_core::math::Pose;

/// m: half a person's height, and how much that varies.
const HALF_HEIGHT: f64 = 0.85;
const HALF_HEIGHT_SIGMA: f64 = 0.15;

/// One box from the detector.
#[derive(Debug, Clone, PartialEq)]
pub struct Boxed {
    /// Its word: "person".
    pub name: String,
    /// 0 to 1.
    pub score: f64,
    /// The box's middle.
    pub middle: Pixel,
    /// px: its width and height.
    pub size: [f64; 2],
}

/// Somebody, on the map.
#[derive(Debug, Clone, PartialEq)]
pub struct Person {
    /// Where they stand, and how sure.
    pub ground: Ground,
    /// The detector's score.
    pub score: f64,
}

/// The people among the boxes scoring at least `least`, the drone at `drone`.
#[must_use]
pub fn people(eye: &Eye, drone: &Pose, boxes: &[Boxed], least: f64, doubt: &Doubt) -> Vec<Person> {
    boxes
        .iter()
        .filter(|b| b.name == "person" && b.score >= least)
        .filter_map(|b| {
            // A box's own edges are its doubt: a tenth of it; and how tall they are.
            let doubt = Doubt {
                pixel: doubt.pixel + 0.1 * b.size[0].min(b.size[1]),
                height: doubt.height.hypot(HALF_HEIGHT_SIGMA),
                ..*doubt
            };
            let mut ground = eye.ground(drone, b.middle, HALF_HEIGHT, &doubt)?;
            ground.at.z = 0.0;
            Some(Person {
                ground,
                score: b.score,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::math::Vec3;

    fn boxed(eye: &Eye, drone: &Pose, at: Vec3, name: &str, score: f64) -> Boxed {
        // The box round their feet and the top of their head.
        let feet = eye.project(drone, at).expect("seen");
        let head = eye
            .project(drone, at + Vec3::new(0.0, 0.0, 2.0 * HALF_HEIGHT))
            .expect("seen");
        Boxed {
            name: name.into(),
            score,
            middle: Pixel::new((feet.u + head.u) / 2.0, (feet.v + head.v) / 2.0),
            size: [
                (feet.u - head.u).abs() + 20.0,
                (feet.v - head.v).abs() + 20.0,
            ],
        }
    }

    /// The design's step 1: within 1 m, hovering and tilted.
    #[test]
    fn a_person_in_the_open_is_placed_within_a_metre_tilted_or_not() {
        let eye = Eye::under_the_quad();
        for tilt in [0.0, 0.15, 0.3] {
            let drone = Pose::from_xyz_rpy([5.0, 5.0, 10.0], [tilt, -tilt, 1.0]);
            for (x, y) in [(5.0, 5.0), (8.0, 6.0), (3.0, 2.0)] {
                let at = Vec3::new(x, y, 0.0);
                let b = boxed(&eye, &drone, at, "person", 0.8);
                let seen = people(&eye, &drone, &[b], 0.5, &Doubt::default());
                assert_eq!(seen.len(), 1);
                let off = (seen[0].ground.at - at).length();
                assert!(off < 0.4, "{off} m at a tilt of {tilt}");
                assert!(off < 2.0 * seen[0].ground.sigma(), "sure and wrong");
            }
        }
    }

    #[test]
    fn a_car_and_a_faint_person_are_left_out() {
        let eye = Eye::under_the_quad();
        let drone = Pose::from_xyz_rpy([0.0, 0.0, 10.0], [0.0; 3]);
        let boxes = [
            boxed(&eye, &drone, Vec3::ZERO, "car", 0.9),
            boxed(&eye, &drone, Vec3::ZERO, "person", 0.2),
        ];
        assert_eq!(people(&eye, &drone, &boxes, 0.5, &Doubt::default()), []);
    }
}

//! The marker on the ground as the drone's camera would see it: for the tests, and the
//! picture in the docs. Ravensim's own cameras draw the real world of the simulator.

use sim_core::math::{Pose, Rot3, Vec3};

use crate::{
    eye::{Eye, Pixel},
    tag,
};

/// A grey picture.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Grey {
    /// px.
    pub width: usize,
    /// px.
    pub height: usize,
    /// Row by row, 0 black.
    pub data: Vec<u8>,
}

/// Small steady noise: the same seed, the same numbers.
#[derive(Debug, Clone)]
pub struct Noise(u64);

impl Noise {
    /// From a seed.
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }

    /// Between 0 and 1.
    pub fn even(&mut self) -> f64 {
        // xorshift64*.
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Normal: mean 0, deviation 1.
    pub fn normal(&mut self) -> f64 {
        let r = (-2.0 * (1.0 - self.even()).ln()).sqrt();
        r * (std::f64::consts::TAU * self.even()).cos()
    }
}

/// The marker lying on the ground.
#[derive(Debug, Clone, Copy)]
pub struct Pad {
    /// Which marker.
    pub id: usize,
    /// m: its black square's side.
    pub side: f64,
    /// m, map: its middle, on the ground.
    pub middle: Vec3,
    /// rad: which way its top points.
    pub yaw: f64,
}

/// The light on a picture.
#[derive(Debug, Clone, Copy)]
pub struct Light {
    /// Black paint's grey, white paint's, and the ground's.
    pub greys: [f64; 3],
    /// How much brighter the right edge is than the left, as a part of the grey.
    pub slope: f64,
    /// The camera's own noise, in greys.
    pub noise: f64,
}

impl Default for Light {
    fn default() -> Self {
        Self {
            greys: [30.0, 220.0, 120.0],
            slope: 0.0,
            noise: 4.0,
        }
    }
}

/// The picture the eye takes with the drone at `drone`: each pixel the mean of 3 x 3 looks
/// near a pad.
#[must_use]
pub fn picture(eye: &Eye, drone: &Pose, pads: &[Pad], light: &Light, noise: &mut Noise) -> Grey {
    let turned: Vec<Rot3> = pads.iter().map(|p| Rot3::from_yaw(-p.yaw)).collect();
    let [black, white, ground] = light.greys;
    let grey = |p: Pixel| -> f64 {
        let Some(at) = eye.meets(drone, p, 0.0) else {
            return ground;
        };
        for (pad, turn) in pads.iter().zip(&turned) {
            let d = turn.apply(at - pad.middle);
            // Cells from its top left: down against its top, right against its left.
            let cell = pad.side / 8.0;
            let (row, col) = (4.0 - d.x / cell, 4.0 - d.y / cell);
            if (-1.0..9.0).contains(&row) && (-1.0..9.0).contains(&col) {
                let dark = tag::dark(pad.id, row.floor() as i32, col.floor() as i32);
                return if dark { black } else { white };
            }
        }
        // Tarmac: patches of light and dark, 20 cm across.
        let (i, j) = ((at.x * 5.0).floor() as i64, (at.y * 5.0).floor() as i64);
        let mixed = (i * 7919 + j * 104_729).wrapping_mul(2_654_435_761) >> 16 & 0xff;
        ground + 12.0 * (mixed as f64 / 128.0 - 1.0)
    };
    // The camera's noise from a table: a normal number for every pixel is most of the work.
    let grain: Vec<f64> = (0..4099).map(|_| light.noise * noise.normal()).collect();
    let mut at_grain = (noise.even() * 4099.0) as usize;
    let mut data = Vec::with_capacity(eye.width * eye.height);
    for v in 0..eye.height {
        for u in 0..eye.width {
            // Bare ground needs only one look: the pads' edges are what must be soft.
            let middle = Pixel::new(u as f64 + 0.5, v as f64 + 0.5);
            let by_a_pad = eye
                .meets(drone, middle, 0.0)
                .is_some_and(|at| pads.iter().any(|p| (at - p.middle).length() < p.side + 0.2));
            let sum = if by_a_pad {
                (0..9)
                    .map(|i| {
                        let (dv, du) = (f64::from(i / 3), f64::from(i % 3));
                        grey(Pixel::new(
                            u as f64 + (du + 0.5) / 3.0,
                            v as f64 + (dv + 0.5) / 3.0,
                        ))
                    })
                    .sum()
            } else {
                9.0 * grey(middle)
            };
            let lit = 1.0 + light.slope * (u as f64 / eye.width as f64 - 0.5);
            at_grain = (at_grain + 1 + (sum as usize & 7)) % grain.len();
            let g = sum / 9.0 * lit + grain[at_grain];
            data.push(g.round().clamp(0.0, 255.0) as u8);
        }
    }
    Grey {
        width: eye.width,
        height: eye.height,
        data,
    }
}

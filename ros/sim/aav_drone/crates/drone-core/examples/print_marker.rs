//! What to print, and what the drone sees: PGM pictures into a folder.
//!
//! `cargo run -p drone-core --release --example print_marker -- <folder>`
//!
//! `pad_<id>.pgm`: the pad (the marker and its white rim), 100 px a cell. `seen_<n>.pgm`:
//! the pad on tarmac from the drone's camera, tilted.

use std::{io::Write, path::Path};

use drone_core::{
    draw::{picture, Light, Noise, Pad},
    eye::Eye,
    tag,
};
use sim_core::math::{Pose, Vec3};

fn save(file: &Path, width: usize, height: usize, data: &[u8]) -> std::io::Result<()> {
    let mut f = std::fs::File::create(file)?;
    write!(f, "P5\n{width} {height}\n255\n")?;
    f.write_all(data)
}

fn main() -> std::io::Result<()> {
    let folder = std::env::args().nth(1).unwrap_or_else(|| ".".into());
    let folder = Path::new(&folder);
    const CELL: usize = 100;
    for id in 0..tag::KNOWN {
        let side = 10 * CELL;
        let data: Vec<u8> = (0..side * side)
            .map(|p| {
                let (row, col) = (p / side / CELL, p % side / CELL);
                if tag::dark(id, row as i32 - 1, col as i32 - 1) {
                    0
                } else {
                    255
                }
            })
            .collect();
        save(&folder.join(format!("pad_{id}.pgm")), side, side, &data)?;
    }
    let eye = Eye::under_the_quad();
    for (n, (id, z, tilt)) in [
        (0, 10.0, 0.0),
        (0, 5.0, 0.25),
        (3, 3.0, -0.3),
        (6, 1.5, 0.1),
    ]
    .into_iter()
    .enumerate()
    {
        let drone = Pose::from_xyz_rpy([0.0, 0.0, z], [tilt, -tilt / 2.0, 0.4]);
        let under = eye.meets(&drone, drone_core::eye::Pixel::new(320.0, 240.0), 0.0);
        let pad = Pad {
            id,
            side: 0.8,
            middle: under.unwrap_or(Vec3::ZERO) * 0.8,
            yaw: 1.0,
        };
        let mut noise = Noise::new(n as u64 + 1);
        let g = picture(&eye, &drone, &[pad], &Light::default(), &mut noise);
        save(
            &folder.join(format!("seen_{n}.pgm")),
            g.width,
            g.height,
            &g.data,
        )?;
    }
    Ok(())
}

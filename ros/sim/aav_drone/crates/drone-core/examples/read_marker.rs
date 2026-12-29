//! Read a picture as the drone would: `read_marker picture.pgm x y z roll pitch yaw [side]`
//! (a grey PGM from the quad's camera, and where the drone was: m, rad). It says each
//! marker, where it is on the map and how it is turned.

use drone_core::{eye::Eye, tag::Picture};
use sim_core::math::Pose;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let numbers = args
        .iter()
        .skip(1)
        .map(|a| a.parse())
        .collect::<Result<Vec<f64>, _>>()?;
    let (Some(file), [x, y, z, roll, pitch, yaw, rest @ ..]) = (args.first(), &numbers[..]) else {
        return Err("read_marker picture.pgm x y z roll pitch yaw [side]".into());
    };
    let side = rest.first().copied().unwrap_or(0.8);
    let bytes = std::fs::read(file)?;
    let eye = Eye::under_the_quad();
    let header = format!("P5\n{} {}\n255\n", eye.width, eye.height);
    let data = bytes
        .strip_prefix(header.as_bytes())
        .ok_or("not a grey PGM of the quad's camera's size")?;
    let drone = Pose::from_xyz_rpy([*x, *y, *z], [*roll, *pitch, *yaw]);
    let picture = Picture::new(eye.width, eye.height, data).ok_or("cut short")?;
    let start = std::time::Instant::now();
    let markers = picture.markers();
    let took = start.elapsed();
    for m in &markers {
        let Some(s) = eye.flat_square(&drone.rotation, &m.corners, side) else {
            continue;
        };
        let at = drone.position + s.from_drone;
        println!(
            "marker {}: x {:.3} y {:.3} z {:.3} m, turned {:.3} rad, misread {}, misfit {:.3}",
            m.id, at.x, at.y, at.z, s.yaw, m.misread, s.misfit
        );
    }
    println!(
        "{} markers in {:.1} ms",
        markers.len(),
        took.as_secs_f64() * 1e3
    );
    Ok(())
}

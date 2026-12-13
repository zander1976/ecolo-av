//! `sensor_noise:=measured`'s GPS in the loop (physics and sensor parts, step 2, G2, G8;
//! `docs/designs/2026-12-06_physics-and-sensor-parts.md`): the sky rays find the buildings
//! the world already has, the fix wanders, jumps and drops, and its sigma says so.

use sim_core::car::{Command, TwistFollower};
use sim_core::lidar::LidarSpec;
use sim_core::math::{Pose, Vec3};
use sim_core::noise::Noise;
use sim_core::scene::Mesh;
use sim_core::sensors::gps::{
    FixStatus, GpsComponent, GpsFix, GpsModel, GpsNoise, Hysteresis, Multipath, Sky, SkyView,
};
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{
    Body, Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator, Velocity,
};
use sim_core::world::World;

/// config/sensors/zed_f9r.yaml's GUESS numbers.
fn zed_f9r() -> GpsModel {
    GpsModel {
        white: 0.3,
        vertical_white: 0.6,
        drift_sigma: 1.0,
        drift_tau: 300.0,
        sky: Sky {
            azimuths: 8,
            elevations: vec![25_f64.to_radians(), 50_f64.to_radians()],
            length: 200.0,
        },
        multipath: Multipath {
            band: Hysteresis {
                enter: 0.5,
                leave: 0.375,
            },
            rate: 0.1,
            size: (2.0, 8.0),
            hold: (2.0, 20.0),
            settle: 1.0,
        },
        dropout: Hysteresis {
            enter: 0.75,
            leave: 0.625,
        },
        cov_gain: 4.0,
    }
}

/// config/sensors/neo_m9n.yaml: the car's receiver since 3 Dec, from the 4 Dec drive.
fn neo_m9n() -> GpsModel {
    GpsModel {
        white: 0.05,
        drift_sigma: 0.49,
        multipath: Multipath {
            size: (1.0, 4.0),
            ..zed_f9r().multipath
        },
        dropout: Hysteresis {
            enter: 2.0,
            leave: 2.0,
        },
        cov_gain: 1.0,
        ..zed_f9r()
    }
}

/// The 2D radius holding 95 % of `secs` s of 10 Hz fixes, parked under `sky`, about their
/// mean: what the 4 Dec drive measured parked (0.20 m).
fn parked_radius_95(model: &GpsModel, seed: u64, secs: f64) -> f64 {
    let mut gps = GpsNoise::new(model.clone(), Noise::portable(seed));
    let points: Vec<(f64, f64)> = (0..(secs * 10.0).round() as usize)
        .map(|_| {
            let e = gps.read(SkyView::OPEN, 0.1);
            (e.offset.x, e.offset.y)
        })
        .collect();
    let n = points.len() as f64;
    let mean = points
        .iter()
        .fold((0.0, 0.0), |m, p| (m.0 + p.0 / n, m.1 + p.1 / n));
    let mut radii: Vec<f64> = points
        .iter()
        .map(|p| (p.0 - mean.0).hypot(p.1 - mean.1))
        .collect();
    radii.sort_by(f64::total_cmp);
    radii[(0.95 * n) as usize - 1]
}

fn settings(profile: NoiseProfile, lidar: bool) -> Settings {
    let at = |xyz| Pose::from_xyz_rpy(xyz, [0.0; 3]);
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: at([0.49, 0.0, 1.44]),
            gps: at([0.0, 0.0, 1.4]),
            lidar: at([0.49, 0.0, 1.52]),
            radar: at([1.8, 0.0, 0.45]),
        },
        rates: Rates::default(),
        noise: SensorNoise::default(),
        profile,
        components: Components {
            gps: GpsComponent {
                model: zed_f9r(),
                ..GpsComponent::default()
            },
            ..Components::default()
        },
        lidar: lidar.then_some(LidarSpec::ROOF),
        radar: None,
        seed: 1,
        threads: 2,
        world_file: None,
        body: Some(Body {
            length: 2.0,
            width: 1.0,
            rear_overhang: 0.2,
            height: 1.5,
        }),
        ground_step: Some(0.1),
    }
}

/// A street between two tall buildings, 20 m apart, running east from x = 20 to 120.
fn street(sim: &mut Simulator) {
    for (name, y) in [("north_block", 11.0), ("south_block", -11.0)] {
        sim.place_model(
            name,
            Mesh::cuboid(Vec3::new(100.0, 2.0, 60.0)),
            &Pose::from_xyz_rpy([70.0, y, 30.0], [0.0; 3]),
            Velocity::default(),
        );
    }
}

/// Every GPS output of `secs` s driving east at `speed`.
fn drive(settings: Settings, buildings: bool, speed: f64, secs: f64) -> Vec<Output> {
    let mut sim = Simulator::new(
        settings,
        World::flat(500.0),
        Box::new(TwistFollower::new(1.561, 0.5)),
        (0.0, 0.0, 0.0),
    );
    if buildings {
        street(&mut sim);
    }
    let command = Command::Twist {
        speed,
        yaw_rate: 0.0,
    };
    let mut out = Vec::new();
    let mut keep = |o: Vec<Output>| {
        out.extend(
            o.into_iter()
                .filter(|o| matches!(o, Output::NavSat(_) | Output::GpsFix(_))),
        );
    };
    keep(sim.start());
    for _ in 0..(secs * 1000.0).round() as usize {
        keep(sim.step(&command));
    }
    out
}

fn fixes(outputs: &[Output]) -> Vec<GpsFix> {
    outputs
        .iter()
        .filter_map(|o| match o {
            Output::GpsFix(f) => Some(*f),
            _ => None,
        })
        .collect()
}

#[test]
fn plain_still_speaks_todays_navsat() {
    let out = drive(settings(NoiseProfile::Plain, false), true, 2.0, 2.0);
    assert_eq!(out.len(), 11, "5 Hz for 2 s, and one at the start");
    assert!(out.iter().all(|o| matches!(o, Output::NavSat(_))));
}

#[test]
fn open_sky_is_a_fix_with_its_sigma() {
    let f = fixes(&drive(
        settings(NoiseProfile::Measured, false),
        false,
        2.0,
        10.0,
    ));
    assert_eq!(f.len(), 51);
    assert!(f
        .iter()
        .all(|f| f.status == FixStatus::Fix && f.blocked == 0.0));
    assert!(f
        .iter()
        .all(|f| (f.horizontal_sigma - 0.3_f64.hypot(1.0)).abs() < 1e-12));
}

#[test]
fn between_tall_buildings_the_sky_closes_and_the_fix_drops() {
    // 30 s at 2 m/s: open sky to x = 20 m, then the street.
    let f = fixes(&drive(
        settings(NoiseProfile::Measured, false),
        true,
        2.0,
        40.0,
    ));
    let open = &f[..10];
    let inside = &f[100..150];
    assert!(open.iter().all(|f| f.blocked < 0.5), "approaching");
    // 60 m walls 10 m away: every ray but the two along the street, both elevations.
    assert!(
        inside.iter().all(|f| f.blocked >= 0.75),
        "{:?}",
        inside.iter().map(|f| f.blocked).collect::<Vec<_>>()
    );
    assert!(inside.iter().all(|f| f.status == FixStatus::NoFix));
    assert!(inside
        .iter()
        .all(|f| f.horizontal_sigma > open[0].horizontal_sigma));
}

#[test]
fn the_same_seed_gives_the_same_fixes_and_a_lidar_changes_nothing() {
    let a = drive(settings(NoiseProfile::Measured, false), true, 3.0, 20.0);
    let b = drive(settings(NoiseProfile::Measured, false), true, 3.0, 20.0);
    let with_lidar = drive(settings(NoiseProfile::Measured, true), true, 3.0, 20.0);
    assert_eq!(a, b);
    assert_eq!(a, with_lidar);
}

#[test]
fn a_mount_error_moves_the_antenna() {
    let mut moved = settings(NoiseProfile::Measured, false);
    moved.components.gps = GpsComponent {
        model: GpsModel::default(),
        mount_error: Vec3::new(0.0, 1.0, 0.0),
        ..GpsComponent::default()
    };
    let mut still = moved.clone();
    still.components.gps.mount_error = Vec3::default();
    let (a, b) = (
        fixes(&drive(moved, false, 0.0, 0.2))[0],
        fixes(&drive(still, false, 0.0, 0.2))[0],
    );
    // 1 m north is about 9e-6 degrees of latitude.
    let north = (a.position.latitude - b.position.latitude) * 111_000.0;
    assert!((north - 1.0).abs() < 0.01, "{north}");
}

#[test]
fn the_neo_m9n_parked_in_open_sky_scatters_as_the_car_did() {
    // G1 (a): 15 s parked, the 2D 95 % radius 0.15-0.25 m (the car's: 0.20). One seed
    // can land outside; the median of 21 says what the model does.
    let mut radii: Vec<f64> = (0..21)
        .map(|seed| parked_radius_95(&neo_m9n(), seed, 15.0))
        .collect();
    radii.sort_by(f64::total_cmp);
    let median = radii[10];
    assert!(
        (0.15..=0.25).contains(&median),
        "median 95 % radius {median:.3} m"
    );
}

#[test]
fn the_neo_m9n_keeps_its_fix_boxed_in() {
    // 4 Dec: a 3D fix in all 13,449 epochs, under a building too. f never reaches 2.
    let mut gps = GpsNoise::new(neo_m9n(), Noise::portable(3));
    let boxed_in = SkyView {
        blocked: 1.0,
        toward: (0.0, 0.0),
    };
    for _ in 0..600 {
        let e = gps.read(boxed_in, 0.1);
        assert_eq!(e.status, FixStatus::Fix);
    }
}

//! `sensor_noise:=measured`'s IMU in the loop (physics and sensor parts, step 1, G1, G4,
//! G8; `docs/designs/2026-12-06_physics-and-sensor-parts.md`).

use sim_core::car::{Command, TwistFollower};
use sim_core::lidar::LidarSpec;
use sim_core::math::{Pose, Vec3};
use sim_core::sensors::imu::{AxisNoise, ImuComponent, ImuModel};
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{
    Body, Geometry, ImuReading, Mounts, Output, Rates, SensorNoise, Settings, Simulator,
};
use sim_core::world::{World, GRAVITY};

/// The GUESS numbers config/sensors/imu_yahboom.yaml held until T6.5 (17 Dec), with no
/// start bias: a fixed input for these tests, not read from the file.
fn guess() -> ImuModel {
    ImuModel {
        gyro: AxisNoise {
            white: 0.0003,
            bias_walk: 0.00002,
            ..AxisNoise::default()
        },
        accel: AxisNoise {
            white: 0.003,
            bias_walk: 0.0003,
            ..AxisNoise::default()
        },
        mount_error: Pose::IDENTITY,
    }
}

fn settings(model: ImuModel, lidar: bool, threads: usize) -> Settings {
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
        profile: NoiseProfile::Measured,
        components: Components {
            imu: ImuComponent {
                model,
                rate: 200.0,
                seed: 11,
            },
            ..Components::default()
        },
        lidar: lidar.then_some(LidarSpec::ROOF),
        radar: None,
        seed: 1,
        threads,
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

/// The IMU readings of `secs` s under `command`.
fn readings(settings: Settings, command: Command, secs: f64) -> Vec<ImuReading> {
    let mut sim = Simulator::new(
        settings,
        World::flat(200.0),
        Box::new(TwistFollower::new(1.561, 0.5)),
        (0.0, 0.0, 0.0),
    );
    let mut out = Vec::new();
    let mut keep = |o: Vec<Output>| {
        out.extend(o.into_iter().filter_map(|o| match o {
            Output::Imu(r) => Some(r),
            _ => None,
        }));
    };
    keep(sim.start());
    for _ in 0..(secs * 1000.0).round() as usize {
        keep(sim.step(&command));
    }
    out
}

const STILL: Command = Command::Twist {
    speed: 0.0,
    yaw_rate: 0.0,
};

const AWAY: Command = Command::Twist {
    speed: 2.0,
    yaw_rate: 0.2,
};

#[test]
fn at_rest_it_reads_g_up_within_its_noise() {
    let model = guess();
    let r = readings(settings(model, false, 1), STILL, 10.0);
    // 200 Hz: the component's rate, not plain's 50.
    assert_eq!(r.len(), 2001);
    let up: Vec<f64> = r.iter().map(|r| r.linear_acceleration.z).collect();
    let n = up.len() as f64;
    let mean = up.iter().sum::<f64>() / n;
    // Three standard errors: the white noise's over n readings, and the walk's over 10 s
    // (its mean's spread is K sqrt(T / 3)).
    let white = model.accel.white * 200f64.sqrt();
    let se = ((white * white) / n + model.accel.bias_walk.powi(2) * 10.0 / 3.0).sqrt();
    assert!(
        (mean - GRAVITY).abs() < 3.0 * se,
        "mean {mean}, 3 standard errors {}",
        3.0 * se
    );
}

#[test]
fn at_rest_plain_reads_g_up() {
    // RavenBody CUJ 3: plain's code path with its white noise off, 10 s standing still.
    let mut quiet = settings(ImuModel::default(), false, 1);
    quiet.profile = NoiseProfile::Plain;
    quiet.noise = SensorNoise {
        gyro: 0.0,
        accel: 0.0,
        ..SensorNoise::default()
    };
    let r = readings(quiet, STILL, 10.0);
    // 50 Hz: plain's rate.
    assert_eq!(r.len(), 501);
    assert_eq!(GRAVITY, 9.81, "Ben's number (DQ4)");
    for reading in &r {
        let a = reading.linear_acceleration;
        assert!(
            (a.z - GRAVITY).abs() < 1e-6 && a.x.abs() < 1e-6 && a.y.abs() < 1e-6,
            "{a:?}"
        );
    }
}

#[test]
fn the_same_seed_gives_the_same_stream_on_1_and_8_threads() {
    let one = readings(settings(guess(), true, 1), AWAY, 2.0);
    let eight = readings(settings(guess(), true, 8), AWAY, 2.0);
    assert_eq!(one, eight);
}

#[test]
fn adding_a_lidar_leaves_the_imus_stream_as_it_was() {
    let without = readings(settings(guess(), false, 2), AWAY, 2.0);
    let with = readings(settings(guess(), true, 2), AWAY, 2.0);
    assert_eq!(without, with);
}

#[test]
fn another_component_seed_gives_another_stream() {
    let mut other = settings(guess(), false, 1);
    other.components.imu.seed = 12;
    assert_ne!(
        readings(settings(guess(), false, 1), STILL, 0.1),
        readings(other, STILL, 0.1)
    );
}

#[test]
fn a_mount_error_tilts_what_the_imu_feels() {
    // Rolled 0.1 rad on its mount, unknown to the stack: gravity reads partly sideways.
    let model = ImuModel {
        mount_error: Pose::from_xyz_rpy([0.0; 3], [0.1, 0.0, 0.0]),
        ..ImuModel::default()
    };
    let r = readings(settings(model, false, 1), STILL, 0.1);
    let a = r.last().map(|r| r.linear_acceleration).unwrap_or_default();
    let want = Vec3::new(0.0, GRAVITY * 0.1f64.sin(), GRAVITY * 0.1f64.cos());
    assert!(
        (a.y - want.y).abs() < 1e-9 && (a.z - want.z).abs() < 1e-9,
        "{a:?}"
    );
}

#[test]
fn braking_reads_as_braking_not_as_spikes() {
    // sim_adapter brakes at 2 m/s² in 50 Hz steps, and the car catches each in 4 ms. Before
    // 31 Dec a 200 Hz reading was 0, 0, 0, then -8 (TODO A72: the watchdog lost one and said
    // the wheels and the IMU disagree). A real IMU reads -2 all along.
    let mut sim = Simulator::new(
        settings(ImuModel::default(), false, 1),
        World::flat(200.0),
        Box::new(TwistFollower::new(1.561, 0.5)),
        (0.0, 0.0, 0.0),
    );
    let (mut braking, mut felt) = (0, 0.0);
    for ms in 0..3000_u32 {
        let t = f64::from(ms - ms % 20) * 1e-3;
        let speed = if t < 1.5 {
            2.0
        } else {
            (2.0 - 2.0 * (t - 1.5)).max(0.0)
        };
        let command = Command::Twist {
            speed,
            yaw_rate: 0.0,
        };
        for o in sim.step(&command) {
            let Output::Imu(r) = o else { continue };
            let a = r.linear_acceleration.x;
            if ms > 1000 {
                felt += a / 200.0;
            }
            if (1600..2400).contains(&ms) {
                braking += 1;
                assert!((a + 2.0).abs() < 0.3, "{a} m/s² at {ms} ms");
            }
        }
    }
    assert_eq!(braking, 160);
    // Nothing of the braking is lost: 2 m/s in all.
    assert!((felt + 2.0).abs() < 0.02, "{felt} m/s");
}

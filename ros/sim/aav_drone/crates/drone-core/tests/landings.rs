//! Whole landings: Ravensim's drone (its sample's URDF, turned by its rotors), our eye,
//! our reader on drawn pictures with noise, and the landing. The design's step 1b: twenty
//! landings from 10 m, each within 0.2 m of the middle.

use std::path::Path;

use drone_core::{
    draw::{picture, Light, Noise, Pad},
    eye::Eye,
    landing::{Landing, Own, Seen, Settings, Stage},
    tag::Picture,
};
use sim_core::{
    drone::{Airframe, Drone, Fly, Wind},
    math::{Pose, Rot3, Vec3},
    urdf::{Robot, Urdf},
};

const DT: f64 = 0.001;
/// ms: a picture, how late it is read, and the landing's own beat.
const PICTURE: u32 = 100;
const LATE: u32 = 40;
const BEAT: u32 = 20;
/// ms: how long it is watched once it is down (`pixi run drone --land`: 1 to 1.5 s).
const STAYS: u32 = 1500;

struct Try {
    seed: u64,
    wind: Option<Wind>,
    /// Nobody sees the marker between these (s).
    hidden: Option<(f64, f64)>,
    /// rad: how wrong the drone is about its own roll and pitch.
    tilt_error: f64,
    seconds: f64,
    /// As `pixi run drone --land` flies it: from the ground at the start, 10 m from the
    /// marker, told 1.4 m wrong; it may see the marker on the way there, low.
    live: bool,
}

impl Default for Try {
    fn default() -> Self {
        Self {
            seed: 1,
            wind: None,
            hidden: None,
            tilt_error: 0.004,
            seconds: 90.0,
            live: false,
        }
    }
}

struct Ended {
    stage: Stage,
    /// m: from the marker's middle, on the ground.
    off: f64,
    /// m/s: down, at the ground.
    hit: f64,
    /// rad: from the marker's way.
    turned: f64,
    /// m: the highest it went, once it had seen the marker.
    top_after: f64,
    /// s.
    took: f64,
}

fn frame() -> Airframe {
    let file =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../aav_sim_models/robots/quad/quad.urdf");
    let text = std::fs::read_to_string(file).expect("the sample drone");
    Airframe::of(&Robot::from_urdf(&Urdf::parse(&text).expect("a URDF")).expect("a robot"))
}

fn land(t: &Try) -> Ended {
    let mut noise = Noise::new(t.seed);
    let eye = Eye::under_the_quad();
    let mut drone = Drone::new(frame());
    if let Some(w) = &t.wind {
        drone = drone.in_wind(w.clone());
    }
    let pad = Pad {
        id: 0,
        side: 0.8,
        middle: if t.live {
            Vec3::new(10.0, 2.0, 0.0)
        } else {
            Vec3::new(4.0 + noise.normal(), -3.0 + noise.normal(), 0.0)
        },
        yaw: if t.live {
            0.7
        } else {
            noise.even() * 6.0 - 3.0
        },
    };
    // It is told about where: 1 m or so wrong.
    let near = if t.live {
        Vec3::new(11.0, 1.0, 0.0)
    } else {
        pad.middle + Vec3::new(noise.normal(), noise.normal(), 0.0)
    };
    let settings = if t.live {
        Settings::default()
    } else {
        Settings {
            seek_height: 10.0,
            ceiling: 12.0,
            ..Settings::default()
        }
    };
    let mut landing = Landing::new(settings, Some(near));
    // Its own sense of place wanders: a few cm a second.
    let mut drift = Vec3::ZERO;
    let mut want = Fly::default();
    let mut taken: Option<(u32, Pose, Vec3, Vec<u8>)> = None;
    let (mut top_after, mut fastest) = (0.0f64, 0.0);
    // Up to 10 m first, where it is: every landing starts from there.
    while !t.live && drone.drone_state().position.z < 10.0 {
        drone.fly(
            Fly {
                velocity: Vec3::new(0.0, 0.0, 1.5),
                yaw_rate: 0.0,
            },
            DT,
        );
    }
    let mut ms = 0;
    let mut stage = landing.stage();
    // A little longer than the landing: down is only down if it stays there.
    let mut after = 0;
    while f64::from(ms) * DT < t.seconds && after < STAYS {
        if landing.stage().is_over() {
            after += 1;
        }
        let s = *drone.drone_state();
        let own = Own {
            position: s.position + drift,
            velocity: s.velocity,
            yaw: s.yaw,
            landed: s.landed,
        };
        let now = f64::from(ms) * DT;
        if ms % PICTURE == 0 && s.position.z > 0.3 {
            let dark = t.hidden.is_some_and(|(a, b)| now > a && now < b);
            let pads: &[Pad] = if dark { &[] } else { &[pad] };
            let g = picture(&eye, &drone.pose(), pads, &Light::default(), &mut noise);
            taken = Some((ms, drone.pose(), own.position, g.data));
        }
        if let Some((at, pose, place, data)) = taken.take_if(|(at, ..)| ms == *at + LATE) {
            let _ = at;
            let picture = Picture::new(eye.width, eye.height, &data).expect("its size");
            let believed = pose.rotation.then(&Rot3::from_rpy(
                t.tilt_error * noise.normal(),
                t.tilt_error * noise.normal(),
                0.0,
            ));
            for m in picture.markers().iter().filter(|m| m.id == pad.id) {
                let Some(sq) = eye.flat_square(&believed, &m.corners, pad.side) else {
                    continue;
                };
                landing.see(&Seen {
                    from_drone: sq.from_drone,
                    yaw: sq.yaw,
                    taken_at: place,
                });
            }
        }
        if ms % BEAT == 0 {
            drift = drift + Vec3::new(noise.normal(), noise.normal(), 0.0) * 0.003;
            want = landing.fly(&own, f64::from(BEAT) * DT);
            if landing.stage() != stage {
                stage = landing.stage();
                println!(
                    "  seed {} {now:5.1} s {stage:?} at {:.1} m, {:.2} m aside, tilt {:.2} {:.2}",
                    t.seed,
                    s.position.z,
                    (s.position.x - pad.middle.x).hypot(s.position.y - pad.middle.y),
                    s.roll,
                    s.pitch
                );
            }
        }
        if !matches!(landing.stage(), Stage::Seek) {
            top_after = top_after.max(s.position.z);
        }
        let falling = -s.velocity.z;
        drone.fly(want, DT);
        if drone.drone_state().landed && !s.landed {
            fastest = falling;
        }
        ms += 1;
    }
    let s = drone.drone_state();
    let d = s.position - pad.middle;
    Ended {
        stage: landing.stage(),
        off: d.x.hypot(d.y),
        hit: fastest,
        turned: sim_core::math::wrap(s.yaw - pad.yaw).abs(),
        top_after,
        took: f64::from(ms) * DT,
    }
}

/// Every try, four at a time.
fn all_within(tries: Vec<Try>, most: f64) {
    let ended: Vec<(u64, Ended)> = std::thread::scope(|scope| {
        let flying: Vec<_> = tries
            .chunks(tries.len().div_ceil(4))
            .map(|some| scope.spawn(|| some.iter().map(|t| (t.seed, land(t))).collect::<Vec<_>>()))
            .collect();
        flying
            .into_iter()
            .flat_map(|f| f.join().expect("a landing"))
            .collect()
    });
    for (seed, e) in &ended {
        println!(
            "seed {seed:2}: {:?} {:.3} m off, {:.2} m/s down, turned {:.2}, {:.0} s",
            e.stage, e.off, e.hit, e.turned, e.took
        );
    }
    for (seed, e) in &ended {
        assert_eq!(e.stage, Stage::Landed, "seed {seed}");
        assert!(e.off < most, "seed {seed}: {:.3} m off", e.off);
        assert!(e.hit < 0.7, "seed {seed}: it hit at {:.2} m/s", e.hit);
    }
    let worst = ended.iter().map(|(_, e)| e.off).fold(0.0, f64::max);
    println!("the worst: {worst:.3} m");
}

#[test]
fn twenty_landings_in_still_air_from_10_m() {
    all_within(
        (1..=20)
            .map(|seed| Try {
                seed,
                ..Try::default()
            })
            .collect(),
        0.2,
    );
}

#[test]
fn ten_landings_in_a_4_m_s_wind_with_gusts() {
    all_within(
        (1..=10)
            .map(|seed| {
                let way = seed as f64;
                let steady = Vec3::new(4.0 * way.cos(), 4.0 * way.sin(), 0.0);
                Try {
                    seed,
                    wind: Some(Wind::new(steady, 1.0, seed)),
                    ..Try::default()
                }
            })
            .collect(),
        0.4,
    );
}

/// The flight that failed live (29 Dec: 0.51 m off, the marker lost again and again low
/// down): the same start, wind, camera and marker.
#[test]
fn ten_landings_as_flown_live_in_the_wind() {
    all_within(
        (1..=10)
            .map(|seed| Try {
                seed,
                wind: Some(Wind::new(Vec3::new(4.0, 0.0, 0.0), 1.0, seed)),
                live: true,
                ..Try::default()
            })
            .collect(),
        0.4,
    );
}

#[test]
fn it_stands_as_the_marker_does() {
    let e = land(&Try {
        seed: 5,
        ..Try::default()
    });
    assert!(e.turned < 0.1, "{}", e.turned);
}

/// The marker goes while it comes down: up again, then it lands all the same.
#[test]
fn the_marker_lost_on_the_way_down_it_climbs_and_lands_when_it_is_back() {
    let clear = land(&Try::default());
    let e = land(&Try {
        // Two seconds before the straight way down (4.5 s, then the watch).
        hidden: Some((clear.took - 8.0, clear.took + 3.0)),
        ..Try::default()
    });
    assert_eq!(e.stage, Stage::Landed);
    assert!(e.off < 0.2, "{}", e.off);
    assert!(e.took > clear.took + 6.0, "{} {}", e.took, clear.took);
}

/// Never back: it never comes down. It hovers, high, and says so.
#[test]
fn the_marker_gone_for_good_it_stays_up() {
    let e = land(&Try {
        hidden: Some((6.0, 1000.0)),
        seconds: 150.0,
        ..Try::default()
    });
    assert_eq!(e.stage, Stage::GaveUp);
    assert!(e.top_after > 10.0);
}

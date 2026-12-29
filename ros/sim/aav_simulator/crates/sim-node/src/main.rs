//! simulator: Ravensim, our own simulator. It took the place of `gz sim` and its
//! `ros_gz_bridge`s (Gazebo went on 16 Nov).
//!
//! It publishes what Gazebo's bridges publish, with the same names, types, frames, rates
//! and QoS, so `sim_adapter`, `sim_imu`, `sim_gps`, `sim_radar` and the whole
//! stack above them run unchanged (docs/own-simulator.md):
//!
//! Subscribes  vehicle/sim/cmd_vel          geometry_msgs/Twist: the speed and turn rate
//!                                     sim_adapter's actuator model gives (Gazebo's
//!                                     AckermannSteering system's input), kept until the next
//!             /control/sim/cmd_vel    geometry_msgs/TwistStamped, only with physics
//!                                     diff_drive or drone (from its urdf, RavenBody level B),
//!                                     instead: stopped 0.2 s after the last one (a drone
//!                                     hovers; its mission, if any, flies first)
//! Publishes   /clock                  rosgraph_msgs/Clock, clock_hz (1000, as Gazebo), the simulated time
//!             vehicle/sim/odom             nav_msgs/Odometry, 50 Hz, odom -> base_link: the
//!                                     wheels' odometry from where the car started
//!             vehicle/sim/truth       nav_msgs/Odometry, 50 Hz, map -> base_link: where the
//!                                     car really is (for checks only)
//!             vehicle/sim/sprung      nav_msgs/Odometry, 50 Hz, map -> base_link as the
//!                                     sprung body carries it (moved by its pitch, roll
//!                                     and heave), only with body_springs: the cameras' pose
//!             vehicle/sim/imu              sensor_msgs/Imu, 50 Hz, imu_link: orientation, turn
//!                                     rates and specific force (gravity +9.81 up), each
//!                                     averaged since the last reading as a real IMU's
//!                                     (sim-core sim.rs), with Gazebo's old noise; with
//!                                     sensor_noise measured, at imu_rate (200) with the
//!                                     component's noise model (sim-core sensors/imu.rs)
//!             vehicle/sim/navsat           sensor_msgs/NavSatFix, 5 Hz, gps_link: the antenna on
//!                                     the world's datum, with its noise; status FIX and no
//!                                     covariance (type UNKNOWN). With sensor_noise measured,
//!                                     at gps_rate with the component's model (sim-core
//!                                     sensors/gps.rs: drift, the sky rays into the world's
//!                                     buildings, multipath, dropout): status FIX or NO_FIX
//!                                     and its diagonal covariance (DIAGONAL_KNOWN), which
//!                                     sim_gps then passes on
//!             joint_states            sensor_msgs/JointState, 100 Hz: the four wheels' spin
//!                                     and the two steering joints (robot_state_publisher's TF)
//!             sensors/lidar/points    sensor_msgs/PointCloud2, 10 Hz, lidar_link, reliable:
//!                                     1800 x 16 rays, organised, packed as Gazebo's (lidar)
//!             vehicle/sim/radar/points     sensor_msgs/PointCloud2, 10 Hz, radar_link, best
//!                                     effort: the radar stand-in's 61 x 3 rays (radar).
//!                                     Both clouds add `speed` (float32, at 20): what each
//!                                     ray hit moves along it, for the radar's Doppler
//!             tf                      tf2_msgs/TFMessage, only with publish_tf (a robot,
//!                                     physics diff_drive): odom -> the URDF's root link,
//!                                     50 Hz, from the wheels' odometry; joint_states then
//!                                     carries the robot's own wheel joints, so
//!                                     robot_state_publisher draws its tree (vehicle.launch.py
//!                                     runs both in the robot's namespace, tf remapped there)
//!             vehicle/sim/contacts    aav_interfaces/Contact, reliable, depth 10: each
//!                                     contact as it starts (sim-core contact.rs): a wall or
//!                                     a fixed model (WALL: the vehicle stopped at it), a
//!                                     person (PERSON: a hit; the person stops and stays,
//!                                     a move for them refused), a light model such as the
//!                                     cone (PUSHED: it slid away, its new place on
//!                                     entity_poses). Only the tools read it
//! Subscribes  vehicle/sim/cameras/free_until  rosgraph_msgs/Clock: with camera_lockstep, the
//!                                     cameras' next picture's sim time; at a truth stamped
//!                                     that late the clock holds until they say a later one
//!                                     (sim-core lockstep.rs: software rendering, no GPU)
//!             vehicle/sim/entities    visualization_msgs/MarkerArray, latched: every model
//!                                     placed while running (obstacle, spawn_entity), each a
//!                                     MESH_RESOURCE marker: ns its name, mesh_resource its
//!                                     SDF file (file://), its pose in the map. For the
//!                                     cameras (sim_cameras), which draw them. Sent again
//!                                     only when a model comes or goes
//!             vehicle/sim/entity_poses  geometry_msgs/PoseArray, latched, map: where each
//!                                     placed model is, in the entities list's order; sent
//!                                     with the list and on every set_entity_state (the
//!                                     world sim moves the other virtual cars at 10 Hz)
//!             vehicle/sim/jacks       std_msgs/Bool, latched: true while the car is on
//!                                     stands (the wheels spin free, the body stays put),
//!                                     sent at the start and on each change. sim_adapter
//!                                     takes the car's weight off the wheels by it
//! Serves      vehicle/sim/set_jacks   std_srvs/SetBool: true puts the car on stands, false
//!                                     back on the ground. Refused, in words, unless the
//!                                     car (or its wheels) stands still and no speed is
//!                                     commanded (sim-core jacks.rs), so it can't leap off
//!             vehicle/sim/spawn_entity  simulation_interfaces/SpawnEntity: put a model (an SDF
//!                                     file, or model://name) in the world, at initial_pose
//!                                     (map frame; x, y and yaw), as Gazebo's create service
//!             vehicle/sim/delete_entity  simulation_interfaces/DeleteEntity: take it away
//!             vehicle/sim/set_entity_state  simulation_interfaces/SetEntityState: entity
//!                                     `aav`, the car, put at state.pose (map frame; x, y,
//!                                     yaw), standing still, as Gazebo's set_pose (a twist
//!                                     is refused). A placed model: put at state.pose,
//!                                     then moving at state.twist (map frame: linear x,
//!                                     y, angular z), as a person walking (TODO 170). A
//!                                     zero twist holds it where it was put (another
//!                                     virtual car's body, placed by the world sim). A
//!                                     person the vehicle touched is refused: they stay
//!
//! Parameters  world (an SDF file), models (folders for model://, ':'-separated),
//!             physics (car_model, our car; diff_drive: a robot from urdf, a URDF file,
//!             whose size, wheels and sensors replace the car's: RavenBody step 7; drone:
//!             a multirotor from urdf, flying mission first if given, as
//!             'takeoff 3; hold 2; goto 10 5; land': step 8; inertia (true: turned by its
//!             four rotors against its URDF's inertia; false: its tilt lags), wind (m/s,
//!             map x, y, up) and gusts (m/s, one deviation), both 0), publish_tf (false; true, a
//!             robot only: its own TF on tf and its wheels on joint_states, 0.8),
//!             body_springs (empty, the default: a flat body; a vehicle.yaml: its
//!             body_springs: section, the lidar, radar, IMU and GPS ride the sprung body,
//!             car_model only; aav_description car-model springs.rs),
//!             start_x, start_y, start_yaw, wheelbase, track, wheel_radius, max_steering,
//!             imu_xyz, imu_rpy, gps_xyz, lidar_xyz, lidar_rpy, radar_xyz, radar_rpy
//!             (vehicle.yaml's), lidar, radar (true: that sensor runs), obstacle (the bench's
//!             box at obstacle_x, obstacle_y, from obstacle_model), body_length,
//!             body_width, rear_overhang, body_height (the car stops at what its outline
//!             meets, as Gazebo's; body_length 0: it drives through), ground_step (m: the
//!             highest step a wheel rolls up, 0.1; the car rides the world's ground, tilts on
//!             slopes, stops at a higher kerb; 0: flat ground), seed, wheel_noise (m/s on
//!             each wheel reading, 0: off), wheel_slip (a fraction, 0: off), on_stands
//!             (false; true: the car starts on stands), speed_wheels (rear: the wheels the
//!             odometry reads; front, as today's car, reads 0 on stands), sensor_noise
//!             (plain: today's white noise, the default; measured: the sensor components'
//!             models, physics and sensor parts step 1), and under measured the IMU
//!             component's: imu_model.gyro_white, .gyro_bias_walk, .gyro_bias_start,
//!             .gyro_bias_gm_sigma, .gyro_bias_gm_tau and the same five accel_* (densities,
//!             0: none), imu_mount_error_xyz, imu_mount_error_rpy (m, rad: where the IMU
//!             really sits against imu_xyz, imu_rpy), imu_rate (Hz, 200), imu_seed (11),
//!             and the GPS component's (step 2): gps_model.white, .vertical_white,
//!             .drift_sigma, .drift_tau, .sky_azimuths, .sky_length, .sky_elevations
//!             (rad, a list), .multipath_enter, .multipath_leave, .multipath_rate,
//!             .multipath_size_min, _max, .multipath_hold_min, _max, .multipath_settle,
//!             .dropout_enter, .dropout_leave, .cov_gain (sim-core node.rs GPS_MODEL_KEYS;
//!             unset: a perfect GPS), gps_mount_error_xyz (m), gps_rate (Hz, 5), gps_seed
//!             (12; aav_description car_file.py sensor_params writes them all); RavenBody
//!             step 4's, each only with <which>_component true: lidar_model.range_white,
//!             .dropout_base, .dropout_range_k, .dropout_glancing, .dropout_glancing_angle
//!             (rad), lidar_rate (10), lidar_seed (13), lidar_mount_error_xyz, _rpy; the
//!             same for radar_* (seed 15); wheels_model.counts_per_rev, .window,
//!             .speed_white, .slip, .slip_per_accel, wheels_seed (14), gps_noise
//!             (true; false: no GPS noise at all, plain or measured: gps_part:=world), step (s),
//!             clock_hz, real_time_factor (1.0; 0: as fast as it can), threads, camera_lockstep
//!             (false; true: wait for the cameras, above), camera_timeout (s, wall: 10)
//!
//! The simulated time runs in a thread of its own, paced against the wall clock; the
//! executor only takes the commands. Cameras plug in through sim-core's SensorPlugin.
//!
//! It stops on SIGINT, SIGTERM or SIGHUP, and when the process that started it dies (a
//! launch killed with SIGKILL); a stop that hangs ends the process anyway after 1.5 s
//! (sim-core's lifeline.rs). tests/stops.rs checks both.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/simulator/health (DiagnosticArray, 1 Hz).

use std::{
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant},
};

use anyhow::{anyhow, Context as _, Result};
use rclrs::*;
use ros_env::aav_interfaces::msg::Contact as ContactMsg;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::geometry_msgs::msg::{
    Point, Pose as PoseMsg, PoseArray, PoseWithCovariance, Quaternion, Transform, TransformStamped,
    Twist, TwistStamped, TwistWithCovariance, Vector3,
};
use ros_env::nav_msgs::msg::Odometry as OdometryMsg;
use ros_env::rosgraph_msgs::msg::Clock;
use ros_env::sensor_msgs::msg::{
    Imu, JointState, NavSatFix, NavSatStatus, PointCloud2, PointField,
};
use ros_env::simulation_interfaces::msg::Result as SimResult;
use ros_env::simulation_interfaces::srv::{
    DeleteEntity, DeleteEntity_Request, DeleteEntity_Response, SetEntityState,
    SetEntityState_Request, SetEntityState_Response, SpawnEntity, SpawnEntity_Request,
    SpawnEntity_Response,
};
use ros_env::std_msgs::msg::{Bool, Header};
use ros_env::std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response};
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::visualization_msgs::msg::{Marker, MarkerArray};
use sim_core::car::{Command, TwistFollower};
use sim_core::contact::{Contact, ContactKind, ModelKind};
use sim_core::diff_drive::{DiffDrive, DiffDriveLimits, WheelTurns};
use sim_core::drone::{Airframe, Drone, Mission, Wind};
use sim_core::jacks::{self, SpeedWheels, Stance, Switched};
use sim_core::lidar::{LidarSpec, Scan, FIELDS, POINT_STEP};
use sim_core::lifeline;
use sim_core::lockstep::{CameraGate, Waited};
use sim_core::math::{Pose, Rot3, Vec3};
use sim_core::node::{self, HeardTwist, Pace, Placed, Placement, Refusal, SetState, Tell, Wait};
use sim_core::scene::Mesh;
use sim_core::sensors::gps::{FixStatus, GpsComponent, GpsFix, GpsModel};
use sim_core::sensors::imu::ImuComponent;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{
    Body, Geometry, ImuReading, Joints, Mounts, Odometry, Output, Rates, SensorNoise, Settings,
    Simulator, Velocity,
};
use sim_core::springs::CarSprings;
use sim_core::urdf::{Robot, Urdf};
use sim_core::vehicle::{Physics, Vehicle};
use sim_core::world::{Surfaces, World};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    // Before anything slow: a parent that dies while this starts must still be seen.
    lifeline::first_parent();
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("simulator")?;
    let params = Params::declare(&node)?;

    let world_file = PathBuf::from(params.world.get().as_ref());
    let models: Vec<PathBuf> = params
        .models
        .get()
        .split(':')
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .collect();
    let started = Instant::now();
    let mut world = World::load(&world_file, &models, Surfaces::Visual)
        .with_context(|| format!("world:={}", world_file.display()))?;
    for w in &world.warnings {
        log_warn!(node.logger(), "{}: {w}", world_file.display());
    }
    let obstacle = if params.obstacle.get() {
        let model = PathBuf::from(params.obstacle_model.get().as_ref());
        let mesh = World::model_mesh(&model, &models, Surfaces::Visual)?;
        let at = Pose::from_xyz_rpy(
            [params.obstacle_x.get(), params.obstacle_y.get(), 0.0],
            [0.0; 3],
        );
        world.scene.place("obstacle", &mesh, &at);
        Some((model, at, mesh))
    } else {
        None
    };
    log_info!(
        node.logger(),
        "world {}: {} models, {} triangles, read in {:.2} s",
        world_file.display(),
        world.models.len(),
        world.scene.triangle_count(),
        started.elapsed().as_secs_f64()
    );

    let wheel_noise = node::wheel_noise(params.wheel_noise.get())?;
    let wheel_slip = node::wheel_slip(params.wheel_slip.get())?;
    let rtf = node::real_time_factor(params.real_time_factor.get())?;
    let profile: NoiseProfile = params.sensor_noise.get().parse()?;
    let imu = ImuComponent {
        model: node::imu_model(
            |name| {
                params
                    .imu_model
                    .iter()
                    .find(|(key, _)| *key == name)
                    .map_or(0.0, |(_, p)| p.get())
            },
            node::mount_error(
                &params.imu_mount_error_xyz.get(),
                &params.imu_mount_error_rpy.get(),
            )?,
        )?,
        rate: node::imu_rate(params.imu_rate.get())?,
        seed: params.imu_seed.get() as u64,
    };
    let gps_noise = params.gps_noise.get();
    let gps = GpsComponent {
        model: if gps_noise {
            node::gps_model(
                |name| {
                    params
                        .gps_model
                        .iter()
                        .find(|(key, _)| *key == name)
                        .map_or(node::gps_unset(name), |(_, p)| p.get())
                },
                &params.gps_sky_elevations.get(),
            )?
        } else {
            GpsModel::default()
        },
        rate: node::gps_rate(params.gps_rate.get())?,
        seed: params.gps_seed.get() as u64,
        mount_error: node::gps_mount_error(&params.gps_mount_error_xyz.get())?,
    };
    // RavenBody step 4: each from its car file's slot under measured; none: today's.
    let mut rays = [None, None];
    for (slot, (which, p)) in rays.iter_mut().zip(&params.ray) {
        if p.component.get() {
            *slot = Some(node::ray_component(
                which,
                |name| params.sensor_model(name),
                p.rate.get(),
                p.seed.get() as u64,
                node::mount_error(&p.mount_error_xyz.get(), &p.mount_error_rpy.get())?,
            )?);
        }
    }
    let [lidar_component, radar_component] = rays;
    let wheels = if params.wheels_component.get() {
        Some(node::wheels_component(
            |name| params.sensor_model(name),
            params.wheel_radius.get(),
            params.wheels_seed.get() as u64,
        )?)
    } else {
        None
    };
    if profile == NoiseProfile::Measured {
        for (which, c) in [("lidar", &lidar_component), ("radar", &radar_component)] {
            if let Some(c) = c {
                log_info!(
                    node.logger(),
                    "sensor_noise measured: the {which} at {} Hz, seed {}, {:?}",
                    c.rate,
                    c.seed,
                    c
                );
            }
        }
        if let Some(w) = &wheels {
            log_info!(node.logger(), "sensor_noise measured: the wheels, {w:?}");
        }
        log_info!(
            node.logger(),
            "sensor_noise measured: the IMU at {} Hz, seed {}, {:?}",
            imu.rate,
            imu.seed,
            imu.model
        );
        log_info!(
            node.logger(),
            "sensor_noise measured: the GPS at {} Hz, seed {}, {:?}",
            gps.rate,
            gps.seed,
            gps.model
        );
    }
    if !gps_noise {
        log_info!(
            node.logger(),
            "gps_noise false: a perfect GPS (gps_part:=world)"
        );
    }
    // gps_noise false: plain's white noise off too (nothing drawn at 0).
    let plain_gps = if gps_noise {
        SensorNoise::default()
    } else {
        SensorNoise {
            gps_horizontal_deg: 0.0,
            gps_vertical: 0.0,
            ..SensorNoise::default()
        }
    };
    let settings = Settings {
        step_ns: node::step_ns(params.step.get())?,
        geometry: Geometry {
            wheelbase: params.wheelbase.get(),
            track: params.track.get(),
            wheel_radius: params.wheel_radius.get(),
        },
        mounts: Mounts {
            imu: node::mount(&params.imu_xyz.get(), &params.imu_rpy.get())?,
            gps: node::mount(&params.gps_xyz.get(), &[0.0; 3])?,
            lidar: node::mount(&params.lidar_xyz.get(), &params.lidar_rpy.get())?,
            radar: node::mount(&params.radar_xyz.get(), &params.radar_rpy.get())?,
        },
        rates: Rates {
            clock: params.clock_hz.get(),
            ..Rates::default()
        },
        noise: SensorNoise {
            wheel_speed: wheel_noise,
            wheel_slip,
            ..plain_gps
        },
        profile,
        components: Components {
            imu,
            gps,
            lidar: lidar_component,
            radar: radar_component,
            wheels,
        },
        lidar: params.lidar.get().then_some(LidarSpec::ROOF),
        radar: params.radar.get().then_some(LidarSpec::RADAR),
        seed: params.seed.get() as u64,
        threads: params.threads.get().max(1) as usize,
        world_file: Some(world_file.clone()),
        body: (params.body_length.get() > 0.0).then(|| Body {
            length: params.body_length.get(),
            width: params.body_width.get(),
            rear_overhang: params.rear_overhang.get(),
            height: params.body_height.get(),
        }),
        ground_step: (params.ground_step.get() > 0.0).then(|| params.ground_step.get()),
    };
    // RavenBody: our car (car_model), or a robot from its URDF (diff_drive, level B).
    let physics: Physics = params.physics.get().parse()?;
    let mut robot_frames = None;
    let (settings, vehicle) = match physics {
        Physics::CarModel => (
            settings,
            Vehicle::Car(Box::new(TwistFollower::new(
                params.wheelbase.get(),
                params.max_steering.get(),
            ))),
        ),
        Physics::DiffDrive => {
            let robot = read_robot(&params.urdf.get())?;
            let track = robot.wheels.map_or(robot.body.width, |w| w.track);
            if params.publish_tf.get() {
                robot_frames = Some(RobotFrames {
                    root: robot.root.clone(),
                    root_height: robot.root_height,
                    wheel_joints: robot.wheel_joints.clone(),
                    track,
                    radius: robot.wheels.map_or(0.1, |w| w.radius),
                    turns: std::cell::Cell::new((WheelTurns::default(), None)),
                    tf: node.create_publisher("tf")?,
                });
            }
            log_info!(
                node.logger(),
                "a robot from {}: {} ({:.2} x {:.2} m, {:.1} kg), sensors {:?}",
                params.urdf.get(),
                robot.name,
                robot.body.length,
                robot.body.width,
                robot.mass,
                robot
                    .sensors
                    .iter()
                    .map(|(s, _)| s.kind)
                    .collect::<Vec<_>>()
            );
            (
                robot.settings(&settings, params.imu_seed.get() as u64),
                Vehicle::DiffDrive(DiffDrive::new(DiffDriveLimits::for_track(track))),
            )
        }
        Physics::Drone => {
            let robot = read_robot(&params.urdf.get())?;
            let frame = if params.inertia.get() {
                Airframe::of(&robot)
            } else {
                Airframe::quad(robot.mass)
            };
            let mut drone = Drone::new(frame);
            let (wind, gusts) = (params.wind.get(), params.gusts.get());
            let [x, y, z] = wind[..] else {
                return Err(anyhow!("wind: three numbers (m/s, map: x, y, up)"));
            };
            if [x, y, z, gusts]
                .iter()
                .any(|v| !v.is_finite() || v.abs() > 30.0)
                || gusts < 0.0
            {
                return Err(anyhow!("wind and gusts: at most 30 m/s"));
            }
            if [x, y, z, gusts] != [0.0; 4] {
                let seed = params.seed.get() as u64;
                drone = drone.in_wind(Wind::new(Vec3::new(x, y, z), gusts, seed));
            }
            let mission = params.mission.get();
            if !mission.trim().is_empty() {
                drone = drone.with_mission(mission.parse::<Mission>()?);
            }
            log_info!(
                node.logger(),
                "a drone from {}: {} ({:.2} x {:.2} m, {:.1} kg{}), wind {:?} m/s \
                 and gusts of {}, mission {:?}",
                params.urdf.get(),
                robot.name,
                robot.body.length,
                robot.body.width,
                robot.mass,
                if frame.rotors.is_some() {
                    ", turned by its rotors"
                } else {
                    ""
                },
                wind.as_ref(),
                gusts,
                mission.as_ref()
            );
            (
                robot.settings(&settings, params.imu_seed.get() as u64),
                Vehicle::Drone(Box::new(drone)),
            )
        }
    };
    if params.publish_tf.get() && robot_frames.is_none() {
        return Err(anyhow!(
            "publish_tf: only a robot's (physics diff_drive): our car's TF comes from its EKFs"
        ));
    }
    let start = (
        params.start_x.get(),
        params.start_y.get(),
        params.start_yaw.get(),
    );
    let mut sim = Simulator::with_vehicle(settings, world, vehicle, start);
    let springs = params.body_springs.get();
    if !springs.trim().is_empty() {
        if physics != Physics::CarModel {
            return Err(anyhow!(
                "body_springs is our car's (physics car_model) only"
            ));
        }
        let springs = CarSprings::from_vehicle_yaml(springs.as_ref())
            .map_err(|e| anyhow!("body_springs {springs}: {e}"))?;
        let c = springs.0.config();
        log_info!(
            node.logger(),
            "the body on springs: pitch {} Hz, roll {} Hz, heave {} Hz, {} mast(s)",
            c.pitch.frequency,
            c.roll.frequency,
            c.heave.frequency,
            c.mounts.len()
        );
        sim.set_springs(Box::new(springs));
    }
    let speed_wheels: SpeedWheels = params.speed_wheels.get().parse()?;
    sim.set_speed_wheels(speed_wheels);
    let stance = Stance::from_on_stands(params.on_stands.get());
    sim.set_stance(stance);
    if stance.is_on_stands() {
        log_warn!(
            node.logger(),
            "the car starts ON STANDS: the wheels spin, the car stays put \
             (vehicle/sim/set_jacks false lowers it); the odometry reads the {} wheels",
            params.speed_wheels.get()
        );
    }

    let out = Outputs {
        clock: node.create_publisher("/clock")?,
        odom: node.create_publisher("vehicle/sim/odom")?,
        truth: node.create_publisher("vehicle/sim/truth")?,
        body: if sim.springs().is_some() {
            Some(node.create_publisher("vehicle/sim/sprung")?)
        } else {
            None
        },
        imu: node.create_publisher("vehicle/sim/imu")?,
        navsat: node.create_publisher("vehicle/sim/navsat")?,
        joints: node.create_publisher("joint_states")?,
        // Only the sensors this run has: a publisher with nothing behind it still shows in
        // the graph, and the sensor mux would doubt a lidar nobody announces.
        lidar: if sim.settings().lidar.is_some() {
            Some(node.create_publisher("sensors/lidar/points")?)
        } else {
            None
        },
        radar: if sim.settings().radar.is_some() {
            Some(node.create_publisher("vehicle/sim/radar/points".best_effort().keep_last(5))?)
        } else {
            None
        },
        contacts: node.create_publisher("vehicle/sim/contacts".reliable().keep_last(10))?,
        robot: robot_frames,
        logger: node.logger().clone(),
    };

    // The last command, as Gazebo's AckermannSteering keeps it, and the objects to place.
    let shared = Arc::new(Mutex::new(Shared {
        command: Command::Twist {
            speed: 0.0,
            yaw_rate: 0.0,
        },
        heard: None,
        sim_ns: 0,
        level_b: physics != Physics::CarModel,
        flies: physics == Physics::Drone,
        changes: Vec::new(),
        placed: Placed::default(),
        entities: node.create_publisher("vehicle/sim/entities".reliable().transient_local())?,
        entity_poses: node
            .create_publisher("vehicle/sim/entity_poses".reliable().transient_local())?,
        stance,
        wheel_speed: 0.0,
        jacks: node.create_publisher("vehicle/sim/jacks".reliable().transient_local())?,
        struck: std::collections::BTreeSet::new(),
    }));
    if let Ok(mut s) = shared.lock() {
        if let Some((file, at, mesh)) = obstacle {
            s.placed.spawn("obstacle", file, at, mesh);
        }
        s.announce(Tell::List);
    }
    if let Ok(s) = shared.lock() {
        s.announce_jacks();
    }
    let lifting = Arc::clone(&shared);
    let jacks_logger = node.logger().clone();
    let _jacks = node.create_service::<SetBool, _>(
        "vehicle/sim/set_jacks",
        move |request: SetBool_Request| set_jacks(&lifting, &jacks_logger, &request),
    )?;
    let watch = Watch::new(&node)?;
    let latest = Arc::clone(&shared);
    // Our car: sim_adapter's twist. A robot: level B's /control/sim/cmd_vel, stale after 0.2 s.
    let _cmd = if physics == Physics::CarModel {
        Some(node.create_subscription(
            "vehicle/sim/cmd_vel",
            watch.sub("vehicle/sim/cmd_vel", move |msg: Twist| {
                if let Ok(mut s) = latest.lock() {
                    s.command = Command::Twist {
                        speed: msg.linear.x,
                        yaw_rate: msg.angular.z,
                    };
                }
            }),
        )?)
    } else {
        None
    };
    let heard = Arc::clone(&shared);
    let _level_b = if physics == Physics::CarModel {
        None
    } else {
        Some(node.create_subscription(
            "/control/sim/cmd_vel".reliable().keep_last(1),
            watch.sub("/control/sim/cmd_vel", move |msg: TwistStamped| {
                if let Ok(mut s) = heard.lock() {
                    let t = &msg.twist;
                    s.heard = Some(HeardTwist {
                        linear: Vec3::new(t.linear.x, t.linear.y, t.linear.z),
                        yaw_rate: t.angular.z,
                        at_ns: s.sim_ns,
                    });
                }
            }),
        )?)
    };
    let spawning = Arc::clone(&shared);
    let search = models.clone();
    let _spawn = node.create_service::<SpawnEntity, _>(
        "vehicle/sim/spawn_entity",
        move |request: SpawnEntity_Request| spawn(&spawning, &search, &request),
    )?;
    let placing = Arc::clone(&shared);
    let _set_state = node.create_service::<SetEntityState, _>(
        "vehicle/sim/set_entity_state",
        move |request: SetEntityState_Request| set_state(&placing, &request),
    )?;
    let deleting = Arc::clone(&shared);
    let _delete = node.create_service::<DeleteEntity, _>(
        "vehicle/sim/delete_entity",
        move |request: DeleteEntity_Request| delete(&deleting, &request),
    )?;

    // Lockstep with the cameras (software rendering): the clock waits for their pictures.
    let gate = params.camera_lockstep.get().then(|| {
        Arc::new(CameraGate::new(Duration::from_secs_f64(
            params.camera_timeout.get(),
        )))
    });
    if gate.is_some() {
        log_info!(
            node.logger(),
            "camera lockstep on: the clock waits for each picture (at most {:.0} s)",
            params.camera_timeout.get()
        );
    }
    let _free_until = match &gate {
        Some(gate) => {
            let gate = Arc::clone(gate);
            Some(node.create_subscription(
                "vehicle/sim/cameras/free_until",
                watch.sub("vehicle/sim/cameras/free_until", move |msg: Clock| {
                    gate.free_until(node::nanoseconds(msg.clock.sec, msg.clock.nanosec));
                }),
            )?)
        }
        None => None,
    };

    let stop = Arc::new(AtomicBool::new(false));
    let logger = node.logger().clone();
    let running = Arc::clone(&stop);
    let looping = std::thread::Builder::new()
        .name("simulator".into())
        .spawn(move || run(sim, out, shared, running, rtf, gate, logger))?;

    // A signal, or the launch that started it dying, stops it: the loop, then the spin.
    // Whatever then hangs, the process still ends after lifeline::GRACE: a simulator left
    // running holds its ROS domain (its clock, its car) until killed by hand.
    let commands = Arc::clone(executor.commands());
    let halting = Arc::clone(&stop);
    let halt = move |why: &str| {
        if halting.swap(true, Ordering::Relaxed) {
            return;
        }
        eprintln!("simulator: {why}: stopping");
        commands.halt_spinning();
        if let Err(e) = lifeline::exit_after(lifeline::GRACE, 0) {
            eprintln!("simulator: no exit timer ({e}): exiting now");
            std::process::exit(1);
        }
    };
    let on_signal = halt.clone();
    ctrlc::set_handler(move || on_signal("a signal"))?;
    lifeline::watch_parent(move || halt("its parent process died"))?;
    // The stops test waits for this line: the handlers are in place from here on.
    eprintln!("simulator: running: stops on a signal or when its parent dies");
    let spun = executor.spin(SpinOptions::default()).first_error();
    stop.store(true, Ordering::Relaxed);
    let looped = looping
        .join()
        .map_err(|_| anyhow!("the simulator's loop panicked"))?;
    spun?;
    looped
}

/// A robot's URDF file, read into its body, wheels and sensors.
fn read_robot(path: &str) -> Result<Robot> {
    if path.is_empty() {
        return Err(anyhow!("physics diff_drive and drone need a urdf file"));
    }
    let text = std::fs::read_to_string(path).with_context(|| format!("reading {path}"))?;
    let urdf = Urdf::parse(&text).with_context(|| format!("reading {path}"))?;
    Robot::from_urdf(&urdf).with_context(|| format!("reading {path}"))
}

/// The loop: step, publish what's due, and keep the simulated time with the wall's.
fn run(
    mut sim: Simulator,
    out: Outputs,
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    rtf: f64,
    gate: Option<Arc<CameraGate>>,
    logger: Logger,
) -> Result<()> {
    let first = sim.start();
    out.publish(&sim, first)?;
    let wall = Instant::now();
    let mut pace = Pace::new(rtf, wall.elapsed(), sim.time_ns());
    let mut report = Instant::now();
    let mut report_ns = 0u64;
    let mut held = (0u32, Duration::ZERO); // lockstep: waits, and their wall time
    while !stop.load(Ordering::Relaxed) {
        let (now_command, changes) = {
            let mut s = shared
                .lock()
                .map_err(|_| anyhow!("the command's lock is poisoned"))?;
            // What the jacks' service decides on: the wheels' speed after the last step.
            s.wheel_speed = sim.wheel_speed();
            s.sim_ns = sim.time_ns();
            if s.level_b {
                s.command = node::twist_command(node::twist_now(s.heard, sim.time_ns()), s.flies);
            }
            (s.command, std::mem::take(&mut s.changes))
        };
        for change in changes {
            match change {
                Change::Place {
                    name,
                    mesh,
                    pose,
                    velocity,
                    kind,
                } => {
                    if let Some(kind) = kind {
                        sim.set_model_kind(&name, kind);
                    }
                    sim.place_model(&name, mesh, &pose, velocity);
                }
                Change::PlaceCar(x, y, yaw) => sim.place_car(x, y, yaw),
                Change::Jacks(stance) => sim.set_stance(stance),
                Change::Remove(name) => {
                    sim.remove_model(&name);
                }
            }
        }
        let outputs = sim.step(&now_command);
        tell_moved(&shared, &outputs);
        let pose_out = outputs.iter().any(|o| matches!(o, Output::Truth(_)));
        out.publish(&sim, outputs)?;
        if let (Some(gate), true) = (&gate, pose_out) {
            // The cameras draw from the truth: hold the clock until they're past it.
            match gate.wait_past(sim.time_ns()) {
                Waited::Free => {}
                Waited::Answered(wait) => held = (held.0 + 1, held.1 + wait),
                Waited::TimedOut => log_warn!(
                    &logger,
                    "camera lockstep: no word from the cameras; running free until they speak"
                ),
            }
        }
        // Too far behind, the pace runs on from here, slower than asked (sim-core node.rs).
        if let Wait::Sleep(ahead) = pace.after_step(sim.time_ns(), wall.elapsed()) {
            std::thread::sleep(ahead);
        }
        if report.elapsed() >= Duration::from_secs(30) {
            let simulated = (sim.time_ns() - report_ns) as f64 * 1e-9;
            let lockstep = if gate.is_some() {
                format!(
                    "; camera lockstep held the clock {} times, {:.1} s",
                    held.0,
                    held.1.as_secs_f64()
                )
            } else {
                String::new()
            };
            log_info!(
                &logger,
                "real-time factor {:.2} over the last {:.0} s{lockstep}",
                simulated / report.elapsed().as_secs_f64(),
                report.elapsed().as_secs_f64()
            );
            held = (0, Duration::ZERO);
            report = Instant::now();
            report_ns = sim.time_ns();
        }
    }
    Ok(())
}

/// What the loop itself moved (a pushed cone, a person stopped where touched): where each
/// is now, for the cameras (vehicle/sim/entity_poses), and the people struck, whose moves
/// are refused from now on.
fn tell_moved(shared: &Mutex<Shared>, outputs: &[Output]) {
    let moved = outputs.iter().any(|o| {
        matches!(
            o,
            Output::Moved { .. }
                | Output::Contact(Contact {
                    kind: ContactKind::Person,
                    ..
                })
        )
    });
    if !moved {
        return;
    }
    let Ok(mut s) = shared.lock() else {
        return;
    };
    let mut poses = false;
    for o in outputs {
        match o {
            Output::Contact(c) if c.kind == ContactKind::Person => {
                s.struck.insert(c.other.clone());
            }
            Output::Moved { name, pose } => poses |= s.placed.place(name, *pose).is_ok(),
            _ => {}
        }
    }
    if poses {
        s.announce(Tell::Poses);
    }
}

/// What the services and the command's subscription hand to the loop.
struct Shared {
    command: Command,
    /// A robot's last twist on /control/sim/cmd_vel (level B).
    heard: Option<HeardTwist>,
    /// ns: the simulated time after the last step, to stamp what's heard.
    sim_ns: u64,
    /// A robot or a drone: the command is the heard twist, stale after 0.2 s.
    level_b: bool,
    /// A drone: the twist's up counts too.
    flies: bool,
    changes: Vec<Change>,
    /// What is placed so far, by name: its SDF file, pose and shape (read once). A delete
    /// says whether there was one; the cameras hear the list on vehicle/sim/entities (on a
    /// spawn or a delete) and where each is on vehicle/sim/entity_poses (on every move).
    placed: Placed<Mesh>,
    entities: Publisher<MarkerArray>,
    entity_poses: Publisher<PoseArray>,
    /// On the ground or on stands, as the last accepted request left it.
    stance: Stance,
    /// m/s at the tyre, after the loop's last step.
    wheel_speed: f64,
    jacks: Publisher<Bool>,
    /// The people the vehicle touched: they stand where they were hit, so a move for one
    /// is refused.
    struck: std::collections::BTreeSet<String>,
}

impl Shared {
    /// Whether the car is on stands, latched (vehicle/sim/jacks).
    fn announce_jacks(&self) {
        let _ = self.jacks.publish(Bool {
            data: self.stance.is_on_stands(),
        });
    }

    /// What the cameras must hear: the list (a DELETEALL, then one marker each) only when a
    /// model came or went; the poses, in the list's order, every time (both latched).
    fn announce(&self, tell: Tell) {
        if tell == Tell::List {
            self.announce_list();
        }
        let poses = self.placed.poses().iter().map(pose_msg).collect();
        let _ = self.entity_poses.publish(PoseArray {
            header: Header {
                frame_id: "map".into(),
                ..Default::default()
            },
            poses,
        });
    }

    fn announce_list(&self) {
        let clear = Marker {
            action: Marker::DELETEALL,
            ..Default::default()
        };
        let markers = std::iter::once(clear)
            .chain(
                self.placed
                    .iter()
                    .enumerate()
                    .map(|(i, (name, model))| Marker {
                        header: Header {
                            frame_id: "map".into(),
                            ..Default::default()
                        },
                        ns: name.to_string(),
                        id: i as i32,
                        type_: Marker::MESH_RESOURCE,
                        action: Marker::ADD,
                        pose: pose_msg(&model.pose),
                        mesh_resource: format!("file://{}", model.file.display()),
                        ..Default::default()
                    }),
            )
            .collect();
        let _ = self.entities.publish(MarkerArray { markers });
    }
}

/// A pose as ROS's.
fn pose_msg(pose: &Pose) -> PoseMsg {
    let [x, y, z, w] = pose.rotation.quaternion();
    PoseMsg {
        position: Point {
            x: pose.position.x,
            y: pose.position.y,
            z: pose.position.z,
        },
        orientation: Quaternion { x, y, z, w },
    }
}

/// An object to put in the world, or take away, before the next step.
enum Change {
    /// The car, moved: x, y (m), yaw (rad), in the map.
    PlaceCar(f64, f64, f64),
    /// The car, put on stands or back on the ground.
    Jacks(Stance),
    Place {
        name: String,
        mesh: Mesh,
        pose: Pose,
        /// Still, or walking on at this velocity (set_entity_state's twist).
        velocity: Velocity,
        /// What it is, for touching: read from its SDF at spawn; `None`: as before.
        kind: Option<ModelKind>,
    },
    Remove(String),
}

fn sim_result(result: u8, error_message: impl Into<String>) -> SimResult {
    SimResult {
        result,
        error_message: error_message.into(),
    }
}

/// SpawnEntity: read the model now (the loop mustn't wait on a file), place it next step.
fn spawn(
    shared: &Mutex<Shared>,
    models: &[PathBuf],
    request: &SpawnEntity_Request,
) -> SpawnEntity_Response {
    let refuse = |code: u8, why: String| SpawnEntity_Response {
        result: sim_result(code, why),
        entity_name: String::new(),
    };
    let file = match node::model_file(&request.uri, models) {
        Ok(file) => file,
        Err(why) => {
            let code = match why {
                Refusal::NoUri => SpawnEntity_Response::NO_RESOURCE,
                _ => SpawnEntity_Response::MISSING_ASSETS,
            };
            return refuse(code, why.to_string());
        }
    };
    let mesh = match World::model_mesh(&file, models, Surfaces::Visual) {
        Ok(mesh) => mesh,
        Err(e) => return refuse(SpawnEntity_Response::RESOURCE_PARSE_ERROR, e.to_string()),
    };
    // A file with no model was refused above; a kind it can't say is a fixed model.
    let kind = World::model_kind(&file).unwrap_or_default();
    let name = node::model_name(&request.name, &file);
    let pose = node::spawn_pose(&placement(&request.initial_pose.pose));
    let Ok(mut s) = shared.lock() else {
        let why = "the simulator's lock is poisoned".to_string();
        return refuse(SimResult::RESULT_OPERATION_FAILED, why);
    };
    if s.placed.contains(&name) && !request.allow_renaming {
        return refuse(
            SpawnEntity_Response::NAME_NOT_UNIQUE,
            format!("{name} is there already"),
        );
    }
    let tell = s.placed.spawn(&name, file, pose, mesh.clone());
    s.announce(tell);
    s.struck.remove(&name);
    s.changes.push(Change::Place {
        name: name.clone(),
        mesh,
        pose,
        velocity: Velocity::default(),
        kind: Some(kind),
    });
    SpawnEntity_Response {
        result: sim_result(SimResult::RESULT_OK, ""),
        entity_name: name,
    }
}

/// DeleteEntity: take a placed object away next step.
fn delete(shared: &Mutex<Shared>, request: &DeleteEntity_Request) -> DeleteEntity_Response {
    let result = match shared.lock() {
        Ok(mut s) => {
            if let Some(tell) = s.placed.delete(&request.entity) {
                s.struck.remove(&request.entity);
                s.announce(tell);
                s.changes.push(Change::Remove(request.entity.clone()));
                sim_result(SimResult::RESULT_OK, "")
            } else {
                sim_result(
                    SimResult::RESULT_NOT_FOUND,
                    format!("nothing called {} was placed", request.entity),
                )
            }
        }
        Err(_) => sim_result(
            SimResult::RESULT_OPERATION_FAILED,
            "the simulator's lock is poisoned",
        ),
    };
    DeleteEntity_Response { result }
}

/// SetBool on vehicle/sim/set_jacks: on stands (true) or on the ground (false), from the
/// next step. Whether it may: sim-core jacks.rs `switch`, on the wheels' speed after the
/// last step and the speed the car is told to follow now.
fn set_jacks(
    shared: &Mutex<Shared>,
    logger: &Logger,
    request: &SetBool_Request,
) -> SetBool_Response {
    let wanted = Stance::from_on_stands(request.data);
    let Ok(mut s) = shared.lock() else {
        return SetBool_Response {
            success: false,
            message: "the simulator's lock is poisoned".into(),
        };
    };
    match jacks::switch(s.stance, wanted, s.wheel_speed, s.command.asked_speed()) {
        Ok(Switched::Already(stance)) => SetBool_Response {
            success: true,
            message: format!("the car is {stance} already"),
        },
        Ok(Switched::Now(stance)) => {
            s.stance = stance;
            s.changes.push(Change::Jacks(stance));
            s.announce_jacks();
            log_warn!(logger, "the car is now {stance}");
            SetBool_Response {
                success: true,
                message: format!("the car is now {stance}"),
            }
        }
        Err(why) => {
            log_warn!(logger, "the car stays {}: {why}", s.stance);
            SetBool_Response {
                success: false,
                message: format!("refused, the car stays {}: {why}", s.stance),
            }
        }
    }
}

/// A ROS pose as sim-core's plain one.
fn placement(p: &PoseMsg) -> Placement {
    let q = &p.orientation;
    Placement {
        position: [p.position.x, p.position.y, p.position.z],
        orientation: [q.x, q.y, q.z, q.w],
    }
}

/// SetEntityState: the car at a pose next step, standing still (Gazebo's set_pose); or a
/// placed model at a pose, then moving at the twist (map frame: linear x, y, angular z),
/// as a person walking (TODO 170). The cameras see where it was put. What is accepted:
/// sim-core node.rs `set_state`.
fn set_state(shared: &Mutex<Shared>, request: &SetEntityState_Request) -> SetEntityState_Response {
    let answer = |code: u8, why: String| SetEntityState_Response {
        result: sim_result(code, why),
    };
    let t = &request.state.twist;
    let twist = [
        t.linear.x,
        t.linear.y,
        t.linear.z,
        t.angular.x,
        t.angular.y,
        t.angular.z,
    ];
    let asked = node::set_state(
        &request.entity,
        &request.state.header.frame_id,
        &placement(&request.state.pose),
        &twist,
    );
    let change = match asked {
        Ok(change) => change,
        Err(why) => {
            let code = match why {
                Refusal::BadPose | Refusal::NotFinite => SetEntityState_Response::INVALID_POSE,
                _ => SimResult::RESULT_OPERATION_FAILED,
            };
            return answer(code, why.to_string());
        }
    };
    let Ok(mut s) = shared.lock() else {
        let why = "the simulator's lock is poisoned".to_string();
        return answer(SimResult::RESULT_OPERATION_FAILED, why);
    };
    match change {
        SetState::Car { x, y, yaw } => s.changes.push(Change::PlaceCar(x, y, yaw)),
        SetState::Model {
            name,
            pose,
            velocity,
        } => {
            if s.struck.contains(&name) {
                let why = format!("{name} was touched by the vehicle: it stands where it was hit");
                return answer(SimResult::RESULT_OPERATION_FAILED, why);
            }
            // The shape read at spawn: a move at 10 Hz never reads the file again, and only
            // the poses go out (the list only on spawn and delete).
            let (mesh, tell) = match s.placed.place(&name, pose) {
                Ok(placed) => placed,
                Err(why) => return answer(SimResult::RESULT_NOT_FOUND, why.to_string()),
            };
            s.announce(tell);
            s.changes.push(Change::Place {
                name,
                mesh,
                pose,
                velocity,
                kind: None,
            });
        }
    }
    answer(SimResult::RESULT_OK, String::new())
}

fn stamp(ns: u64) -> Time {
    let (sec, nanosec) = node::stamp(ns);
    Time { sec, nanosec }
}

fn header(ns: u64, frame: &str) -> Header {
    Header {
        stamp: stamp(ns),
        frame_id: frame.into(),
    }
}

fn quaternion(q: [f64; 4]) -> Quaternion {
    Quaternion {
        x: q[0],
        y: q[1],
        z: q[2],
        w: q[3],
    }
}

/// A measured fix (`sensor_noise:=measured`): its status and its covariance, diagonal and
/// known, so `sim_gps` passes both on.
fn gps_fix(ns: u64, fix: &GpsFix) -> NavSatFix {
    let (h, v) = (fix.horizontal_sigma.powi(2), fix.vertical_sigma.powi(2));
    NavSatFix {
        header: header(ns, "gps_link"),
        status: NavSatStatus {
            status: match fix.status {
                FixStatus::Fix => NavSatStatus::STATUS_FIX,
                FixStatus::NoFix => NavSatStatus::STATUS_NO_FIX,
            },
            service: NavSatStatus::SERVICE_GPS,
        },
        latitude: fix.position.latitude,
        longitude: fix.position.longitude,
        altitude: fix.position.altitude,
        position_covariance: [h, 0.0, 0.0, 0.0, h, 0.0, 0.0, 0.0, v],
        position_covariance_type: NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN,
    }
}

/// Everything the loop publishes.
struct Outputs {
    clock: Publisher<Clock>,
    odom: Publisher<OdometryMsg>,
    truth: Publisher<OdometryMsg>,
    /// The sprung body, only with body_springs.
    body: Option<Publisher<OdometryMsg>>,
    imu: Publisher<Imu>,
    navsat: Publisher<NavSatFix>,
    joints: Publisher<JointState>,
    lidar: Option<Publisher<PointCloud2>>,
    radar: Option<Publisher<PointCloud2>>,
    /// vehicle/sim/contacts: each contact as it starts.
    contacts: Publisher<ContactMsg>,
    /// A robot's own frames (publish_tf): its wheels' joints and odom -> its root on tf.
    robot: Option<RobotFrames>,
    logger: Logger,
}

/// A robot's frames for its TF tree (robot_state_publisher draws the rest from its URDF).
struct RobotFrames {
    /// The URDF's root link, `root_height` m over the ground under it.
    root: String,
    root_height: f64,
    /// Its drive wheels' joints, left then right.
    wheel_joints: Option<[String; 2]>,
    track: f64,
    radius: f64,
    /// The wheels' angles, and when they were last turned (ns).
    turns: std::cell::Cell<(WheelTurns, Option<u64>)>,
    tf: Publisher<TFMessage>,
}

impl RobotFrames {
    /// Its wheels' joint states now, turned on since the last ones.
    fn joints(&self, ns: u64, speed: f64, yaw_rate: f64) -> Option<JointState> {
        let names = self.wheel_joints.as_ref()?;
        let (mut turns, last) = self.turns.get();
        let dt = last.map_or(0.0, |t| ns.saturating_sub(t) as f64 * 1e-9);
        turns.turn(speed, yaw_rate, self.track, self.radius, dt);
        self.turns.set((turns, Some(ns)));
        Some(JointState {
            header: header(ns, ""),
            name: names.to_vec(),
            position: turns.angles.to_vec(),
            velocity: turns.rates.to_vec(),
            effort: Vec::new(),
        })
    }

    /// odom -> its root link, from the wheels' odometry, lifted to where the root sits.
    fn odom_tf(&self, ns: u64, o: &Odometry) -> TFMessage {
        TFMessage {
            transforms: vec![TransformStamped {
                header: header(ns, "odom"),
                child_frame_id: self.root.clone(),
                transform: Transform {
                    translation: Vector3 {
                        x: o.x,
                        y: o.y,
                        z: o.z + self.root_height,
                    },
                    rotation: quaternion(Rot3::from_rpy(o.roll, o.pitch, o.yaw).quaternion()),
                },
            }],
        }
    }
}

impl Outputs {
    fn publish(&self, sim: &Simulator, outputs: Vec<Output>) -> Result<()> {
        let ns = sim.time_ns();
        for o in outputs {
            match o {
                Output::Clock => self.clock.publish(Clock { clock: stamp(ns) })?,
                Output::Odom(odom) => {
                    self.odom.publish(odometry(ns, "odom", &odom))?;
                    if let Some(robot) = &self.robot {
                        robot.tf.publish(robot.odom_tf(ns, &odom))?;
                    }
                }
                Output::Truth(truth) => self.truth.publish(odometry(ns, "map", &truth))?,
                Output::Body(body) => {
                    if let Some(publisher) = &self.body {
                        publisher.publish(odometry(ns, "map", &body))?;
                    }
                }
                Output::Imu(reading) => self.imu.publish(imu(ns, &reading))?,
                Output::NavSat(fix) => self.navsat.publish(NavSatFix {
                    header: header(ns, "gps_link"),
                    status: NavSatStatus {
                        status: NavSatStatus::STATUS_FIX,
                        service: NavSatStatus::SERVICE_GPS,
                    },
                    latitude: fix.latitude,
                    longitude: fix.longitude,
                    altitude: fix.altitude,
                    ..Default::default()
                })?,
                Output::GpsFix(fix) => self.navsat.publish(gps_fix(ns, &fix))?,
                Output::Joints(j) => match &self.robot {
                    Some(robot) => {
                        let s = sim.car();
                        if let Some(states) = robot.joints(ns, s.speed, s.yaw_rate) {
                            self.joints.publish(states)?;
                        }
                    }
                    None => self.joints.publish(joints(ns, &j))?,
                },
                Output::Lidar(scan) => {
                    if let Some(lidar) = &self.lidar {
                        lidar.publish(cloud(ns, "lidar_link", &scan))?;
                    }
                }
                Output::Radar(scan) => {
                    if let Some(radar) = &self.radar {
                        radar.publish(cloud(ns, "radar_link", &scan))?;
                    }
                }
                Output::Contact(c) => {
                    let what = match c.kind {
                        ContactKind::Wall => "stopped at",
                        ContactKind::Person => "HIT A PERSON:",
                        ContactKind::Pushed => "pushed",
                    };
                    log_warn!(
                        &self.logger,
                        "the vehicle {what} {} at ({:.2}, {:.2}), {:.2} m/s",
                        c.other,
                        c.x,
                        c.y,
                        c.speed
                    );
                    self.contacts.publish(contact(ns, &c))?;
                }
                // The loop tells the services' side first (`run`).
                Output::Moved { .. } => {}
            }
        }
        Ok(())
    }
}

/// A contact as aav_interfaces' message.
fn contact(ns: u64, c: &Contact) -> ContactMsg {
    ContactMsg {
        header: header(ns, "map"),
        a: "aav".into(),
        b: c.other.clone(),
        kind: match c.kind {
            ContactKind::Wall => ContactMsg::WALL,
            ContactKind::Person => ContactMsg::PERSON,
            ContactKind::Pushed => ContactMsg::PUSHED,
        },
        where_: Point {
            x: c.x,
            y: c.y,
            z: 0.0,
        },
        speed: c.speed,
        impulse: c.impulse,
    }
}

fn odometry(ns: u64, frame: &str, o: &Odometry) -> OdometryMsg {
    OdometryMsg {
        header: header(ns, frame),
        child_frame_id: "base_link".into(),
        pose: PoseWithCovariance {
            pose: PoseMsg {
                position: Point {
                    x: o.x,
                    y: o.y,
                    z: o.z,
                },
                orientation: quaternion(Rot3::from_rpy(o.roll, o.pitch, o.yaw).quaternion()),
            },
            ..Default::default()
        },
        twist: TwistWithCovariance {
            twist: Twist {
                linear: Vector3 {
                    x: o.speed,
                    y: 0.0,
                    z: 0.0,
                },
                angular: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: o.yaw_rate,
                },
            },
            ..Default::default()
        },
    }
}

fn imu(ns: u64, r: &ImuReading) -> Imu {
    let v = |p: sim_core::math::Vec3| Vector3 {
        x: p.x,
        y: p.y,
        z: p.z,
    };
    Imu {
        header: header(ns, "imu_link"),
        orientation: quaternion(r.orientation),
        angular_velocity: v(r.angular_velocity),
        linear_acceleration: v(r.linear_acceleration),
        ..Default::default()
    }
}

fn joints(ns: u64, j: &Joints) -> JointState {
    JointState {
        header: header(ns, ""),
        name: Joints::WHEELS
            .iter()
            .chain(&Joints::STEERING)
            .map(|s| s.to_string())
            .collect(),
        position: j.wheel_angle.iter().chain(&j.steering).copied().collect(),
        velocity: j.wheel_rate.iter().chain(&[0.0, 0.0]).copied().collect(),
        effort: Vec::new(),
    }
}

fn cloud(ns: u64, frame: &str, scan: &Scan) -> PointCloud2 {
    let width = scan.spec.h_samples as u32;
    PointCloud2 {
        header: header(ns, frame),
        height: scan.spec.v_samples as u32,
        width,
        fields: FIELDS
            .iter()
            .map(|&(name, offset, datatype)| PointField {
                name: name.into(),
                offset,
                datatype,
                count: 1,
            })
            .collect(),
        is_bigendian: false,
        point_step: POINT_STEP as u32,
        row_step: POINT_STEP as u32 * width,
        data: scan.pack(),
        is_dense: scan.dense(),
    }
}

/// The node's parameters (read once). Keep alive as long as the node: rclrs undeclares a
/// parameter when its handle is dropped.
struct Params {
    world: ReadOnlyParameter<Arc<str>>,
    physics: ReadOnlyParameter<Arc<str>>,
    urdf: ReadOnlyParameter<Arc<str>>,
    mission: ReadOnlyParameter<Arc<str>>,
    /// A drone's: turned by its rotors against its URDF's inertia (false: its tilt lags).
    inertia: ReadOnlyParameter<bool>,
    /// A drone's air, m/s: the steady wind (map x, y, up), and its gusts' deviation.
    wind: ReadOnlyParameter<Arc<[f64]>>,
    gusts: ReadOnlyParameter<f64>,
    /// A robot's own TF: odom -> its root link on `tf`, its wheels on `joint_states`.
    publish_tf: ReadOnlyParameter<bool>,
    body_springs: ReadOnlyParameter<Arc<str>>,
    models: ReadOnlyParameter<Arc<str>>,
    start_x: ReadOnlyParameter<f64>,
    start_y: ReadOnlyParameter<f64>,
    start_yaw: ReadOnlyParameter<f64>,
    wheelbase: ReadOnlyParameter<f64>,
    track: ReadOnlyParameter<f64>,
    wheel_radius: ReadOnlyParameter<f64>,
    max_steering: ReadOnlyParameter<f64>,
    imu_xyz: ReadOnlyParameter<Arc<[f64]>>,
    imu_rpy: ReadOnlyParameter<Arc<[f64]>>,
    gps_xyz: ReadOnlyParameter<Arc<[f64]>>,
    lidar_xyz: ReadOnlyParameter<Arc<[f64]>>,
    lidar_rpy: ReadOnlyParameter<Arc<[f64]>>,
    radar_xyz: ReadOnlyParameter<Arc<[f64]>>,
    radar_rpy: ReadOnlyParameter<Arc<[f64]>>,
    lidar: ReadOnlyParameter<bool>,
    radar: ReadOnlyParameter<bool>,
    obstacle: ReadOnlyParameter<bool>,
    obstacle_x: ReadOnlyParameter<f64>,
    obstacle_y: ReadOnlyParameter<f64>,
    obstacle_model: ReadOnlyParameter<Arc<str>>,
    body_length: ReadOnlyParameter<f64>,
    ground_step: ReadOnlyParameter<f64>,
    body_width: ReadOnlyParameter<f64>,
    rear_overhang: ReadOnlyParameter<f64>,
    body_height: ReadOnlyParameter<f64>,
    seed: ReadOnlyParameter<i64>,
    wheel_noise: ReadOnlyParameter<f64>,
    wheel_slip: ReadOnlyParameter<f64>,
    sensor_noise: ReadOnlyParameter<Arc<str>>,
    /// `imu_model.<key>`, by key (node::IMU_MODEL_KEYS).
    imu_model: Vec<(&'static str, ReadOnlyParameter<f64>)>,
    imu_mount_error_xyz: ReadOnlyParameter<Arc<[f64]>>,
    imu_mount_error_rpy: ReadOnlyParameter<Arc<[f64]>>,
    imu_rate: ReadOnlyParameter<f64>,
    imu_seed: ReadOnlyParameter<i64>,
    /// `gps_model.<key>`, by key (node::GPS_MODEL_KEYS).
    gps_model: Vec<(&'static str, ReadOnlyParameter<f64>)>,
    gps_sky_elevations: ReadOnlyParameter<Arc<[f64]>>,
    gps_mount_error_xyz: ReadOnlyParameter<Arc<[f64]>>,
    gps_rate: ReadOnlyParameter<f64>,
    gps_seed: ReadOnlyParameter<i64>,
    gps_noise: ReadOnlyParameter<bool>,
    /// RavenBody step 4: the lidar's, the radar's and the wheels' components, each with
    /// `<which>_component` true; `<which>_model.<key>` by full name.
    ray: Vec<(&'static str, RayParams)>,
    sensor_model: Vec<(String, ReadOnlyParameter<f64>)>,
    wheels_component: ReadOnlyParameter<bool>,
    wheels_seed: ReadOnlyParameter<i64>,
    on_stands: ReadOnlyParameter<bool>,
    speed_wheels: ReadOnlyParameter<Arc<str>>,
    step: ReadOnlyParameter<f64>,
    clock_hz: ReadOnlyParameter<f64>,
    real_time_factor: ReadOnlyParameter<f64>,
    threads: ReadOnlyParameter<i64>,
    camera_lockstep: ReadOnlyParameter<bool>,
    camera_timeout: ReadOnlyParameter<f64>,
}

/// A lidar's or the radar's component parameters (`lidar_*`, `radar_*`).
struct RayParams {
    component: ReadOnlyParameter<bool>,
    rate: ReadOnlyParameter<f64>,
    seed: ReadOnlyParameter<i64>,
    mount_error_xyz: ReadOnlyParameter<Arc<[f64]>>,
    mount_error_rpy: ReadOnlyParameter<Arc<[f64]>>,
}

impl Params {
    /// A `<which>_model.<key>` number by its full name (0 when not declared).
    fn sensor_model(&self, name: &str) -> f64 {
        self.sensor_model
            .iter()
            .find(|(key, _)| key == name)
            .map_or(0.0, |(_, p)| p.get())
    }

    fn declare(node: &Node) -> Result<Self> {
        let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        };
        let xyz = |name: &str, default: [f64; 3]| -> Result<ReadOnlyParameter<Arc<[f64]>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(default.as_slice()))
                .read_only()?)
        };
        let flag = |name: &str, default: bool| -> Result<ReadOnlyParameter<bool>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        };
        let text = |name: &str, default: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(default))
                .read_only()?)
        };
        Ok(Self {
            world: text("world", "")?,
            physics: text("physics", "car_model")?,
            urdf: text("urdf", "")?,
            mission: text("mission", "")?,
            inertia: flag("inertia", true)?,
            wind: xyz("wind", [0.0; 3])?,
            gusts: number("gusts", 0.0)?,
            publish_tf: flag("publish_tf", false)?,
            body_springs: text("body_springs", "")?,
            models: text("models", "")?,
            start_x: number("start_x", 0.0)?,
            start_y: number("start_y", 0.0)?,
            start_yaw: number("start_yaw", 0.0)?,
            wheelbase: number("wheelbase", 1.561)?,
            track: number("track", 0.75)?,
            wheel_radius: number("wheel_radius", 0.18)?,
            max_steering: number("max_steering", 0.5)?,
            imu_xyz: xyz("imu_xyz", [0.0; 3])?,
            imu_rpy: xyz("imu_rpy", [0.0; 3])?,
            gps_xyz: xyz("gps_xyz", [0.0; 3])?,
            lidar_xyz: xyz("lidar_xyz", [0.0; 3])?,
            lidar_rpy: xyz("lidar_rpy", [0.0; 3])?,
            radar_xyz: xyz("radar_xyz", [0.0; 3])?,
            radar_rpy: xyz("radar_rpy", [0.0; 3])?,
            lidar: flag("lidar", false)?,
            radar: flag("radar", false)?,
            obstacle: flag("obstacle", false)?,
            obstacle_x: number("obstacle_x", 15.5)?,
            obstacle_y: number("obstacle_y", 0.0)?,
            obstacle_model: text("obstacle_model", "")?,
            body_length: number("body_length", 2.0)?,
            ground_step: number("ground_step", 0.1)?,
            body_width: number("body_width", 1.0)?,
            rear_overhang: number("rear_overhang", 0.2)?,
            body_height: number("body_height", 1.5)?,
            seed: node.declare_parameter("seed").default(1).read_only()?,
            wheel_noise: number("wheel_noise", 0.0)?,
            wheel_slip: number("wheel_slip", 0.0)?,
            sensor_noise: text("sensor_noise", "plain")?,
            imu_model: node::IMU_MODEL_KEYS
                .iter()
                .map(|&key| Ok((key, number(&format!("imu_model.{key}"), 0.0)?)))
                .collect::<Result<_>>()?,
            imu_mount_error_xyz: xyz("imu_mount_error_xyz", [0.0; 3])?,
            imu_mount_error_rpy: xyz("imu_mount_error_rpy", [0.0; 3])?,
            imu_rate: number("imu_rate", 200.0)?,
            imu_seed: node.declare_parameter("imu_seed").default(11).read_only()?,
            gps_model: node::GPS_MODEL_KEYS
                .iter()
                .map(|&(key, _)| {
                    Ok((
                        key,
                        number(&format!("gps_model.{key}"), node::gps_unset(key))?,
                    ))
                })
                .collect::<Result<_>>()?,
            gps_sky_elevations: node
                .declare_parameter("gps_model.sky_elevations")
                .default(Arc::from(Vec::<f64>::new().as_slice()))
                .read_only()?,
            gps_mount_error_xyz: xyz("gps_mount_error_xyz", [0.0; 3])?,
            gps_rate: number("gps_rate", 5.0)?,
            gps_seed: node.declare_parameter("gps_seed").default(12).read_only()?,
            gps_noise: flag("gps_noise", true)?,
            ray: [("lidar", 13), ("radar", 15)]
                .into_iter()
                .map(|(which, seed)| {
                    Ok((
                        which,
                        RayParams {
                            component: flag(&format!("{which}_component"), false)?,
                            rate: number(&format!("{which}_rate"), 10.0)?,
                            seed: node
                                .declare_parameter(format!("{which}_seed"))
                                .default(seed)
                                .read_only()?,
                            mount_error_xyz: xyz(&format!("{which}_mount_error_xyz"), [0.0; 3])?,
                            mount_error_rpy: xyz(&format!("{which}_mount_error_rpy"), [0.0; 3])?,
                        },
                    ))
                })
                .collect::<Result<_>>()?,
            sensor_model: ["lidar_model", "radar_model"]
                .iter()
                .flat_map(|prefix| {
                    node::RAY_MODEL_KEYS
                        .iter()
                        .map(move |(key, _)| format!("{prefix}.{key}"))
                })
                .chain(
                    node::WHEEL_MODEL_KEYS
                        .iter()
                        .map(|(key, _)| format!("wheels_model.{key}")),
                )
                .map(|name| Ok((name.clone(), number(&name, 0.0)?)))
                .collect::<Result<_>>()?,
            wheels_component: flag("wheels_component", false)?,
            wheels_seed: node
                .declare_parameter("wheels_seed")
                .default(14)
                .read_only()?,
            on_stands: flag("on_stands", false)?,
            speed_wheels: text("speed_wheels", "rear")?,
            step: number("step", 0.001)?,
            clock_hz: number("clock_hz", 1000.0)?,
            real_time_factor: number("real_time_factor", 1.0)?,
            threads: node.declare_parameter("threads").default(4).read_only()?,
            camera_lockstep: flag("camera_lockstep", false)?,
            camera_timeout: number("camera_timeout", 10.0)?,
        })
    }
}

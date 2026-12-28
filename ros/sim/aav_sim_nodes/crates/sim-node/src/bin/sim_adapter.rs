//! sim_adapter: Ravensim as the car, behind the same topics as the real one.
//!
//! The Python node's port (`aav_sim_models` sim_adapter.py, until 17 Dec). The car itself:
//! its actuators, wheels and odometry, as the spine is on the car. Each sensor has a node
//! of its own (sim_imu, sim_gps, sim_radar, sim_camera_relay, sim_lidar_relay).
//!
//! Subscribes  control/sim/actuator_cmd   ackermann_msgs/AckermannDriveStamped: ego's
//!                                        command, from the output mux (not with spine or
//!                                        esp32)
//!             vehicle/sim/spine_outputs  aav_interfaces/SpineOutputs, only with spine:
//!                                        spine_sim's throttle, brake, gear and steering
//!             vehicle/sim/esp32_outputs  aav_interfaces/SpineOutputs, only with esp32: the
//!                                        same from sim_esp32
//!             vehicle/sim/odom           nav_msgs/Odometry (Ravensim's car)
//!             joint_states               sensor_msgs/JointState (the wheels' spin)
//!             vehicle/sim/jacks          std_msgs/Bool, latched: true while Ravensim's car
//!                                        is on stands
//! Publishes   vehicle/sim/cmd_vel        geometry_msgs/Twist, at rate_hz: the actuator
//!                                        model's speed and turn rate, for Ravensim
//!             vehicle/odom               nav_msgs/Odometry, twist only (not with spine)
//!             vehicle/status             aav_interfaces/VehicleStatus (mode COMPUTER,
//!                                        armed; not with spine)
//!             vehicle/steering           aav_interfaces/ActuatorState: asked, the model's;
//!                                        with spine on vehicle/sim/steering, for spine_sim
//!             vehicle/throttle, vehicle/brake  aav_interfaces/ActuatorState (NaN with the
//!                                        model off; neither with spine)
//!             vehicle/wheels             aav_interfaces/WheelSpeeds: each wheel's spin x
//!                                        its radius; with spine on vehicle/sim/wheels
//!             safety/stands              std_msgs/Bool, 10 Hz while the car is on its stands:
//!                                        true, as the hardware's interlock beats (20 Dec:
//!                                        the sensor watchdog pauses the wheels' cross
//!                                        check by it, as on the car); nothing on the
//!                                        ground, nor with source stands (the stands model's
//!                                        own beat, stands_check.py)
//!             system/source              aav_interfaces/DataSource, latched, once: all of
//!                                        the above and Ravensim's sensors are SIM (STANDS
//!                                        with source stands)
//! Parameters  wheelbase (1.57 m), odometry (exact; car: the front wheels, no sign and
//!             no turn rate, as today's car), speed_variance (0.01), wheel_radius (0.15 m),
//!             cmd_timeout (0.2 s: then speed 0, as the spine's watchdog), rate_hz (50),
//!             actuators ('': "throttle_lag=0.3,drag=0.2", the car's own numbers over
//!             vehicle.yaml's), lag_scale (1.0), spine (false), esp32 (false),
//!             actuator_model (true; false: the old car, Gazebo's limits and an instant
//!             steer), speed_loop (default, smooth, lqi or firm), free_wheel_mass (20 kg,
//!             a guess: the car on stands), payload (0 kg, live), adaptive_brake (false,
//!             live), source (sim or stands), rendered, cameras (= rendered), radar, lidar
//!             (what /system/source announces), fault.odom (ok, stop, freeze, nan: live),
//!             fault.steer (ok, stuck), fault.throttle (ok, stuck), fault.brake (ok, weak,
//!             dead): live, the actuator model only
//! No services, no calls.
//!
//! The actuator model (sim-parts' `car`): a stand-in for the spine's speed loop turns ego's
//! speed into throttle and brake, and car-model turns those and the steering angle into
//! what the car does, with vehicle.yaml's `actuators:` numbers. Ravensim follows the
//! model's speed and turn rate. With spine or esp32 the firmware's outputs drive the
//! actuators directly; a firmware silent for cmd_timeout leaves full brake.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_adapter/health (DiagnosticArray, 1 Hz).

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{anyhow, bail, Result};
use car_timer::CarTime;
use rclrs::*;
use ros_env::aav_interfaces::msg::{ActuatorState, SpineOutputs, VehicleStatus, WheelSpeeds};
use ros_env::ackermann_msgs::msg::AckermannDriveStamped;
use ros_env::geometry_msgs::msg::Twist;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::JointState;
use ros_env::std_msgs::msg::Bool;
use sim_node::{announce, now_stamp, seconds, shared, spin, FaultParam, Source};
use sim_parts::adaptive_brake::BrakeLimits;
use sim_parts::car::{
    adaptive_brake, brake_limits, check_free_wheel_mass, free_wheels, ground_speeds, lags_scaled,
    overridden, turn_rate, twist_covariance, Actuators, Ideal, State, FREE_WHEEL_MASS,
    SILENT_SPINE,
};
use sim_parts::car_model::{ActuatorConfig, SpeedLoopProfile};
use sim_parts::fault::{
    Actuator, ActuatorFaults, ActuatorMode, Change, Fault, Mode, Pedals, Sensor,
};
use sim_parts::odometry::{self, front_wheels};
use sim_parts::sources::{simulated, World};
use watch_rclrs::Watch;

/// The car between the commands and Ravensim.
enum Model {
    /// The actuator model.
    Actuators(Box<Actuators>),
    /// No model: Gazebo's old limits and an instant steer.
    Ideal(Ideal),
}

/// The last command: ego's speed and angle, or a firmware's pedals and steering target.
#[derive(Clone, Copy)]
enum Cmd {
    Ego { speed: f64, steer: f64 },
    Firmware { pedals: Pedals, steer: f64 },
}

/// The payload, the adaptive brake and the stands, as last applied to the model.
#[derive(Clone, Copy, PartialEq)]
struct Load {
    payload: f64,
    adaptive: bool,
    on_stands: bool,
}

struct Car {
    model: Model,
    /// vehicle.yaml's numbers, with `actuators` and `lag_scale`: the empty car on the ground.
    config: ActuatorConfig,
    limits: BrakeLimits,
    free_wheel_mass: f64,
    load: Load,
    on_stands: bool,
    cmd: Option<(Cmd, f64)>,
    last_tick: Option<f64>,
    state: Option<State>,
    faults: ActuatorFaults,
    fault_modes: [ActuatorMode; 3],
}

impl Car {
    /// The wheels' angle (rad), and the way the car was last told to go (+ forward), which
    /// is all the sign the real car's wheel sensors have.
    fn wheels_told(&self) -> (f64, f64) {
        let steering = self.state.as_ref().map_or(0.0, |s| s.steering);
        let told = match self.cmd {
            Some((Cmd::Ego { speed, .. }, _)) => speed,
            Some((Cmd::Firmware { pedals, .. }, _)) if pedals.reverse => -1.0,
            _ => 1.0,
        };
        (steering, told)
    }

    /// Put `load` on the modelled car: its payload, free wheels on stands, the adaptive
    /// brake on or off. Returns what to log.
    fn set_load(&mut self, load: Load) -> Option<String> {
        self.load = load;
        let Model::Actuators(model) = &mut self.model else {
            return None;
        };
        model.cfg = ActuatorConfig {
            payload: load.payload,
            ..self.config
        };
        if load.on_stands {
            // Off the ground the wheels carry neither the car nor what is aboard.
            model.cfg = free_wheels(model.cfg, self.free_wheel_mass);
        }
        if !load.adaptive {
            model.brake_loop = None;
        } else if model.brake_loop.is_none() {
            // It expects the empty car: the load is what it finds out.
            model.brake_loop = Some(adaptive_brake(&self.config, self.limits));
        }
        Some(if load.on_stands {
            format!(
                "ON STANDS: free wheels, {} kg to move (a guess), so the motor and brake \
                 answer {:.1} times faster",
                self.free_wheel_mass,
                model.cfg.share()
            )
        } else {
            format!(
                "{} kg aboard (its brakes and motor at {:.0} % of the empty car's); the \
                 adaptive brake {}",
                load.payload,
                100.0 * model.cfg.share(),
                if load.adaptive { "on" } else { "off" }
            )
        })
    }
}

/// aav_description's vehicle.yaml, found on AMENT_PREFIX_PATH (as ament_index does).
fn vehicle_yaml() -> Result<PathBuf> {
    std::env::var("AMENT_PREFIX_PATH")
        .unwrap_or_default()
        .split(':')
        .map(|prefix| PathBuf::from(prefix).join("share/aav_description/config/vehicle.yaml"))
        .find(|p| p.is_file())
        .ok_or_else(|| anyhow!("aav_description's vehicle.yaml is not on AMENT_PREFIX_PATH"))
}

/// A `payload` value: kg, a whole number or not.
fn kg(value: &ParameterValue) -> Result<f64, String> {
    match value {
        ParameterValue::Double(v) => Ok(*v),
        ParameterValue::Integer(v) => Ok(*v as f64),
        other => Err(format!("payload is kg, a number, not {other:?}")),
    }
}

fn nan_odom(msg: &mut Odometry, _: Change) {
    msg.twist.twist.linear.x = f64::NAN;
    msg.twist.twist.angular.z = f64::NAN;
}

fn nan_wheels(msg: &mut WheelSpeeds, _: Change) {
    msg.front_left = f32::NAN;
    msg.front_right = f32::NAN;
    msg.rear_left = f32::NAN;
    msg.rear_right = f32::NAN;
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("sim_adapter")?;
    let watch = Watch::new(&node)?;
    let logger = node.logger().clone();
    let number = |name: &str, default: f64| -> Result<f64> {
        let p: ReadOnlyParameter<f64> =
            node.declare_parameter(name).default(default).read_only()?;
        Ok(p.get())
    };
    let flag = |name: &str, default: bool| -> Result<bool> {
        let p: ReadOnlyParameter<bool> =
            node.declare_parameter(name).default(default).read_only()?;
        Ok(p.get())
    };
    let text = |name: &str, default: &str| -> Result<Arc<str>> {
        let p: ReadOnlyParameter<Arc<str>> = node
            .declare_parameter(name)
            .default(default.into())
            .read_only()?;
        Ok(p.get())
    };
    let wheelbase = number("wheelbase", 1.57)?;
    let speed_variance = number("speed_variance", 0.01)?;
    let odometry: odometry::Odometry = text("odometry", "exact")?
        .parse()
        .map_err(anyhow::Error::msg)?;
    let lidar = flag("lidar", false)?;
    let wheel_radius = number("wheel_radius", 0.15)?;
    let cmd_timeout = number("cmd_timeout", 0.2)?;
    let rate = number("rate_hz", 50.0)?;
    if rate.is_nan() || rate <= 0.0 {
        bail!("rate_hz must be above 0, not {rate}");
    }
    let yaml = vehicle_yaml()?;
    let mut config =
        ActuatorConfig::from_vehicle_yaml(&yaml).map_err(|e| anyhow!("{}: {e}", yaml.display()))?;
    let own = text("actuators", "")?;
    if !own.is_empty() {
        config = overridden(config, &own).map_err(anyhow::Error::msg)?;
        log_warn!(
            &logger,
            "the car's own actuator numbers (actuators): {own}; the drivers still read vehicle.yaml"
        );
    }
    let lag_scale = number("lag_scale", 1.0)?;
    config = lags_scaled(config, lag_scale).map_err(anyhow::Error::msg)?;
    if (lag_scale - 1.0).abs() > f64::EPSILON {
        log_warn!(
            &logger,
            "the actuators' lags x{lag_scale} (lag_scale): a car slower than vehicle.yaml says"
        );
    }
    let spine = flag("spine", false)?;
    let esp32 = flag("esp32", false)?;
    if spine && esp32 {
        bail!("spine and esp32 are two backends: pick one");
    }
    // Driven by a firmware's outputs (spine_sim's or sim_esp32's), not ego's speed.
    let outputs = spine || esp32;
    let modelled = flag("actuator_model", true)?;
    if outputs && !modelled {
        bail!("spine:=true and esp32:=true drive the actuator model: actuator_model must be true");
    }
    let profile_name = text("speed_loop", "default")?;
    let free_wheel_mass = number("free_wheel_mass", FREE_WHEEL_MASS)?;
    check_free_wheel_mass(free_wheel_mass).map_err(anyhow::Error::msg)?;
    let limits = brake_limits(&yaml).map_err(anyhow::Error::msg)?;
    let model = if modelled {
        let profile: SpeedLoopProfile = profile_name
            .parse()
            .map_err(|e| anyhow!("speed_loop:={profile_name}: {e}"))?;
        log_info!(
            &logger,
            "the actuator model, from vehicle.yaml: {config:?}; speed loop: {profile_name}"
        );
        Model::Actuators(Box::new(Actuators::new(config, profile)))
    } else {
        log_info!(
            &logger,
            "no actuator model: Ravensim's old limits, an instant steer"
        );
        Model::Ideal(Ideal::new(config.max_steering))
    };

    let (source, _source_p) = Source::declare(
        &node,
        "sim",
        &[("sim", Source::Sim), ("stands", Source::Stands)],
    )?;
    let rendered = flag("rendered", false)?;
    // Our own simulator renders the lidar and radar; aav_sim_cameras draws the cameras.
    let cameras = flag("cameras", rendered)?;
    let radar = flag("radar", false)?;
    let _announced = announce(
        &node,
        "system/source",
        source,
        &simulated(World {
            rendered,
            lidar,
            radar,
            vehicle: !spine,
            cameras,
        }),
    )?;

    // The wheels' fault on purpose: one parameter, two streams (odom, wheels).
    let odom_fault = shared(FaultParam::<Odometry>::declare(&node, Sensor::Odom)?);
    let wheels_fault = shared(Fault::<WheelSpeeds>::new(Sensor::Odom));
    // The actuators' faults on purpose: between the speed loop and the car.
    let actuator_params = Actuator::ALL
        .into_iter()
        .map(|actuator| {
            node.declare_parameter::<Arc<str>>(format!("fault.{}", actuator.name()).as_str())
                .default("ok".into())
                .validate(move |v: &Arc<str>| {
                    let mode = actuator.check(v)?;
                    if mode != ActuatorMode::Ok && !modelled {
                        return Err(
                            "actuator faults need the actuator model (actuator_model:=true)".into(),
                        );
                    }
                    Ok(())
                })
                .mandatory()
        })
        .collect::<Result<Vec<_>, _>>()?;
    // Whole numbers too: `ros2 param set /sim_adapter payload 90`.
    let payload: MandatoryParameter<ParameterValue> = node
        .declare_parameter("payload")
        .default(ParameterValue::Double(0.0))
        .validate(move |v: &ParameterValue| {
            let kg = kg(v)?;
            if kg != 0.0 && !modelled {
                return Err(
                    "payload and adaptive_brake need the actuator model (actuator_model:=true)"
                        .into(),
                );
            }
            if !(0.0..=1000.0).contains(&kg) {
                return Err(format!("payload must be 0 to 1000 kg, not {kg}"));
            }
            Ok(())
        })
        .mandatory()?;
    let adaptive: MandatoryParameter<bool> = node
        .declare_parameter("adaptive_brake")
        .default(false)
        .validate(move |on: &bool| {
            if *on && !modelled {
                return Err(
                    "payload and adaptive_brake need the actuator model (actuator_model:=true)"
                        .into(),
                );
            }
            if *on && outputs {
                return Err(
                    "adaptive_brake is the speed loop's: with spine or esp32 the \
                            firmware decides the brake"
                        .into(),
                );
            }
            Ok(())
        })
        .mandatory()?;

    let car = shared(Car {
        model,
        config,
        limits,
        free_wheel_mass,
        load: Load {
            payload: f64::NAN,
            adaptive: false,
            on_stands: false,
        },
        on_stands: false,
        cmd: None,
        last_tick: None,
        state: None,
        faults: ActuatorFaults::default(),
        fault_modes: [ActuatorMode::Ok; 3],
    });
    let load_now = move |on_stands: bool| Load {
        payload: kg(&payload.get()).unwrap_or(0.0),
        adaptive: adaptive.get(),
        on_stands,
    };
    if let Ok(mut c) = car.lock() {
        if let Some(said) = c.set_load(load_now(false)) {
            log_info!(&logger, "{said}");
        }
    }

    let now = {
        let node = node.clone();
        move || node.get_clock().now().nsec as f64 * 1e-9
    };

    let cmd_pub = node.create_publisher::<Twist>("vehicle/sim/cmd_vel")?;
    let wheels_pub = node.create_publisher::<WheelSpeeds>(if spine {
        "vehicle/sim/wheels"
    } else {
        "vehicle/wheels"
    })?;
    let steering_pub = node.create_publisher::<ActuatorState>(if spine {
        "vehicle/sim/steering"
    } else {
        "vehicle/steering"
    })?;
    let pedal_pubs = if spine {
        None
    } else {
        Some((
            node.create_publisher::<ActuatorState>("vehicle/throttle")?,
            node.create_publisher::<ActuatorState>("vehicle/brake")?,
        ))
    };
    let odom_pubs = if spine {
        None
    } else {
        Some((
            node.create_publisher::<Odometry>("vehicle/odom")?,
            node.create_publisher::<VehicleStatus>("vehicle/status")?,
        ))
    };

    let _cmd_sub = if outputs {
        let topic = if spine {
            log_info!(
                &logger,
                "the spine in the loop: spine_sim drives the actuator model"
            );
            "vehicle/sim/spine_outputs"
        } else {
            log_info!(
                &logger,
                "today's ESP32 in the loop: sim_esp32 drives the actuator model"
            );
            "vehicle/sim/esp32_outputs"
        };
        let (car, now) = (car.clone(), now.clone());
        let sub = node.create_subscription(
            topic,
            watch.sub(topic, move |msg: SpineOutputs| {
                if let Ok(mut c) = car.lock() {
                    let pedals = Pedals {
                        throttle: f64::from(msg.throttle),
                        brake: f64::from(msg.brake),
                        reverse: msg.reverse,
                    };
                    c.cmd = Some((
                        Cmd::Firmware {
                            pedals,
                            steer: f64::from(msg.steering),
                        },
                        now(),
                    ));
                }
            }),
        )?;
        (Some(sub), None)
    } else {
        let (car, now) = (car.clone(), now.clone());
        let sub = node.create_subscription(
            "control/sim/actuator_cmd",
            watch.sub(
                "control/sim/actuator_cmd",
                move |msg: AckermannDriveStamped| {
                    if let Ok(mut c) = car.lock() {
                        let cmd = Cmd::Ego {
                            speed: f64::from(msg.drive.speed),
                            steer: f64::from(msg.drive.steering_angle),
                        };
                        c.cmd = Some((cmd, now()));
                    }
                },
            ),
        )?;
        (None, Some(sub))
    };

    let ticking = node.clone();
    let tick_car = car.clone();
    let tick_logger = logger.clone();
    let _timer = node.create_timer_repeating(
        Duration::from_secs_f64(1.0 / rate).car_time(&node),
        watch.timer("publish", Duration::from_secs_f64(1.0 / rate), move || {
            let t = now();
            let Ok(mut c) = tick_car.lock() else { return };
            // The live parameters: the actuators' faults, the load.
            for (i, (actuator, param)) in Actuator::ALL.iter().zip(&actuator_params).enumerate() {
                let Ok(mode) = actuator.check(&param.get()) else {
                    continue;
                };
                if mode != c.fault_modes[i] {
                    c.fault_modes[i] = mode;
                    c.faults.switch(*actuator, mode);
                    if mode == ActuatorMode::Ok {
                        log_info!(&tick_logger, "fault cleared: {} ok", actuator.name());
                    } else {
                        log_warn!(
                            &tick_logger,
                            "FAULT ON PURPOSE: {} {}",
                            actuator.name(),
                            mode.name()
                        );
                    }
                }
            }
            let load = load_now(c.on_stands);
            if load != c.load {
                if let Some(said) = c.set_load(load) {
                    if load.on_stands {
                        log_warn!(&tick_logger, "{said}");
                    } else {
                        log_info!(&tick_logger, "{said}");
                    }
                }
            }

            let before = c.last_tick.replace(t);
            let Some(before) = before else { return };
            let dt = t - before;
            if dt <= 0.0 {
                return; // the clock stood still, or went back (a reset)
            }
            let dt = dt.min(0.1); // a stall: don't jump
            let fresh = c.cmd.is_some_and(|(_, at)| t - at <= cmd_timeout);
            let car = &mut *c;
            let stepped = match (&mut car.model, car.cmd.map(|(cmd, _)| cmd)) {
                (Model::Actuators(model), Some(Cmd::Firmware { pedals, steer })) => {
                    // The firmware decided these: straight to the actuators.
                    let asked = if fresh { pedals } else { SILENT_SPINE };
                    let (given, given_steer) = car.faults.apply(asked, steer);
                    model.drive(given, given_steer, dt).map(|s| State {
                        steer_command: steer,
                        ..s
                    })
                }
                (Model::Actuators(model), _) if outputs => {
                    // No outputs yet: a silent firmware.
                    let (given, steer) = car.faults.apply(SILENT_SPINE, 0.0);
                    model.drive(given, steer, dt).map(|s| State {
                        steer_command: 0.0,
                        ..s
                    })
                }
                (model, cmd) => {
                    let (speed, steer) = match cmd {
                        Some(Cmd::Ego { speed, steer }) => (if fresh { speed } else { 0.0 }, steer),
                        _ => (0.0, 0.0),
                    };
                    match model {
                        Model::Actuators(m) => m.step(speed, steer, dt, &mut car.faults),
                        Model::Ideal(m) => m.step(speed, steer, dt),
                    }
                }
            };
            let s = match stepped {
                Ok(s) => s,
                Err(e) => {
                    log_warn!(&tick_logger, "the actuator model: {e}");
                    return;
                }
            };
            car.state = Some(s);
            drop(c);

            let mut out = Twist::default();
            out.linear.x = s.speed;
            out.angular.z = turn_rate(s.speed, s.steering, wheelbase);
            let stamp = now_stamp(&ticking);
            let actuator = |command: f64, measured: f64| {
                let mut a = ActuatorState {
                    command: command as f32,
                    measured: measured as f32,
                    ..ActuatorState::default()
                };
                a.header.stamp = stamp.clone();
                a.header.frame_id = "base_link".into();
                a
            };
            let mut sent = cmd_pub.publish(out);
            sent = sent.and(steering_pub.publish(actuator(s.steer_command, s.steering)));
            if let Some((throttle_pub, brake_pub)) = &pedal_pubs {
                sent = sent.and(throttle_pub.publish(actuator(s.throttle_command, s.throttle)));
                sent = sent.and(brake_pub.publish(actuator(s.brake_command, s.brake)));
            }
            if let Err(e) = sent {
                log_warn!(&tick_logger, "the car's commands: {e}");
            }
        }),
    )?;

    let joint_fault = odom_fault.clone();
    let joint_logger = logger.clone();
    let _joints = node.create_subscription(
        "joint_states",
        watch.sub("joint_states", move |msg: JointState| {
            let [fl, fr, rl, rr] = ground_speeds(&msg.name, &msg.velocity, wheel_radius);
            let mut w = WheelSpeeds {
                front_left: fl as f32,
                front_right: fr as f32,
                rear_left: rl as f32,
                rear_right: rr as f32,
                direction_measured: true,
                ..WheelSpeeds::default()
            };
            w.header.stamp = msg.header.stamp.clone();
            w.header.frame_id = "base_link".into();
            // The odometry's parameter sets both streams.
            let mode = joint_fault.lock().map_or(Mode::Ok, |mut f| f.mode());
            let Ok(mut fault) = wheels_fault.lock() else {
                return;
            };
            if fault.mode() != mode {
                let _ = fault.switch(mode);
            }
            let stamp = msg.header.stamp.clone();
            if let Some(mut out) = fault.apply(w, seconds(&stamp), nan_wheels) {
                out.header.stamp = stamp; // a frozen sensor still looks alive
                if let Err(e) = wheels_pub.publish(out) {
                    log_warn!(&joint_logger, "the wheels: {e}");
                }
            }
        }),
    )?;

    let odom_car = car.clone();
    let odom_logger = logger.clone();
    let _odom = node.create_subscription(
        "vehicle/sim/odom",
        watch.sub("vehicle/sim/odom", move |msg: Odometry| {
            // With spine, spine_bridge has the car's odometry and status.
            let Some((odom_pub, status_pub)) = &odom_pubs else {
                return;
            };
            let stamp = msg.header.stamp.clone();
            let mut speed = msg.twist.twist.linear.x;
            let mut turn = msg.twist.twist.angular.z;
            let mut covariance = twist_covariance(speed, speed_variance);
            if odometry == odometry::Odometry::Car {
                let (steering, told) = odom_car.lock().map_or((0.0, 0.0), |c| c.wheels_told());
                speed = front_wheels(speed, steering, told);
                turn = 0.0;
                covariance = twist_covariance(speed, speed_variance);
                covariance[35] = odometry::NO_TURN_RATE;
            }
            let mut odom = Odometry {
                header: msg.header.clone(),
                child_frame_id: "base_link".into(),
                ..Odometry::default()
            };
            odom.header.frame_id = "odom".into();
            odom.twist.twist.linear.x = speed;
            odom.twist.twist.angular.z = turn;
            // Wheels that read nothing: the car stands, exactly.
            odom.twist.covariance = covariance;
            for i in [0, 7, 14, 21, 28, 35] {
                odom.pose.covariance[i] = 1e3;
            }
            let faulty = odom_fault
                .lock()
                .ok()
                .and_then(|mut f| f.apply(odom, seconds(&stamp), nan_odom));
            let mut sent = Ok(());
            if let Some(mut out) = faulty {
                out.header.stamp = stamp.clone();
                sent = odom_pub.publish(out);
            }

            let mut s = VehicleStatus {
                mode: VehicleStatus::MODE_COMPUTER,
                armed: true,
                speed: speed as f32,
                ..VehicleStatus::default()
            };
            s.header.stamp = stamp;
            s.header.frame_id = "base_link".into();
            if let Some(m) = odom_car.lock().ok().and_then(|c| c.state) {
                s.steering_angle = m.steering as f32;
                // The model's levels; with the model off there are none (NaN): say 0.
                let level = |v: f64| if v.is_finite() { v as f32 } else { 0.0 };
                s.throttle = level(m.throttle);
                s.brake = level(m.brake);
            }
            if let Err(e) = sent.and(status_pub.publish(s)) {
                log_warn!(&odom_logger, "the odometry: {e}");
            }
        }),
    )?;

    let jacks_car = car.clone();
    let _jacks = node.create_subscription(
        "vehicle/sim/jacks"
            .keep_last(1)
            .reliable()
            .transient_local(),
        watch.sub("vehicle/sim/jacks", move |msg: Bool| {
            // Applied at the next tick, with the payload.
            if let Ok(mut c) = jacks_car.lock() {
                c.on_stands = msg.data;
            }
        }),
    )?;

    // The stands interlock, as the hardware beats it: true at 10 Hz while on stands.
    let stands_pub = (source == Source::Sim)
        .then(|| node.create_publisher::<Bool>("safety/stands"))
        .transpose()?;
    let stands_car = car.clone();
    let stands_logger = logger.clone();
    let _stands = node.create_timer_repeating(
        Duration::from_millis(100).car_time(&node),
        watch.timer("stands", Duration::from_millis(100), move || {
            let on = stands_car.lock().is_ok_and(|c| c.on_stands);
            if let (true, Some(p)) = (on, &stands_pub) {
                if let Err(e) = p.publish(Bool { data: true }) {
                    log_warn!(&stands_logger, "the stands: {e}");
                }
            }
        }),
    )?;

    spin(executor)
}

//! What Ravensim's car and sensor nodes do, with no ROS (`aav_sim_nodes`' logic).
//!
//! Each of Ravensim's sensors has a node of its own, as each sensor on the car has its own
//! driver: one process each, so a slow one can't make another late (Ben, 22 Oct). The
//! nodes are `sim-node`'s binaries; their rules are here, with their tests.
//!
//! | Module | Holds | Was (Python, until 17 Dec) |
//! |---|---|---|
//! | [`fault`] | the sensors' faults on purpose ([`fault::Fault`]) and the actuators' ([`fault::ActuatorFaults`]) | `aav_sim_models/faults.py` |
//! | [`radar`] | the simulator's radar cloud as the TI radar's | `radar.py` |
//! | [`gps`] | the receiver's velocity, its covariance, its fix | `gps.py` |
//! | [`imu`] | `sim_imu`'s covariances (a sensor model file's too), the acceleration from the odometry | `imu.py`, `aav_description/sensor_models.py` (the IMU's half) |
//! | [`sources`] | what `/system/source` announces | `sources.py` |
//! | [`car`] | `sim_adapter`'s car: the actuator model (`Actuators`, `Ideal`), the overrides, free wheels, the wheels, the odometry's covariance | `sim_adapter.py`, `jacks.py`, `wheels.py`, `actuator_overrides.py`, `car_model.py`'s `Actuators` |
//! | [`odometry`] | the real car's wheel odometry: the front wheels, no sign, no turn rate | new (26 Dec) |
//! | [`real`] | a real lidar and camera on a virtual car: the box in front, what it hides, the picture through the car's lens | new (28 Dec) |
//! | [`battery`] | the bench's battery: a steady drain | `aav_bench/models.py` `battery_voltage` |
//!
//! Units: m, m/s, rad, s.
#![warn(missing_docs, clippy::must_use_candidate)]

pub mod battery;
pub mod car;
pub mod fault;
pub mod gps;
pub mod imu;
pub mod odometry;
pub mod radar;
pub mod real;
pub mod sources;

pub use adaptive_brake;
pub use car_model;
pub use sim_core::noise::Noise;

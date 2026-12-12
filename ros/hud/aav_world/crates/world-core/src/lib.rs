//! The world sim's logic (`docs/designs/2026-12-03_digital-twin.md`, section 6), with no ROS
//! and no Bevy, so `cargo test -p world-core` runs on any laptop.
//!
//! | Module | Holds |
//! |---|---|
//! | [`cars`] | the registry: a car is found only by its `/system/car`; the domain rule |
//! | [`colour`] | a car's colour, `#e6194b`, as RGB |
//! | [`guard`] | what the world sim may make in each domain: nothing written into the real car's |
//! | [`others`] | the other cars' bodies: spawn once, place at 10 Hz in every other virtual car; never into a real car |
//! | [`pose`] | a car's pose, extrapolated from its last two to now |
//! | [`sky`] | one sky for every virtual car: the shared GPS drift's numbers (`sky.yaml`) |

pub mod cars;
pub mod colour;
pub mod guard;
pub mod others;
pub mod pose;
pub mod sky;

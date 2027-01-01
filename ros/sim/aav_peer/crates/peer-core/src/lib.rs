//! The peer-to-peer world's logic, with no ROS (`docs/designs/2026-12-14_p2p-world.md`).
//!
//! | Module | Holds |
//! |---|---|
//! | [`body`] | a body (kind, shape, size, where and how it moves), one peer's message, moving a body to now |
//! | [`map_id`] | whether two peers' maps agree: the same datum a must, another hash a warning |
//! | [`clock`] | the clock check both ways: a round trip carried in `PeerInfo` |
//! | [`table`] | every other peer's bodies: accept, refuse, move to now, hold, drop, the limits |
//! | [`link`] | the world link's own side: the car's body from its pose, a virtual car's wall stamp, its pace |
//! | [`placing`] | others' bodies into a virtual car's Ravensim: spawn, place (with the twist), delete |
//! | [`things`] | virtual things into a car: on/off, who is let in, the scan; they only add caution |
//! | [`hints`] | what others see, as warnings to show: degrees of trust, one hop on, fading |
//! | [`telling`] | what I tell the others I see, put on the shared map; what I show of what they told me |
//! | [`looking`] | a warning's place my own lidar sees past: it fades, and never goes |
//! | [`pads`] | which computer's controller drives this virtual car: the car picks |
//! | [`physics`] | one body's physics: the `BodyPhysics` trait, `Walker`, `Still` |

pub mod body;
pub mod clock;
pub mod hints;
pub mod link;
pub mod looking;
pub mod map_id;
pub mod pads;
pub mod physics;
pub mod placing;
pub mod table;
pub mod telling;
pub mod things;

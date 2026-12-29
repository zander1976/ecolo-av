//! The virtual drone's eyes and its landing, with no ROS.
//!
//! ```text
//! picture ─[tag]─▶ the marker's four corners ─┐
//! detector's boxes ─▶ a person's pixel ───────┤
//!                                             ▼
//!            [eye]: lens ─▶ mount ─▶ the drone's roll, pitch, yaw ─▶ the ground
//!                                             │ the marker from the drone, level
//!                                             ▼
//!                                        [landing] ─▶ a velocity for its autopilot
//! ```
//!
//! | Module | Does |
//! |---|---|
//! | [`eye`] | a pixel to a place on the ground, and how sure it is |
//! | [`tag`] | reads a printed AprilTag (tag36h11) in a grey picture |
//! | [`landing`] | over the marker, down only while it is in view, up again if it is lost |
//! | [`people`] | the detector's boxes as people standing on the map |
//! | [`draw`] | a picture of the marker as the camera would see it, for the tests |
//!
//! A virtual drone only. Nothing here knows of the car.

pub mod draw;
pub mod eye;
pub mod landing;
pub mod people;
pub mod tag;

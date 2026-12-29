//! The developer window's world, as a library (the digital twin, step 4): the 3D scene
//! ([`scene3d`]), the panels ([`panels`]), the chunks ([`chunks`]) and the feed ([`feed`]),
//! with the logic they draw from. The developer window (`dev_window`) and the world sim
//! (`aav_world`) both draw with it.
//!
//! Only `scene3d` and `panels` use Bevy and egui; the other modules are logic with their
//! own tests (`cargo test -p world-view`).
//!
//! Two features (the digital twin, step 8):
//!
//! | Feature | Holds | For |
//! |---|---|---|
//! | `desktop` (default) | every module below but [`view`] | the developer window, the world sim |
//! | `web` | [`view`] (the [`view::ViewFeed`] trait and what the views draw), [`stream`] (which chunks to fetch, nearest first, and which to cancel and drop), [`loading`] (the campus's load order and progress), [`panel`] (which window an instance draws, and its files), [`campus_map`] (the MAP view as the dash's bright campus map), [`line`] (the trajectory line: map-core's rule on the `ahead` frame) and [`lanes`]' text reader: no rclrs, no file reads, no `rayon`, no Bevy | the views in a browser (`aav_web_views`, wasm32) |
//!
//! Two more (the screens in the browser, step 4): `feed` ([`feed`] and what its news
//! carries: [`car_frames`], [`diagnostics`], [`events`], [`plots`], [`radar`]; no Bevy, for
//! feed-ros on `aav_web`) and `wire` (`feed` with serde on [`feed::Update`]: `aav_web`'s
//! `update` frame; builds for wasm32).
//!
//! Both: [`cells`] (the map's static cells: NDT's cubes, the dynamic ones, their meshes),
//! [`map_look`] (how a map view looks: 2D or 2.5D, north or car up, the blocks; no
//! egui) and [`map_marks`] (the north arrow, the scale bar, the buttons, the painter's
//! blocks: plain egui), so every map view draws them the same way.

#[cfg(feature = "web")]
pub mod campus_map;
#[cfg(feature = "feed")]
pub mod car_frames;
pub mod cells;
#[cfg(feature = "desktop")]
pub mod chunks;
#[cfg(feature = "feed")]
pub mod diagnostics;
#[cfg(feature = "feed")]
pub mod events;
#[cfg(feature = "feed")]
pub mod feed;
#[cfg(feature = "feed")]
pub mod hear;
pub mod lanes;
#[cfg(feature = "feed")]
pub mod lens;
#[cfg(feature = "web")]
pub mod line;
#[cfg(feature = "web")]
pub mod loading;
pub mod map_look;
#[cfg(any(feature = "desktop", feature = "web"))]
pub mod map_marks;
#[cfg(feature = "desktop")]
pub mod map_nav;
#[cfg(feature = "desktop")]
pub mod pages;
#[cfg(feature = "web")]
pub mod panel;
#[cfg(feature = "desktop")]
pub mod panels;
#[cfg(feature = "feed")]
pub mod plots;
#[cfg(feature = "desktop")]
pub mod pretend;
#[cfg(feature = "feed")]
pub mod radar;
#[cfg(feature = "feed")]
pub mod scene;
#[cfg(feature = "desktop")]
pub mod scene3d;
#[cfg(feature = "desktop")]
pub mod spot;
#[cfg(feature = "desktop")]
pub mod static3d;
#[cfg(feature = "web")]
pub mod stream;
#[cfg(feature = "web")]
pub mod view;

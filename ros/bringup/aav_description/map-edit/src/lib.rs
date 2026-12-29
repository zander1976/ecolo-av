//! The map editor's logic (TODO 251, phase E of `docs/testing-plan.md`): no ROS, no
//! window. The window is `map_edit` in `ros/view/aav_dev_window`; the page is
//! `docs/map-editor.md`.
//!
//! ```text
//!  <drive>/map/ ─▶ MapFolder::load ─▶ Editor ─ apply(Edit) / undo ─▶ save ─▶ <drive>/map-edit-1/
//!   (map-drive)     never changed       │                              new folder, edits.yaml,
//!                                       ▼                              chunks cut again
//!                         layers: HeightImage, grid_rgba, chunk_outlines
//! ```
//!
//! | Edit | Does |
//! |---|---|
//! | `Align` | moves the whole map (x, y, yaw) onto the street map; written into the YAML and the log |
//! | `Delete` | a box (turned or not) and a height band: NDT's points go, the 2D cells become unknown, free or stay |
//! | `Label`, `Relabel`, `Unlabel` | a box with a class: tree, building, parked car, pole, other |
//! | `Road` ([`RoadEdit`]) | a lane, a stop line, a sign or a crossing drawn, moved or deleted on a drive's map; the lane validator refuses a broken road |
//! | `LaneEdit` (`lanes`) | a tiles folder's lane layer: a line moved, a point dragged, a paint; saved into `chunks-<n+1>/` |
//! | Approve (`tiles::JoinView`) | a new `chunks-<n>` (a join or a lane save) checked: `approval.yaml`, the link moved to it; refused if it was made from another folder than the link names |
//!
//! Points never move silently: the map in memory stays as read, the move is one logged
//! edit, and the saved YAML says it (`placed: aligned_by_hand`, `edited:`).

pub mod editor;
pub mod folder;
pub mod geom;
pub mod labels;
pub mod lanes;
pub mod layers;
pub mod roads;
pub mod save;
pub mod tiles;

pub use editor::{CellFill, Edit, EditError, Editor, Effect};
pub use folder::{Cell, Grid2d, LoadError, MapFolder, Point3, TumPose};
pub use geom::{Align, HeightBand, Point, Region};
pub use labels::{Label, LabelClass, LabelSource, LabelsFile};
pub use lanes::{LaneEdit, LaneEditError, LaneEditor};
pub use layers::{chunk_outlines, grid_rgba, height_rgb, HeightImage};
/// The tiles crate, for the window (`map_tiles::Tiles`).
pub use map_tiles;
pub use roads::{Crossing, RoadEdit, Roads, Sign, SignKind};
pub use save::{check_by, edited_by, next_free, EditLog, SaveError, Saved, CHUNK_SIZE};
pub use tiles::{keys_to_open, stop_bar, JoinView, Made, Stroke, TileView};

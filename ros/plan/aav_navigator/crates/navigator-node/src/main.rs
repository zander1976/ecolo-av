//! navigator: our own navigator (Nav2's bt_navigator and waypoint_follower, in Rust).
//!
//! Actions     Nav2's own names, so it is a drop-in for bt_navigator and waypoint_follower:
//!             no goal sender needs to know which navigator runs.
//!             /navigate_to_pose           nav2_msgs/action/NavigateToPose: to one map pose
//!             /navigate_through_poses
//!                                         nav2_msgs/action/NavigateThroughPoses: one path
//!                                         through each pose
//!             /follow_waypoints
//!                                         nav2_msgs/action/FollowWaypoints: map poses,
//!                                         passed without stopping (waypoints: pass_through)
//!             /follow_gps_waypoints
//!                                         nav2_msgs/action/FollowGPSWaypoints: lat/lon,
//!                                         put on the map by navsat_transform's datum
//!                                         (navsat.yaml), then as follow_waypoints
//! Subscribes  /goal_pose                  geometry_msgs/PoseStamped (map): a to-pose goal
//!                                         from RViz, the map window, the dev window
//!             /tf                         tf2_msgs/TFMessage: map -> odom -> base_link;
//!                                         older than TRANSFORM_TIMEOUT: no car pose (no
//!                                         waypoint passed, no plan kept, no progress)
//!             /safety/estop/state         std_msgs/Bool; /safety/sensor_watchdog/state,
//!             /safety/geofence/state,     /safety/output_mux/state std_msgs/String: an
//!                                         e-stop or a latched fault (navigator's stops)
//!                                         ends every goal, so the car waits for a
//!                                         person's new one (23 Dec audit 1.2)
//!             /safety/stop_zone/state     nav2_msgs/CollisionMonitorState: while it says
//!                                         STOP, a failed attempt waits (held_wait), then
//!                                         backs up (where the car may reverse; TODO 26)
//!             /drivers/nav/costmap/local_raw
//!                                         nav2_msgs/Costmap (odom): what is behind the
//!                                         car, so a back up is never blind
//! Publishes   /drivers/nav/navigator/status
//!                                         diagnostic_msgs/DiagnosticStatus, 2 Hz and at
//!                                         each goal's end: the goal, the step, recoveries
//! Calls       the planner's ComputePathToPose and ComputePathThroughPoses
//!             (planner_action, planner_through_action), its IsPathValid twice a second
//!             while a path is kept (is_path_valid_service: planner_server's, or ours,
//!             aav_planner, where none runs), the follower's FollowPath
//!             (follow_action), the costmaps' ClearEntireCostmap (clear_local,
//!             clear_global: comma-separated lists), and with backup_action set,
//!             behavior_server's BackUp; without it (no behaviour server: all ours), the
//!             BackUp recovery is the follower's FollowPath on a straight line behind the
//!             car (the follower must reverse: the MPC with reversing:=true).
//!             Every call has a time limit (settings: plan_timeout, follow_timeout: the
//!             follower's silence, recovery_timeout): a server that dies mid-goal fails
//!             the goal; it never hangs it.
//! Parameters  settings (JSON: aav_description's vehicle.navigator_params), the action and
//!             service names above, navsat_file, map_frame, odom_frame, base_frame.
//!
//! navigation.launch.py navigator:=own starts it, in place of bt_navigator and
//! waypoint_follower. The maths is the `navigator` crate; this file only moves messages.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/navigator/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::{Context, CreateBasicExecutor};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    navigator_node::run(&mut executor)
}

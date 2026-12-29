# Retired features

Rows moved here, word for word, from [`docs/features.md`](../features.md) once the
feature was removed or archived (20 Nov), so the live table stays short. Each row says
when and why it went, and where its code and scores are kept.

## Perception

| Feature | Why | Who | Date | Status |
|---|---|---|---|---|
| Lane keeping (`aav_lane_geometry`) | Steers back to the lane's centre: on the bench, from 0.3 m off to within 5 cm. **Removed 19 Nov** (TODO 264; Ben: "drop there code all together"): lanes are perception, the costmap prices them, navigation drives. Git tag `save/lane-followers`; [its scores](lane-followers.md) | the 2025-26 team | 2026-10-10 | sim |
| [The lane follower in Rust](lane-followers.md) (`aav_lane_follower_rs` `control_interface`, `lane_follower_impl:=`), the default; the challengers pure pursuit and Stanley (`lane_follower:=`) | Ben, 19 Nov: "We also need to port the lane following code.or find a better version." Rust where possible. The 2025-26 PID and its five states ported as a drop-in: the Python's commands, status lines and states on 2,797 shared events (its logic moved, unchanged, into `lane_follow.py`). Beside it, two challengers on the camera's fitted lane centre, each steering from where the car will be after its lag (`vehicle.yaml`): pure pursuit with a speed-scaled look-ahead, and Stanley. `measure lane` now counts the steering's flips and the seconds with the lane lost. Scored, 3 runs each (TODO 262): the Rust PID as the Python; pure pursuit 2.4 cm RMS on Library Road against the PID's 3.9-4.1, 1 flip a minute against 187, but slower back from an offset, so the PID stays the default. **Removed 19 Nov** (TODO 264; Ben: "drop there code all together"): lanes are perception, the costmap prices them, navigation drives. Git tag `save/lane-followers`; [its scores](lane-followers.md) | Ben | 2026-11-19 | sim |

## Backends

| Feature | Why | Who | Date | Status |
|---|---|---|---|---|
| CARLA adapter (`aav_carla`, `pixi run carla-car`) | Realistic camera pictures, once the NVIDIA computer runs CARLA. Built and tested without a server; never run against one (no Mac version). **Dropped 17 Dec** (Ben): Ravensim draws the cameras; the campus OpenStreetMap download moved to `maps/osm/` (`pixi run get campus-osm`). Git tag `save/carla-2026-12-17`; [Lessons learned](lessons-learned.md) | Ben | 2026-10-15 | built |
| Gazebo backend (`aav_gazebo`) | The car in 3D with Ackermann steering, an IMU and GPS, to test Nav2 before the car. **Removed 16 Nov** (Ben: "lets do it"): Ravensim took its place; its nodes, worlds and sim models live on in `aav_sim_models` ([Gazebo, as it was](gazebo-as-it-was.md)) | Ben | 2026-10-09 | sim |

## HUD

| Feature | Why | Who | Date | Status |
|---|---|---|---|---|
| HUD back end (Flask, `hud_server`): **archived 25 Oct** to `archive/2026-27-flutter-hud/` | Kept the 2025-26 touchscreen working, on our topics, until the raylib HUD replaced it (Q29) | the 2025-26 team, ported by Ben | 2026-10-10 | sim |
| Flutter HUD app: e-stop button, Cancel, camera: **archived 25 Oct** to `archive/2026-27-flutter-hud/` | The app could never reach its back end; then its e-stop stopped the bench car in 0.3 s | the 2025-26 team, changed by Ben | 2026-10-11 | sim |

## Tools

| Feature | Why | Who | Date | Status |
|---|---|---|---|---|
| [Watch from a laptop](foxglove-as-it-was.md) (Foxglove and Lichtblick) | One bridge and four layouts to watch any profile from a laptop. **Removed 28 Nov** (Ben: "Remove it"; the developer window took its plots and timeline; tag `save/rviz-foxglove-2026-11-28`); **dropped for good 17 Dec** (Ben), tag `save/foxglove-2026-12-17`; [Lessons learned](lessons-learned.md) | Ben | 2026-10-24 | sim |
| [Cockpit layout](foxglove-as-it-was.md#cockpit) and Gazebo's chase camera | Every driving detail on one screen, like Foxglove's nuScenes demo, so one window replaces Gazebo's, RViz and the HUD while we try the algorithms. **Removed 28 Nov** (Ben: "Remove it"; the developer window took its plots and timeline) | Ben | 2026-11-01 | sim |
| [Drive screen](foxglove-as-it-was.md#cockpit): the cockpit with the localizers and the algorithms table (`aav_run_info`, `/system/algorithms`) | Ben, 3 Nov: one screen for driving (Gazebo, Nav2, the cubes), one for the hardware, "just the stuff we control"; the cockpit now also shows each localizer and which algorithms the run uses. **Removed 28 Nov** (Ben: "Remove it"; the developer window took its plots and timeline) | Ben | 2026-11-03 | sim |

## Navigation

| Feature | Why | Who | Date | Status |
|---|---|---|---|---|
| [Diffusion planner](trials-log.md#diffusion-2-nov-a-model-draws-the-lattice-guards) (`planner:=diffusion`, `aav_diffusion_planner`; the `diffusion` Pixi task's `data`, `train`) | Ben, 1-2 Nov: "Is this using a model to make this happen. Can we do it", then "I want that in" (in 0.2). A small flow-matching model, trained on the lattice's and Hybrid-A*'s paths, draws 16 routes; a guard (G1-G8: collisions, turns, heading, reversing, length) checks them, and the lattice's route is the fallback when none passes or the model is late (simplex). Off by default. Ben, 7 Nov: "We want diffusion": on the car in 0.3 only as a trial, `diffusion_trial:=true`, at 0.5 m/s at most (refused without the switch or faster), the guard and every lock as always; each gear's run smoothed on its own (the U-turn); TensorRT, FP16 and `measure diffusion` for the Orin. Gazebo, 2 Nov: every leg, 63 % of routes from the model. Ben, 19 Nov (TODO 243): its model from Rust, `diffusion_impl:=rust` (`aav_diffusion_rs`), Core ML whole, 9.7 ms a plan; the node read no costmap from ours (QoS), fixed. 2 Dec league: every leg, sway 0.020 lot / 0.081 University against the base's 0.021 / 0.057: it never beat the base. Removed 13 Dec, tag `save/diffusion-2026-12-13`; **dropped for good 17 Dec** (Ben), tag `save/diffusion-2026-12-17`; [Lessons learned](lessons-learned.md) | Ben | 2026-11-19 | built |
| [Passing with a jerk limit](../../ros/plan/aav_planner/README.md) (`aav_planner` `jerk_pass.rs`, `lane_pass_shape:=jerk`; the league's path option `lane_jerk`) | TODO 214: Apollo's piecewise-jerk path and Autoware's static obstacle avoidance (Apache-2.0, ideas): a parked obstacle on the lane line is passed by a QP along the lane (Clarabel), its offset's third derivative held so the lateral jerk stays under 0.5 m/s³ (and 1 m/s², and the turning radius) at the car's top speed; the pass's length from the speed and the jerk limit (`v x (32 d / jerk)^⅓`). Lower jerk than the half-cosine shift at 2.5 m/s (tested); too close to ramp within the limits, the half cosine. Removed 29 Dec: with a box in the lane it swayed less than the cosine (0.108 against 0.148 m/s²) but left its path more (0.22 m mean, 0.92 worst; the cosine 0.11 and 0.75) (tag `save/lane-jerk-2026-12-29`, [lessons learned](lessons-learned.md)) | Ben | 2026-11-19 | removed |

# Designs

The team's design documents, written with the EGM plugin (`CLAUDE.md`). One file per design;
a `_review` or `_brief` file sits beside the design it belongs to.

Designs for things we removed went on 17 Dec (Ben): their code and their design are in git
under `save/` tags, and [Lessons learned](../history/lessons-learned.md) says why each went.
The deleted designs themselves: tag `save/designs-2026-12-17`.

## Status words

| Status | Means |
|---|---|
| **Built** | in the stack now (all of it, or the steps it says) |
| **Later** | agreed or proposed, not built yet; its release in `TODO.md` |
| **Reference** | options, research or a decision record: nothing to build |

## Later

| Design | What | When |
|---|---|---|
| [RavenBody](2026-12-15_raven-body.md) ([review](2026-12-15_raven-body_review.md)) | a virtual vehicle's body kit: physics plug-in, sensors as parts, vehicle files; steps 0-9 built 17 Dec (a robot, a drone); Rapier removed 18 Dec ("do the work ourselves": its ride is our own body on springs, 18 Dec; tag `save/rapier-2026-12-18`); walls, people, pushed cones and a robot's sensors and TF built 19 Dec | 0.7, 0.8 |
| [Physics and sensor parts](2026-12-06_physics-and-sensor-parts.md) ([review](2026-12-06_physics-and-sensor-parts_review.md)) | Ravensim as our own Gazebo; steps 1-3 and 6 built (with RavenBody); step 5's Rapier removed 18 Dec (tag `save/rapier-2026-12-18`), its ride built as our own body on springs (18 Dec); 1b's contacts, walls and pushed cones built 19 Dec, our own way; step 0's numbers measured (Betsi, `car-fit allan`); step 4 (the car editor) left | 0.7, 0.8 |
| [The map joiner](2026-12-15_map-joiner.md) ([review](2026-12-15_map-joiner_review.md)) | drives baked into the campus tiles; steps 1-7 built 17-18 Dec, 9 (kerbs) 22 Dec | 0.7 |
| [The lane layer plan](2026-12-15_lane-layer-plan.md) ([review](2026-12-15_lane-layer-plan_review.md)) | the lane layer in RavenTiles, step by step; steps 1-8b and 10 built 18 Dec (gate 1 passed); gate 2 passed 20 Dec (the joins bending least); 9 and 11 next (TODO) | 0.8 |
| [The level body](2026-12-18_level-body.md) ([review](2026-12-18_level-body_review.md)) | the lidar levelled as the body tilts: the IMU's tilt, the pivots, each cloud at its own stamp, deskew, the IMU's self-check, `car-fit`; steps 1-6 and 8 built 18 Dec (step 7 is 0.8's Watch panel) | 0.7 |
| [Places as the home](2026-12-18_places-home.md) ([review](2026-12-18_places-home_review.md)) | pick a place, then Map, Watch, Test, Record, Process; the record strip; processing on the Orin while parked | 0.8 |
| [The Garage](2026-12-28_the-garage.md) | agreed; steps 1 (run it again for another car) and 2 (the page, with dropdowns) built 29 Dec. One command, then everything in the browser: more cars, each sensor real or virtual, who drives, which controller, and every test with its proof and a name | next, before the drone's camera (28 Dec) |
| [Hints between vehicles](2026-12-28_hints-between-vehicles.md) | proposed: cars and drones share what they see, as hints that never move the car; the hidden person, the blind hill, the red light; a recorded moment played again | after the viewer's wireframes (28 Dec) |
| [Results on the debug website](2026-12-21_results-website.md) | one store of every run; the Tests tab's Ladder, Scores, Perception, Safety, Car fits and Performance (bench history, CPU by program, what changed); steps 1-6 built 21 Dec (the store, every tool writing to it, the Rust reader, the Tests tab's sub-tabs) | 0.9 |
| [Watching ROS itself](2026-12-21_watching-ros.md) | a small crate in every Rust node: rates, ages, drops, callback times, health at 1 Hz, a trace for Perfetto on a Mac or Linux | 0.9 |
| [Shadow mode](2026-11-05_shadow-mode.md) | manual drives as tests of the automatic drivers | not planned |

## Built

| Design | What |
|---|---|
| [The control plan](2026-10-27_control-plan.md) | speed up, hold, stop on B |
| [The debug HUD](2026-10-29_debug-hud.md) | what the car sees and thinks (the developer window since 5 Nov) |
| [The geofence](2026-10-29_geofence.md) | an area the drivers may not leave |
| [NDT](2026-10-29_ndt.md) | the car on a saved lidar map, in Rust |
| [The preflight](2026-10-29_preflight.md) | one run on stands before the ground |
| [Two screens](2026-10-29_two-screens.md) | the hardware panel and the seeing screen |
| [Voxels](2026-10-30_voxels.md) | the lidar as cubes (now inside the one voxel map) |
| [Behaviour and speed](2026-11-05_behaviour-and-speed.md) | the behaviour planner's states |
| [How the car stops](2026-11-05_how-the-car-stops.md) | one stopping law for every stop |
| [One window](2026-11-05_one-window.md) | the developer window |
| [Our own simulator](2026-11-05_own-simulator.md) | Ravensim, in Rust and Bevy |
| [ESP32 debug link](2026-11-07_esp32-debug-link_brief.md) ([review](2026-11-07_esp32-debug-link_review-2.md)) | the status lines and the hardware panel's graphs |
| [One shape](2026-11-13_one-shape.md) ([review](2026-11-13_one-shape_review-fable.md)) | `stack:=`, the league |
| [The whole car](2026-11-14_the-whole-car.md) | every design joined into one stack |
| [Three levels](2026-11-15_three-levels.md) | map chunks, Lanelet2 in Rust |
| [NDT leads](2026-11-19_ndt-leads.md) | `pose_source:=ndt`, the GPS checks |
| [The RC's right stick](2026-11-22_rc-right-stick.md) | take and give with the right stick |
| [The corridor](2026-11-26_corridor.md) | two lines, not one, in the MPC |
| [Web screens](2026-11-27_web-screens.md) | the ESP32's page and the Orin's page |
| [Test layers and the website](2026-11-29_test-layers-and-website.md) | steps 1, 2 and 4 |
| [Trajectories](2026-11-30_trajectories.md) | one trajectory, one car command |
| [The digital twin](2026-12-03_digital-twin.md) ([brief](2026-12-03_digital-twin_brief.md), [review](2026-12-03_digital-twin_review.md)) | one stack for every car, real or virtual |
| [The lane map](2026-12-03_lane-map.md) ([review](2026-12-03_lane-map_review.md)) | our lane map in the tiles |
| [One MPC](2026-12-03_one-mpc.md) ([review](2026-12-03_one-mpc_review.md)) | the follower, with its barriers |
| [Screens in the browser](2026-12-05_screens-in-the-browser.md) ([review](2026-12-05_screens-in-the-browser_review.md)) | every debug screen on the web page |
| [Test courses](2026-12-10_test-courses.md) | `pixi run course`, on campus lots |
| [World systems](2026-12-12_world-systems.md) ([review](2026-12-12_world-systems_review.md)) | the NEO-M9N's GPS noise, IMU noise with gravity |
| [The lidar group](2026-12-13_lidar-merge.md) | four lidar parts, one program |
| [The Places tab](2026-12-13_places-tab.md) ([review](2026-12-13_places-tab_review.md)) | test the car where it stands |
| [The navigation group](2026-12-14_navigation-group.md) | five navigation parts, one program |
| [One voxel map](2026-12-14_one-voxel-map.md) ([review](2026-12-14_one-voxel-map_review.md)) | one structure, many readers |
| [One world, many peers](2026-12-14_p2p-world.md) ([review](2026-12-14_p2p-world_review.md)) | cars share where they are on domain 101 |

## Reference

| Design | What |
|---|---|
| [ROS 2 Lyrical?](2026-10-26_ros2-lyrical.md) | why we stay on Jazzy |
| [Stop on the point](concepts_brief.md) | identify the car, then control it |
| [The brake path](brake-path.md) | how a wanted deceleration reaches the brake: options |

# Acknowledgements: what we built on

Everything we copied, ported, or took an idea from, with its licence and where we used it.
Ben, 14 Nov: "give acknowlegement to stuff we have looked at or used as insperation".
Add a row in the same commit as the work (`CLAUDE.md`). Copied or ported code also keeps
a `PROVENANCE.md` beside it, with the repository, the commit and every change since.

| Kind | Means |
|---|---|
| **ported** | their code, rewritten by us (usually C++ to Rust); `PROVENANCE.md` beside ours |
| **copied** | their code, kept and changed; `PROVENANCE.md` beside it |
| **runs** | we run their program or library as it is |
| **idea** | we read it and built our own; no code taken |
| **data** | maps, models or numbers we use |

## The earlier Carleton AAV teams

| Who | What we took | Kind |
|---|---|---|
| The 2025-26 team (`AAV-2025-2026`) | the ESP32 actuator firmware, the wheel encoder and sentinel Picos, the IMU driver, the radar driver (ported to Rust, 17 Dec) and its clustering, lane keeping, the HUD app, the steering geometry | copied, ported |
| The 2024-25 team (`Carleton-AAV-Capstone`) | the battery monitor (ported to Rust, 17 Dec), the camera calibrations, the first YOLO stop-sign detector | copied |

Each package's `PROVENANCE.md` says which repository and commit; `docs/older-code.md` has the whole list.

## Navigation

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **Nav2** (S. Macenski and the Nav2 authors; "The Marathon 2: A Navigation System", IROS 2020) | Apache-2.0 | ported, runs | our costmap (`aav_costmap`), planner (`aav_planner`), navigator (`aav_navigator`), smoother (`aav_smoother`) and follower (`aav_mppi`) are Nav2's, in Rust, as are the stop zone (`aav_stop_zone`, from `collision_monitor`) and the map server (`aav_costmap` `map_server`, `map_server`'s job). Nav2 itself ran as the yardstick until 17 Nov, when it was deleted (TODO 184); `nav2_msgs` (the message types) and `nav2_amcl` (the AMCL trial) still run |
| ROS 1 `costmap_2d` (Willow Garage) | BSD | ported (through Nav2) | the costmap's layers |
| **Nav2's Costmap Filters** (keepout and speed masks; A. Merzlyakov, S. Macenski) | Apache-2.0 | idea | the lanes layer (`aav_costmap` `lanes.rs`, `lane_costs`, TODO 148): lanes as costs the planner pays, not walls. Ours is drawn from the lane map per route, since a mask can't know which way the car drives |
| **MPPI**: G. Williams, A. Aldrich, E. Theodorou, "Model Predictive Path Integral Control: From Theory to Parallel Computation", J. Guidance, Control, and Dynamics, 2017 | paper | idea | the local planner (`aav_mppi`, and Nav2's; removed 15 Dec, git tag `save/mppi-2026-12-15`) |
| **State Lattice**: M. Pivtoraiko, R. Knepper, A. Kelly, "Differentially Constrained Mobile Robot Motion Planning in State Lattices", J. Field Robotics, 2009 | paper | idea | the path planner (`aav_planner`, Nav2's Smac Lattice) |
| **Hybrid A\***: D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, "Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments", IJRR, 2010 | paper | idea, ported (through Nav2) | Nav2's Smac Hybrid; ours, built 14 Nov (TODO 178): Nav2's SmacPlannerHybrid ported into `aav_planner` (`planner_search:=hybrid`), sharing the lattice's search |
| **Continuous-curvature paths**: T. Fraichard, A. Scheuer, "From Reeds and Shepp's to Continuous-Curvature Paths", IEEE Trans. Robotics, 2004 | paper | idea | the lane line's corners as clothoid, arc, clothoid (`aav_planner` `lane.rs`, `lane_corners:=clothoid`, TODO 211) |
| **A\***: P. Hart, N. Nilsson, B. Raphael, IEEE Trans. Systems Science and Cybernetics, 1968 | paper | idea | the planners' search |
| **Dijkstra**: E. W. Dijkstra, "A note on two problems in connexion with graphs", Numerische Mathematik, 1959 | paper | idea | the campus route graph (`aav_routes`) |
| **Reeds-Shepp** curves: J. A. Reeds, L. A. Shepp, Pacific J. Mathematics, 1990 | paper | idea | reversing paths; through OMPL in Nav2's planner |
| **Continuous-curvature paths**: T. Fraichard, A. Scheuer, "From Reeds and Shepp's to Continuous-Curvature Paths", IEEE T-RO, 2004 | paper | idea | the steering-rate lattice moves (TODO 177; removed 13 Dec, tag `save/lattice-strong-smooth-2026-12-13`) |
| OMPL (the Open Motion Planning Library) | BSD-3 | ported (through Nav2) | the curves inside the planner |
| **Pure Pursuit**: R. C. Coulter, CMU-RI-TR-92-01, 1992; **Regulated Pure Pursuit**: S. Macenski et al., Autonomous Robots, 2023 | paper | idea | `aav_track`, Nav2's RPP; `aav_lane_follower_rs`'s `lane_follower:=pure_pursuit` (removed 19 Nov, `save/lane-followers`) (on the camera's lane centre, with the car's lag) |
| **Stanley**: S. Thrun et al., "Stanley: The Robot that Won the DARPA Grand Challenge", J. Field Robotics, 2006 | paper | idea | `aav_track`'s Stanley follower; `aav_lane_follower_rs`'s `lane_follower:=stanley` (removed 19 Nov, `save/lane-followers`) (heading and cross-track at the front axle, from the camera's lane centre) |
| LQR and MPC (textbook control) | - | idea | `aav_track`'s LQR, MPC and MPC with lag; `aav_mpc`, the MPC with lag in Rust |
| **OSQP**'s ADMM: B. Stellato, G. Banjac, P. Goulart, A. Bemporad, S. Boyd, "OSQP: an operator splitting solver for quadratic programs", Math. Programming Computation, 2020 | Apache-2.0 (the solver; we took the algorithm, not its code) | idea | `aav_track`'s `qp.py` and its Rust port in `aav_mpc` (`qp.rs`, 15 Nov) |
| **The dual active set method**: D. Goldfarb, A. Idnani, "A numerically stable dual method for solving strictly convex quadratic programs", Mathematical Programming 27, 1983 | a paper (we wrote our own code from the method) | idea | `aav_mpc`'s `exact.rs`: the plan with things near, solved exactly |
| **Clarabel** (P. Goulart, Y. Chen; Oxford) | Apache-2.0 | idea, runs | read and weighed for `aav_mpc`'s QP (15 Nov); we kept our ADMM for its warm start and the same answers as the Python (`aav_mpc` README). Ran as a crate for the jerk-limited pass's QP (TODO 214; removed 29 Dec) |
| **Flow matching** (Lipman et al., ICLR 2023); **Diffusion Policy** (Chi et al., RSS 2023); **Diffuser** (Janner et al., ICML 2022); **Motion Planning Diffusion** (Carvalho et al., IROS 2023) | paper; MIT | idea | the diffusion planner trial (`planner:=diffusion`), no code copied; removed 13 Dec, tag `save/diffusion-2026-12-13` (its `PROVENANCE.md` is there) |

## Where the car is

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **robot_localization** (T. Moore, D. Stouch, "A Generalized Extended Kalman Filter Implementation for the Robot Operating System", IAS-13, 2014) | Apache-2.0 | runs | the two EKFs, `navsat_transform` |
| The Kalman filter: R. E. Kalman, 1960 | paper | idea | the EKFs; the things tracker (`aav_things`); the hallway's IMU-with-wheels filter, speed and IMU bias (`aav_actuator_tests` `fusion.py`, TODO 248) |
| **The bootstrap**: B. Efron, "Bootstrap Methods: Another Look at the Jackknife", Annals of Statistics, 1979 | paper | idea | the hallway fits' 90 % intervals, resampling the passes (`aav_actuator_tests` `errorbars.py`) |
| **Complementary filter**: W. T. Higgins, "A Comparison of Complementary and Kalman Filtering", IEEE Trans. Aerospace and Electronic Systems, 1975 | paper | idea | follow in odom, correct slowly (TODO 186): the followers take the fast part of the pose from odometry and the slow part from the map, the map -> odom correction rate-limited (`aav_mppi` `map_correction.rs`, `aav_track` `slow_frame.py`) |
| **NDT**: P. Biber, W. Straßer, IROS 2003; M. Magnusson, PhD thesis, Örebro, 2009 | paper | idea | `aav_ndt` (its `PROVENANCE.md` lists the rest) |
| **Autoware's localization** (the Autoware Foundation): NDT the main pose, the GNSS only for the first pose (`pose_initializer`); `localization_error_monitor` and `pose_instability_detector` | Apache-2.0 | idea | `aav_pose_check` (`pose_source:=ndt`, TODO 210): NDT leads `ekf_global`, the GPS only checks it, and a lost NDT starts again from AMCL or the GPS. Our own checks: the gap against both covariances, NDT's score, the GPS's fix, spread and jumps |
| **Normalised innovation squared, chi-square gating**: Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, 2001 | book | idea | `aav_pose_check`: NDT against the GPS, d'(Σ_ndt + Σ_gps)⁻¹d over a window, 99.9 % for 2 numbers |
| **KISS-ICP**: I. Vizzo et al., RA-L, 2023 | MIT | runs | inside KISS-SLAM (`map-drive`); our live node (`kiss_icp:=true`, scored beside the EKF) removed 13 Dec, tag `save/kiss-ekf-2026-12-13` |
| **KISS-SLAM**: T. Guadagnino, B. Mersch, S. Gupta, I. Vizzo, G. Grisetti, C. Stachniss, "KISS-SLAM: A Simple, Robust, and Accurate 3D LiDAR SLAM System With Enhanced Generalization Capabilities", IROS 2025 (PRBonn, `kiss-slam` 0.0.2 on PyPI) | MIT (its wheel builds in g2o, BSD, and SuiteSparse's CHOLMOD, LGPL-2.1+: an offline tool, never on the car) | runs | `pixi run map-drive`: a map from a recorded drive, with loop closures (TODO 250, [Maps from drives](maps-from-drives.md)) |
| **MapClosures**: S. Gupta, T. Guadagnino, B. Mersch, I. Vizzo, C. Stachniss, "Effectively Detecting Loop Closures using Point Cloud Density Maps", ICRA 2024 | MIT | runs | KISS-SLAM's loop closures, in `map-drive` |
| **g2o**: R. Kümmerle, G. Grisetti, H. Strasdat, K. Konolige, W. Burgard, ICRA 2011 | BSD (core) | runs | KISS-SLAM's pose graph, in `map-drive` |
| **Open3D**: Q.-Y. Zhou, J. Park, V. Koltun, 2018 | MIT | runs | KISS-SLAM's closure check; `map-drive --merge`'s and `map-area`'s ICP between drives' maps |
| **Least-squares fit of two point sets**: S. Umeyama, IEEE TPAMI, 1991 (after W. Kabsch, 1976) | paper | idea | `map-drive`: the SLAM path turned and moved onto the good GPS fixes (`slam_map.fit_2d`) |
| **Removert**: G. Kim, A. Kim, "Remove, then Revert: Static Point Cloud Map Construction using Multiresolution Range Images", IROS 2020 (`irapkaist/removert`) | CC BY-NC-SA 4.0 | idea | `map-area`'s occupancy across passes (TODO 259, `tools/passes.py`): a map point another drive sees through is gone. No code read or copied |
| **ERASOR**: H. Lim, S. Hwang, H. Myung, "ERASOR: Egocentric Ratio of Pseudo Occupancy-Based Dynamic Object Removal for Static 3D Point Cloud Map Building", RA-L 2021 (`LimHyungTae/ERASOR`) | GPL-3.0 | idea | `tools/passes.py`: judge the column over each 2D cell, not single points; a car's points go up to a height (`--top`), what is above stays. No code read or copied |
| **DUFOMap**: D. Duberg, Q. Zhang, M. Jia, P. Jensfelt, "DUFOMap: Efficient Dynamic Awareness Mapping", RA-L 2024 (`KTH-RPL/dufomap`) | BSD-3-Clause | idea | `tools/passes.py`: space a drive saw empty is empty, kept a margin off what that drive saw occupied (the pose's and the sensor's error: `--tolerance`) |
| **Occupancy grids**: A. Elfes, "Using Occupancy Grids for Mobile Robot Perception and Navigation", Computer, 1989 | paper | idea | `map-drive`'s 2D map: hits and free rays per cell |
| **TUM trajectory format**: J. Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems", IROS 2012 | format | idea | `map-drive`'s `poses.tum`; `ndt-map build --poses-file` |
| AMCL (Nav2's `nav2_amcl`, from Player's amcl: A. Howard, B. Gerkey, K. Stoy) | LGPL-2.1-or-later | runs, ported | `amcl:=true`, a trial: stock until 20 Nov (TODO 232); ported to Rust as `aav_amcl` (the default, TODO 231; same licence; its `PROVENANCE.md` lists the files) |
| **Monte Carlo localization and KLD sampling**: D. Fox, W. Burgard, F. Dellaert, S. Thrun, AAAI 1999; D. Fox, IJRR 2003; S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, 2005 | paper | idea | `aav_amcl`: the filter, the odometry motion model, low-variance resampling, recovery's averages |
| **Distance transform**: P. Felzenszwalb, D. Huttenlocher, "Distance Transforms of Sampled Functions", Theory of Computing, 2012 | paper | idea | `aav_amcl`: the likelihood field's distances to the walls |
| **Lane markings against a map**: Autoware's YabLoc (camera road markings matched to a vector map); D. Schreiber, B. Switkes, C. Stiller, "LaneLoc: Lane marking based localization using highly accurate maps", IEEE IV 2013 | Apache-2.0; paper | idea | the lane finder as a pose sensor (`aav_lane_pose_py`, TODO 155): the painted lines and the lane map give the car's place across the lane, a pose sure only sideways for `ekf_global`. Much simpler than either: one offset, no particle filter |
| imu_tools (Madgwick filter) | BSD / GPL-3 | runs | the IMU's orientation |
| **NTRIP**: RTCM 10410.1, *Networked Transport of RTCM via Internet Protocol*, version 2.0 (and 1.0, 2004); **RTCM 3**: RTCM 10403.x, its frame and CRC-24Q, and its example message 1005 | standard | idea | `aav_ntrip` (TODO 11): the request, the `ICY 200 OK` and HTTP replies, the frames; the example frame is a test vector. No code read or copied |
| The 2025-26 team's GNSS node (`AAV-2025-2026/GNSS`): RTKLIB's `str2str` beside the driver, restarted when the network drops | none stated | idea | `aav_ntrip`: corrections in their own process that reconnects by itself; ours is Rust, in ROS, with backoff |
| **ublox_dgnss** (Aussie Robots): `rtcm_msgs/Message` on `/ntrip_client/rtcm` | Apache-2.0 | runs (car, apt) | the topic `aav_ntrip` feeds (remapped to `/sensors/gps/rtcm`); **rtcm_msgs** (BSD-3-Clause), the message type, runs |
| The CRC catalogue (G. Cook, `reveng.sourceforge.io`): CRC-24/LTE-A's check value | reference | data | `ntrip-core`'s CRC-24Q test |
| **Allan variance**: IEEE Std 952-1997, "IEEE Standard Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros", annex C; D. W. Allan, "Statistics of atomic frequency standards", Proc. IEEE, 1966 | standard, paper | idea | `car-fit` `allan.rs` (Betsi's `allan_core.py` until 19 Dec): the overlapping Allan deviation, white noise off the −½ slope, bias instability at the floor ÷ 0.664, bias walk off the +½ slope (T6.5, [IMU noise](imu-noise.md)) |
| **Betsi's Allan tool** (`allan.py`, `allan_core.py`, `test_allan.py` in `tools/` until 19 Dec; T6.5, 17 Dec) | ours (the 2026-27 team) | ported | `car-fit` `allan.rs` and `report.rs`: the method and first tool are hers; ported number for number (`car-fit/tests/vectors.json`), her 12 tests ported (`tests/allan.rs`), her report and picture too (19 Dec; the Python at the tag `save/allan-python-2026-12-19`) |
| **SplitMix64** (G. L. Steele, D. Lea, C. H. Flood, "Fast splittable pseudorandom number generators", OOPSLA 2014) and the **Box-Muller transform** (G. E. P. Box, M. E. Muller, 1958) | papers (an idea, no code) | idea | `car-fit` `gauss.rs` and `gen_vectors.py`: one seeded stream in Rust and Python, so the shared vectors hold answers, not samples |
| **Welch's method**: P. D. Welch, "The use of fast Fourier transform for the estimation of power spectra", IEEE Trans. Audio and Electroacoustics, 1967 | paper | idea | `car-fit` `allan::tone`: finding the IMU's steady 10 Hz line (T6.5) |
| Yahboom's 10-axis IMU guide ([github.com/YahboomTechnology/10-axis_IMU_Module](https://github.com/YahboomTechnology/10-axis_IMU_Module), "Calibrate the IMU module") and WitMotion's standard protocol ([support-73.gitbook.io/witmotion-sdk](https://support-73.gitbook.io/witmotion-sdk/wit-standard-protocol/sdk/wit-standard-protocol)) | not stated (maker's docs) | idea | the register map: reading registers, and the gyro still filter (0x61, 0x63, 0x6E, 0x6F) switched off for one T6.5 run, never saved ([IMU noise](imu-noise.md)) |

## Seeing

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **RF-DETR** (Roboflow) | Apache-2.0 | runs, data | the object and stop-sign detector |
| **Ultralytics YOLO** | AGPL-3.0 | runs | the earlier detector, compared and kept as an option |
| **D-FINE** (Peng et al., [Peterande/D-FINE](https://github.com/Peterande/D-FINE), its COCO N and S weights) | Apache-2.0 | runs | the detector test on a Mac and the Orin (`tools/export_dfine.py`, [detector-test](detector-test.md)) |
| **DBSCAN**: M. Ester et al., KDD 1996 | paper | idea, ported | the radar's clusters (`aav_radar_clusters`) |
| **AB3DMOT**: X. Weng, J. Wang, D. Held, K. Kitani, "3D Multi-Object Tracking: A Baseline and New Evaluation Metrics", IROS 2020 | paper | idea | the things' tracker: a constant-velocity Kalman filter per thing, greedy association (`aav_things`, and its Rust twin `aav_things`) |
| **Range-image segmentation**: I. Bogoslavskyi, C. Stachniss, "Fast Range Image-Based Segmentation of Sparse 3D Laser Scans for Online Operation", IROS 2016 | paper | idea | the things' grouping (19 Dec): two neighbouring beams' geometry decides whether their hits are one object; ours lets cubes join further along the line of sight far off, where a side seen at a glance is hit only every metre or so (`aav_things` `groups`) |
| **Responsibility-Sensitive Safety (RSS)**: S. Shalev-Shwartz, S. Shammah, A. Shashua (Mobileye), "On a Formal Model of Safe and Scalable Self-driving Cars", arXiv:1708.06374, 2017 | paper | idea | the stop for people: a person's reachable circle (their top speed, any way) against the car's path until it could stop, and its proper response, slowing to the fastest safe speed (`aav_behaviour` `people.rs`, 29 Nov) |
| A. Hreljac, "Preferred and energetically optimal gait transition speeds in human locomotion", Medicine and Science in Sports and Exercise 25(10), 1993 | paper | data | a walker's top speed for the stop for people: people break into a run at about 2 m/s, so 2.5 m/s covers anyone walking (`people_walker`) |
| R. Knoblauch, M. Pietrucha, M. Nitzburg, "Field Studies of Pedestrian Walking Speed and Start-Up Time", Transportation Research Record 1538, 1996 | paper | data | walking speeds at crossings (means of about 1.2-1.5 m/s): well under our 2.5 m/s (`people_walker`) |
| EU Regulation 168/2013 (two- and three-wheel vehicles; an e-bike's motor stops helping at 25 km/h) | law, public | data | a cyclist's top speed for the stop for people, 7 m/s (`people_cyclist`) |
| **NumPy**'s pairwise summation (`loops_utils.h.src`) | BSD-3 | ported (the algorithm) | `things-core`'s `pairwise_sum`, so a radar cluster's mean is numpy's to the last bit (`aav_things`) |
| **nalgebra** | Apache-2.0 | runs | the things' 4 × 4 Kalman matrices (`things-core`), NDT's (`ndt-core`); the Rust lane finder's least-squares fit (`lane-core`) |
| OpenCV | Apache-2.0 | runs; ported (the formulas) | lane finding (the Python `aav_lane_finder`); its `projectPoints` lens model and its fixed-point bilinear `remap` rewritten in Rust for `aav_lane_finder` (`lane-core`), so the bird's-eye view has OpenCV's grey levels exactly |
| **NumPy**'s `polyfit`, `convolve` ('same') and `linspace` | BSD-3 | ported (the algorithms) | `lane-core`: the lane lines' fit, the line starts' histogram and the sliding windows' edges, as the Python lane finder computes them (`aav_lane_finder`) |
| **png** (image-rs) | MIT OR Apache-2.0 | runs (tests) | reads the Rust lane finder's test pictures (`lane-core`'s vectors) |
| OpenCV's `getOptimalNewCameraMatrix`, `undistortPoints`, `initUndistortRectifyMap`, 3 × 3 `invert`, `INTER_AREA` | Apache-2.0 | ported (the formulas) | the Rust camera stream's undistortion and preview (`stream-core`, `aav_camera_stream`): the same new lens and grey levels as the Python's OpenCV |
| **jpeg-encoder** crate (V. Ströbel), 0.7 | (MIT OR Apache-2.0) AND IJG: "this software is based in part on the work of the Independent JPEG Group" | runs | the Rust camera stream's preview JPEG (`stream-core`); the HUD's pictures (`aav_hud`) |
| GStreamer (`gst-launch-1.0`), FFmpeg (`ffmpeg`), MediaMTX | LGPL-2.1; LGPL-2.1+ / GPL; MIT | runs, as separate programs | decoding the camera Pi's stream (both camera_stream nodes run them as child programs, linked to nothing); MediaMTX on the Pi and in `pixi run measure stream` |
| Python's `shlex.split` and `str.format` | PSF-2.0 | ported (the rules) | the Rust camera stream fills and splits a GStreamer pipeline as the Python does (`stream-core`'s `decoders`) |
| **libc** crate | MIT OR Apache-2.0 | runs | the Rust camera stream: stopping the decoder's process group (`killpg`) |
| **serde-saphyr** (bourumir-wyngs on GitHub), 3 | MIT OR Apache-2.0 | runs | every Rust program's YAML: the car files, configs, maps and the camera calibrations. Pure Rust, no `unsafe`; it replaced `serde_yaml_ng` on 11 Dec, whose C-ported parser (`unsafe-libyaml`) is unmaintained |
| **serde_json** (dtolnay on GitHub), 1 | MIT OR Apache-2.0 | runs | `map-tiles`: the keys of `chunks.yaml` a reader doesn't know, kept as read and written back (any YAML value; serde-saphyr has none) |
| NVIDIA TensorRT; Apple Core ML Tools | NVIDIA licence; BSD-3 | runs | the detector on the Orin and on Macs |
| **ONNX Runtime** (Microsoft) | MIT | runs | the Rust detector (`aav_detector`; on the Orin a build of ours with TensorRT and CUDA, in the car kit), the Rust diffusion worker (`aav_diffusion_rs`, removed 13 Dec, tag `save/diffusion-2026-12-13`), `tools/onnx_check.py` and `onnx_measure.py`; its float16 converter makes the FP16 detector (`export_model.py --fp16`) ([ONNX](onnx.md)) |
| **`ort`** crate (pyke), 2.0.0-rc.15, and its prebuilt ONNX Runtime | MIT or Apache-2.0 | runs | ONNX Runtime from Rust: `onnx-session`, `detector-core`, `ufld-core` (and `diffusion-core` until 13 Dec); on Linux its `load-dynamic` opens the library at start (17 Dec) |
| **jetson-jp7-onnxruntime** (github.com/straga) | MIT | idea | how to build ONNX Runtime 1.23 with CUDA 13 and TensorRT for JetPack 7.2 on the Orin (sm_87): the steps for the car kit's Jetson build ([ONNX](onnx.md#the-jetson-build-jetpack-72-no-download-yet)) |
| **`objc2`**, **`objc2-foundation`**, **`objc2-core-ml`**, **`block2`** crates (Mads Marquart), 0.6 / 0.3.2, and Apple's **Core ML** framework (macOS's own) | Zlib or Apache-2.0 or MIT (the crates); Core ML comes with macOS | runs | `detector-core`'s `coreml.rs` (17 Dec): the Rust detector runs RF-DETR's `.mlpackage` through Core ML itself on a Mac ([detector test](detector-test.md#the-rust-detector-on-core-ml-itself-17-dec)) |
| ONNX; onnxscript | Apache-2.0; MIT | runs | exporting RF-DETR to ONNX (`tools/export_model.py --format onnx`) |
| rfdetr's PostProcess and COCO class list | Apache-2.0 | ported | `detector-core`'s decode and labels, through our `detr.py` |
| **Ultra-Fast-Lane-Detection v2**: Z. Qin, P. Zhang, X. Li, "Ultra Fast Deep Lane Detection With Hybrid Anchor Driven Ordinal Classification", IEEE TPAMI 2022 (`cfzd/Ultra-Fast-Lane-Detection-v2`) | MIT | idea (our own code from the paper; no code or weights copied) | the learned lane finder (TODO 262b): row anchors, the column as a class with its expected value, the existence branch, the local expectation when decoding (`tools/lane_train.py`, `aav_lane_finder_learned`) |
| **torchvision**'s ResNet-18 (the architecture; K. He et al., CVPR 2016) | BSD-3 | runs (random start, no pretrained weights) | the learned lane finder's backbone |
| **Pillow**'s resampling (`precompute_coeffs`, its 8-bit fixed point) | MIT-CMU (HPND) | ported (the rules) | the learned lane finder's crop and scale in Rust, so the model gets the numbers it was trained on (`ufld-core` `preprocess.rs`) |
| CLRNet (T. Zheng et al., CVPR 2022), CLRerNet; LaneATT (L. Tabelini et al., CVPR 2021); PolyLaneNet (L. Tabelini et al., 2020); CondLaneNet (L. Liu et al., ICCV 2021); YOLOP, YOLOPv2, TwinLiteNet | Apache-2.0; Apache-2.0; MIT; MIT; Apache-2.0; MIT | idea (looked at) | the lane detector survey (`docs/perception.md`); their published weights are trained on CULane (non-commercial), BDD100K, TuSimple or CurveLanes (not clearly open), so not used |
| **OWLv2**: M. Minderer, A. Gritsenko, N. Houlsby, "Scaling Open-Vocabulary Object Detection", NeurIPS 2023 (`google/owlv2-base-patch16-ensemble`, from Google's `scenic`/`big_vision`) | Apache-2.0 (code and weights); trained on WebLI pseudo-labels, Objects365 and Visual Genome | runs | the labelling loop's open-vocabulary detector, offline (`tools/label_drive.py`, TODO 252; [Labelling](labelling.md)) |
| **Hugging Face transformers** | Apache-2.0 | runs | OWLv2 on PyTorch (mps), in `label-drive` |
| **Grounding DINO** (IDEA Research), **YOLO-World** (Tencent), **SAM 2** (Meta) | Apache-2.0; GPL-3.0; Apache-2.0 | looked at | the labelling loop's other candidates: Grounding DINO a later challenger, YOLO-World left out (copyleft), SAM 2's masks not needed yet ([Labelling](labelling.md#why-owlv2-the-licences)) |
| **AprilTag**: E. Olson, "AprilTag: A robust and flexible visual fiducial system", ICRA 2011; J. Wang, E. Olson, "AprilTag 2", IROS 2016 ([april.eecs.umich.edu](https://april.eecs.umich.edu/software/apriltag)) | BSD-2-Clause | idea, data | the drone's landing marker: our own reader (`aav_drone` `tag.rs`) of its tag36h11 family's first eight codes, numbered and turned as **OpenCV**'s dictionary (Apache-2.0), which we checked it against. Looked at and not used: the crates `aprilgrid` (pure Rust, MIT / Apache-2.0) and `apriltag` (needs the C library, BSD-2-Clause) |

## Maps and routes

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **OpenStreetMap** contributors | ODbL | data | the campus world, its roads, buildings and stop signs (`highway=stop`: the signs, the stop lines and `lanes.yaml`'s stops; `pixi run campus`); since 10 Dec lot P5's outline, since 13 Dec every named surface lot's (`tools/courses/lots.yaml`, `courses.py --lots-from-osm`); since 5 Dec its water, each shape whole through the Overpass API (`tools/get_campus_osm.sh --water`): the Rideau River and Canal, Dow's Lake; since 19 Dec a copy kept in git (`maps/osm/`, its README gives the licence) |
| **OSRM**; **Valhalla** | BSD-2; MIT | runs | street routes (`aav_routes`) |
| Contraction Hierarchies: R. Geisberger et al., WEA 2008 | paper | idea | how OSRM answers fast; noted for the route planner |
| **Lanelet2** (F. Poggenhans et al., ITSC 2018) | BSD-3 | idea | the lane map's shape and its `.osm` format (lanelets, their left and right bounds, `traffic_sign` rules with a `ref_line` stop line); its routing graph's idea (a lanelet's followers, its neighbours over a dashed line, a lane change's cost); tried on RoboStack; our own Rust reader and router, `lanelet-map`, which the route level routes on with `lane_graph:=lanelet2` (TODO 175); its `.osm` is also each map tile's lanes layer, whole lanelets per chunk (`map-tiles`, 1 Dec) |
| **Autoware** (the Autoware Foundation) | Apache-2.0 | idea | the three map levels, map chunks loaded near the car, its tracker as a reference (TODO 156, 175); its `roi_cluster_fusion` (a lidar cluster's box projected into the camera, matched by IoU) for the things' names (TODO 192); its route-then-lane-centre path (the mission planner routes on the lanelet map, the behaviour path planner follows the lane's centre and shifts only to go round) for our lane-centre planner (`aav_planner` `lane.rs`, `path:=lane`, TODO 148; Fable's review, change 7) |
| **Apollo** (Baidu) | Apache-2.0 | idea | routing on a lane graph, then planning along the road ahead; its HD map cut into fixed tiles (`map-chunks`) |
| **roxmltree** (Y. Kladov and contributors) | MIT or Apache-2.0 | dependency | reading Lanelet2's `.osm` XML in `lanelet-map`; cutting it into map tiles in `map-tiles`; the campus's `.osm` in `aav_routes`' `route-core` (17 Dec) |
| **ureq** (M. Algesten and contributors), 3 | MIT or Apache-2.0 | dependency | `street_router`'s HTTP request to the local router (`aav_routes`, 17 Dec) |
| **OctoMap** (A. Hornung et al., *Autonomous Robots*, 2013) | paper | idea | 3D occupancy; why our chunks hold a flat hash of voxels instead of a tree (TODO 175) |
| **Occupancy grids**: H. Moravec, A. Elfes, "High Resolution Maps from Wide Angle Sonar", ICRA 1985 | paper | idea | what a beam passed through is empty, what it never answered is unknown: a shared warning fades only on the first (`aav_peer` `looking.rs`, 31 Dec) |
| **OctoMap** again, **Voxblox** (H. Oleynikova et al., IROS 2017; BSD-3-Clause) and **VDBFusion** (I. Vizzo et al., *Sensors* 2022; MIT) | papers, code read | idea | the one voxel map (`aav_voxel_map`, TODO 22): OctoMap's hit and miss log-odds and clamp, Voxblox's hashed 8³ blocks and merged per-voxel insertion, VDBFusion's sparse levels; none linked or copied |
| **A fast voxel traversal algorithm for ray tracing** (J. Amanatides, A. Woo, Eurographics 1987) | paper | idea | the one voxel map's rays (`voxel-map-core` `rays.rs`): the voxel-by-voxel walk from the lidar to each hit |
| **Quadtrees** (R. Finkel, J. Bentley, *Acta Informatica*, 1974) | paper | idea | splitting a chunk only where it pays, the fallback in the three-levels design |

## Looked at for the league (16 Nov)

Read, not used yet: the survey in [the league's scores](history/league-results-2026-11-16.md#the-survey-open-source-we-havent-tried).
Each has a TODO row to port its idea.

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **Smooth MPPI / KMPPI** (`pytorch_mppi`, UM ARM Lab) | MIT | idea | `mppi`'s smooth sampling: the steering's noise drawn on its change and summed (`aav_mppi` `optimizer.rs`, `mppi_sampling:=smooth`, TODO 212; removed with MPPI, 15 Dec) |
| **Autoware's MPC lateral controller** (the Autoware Foundation) | Apache-2.0 | idea | a steering-rate cost and reverse for `mpc` (TODO 213) |
| **Autoware's `Trajectory` and `Control` messages, and its planning/control split** (the Autoware Foundation) | Apache-2.0 | idea | the trajectory message (`aav_interfaces/Trajectory`, built 1 Dec as a challenger) and the car command (`car_command:=true`, 1 Dec) ([design, 30 Nov](designs/2026-11-30_trajectories.md), TODO 324) |
| **The forward-backward speed profile**: Autoware's `motion_velocity_smoother` (its jerk-free baseline, the Autoware Foundation); T. Lipp and S. Boyd, "Minimum-time speed optimisation over a fixed path", International Journal of Control, 2014 | Apache-2.0; paper | idea | the trajectory's speeds (`aav_behaviour` `trajectory.rs`, 1 Dec): a forward pass at the most acceleration, a backward pass at the most braking, under each point's limit and the curve's sideways limit. Ours is the plain two passes; no code taken. Kept as the baseline (no `max_jerk`) |
| **The jerk-limited speed profile**: R. Haschke, E. Weitnauer and H. Ritter, "On-Line Planning of Time-Optimal, Jerk-Limited Trajectories", IEEE/RSJ IROS 2008; T. Kröger's Reflexxes (online trajectory generation, the same idea) | paper; Reflexxes Type II LGPL-3.0 | idea | the trajectory's jerk limit (`aav_behaviour` `trajectory/jerk.rs`, 2 Dec): step the car in time and take the most jerk after which a jerk-limited brake still meets every limit ahead. Ours works along the road ahead's points, with our own safety rule (a stop too close for the jerk limit gets the full brake); no code taken |
| **Apollo's path bounds decider** (Baidu: each point's lateral bounds from the lane and the drivable area, for its piecewise-jerk path optimizer); **Autoware's path optimizer** (the Autoware Foundation: its model-predictive trajectory keeps the lateral offset inside the drivable area's left and right bounds, point by point) | Apache-2.0 | idea | the corridor in `mpc` (`aav_mpc` `corridor.rs`, `mpc_corridor:=true`, TODO 284): e_y's target clipped to the room to each lane line, per point of the horizon, not one ±tube. Ours is the simpler cost-free band from the lane map's painted lines; no code taken |
| **Vector Pursuit** (`vector_pursuit_controller`, Black Coffee Robotics) | Apache-2.0 | idea | looked at as a follower yardstick |
| **Apollo's piecewise-jerk path** (Baidu; Zhang et al., "Optimal Vehicle Path Planning Using Quadratic Optimization for Baidu Apollo Open Platform", IV 2020); Autoware's static obstacle avoidance | Apache-2.0; paper | idea | smooth lane corners in `lane.rs` (TODO 211); the jerk-limited pass, a QP along the lane (TODO 214; removed 29 Dec, tag `save/lane-jerk-2026-12-29`) |
| **Quintic lateral moves in the road's frame**: M. Werling, J. Ziegler, S. Kammel, S. Thrun, "Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame", ICRA 2010 | paper | idea | the smooth lane join (`aav_planner` `join.rs`, `lane_join:=smooth`, 1 Dec): the least-jerk sideways offset onto the lane, a quintic in the lane's own frame |
| **Patchwork++** (S. Lee et al., IROS 2022; URL-KAIST) | BSD-2-Clause | idea | finding the ground so a kerb stands out: `aav_voxels` `patchwork.rs` (`ground:=patchwork`, TODO 215): its concentric zones, rings and sectors, the lowest-point seeds, a PCA plane a patch and its uprightness, elevation and flatness checks, rewritten in Rust. Read for the kerbs' step finder (`aav_voxels` `steps.rs`, TODO 119): its lesson that the ground must be found locally, not one plane for all; we kept a simpler local rule (a point 0.10 m above another within 0.3 m), since its zones fit a pavement's top as ground too. No code taken; removed 13 Dec, tag `save/patchwork-2026-12-13` |
| **grid_map** (ANYbotics, ETH); **nvblox** (NVIDIA) | BSD-3-Clause; Apache-2.0 | idea | looked at for the costmap's layers |
| **CommonRoad route planner** (TU Munich) | BSD-3-Clause | idea | looked at for where `lane.rs` changes lane |
| **Fast-Poly / Poly-MOT** (X. Li et al., 2023-24); **OC-SORT** (J. Cao et al., CVPR 2023); **MapMOS** (PRBonn) | MIT | idea | motion models per kind and re-found tracks: `aav_things` `tracker` (`things_tracker:=per_kind`, TODO 217): a vehicle's noise a bicycle's, a person's round, and the speed re-fitted from the last sightings (OC-SORT's observation-centric re-update); removed 13 Dec, tag `save/things-per-kind-2026-12-13` |
| **Kinematic-ICP** (T. Guadagnino et al., PRBonn, 2025); **small_gicp** (K. Koide); **GenZ-ICP** (D. Lee et al., 2024) | MIT | idea | Kinematic-ICP: `aav_kinematic_icp` (TODO 216, `odom_lidar:=kinematic_icp`): one arc a step and the wheels as a prior, rewritten in Rust, no code taken (removed 13 Dec, tag `save/kinematic-ekf-2026-12-13`); small_gicp and GenZ-ICP: yardsticks for NDT |

## Taught in the guide (19 Nov)

Explained in [How a self-driving car works](how-self-driving-works.md), not built (or
not yet). The papers the guide names; the ones we built on are in the tables above.

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **ICP**: P. J. Besl, N. D. McKay, "A Method for Registration of 3-D Shapes", IEEE T-PAMI, 1992 | paper | idea | the guide's ICP; inside KISS-ICP and `map-drive --merge` |
| **Scan Context**: G. Kim, A. Kim, IROS 2018; **OverlapNet**: X. Chen et al., RSS 2020; **IR-MCL** (PRBonn, 2023) | paper | idea | place recognition and learned MCL: studied |
| **YOLO**: J. Redmon et al., CVPR 2016; **DETR**: N. Carion et al., ECCV 2020 | paper | idea | the guide's detectors (we run Ultralytics YOLO and RF-DETR, above) |
| **SORT**: A. Bewley et al., ICIP 2016 | paper | idea | the guide's tracking |
| **RRT**: S. M. LaValle, 1998; **RRT\***: S. Karaman, E. Frazzoli, IJRR 2011 | paper | idea | the guide's sampling planners: not built |
| **Dubins** curves: L. E. Dubins, American J. Mathematics, 1957 | paper | idea | the guide's curves (Reeds-Shepp, above, is the one we use) |
| **UniAD**: Y. Hu et al., "Planning-oriented Autonomous Driving", CVPR 2023; Wayve's GAIA-1 | paper | idea | the guide's end-to-end section: studied |
| **Statecharts**: D. Harel, "Statecharts: A Visual Formalism for Complex Systems", Science of Computer Programming, 1987 | paper | idea | the guide's hierarchical state machines: studied |
| **BehaviorTree.CPP** (Nav2's tree engine); Nav2's `navigate_to_pose_w_replanning_and_recovery.xml` | MIT; Apache-2.0 | idea | the guide's behaviour trees: the tree we ran for a car until Nav2 went (17 Nov) |
| **Apollo's scenarios and stages**; **Autoware's behaviour path and behaviour velocity planners** | Apache-2.0 | idea | the guide's traffic-rule modules, in general terms; our road ahead's stops are the same shape in small |
| **IDM**, the Intelligent Driver Model: M. Treiber, A. Hennecke, D. Helbing, Physical Review E, 2000 | paper | idea | the guide's car following: not built |
| **POMDPs**: L. P. Kaelbling, M. L. Littman, A. R. Cassandra, Artificial Intelligence, 1998; D. Sadigh et al., "Planning for Autonomous Cars that Leverage Effects on Human Actions", RSS 2016 | paper | idea | the guide's decisions under uncertainty and games: studied |
| **ALVINN**: D. Pomerleau, NIPS 1989; **ChauffeurNet**: M. Bansal et al., RSS 2019; **DAgger**: S. Ross, G. Gordon, D. Bagnell, AISTATS 2011 | paper | idea | the guide's learned behaviour: studied |
| matplotlib; NumPy | PSF-based; BSD-3 | runs | drawing the guide's pictures (`tools/teach_figures.py`) |

## Barriers in the path follower (22 Nov)

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| A. M. Ali, C. Shen, H. A. Hashim, "A linear MPC with control barrier functions for differential drive robots", IET Control Theory & Applications, 2024 | paper (open access) | idea | the barrier's rule in `aav_mpc`'s plan (`barrier.rs`); our model differs, and its proofs don't carry over as they are |

## The data-driven MPC (29 Nov)

Used by `aav_mpc_data` only, which was removed on 13 Dec (Ben); its code is in the git tag `save/mpc-data`.

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| J. C. Willems, P. Rapisarda, I. Markovsky, B. L. M. De Moor, "A note on persistency of excitation", Systems & Control Letters, 2005 | paper | idea | the fundamental lemma: recorded windows stand in for a model, and the rank check (`data-mpc` `data.rs`) |
| J. Coulson, J. Lygeros, F. Dörfler, "Data-Enabled Predictive Control: In the Shallows of the DeePC", ECC 2019 ([arXiv:1811.05890](https://arxiv.org/abs/1811.05890)) | paper | idea | the DeePC QP with `lambda_g` and the slack `sigma_y`; exciting the data (`deepc.rs`, `tracker.rs`) |
| J. Berberich, J. Köhler, M. A. Müller, F. Allgöwer, "Data-driven model predictive control with stability and robustness guarantees", IEEE Trans. Automatic Control, 2021 | paper | idea | the squared forms of both regularisations (`deepc.rs`); its guarantees are not claimed (no terminal constraint, the car isn't linear) |
| H. J. van Waarde, C. De Persis, M. K. Camlibel, P. Tesi, "Willems' fundamental lemma for state-space systems and its extension to multiple datasets", IEEE Control Systems Letters, 2020 | paper | idea | Hankel windows from several stretches of data, never across a gap (`data.rs`) |
| **Clarabel** (P. Goulart, Y. Chen; Oxford) | Apache-2.0 | runs | the DeePC QP's solver (the crate); our ADMM didn't converge on it (`aav_mpc_data` README) |

## Simulators and screens

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **Gazebo** (Open Robotics) | Apache-2.0 | ran (until 16 Nov), idea | the first simulator, deleted 16 Nov ([as it was](history/gazebo-as-it-was.md)); its source stays in `vendor/gazebo/` to read; its world files (SDF) and sensor models are what ours copies the numbers from; its visuals' `visibility_flags` against a sensor's mask is the idea behind Ravensim's eye-only shapes (rung 5's painted cars, 29 Nov); its sensor noise model (`gz-sensors` `GaussianNoiseModel.cc`: white noise, a bias drawn once, a Gauss-Markov "dynamic bias") is the form of the IMU and GPS noise in the [physics and sensor parts design](designs/2026-12-06_physics-and-sensor-parts.md) (6 Dec) |
| **Kalibr**'s IMU noise model (ETH Zurich ASL, [github.com/ethz-asl/kalibr](https://github.com/ethz-asl/kalibr), its wiki page "IMU Noise Model") | BSD-3-Clause | idea | white noise and bias random walk, and reading them off an Allan deviation plot of a still recording: the IMU noise and step 0 of the [physics and sensor parts design](designs/2026-12-06_physics-and-sensor-parts.md) (6 Dec) |
| **libm** (the Rust project's port of musl's maths library, [github.com/rust-lang/compiler-builtins](https://github.com/rust-lang/compiler-builtins), 0.2, from crates.io) | MIT / Apache-2.0 | runs | Ravensim's measured sensor noise (`sensor_noise:=measured`, `sim-core` `noise.rs`): `ln`, `sin_cos`, `sqrt`, `exp` in software, so a seed gives the same noise on a Mac and on Linux ([physics and sensor parts](designs/2026-12-06_physics-and-sensor-parts.md), step 1, 6 Dec) |
| **URDF** (ROS's Unified Robot Description Format, its XML spec on wiki.ros.org; `urdf` and `urdfdom` in `vendor/ros2-src/`) and Gazebo's `<sensor>` tags in it | BSD-3-Clause | idea | RavenBody step 7 (17 Dec): Ravensim reads a robot's URDF (links, joints, shapes, masses, its sensors and their noise) in our own reader, `sim-core` `urdf.rs` (roxmltree); no code taken. Our sample robot's `rover.urdf` is our own |
| **The pitch and roll of a sprung body** (the textbook model: T. D. Gillespie, *Fundamentals of Vehicle Dynamics*, SAE, 1992, the chapters on ride and on load transfer) | the book's (an idea, no code) | idea | the body on springs: pitch and roll as spring-dampers pushed by `h / r²` times the acceleration, about the centre of mass (`car-model` `springs.rs`, [the page](vehicle-model.md#the-body-on-springs)) |
| **Nelder and Mead's simplex** (J. A. Nelder, R. Mead, "A simplex method for function minimization", *The Computer Journal* 7(4), 1965) | the paper's (an idea, no code) | idea | `car-fit` `springs.rs` (`fit_springs.py` until 19 Dec): the body and its mast fitted on the step responses |
| CARLA | MIT | ran until 17 Dec (dropped; tag `save/carla-2026-12-17`) | the CARLA backend, removed |
| **Bevy** | MIT / Apache-2.0 | runs | our simulator's cameras, the developer window, the world sim (`aav_world`), the views in a browser (`aav_web_views`, wasm32 and WebGL2); its scenes crate, `bevy_scene`, and the `bsn!` macro draw every car in the world sim from one car scene (`world-app` `car_scene.rs`; the digital twin, step 5) |
| **simulation_interfaces** (ROS 2's standard simulation services) | Apache-2.0 | runs | Ravensim's `spawn_entity` and `set_entity_state`, which the world sim calls to put each virtual car's body into the others' Ravensim (the digital twin, step 5) |
| Sasha Trubetskoy's "List of 20 simple, distinct colors" (2017, a blog post) | not stated | data | the colours of the virtual cars (`tools/virtual_cars.py`, the car files): `#3cb44b`, `#e6194b`... |
| **ewebsock** (Rerun, [github.com/rerun-io/ewebsock](https://github.com/rerun-io/ewebsock), 0.8, from crates.io) | MIT / Apache-2.0 | runs | the views in a browser's WebSocket to `aav_web`'s `/ws/car/<id>` (`/ws/views` until 5 Dec; `aav_web_views` `ws_feed.rs`; the digital twin, step 8): one API in the browser and on a laptop |
| **ehttp** (Emil Ernerfeldt, [github.com/emilk/ehttp](https://github.com/emilk/ehttp), 0.5, from crates.io) | MIT / Apache-2.0 | runs | the views fetch the campus model's files from `/views/assets/` on a laptop (`aav_web_views` `assets.rs`); in the browser, since 5 Dec, its own `fetch`, which can be cancelled |
| **wasm-bindgen** (the Rust and WebAssembly working group), its crate and `wasm-bindgen-cli` from conda-forge | MIT / Apache-2.0 | runs | the Rust app in the browser: its JavaScript glue (`pixi run web-views`, `tools/web_views.sh`); `web-sys`'s `fetch` and `AbortController` and `wasm-bindgen-futures` (the same group's, 5 Dec) fetch the streamed chunks and cancel the ones the camera left (`aav_web_views` `assets.rs`) |
| **Binaryen**'s `wasm-opt` (WebAssembly), from conda-forge | Apache-2.0 | runs | shrinks the views' bundle (`tools/web_views.sh`) |
| **bevy_grass** (GEMI, [github.com/GEMI/bevy-grass](https://github.com/GEMI/bevy-grass), 0.20.6, from crates.io) | MIT | runs | the grass blades in Ravensim's pretty pictures (TODO 280), and Christmas's frosted grass (its `FROSTED_MEADOW` preset): a dependency of `aav_sim_cameras` (through `world-look`) and, since 5 Dec, of the views in a browser's WebGPU build (its WebGPU support, 0.20.5), not copied. Its snow-covered field gave Ben the Christmas idea (29 Nov) |
| Dave Hoskins, "Hash without Sine" (Shadertoy, 2014) | MIT | ported | the water's noise in `world-look` `water.wesl`: a hash with no sine, the same on every GPU however far from the origin |
| C. Schlick, "An Inexpensive BRDF Model for Physically-based Rendering" (1994); C. Schüler, "Normal Mapping Without Precomputed Tangents" (ShaderX5, 2006) | papers | idea | the water's Fresnel (how much sky it shows by the angle) and its ripples' frame with no tangents (`water.wesl`) |
| The Rideau Canal Skateway (the NCC) | - | idea | the frozen canal at Christmas: a polished skating surface, skate marks, snow banked at the edges (`water.wesl`) |
| Carleton University's campus map (2019) | all rights reserved (none stated) | idea | the map window's look in 2.5D (9 Dec, `docs/hud.md`): colours and style inspired by it; nothing copied. Every shape is drawn by our code from OpenStreetMap and our own files |
| Carleton University's building pages ([carleton.ca/campus/buildings](https://carleton.ca/campus/buildings/)) and their photos | all rights reserved (none stated) | data (read, not copied) | each building's wall material, colour, storeys, roof and windows, read off its photo by eye and by a sampled patch (`tools/campus_buildings.yaml`, 5 Dec). No photo is in the repository; each entry links its page as a reference. Also athletics.carleton.ca (the Tennis Centre, the Fieldhouse) |
| Wikimedia Commons, "Campus of Carleton University": photos by Bronwood315 (Lennox and Addington, Minto CASE, the parking garage, the residences, Residence Commons), Groundhog007 (Nicol, Richcraft Hall), Lajmmoore (Minto CASE), Harleyd613 (the 2022 aerial: flat roofs' colour); shankar s. (CC BY 2.0) | CC BY-SA 4.0 | data (read, not copied) | the same facts, where Carleton's photo was dark or missing (`tools/campus_buildings.yaml`); Wikipedia's Dunton Tower article for its height (CC BY-SA) |
| C. Schlick's Fresnel (above), for glass | paper | idea | the buildings' windows show the sky by the angle (`world-look` `facade.wesl`) |
| Howard Hinnant's `days_from_civil` / `civil_from_days` | public domain | idea | the UTC date for `season:=auto` (`camera-core` `season.rs`), and the date for `sun_time:=` (`sun.rs`); `tile-join`'s UTC time in the `joined:` record (`map-tiles` `join.rs` `utc_stamp`) |
| Bevy's `atmosphere` example ([github.com/bevyengine/bevy](https://github.com/bevyengine/bevy), `examples/3d/atmosphere.rs`) and S. Hillaire, "A Scalable and Production Ready Sky and Atmosphere Rendering Technique" (EGSR 2020), which Bevy's `Atmosphere` implements | MIT / Apache-2.0; paper | idea, runs | the pretty pictures' sky: `Atmosphere::earth` with `AtmosphereSettings` on each camera, as the example sets it up (`aav_sim_cameras`' `sky-look`, shared with the views in a browser's WebGPU build since 5 Dec) |
| NOAA's solar calculator (NOAA Global Monitoring Laboratory), after J. Meeus, *Astronomical Algorithms* | public domain (US government) | ported | where the sun is over Carleton for `sun_time:=` (`camera-core` `sun.rs`) |
| **Mesa** (llvmpipe, lavapipe), from conda-forge | MIT | runs | drawing with no GPU (`tools/software_gl.sh`): Gazebo's cameras through OpenGL (until 16 Nov), Ravensim's through Vulkan (lavapipe, 15 Nov) |
| Khronos Vulkan loader (`libvulkan-loader`, conda-forge) | Apache-2.0 | runs | finds lavapipe for our cameras with no GPU (`tools/software_gl.sh`) |
| **raylib** | zlib | runs | the HUD, the map window, the debug screen |
| **Pillow** and its default font (Aileron, by Sora Sagano: CC0), from conda-forge | MIT-CMU (HPND); CC0 | runs | the proving ground's sign and number boards (`tools/proving_ground.py`) |
| Test tracks and proving grounds (Mcity, the stations of a driving test) | - | idea | the proving ground: one road with a station per test, marked distances beside it (`tools/proving_ground.py`) |
| egui | MIT / Apache-2.0 | runs | the developer window's panels |
| egui_plot | MIT / Apache-2.0 | runs | the developer window's PLOTS tab: speed and steering, the last 20 s |
| Foxglove's and RViz's panels (plot, state transitions, diagnostics, the radar cloud, the robot model's frames) | MPL-2.0 (Foxglove), BSD-3-Clause (RViz) | idea | the developer window's PLOTS, EVENTS, DIAGNOSTICS and CAR tabs and its Radar layer (28 Nov): what those panels showed, drawn our own way; none of their code |
| Foxglove; Lichtblick | MPL-2.0 | ran until 28 Nov; the idea | the cockpit layouts; their plots and timeline gave the developer window's PLOTS and EVENTS |
| Catppuccin | MIT | data | the screens' Mocha and Latte themes |
| *Initial D* (S. Shigeno) | - | idea | the red-and-black look of the screens; no art copied |
| Tesla's driving display | - | idea | the trajectory line on the HUD and the developer window (Ben, 7 Nov) |
| Carleton University's brand guide ([logo guide, 2023](https://carleton.ca/brand/wp-content/uploads/sites/155/22-307-Carleton-Logo-Guide-2023.pdf)) | - (the university's) | idea | the web pages' look (29 Nov): Carleton red #E91C24, black and white (`firmware/spine/boards/esp32-umod/web/aav.css`). Only the colours: no logo, no font; the raven beside "AAV" is our own drawing (D2), and University Communications is to be asked about the official marks |
| RFC 6455 (the WebSocket protocol) | IETF standard | idea | the ESP32 page's drive socket: the browser's masked frames read back (`virtual-esp32` `ws.rs`), written from the RFC, its section 5.7 example a test |
| The painter's algorithm (Newell, Newell and Sancha, 1972); ear clipping (G. Meisters, "Polygons have ears", 1975); screen-door transparency (ordered dithering) | papers; textbook | idea | the map views' 2.5D blocks (5 Dec, Ben's idea): the developer window paints each building back to front by its nearest base point, its roofs cut into triangles by ear clipping (`world-view` `map_look.rs`, `map_marks.rs`); the browser's see-through circle round the car is a dither (`aav_web_views` `see_through.wesl`) |

## The safety filter

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| Ames, Coogan, Egerstedt, Notomista, Sreenath, Tabuada, *Control Barrier Functions: Theory and Applications*, ECC 2019 ([arXiv:1903.11199](https://arxiv.org/abs/1903.11199)) | paper | idea | the barrier condition `ḣ ≥ −α·h` and the minimum-change filter (`aav_safety_filter`) |
| Mhaskar, El-Farra, Christofides, *Stabilization of nonlinear systems with state and control constraints using Lyapunov-based predictive control*, Systems & Control Letters 2006 | paper | idea | a Lyapunov decrease asked of the applied command (the filter's Lyapunov term, with a slack) |
| Shen, Shi, Buckham, *Trajectory Tracking Control of an Autonomous Underwater Vehicle Using Lyapunov-Based Model Predictive Control*, IEEE TIE 2018 | paper | idea | the same, on a vehicle |
| The look-ahead point (the standard feedback-linearising output of the unicycle, from mobile-robot control) | textbook method | idea | `p = e_y + ℓ·sin e_ψ`: the lane barrier that the turn rate moves at once |

## Tools and the build

| Source | Licence | Kind | Where we used it |
|---|---|---|---|
| **ROS 2 Jazzy** | Apache-2.0 | runs | everything |
| the MCAP file format's specification (mcap.dev, Foxglove); rosbag2's snapshot mode | MIT (the spec and its libraries); Apache-2.0 | an idea: our own reader from the spec; runs | `car-fit`'s `bag.rs` reads a recording's MCAP files with no ROS (Places as the home, 18 Dec); the record strip's last minute before REC is `ros2 bag record --snapshot-mode` |
| **ruzstd** (Moritz Borcherding and contributors, pure-Rust zstd) | MIT | runs | `car-fit`'s `bag.rs` unpacks a mapping drive's zstd chunks (rosbag2's `zstd_fast`) with no C library (0.8, 19 Dec); `map-tiles`' `bag.rs` the same for `kerb-bake` (22 Dec); its encoder makes the tests' small compressed bags |
| **miniz_oxide** (Frommi, oyvindln and contributors, pure-Rust deflate) | MIT, Zlib or Apache-2.0 | runs | `car-fit`'s `npz.rs` inflates Betsi's NumPy `.npz` still recordings with no Python (19 Dec); its deflate makes the tests' small files |
| twist_mux; teleop_twist_joy and teleop_twist_keyboard | Apache-2.0; BSD | runs; ported (its rule) | the command mux and the locks; the joystick and keyboard. twist_mux's selection rule is rewritten in Rust in `aav_mux_state` (who is driving, TODO 247); teleop_twist_joy's rules (the deadman, one zero on release, its parameters) in Rust in `aav_joy_teleop`, the joystick as an Ackermann driver (1 Dec; its `PROVENANCE.md`) |
| **rclrs** (ros2-rust) | Apache-2.0 | runs; patched | our Rust ROS nodes. Since 20 Dec 0.8.0 with one fix of ours, from Ben's fork (`zander1976/ros2_rust`, branch `rclrs-0.8.0-wait-retry`): a wait that `rcl_wait` ends early waits again, so a spin never ends on a timeout no one asked for (ros2-rust issue 741; `docs/languages.md`). We read rcl's `wait.c`, Cyclone's `dds_waitset.c` and rcutils' clocks (`vendor/ros2-src/`) to find our trigger; the other open issues against our nodes: [rclrs issues](rclrs-upstream.md) |
| **Cyclone DDS** and **rmw_cyclonedds** (Eclipse; ROS 2's RMW) | EPL-2.0 or EDL-1.0; Apache-2.0 | runs, read | the DDS every computer uses (`pixi.toml`). We read `rmw_cyclonedds`' `check_create_domain` (`vendor/ros2-src/`) and its config log to answer the digital twin's DQ5: one DDS domain per domain id, each with its own discovery range, so the world sim holds 42 (SUBNET) and 61-80 (LOCALHOST) in one process |
| **rayon** | MIT / Apache-2.0 | runs | each map chunk loaded and built on its own core (`map-chunks` `Store::update`, TODO 195); our global costmap's 64 m tiles and chunks inflated each on its own core (`aav_costmap` `layered.rs`, TODO 175); the things' background: the 3 x 3 chunks read and the walls grown on many cores (`aav_things` `background.rs`, TODO 195) |
| **proptest** | MIT / Apache-2.0 | tests only | the stop zone's, the map chunks' and the car model's rules checked on thousands of random inputs (`tests/props.rs`, TODO 204) |
| **rstar** (the georust project) | MIT / Apache-2.0 | runs | an R-tree of the Lanelet2 map's centre lines, for the nearest lane (`lanelet-map`, TODO 201) |
| **Rerun** (rerun.io) | MIT / Apache-2.0 | a trial viewer, laptops only | our MCAP recordings opened as they are (`pixi run -e rerun view-bag`, TODO 197); T6.1's saved EKF views (`tools/ekf_views_rerun.py`) |
| **mcap** (Foxglove), 0.24, no default features | MIT | runs, laptops only | `kerb-bake` streams a drive's lidar clouds from its MCAP files, record by record (`map-tiles` `bag.rs`, the map joiner's step 9, 22 Dec); its zstd chunks unpacked by **ruzstd**, so no C library. Before: MPPI's `follow_plan` read a recording's plans (`examples/bag`, TODO 202; went with MPPI, 15 Dec) |
| **mcap**, **mcap-ros2-support** (Foxglove, Python) | MIT | runs, laptops only | `map-drive` reads a recording without ROS (TODO 250) |
| **rosbag2** (its MCAP storage, `zstd_fast` preset); image_transport's `republish` | Apache-2.0; BSD | runs | the mapping drive's recorder and its JPEG copies of the cameras (`pixi run record-drive`, TODO 249) |
| **chrony** (`chronyc tracking`) | GPL-2.0 | runs, a separate program | the recording kit's clock check on each car computer (TODO 249) |
| **criterion** (Brook Heisler, Jorge Aparicio) | MIT / Apache-2.0 | benchmarks only | the planner's legs, the costmap's updates, an NDT match, a voxel-map cloud and an MPC tick timed with statistics (`benches/`, `pixi run benchmark`; MPPI's tick until 15 Dec) |
| **samply** (Markus Stange) | MIT / Apache-2.0 | a tool, not in the code | the sampling profiler behind `pixi run benchmark --flame`; its profiles open in the Firefox Profiler |
| **tracing**, **tracing-subscriber** (tokio-rs) | MIT | runs, only when built in | the MPPI tick's stages as spans, timed on stderr (`aav_mppi` feature `trace`, TODO 196; went with MPPI, 15 Dec) |
| **axum**, **tokio** (tokio-rs) | MIT | runs | the Orin's web page: its HTTP server (`aav_web`, aav_hud's `web-app`); the map editor's page (`map-edit-web`) |
| **png** (the image-rs developers, 0.18, from crates.io) | MIT OR Apache-2.0 | runs | the map editor's page: a map's two pictures |
| **tar** (the tar-rs project, 0.4) and **tokio-stream** (tokio-rs) | tar: MIT OR Apache-2.0; tokio-stream: MIT | runs | a recording copied with the browser: the `.tar`, sent as it is read (`web-app` `download.rs`) |
| **axum-server** (programatik29, [github.com/programatik29/axum-server](https://github.com/programatik29/axum-server), 0.9, from crates.io) | MIT | runs | `aav_web --tls-cert`: HTTPS (and HTTP/2) beside the plain page, where browsers give the views WebGPU (screens in the browser, step 1) |
| **rustls** (0.23) and **ring** (0.17, Brian Smith), through axum-server's `tls-rustls-ring` | rustls: Apache-2.0 OR ISC OR MIT; ring: Apache-2.0 AND ISC | runs | the TLS under `aav_web`'s HTTPS; ring, not aws-lc-rs, because it builds with no cmake on the Orin |
| **gethostname** (Sebastian Wiesner, 1.1, from crates.io) | Apache-2.0 | runs | `aav_web`'s Host allowlist: this computer's own name |
| **mkcert** (Filippo Valsorda, [github.com/FiloSottile/mkcert](https://github.com/FiloSottile/mkcert)), from conda-forge | BSD-3-Clause | runs | the team's HTTPS certificate and root (`pixi run tls`, `tools/tls.sh`) |
| **Brotli** (Google), its `brotli` tool from conda-forge | MIT | runs | the views' `.br` files beside each built file, a third smaller than gzip (`tools/web_views.sh`) |
| **Playwright for Python** (Microsoft), from conda-forge, and the Chromium it downloads (Chrome for Testing's headless shell) | Apache-2.0; Chromium: BSD-3-Clause and others | runs | the views' browser check: which build the loader picks, its frame rate, the console (`pixi run web-views-check`, `tools/web_views_check.py`) |
| **bevy_egui** (vladbat00, [github.com/vladbat00/bevy_egui](https://github.com/vladbat00/bevy_egui), 0.43, from crates.io) | MIT | runs | egui inside Bevy: the developer window's panels, and the views in a browser's panel |
| **tower-http** (tower-rs) | MIT | runs | the Orin's web page serves the views' files gzipped with Cache-Control (`aav_web --views`: `ServeDir`, `CompressionLayer`) |
| **Tracy** (Bartosz Taudul), through **tracing-tracy** | BSD-3-Clause; MIT / Apache-2.0 | runs, only when built in | the same spans, live in the Tracy viewer (feature `tracy`) |
| CPython's `math.hypot` (`vector_norm` in `Modules/mathmodule.c`, R. Hettinger) | PSF-2.0 | idea | `aav_ego`'s `hypot`: the same algorithm, so the Rust ego gives the Python's last bit (TODO 185); `aav_safety`'s `pyfmt::hypot`, so the Rust geofence's distances match `geofence.py`'s to the bit (batch 7) |
| **RoboStack**; **Pixi** | BSD-3 | runs | ROS on Macs and any Linux, without admin rights |
| Embassy; embedded-hal | MIT / Apache-2.0 | runs | the spine's firmware |
| PlatformIO | Apache-2.0 | runs | building the 2025-26 boards' firmware |
| The Elephant-Goldfish Model (EGM) | Apache-2.0 | runs | how we write and review designs |
| **ros2_tracing** and **tracetools_analysis**: C. Bédard, I. Lütkebohle, M. Dagenais, "ros2_tracing: Multipurpose Low-Overhead Framework for Real-Time Tracing of ROS 2", RA-L 2022 | Apache-2.0 | idea | `aav_watch` ([watching ROS](designs/2026-12-21_watching-ros.md)): which events to record (publish, take, callback start and end), and linking a publish to its take by DDS's source timestamp. Only the tracepoint list read; no code copied |
| **rclcpp topic statistics** (`libstatistics_collector`: message age, message period) | Apache-2.0 | idea | `aav_watch`'s per-topic rate and age, rebuilt from rclrs's `MessageInfo` |
| **Perfetto** (Google; the UI at ui.perfetto.dev) and the **Chrome trace event format** | Apache-2.0 | runs, format | `aav_watch`'s trace files (Chrome JSON) open in Perfetto's UI |
| **CARET** (TIER IV), **greenwave_monitor** (NVIDIA), Autoware's `topic_state_monitor` | Apache-2.0 | idea | looked at for `aav_watch`: chain latency (CARET), a per-topic rate and age monitor (the other two) |

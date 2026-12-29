# Car measurements and the URDF

The car's measurements live in one file, `ros/bringup/aav_description/config/vehicle.yaml`. Every
other part reads them from there, so a number only ever changes in one place.

| Who reads it | What it takes |
|---|---|
| `urdf/aav.urdf.xacro`, then `robot_state_publisher`, then `/tf_static` | body, wheels, and every sensor's mount (the frames) |
| `aav_ego` (ego.launch.py) | wheelbase, steering limit, reverse speed; and its body: mass, track, centre of mass, tyre grip, the throttle's and brake's accelerations |
| `aav_spine` (spine.launch.py) | wheelbase, track |
| `aav_legacy` (legacy.launch.py) | wheel diameter, encoder counts per revolution |
| `aav_navigation` (navigation.launch.py) | footprint (both costmaps), minimum turning radius (SmacPlannerHybrid), reverse speed |
| `aav_turtlesim`, `aav_sim_models`, `aav_simulator` | wheelbase, and in Ravensim the whole model |
| `aav_drive_to_point` | `actuators.max_brake` |
| `firmware/spine` (`spine-core`) | **copies** of `max_steering_angle` and `max_reverse_speed` (it can't read the file). Change both together: `test_vehicle.py` checks they match |

`aav_description/aav_description/vehicle.py` does the derived maths: turning radius =
wheelbase / tan(max steering angle), and the footprint polygon from the body. Its tests
(`ros/bringup/aav_description/test/test_vehicle.py`) run without ROS.

## What is measured, and what is still a guess

Checked against `vehicle.yaml` on 5 Dec (T5.5 v1). The audit's tape measurements are from
PR #18 (1 Nov); the rest are from 5 Dec: a tape, a spirit level and the 4 Dec drive. The
file tags every number: `MEASURED <date>`, `UNMEASURED (T5.5 v2)` (the old guess, kept so
the stack still runs) or `OLD (T5.5 v2)` (measured, but the car has changed since).

**Measured (18):**

| Value | In the file | How |
|---|---|---|
| `wheelbase` | 1.561 m | tape, 1 Nov |
| `track` | 0.75 m | the average of front 0.650 m and rear 0.850 m, 1 Nov |
| `wheel_diameter` | 0.455 m | tape round the tyre, 142.9 cm / pi, 5 Dec (was 0.36) |
| `wheel_width` | 0.091 m | tape, 3.6 in, 5 Dec |
| `body` | 2.121 x 1.015 x 1.72 m, overhang 0.40 m | tape, 5 Dec. The height is to the top of the lidar, the highest point (the roof is about 1.33 m). The overhang is 17 cm behind the rear tyre + its radius |
| `imu_link` xyz, rpy | 0.49, 0.00, 1.44 m; 0.012, 0.033, 0 rad | xyz 1 Nov; rpy as the lidar's: they share the top disc |
| `lidar_link` xyz, rpy | 0.49, 0.00, 1.52 m; 0.012, 0.033, 0 rad | xyz 1 Nov; pitch 1.9 deg nose down (spirit level, 5 Dec), roll 0.7 deg (the IMU, parked) |
| `gps_link` xyz, rpy | 0.00, 0.00, 1.40 m; 0 | z 1 Nov; one antenna is a point, so its rotation isn't used. x is disputed: the 1 Nov record says 25 cm ([T6.1](#t61-the-frames-against-the-tape)) |
| `radar_link` xyz | 1.74, 0.00, 0.755 m | tape, 5 Dec: 4-5 cm behind the front of the front tyres |
| `camera_left_link`, `camera_right_link` xyz | 0.91, +/-0.235, 1.50 m | tape, 5 Dec: 81 cm behind the bumper, 18.5 in apart |
| `camera_rear_link` xyz | -0.40, 0.017, 1.03 m | tape, 5 Dec: at the rear bumper |
| ground clearance | 0.220 m, a comment only | tape, 1 Nov; nothing reads it |

**Old (3):** `max_steering_angle`, `steer_offset`, `steer_rate`. The 4 Dec drive and a
27 Nov video measured them, but issue #68's stopgap (5 Dec) changed the steering Jrk and
the tie rod. The file keeps the guesses and the old readings in its comments.

**Unmeasured (25):** `max_reverse_speed`, `mass`, `free_wheel_mass`, `centre_of_mass`,
`tyre_grip`, `encoder_counts_per_rev`, `speed_wheels`; every other number under
`actuators:` (tests 3.10-3.12, 4.1-4.5); every number under `brake:` (car day A7, rows
6-8); the radar's and the three cameras' `rpy`.

Measure the car, replace the number and tag it `MEASURED <date>`.

`test_vehicle.py` reads the tags (`vehicle.measurement_tags`). Until T5.5 v2 is done it
only warns, listing every value with no tag and every one still `UNMEASURED` or `OLD`;
set `T5_5_V2_DONE = True` there once v2 is done, and each one fails the test.

## The frames

REP-103 and REP-105 conventions:
- metres and radians;
- x forward, y left, z up;
- angles positive counter-clockwise, so a positive steering angle turns left.

| Frame | Where |
|---|---|
| `base_link` | On the ground, under the centre of the rear axle. Everything is measured from here. |
| `chassis` | The body box, from `body.length/width/height` and `rear_overhang` |
| `imu_link`, `gps_link`, `radar_link`, `camera_left_link`, `camera_right_link`, `camera_rear_link`, `lidar_link` | `sensors.<name>.xyz` (m) and `rpy` (rad), relative to `base_link` |
| `*_steering_joint`, `*_wheel_joint` | Front wheels steer about z; all wheels spin about y |

Why it matters:
- `navsat_transform` uses `base_link -> gps_link` to remove the antenna offset from every
  GPS fix, so measure the antenna itself, not the receiver box. It is mounted over the rear
  axle (Ben, 23 Oct), which is best: a heading error can't move the GPS position, and
  reversing keeps its heading ([Learn: GPS](learn-gps.md#mount-the-antenna-over-the-rear-axle)).
- The EKFs use `imu_link` to rotate IMU readings into the car's frame. If the IMU is
  mounted turned or upside down, its `rpy` must say so, or yaw comes out backwards.

## T6.1: the frames against the tape

**The done-test** ("Project Proposal Current", 9.7): the frames match the tape within
**2 cm and 2°**. **Not met yet**: it needs a final tape session on the car. Nothing in
`vehicle.yaml` changed for T6.1.

The chain: tape → `vehicle.yaml` → URDF → TF.

| Link | How | Result (9 Dec, Betsi) | Kind |
|---|---|---|---|
| tape = `vehicle.yaml` | `tools/measure_map.py --check` (below) | **NOT MET**: the 1 Nov tape is provisional | 📏 provisional tape |
| `vehicle.yaml` = URDF | `test_vehicle.py`: every sensor frame; the wheels on one track | pass | 🧮 code |
| URDF = TF | `tf2_echo` (below) | `imu_link`, `lidar_link`, `gps_link` as `vehicle.yaml`, to 1 mm | 🧮 this laptop, not the car |

What stands in the way:

| Frame | Gap | Needs |
|---|---|---|
| `gps_link` | x: the file says 0 (over the rear axle, Ben 23 Oct), the 1 Nov record 25 cm | a tape to the puck's centre |
| `lidar_link` | z 1.52 m, but the body's top (the lidar's) is 1.72 m; lean and pointing never taped | a tape to the window's middle; a level |
| `imu_link` | its angles are the lidar's (they share the top disc), not taped | a level on the board |
| every sensor | one reading, nobody named | two people, each their own file, agreeing within 1 cm and 1° |

**The wheels (kept on purpose).** The URDF has one `track`, the 0.75 m average of the front
0.650 m and rear 0.850 m, so each wheel frame is 5 cm off sideways (and 1.75 cm high: the
free radius, not the loaded 0.210 m). Nothing steers by the wheel frames, and ego's maths
uses the average. `test_vehicle.py` pins it; the check judges the sensors only. **The team
must accept this**, or ask for a track per axle.

Not part of T6.1 yet: the lidar (no recording with raw clouds) and the wheel encoders
(not fitted).

### Run it

1. Two people each measure on their own and fill their own readings file:
   `pixi run python3 tools/measure_map.py --blank > a.yaml` (the route's steps, then
   `angles:` in degrees, [section 5](measure-the-car.md#5-where-each-sensor-is)).
2. Check both. Each must be within 2 cm and 2° of `vehicle.yaml`, and the two must agree
   within 1 cm and 1°. One file given twice, or a copy, doesn't count. Exit 0 met, 1 over
   2 cm or 2°, 2 incomplete (measure again):

    ```sh
    pixi run python3 tools/measure_map.py --check a.yaml b.yaml
    ```

3. On the car, with the stack up, TF against the same numbers (stock tf2 tools):

    ```sh
    pixi run tools/ros.sh ros2 run tf2_ros tf2_echo base_link imu_link   # then lidar_link, gps_link
    pixi run tools/ros.sh ros2 run tf2_tools view_frames                 # the whole tree, as a PDF
    ```

### The saved views of both EKFs

RViz went on 28 Nov, so Rerun stands in. `tools/ekf_views.yaml` is the saved layout: one
view per filter (local in `odom`, global in `map`) with 9.4's asks: inputs, output, stated
uncertainty, rates, and the GPS fixes beside the estimate.

```sh
pixi run tools/ros.sh python3 tools/ekf_views.py <bag> --out views/run --label "..."
pixi run -e rerun python tools/ekf_views_rerun.py views/run.npz
pixi run -e rerun rerun views/run.rrd views/run-layout.rbl
```

| Recording | Kind | Checks |
|---|---|---|
| 4 Dec drive | 🚗 real | inputs only (no EKF recorded): IMU 200 Hz, frame right; the rest N/A |
| 4 Dec inputs replayed through both EKFs (7 Dec) | 🚗 real inputs, offline filters | yaw rate PASS (slope 0.994); fix to estimate median 0.09 m |
| Ravensim with wheels (7 Dec) | 🖥️ simulated | every check PASS: yaw rate, speed, both front wheels |
| Ravensim, T6.3 run s1 | 🖥️ simulated | every check PASS |

## How to measure

The tape-measure route, step by step, with pictures: [the measuring map](measure-the-car.md#the-measuring-map)
(`pixi run python3 tools/measure_map.py`; `--readings` turns chained readings into these numbers).

1. Park on level ground with the wheels straight.
2. Mark `base_link`: plumb down from the centre of the rear axle and chalk the spot.
3. Measure each item with a tape:
   - **wheelbase:** rear axle centre to front axle centre;
   - **track:** left wheel centre to right wheel centre;
   - **wheel diameter:** across the tyre, loaded;
   - **body:** bumper to bumper, side to side, ground to the top, and the rear overhang
     behind the rear axle;
   - **each sensor:** x forward and y left of the chalk mark, z up from the ground.
4. **Steering limit:** turn to full lock and measure the angle of the inside and outside
   front wheels. The value in the file is the "virtual" centre wheel. A good
   approximation is atan(wheelbase / R), where R is the turning radius to the middle of
   the rear axle. Measure R by driving a full circle at full lock at walking pace.
5. **Mass and centre of mass:** four bathroom scales, then the rear lifted
   (measure-the-car.md, M7 and M7b). See "Weight and balance" below.

## Weight and balance

Ego knows the car's weight (`aav_ego/dynamics.py`). Most of it is guessed today.

| `vehicle.yaml` | Today | Measured by |
|---|---|---|
| `mass` | 181 kg (Ben: about 400 lb) | M7: the four scales added up |
| `centre_of_mass.x` | 0.70 m ahead of the rear axle (a guess) | M7: wheelbase × front ÷ total |
| `centre_of_mass.height` | 0.55 m (a guess) | M7b: the rear lifted, the front weighed again |
| `tyre_grip` | 0.7 g (dry asphalt: 0.7-0.9) | test 4.3: full brake; if the wheels skid, the deceleration in g |
| `actuators.max_accel`, `max_brake` | 1.5 and 3.0 m/s², empty | tests 4.1 and 4.3; 4.9 and 4.10 again with a person aboard |

What ego does with them:

| The load (people, cargo) changes | The load doesn't change |
|---|---|
| how hard the car can speed up: the same motor, more mass | how fast it may take a turn: sliding and tipping don't depend on the mass |
| how hard it can brake, so how far it needs to stop | |
| the energy in a crash: ½ m v² | |

- **Speeding up:** ego never asks for more than the motor can give the loaded car:
  `max_accel × mass ÷ (mass + payload)`.
- **Turns:** ego slows the car so the sideways acceleration stays under 2 m/s², or under
  half of what slides or tips the car if that is lower. It keeps the turn the driver asked
  for and lowers the speed, so the car stays on its path. At full lock (2.86 m) that is
  2.4 m/s: it only matters above the car's 1 m/s, so today in the simulator. Checked in
  Gazebo (22 Oct, `sim_speed:=3`): asked 3 m/s at full lock, ego allowed 2.40 m/s and the
  car held 2.37-2.43 m/s, 1.9-2.0 m/s² sideways.
- **Braking:** never softened. If the load means the brakes can't stop the car as fast as
  ego plans (`max_deceleration`), ego warns at start-up and when the payload changes.
- **Payload** is a parameter (ego.yaml, 0 kg): `ros2 param set /ego payload 80` when
  someone gets in.

Tipping matters on this car: a 75 cm track (the average; 65 cm at the front) is narrow for a 1.5 m tall car. The car tips
when the sideways acceleration reaches g × (track ÷ 2) ÷ (height of the centre of mass):
6.7 m/s² at 0.55 m high, but 3.7 m/s² at 1 m. Ego keeps to half of that.

From M7 and M7b (any unit, as long as all four are the same):

```python
from aav_description import vehicle
v = vehicle.load()['vehicle']
x, height = vehicle.centre_of_mass(v, front=FL + FR, rear=RL + RR,
                                   front_lifted=FL2 + FR2, lift=0.25)   # lift in m
```

## Look at it

You need Jazzy installed and the workspace built: see [Your first day](first-day.md).

```bash
ros2 launch aav_description view.launch.py
```

The developer window's CAR tab (`pixi run dev-window`) shows the car and every sensor frame (red x forward, green y left, blue
z up). Each sensor is an orange box. A slider window moves the steering and wheel joints.

The shapes are only for looking at, and every size comes from `vehicle.yaml`: a red tub
over the wheels, a cabin with a white roof and a seat, a bumper and headlights at the
front, and a white mark on each wheel so you can see it turn. The simulator and the planner use only
the collision shapes: the body's outline between the bumpers, and the four wheels.

![The car model in Gazebo (before 16 Nov)](img/gazebo-car.png)

After editing `vehicle.yaml`, rebuild and relaunch:

```bash
colcon build --packages-select aav_description --symlink-install
```

With `--symlink-install`, later edits to `vehicle.yaml` only need a relaunch.

Two other ways to inspect the model:
- Print the generated URDF: `xacro ros/bringup/aav_description/urdf/aav.urdf.xacro`.
- Draw the frame tree as a diagram: `ros2 run rqt_tf_tree rqt_tf_tree`.

## In Ravensim

Ravensim (`aav_simulator`, [its page](own-simulator.md)) builds the simulated car from the
same `vehicle.yaml`: the wheelbase, the steering's full lock, the outline it hits things
with, and where each sensor sits. So the simulated car turns like the real one. It
publishes its own odometry on `/vehicle/sim/odom`, but no TF: `robot_localization` owns
`odom -> base_link`, exactly as on the car.

Until 16 Nov Gazebo did this job, with `aav.gazebo.xacro` adding its Ackermann steering,
IMU and NavSat plugins ([Gazebo, as it was](history/gazebo-as-it-was.md)).

# aav_peer: one world, many peers

Cars, crowds and watchers share where their bodies are. **Nobody sits in the middle.**
Design: [`docs/designs/2026-12-14_p2p-world.md`](../../../docs/designs/2026-12-14_p2p-world.md).

```text
 car A ── world_link ──┐                    ┌── world_link ── car B
                       ├── domain 101 ──────┤
 crowd (people, cones) ┘   /world/bodies    └── aav_world (only watches)
                           /world/peers
```

## The parts

| Part | Kind | What it does | Switch |
|---|---|---|---|
| `peer-core` | Rust crate, no ROS | bodies; the table (accept, refuse, move to now, hold, drop); the clock check; the map check; walkers and still bodies; virtual things; the rules for hints (`hints.rs`: what I do with what I'm told; `telling.rs`: what I tell; `looking.rs`: a warning fades where my lidar sees past its place) | - |
| `world_link` | node | sends the car's own body to 101; pulls the others' into `/world/virtual/bodies`. `car_kind`: real, virtual, or (RavenBody) drone and robot, whose body goes as `<peer>/drone` (kind DRONE, its height in z) or `<peer>/robot` | `world_peer:=true`; `aav_sim_models` `vehicle.launch.py world_peer:=true` |
| `world_hints` | node | tells the others what this vehicle **sees** (`/world/hints` on 101), and shows it what they see and it doesn't (`/world/warnings`, for screens only). A warning, never a fact: nothing that plans, steers or stops may read it ([the design](../../../docs/designs/2026-12-28_hints-between-vehicles.md)). Runs beside `world_link` | `hints:=true` (`pixi run virtualcar` sets it) |
| `sim_bodies` | node | places those bodies in a virtual car's Ravensim (a drone as `model://drone`, at its height) | `world_peer:=true` (sim only) |
| `pad_link` | node | a controller on any computer (`/world/controllers/<computer>/joy` on 101) drives this **virtual** car, once its page picked it. Refuses the real car's domain, 42 | `pads:=true` (sim only) |
| `sensor_link` | node | a real camera or lidar that another computer shares (`/world/sensors/<computer>/...`) feeds this **virtual** car, as one plugged in here. Refuses domain 42 | `cameras:=from/<computer>`, `lidar:=from/<computer>` |
| `crowd` | node | walks people and stands cones from a course file's `people:` | `pixi run crowd <course>` |
| `virtual_things` | node | turns bodies into a scan, a list and markers that **only add caution** | `virtual_things:=true` |

Every switch is **off by default**. With them off, the car's graph is exactly as before.

## The rules for others' bodies

| Rule | Value |
|---|---|
| refused | another datum; our own peer; a clock off over 250 ms; not on the allow-list (real car); a second boot of a peer that still talks; a body whose id doesn't start with its peer |
| warned | another `chunks.yaml` hash; a clock off 50-250 ms |
| moved to now | constant speed and turn, at most 0.5 s ahead |
| held | 0.5-2 s old |
| dropped | over 2 s old, or `leaving` |
| limits | 200 bodies, nearest first, within 150 m (a virtual car's Ravensim: every body, `whole_map`) |

## Test

```bash
cargo test -p peer-core          # the logic, no ROS (tools/test.sh runs it)
```

## Run it

```bash
pixi run virtualcars mpc mpc --no-cameras     # world_peer:=true, the world on this computer only
ros2 launch aav_bringup sim.launch.py world_peer:=true world_range:=LOCALHOST
```

| Argument | Default | Means |
|---|---|---|
| `world_peer` | `false` | start `world_link` (and `sim_bodies` on a virtual car) |
| `world_range` | `SUBNET` | the world domain's discovery; `LOCALHOST` keeps it on this computer |
| `world_domain` | `101` | the world domain; a test may move it |
| `pads` | `false` | start `pad_link`; `sim.launch.py` then starts the joystick's own nodes with no local pad. `pixi run virtualcar` sets it |
| `hints` | `false` | start `world_hints`. Needs `world_peer:=true`. In the simulator give `things_names:=true` too: a thing that never moved is told only once a camera has named it |
| `virtual_things` | `false` | start `virtual_things` and join its outputs: the stop zone's `virtual` source, the costmap's `virtual_layer`, behaviour's own tracker (only final stops and holds OR'd), at most 8 MPC circles. Needs `world_peer:=true`; then `sim_bodies` stays off (the bodies are virtual, not in Ravensim) |

## Virtual things: only more caution

```bash
ros2 launch aav_bringup sim.launch.py world_peer:=true virtual_things:=true world_range:=LOCALHOST
pixi run crowd --person 8,0 --world LOCALHOST                # a person 8 m along x (map)
ros2 service call /world/virtual/switch std_srvs/srv/SetBool "{data: true}"   # or the web page's Lot button
```

| Rule | How |
|---|---|
| on and off | `/world/virtual/switch` (SetBool), off by default; on only while the car stands (< 0.1 m/s); every answer on `/system/virtual_things` (latched, recorded) |
| a new body | in only beyond the stopping distance + 2 m, or while the car stands; one on the car (0.3 m) is refused |
| the scan | `/safety/virtual/scan`, 1440 rays, `base_link`, stamped with the car's own now; silent if the car's pose is over 0.5 s old |
| silent | behaviour holds (`virtual silent`) when the list goes quiet past `virtual_things_timeout` while on; it lets go by itself once heard again |
| the screens | a purple VIRTUAL bar on the HUD (both faces) and on every tab of the web page (amber: link lost) |

The car file's `world:` block gives `peers` (static peers where multicast is blocked) and,
on the real car only, `accept` (who may add virtual things; empty is nobody).

## Checked

| What | How | Result |
|---|---|---|
| Two links see each other; a stopped one goes in under 2.5 s | `test/test_world_link.py` | passes |
| What one car sees, another is warned of; passed on once; its own eyes win; gone 3 to 6.5 s after the other goes quiet | `test/test_world_hints.py` (a pretend third vehicle for the second-hand part) | passes |
| A warning fades where the lidar sees past it, comes back when it can't, never with 5 m of doubt, and never goes | `cargo test -p peer-core looking`, `test/test_world_hints.py`, `hidden-person --false-one --launch truth_pose:=true` | passes; 3 of 3 drives (31 Dec) |
| Somebody behind a truck: warned 19 to 22 s before its own sensors | `pixi run -e ml hidden-person` | 6 of 6 drives on a quiet Mac (30 Dec) |
| A controller comes through only once picked, and never on domain 42 | `test/test_pad_link.py` | passes |
| Two virtual cars, one pretend controller: held before the pick, no move; picked and held, only that car drives; quiet, it stops in about 1 s, and moves again only once ✕ was let go; the same values for 2 s are a dead pad (`joy_alive`) | `pixi run virtualcar world:=road cameras:=false` and one more from the Garage | as said (29 Dec). A real gamepad, a second computer: **untested** |
| Only the named computer's camera and lidar come through; quiet, so is the car's; never on domain 42 | `test/test_sensor_link.py` | passes |
| A video file and a pretend lidar, shared on one computer | the Garage, `world:=road` | both 10 Hz on the car's topics; no longer shared at 1 m/s, the car stood about 2 s later (29 Dec) |
| Two virtual cars place each other in their own Ravensim, no `aav_world` | `pixi run virtualcars mpc mpc --no-cameras --world test_lot` | each Ravensim had the other's `peer_..._car` (15 Dec) |
| On the campus, 160 m apart at the start | `pixi run virtualcars mpc mpc --loop`, 11 min | both drove (6 and 9 goals); each Ravensim held the other (15 Dec) |
| A crowd's walker on the world domain | `pixi run crowd s-course-walker`, `ros2 topic echo /world/bodies` | `walker-1` there after its 5 s (15 Dec) |
| A crowd's person makes a virtual car go round it | road world, `virtual_things:=true`, `crowd --person 36,0.1`, a goal at x 48 | the car swung 2.3 m out round it (15 Dec) |
| A crowd's line of six people stops a virtual car | the same, six across the road at x 84, a goal at x 96 | stopped at x 80.2, 3.8 m short; backed up, then went round the line's end (15 Dec) |
| `virtual_things` killed: the car holds | `kill -INT` its pid | behaviour said `WAIT: virtual silent` within 3 s (15 Dec) |
| Two computers; the real car | - | **untested** |

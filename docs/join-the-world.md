# Join the world: the vehicle contract

How another team's vehicle (a robot, a drone, another car) joins our world, **without
reading our code**. Version: **contract 1**.

The design: [RavenBody](designs/2026-12-15_raven-body.md), section 6; the messages:
[One world, many peers](designs/2026-12-14_p2p-world.md), section 1.

## Two levels

| Level | Your vehicle | You speak | Status |
|---|---|---|---|
| **A: join the world** | brings its own physics, or is real; shows its body to the others | 2 topics on ROS domain **101** | ✅ written here, built |
| **B: drive in RavenBody** | runs its own stack on our body kit, in its own domain | our car's topic names | outlined below; written in full when a partner team is named (PQ6) |

```text
   your vehicle (your own computer, your own physics)
        │  /world/bodies  (20 Hz: where your bodies are)
        │  /world/peers   (every 2 s: who you are)
        ▼
   ═══════════════ ROS domain 101: bodies only ═══════════════
        ▲                      ▲                      ▲
   our virtual cars       the real car           the world sim
   (draw you in their     (may add you as a      (draws everyone)
    Ravensim: lidar,       virtual thing, only
    cameras see you)       if it accepts you)
```

---

## Level A: join the world

### 1. Where

| Rule | Value |
|---|---|
| ROS 2 | Jazzy; any language with ROS 2 messages |
| domain | **101**, only for these two topics. Never domain 42 (the real car's) |
| discovery | multicast where it works (the car's router); else static peers (`ROS_STATIC_PEERS`: list our computers, we list yours) |
| messages | `aav_interfaces/msg/Body`, `WorldBodies`, `PeerInfo` (copy the three `.msg` files from `ros/interfaces/aav_interfaces/msg/`) |
| clock | the **wall clock** (UTC), kept by chrony; within 250 ms of ours or you are refused (50 ms: a warning) |
| units, frames | metres, radians, seconds; REP-103: x east, y north, z up, in the **map frame** of the shared map |

### 2. Who you are: `/world/peers`

`aav_interfaces/msg/PeerInfo`: reliable, transient local, depth 1. Send it **once at start,
then every 2 s**, and once more with `leaving: true` on a clean stop.

| Field | Put |
|---|---|
| `stamp` | the wall clock, now |
| `peer` | `'<computer>/<name>'`, e.g. `'team-b-laptop/rover-1'`; unique in the world |
| `boot` | a random number at start: a restart is a new boot |
| `kind` | `REAL_CAR` 0, `VIRTUAL_CAR` 1, `CROWD` 2, `DRONE` 3, `WATCHER` 4, `OTHER` 5 |
| `map_id` | the map you drive on: `'campus@3f9a1c2e'` (its folder name @ the first 8 hex of `chunks.yaml`'s sha256) |
| `datum_lat`, `datum_lon` | the map's datum (`chunks.yaml`): **must equal ours**, or every body is refused |
| `physics` | a word for people: `'world'` (real), `'ravensim'`, `'walker'`, your own |
| `contract` | `1` |
| `slow` | true if your physics can't keep real time |
| `ping_peer`, `ping_sent`, `ping_heard` | the clock check: for each peer you heard, the stamp of its last `PeerInfo` and when you heard it (your clock). Empty lists are allowed; then only a clock running ahead is caught |

### 3. Where your bodies are: `/world/bodies`

`aav_interfaces/msg/WorldBodies`: **best effort**, volatile, depth 64. **20 Hz**, one message
with all your bodies.

| Field | Put |
|---|---|
| `stamp` | the wall clock when these poses were true |
| `peer`, `boot` | as in your `PeerInfo` |
| `seq` | counts up by one each message |
| `map_id` | as in your `PeerInfo` |
| `bodies` | each `Body`, below |

| `Body` field | Put |
|---|---|
| `id` | `'<peer>/<body>'`: it **must start with your `peer` and `/`**, or it is refused |
| `kind` | `CAR` 0, `PERSON` 1, `CYCLIST` 2, `CONE` 3, `DRONE` 4, `OTHER` 5 |
| `shape`, `size` | `BOX` 0 or `CYLINDER` 1; length (x), width (y), height (z) in m |
| `pose` | map frame, the body's base: the ground under it, or the bottom of a drone in the air (z = its height) |
| `twist` | map frame: linear x, y, z (m/s), angular z (rad/s) |
| `colour` | `'#rrggbb'`, for the screens |

### 4. What we do with your bodies

| Your body is | Then |
|---|---|
| accepted | moved to "now" at its speed and turn rate, at most 0.5 s ahead |
| 0.5-2 s old | held where the 0.5 s took it |
| over 2 s old, or you leave | dropped |
| a car, a person, a cone, a drone | placed in each virtual car's Ravensim as a model of its kind: its lidar, radar and cameras see it |
| near the real car | only added as caution, and only if the real car's file accepts your peer (`world.accept`); never removes anything |

Refused: another datum; a clock off over 250 ms; an id not starting with your peer; a second
`boot` of a `peer` still talking; on the real car, a peer not in its allow-list.

### 5. Try it

```bash
pixi run world-record                   # record domain 101: is your peer there?
pixi run crowd --person 8,0 --world LOCALHOST   # our own example peer: one person
```

Our peers are the examples: `crowd` (`ros/sim/aav_peer`, `crowd.rs`) and the world link
(`world_link.rs`). Read them to see each field filled in.

---

## Level B: drive in RavenBody (a first robot; the rest waits on PQ6)

Your stack drives our body kit, in **your own** ROS domain (never 42), through
`tools/ros.sh --local`. You speak **our names**, so no new topic area is needed.

**Try it (17 Dec):** `pixi run robot` starts our sample robot, the rover
(`ros/sim/aav_sim_models/robots/rover/`: our own URDF and its vehicle file), alone in
Ravensim, drives a square on `/control/sim/cmd_vel`, and says PASS or FAIL.
`pixi run robot --hold` keeps it running so your stack can drive it.

**Its own namespace (19 Dec):** each vehicle runs under its name (`rover-1` -> `/rover_1`),
so two can share a domain. A robot gets the car's sensor nodes and a TF tree from its URDF:

| Topic | What |
|---|---|
| `/rover_1/sensors/lidar/points` | its URDF's lidar, `lidar_link`, as the car's |
| `/rover_1/sensors/imu/data_raw` | its IMU through `sim_imu`, `imu_link`, as the car's |
| `/rover_1/tf`, `/rover_1/tf_static` | its own tree: odom -> its root link (from its wheels' odometry), then every URDF link (`robot_state_publisher`; the wheels turn) |
| `/rover_1/vehicle/sim/odom`, `truth`, `imu`, `navsat`, `joint_states` | Ravensim's own streams |
| `/clock`, `/control/sim/cmd_vel` | as before: one clock; the command is not namespaced yet |

`pixi run robot` checks it: PASS only if the IMU and the lidar speak and all 7 of the
rover's links are in its tree. Not yet: the GPS's node, `/vehicle/odom`, a namespaced command.

**A drone (17 Dec):** `pixi run drone` starts our sample quad
(`ros/sim/aav_sim_models/robots/quad/`), which flies its mission (take off to 3 m, hold, fly
15 m, land) and shares its body on level A's `/world/bodies` as `DRONE`, height in `pose.z`.
`pixi run drone --watch` opens the world sim beside it. A drone reads all of a twist on
`/control/sim/cmd_vel`: `linear.x` forward, `linear.y` left, `linear.z` up, `angular.z` turn;
with no twist for 0.2 s it hovers.

### The drone's eyes, and landing on a marker

Built and flown in Ravensim, 29 Dec: **0.00 m** off the middle in still air, **0.15 to 0.20 m** in a
gusting 4 m/s wind (it passes within 0.2 and 0.4 m).

![What the drone's camera sees from 3 m, tilted: the printed marker on the road](img/drone-sees-marker.png)

*Drawn by Ravensim's cameras: from 3 m up, tilted.*

| Do | How |
|---|---|
| Land on the marker | `pixi run drone --land`, or **The drone** in the Garage |
| ... in wind | add `--wind 4,0,0 --gusts 1` (m/s: east, north, up; a minus first: `--wind=-4,0,0`) |
| See it fly | add `--watch` |
| Print the marker | [landing-marker.png](img/landing-marker.png): the black square 0.8 m across |

| Step | What the drone does |
|---|---|
| 1. Look | climbs, and flies to roughly where the marker should be |
| 2. Over it | moves above the middle, and turns the marker's way |
| 3. Down | only while it sees the marker |
| Lost it? | climbs and looks again; after three climbs it hovers, and a person decides |
| 4. The last 1.8 m | straight down: this low, leaning into a wind, it may not see the whole marker |
| 5. Down | pushes on the ground, so a gust can't skid it |

The tilt is taken out: each pixel becomes a place on the ground, from the drone's height and
its tilt when the picture was taken, with how unsure that is. It is told where it is by the
simulator; a real drone would have to work that out itself.

| Direction | Topic | Type |
|---|---|---|
| you send | `/control/sim/cmd_vel` | `geometry_msgs/TwistStamped`, reliable, depth 1; base_link frame; no message for 0.2 s = stop. Read by `diff_drive` and `drone` vehicles |
| you send (our car's model only) | `/control/sim/actuator_cmd` | `ackermann_msgs/AckermannDriveStamped` |
| you get | `/sensors/<sensor>/...`, `/vehicle/odom`, `/vehicle/sim/truth` | as on our car ([interfaces](interfaces.md)) |
| you get | `/clock`; TF `odom → <your root>` and your URDF's links on `/<name>/tf` | sim time: run with `use_sim_time` |

Your vehicle is a **vehicle file** (a car file): `body: {urdf: your.urdf}`,
`physics: diff_drive` or `drone`, and its sensor slots. The rest is written with the first
partner team (PQ6).

## Versions

| Contract | What changed |
|---|---|
| 1 (17 Dec) | first: `Body`, `WorldBodies`, `PeerInfo` as above |

A change to any of the three messages bumps `contract`.

# Real sensors, virtual car

Stand in front of a real lidar and camera on a bench, and you stand in front of the virtual
car. It should show you as a thing with a name, and stop. **Nothing real can move**: every
command ends at the simulator.

```text
 real lidar  ─▶ "something 3 m ahead" ─┐
                                       ├─▶ one thing: "person, 3 m" ─▶ the virtual car stops
 real camera ─▶ "person", "stop sign" ─┘
```

## Try it with only a camera (5 minutes)

| # | Do | You should see |
|---|---|---|
| 1 | `pixi run cam-check`, then <http://localhost:8791> | a box named **person** on you |
| 2 | hold up a printed stop sign | a box named **stop sign** |

## The whole thing

You need the Velodyne on its own 12 V supply, a USB-C Ethernet adapter and a camera. **Ask
the hardware lead before taking the lidar off the car.** The adapter's address:
[The Lab on the Mac](lab-on-the-mac.md).

1. Put the lidar level, the camera beside it, both pointing the same way. **Measure the
   lidar's height above the floor.**
2. Start the virtual car (`real_camera:=1` is a USB camera, 0 a MacBook's own):

   ```bash
   pixi run real-sensors real_lidar_height:=1.0 real_camera:=1
   ```

3. In another terminal, look and drive: `pixi run screens`, or `pixi run ravensim` and click
   on the map ahead of the car. The camera's picture, with a name on each thing it knows,
   is in the scene's corner: click it, or press E, to make it big.
4. Step in front, 2 to 3 m from the lidar. The car should stop, and the HUD should draw the
   orange shape with **person**. Step out: it goes on.
5. The same with a stop sign in your hand.

| Argument | Default | Means |
|---|---|---|
| `real_lidar_height` | 1.0 | m, the lidar above the floor |
| `real_from`, `real_to`, `real_width` | 0.8, 6.0, 3.0 | m: the box in front that counts. **A wall inside it blocks the car**: make it smaller than the room |
| `real_camera` | 0 | a camera's number, or a picture or video file |
| `real_camera_view` | 1.2 | rad across the camera's picture. Wrong: the names miss the things |
| `real_lidar_ip`, `real_lidar_port` | 192.168.1.201, 2368 | the lidar |

One real sensor alone works too: `pixi run virtualcar world:=road lidar:=real`. In a car
file: `part: real` in the `lidar` or `cameras` slot.

## On another computer

The lidar is on the bench's laptop and the virtual car on yours. No commands:

| # | On | Do, in its Garage (`pixi run virtualcar` opens it) |
|---|---|---|
| 1 | the bench's laptop | **What this computer shares**: Camera or Lidar, *any virtual car on this network* |
| 2 | yours | **Look for other sensors**: *on this network* |
| 3 | yours | the car: *everyone on this network*, and under Lidar or Cameras **REAL, on** that laptop. Apply |

| | |
|---|---|
| Who can see the camera | **everyone on that network**, until you stop sharing |
| It stops sharing, or the WiFi drops | the car stops, as for an unplugged one |
| The real car | never takes one: the program refuses its domain |
| Tried | on one computer, with a video file and a pretend lidar (29 Dec). **Two computers: not yet** (TODO, the Garage, 6b and 6c) |

## Good to know

| What | Why |
|---|---|
| You move along with the car | the real sensors stand still while the virtual car drives. So it tests "does it stop for me?", not steering round you |
| Farther than about 3 m, the car creeps | it drives up to you, and you stay as far away as before |
| The sign in your hand | the camera names it; the lidar sees you and the sign as one thing |
| Unplug the real lidar | the car stops: it never drives on half its eyes |
| A still picture as the camera | the watchdog calls it FROZEN and stops the car. Use a video |

## What is tested

`pixi run real-sensors-check --person <picture> --alone --approach 12 --sign <picture>`: a pretend Velodyne through
the real one's driver, and a picture with a camera's grain.

| Checked, 28 Dec, Ben's MacBook | Result |
|---|---|
| nobody there: it drives | yes |
| a person 2.8 m ahead of the lidar, seen by both | stopped in 1.4-1.5 s for the **person**, stayed, then went on |
| a person, seen by the camera **alone** (`--alone`, 30 Dec) | stopped in 1.4 s for the **person**, stayed, then went on |
| a person standing still 12 m away, seen by the camera **alone** (`--approach 12`, 30 Dec, one run) | listed from 11.6 m; slowed over the last 1.0 m, stopped **3.0 m** from the bumper, stayed 10 s, then went on |
| a stop sign, seen by the camera alone | stopped in 1.1-1.2 s for the **sign**, waited, then went on |
| the lidar unplugged | stopped: lidar STALE |
| The real Velodyne, a live camera, a real person | [[untested]] |

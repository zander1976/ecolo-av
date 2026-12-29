# The Lab on the Mac

The real lidar and a camera on a MacBook, without the Orin. Map the room, bake it, then
walk in front of the car: the lidar finds you, the camera names you.

```
Velodyne ──Ethernet, UDP 2368──▶ Mac: driver ─▶ cubes ─▶ things ─▶ web page (Lab, Bench)
USB camera ─────────USB───────▶ Mac: picture ─▶ detector (Core ML) ─┘  "person"
```

Nothing here can move the car: no ESP32, no spine, no twist_mux. The pedal and steering
cards stay off.

## 1. Plug in

| What | How |
|---|---|
| Lidar | Its Ethernet cable straight into the Mac (a USB-C Ethernet adapter). Not through the car's switch while the Orin is on it |
| Lidar power | Its own 12 V box, as on the car |
| Mac's Ethernet | System Settings → Network → the adapter → Details → TCP/IP: **Manually**, IP **192.168.1.140**, mask **255.255.255.0**, no router |
| Mac's WiFi | Off if it is also on a 192.168.1.x network (the car's), so the packets come in by the cable |
| USB camera | Into a USB port. A MacBook's own camera is number 0; the USB one is **1** |

Why 192.168.1.140: the lidar (192.168.1.201) sends its packets to the Orin's address.
On a cable of its own, the Mac takes that address. Never with the Orin on the same network.

## 2. Check the packets arrive

```sh
nc -ul 2368 | head -c 3000 | wc -c        # 3000 within a second: packets arrive
```

| You see | Do |
|---|---|
| 3000 | go on |
| nothing | see [No lidar points](#no-lidar-points) |

Press Ctrl-C if it waits. `nc` must stop before the next step: only one program can hold
port 2368.

## 3. Start the Lab

In `~/Code/ecolo-av`, on the branch `lab-mac`:

```sh
git switch lab-mac && pixi run build       # once
pixi run lab-mac camera:=1                 # the lidar and the USB camera
```

| You see | Means |
|---|---|
| macOS asks "accept incoming network connections?" | **Allow** (the lidar's packets) |
| macOS asks for the camera, once | **OK** (for the Terminal) |
| `the detector: rust` | RF-DETR on Core ML |

`pixi run lab-mac` alone: the lidar only, no camera opens.

Open <http://localhost:8780> in a browser.

## 4. Map the room

**Places** tab → **Lab**. Nobody in front of the car, nothing moving.

| Step | Press | See |
|---|---|---|
| 1 | **RECORD** (30 s) | the count of cubes rise; wait for the end |
| 2 | **RECORD** again (2 or 3 passes) | "room pass 2" |
| 3 | **BAKE** | "room baked: N still" |

The room is saved in `maps/scenes/lab/scene.yaml`, its 0.25 m voxels in `voxels/`;
`session.log` beside it. Start `lab-mac` again after a bake if you want the voxel map's
"new" cubes (what is not in the room) too.

## 5. Walk in front

**Tests** tab → **Bench** → the **Monitor** card. The coloured squares are the voxel map
(SHOW VOXEL MAP, on by default); grey is the baked room.

| Step | Do | See |
|---|---|---|
| 1 | Stand still, 2-4 m ahead | an **orange pill** where you are, within 1 s |
| 2 | Walk across slowly | the pill follows |
| 3 | Step into the camera's view | the pill is named **person** |
| 4 | Walk away | the pill goes within 3 s |

The name needs the camera to point the way the car faces, as the front left camera does.
Its lens is a guess (`camera_fov:=1.2` rad, 69°), not a calibration (Q22): a name may come
late or not at all at the picture's edge.

## The camera alone: pixi run cam-check

No lidar needed. The camera, the detector, and a page with the boxes and the numbers.

```sh
pixi run cam-check                 # the MacBook's own camera
pixi run cam-check --camera 1      # a USB camera
```

Open <http://localhost:8791>. The line at the top: pictures a second, ms from picture to
boxes, what it sees now, people now, most people at once. Ctrl-C stops it, and the camera
closes. It saves no pictures.

| Step | Do | See |
|---|---|---|
| 1 | Stand in front | a box named **person** |
| 2 | Walk left, then right | the box follows you |
| 3 | A second person steps in | **people now 2** |
| 4 | Hold up a phone, a cup, a bottle | **cell phone**, **cup**, **bottle** |
| 5 | Everyone leaves | **nothing**; people now 0 |

What it measured on Ben's MacBook (15 Dec, the page open): 10 pictures a second (the
camera's rate here), 44 ms from picture to boxes (95 %: 52 ms); the model alone on Core
ML: 8.9 ms a picture (`pixi run measure onnx`; the CPU: 25.8 ms). A box counts in "people
now" only once it is in 3 pictures in a row.

## No lidar points

| Check | How |
|---|---|
| The lidar is on | its own page: <http://192.168.1.201> (Mac on 192.168.1.x) |
| Where it sends | that page's **Host (Destination)**: the Mac's address, or 255.255.255.255 |
| Packets on the cable | `sudo tcpdump -n -i en7 udp port 2368 -c 5` (the adapter's name: `networksetup -listallhardwareports`) |
| The firewall | System Settings → Network → Firewall: allow `velodyne_driver_node`, or turn it off for the test |
| Another lidar address | `pixi run lab-mac lidar_ip:=<its address>` |
| Points in ROS | `pixi run tools/ros.sh --local ros2 topic hz /sensors/lidar/points` (10 Hz) |

Changing the lidar's own settings is the hardware lead's call: ask first.

## Without the hardware

The same profile, with the pretend lidar and a picture (what was tested, 15 Dec):

```sh
pixi run python3 tools/fake_vlp16.py --ahead 20 --width 0.01 --ring 8   # a round room
pixi run lab-mac lidar_ip:=127.0.0.1 lidar_port:=2369 camera:=<a picture of a person>
# RECORD twice, BAKE: no things. Then a person 3 m ahead:
pixi run python3 tools/fake_vlp16.py --ahead 3 --width 0.5 --ring 8
```

| Checked | Result |
|---|---|
| lidar, cubes, picture | 10 Hz each |
| detector on the picture | person, 0.96 |
| 2 passes, bake | 286 still cells; then no things |
| the post 3 m ahead | one thing, 3.4 m ahead, named person |

With the car's own lidar, recorded on 21 Nov (its packets played back, in a loop):

```sh
pixi run lab-mac lab:=/tmp/lab-try
pixi run tools/ros.sh --local ros2 bag play -l bags/lidar-bag-2026-11-21-1511 \
    --remap /velodyne_packets:=/sensors/lidar/packets
```

lidar OK, 2 passes, baked 572 still cells and 1510 voxels; the Monitor drew the voxel map
over the baked room (15 Dec).

Not tested: the Velodyne itself on a Mac, a USB camera, a real person walking.

## Arguments

| Argument | Default | Means |
|---|---|---|
| `camera` | none | none, a camera's number, or a picture or video file |
| `lidar_ip`, `lidar_port` | 192.168.1.201, 2368 | the lidar |
| `camera_fov` | 1.2 | the camera's view across, rad |
| `lab` | `maps/scenes/lab` | where the baked room goes |
| `port` | 8780 | the web page |

The launch file: `ros/bringup/aav_bringup/launch/lab.launch.py`.

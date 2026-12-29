# ONNX models from Rust

Train in PyTorch; run the model as **ONNX**, from Rust, with ONNX Runtime (Ben, 16 Nov,
TODO 243). First on a Mac through Core ML; on the Orin later through TensorRT. Since 17 Dec the Rust detector on a Mac skips ONNX Runtime and runs its `.mlpackage` through Core ML itself ([detector test](detector-test.md#the-rust-detector-on-core-ml-itself-17-dec)).

Two models, end to end, each beside the Python one:

| Model | From Rust | Switch |
|---|---|---|
| the **RF-DETR Nano detector** (the stop signs) | the node `aav_detector` | the only detector since 17 Dec (the Python removed) |
| the **learned lane finder** (TODO 262b, ours, trained here) | the node `aav_lane_finder_learned` | `lane_finder_impl:=learned` |

Ben, 19 Nov: "if it works on a mac it should work there correct?" Mostly: **one `.onnx`
per model**; what Core ML runs whole is the best guess of what TensorRT will. So every
model is checked here first: `pixi run measure onnx`.

## Every model: `pixi run measure onnx`

Ben's MacBook (M4 Max), 19 Nov, ONNX Runtime 1.31; median of 30 runs, after 5 warm-up
runs; the model alone. "Answers" against the CPU's float32 file.

| Model, file | Provider | Answers | Nodes on the provider | Fell back to the CPU | ms |
|---|---|---|---|---|---|
| detector, FP32 | CPU | the reference | all | - | 25.9 |
| detector, FP32 | Core ML | same (IoU 1.0000) | 802 of 808 (99.3 %), 2 pieces | Expand 2, GatherElements 2, TopK 1, Unsqueeze 1 | 9.6 |
| detector, FP32 | PyTorch (`mps`) | same (IoU 1.0000) | | | 15.8 |
| detector, FP16 | CPU | within (IoU 0.978) | all | - | 52.6 |
| detector, FP16 | Core ML | **out**: 7 boxes lost | 860 of 871, 5 pieces | Cast, Greater, Less, Not... | 9.6 |
| lanes, FP32 | CPU | the reference | all | - | 11.4 |
| lanes, FP32 | Core ML | same (0.00 px) | **59 of 59, 1 piece** | nothing | **2.4** |
| lanes, FP32 | PyTorch (`mps`) | same (0.00 px) | | | 5.5 |
| lanes, FP16 | CPU | within (0.06 px) | all | - | 10.8 |
| lanes, FP16 | Core ML | within (0.04 px) | **63 of 63, 1 piece** | nothing | **1.3** |

| Verdict | Detector | Lanes |
|---|---|---|
| `measure onnx` | **FAIL** (its FP16 on Core ML); FP32 alone: WARN (6 nodes on the CPU) | **PASS**: both files whole on Core ML, in tolerance |
| TensorRT's chance (a guess, untested) | good: 6 shape steps on the CPU | good: a ResNet-18 and two dense layers |

The rules (the same for FP16): the detector, every box over 0.5 has a twin, IoU ≥ 0.95,
score within 0.02 (7 test pictures); the lanes,
5 Ravensim frames and 30 held-out pictures, 98 % of the rows' "a line here?" the same and
every column within 3 px. PASS: in
tolerance and whole on the provider; WARN: in tolerance, some nodes on the CPU; FAIL: out
of tolerance, or it can't run. `--json FILE` keeps it all.

The same from Rust, any model: `cargo run --release -p onnx-session --features coreml
--example measure -- <model.onnx>` (in `ros/perception/aav_detector`).

## The diffusion planner (removed 13 Dec)

Its model ran whole on Core ML from Rust (19 Nov: 9.7 ms a plan, against 63-87 on the
CPU). The trial never beat the base and went on 13 Dec; its code and its numbers are in
the tag `save/diffusion-2026-12-13`.

## FP16

`tools/export_model.py --format onnx --fp16` (the detector; ONNX Runtime's converter)
writes `*_fp16.onnx`: half precision inside, float32 in and out.

| Core ML's units | detector FP32 | detector FP16 | lanes FP32 | lanes FP16 |
|---|---|---|---|---|
| all (what we ask) | 9.7 | 9.7 | 2.5 | **1.2** |
| CPU and GPU | 9.8 | 8.9 | 2.4 | 2.1 |
| CPU and **Neural Engine** | 28.8 | **9.6** | 4.8 | **1.2** |
| CPU only | 28.8 | 19.8 | 4.7 | 3.0 |

- **The Neural Engine runs the FP16 detector** (9.6 ms against the CPU's 19.8) but not the
  FP32 one.
- **The Neural Engine runs the FP16 lane finder** too, whole: 1.2 ms, half the GPU's FP32
  time, within 0.04 px; with all units Core ML picks it itself.
- **On this Mac FP16 buys nothing** for the detector: with all units Core ML
  picks the GPU, 9-10 ms either way.
- **The detector's FP16 loses boxes on Core ML** (fine on the CPU): keep FP32 on the Mac.
  On the Orin, TensorRT makes its own FP16 from the FP32 file (`trt_fp16_enable`), so the
  FP16 files are only for checking.

```
PyTorch (.pth) ──export──► ONNX (.onnx) ──► ONNX Runtime ──► Core ML    (a Mac: GPU)
   training                 one file          (ort crate)  ├► CPU        (anywhere)
                                                           └► TensorRT  (the Orin: untested)
```

## Why

| Before (Python, removed 17 Dec) | With ONNX from Rust |
|---|---|
| one export per runtime: `.mlpackage` (Mac), `.engine` (Orin) | one `.onnx`; the runtime picks the hardware |
| PyTorch and rfdetr in the `ml` environment, 2 GB | one Rust binary; ONNX Runtime linked in on a Mac, opened at start on Linux |
| a Python node | a Rust node, as the rest of our hot paths (`aav_voxels`, `aav_ego`) |

## How

| Step | Command |
|---|---|
| 1. the model | `pixi run get models` (gets `models/rf-detr-nano.pth`) |
| 2. export | `pixi run -e ml python3 tools/export_model.py --format onnx` |
| 3. check it | `pixi run -e ml python3 tools/onnx_check.py --time 30` |
| 4. run it | `pixi run virtualcar world:=road perception:=true` |

The ONNX file:

| | |
|---|---|
| file | `models/rf-detr-nano.onnx`, 108 MB, **not in git** (`models/` is ignored) |
| made by | rfdetr 1.11's `model.export()`, PyTorch 2.13, in 5 s |
| opset | 17 (ai.onnx), IR 8; 1,424 nodes (808 after ONNX Runtime's clean-up) |
| input | `input`: float32 (1, 3, 384, 384): RGB, 0-1, ImageNet mean and spread |
| outputs | `dets` (1, 300, 4): centre x, centre y, width, height, 0-1; `labels` (1, 300, 91): logits, COCO's numbers |

## Same boxes?

Seven saved pictures: Ravensim's front camera at 5, 10, 14 and 18 m from the stop sign
(simple and pretty graphics), and a photo. Every box has a twin of the same label.

| Against PyTorch | Worst IoU | Worst score gap |
|---|---|---|
| Python, ONNX Runtime, CPU | 1.0000 | 0.0000 |
| Python, ONNX Runtime, Core ML | 1.0000 | 0.0000 |
| Python, Core ML (`.mlpackage`, today's Mac path) | 1.0000 | 0.0000 |
| **Rust**, ONNX Runtime, CPU (against the Python's) | 0.9999 | 0.0000 |
| **Rust**, ONNX Runtime, Core ML (against the Python's) | 0.9999 | 0.0000 |

The test asks for IoU ≥ 0.95 and scores within 0.02 (`cargo test --features ort,coreml`).

!!! warning "ort's default adds Core ML"
    `ort` 2.0.0-rc.15, on any Mac, quietly adds Core ML in its older, half-precision
    format, even to a "CPU" session: boxes then moved by up to 2 % (IoU 0.978). We switch
    that off (`AutoDevicePolicy::PreferCPU`): only the provider asked for runs.

## How fast?

Ben's MacBook (M4 Max), 17 Nov; 640 x 360 pictures; each time includes the resize and
the decode; median of 150, after 5 warm-up runs. Other work was running (load 3-5).

| Runs | ms per picture |
|---|---|
| Python, PyTorch on the GPU (`mps`): today's default | 14.7 |
| Python, Core ML `.mlpackage` (coremltools) | 11.0 |
| Python, ONNX Runtime, Core ML | 12.8 |
| Python, ONNX Runtime, CPU | 30.9 |
| **Rust, ONNX Runtime, Core ML** | **8.0** (90 % under 8.4) |
| Rust, ONNX Runtime, CPU | 31.3 |

Starting up, Rust: the CPU 0.1 s; Core ML 29 s the first time (it compiles the model), then
5.6 s (its compiled model kept in `models/rf-detr-nano.cache/`).

### Where Core ML runs it

| Core ML's units | ms per picture | So |
|---|---|---|
| all (what we ask) | 8.0 | |
| CPU and GPU | 9.2 | ≈ all: **the GPU does the work** |
| CPU and Neural Engine | 28.1 | ≈ the CPU alone: the Neural Engine takes none of it |
| CPU only | 28.0 | |

ONNX Runtime's log: Core ML takes **802 of the 808 nodes**, in 2 pieces; the CPU runs the
other 6 (shape steps). The Neural Engine works in half precision; this model is full
precision, so Core ML keeps it on the GPU. A half-precision export might reach the Neural
Engine: [[later]].

## In the simulator

`pixi run -e ml sim-check --perception`, Ravensim's road world, 17 Nov: all 10 checks pass
with either detector. The node's own log (a whole picture: in, model, boxes, the picture
with boxes out), while Ravensim draws its cameras on the same GPU:

| Detector | First saw the sign | Locked (score) | Stood still | ms a picture in the sim |
|---|---|---|---|---|
| Python, PyTorch on the GPU (today) | x = 5.8 m | 18.5 m (0.93) | 4.3 m before it | 24-29 |
| Rust, Core ML | x = 6.1 m | 18.5 m (0.92) | 4.3 m before it | 18-19 |

Its first start there took 34 s (Core ML compiling; a model at a new path compiles again).

## ONNX Runtime on the Orin

On Linux the detector links no ONNX Runtime (17 Dec): ort's `load-dynamic` opens
`libonnxruntime.so` when the node starts, from `ORT_DYLIB_PATH`. `detector.launch.py`
sets it from the first of these that exists (`vehicle.onnxruntime_places`):

| # | Where | Who puts it there |
|---|---|---|
| 0 | `ORT_DYLIB_PATH`, if already set | you |
| 1 | `~/aav-jazzy/onnxruntime/lib/libonnxruntime.so` | `car_install.sh`, from the car kit |
| 2 | `vendor/onnxruntime/lib/` in the repo | you, by hand |
| 3 | the Pixi environment's `lib/` | a conda `onnxruntime` package (none today) |
| 4 | `/usr/local/lib`, `/usr/lib/aarch64-linux-gnu`, ... | the system |

None: the detector part is skipped with a warning, NO CAMERA on the screens, the car
starts.

### Which provider: TensorRT, then CUDA, then the CPU

`device:=auto` tries each in turn (`onnx-session`'s `Provider::candidates` and
`first_that_opens`, tested without ROS), keeps the first that opens, and logs once:

```text
[object_detector_orin] TensorRT didn't open, so not on it: <why>
[object_detector_orin] RF-DETR (models/rf-detr-nano.onnx) on cuda (auto) ...
```

`device:=tensorrt` (or `cuda`, `cpu`) asks for one only: the node stops if it can't open.

### The Jetson build (JetPack 7.2): no download yet

Checked on 17 Dec: **nobody publishes an ONNX Runtime with TensorRT and CUDA for JetPack 7.2**
(L4T r39.2, CUDA 13.2, TensorRT 10.16, the Orin's sm_87):

| Source | Has |
|---|---|
| Jetson AI Lab's index (pypi.jetson-ai-lab.io) | JetPack 6 (CUDA 12.6-12.9) wheels, and `sbsa/cu130` (Thor), not the Orin on CUDA 13 |
| Microsoft's releases, PyPI's `onnxruntime-gpu` | x86_64 only |
| pyke's builds (`ort`'s downloads) | not for JetPack |
| github.com/straga/jetson-jp7-onnxruntime (MIT) | the build script for JetPack 7.2, 1.23.0, sm_87; no files to download |

So it is **built once, on the Orin**, and the tarball kept for the car kit. [[untested]]
Never run yet; the steps follow ONNX Runtime's own build docs and straga's script.

| # | On the Orin (JetPack 7.2), as your user | Expect |
|---|---|---|
| 1 | `sudo apt install -y build-essential git cmake ninja-build python3-dev python3-numpy` (cmake 3.28 or newer: Ubuntu 24.04's) | installed |
| 2 | 8 GB of swap if it has none: `sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile` | `free -h` shows it |
| 3 | `git clone --recursive --branch v1.23.0 https://github.com/microsoft/onnxruntime ~/onnxruntime-src` | the source |
| 4 | `cd ~/onnxruntime-src && ./build.sh --config Release --build_shared_lib --parallel 6 --skip_tests --use_cuda --cuda_home /usr/local/cuda --cudnn_home /usr/lib/aarch64-linux-gnu --use_tensorrt --tensorrt_home /usr/lib/aarch64-linux-gnu --cmake_extra_defines CMAKE_CUDA_ARCHITECTURES=87 onnxruntime_BUILD_UNIT_TESTS=OFF` | 2-4 hours; `build/Linux/Release/libonnxruntime.so` and `libonnxruntime_providers_{shared,cuda,tensorrt}.so` |
| 5 | `mkdir -p ~/ort-kit/lib && cp -P build/Linux/Release/libonnxruntime*.so* ~/ort-kit/lib/ && tar -czf ~/onnxruntime-1.23.0-jp7.2-aarch64.tar.gz -C ~/ort-kit lib` | about 300 MB |
| 6 | copy that tarball to the computer that makes the kit: `vendor/car-kit-cache/onnxruntime-jetson/` | `pixi run car-kit` says `onnxruntime-1.23.0-jp7.2-aarch64.tar.gz` |
| 7 | `car_install.sh` on the Orin | `ONNX Runtime: ... into ~/aav-jazzy/onnxruntime/lib` |
| 8 | `pixi run car orin`; the detector's log | `on tensorrt (auto)`; the first start builds the engine (minutes) into `models/rf-detr-nano.cache/tensorrt/`, the next start reads it |

- Version: 1.23 or newer (the `ort` crate asks for API 22 or newer: `api-22`).
- A new JetPack (another CUDA or TensorRT) needs a new build, and the engine cache
  deleted.
- **TODO (TODO 2a):** run steps 1-8 on the Orin after the reflash (Q24); keep the
  tarball where the team can reach it (not in git: 300 MB); write the times here.
- If Jetson AI Lab or NVIDIA publishes a JetPack 7 build for the Orin, use it instead and
  pin its checksum in `car_kit.sh`.

### Still untested on the Orin

| What | State |
|---|---|
| The Rust detector, Linux aarch64 | [[untested]] builds (`cargo check` and `clippy` for aarch64 Linux); never run on the Orin |
| TensorRT's engine cache | ready: FP16 on, the engine and the timing cache beside the model: `models/<model>.cache/tensorrt/`. The first start builds them (minutes) |
| What TensorRT will take | a guess from Core ML: the detector all but 6 shape steps; the lane finder whole |

## Licences

| Part | Licence |
|---|---|
| ONNX Runtime (Microsoft) | MIT |
| `ort` crate (pyke) 2.0.0-rc.15 | MIT or Apache-2.0 |
| ONNX, onnxscript | Apache-2.0, MIT |
| RF-DETR (Roboflow), the model and its weights | Apache-2.0 |

All in [acknowledgements](acknowledgements.md).

## Next

| Model | When |
|---|---|
| the detector's FP16 on Core ML (boxes lost) | if the Neural Engine is wanted on a Mac |
| the lane finder (once it is a model) | later |

## Where the Rust detector is built

| Computer | Built? | ONNX Runtime |
|---|---|---|
| macOS | yes | linked in (pyke's build, downloaded by `ort` the first build), with Core ML |
| Linux: CI, the car kit, the Orin | yes, since 17 Dec | none at build time: opened when the node starts (above) |

Until 17 Dec Linux didn't build it: on 17 Nov ort's downloaded ONNX Runtime didn't link
with conda's gcc on GitHub's Linux runners, and the car kit installs offline. Opening the
library at start removes both problems, so the Python detector could go (tag
`save/camera-stream-detector-py-2026-12-17`).

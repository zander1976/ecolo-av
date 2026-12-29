#!/usr/bin/env bash
# Measure how well something works: the path followers, the timing, the camera stream,
# an A-to-B run, or the bandwidth of a running system.
#
# usage: tools/measure.sh <what> [args]   (pixi run measure <what>)
#
#   controllers  drive the MPC (and the trials) over the same routes in
#                Ravensim, headless, and compare them (about 15 min; docs/controllers.md)
#   timing       are messages on time? Ravensim parked, then driving (about 10 min; docs/mac.md)
#   stream       the camera stream end to end, without the car (pixi run get mediamtx first;
#                docs/camera-pipeline.md)
#   atob         score A-to-B runs from bags or CSVs (docs/a-to-b.md)
#                (Ravensim; the road world or the campus; docs/perception.md)
#   would        where you and the computer differed, from a drive with ONLY TALKS on
#   where        how far off the wheels, GPS, the lidar's map and the mix are, against tape
#                marks: one recording and a CSV of marks (jobs P13, H20)
#   bandwidth    every topic of a running system: Hz, size, MB/s (docs/bandwidth.md)
#   onnx         every ONNX model in models/ on each provider here (the CPU, Core ML...):
#                the same answers, how much of the graph, ms; PASS/WARN/FAIL, --json
#                (the ml environment, no ROS: docs/onnx.md)
#
# All but bandwidth start or read a simulator on this computer only (tools/ros.sh
# --local), so they never reach a real car. bandwidth measures whatever runs on this ROS
# domain: the car too.
# Each script's own --help lists its options.
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

usage() {
  echo "usage: pixi run measure <controllers|timing|stream|atob|would|where|bandwidth|onnx> [args]" >&2
  echo "  controllers  the MPC (and the trials) in Ravensim (about 15 min)" >&2
  echo "  timing       are messages on time? Ravensim parked, then driving (about 10 min)" >&2
  echo "  stream       the camera stream end to end, without the car" >&2
  echo "  atob         score A-to-B runs: pixi run measure atob <bag or CSV>..." >&2
  echo "  would        where you and the computer differed: pixi run measure would <bag>" >&2
  echo "  where        each way of knowing against tape marks: where <bag> --marks <csv>" >&2
  echo "  bandwidth    every topic of a running system: Hz, size, MB/s" >&2
  echo "  onnx         every ONNX model: Core ML against the CPU, coverage, ms (no ROS)" >&2
  echo "  add --help after one for its options" >&2
  exit 2
}

[[ $# -ge 1 ]] || usage
what=$1
shift
case "$what" in
  controllers) exec tools/ros.sh --local python3 tools/controller_compare.py "$@" ;;
  timing)      exec tools/ros.sh --local python3 tools/timing_test.py "$@" ;;
  stream)      exec tools/ros.sh --local python3 tools/stream_check.py "$@" ;;
  atob)        exec tools/ros.sh --local python3 tools/atob_score.py "$@" ;;
  would)       exec tools/ros.sh --local python3 tools/would_have.py "$@" ;;
  where)       exec tools/ros.sh --local python3 tools/where_score.py "$@" ;;
  bandwidth)   exec tools/ros.sh python3 tools/bandwidth.py "$@" ;;
  onnx)
    if [[ ! -x .pixi/envs/ml/bin/python ]]; then
      echo "no ml environment: pixi install --locked -e ml, once" >&2
      exit 1
    fi
    exec .pixi/envs/ml/bin/python tools/onnx_measure.py "$@" ;;
  *) usage ;;
esac

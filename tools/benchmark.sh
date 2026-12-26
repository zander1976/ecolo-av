#!/usr/bin/env bash
# The hot paths timed with criterion (0.8; P4 in 0.7), so a slowdown shows the day it lands:
# one voxel-map cloud, an NDT match, the costmap's updates, the planner's legs, an MPC tick.
# criterion keeps each run in target/bench/criterion and says how far the next one moved
# ("change: ... Performance has regressed" or "improved"); each run also goes into the one
# store of results (tools/results.py), which keeps them all. Run it on a quiet computer,
# alone: two at once time each other. No ROS.
#
# --flame (0.7, P3): each one's flame graph instead: its benchmarks run 10 s under samply,
# the sampling profiler (cargo install --locked samply), into ~/aav-tests/flame/; open one
# with `samply load FILE` (the Firefox Profiler, in the browser, from this computer only).
# Each function's own share of the time goes into the store of results too (`hot/...`).
# On a Mac samply can't attach to a running node (macOS refuses it the task port), so the
# hot paths are profiled here, through their benchmarks; a running node on Linux or the
# Orin with `perf record -g -p PID`.
#
# usage: pixi run benchmark [--flame] [voxel|ndt|costmap|planner|mpc]...   (none: all five)
#        pixi run benchmark mpc -- --save-baseline before         (criterion's own flags after --)
set -uo pipefail
cd "$(dirname "$0")/.."
root=$PWD

# name, folder (a Cargo workspace), package
BENCHES="
voxel ros/perception/aav_voxel_map voxel-map-core
ndt ros/pose/aav_ndt ndt-core
costmap ros/plan/aav_costmap costmap
planner ros/plan/aav_planner lattice-planner
mpc ros/control/aav_mpc mpc-core
"

flame=false
if [[ ${1:-} == --flame ]]; then
  flame=true; shift
  if ! command -v samply >/dev/null; then
    echo "benchmark --flame: needs samply: cargo install --locked samply" >&2
    exit 2
  fi
fi
names=()
while [[ $# -gt 0 && $1 != -- ]]; do
  if ! grep -q "^$1 " <<<"$BENCHES"; then
    echo "benchmark: no $1: voxel, ndt, costmap, planner, mpc" >&2
    exit 2
  fi
  names+=("$1"); shift
done
[[ ${1:-} == -- ]] && shift
[[ ${#names[@]} -eq 0 ]] && names=(voxel ndt costmap planner mpc)

export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-$root/target/bench}
flames=$HOME/aav-tests/flame
failed=()

# One package's benchmarks under samply, 10 s each, into $flames/<name>-<time>.json.gz.
flame() {
  local name=$1 dir=$2 package=$3 exe out
  shift 3
  exe=$(cd "$dir" && cargo bench --locked -q -p "$package" --no-run --message-format=json |
    grep '"kind":\["bench"\]' | grep -o '"executable":"[^"]*"' | tail -1 | cut -d'"' -f4)
  [[ -x $exe ]] || return 1
  mkdir -p "$flames"
  out=$flames/$name-$(date +%Y%m%d-%H%M%S).json.gz
  samply record --save-only --unstable-presymbolicate -o "$out" -- "$exe" --bench \
    --profile-time 10 "$@" || return 1
  # Its hot functions into the store of results (the Performance page's drill-down).
  python3 "$root/tools/results_import.py" flame "$out" --package "$package" ||
    echo "benchmark: $name's hot functions not stored" >&2
  echo "the flame graph: samply load $out"
}

for name in "${names[@]}"; do
  read -r _ dir package <<<"$(grep "^$name " <<<"$BENCHES")"
  echo "== $name ($package)"
  if $flame; then
    flame "$name" "$dir" "$package" "$@" || failed+=("$name")
  else
    since=$(date +%s)
    if (cd "$dir" && cargo bench --locked -q -p "$package" -- "$@"); then
      # Into the one store of results (0.9): criterion keeps only the last run, the store
      # keeps them all. Never fails the benchmark.
      python3 "$root/tools/results_import.py" criterion "$CARGO_TARGET_DIR/criterion" \
        --package "$package" --since "$since" || echo "benchmark: $name not stored" >&2
    else
      failed+=("$name")
    fi
  fi
done
if [[ ${#failed[@]} -gt 0 ]]; then
  echo "benchmark: failed: ${failed[*]}" >&2
  exit 1
fi

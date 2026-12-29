#!/usr/bin/env bash
# The running graph against the contract (tools/check_graph.py), looking where the car is:
#
#   pixi run check virtual      # and turtle, sim, road, spine, bench, replay: this computer only
#   pixi run check car          # the network
#
# The stand-ins keep to this computer (tools/ros.sh --local). Looked for over the network,
# as every profile was until 29 Dec, a virtual car that was fine came out as "70 failed".
#
# Portable: bash 3.2 (a Mac), no GNU-only flags.
cd "$(dirname "$0")/.." || exit 1
profile=${1:-turtle}
case "$profile" in
  car) exec tools/ros.sh python3 tools/check_graph.py --profile "$profile" ;;
  *) exec tools/ros.sh --local python3 tools/check_graph.py --profile "$profile" ;;
esac

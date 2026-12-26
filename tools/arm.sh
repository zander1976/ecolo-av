#!/usr/bin/env bash
# A person lets the car drive: /spine/arm, on today's UART car and the CAN spine alike.
#
# usage: tools/arm.sh [off] [--sim]   (pixi run arm)
#
#   (nothing)  arm: ego's commands reach the actuators from now on
#   off        disarm: every frame is a stop
#   --sim      a simulator on this computer only (tools/ros.sh --local)
#
# Look at the car first. An e-stop, or the commands stopping, disarms it again. The bridge
# refuses, with the reason: in an e-stop, while the safety gate is shut, before the boot
# self-test says READY, or while ego sends nothing.
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

on=true
ros="tools/ros.sh"
for word in "$@"; do
  case "$word" in
    off) on=false ;;
    --sim) ros="tools/ros.sh --local" ;;
    *) echo "usage: pixi run arm [off] [--sim]" >&2; exit 2 ;;
  esac
done
# shellcheck disable=SC2086  # ros is a command and maybe --local, on purpose
exec $ros ros2 service call /spine/arm std_srvs/srv/SetBool "{data: $on}"

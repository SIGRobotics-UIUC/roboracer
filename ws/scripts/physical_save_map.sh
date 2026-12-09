#!/usr/bin/env bash
# Run with physical mapping launch active, joystick released and car stopped.
set -euo pipefail
if [[ $# != 1 || ! $1 =~ ^[a-zA-Z0-9_-]+$ ]]; then
    echo 'usage: physical_save_map.sh <new-track-name>' >&2
    exit 1
fi
track_root="${TRACKS_DIR:-$HOME/ws/tracks}"
if [[ -e "$track_root/$1" ]]; then
    echo 'Refusing existing track directory; preserve artifacts and use a new name.' >&2
    exit 1
fi
ros2 run perception save_map "$1" --ros-args -p physical_mode:=true
if [[ ! -s "$track_root/$1/trajectory.csv" ]]; then
    echo 'Missing optimized trajectory.csv; planner requires Cartographer trajectory_query export.' >&2
    exit 1
fi

#!/usr/bin/env bash
# Add an ArUco landing pad to the running Gazebo world.
# Usage: spawn_aruco_pad.sh <path to the pad's model.sdf>
set -euo pipefail
if [[ $# -ne 1 || ! -f "$1" ]]; then
    echo "Usage: $0 <path to the pad's model.sdf>" >&2
    exit 1
fi
gz service -s /world/default/create \
    --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean \
    --timeout 1000 \
    --req "sdf_filename: \"$(realpath "$1")\""

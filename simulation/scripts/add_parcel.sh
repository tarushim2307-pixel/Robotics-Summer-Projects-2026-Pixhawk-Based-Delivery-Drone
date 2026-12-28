#!/usr/bin/env bash
# Add the parcel to PX4's default Gazebo world.
# Usage: add_parcel.sh [PX4 folder]     Safe to run more than once.
set -euo pipefail
world="${1:-$HOME/PX4-Autopilot}/Tools/simulation/gz/worlds/default.sdf"

if grep -q 'model name="parcel"' "$world"; then
    echo "The parcel is already in $world"
    exit
fi
cp "$world" "$world.bak"
python3 - "$world" <<'PYTHON'
import sys

PARCEL = """    <model name="parcel">
      <pose>2.0 0.0 0.05 0 0 0</pose>
      <link name="parcel_link">
        <inertial>
          <mass>0.15</mass>
          <inertia>
            <ixx>0.00025</ixx> <ixy>0</ixy> <ixz>0</ixz>
            <iyy>0.00025</iyy> <iyz>0</iyz> <izz>0.00025</izz>
          </inertia>
        </inertial>
        <collision name="parcel_collision">
          <geometry><box><size>0.12 0.12 0.10</size></box></geometry>
          <surface>
            <contact>
              <collide_bitmask>0x02</collide_bitmask>
            </contact>
          </surface>
        </collision>
        <visual name="parcel_visual">
          <geometry><box><size>0.12 0.12 0.10</size></box></geometry>
          <material>
            <ambient>0.9 0.4 0.1 1</ambient>
            <diffuse>0.9 0.4 0.1 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
  </world>"""
path = sys.argv[1]
text = open(path).read()
if text.count("</world>") != 1:
    sys.exit(f"Expected exactly one </world> in {path}")
open(path, "w").write(text.replace("</world>", PARCEL))
PYTHON
echo "Added the parcel to $world (original saved as default.sdf.bak)"

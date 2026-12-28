#!/usr/bin/env bash
# Add the simulated gripper (a detachable joint) to PX4's x500 model.
# Usage: add_gripper_plugin.sh [PX4 folder]     Safe to run more than once.
set -euo pipefail
model="${1:-$HOME/PX4-Autopilot}/Tools/simulation/gz/models/x500/model.sdf"

if grep -q DetachableJoint "$model"; then
    echo "The gripper is already in $model"
    exit
fi
cp "$model" "$model.bak"
python3 - "$model" <<'PYTHON'
import sys

PLUGIN = """    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>base_link</parent_link>
      <child_model>parcel</child_model>
      <child_link>parcel_link</child_link>
      <detach_topic>/parcel/detach</detach_topic>
      <attach_topic>/parcel/attach</attach_topic>
      <output_topic>/parcel/state</output_topic>
    </plugin>
  </model>"""
path = sys.argv[1]
text = open(path).read()
if text.count("</model>") != 1:
    sys.exit(f"Expected exactly one </model> in {path}")
open(path, "w").write(text.replace("</model>", PLUGIN))
PYTHON
echo "Added the gripper to $model (original saved as model.sdf.bak)"

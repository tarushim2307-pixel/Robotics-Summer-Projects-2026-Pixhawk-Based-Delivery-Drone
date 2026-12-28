# Simulation

The missions are tested on PX4's simulator (SITL) with Gazebo before flying. The gripper and parcel need the newer **Gazebo (gz)** and PX4's `x500` drone.

## Install PX4

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

Restart the computer, then check that the simulator starts:

```bash
cd PX4-Autopilot
make px4_sitl gz_x500
```

After that you can also start it with `ros2 launch delivery_drone px4_sitl.launch.py`. If PX4 is not in your home folder, add `px4_dir:=/path/to/PX4-Autopilot`.

## Add the parcel and gripper

Run these once from the top folder of this repository. They edit files in `~/PX4-Autopilot` and keep a `.bak` copy. If PX4 is elsewhere, give its folder as an argument.

```bash
simulation/scripts/add_gripper_plugin.sh
simulation/scripts/add_parcel.sh
```

To add a landing pad while the simulator runs, use `simulation/scripts/spawn_aruco_pad.sh <pad model.sdf>`. The pad model is not in this repository yet.

## Our drone model

[simulation/models](../simulation/models) holds our versions of PX4's `x500` and `x500_base` models. `x500_base` adds a servo link for the gripper. To use them, copy each `model.sdf` over the one in `PX4-Autopilot/Tools/simulation/gz/models/`, after saving the original. The meshes come from PX4. Copy the models **before** running `add_gripper_plugin.sh`.

## Gazebo Classic (older)

We started with Gazebo Classic and the default iris quadcopter:

```bash
sudo apt install aptitude
sudo apt install gazebo libgazebo11-dev
cd PX4-Autopilot
make px4_sitl gazebo-classic           # default drone
make px4_sitl gazebo-classic_custom    # a custom model
```

A custom model goes in `Tools/simulation/gazebo-classic/sitl/models/custom_model`:

```
custom_model/
├── custom_model.sdf
├── model.config
└── meshes/
    ├── custom_model.stl
    ├── propeller_cw.dae
    └── propeller_ccw.dae
```

* Change a default model rather than starting from scratch. SDF files are hard to generate with other tools, but a `.jinja` template can help.
* Store moving parts as `.dae`, and use `.stl` for the visuals.
* The `.sdf` holds the data the simulation needs.

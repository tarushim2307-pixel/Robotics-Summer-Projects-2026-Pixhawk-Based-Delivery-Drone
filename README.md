# Pixhawk Delivery Drone

A quadcopter that picks up a parcel, flies it to another place and drops it off on its own. It uses a Pixhawk running PX4, ROS 2 for the missions, and a soft gripper inspired by a fish's fin.

Robotics Summer Project 2026-27

| The drone | The gripper | Simulation model |
|---|---|---|
| <img src="media/images/pixhawk_2.jpeg" height="200" alt="The assembled quadcopter"> | <img src="media/images/gripper_1.jpeg" height="200" alt="Two flexible gripper fingers under the drone"> | <img src="media/images/simulation_1.png" height="200" alt="3D model of the drone"> |

Videos: [drone flight](media/videos/drone_flight.mp4) · [parcel handling 1](media/videos/parcel_handling_1.mp4) · [parcel handling 2](media/videos/parcel_handling_2.mp4) · [gripper simulation](media/videos/gripper_simulation.mp4)

## What is where

| Folder | Contents |
|---|---|
| [ros2_ws/src/delivery_drone](ros2_ws/src/delivery_drone) | The autonomous missions, their launch files and settings |
| [ros2_ws/src/delivery_drone_cpp](ros2_ws/src/delivery_drone_cpp) | C++ tests for arming, altitude hold and the gripper |
| [mavlink_tools](mavlink_tools) | GPS mission with precision landing, and an altitude test, without ROS |
| [vision](vision) | Camera calibration and ArUco marker detection |
| [simulation](simulation) | Gazebo drone models and setup scripts |
| [docs](docs) | Setup guides |
| [archive](archive) | Older versions of the scripts, for reference only |

## Quick start in simulation

Set up PX4 and Gazebo ([guide](docs/simulation.md)) and ROS 2 Humble with MAVROS ([guide](docs/ros2.md)) first. Then build the packages:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

Start the simulator:

```bash
ros2 launch delivery_drone px4_sitl.launch.py
```

In a second terminal, run a mission. In every new terminal, first run `source ros2_ws/install/setup.bash`.

```bash
ros2 launch delivery_drone pick_and_place.launch.py auto_arm:=true simulation:=true
```

## Missions

Each launch file also starts MAVROS. If MAVROS is already running, add `start_mavros:=false`.

| Launch file in `delivery_drone` | What it does |
|---|---|
| `pick_and_place.launch.py` | Picks up a parcel, delivers it and returns home to hover |
| `waypoint_mission.launch.py` | Flies a fixed list of waypoints, then lands |
| `dynamic_waypoints.launch.py` | Hovers and flies to waypoints you send while it runs |
| `global_waypoints.launch.py` | The same, with GPS positions |
| `aruco_spiral_search.launch.py` | Flies a spiral over the expected marker position, then lands. It does not detect the marker yet |
| `mavros.launch.py` | Starts only MAVROS |
| `px4_sitl.launch.py` | Starts the PX4 simulator |

Add `--show-args` to any launch command to see its options. Speeds, altitudes and waypoints are in [missions.yaml](ros2_ws/src/delivery_drone/config/missions.yaml).

**Coordinates** are metres from the takeoff point: x is east, y is north and z is up.

### Commands while a mission runs

```bash
# Pick and place: choose the first job at launch
ros2 launch delivery_drone pick_and_place.launch.py pick_x:=2.0 pick_y:=0.0 drop_x:=4.0 drop_y:=2.0

# Then, while it hovers at home, send another job [pick_x, pick_y, drop_x, drop_y] or land
ros2 topic pub --once /mission_coords std_msgs/msg/Float64MultiArray "{data: [1.0, 1.0, 3.0, 0.0]}"
ros2 service call /land std_srvs/srv/Trigger

# Dynamic waypoints: z of 0.2 or less means "fly there and land"
ros2 topic pub --once /add_waypoint geometry_msgs/msg/Point "{x: 5.0, y: 2.0, z: 4.0}"
ros2 service call /clear_waypoints std_srvs/srv/Trigger

# GPS waypoints: altitude is metres above the takeoff point, not above sea level
ros2 topic pub --once /add_global_waypoint sensor_msgs/msg/NavSatFix "{latitude: 28.5451, longitude: 77.1928, altitude: 5.0}"
```

## Flying the real drone

> **Test in simulation first, and check these with the propellers off:**
> - **Gripper direction.** `gripper_closed` and `gripper_open` in `missions.yaml` must match your servo. The C++ gripper test uses the opposite direction (+1 opens), so one of the two is wrong for your hardware.
> - **Pilot takeover.** Moving the mode switch must take control away from the mission.

Set `fcu_url` to your connection, and leave `auto_arm` off:

```bash
ros2 launch delivery_drone waypoint_mission.launch.py fcu_url:=/dev/ttyACM0:57600
```

1. Start the mission **before** arming, so it can record the takeoff point.
2. Arm and select OFFBOARD to begin.
3. To take over at any time, select another flight mode. The mission pauses and does not fight you.
4. Select OFFBOARD again to resume from where the drone is.

Once the drone disarms, the mission is over and never re-arms. Restart it to fly again.

The altitude test is different: **it arms the drone as soon as it starts.**

```bash
ros2 launch delivery_drone_cpp altitude_hold.launch.py target_altitude:=5.0 hold_time:=10.0
```

## Vision and MAVLink tools

These don't need ROS. Install their packages, then run them from the top folder of this repository:

```bash
pip install -r requirements.txt

python3 -m vision.camera_check                  # does the camera work?
python3 -m vision.detect_markers                # show marker IDs
python3 -m vision.capture_calibration_images    # photograph the ChArUco board
python3 -m vision.calibrate_camera              # writes fisheye_calib.npz
python3 -m vision.marker_pose_live              # show the marker's position

python3 -m mavlink_tools.altitude_test          # climb, hold, land
python3 -m mavlink_tools.delivery_mission       # GPS mission + precision landing
```

The MAVLink tools connect to the simulator unless you give a port, for example `/dev/ttyUSB0 57600`. Every tool has `--help`. See [precision landing](docs/precision_landing.md) before using `delivery_mission`.

## Tests

None of these need a drone or simulator:

```bash
python3 -m pytest tests                              # vision and MAVLink
python3 -m pytest ros2_ws/src/delivery_drone/test    # missions, after sourcing the workspace
```

To try a launch file without PX4, use the [fake vehicle](ros2_ws/src/delivery_drone/test/fake_mavros.py).

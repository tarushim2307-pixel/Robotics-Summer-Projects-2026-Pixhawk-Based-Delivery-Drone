# ROS 2 setup

Install [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) from the Debian packages, and test it with `ros2 run demo_nodes_cpp talker`.

## MAVROS, for the missions

MAVROS connects our missions to PX4:

```bash
sudo apt install ros-humble-mavros ros-humble-mavros-extras
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
```

The simulated gripper also needs a ROS bridge that matches your Gazebo version. For Gazebo Harmonic, that is `ros-humble-ros-gzharmonic` from the Gazebo package repository.

Now build the workspace as shown in the [README](../README.md#quick-start-in-simulation).

## Keyboard teleop, over Micro XRCE-DDS

This is a separate way to connect ROS 2 to PX4, which we used for flying by keyboard. The missions don't need it.

> The `teleop_to_px4.py`, `package.xml` and `setup.py` files for this package are not in this repository yet.

**1. Install the Micro XRCE-DDS agent**

```bash
sudo apt update
sudo apt install git cmake g++ libasio-dev libtinyxml2-dev
mkdir -p ~/micrortps_ws && cd ~/micrortps_ws
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
git submodule update --init --recursive
mkdir build && cd build
cmake .. -DUAGENT_USE_SYSTEM_FASTDDS=OFF -DUAGENT_USE_SYSTEM_FASTCDR=OFF
make -j$(nproc)
sudo make install
sudo ldconfig
```

**2. Create the teleop workspace**

```bash
sudo apt install ros-humble-teleop-twist-keyboard ros-humble-ament-lint-common
mkdir -p ~/px4_ros2_ws/src && cd ~/px4_ros2_ws/src
git clone https://github.com/PX4/px4_msgs.git
git clone https://github.com/PX4/px4_ros_com.git
ros2 pkg create teleop_px4 --build-type ament_python --dependencies rclpy geometry_msgs px4_msgs
```

Put `teleop_to_px4.py` in `teleop_px4/teleop_px4/`, and replace `package.xml` and `setup.py` in `teleop_px4/`. Then build:

```bash
cd ~/px4_ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

**3. Fly**

Use four terminals. In the last two, first run `source /opt/ros/humble/setup.bash` and `source ~/px4_ros2_ws/install/setup.bash`.

| Terminal | Command |
|---|---|
| 1. Simulator | `cd PX4-Autopilot && make px4_sitl gazebo-classic_iris` |
| 2. Bridge | `MicroXRCEAgent udp4 -p 8888` |
| 3. Keyboard | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| 4. Teleop | `ros2 run teleop_px4 teleop_to_px4` |

The bridge should print the client ID. Click on terminal 3 to steer.

## Troubleshooting

| Problem | Try |
|---|---|
| `ros2` or a package is not found | Source ROS and the workspace in that terminal. You can add `source /opt/ros/humble/setup.bash` to `~/.bashrc` |
| The drone does not arm | Run `commander arm` in the PX4 shell, and check QGroundControl for the reason |
| The drone ignores the keyboard | Run `commander mode offboard` in the PX4 shell |
| `poll timeout` | Restart the simulator, then everything connected to it |

#!/usr/bin/env python3
import math
import subprocess
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import Empty
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandLong


class HardwareSafePickAndPlace(Node):
    def __init__(self, init_pick_xy, init_drop_xy):
        super().__init__('hardware_safe_pick_and_place')

        # --- SAFE FLIGHT KINEMATICS (Tune these for gentleness) ---
        self.cruise_alt = 2.0      # meters above takeoff point
        self.pick_alt = 0.22       # meters above ground at pickup
        self.drop_alt = 0.25       # meters above ground at dropoff
        self.xy_speed = 0.8        # m/s horizontal cruise speed (gentle & smooth)
        self.z_speed_up = 0.6      # m/s ascent speed
        self.z_speed_dn = 0.35     # m/s descent speed (slow to avoid ground wash)
        self.dt = 0.05             # 20 Hz loop (0.05s)

        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # MAVROS Subscribers & Publishers
        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, state_qos)
        self.pose_sub = self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_cb, sensor_qos)
        self.setpoint_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)

        # Simulation Gripper Publishers (Ignored harmlessly on real hardware)
        self.attach_pub = self.create_publisher(Empty, '/parcel/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/parcel/detach', 10)

        # MAVROS Service Clients
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.cmd_long_client = self.create_client(CommandLong, '/mavros/cmd/command')

        self.current_state = State()
        self.current_pose = PoseStamped()
        self.pose_received = False

        # Home offset (recorded before takeoff for hardware safety)
        self.home_xyz = [0.0, 0.0, 0.0]

        # Smooth interpolated setpoint ("carrot") vs final goal waypoint
        self.smooth_sp = [0.0, 0.0, 0.0]
        self.goal_sp = [0.0, 0.0, 0.0]
        self.current_yaw = 0.0

        self.waypoints = {}
        self.pick_xy = [float(init_pick_xy[0]), float(init_pick_xy[1])]
        self.drop_xy = [float(init_drop_xy[0]), float(init_drop_xy[1])]

        self.phase = 'WAIT_FOR_POSE'
        self.pre_stream_count = 0
        self.hold_counter = 0
        self.prompt_active = False

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Hardware-Safe Smooth Pick & Place Node Initialized.")

    def update_waypoints(self, px, py, dx, dy):
        hx, hy, hz = self.home_xyz
        self.pick_xy = [float(px), float(py)]
        self.drop_xy = [float(dx), float(dy)]

        # All waypoints are relative to Home position
        self.waypoints = {
            'TAKEOFF':       [hx + 0.0, hy + 0.0, hz + self.cruise_alt],
            'STANDBY_HOVER': [hx + 0.0, hy + 0.0, hz + self.cruise_alt],
            'APPROACH_PICK': [hx + self.pick_xy[0], hy + self.pick_xy[1], hz + self.cruise_alt],
            'DESCEND_PICK':  [hx + self.pick_xy[0], hy + self.pick_xy[1], hz + self.pick_alt],
            'ASCEND_PICK':   [hx + self.pick_xy[0], hy + self.pick_xy[1], hz + self.cruise_alt],
            'APPROACH_DROP': [hx + self.drop_xy[0], hy + self.drop_xy[1], hz + self.cruise_alt],
            'DESCEND_DROP':  [hx + self.drop_xy[0], hy + self.drop_xy[1], hz + self.drop_alt],
            'ASCEND_DROP':   [hx + self.drop_xy[0], hy + self.drop_xy[1], hz + self.cruise_alt],
            'RTL_HOME':      [hx + 0.0, hy + 0.0, hz + self.cruise_alt],
        }

    def move_parcel_in_gazebo(self, x, y, z=0.05):
        """Moves parcel in Gazebo Sim if gz is available; safely ignored on real drone."""
        self.detach_pub.publish(Empty())
        req_str = f'name: "parcel", position: {{x: {float(x)}, y: {float(y)}, z: {float(z)}}}'
        cmd = [
            'gz', 'service', '-s', '/world/default/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '1000',
            '--req', req_str
        ]
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except FileNotFoundError:
            pass

    def trigger_gripper(self, attach=True):
        """Triggers both Gazebo DetachableJoint and real Pixhawk AUX Servo (Actuator 1)."""
        msg = Empty()
        if attach:
            self.get_logger().info(">>> GRIPPER CLOSE: Locking payload <<<")
            self.attach_pub.publish(msg)
            self.send_hardware_servo(1.0)  # +1.0 PWM on AUX1 for real servo/magnet
        else:
            self.get_logger().info(">>> GRIPPER OPEN: Releasing payload <<<")
            self.detach_pub.publish(msg)
            self.send_hardware_servo(-1.0) # -1.0 PWM on AUX1 for real servo/magnet

    def send_hardware_servo(self, value):
        """Sends MAV_CMD_DO_SET_ACTUATOR (187) to Pixhawk AUX output for real hardware."""
        if not self.cmd_long_client.service_is_ready():
            return
        req = CommandLong.Request()
        req.command = 187  # MAV_CMD_DO_SET_ACTUATOR
        req.param1 = float(value)  # Normalized [-1.0 to 1.0]
        self.cmd_long_client.call_async(req)

    def step_smooth_setpoint(self):
        """Moves smooth_sp toward goal_sp at bounded velocity so drone never jerks."""
        dx = self.goal_sp[0] - self.smooth_sp[0]
        dy = self.goal_sp[1] - self.smooth_sp[1]
        dz = self.goal_sp[2] - self.smooth_sp[2]

        # Horizontal interpolation
        dist_xy = math.hypot(dx, dy)
        max_step_xy = self.xy_speed * self.dt
        if dist_xy > max_step_xy:
            self.smooth_sp[0] += (dx / dist_xy) * max_step_xy
            self.smooth_sp[1] += (dy / dist_xy) * max_step_xy
        else:
            self.smooth_sp[0] = self.goal_sp[0]
            self.smooth_sp[1] = self.goal_sp[1]

        # Vertical interpolation (slower on descent than ascent)
        z_rate = self.z_speed_up if dz >= 0.0 else self.z_speed_dn
        max_step_z = z_rate * self.dt
        if abs(dz) > max_step_z:
            self.smooth_sp[2] += math.copysign(max_step_z, dz)
        else:
            self.smooth_sp[2] = self.goal_sp[2]

    def publish_smooth_setpoint(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(self.smooth_sp[0])
        msg.pose.position.y = float(self.smooth_sp[1])
        msg.pose.position.z = float(self.smooth_sp[2])
        # Lock yaw to initial heading so the drone doesn't spin violently
        msg.pose.orientation.z = math.sin(self.current_yaw * 0.5)
        msg.pose.orientation.w = math.cos(self.current_yaw * 0.5)
        self.setpoint_pub.publish(msg)

    def reached_goal(self, tol=0.12):
        # Check both that the interpolated setpoint reached the goal AND the drone is there
        sp_dist = math.sqrt(
            (self.smooth_sp[0] - self.goal_sp[0])**2 +
            (self.smooth_sp[1] - self.goal_sp[1])**2 +
            (self.smooth_sp[2] - self.goal_sp[2])**2
        )
        drone_dist = math.sqrt(
            (self.current_pose.pose.position.x - self.goal_sp[0])**2 +
            (self.current_pose.pose.position.y - self.goal_sp[1])**2 +
            (self.current_pose.pose.position.z - self.goal_sp[2])**2
        )
        return (sp_dist < 0.02) and (drone_dist < tol)

    def prompt_next_mission_thread(self):
        try:
            print("\n==============================================")
            raw_pick = input("Enter NEXT PICKUP X Y (or 'l' to land): ").strip()
            if raw_pick.lower() in ['l', 'land', 'q', 'quit']:
                self.get_logger().info("Switching to AUTO.LAND...")
                req = SetMode.Request()
                req.custom_mode = 'AUTO.LAND'
                self.set_mode_client.call_async(req)
                self.phase = 'COMPLETE'
                return

            raw_drop = input("Enter NEXT DROP-OFF X Y: ").strip()
            px, py = [float(x) for x in raw_pick.split()]
            dx, dy = [float(x) for x in raw_drop.split()]

            self.update_waypoints(px, py, dx, dy)
            self.move_parcel_in_gazebo(self.home_xyz[0] + px, self.home_xyz[1] + py, 0.05)
            self.prompt_active = False
            self.phase = 'APPROACH_PICK'
        except Exception as e:
            print(f"Invalid input ({e}). Enter two numbers separated by space, e.g.: 2.0 1.0")
            self.prompt_active = False

    def state_cb(self, msg):
        self.current_state = msg

    def pose_cb(self, msg):
        self.current_pose = msg
        self.pose_received = True

    def control_loop(self):
        if self.phase == 'WAIT_FOR_POSE':
            if self.pose_received:
                # Record Home position & yaw from EKF before arming
                self.home_xyz = [
                    self.current_pose.pose.position.x,
                    self.current_pose.pose.position.y,
                    self.current_pose.pose.position.z
                ]
                q = self.current_pose.pose.orientation
                self.current_yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                )
                self.smooth_sp = list(self.home_xyz)
                self.update_waypoints(self.pick_xy[0], self.pick_xy[1], self.drop_xy[0], self.drop_xy[1])
                self.goal_sp = list(self.home_xyz)
                self.move_parcel_in_gazebo(
                    self.home_xyz[0] + self.pick_xy[0],
                    self.home_xyz[1] + self.pick_xy[1],
                    0.05
                )
                self.get_logger().info(
                    f"Home recorded at ({self.home_xyz[0]:.2f}, {self.home_xyz[1]:.2f}, {self.home_xyz[2]:.2f}). "
                    "Pre-streaming smooth setpoints..."
                )
                self.phase = 'INIT_STREAM'
            return

        # Update goal from current phase and step smooth trajectory
        if self.phase in self.waypoints:
            self.goal_sp = self.waypoints[self.phase]
        self.step_smooth_setpoint()
        self.publish_smooth_setpoint()

        if self.phase == 'INIT_STREAM':
            self.pre_stream_count += 1
            if self.pre_stream_count > 60:  # 3 seconds of pre-streaming current position
                self.phase = 'SET_OFFBOARD'

        elif self.phase == 'SET_OFFBOARD':
            if self.current_state.mode != 'OFFBOARD':
                req = SetMode.Request()
                req.custom_mode = 'OFFBOARD'
                self.set_mode_client.call_async(req)
            elif not self.current_state.armed:
                req = CommandBool.Request()
                req.value = True
                self.arming_client.call_async(req)
            else:
                self.get_logger().info(f"Armed in OFFBOARD! Smoothly climbing to {self.cruise_alt}m...")
                self.phase = 'TAKEOFF'

        elif self.phase == 'TAKEOFF':
            if self.reached_goal():
                self.get_logger().info(f"Cruising at {self.xy_speed} m/s to Pickup {self.pick_xy}...")
                self.phase = 'APPROACH_PICK'

        elif self.phase == 'APPROACH_PICK':
            if self.reached_goal():
                self.get_logger().info("Slowly descending onto Parcel...")
                self.phase = 'DESCEND_PICK'

        elif self.phase == 'DESCEND_PICK':
            if self.reached_goal(tol=0.08):
                self.hold_counter += 1
                if self.hold_counter > 40:  # Stabilize for 2.0 seconds before gripping
                    self.trigger_gripper(attach=True)
                    self.hold_counter = 0
                    self.phase = 'ASCEND_PICK'

        elif self.phase == 'ASCEND_PICK':
            if self.reached_goal():
                self.get_logger().info(f"Cruising at {self.xy_speed} m/s to Drop Zone {self.drop_xy}...")
                self.phase = 'APPROACH_DROP'

        elif self.phase == 'APPROACH_DROP':
            if self.reached_goal():
                self.get_logger().info("Slowly descending to release Parcel...")
                self.phase = 'DESCEND_DROP'

        elif self.phase == 'DESCEND_DROP':
            if self.reached_goal(tol=0.10):
                self.hold_counter += 1
                if self.hold_counter > 40:
                    self.trigger_gripper(attach=False)
                    self.hold_counter = 0
                    self.phase = 'ASCEND_DROP'

        elif self.phase == 'ASCEND_DROP':
            if self.reached_goal():
                self.get_logger().info("Returning smoothly to Home Hover...")
                self.phase = 'RTL_HOME'

        elif self.phase == 'RTL_HOME':
            if self.reached_goal():
                self.phase = 'STANDBY_HOVER'

        elif self.phase == 'STANDBY_HOVER':
            if not self.prompt_active:
                self.prompt_active = True
                threading.Thread(target=self.prompt_next_mission_thread, daemon=True).start()


def main(args=None):
    print("\n=== Enter Initial Delivery Coordinates (Meters Relative to Takeoff) ===")
    raw_pick = input("Enter PICKUP X Y (e.g. 2.0 0.0): ").strip()
    pick_xy = [float(x) for x in raw_pick.split()] if raw_pick else [2.0, 0.0]

    raw_drop = input("Enter DROP-OFF X Y (e.g. 4.0 2.0): ").strip()
    drop_xy = [float(x) for x in raw_drop.split()] if raw_drop else [4.0, 2.0]

    rclpy.init(args=args)
    node = HardwareSafePickAndPlace(pick_xy, drop_xy)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

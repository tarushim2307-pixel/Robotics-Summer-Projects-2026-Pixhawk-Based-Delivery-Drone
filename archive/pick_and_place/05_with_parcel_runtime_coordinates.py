#!/usr/bin/env python3
import math
import subprocess
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import Empty, Float64MultiArray
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters


class DynamicPickAndPlaceNode(Node):
    def __init__(self, init_pick_xy, init_drop_xy, cruise_alt=2.5):
        super().__init__('gz_dynamic_pick_and_place_node')

        self.cruise_alt = float(cruise_alt)
        self.pick_z = 0.22
        self.drop_z = 0.25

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

        # Gazebo DetachableJoint Publishers
        self.attach_pub = self.create_publisher(Empty, '/parcel/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/parcel/detach', 10)

        # Runtime Coordinate Subscriber: expects [pick_x, pick_y, drop_x, drop_y]
        self.mission_sub = self.create_subscription(
            Float64MultiArray,
            '/mission_coords',
            self.mission_coords_cb,
            10
        )

        # MAVROS Service Clients
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.param_client = self.create_client(SetParameters, '/mavros/param/set_parameters')

        self.current_state = State()
        self.current_pose = PoseStamped()
        self.target_pose = PoseStamped()

        self.waypoints = {}
        self.update_waypoints(init_pick_xy[0], init_pick_xy[1], init_drop_xy[0], init_drop_xy[1])

        self.phase = 'INIT_STREAM'
        self.pre_stream_count = 0
        self.hold_counter = 0
        self.initial_mission_pending = True

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f"Node Started! Initial Mission -> Pick: ({init_pick_xy[0]}, {init_pick_xy[1]}), "
            f"Drop: ({init_drop_xy[0]}, {init_drop_xy[1]})"
        )

    def update_waypoints(self, px, py, dx, dy):
        self.pick_xy = [float(px), float(py)]
        self.drop_xy = [float(dx), float(dy)]
        self.waypoints = {
            'TAKEOFF':       [0.0, 0.0, self.cruise_alt],
            'STANDBY_HOVER': [0.0, 0.0, self.cruise_alt],
            'APPROACH_PICK': [self.pick_xy[0], self.pick_xy[1], self.cruise_alt],
            'DESCEND_PICK':  [self.pick_xy[0], self.pick_xy[1], self.pick_z],
            'ASCEND_PICK':   [self.pick_xy[0], self.pick_xy[1], self.cruise_alt],
            'APPROACH_DROP': [self.drop_xy[0], self.drop_xy[1], self.cruise_alt],
            'DESCEND_DROP':  [self.drop_xy[0], self.drop_xy[1], self.drop_z],
            'ASCEND_DROP':   [self.drop_xy[0], self.drop_xy[1], self.cruise_alt],
            'RTL_HOME':      [0.0, 0.0, self.cruise_alt],
        }

    def move_parcel_in_gazebo(self, x, y, z=0.05):
        """Moves the parcel model in Gazebo Harmonic to the requested pickup XY coordinates."""
        self.detach_pub.publish(Empty())
        req_str = f'name: "parcel", position: {{x: {float(x)}, y: {float(y)}, z: {float(z)}}}'
        cmd = [
            'gz', 'service', '-s', '/world/default/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '1000',
            '--req', req_str
        ]
        subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.get_logger().info(f"Teleported parcel in Gazebo to ({x}, {y}, {z})")

    def mission_coords_cb(self, msg):
        if len(msg.data) < 4:
            self.get_logger().warn("Expected 4 values: [pick_x, pick_y, drop_x, drop_y]")
            return

        px, py, dx, dy = msg.data[0], msg.data[1], msg.data[2], msg.data[3]
        self.update_waypoints(px, py, dx, dy)
        self.move_parcel_in_gazebo(px, py, 0.05)

        if self.phase in ['STANDBY_HOVER', 'RTL_HOME', 'TAKEOFF']:
            self.get_logger().info(
                f"NEW RUNTIME MISSION RECEIVED! Pick: ({px}, {py}) -> Drop: ({dx}, {dy})"
            )
            self.phase = 'APPROACH_PICK'
        else:
            self.get_logger().info(
                f"Updated coordinates in-flight to Pick: ({px}, {py}) -> Drop: ({dx}, {dy})"
            )

    def state_cb(self, msg):
        self.current_state = msg

    def pose_cb(self, msg):
        self.current_pose = msg

    def set_target(self, coords):
        self.target_pose.header.stamp = self.get_clock().now().to_msg()
        self.target_pose.header.frame_id = "map"
        self.target_pose.pose.position.x = float(coords[0])
        self.target_pose.pose.position.y = float(coords[1])
        self.target_pose.pose.position.z = float(coords[2])
        self.target_pose.pose.orientation.w = 1.0

    def reached_target(self, tol=0.15):
        dx = self.current_pose.pose.position.x - self.target_pose.pose.position.x
        dy = self.current_pose.pose.position.y - self.target_pose.pose.position.y
        dz = self.current_pose.pose.position.z - self.target_pose.pose.position.z
        return math.sqrt(dx*dx + dy*dy + dz*dz) < tol

    def set_px4_param(self, name, val):
        if not self.param_client.service_is_ready():
            return
        req = SetParameters.Request()
        p = Parameter(
            name=name,
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(val))
        )
        req.parameters = [p]
        self.param_client.call_async(req)

    def trigger_gripper(self, attach=True):
        msg = Empty()
        if attach:
            self.get_logger().info(">>> PICKING PARCEL: Locking joint & compensating hover thrust <<<")
            self.set_px4_param('MPC_THR_HOVER', 0.75)
            self.attach_pub.publish(msg)
        else:
            self.get_logger().info(">>> DROPPING PARCEL: Releasing joint & restoring hover thrust <<<")
            self.detach_pub.publish(msg)
            self.set_px4_param('MPC_THR_HOVER', 0.70)

    def control_loop(self):
        self.set_target(self.waypoints.get(self.phase, [0.0, 0.0, self.cruise_alt]))
        self.setpoint_pub.publish(self.target_pose)

        if self.phase == 'INIT_STREAM':
            if self.pre_stream_count == 5:
                self.detach_pub.publish(Empty())
                self.move_parcel_in_gazebo(self.pick_xy[0], self.pick_xy[1], 0.05)
                self.set_px4_param('MPC_TILTMAX_AIR', 20.0)
                self.set_px4_param('MC_ROLLRATE_I', 0.30)
                self.set_px4_param('MC_PITCHRATE_I', 0.30)
            self.pre_stream_count += 1
            if self.pre_stream_count > 60:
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
                self.get_logger().info(f"Armed in OFFBOARD! Taking off to {self.cruise_alt}m...")
                self.phase = 'TAKEOFF'

        elif self.phase == 'TAKEOFF':
            if self.reached_target():
                if self.initial_mission_pending:
                    self.initial_mission_pending = False
                    self.get_logger().info(f"Flying to Pickup XY {self.pick_xy}...")
                    self.phase = 'APPROACH_PICK'
                else:
                    self.phase = 'STANDBY_HOVER'

        elif self.phase == 'APPROACH_PICK':
            if self.reached_target():
                self.get_logger().info("Descending onto Parcel...")
                self.phase = 'DESCEND_PICK'

        elif self.phase == 'DESCEND_PICK':
            if self.reached_target(tol=0.10):
                self.hold_counter += 1
                if self.hold_counter > 35:
                    self.trigger_gripper(attach=True)
                    self.hold_counter = 0
                    self.phase = 'ASCEND_PICK'

        elif self.phase == 'ASCEND_PICK':
            if self.reached_target():
                self.get_logger().info(f"Parcel picked! Flying to Drop Zone XY {self.drop_xy}...")
                self.phase = 'APPROACH_DROP'

        elif self.phase == 'APPROACH_DROP':
            if self.reached_target():
                self.get_logger().info("Descending to drop parcel...")
                self.phase = 'DESCEND_DROP'

        elif self.phase == 'DESCEND_DROP':
            if self.reached_target(tol=0.12):
                self.hold_counter += 1
                if self.hold_counter > 30:
                    self.trigger_gripper(attach=False)
                    self.hold_counter = 0
                    self.phase = 'ASCEND_DROP'

        elif self.phase == 'ASCEND_DROP':
            if self.reached_target():
                self.get_logger().info("Delivery complete! Returning to Home Hover (0.0, 0.0)...")
                self.phase = 'RTL_HOME'

        elif self.phase == 'RTL_HOME':
            if self.reached_target():
                self.get_logger().info(
                    "Holding at Home (0, 0, 2.5). Ready for new coordinates on /mission_coords!"
                )
                self.phase = 'STANDBY_HOVER'

        elif self.phase == 'STANDBY_HOVER':
            pass


def main(args=None):
    print("\n=== Enter Initial Delivery Coordinates ===")
    try:
        raw_pick = input("Enter PICKUP X Y (default '2.0 0.0'): ").strip()
        pick_xy = [float(x) for x in raw_pick.split()] if raw_pick else [2.0, 0.0]

        raw_drop = input("Enter DROP-OFF X Y (default '4.0 2.0'): ").strip()
        drop_xy = [float(x) for x in raw_drop.split()] if raw_drop else [4.0, 2.0]
    except Exception:
        print("Invalid input, using defaults: Pick (2.0, 0.0), Drop (4.0, 2.0)")
        pick_xy, drop_xy = [2.0, 0.0], [4.0, 2.0]

    rclpy.init(args=args)
    node = DynamicPickAndPlaceNode(pick_xy, drop_xy)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

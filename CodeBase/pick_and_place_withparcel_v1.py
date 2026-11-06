#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import Empty
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters

class GzPickAndPlaceNode(Node):
    def __init__(self):
        super().__init__('gz_pick_and_place_node')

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

        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, state_qos)
        self.pose_sub = self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_cb, sensor_qos)
        self.setpoint_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)

        self.attach_pub = self.create_publisher(Empty, '/parcel/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/parcel/detach', 10)

        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.param_client = self.create_client(SetParameters, '/mavros/param/set_parameters')

        self.current_state = State()
        self.current_pose = PoseStamped()
        self.target_pose = PoseStamped()

        self.waypoints = {
            'TAKEOFF':       [0.0, 0.0, 2.5],
            'APPROACH_PICK': [2.0, 0.0, 2.5],
            'DESCEND_PICK':  [2.0, 0.0, 0.22],
            'ASCEND_PICK':   [2.0, 0.0, 2.5],
            'APPROACH_DROP': [4.0, 2.0, 2.5],
            'DESCEND_DROP':  [4.0, 2.0, 0.25],
            'ASCEND_DROP':   [4.0, 2.0, 2.5],
            'RTL_HOME':      [0.0, 0.0, 2.5],
        }

        self.phase = 'INIT_STREAM'
        self.pre_stream_count = 0
        self.hold_counter = 0

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Pick and Place Node Started! Streaming initial setpoints...")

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
        p = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(val)))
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
        self.set_target(self.waypoints.get(self.phase, [0.0, 0.0, 2.5]))
        self.setpoint_pub.publish(self.target_pose)

        if self.phase == 'INIT_STREAM':
            if self.pre_stream_count == 5:
                self.detach_pub.publish(Empty())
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
                self.get_logger().info("Armed in OFFBOARD! Taking off to 2.5m...")
                self.phase = 'TAKEOFF'

        elif self.phase == 'TAKEOFF':
            if self.reached_target():
                self.get_logger().info("Moving to Parcel Pickup XY (2.0, 0.0, 2.5)...")
                self.phase = 'APPROACH_PICK'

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
                self.get_logger().info("Parcel picked! Flying to Drop Zone (4.0, 2.0, 2.5)...")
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
                self.get_logger().info("Returning Home (0.0, 0.0, 2.5)...")
                self.phase = 'RTL_HOME'

        elif self.phase == 'RTL_HOME':
            if self.reached_target():
                self.get_logger().info("Landing...")
                req = SetMode.Request()
                req.custom_mode = 'AUTO.LAND'
                self.set_mode_client.call_async(req)
                self.phase = 'COMPLETE'

def main(args=None):
    rclpy.init(args=args)
    node = GzPickAndPlaceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

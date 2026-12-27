import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode


class SmoothFlightSpiralNode(Node):
    def __init__(self):
        super().__init__('fisheye_aruco_spiral')

        # --- Mission Coordinates (Edit these if your marker is elsewhere) ---
        self.takeoff_alt = 5.0    # Stage 1: Rise straight to 5m
        self.marker_x = 3.0       # Stage 2: Fly to marker X (meters)
        self.marker_y = 2.0       # Stage 2: Fly to marker Y (meters)
        self.descend_alt = 2.0    # Stage 3: Descend to 2m

        # --- Spiral Parameters (Stage 4 at 2m altitude) ---
        self.loop_spacing = 1.2   # meters between spiral arms
        self.b = self.loop_spacing / (2.0 * math.pi)
        self.spiral_speed = 0.5   # m/s
        self.max_radius = 5.0     # meters
        self.theta = 0.0

        # --- Internal State ---
        self.current_state = State()
        self.pose_received = False
        self.cur_x, self.cur_y, self.cur_z = 0.0, 0.0, 0.0
        self.home_x, self.home_y = 0.0, 0.0
        self.cmd_x, self.cmd_y, self.cmd_z = 0.0, 0.0, 0.0

        self.state = 'WARMUP'
        self.warmup_ticks = 0
        self.last_req_time = self.get_clock().now()
        self.dt = 0.05  # 20 Hz

        # --- MAVROS Interfaces ---
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        self.state_sub = self.create_subscription(
            State, '/mavros/state', self.state_cb, 10
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self.pose_cb, sensor_qos
        )
        self.raw_pub = self.create_publisher(
            PositionTarget, '/mavros/setpoint_raw/local', 10
        )
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('Waiting for drone local position...')

    def state_cb(self, msg: State):
        self.current_state = msg

    def pose_cb(self, msg: PoseStamped):
        self.cur_x = msg.pose.position.x
        self.cur_y = msg.pose.position.y
        self.cur_z = msg.pose.position.z
        if not self.pose_received:
            self.home_x = self.cur_x
            self.home_y = self.cur_y
            self.cmd_x = self.cur_x
            self.cmd_y = self.cur_y
            self.cmd_z = 0.5
            self.pose_received = True
            self.get_logger().info(
                f'Home locked at ({self.home_x:.2f}, {self.home_y:.2f}). Warming up...'
            )

    def publish_position(self, x: float, y: float, z: float):
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        # Ignore velocity, acceleration, yaw, and yaw_rate -> PX4 stays completely level
        msg.type_mask = (
            PositionTarget.IGNORE_VX |
            PositionTarget.IGNORE_VY |
            PositionTarget.IGNORE_VZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW |
            PositionTarget.IGNORE_YAW_RATE
        )
        msg.position.x = float(x)
        msg.position.y = float(y)
        msg.position.z = float(z)
        self.raw_pub.publish(msg)

    def move_toward(self, cur, target, max_step):
        diff = target - cur
        if abs(diff) <= max_step:
            return target
        return cur + math.copysign(max_step, diff)

    def control_loop(self):
        if not self.pose_received:
            return

        # 1. Stream safe setpoints for 2 seconds before requesting OFFBOARD
        if self.state == 'WARMUP':
            self.publish_position(self.home_x, self.home_y, 0.5)
            self.warmup_ticks += 1
            if self.warmup_ticks >= 40:
                self.state = 'ARM_AND_OFFBOARD'
            return

        # 2. Switch to OFFBOARD and Arm cleanly
        if self.state == 'ARM_AND_OFFBOARD':
            self.publish_position(self.home_x, self.home_y, 0.5)
            now = self.get_clock().now()
            if (now - self.last_req_time).nanoseconds < 2e9:
                return
            self.last_req_time = now

            if self.current_state.mode != 'OFFBOARD':
                if self.mode_client.service_is_ready():
                    req = SetMode.Request()
                    req.custom_mode = 'OFFBOARD'
                    self.mode_client.call_async(req)
                    self.get_logger().info('Requesting OFFBOARD...')
            elif not self.current_state.armed:
                if self.arming_client.service_is_ready():
                    req = CommandBool.Request()
                    req.value = True
                    self.arming_client.call_async(req)
                    self.get_logger().info('Requesting ARM...')
            else:
                self.cmd_z = max(self.cur_z, 0.5)
                self.state = 'TAKEOFF'
                self.get_logger().info('Stage 1: Climbing smoothly to 5m...')
            return

        # 3. Stage 1: Smooth vertical climb to 5m (1.0 m/s ramp)
        if self.state == 'TAKEOFF':
            self.cmd_z = self.move_toward(self.cmd_z, self.takeoff_alt, 0.05)
            self.publish_position(self.home_x, self.home_y, self.cmd_z)
            if abs(self.cur_z - self.takeoff_alt) < 0.25:
                self.state = 'GOTO_MARKER'
                self.get_logger().info(
                    f'Stage 2: Flying smoothly to ({self.marker_x}, {self.marker_y}, {self.takeoff_alt})...'
                )
            return

        # 4. Stage 2: Smooth horizontal flight to marker (x, y) at 5m
        if self.state == 'GOTO_MARKER':
            self.cmd_x = self.move_toward(self.cmd_x, self.marker_x, 0.05)
            self.cmd_y = self.move_toward(self.cmd_y, self.marker_y, 0.05)
            self.publish_position(self.cmd_x, self.cmd_y, self.takeoff_alt)
            dist = math.hypot(self.marker_x - self.cur_x, self.marker_y - self.cur_y)
            if dist < 0.3:
                self.state = 'DESCEND'
                self.get_logger().info(f'Stage 3: Descending smoothly to {self.descend_alt}m...')
            return

        # 5. Stage 3: Smooth vertical descent to 2m (0.6 m/s ramp)
        if self.state == 'DESCEND':
            self.cmd_z = self.move_toward(self.cmd_z, self.descend_alt, 0.03)
            self.publish_position(self.marker_x, self.marker_y, self.cmd_z)
            if abs(self.cur_z - self.descend_alt) < 0.2:
                self.state = 'SPIRAL_SEARCH'
                self.get_logger().info('Stage 4: At 2m! Starting Archimedean spiral search...')
            return

        # 6. Stage 4: Gentle Archimedean spiral at 2m altitude
        if self.state == 'SPIRAL_SEARCH':
            r = self.b * self.theta
            if r > self.max_radius:
                self.get_logger().info('Spiral complete! Holding position.', throttle_duration_sec=3.0)
                self.publish_position(self.marker_x, self.marker_y, self.descend_alt)
                return

            d_theta = (self.spiral_speed * self.dt) / math.hypot(r, self.b)
            self.theta += d_theta
            x = self.marker_x + r * math.cos(self.theta)
            y = self.marker_y + r * math.sin(self.theta)
            self.publish_position(x, y, self.descend_alt)


def main():
    rclpy.init()
    node = SmoothFlightSpiralNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

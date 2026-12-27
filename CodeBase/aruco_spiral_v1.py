import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from cv_bridge import CvBridge


class FisheyeArucoSpiralNode(Node):
    def __init__(self):
        super().__init__('fisheye_aruco_spiral')
        self.bridge = CvBridge()

        # --- 1. Camera intrinsics (zero distortion for default sim camera) ---
        self.img_dim = (640, 480)
        self.K = np.array([
            [320.0,   0.0, 320.0],
            [  0.0, 320.0, 240.0],
            [  0.0,   0.0,   1.0]
        ], dtype=np.float64)
        self.D = np.zeros((4, 1), dtype=np.float64)

        self.new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            self.K, self.D, self.img_dim, np.eye(3), balance=0.3
        )
        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            self.K, self.D, np.eye(3), self.new_K, self.img_dim, cv2.CV_16SC2
        )

        # --- 2. ArUco detector ---
        self.target_id = 0
        self.marker_size = 1.0
        half = self.marker_size / 2.0
        self.obj_pts = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float32)

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(
            aruco_dict, cv2.aruco.DetectorParameters()
        )

        # --- 3. State & spiral parameters ---
        self.current_state = State()
        self.pose_received = False
        self.center_x, self.center_y = 0.0, 0.0
        self.current_z = 0.0
        self.target_z = 0.5
        self.search_alt = 5.0

        self.state = 'WARMUP'
        self.warmup_ticks = 0
        self.last_req_time = self.get_clock().now()
        self.detect_streak = 0
        self.frame_count = 0

        self.loop_spacing = 2.0
        self.b = self.loop_spacing / (2.0 * math.pi)
        self.speed = 0.5         # Gentle speed for smooth flight
        self.max_radius = 12.0
        self.theta = 0.0
        self.dt = 0.05           # 20 Hz

        # --- 4. MAVROS & camera interfaces ---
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
        self.image_sub = self.create_subscription(
            Image,
            '/world/default/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image',
            self.image_cb,
            10
        )
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10
        )
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('Waiting for drone pose...')

    def state_cb(self, msg: State):
        self.current_state = msg

    def pose_cb(self, msg: PoseStamped):
        if not self.pose_received:
            self.center_x = msg.pose.position.x
            self.center_y = msg.pose.position.y
            self.pose_received = True
            self.get_logger().info(
                f'Home locked at x={self.center_x:.2f}, y={self.center_y:.2f}'
            )
        self.current_z = msg.pose.position.z

    def publish_pose(self, x: float, y: float, z: float):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        self.setpoint_pub.publish(pose)

    def image_cb(self, msg: Image):
        # Process 1 out of every 5 frames to keep CPU & Gazebo smooth
        self.frame_count += 1
        if self.frame_count % 5 != 0:
            return

        raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        undistorted = cv2.remap(
            raw, self.map1, self.map2,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT
        )

        corners, ids, _ = self.detector.detectMarkers(undistorted)
        found_target = False

        if ids is not None:
            for idx, marker_id in enumerate(ids.flatten()):
                if marker_id == self.target_id:
                    found_target = True
                    ok, rvec, tvec = cv2.solvePnP(
                        self.obj_pts,
                        corners[idx][0].astype(np.float32),
                        self.new_K,
                        np.zeros((4, 1), dtype=np.float64)
                    )
                    if ok:
                        x_cam, y_cam, z_cam = tvec.flatten()
                        self.get_logger().info(
                            f'ArUco {self.target_id} offset (cam): '
                            f'x={x_cam:.2f}m, y={y_cam:.2f}m, z={z_cam:.2f}m'
                        )
                    break

        if found_target:
            self.detect_streak += 1
            if self.detect_streak >= 3 and self.state == 'SPIRAL_SEARCH':
                self.state = 'MARKER_FOUND'
                self.get_logger().info('Marker locked! Holding position.')
        else:
            self.detect_streak = 0

    def control_loop(self):
        if not self.pose_received:
            return

        if self.state == 'WARMUP':
            self.publish_pose(self.center_x, self.center_y, 0.5)
            self.warmup_ticks += 1
            if self.warmup_ticks >= 40:
                self.state = 'ARM_AND_OFFBOARD'
            return

        if self.state == 'ARM_AND_OFFBOARD':
            self.publish_pose(self.center_x, self.center_y, 0.5)
            now = self.get_clock().now()
            if (now - self.last_req_time).nanoseconds < 2e9:
                return
            self.last_req_time = now

            if self.current_state.mode != 'OFFBOARD':
                if self.mode_client.service_is_ready():
                    req = SetMode.Request()
                    req.custom_mode = 'OFFBOARD'
                    self.mode_client.call_async(req)
                    self.get_logger().info('Requesting OFFBOARD mode...')
            elif not self.current_state.armed:
                if self.arming_client.service_is_ready():
                    req = CommandBool.Request()
                    req.value = True
                    self.arming_client.call_async(req)
                    self.get_logger().info('Requesting ARM...')
            else:
                self.state = 'TAKEOFF'
                self.get_logger().info('Armed! Climbing smoothly to 5m...')
            return

        if self.state == 'TAKEOFF':
            # Ramp target altitude up at 0.8 m/s
            if self.target_z < self.search_alt:
                self.target_z = min(self.search_alt, self.target_z + 0.04)
            self.publish_pose(self.center_x, self.center_y, self.target_z)

            if self.current_z >= self.search_alt - 0.3:
                self.state = 'SPIRAL_SEARCH'
                self.get_logger().info('Reached 5m! Starting gentle spiral search.')
            return

        if self.state == 'SPIRAL_SEARCH':
            r = self.b * self.theta
            if r > self.max_radius:
                self.get_logger().warn('Max spiral radius reached.', throttle_duration_sec=2.0)
                self.publish_pose(self.center_x, self.center_y, self.search_alt)
                return

            d_theta = (self.speed * self.dt) / math.hypot(r, self.b)
            self.theta += d_theta
            x = self.center_x + r * math.cos(self.theta)
            y = self.center_y + r * math.sin(self.theta)
            self.publish_pose(x, y, self.search_alt)
            return

        if self.state == 'MARKER_FOUND':
            r = self.b * self.theta
            self.publish_pose(
                self.center_x + r * math.cos(self.theta),
                self.center_y + r * math.sin(self.theta),
                self.search_alt
            )


def main():
    rclpy.init()
    node = FisheyeArucoSpiralNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

"""Shared behaviour for every offboard mission.

A mission subclasses OffboardMission, sets a goal and implements step(). The base
class streams a speed-limited setpoint and follows these safety rules:

* OFFBOARD and arming are requested only before the mission starts, and only if
  the auto_arm parameter is true.
* If the vehicle leaves OFFBOARD (pilot takeover or a PX4 failsafe), the mission
  pauses and never asks for OFFBOARD again. The setpoint follows the drone, so
  nothing jumps if the pilot switches back to OFFBOARD to resume.
* If the vehicle disarms after the mission has started, the mission is over. It
  never re-arms; restart the node to fly again.
* Home is the last position before arming, so a manual takeoff does not shift
  the mission altitudes. The mission will not start without it.

Positions are metres in the MAVROS local ENU frame (x east, y north, z up).
"""

from enum import Enum
import math

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Phase(Enum):
    WAITING_FOR_POSE = 'waiting for pose'
    PRESTREAM = 'pre-streaming setpoints'
    WAITING_FOR_START = 'waiting for OFFBOARD and arming'
    FLYING = 'flying'
    PAUSED = 'paused'
    LANDING = 'landing'
    DONE = 'done'


class OffboardMission(Node):
    DT = 0.05                # s, 20 Hz control loop
    PRESTREAM_TIME = 3.0     # s, PX4 needs a setpoint stream before OFFBOARD
    REQUEST_INTERVAL = 1.0   # s between mode and arming requests

    def __init__(self, name, xy_speed=1.0, climb_speed=0.6, descent_speed=0.35):
        super().__init__(name)
        self.auto_arm = self.declare_parameter('auto_arm', False).value
        self.xy_speed = self.declare_parameter('xy_speed', xy_speed).value
        self.climb_speed = self.declare_parameter('climb_speed', climb_speed).value
        self.descent_speed = self.declare_parameter('descent_speed', descent_speed).value

        self.phase = Phase.WAITING_FOR_POSE
        self.state = None
        self.position = None
        self.yaw = 0.0
        self.home = None
        self.setpoint = [0.0, 0.0, 0.0]
        self.setpoint_yaw = 0.0
        self.goal = (0.0, 0.0, 0.0)
        self._ticks = 0
        self._last_request = None

        self.create_subscription(State, '/mavros/state', self._on_state, 10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self._on_pose,
            qos_profile_sensor_data)
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.create_timer(self.DT, self.control_loop)
        self.get_logger().info('Waiting for the drone position...')

    # -- For missions to implement or call -------------------------------------

    def on_start(self):
        """Run once when the drone is armed and in OFFBOARD. Set the first goal."""
        raise NotImplementedError

    def step(self):
        """Run every control tick while flying."""
        raise NotImplementedError

    def on_pause(self):
        """Run when control is lost to the pilot or a failsafe."""

    def from_home(self, x, y, z):
        """Convert metres relative to the takeoff point to a local position."""
        return (self.home[0] + x, self.home[1] + y, self.home[2] + z)

    def reached_goal(self, tolerance=0.2):
        """Check that both the moving setpoint and the drone are at the goal."""
        return (math.dist(self.setpoint, self.goal) < 0.02
                and math.dist(self.position, self.goal) < tolerance)

    def land(self):
        """Hand over to PX4's landing mode, which disarms on touchdown."""
        self.get_logger().info('Landing...')
        self._set_phase(Phase.LANDING)
        self._last_request = None

    # -- Internals -------------------------------------------------------------

    def _on_state(self, msg):
        self.state = msg

    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.position = (p.x, p.y, p.z)
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _set_phase(self, phase):
        self.phase = phase
        self.get_logger().info(f'Mission is {phase.value}.')

    def _in_control(self):
        return self.state.armed and self.state.mode == 'OFFBOARD'

    def _follow_drone(self):
        self.setpoint = list(self.position)
        self.setpoint_yaw = self.yaw

    def control_loop(self):
        if self.position is None or self.state is None or self.phase is Phase.DONE:
            return
        if not self.state.armed and self.phase in (Phase.PRESTREAM, Phase.WAITING_FOR_START):
            self.home = self.position

        if self.phase is Phase.WAITING_FOR_POSE:
            self._set_phase(Phase.PRESTREAM)

        elif self.phase is Phase.PRESTREAM:
            self._follow_drone()
            self._ticks += 1
            if self._ticks * self.DT >= self.PRESTREAM_TIME:
                self._set_phase(Phase.WAITING_FOR_START)
                if not self.auto_arm:
                    self.get_logger().info(
                        'auto_arm is off: arm and select OFFBOARD to start.')

        elif self.phase is Phase.WAITING_FOR_START:
            self._follow_drone()
            if self.home is None:
                self.get_logger().error(
                    'Already armed at startup, so the takeoff point is unknown. '
                    'Land, disarm and try again.', throttle_duration_sec=5.0)
            elif self._in_control():
                self.goal = self.position
                self._set_phase(Phase.FLYING)
                self.on_start()
            elif self.auto_arm:
                self._request_start()

        elif not self.state.armed:
            self._set_phase(Phase.DONE)
            return

        elif self.phase is Phase.FLYING:
            if self._in_control():
                self.step()
                if self.phase is Phase.FLYING:
                    self._advance_setpoint()
            else:
                self.get_logger().warn(
                    f'Left OFFBOARD (now {self.state.mode}). The pilot has control; '
                    'select OFFBOARD to resume.')
                self._follow_drone()
                self._set_phase(Phase.PAUSED)
                self.on_pause()

        elif self.phase is Phase.PAUSED:
            self._follow_drone()
            if self._in_control():
                self._set_phase(Phase.FLYING)

        elif self.phase is Phase.LANDING:
            # Stops asking as soon as any other mode is active, so the pilot can
            # still take over during the landing.
            if self.state.mode == 'OFFBOARD' and self._request_due():
                self._request_mode('AUTO.LAND')

        self.publish_setpoint()

    def _request_due(self):
        now = self.get_clock().now()
        if (self._last_request is not None
                and (now - self._last_request).nanoseconds < self.REQUEST_INTERVAL * 1e9):
            return False
        self._last_request = now
        return True

    def _request_start(self):
        if not self._request_due():
            return
        if self.state.mode != 'OFFBOARD':
            self._request_mode('OFFBOARD')
        elif self.arming_client.service_is_ready():
            self.get_logger().info('Requesting arming...')
            self.arming_client.call_async(CommandBool.Request(value=True))

    def _request_mode(self, mode):
        if self.mode_client.service_is_ready():
            self.get_logger().info(f'Requesting {mode}...')
            self.mode_client.call_async(SetMode.Request(custom_mode=mode))

    def _advance_setpoint(self):
        """Move the setpoint toward the goal at limited speed."""
        dx, dy, dz = (g - s for g, s in zip(self.goal, self.setpoint))
        distance = math.hypot(dx, dy)
        max_xy = self.xy_speed * self.DT
        scale = 1.0 if distance <= max_xy else max_xy / distance
        max_z = (self.climb_speed if dz > 0.0 else self.descent_speed) * self.DT
        self.setpoint[0] += dx * scale
        self.setpoint[1] += dy * scale
        self.setpoint[2] += max(-max_z, min(max_z, dz))

    def publish_setpoint(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (
            float(v) for v in self.setpoint)
        msg.pose.orientation.z = math.sin(self.setpoint_yaw / 2.0)
        msg.pose.orientation.w = math.cos(self.setpoint_yaw / 2.0)
        self.setpoint_pub.publish(msg)


def run(node_class, args=None):
    """Spin a mission node until it is interrupted."""
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    # Exiting cleans up the node. Doing it here would be cut short by the second
    # interrupt that ros2 launch sends on Ctrl+C.

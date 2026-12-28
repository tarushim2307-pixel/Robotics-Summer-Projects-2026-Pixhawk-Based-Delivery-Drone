"""A stand-in for MAVROS and PX4, for trying the launch files without a simulator.

Run it on its own ROS_DOMAIN_ID, never on the network of a real drone:

    ROS_DOMAIN_ID=77 python3 fake_mavros.py
    ROS_DOMAIN_ID=77 ros2 launch delivery_drone waypoint_mission.launch.py \
        start_mavros:=false auto_arm:=true
"""

import math

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandLong, ParamSetV2, SetMode
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import NavSatFix

MODES = {'OFFBOARD', 'POSCTL', 'AUTO.TAKEOFF', 'AUTO.LOITER', 'AUTO.LAND'}
SPEED = 3.0
DT = 0.05
LAT, LON = 28.5450, 77.1926


class FakeMavros(Node):
    def __init__(self):
        super().__init__('fake_mavros')
        self.mode, self.armed = 'POSCTL', False
        self.position = [0.0, 0.0, 0.0]
        self.setpoint = None
        self.takeoff_altitude = 2.5   # PX4's default MIS_TAKEOFF_ALT
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(State, '/mavros/state', latched)
        self.pose_pub = self.create_publisher(
            PoseStamped, '/mavros/local_position/pose', qos_profile_sensor_data)
        self.gps_pub = self.create_publisher(
            NavSatFix, '/mavros/global_position/global', qos_profile_sensor_data)
        self.create_subscription(
            PoseStamped, '/mavros/setpoint_position/local', self.on_setpoint, 10)
        self.create_service(SetMode, '/mavros/set_mode', self.on_mode)
        self.create_service(CommandBool, '/mavros/cmd/arming', self.on_arm)
        self.create_service(CommandLong, '/mavros/cmd/command', self.on_command)
        self.create_service(ParamSetV2, '/mavros/param/set', self.on_param)
        self.create_timer(DT, self.tick)

    def on_setpoint(self, msg):
        p = msg.pose.position
        self.setpoint = [p.x, p.y, p.z]

    def on_mode(self, request, response):
        response.mode_sent = request.custom_mode in MODES
        if response.mode_sent:
            self.mode = request.custom_mode
        self.get_logger().info(f'mode {request.custom_mode}: {response.mode_sent}')
        return response

    def on_arm(self, request, response):
        self.armed = request.value
        response.success = True
        self.get_logger().info(f'armed: {self.armed}')
        return response

    def on_command(self, request, response):
        response.success = request.command == 187
        self.get_logger().info(
            f'command {request.command}({request.param1:.1f}, {request.param2}) '
            f'at {[round(v, 2) for v in self.position]}')
        return response

    def on_param(self, request, response):
        response.success = request.param_id == 'MIS_TAKEOFF_ALT'
        self.takeoff_altitude = request.value.double_value
        self.get_logger().info(f'{request.param_id} = {self.takeoff_altitude}')
        return response

    def move_to(self, target):
        distance = math.dist(target, self.position)
        fraction = min(1.0, SPEED * DT / distance) if distance else 1.0
        self.position = [p + (t - p) * fraction for p, t in zip(self.position, target)]
        return fraction == 1.0

    def tick(self):
        x, y, _ = self.position
        if self.armed and self.mode == 'OFFBOARD' and self.setpoint:
            self.move_to(self.setpoint)
        elif self.armed and self.mode == 'AUTO.TAKEOFF':
            if self.move_to([x, y, self.takeoff_altitude]):
                self.mode = 'AUTO.LOITER'
        elif self.armed and self.mode == 'AUTO.LAND' and self.move_to([x, y, 0.0]):
            self.armed = False
            self.get_logger().info(f'landed at {x:.2f}, {y:.2f}')

        stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(State(connected=True, armed=self.armed, mode=self.mode))
        pose = PoseStamped()
        pose.header.stamp = stamp
        p = pose.pose.position
        p.x, p.y, p.z = self.position
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)
        north = math.degrees(y / 6371000.0)
        east = math.degrees(x / 6371000.0 / math.cos(math.radians(LAT)))
        self.gps_pub.publish(NavSatFix(latitude=LAT + north, longitude=LON + east))


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeMavros())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

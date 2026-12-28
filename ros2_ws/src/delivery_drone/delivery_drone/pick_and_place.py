"""Pick up a parcel, deliver it, return home and wait for the next job.

Coordinates are metres relative to the takeoff point.

While hovering at home:
* publish [pick_x, pick_y, drop_x, drop_y] on /mission_coords for another delivery
* call the /land service to land
"""

import math
import subprocess

from delivery_drone.offboard_mission import OffboardMission, Phase, run
from mavros_msgs.srv import CommandLong
from std_msgs.msg import Empty, Float64MultiArray
from std_srvs.srv import Trigger

MAV_CMD_DO_SET_ACTUATOR = 187


class PickAndPlace(OffboardMission):
    def __init__(self):
        super().__init__('pick_and_place', xy_speed=0.8)
        self.pick = tuple(self.declare_parameter(f'pick_{a}', v).value
                          for a, v in (('x', 2.0), ('y', 0.0)))
        self.drop = tuple(self.declare_parameter(f'drop_{a}', v).value
                          for a, v in (('x', 4.0), ('y', 2.0)))
        self.cruise_altitude = self.declare_parameter('cruise_altitude', 2.0).value
        self.pick_altitude = self.declare_parameter('pick_altitude', 0.22).value
        self.drop_altitude = self.declare_parameter('drop_altitude', 0.25).value
        self.settle_time = self.declare_parameter('settle_time', 2.0).value
        # AUX output values, from -1 to 1. Check these against your servo.
        self.gripper_closed = self.declare_parameter('gripper_closed', 1.0).value
        self.gripper_open = self.declare_parameter('gripper_open', -1.0).value
        self.simulation = self.declare_parameter('simulation', False).value

        self.legs = []           # (label, goal, tolerance, action) still to be flown
        self.settled_ticks = 0
        self.attach_pub = self.create_publisher(Empty, '/parcel/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/parcel/detach', 10)
        self.command_client = self.create_client(CommandLong, '/mavros/cmd/command')
        self.create_subscription(
            Float64MultiArray, '/mission_coords', self._on_mission_coords, 10)
        self.create_service(Trigger, '/land', self._on_land)

    def on_start(self):
        self._start_delivery()

    def _start_delivery(self):
        def over(xy, altitude):
            return self.from_home(xy[0], xy[1], altitude)

        cruise = self.cruise_altitude
        self.legs = [
            ('climb', self.from_home(0.0, 0.0, cruise), 0.12, None),
            ('fly to pickup', over(self.pick, cruise), 0.12, None),
            ('descend to parcel', over(self.pick, self.pick_altitude), 0.08, self.grip),
            ('lift parcel', over(self.pick, cruise), 0.12, None),
            ('fly to drop-off', over(self.drop, cruise), 0.12, None),
            ('descend to drop-off', over(self.drop, self.drop_altitude), 0.10, self.release),
            ('climb', over(self.drop, cruise), 0.12, None),
            ('return home', self.from_home(0.0, 0.0, cruise), 0.12, None),
        ]
        if self.simulation:
            self._place_parcel_in_gazebo()
        self._begin_leg()

    def _begin_leg(self):
        self.settled_ticks = 0
        self.goal = self.legs[0][1]
        self.get_logger().info(f'Next: {self.legs[0][0]}.')

    def on_pause(self):
        self.settled_ticks = 0

    def step(self):
        if not self.legs:
            return  # hovering at home
        _, _, tolerance, action = self.legs[0]
        if not self.reached_goal(tolerance):
            self.settled_ticks = 0
            return
        if action is not None:
            self.settled_ticks += 1
            if self.settled_ticks * self.DT < self.settle_time:
                return
            action()
        self.legs.pop(0)
        if self.legs:
            self._begin_leg()
        else:
            self.get_logger().info(
                'Delivery complete. Hovering: publish /mission_coords or call /land.')

    def _hovering(self):
        return self.phase is Phase.FLYING and not self.legs

    def _on_mission_coords(self, msg):
        if len(msg.data) != 4 or not all(math.isfinite(v) for v in msg.data):
            self.get_logger().warn('Expected 4 numbers: [pick_x, pick_y, drop_x, drop_y].')
        elif not self._hovering():
            self.get_logger().warn('Ignored: a new job is accepted only while hovering at home.')
        else:
            self.pick, self.drop = tuple(msg.data[:2]), tuple(msg.data[2:])
            self._start_delivery()

    def _on_land(self, _request, response):
        response.success = self._hovering()
        if response.success:
            self.land()
        response.message = 'Landing.' if response.success else 'Only while hovering at home.'
        return response

    # -- Gripper ---------------------------------------------------------------

    def grip(self):
        self.get_logger().info('Gripper: close.')
        self.attach_pub.publish(Empty())
        self._set_gripper(self.gripper_closed)

    def release(self):
        self.get_logger().info('Gripper: open.')
        self.detach_pub.publish(Empty())
        self._set_gripper(self.gripper_open)

    def _set_gripper(self, value):
        if not self.command_client.service_is_ready():
            self.get_logger().error('Gripper command not sent: /mavros/cmd/command is missing.')
            return
        request = CommandLong.Request(command=MAV_CMD_DO_SET_ACTUATOR, param1=float(value))
        # NaN leaves the other five actuators as they are; 0 would move them.
        for i in range(2, 7):
            setattr(request, f'param{i}', math.nan)
        self.command_client.call_async(request).add_done_callback(self._on_gripper_result)

    def _on_gripper_result(self, future):
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error('PX4 rejected the gripper command.')

    def _place_parcel_in_gazebo(self):
        self.detach_pub.publish(Empty())
        x, y, _ = self.from_home(*self.pick, 0.0)
        try:
            subprocess.Popen(
                ['gz', 'service', '-s', '/world/default/set_pose',
                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '1000',
                 '--req', f'name: "parcel", position: {{x: {x}, y: {y}, z: 0.05}}'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except FileNotFoundError:
            self.get_logger().warn('gz not found: the parcel was not moved.')


def main(args=None):
    run(PickAndPlace, args)

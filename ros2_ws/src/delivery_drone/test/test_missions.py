"""Fly the mission nodes against a simple simulated drone and a fake clock."""

import math

from delivery_drone.aruco_spiral_search import ArucoSpiralSearch
from delivery_drone.dynamic_waypoints import DynamicWaypoints
from delivery_drone.global_waypoints import GlobalWaypoints, gps_offset
from delivery_drone.offboard_mission import Phase
from delivery_drone.pick_and_place import PickAndPlace
from delivery_drone.waypoint_mission import WaypointMission
from geometry_msgs.msg import Point, PoseStamped
from mavros_msgs.msg import State
import pytest
import rclpy
from rclpy.clock import ClockType
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger


class FakeClock:
    seconds = 100.0

    def now(self):
        return Time(nanoseconds=int(self.seconds * 1e9), clock_type=ClockType.ROS_TIME)


class FakeClient:
    def __init__(self, handler):
        self.handler = handler

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.handler(request)
        return rclpy.task.Future()


class Flight:
    """A drone that follows setpoints, connected directly to one node."""

    def __init__(self, node, start=(0.0, 0.0, 0.0)):
        self.node = node
        self.clock = FakeClock()
        node.get_clock = lambda: self.clock
        self.position = list(start)
        self.setpoint = None
        self.largest_step = 0.0
        self.mode = 'POSCTL'
        self.armed = False
        self.mode_requests = []
        self.arm_requests = 0
        self.commands = []
        node.mode_client = FakeClient(self._on_mode)
        node.arming_client = FakeClient(self._on_arm)
        node.command_client = FakeClient(self.commands.append)
        node.setpoint_pub.publish = self._on_setpoint

    def _on_mode(self, request):
        self.mode_requests.append(request.custom_mode)
        self.mode = request.custom_mode

    def _on_arm(self, request):
        self.arm_requests += 1
        self.armed = request.value

    def _on_setpoint(self, msg):
        p = msg.pose.position
        new = (p.x, p.y, p.z)
        if self.setpoint is not None:
            self.largest_step = max(self.largest_step, math.dist(new, self.setpoint))
        self.setpoint = new

    def tick(self):
        self.node._on_state(State(connected=True, armed=self.armed, mode=self.mode))
        pose = PoseStamped()
        p = pose.pose.position
        p.x, p.y, p.z = self.position
        pose.pose.orientation.w = 1.0
        self.node._on_pose(pose)
        self.node.control_loop()
        self.clock.seconds += 0.05
        if self.armed and self.mode == 'OFFBOARD':
            self.position = list(self.setpoint)
        elif self.armed and self.mode == 'AUTO.LAND':
            self.position[2] -= 0.05
            if self.position[2] <= 0.0:
                self.position[2] = 0.0
                self.armed = False

    def run(self, seconds):
        for _ in range(round(seconds * 20)):
            self.tick()

    def run_until(self, condition, limit=600):
        for _ in range(limit * 20):
            if condition():
                return
            self.tick()
        raise AssertionError(f'timed out: {self.node.phase}, position {self.position}')


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def fly():
    nodes = []

    def start(node_class, auto_arm=True, position=(0.0, 0.0, 0.0), **parameters):
        node = node_class()
        nodes.append(node)
        node.auto_arm = auto_arm
        for name, value in parameters.items():
            assert hasattr(node, name)
            setattr(node, name, value)
        return Flight(node, position)

    yield start
    for node in nodes:
        node.destroy_node()


ALL_MISSIONS = [
    WaypointMission, DynamicWaypoints, GlobalWaypoints, PickAndPlace, ArucoSpiralSearch]


@pytest.mark.parametrize('mission', ALL_MISSIONS)
def test_pilot_takeover_is_never_fought(fly, mission):
    flight = fly(mission)
    flight.run(12)
    assert flight.node.phase is Phase.FLYING
    flight.mode_requests.clear()

    flight.mode = 'POSCTL'
    for _ in range(200):
        flight.position[0] += 0.05   # the pilot flies 10 m away
        flight.tick()
    assert flight.mode_requests == []
    assert flight.node.phase is Phase.PAUSED
    assert math.dist(flight.setpoint, flight.position) < 0.1

    flight.largest_step = 0.0
    flight.mode = 'OFFBOARD'         # the pilot hands control back
    flight.run(5)
    assert flight.node.phase is Phase.FLYING
    assert flight.largest_step < 0.08


@pytest.mark.parametrize('mission', ALL_MISSIONS)
def test_never_rearms(fly, mission):
    flight = fly(mission)
    flight.run(12)
    flight.arm_requests = 0
    flight.armed = False
    flight.run(10)
    assert flight.arm_requests == 0
    assert flight.node.phase is Phase.DONE


@pytest.mark.parametrize('mission', ALL_MISSIONS)
def test_requests_nothing_without_auto_arm(fly, mission):
    flight = fly(mission, auto_arm=False)
    flight.run(10)
    assert flight.mode_requests == []
    assert flight.arm_requests == 0


def test_auto_arm_is_off_by_default():
    node = WaypointMission()
    assert node.auto_arm is False
    node.destroy_node()


def test_home_is_the_takeoff_point_after_a_manual_takeoff(fly):
    flight = fly(WaypointMission, auto_arm=False, position=(1.0, 2.0, 0.5))
    flight.run(5)
    flight.armed = True
    flight.position[2] = 8.0
    flight.run(1)
    flight.mode = 'OFFBOARD'
    flight.run(1)
    assert flight.node.home == (1.0, 2.0, 0.5)


def test_refuses_to_start_when_already_armed(fly):
    flight = fly(WaypointMission)
    flight.armed = True
    flight.position[2] = 8.0
    flight.run(10)
    assert flight.node.phase is Phase.WAITING_FOR_START
    assert flight.mode_requests == []


def test_pilot_can_take_over_during_landing(fly):
    flight = fly(WaypointMission)
    flight.run_until(lambda: flight.node.phase is Phase.LANDING and flight.mode == 'AUTO.LAND')
    flight.mode_requests.clear()
    flight.mode = 'POSCTL'
    flight.run(10)
    assert flight.mode_requests == []


def test_waypoint_mission_visits_all_then_lands(fly):
    flight = fly(WaypointMission, position=(10.0, -4.0, 0.3))
    flight.run_until(lambda: flight.node.phase is Phase.DONE)
    assert flight.node.index == 5
    assert flight.mode_requests[-1] == 'AUTO.LAND'
    assert flight.position[:2] == pytest.approx([10.0, -4.0], abs=0.05)


def test_spiral_has_no_jump_and_lands_at_centre(fly):
    flight = fly(ArucoSpiralSearch)
    furthest = 0.0
    while flight.node.phase is not Phase.DONE:
        flight.tick()
        if flight.node.stage == 'spiral':
            furthest = max(furthest, math.dist(flight.setpoint[:2], (3.0, 2.0)))
    assert flight.largest_step < 0.08
    assert furthest == pytest.approx(5.0, abs=0.1)
    assert flight.position == pytest.approx([3.0, 2.0, 0.0], abs=0.05)


def test_dynamic_waypoint_waits_for_climb_then_lands(fly):
    flight = fly(DynamicWaypoints)
    flight.run_until(lambda: flight.node.phase is Phase.FLYING)
    flight.node._on_waypoint(Point(x=3.0, y=1.0, z=4.0))
    flight.node._on_waypoint(Point(x=5.0, y=1.0, z=0.0))
    while not flight.node.climbed:
        flight.tick()
        assert flight.position[:2] == pytest.approx([0.0, 0.0], abs=0.01)
    highest = 0.0
    while flight.node.phase is not Phase.DONE:
        flight.tick()
        highest = max(highest, flight.position[2])
    assert highest == pytest.approx(4.0, abs=0.05)
    assert flight.position == pytest.approx([5.0, 1.0, 0.0], abs=0.05)


def test_clear_waypoints_stops_the_drone(fly):
    flight = fly(DynamicWaypoints)
    flight.run_until(lambda: flight.node.climbed)
    flight.node._on_waypoint(Point(x=50.0, y=0.0, z=4.0))
    flight.run(5)
    flight.node._on_clear(Trigger.Request(), Trigger.Response())
    where = list(flight.position)
    flight.run(5)
    assert math.dist(where, flight.position) < 0.1


def test_bad_waypoint_is_rejected(fly):
    flight = fly(DynamicWaypoints)
    flight.run(12)
    flight.node._on_waypoint(Point(x=math.nan, y=0.0, z=4.0))
    assert not flight.node.queue


def test_gps_waypoint_uses_height_above_takeoff(fly):
    flight = fly(GlobalWaypoints)
    lat, lon = 28.5450, 77.1926
    # Ellipsoid height around Delhi, tens of metres below the sea level height.
    flight.node._on_gps(NavSatFix(latitude=lat, longitude=lon, altitude=160.0))
    flight.run(12)
    target = (lat + 0.0001, lon + 0.0002)
    flight.node._on_global_waypoint(
        NavSatFix(latitude=target[0], longitude=target[1], altitude=6.0))
    flight.run(60)
    east, north = gps_offset(lat, lon, *target)
    assert (east, north) == pytest.approx((19.53, 11.12), abs=0.05)
    assert flight.position == pytest.approx([east, north, 6.0], abs=0.05)


def test_far_gps_waypoint_is_rejected(fly):
    flight = fly(GlobalWaypoints)
    flight.node._on_gps(NavSatFix(latitude=28.5450, longitude=77.1926))
    flight.run(12)
    flight.node._on_global_waypoint(NavSatFix(latitude=0.0, longitude=0.0, altitude=6.0))
    assert not flight.node.queue


def test_pick_and_place_delivers_twice_then_lands(fly):
    flight = fly(PickAndPlace)
    gripper = []
    flight.node.command_client = FakeClient(
        lambda request: gripper.append((request, tuple(flight.position))))
    flight.run_until(lambda: flight.node._hovering())
    assert [r.param1 for r, _ in gripper] == [1.0, -1.0]
    assert gripper[0][1] == pytest.approx((2.0, 0.0, 0.22), abs=0.02)
    assert gripper[1][1] == pytest.approx((4.0, 2.0, 0.25), abs=0.02)
    assert all(math.isnan(getattr(gripper[0][0], f'param{i}')) for i in range(2, 7))

    flight.node._on_mission_coords(Float64MultiArray(data=[1.0, 1.0, -2.0, 0.0]))
    flight.run(1)
    refused = flight.node._on_land(Trigger.Request(), Trigger.Response())
    assert not refused.success        # busy with a delivery
    flight.run_until(lambda: flight.node._hovering())
    assert gripper[2][1] == pytest.approx((1.0, 1.0, 0.22), abs=0.02)

    assert flight.node._on_land(Trigger.Request(), Trigger.Response()).success
    flight.run_until(lambda: flight.node.phase is Phase.DONE)


def test_config_file_matches_the_nodes():
    """Catch misspelled settings, which ROS would silently ignore."""
    from pathlib import Path

    import yaml
    config = yaml.safe_load(
        (Path(__file__).parents[1] / 'config' / 'missions.yaml').read_text())
    for mission in ALL_MISSIONS:
        node = mission()
        for name, value in config[node.get_name()]['ros__parameters'].items():
            assert node.has_parameter(name), f'{node.get_name()}: {name}'
            assert Parameter(name, value=value).type_ == node.get_parameter(name).type_
        node.destroy_node()

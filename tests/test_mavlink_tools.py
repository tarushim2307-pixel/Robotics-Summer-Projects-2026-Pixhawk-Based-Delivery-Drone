"""Check the MAVLink tools against a scripted PX4."""

import math
import time

import pytest

from mavlink_tools import altitude_test, px4_link
from mavlink_tools.mission_planner import MissionPlanner
from mavlink_tools.precision_landing import PrecisionLander
from mavlink_tools.px4_link import mavlink

MARKER = (28.5450, 77.1926)
BESIDE_MARKER = (28.54504, 77.1926)  # about 4 m away
VEHICLE = 1


class Message:
    def __init__(self, kind, source=VEHICLE, **fields):
        self.kind, self.source = kind, source
        self.__dict__.update(fields)

    def get_type(self):
        return self.kind

    def get_srcSystem(self):
        return self.source


def heartbeat(armed, source=VEHICLE, autopilot=mavlink.MAV_AUTOPILOT_PX4):
    flag = mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
    return Message("HEARTBEAT", source, base_mode=flag, autopilot=autopilot)


def position(altitude, where=BESIDE_MARKER, above_sea=216.0):
    return Message("GLOBAL_POSITION_INT", lat=int(where[0] * 1e7), lon=int(where[1] * 1e7),
                   alt=int((above_sea + altitude) * 1000), relative_alt=int(altitude * 1000))


def ack(command, result=mavlink.MAV_RESULT_ACCEPTED):
    return Message("COMMAND_ACK", command=command, result=result)


class FakePX4:
    """Replays messages, skipping those a caller did not ask for."""

    target_system = target_component = VEHICLE

    def __init__(self, *messages):
        self.messages = list(messages)
        self.sent = []
        self.mav = self

    def recv_match(self, type=None, blocking=False, timeout=None):
        wanted = [type] if isinstance(type, str) else type
        while self.messages:
            message = self.messages.pop(0)
            if message.get_type() in wanted:
                return message
        raise AssertionError("the tool asked for more messages than expected")

    def command_long_send(self, _system, _component, command, _confirmation, *params):
        self.sent.append((command, params))

    def mission_count_send(self, _system, _component, count, _type):
        self.count = count

    def mission_item_int_send(self, _system, _component, seq, frame, command, *rest):
        self.sent.append((seq, frame, command, rest))


def test_takeoff_goes_straight_up_with_altitude_above_sea():
    px4 = FakePX4(position(0.0), ack(mavlink.MAV_CMD_NAV_TAKEOFF))
    assert px4_link.takeoff(px4, 10.0)
    _, params = px4.sent[0]
    assert math.isnan(params[4]) and math.isnan(params[5])
    assert params[6] == pytest.approx(226.0)


def test_command_ignores_answers_to_other_commands():
    px4 = FakePX4(ack(999), ack(mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                mavlink.MAV_RESULT_DENIED))
    assert not px4_link.arm(px4)


def test_mission_starts_with_takeoff_and_has_no_zero_position():
    items = MissionPlanner.build_mission([(28.0, 77.0), MARKER], 10, 15, 5)
    assert [i["seq"] for i in items] == [0, 1, 2]
    assert items[0]["command"] == mavlink.MAV_CMD_NAV_TAKEOFF
    assert all(i["lat"] and i["lon"] for i in items)
    assert (items[-1]["lat"], items[-1]["lon"]) == MARKER


def test_mission_upload():
    px4 = FakePX4(*(Message("MISSION_REQUEST_INT", seq=i) for i in range(2)),
                  Message("MISSION_ACK", type=mavlink.MAV_MISSION_ACCEPTED))
    assert MissionPlanner(px4).plan_and_upload([MARKER])
    assert px4.count == 2
    assert [item[0] for item in px4.sent] == [0, 1]
    assert px4.sent[1][3][6:9] == (285450000, 771926000, 5.0)


def test_landing_is_not_started_on_the_ground_or_before_the_final_leg():
    px4 = FakePX4(
        heartbeat(armed=True),
        Message("MISSION_CURRENT", seq=1), position(0.0),   # still on the ground
        Message("MISSION_CURRENT", seq=0), position(9.0),   # still taking off
        Message("MISSION_CURRENT", seq=1), position(6.0))   # ready
    assert MissionPlanner(px4).wait_until_near_marker(MARKER, final_seq=1)
    assert px4.messages == []


def test_ground_station_heartbeat_is_not_the_drone_disarming():
    px4 = FakePX4(
        heartbeat(False, source=255, autopilot=mavlink.MAV_AUTOPILOT_INVALID),
        heartbeat(armed=False))
    assert not MissionPlanner(px4).wait_until_near_marker(MARKER, final_seq=1)
    assert px4.messages == []


def test_precision_landing_mode_and_marker_stream():
    px4 = FakePX4(ack(mavlink.MAV_CMD_DO_SET_MODE))
    targets = []
    px4.landing_target_send = lambda *fields: targets.append(fields)
    lander = PrecisionLander(px4, rate_hz=100, lost_timeout=0.2)
    lander.update_detection({"angle_x": 0.1, "angle_y": -0.2, "distance": 3.0})
    assert lander.start()
    time.sleep(0.4)
    sent = len(targets)
    time.sleep(0.1)
    lander.stop()
    assert px4.sent[0][1][1:3] == (4, 9)        # PX4 AUTO / PRECLAND
    assert targets[0][3:6] == (0.1, -0.2, 3.0)
    assert len(targets) == sent                 # nothing is sent once the marker is lost


def test_altitude_test_completes(monkeypatch):
    monkeypatch.setattr(altitude_test, "HOLD_TIME", 0.0)
    px4 = FakePX4(
        ack(mavlink.MAV_CMD_COMPONENT_ARM_DISARM), position(0.0),
        ack(mavlink.MAV_CMD_NAV_TAKEOFF), position(4.0), position(9.6), position(10.0),
        ack(mavlink.MAV_CMD_DO_SET_MODE), position(3.0), heartbeat(armed=False))
    assert altitude_test.run_test(px4, 10.0)
    assert px4.sent[-1][1][1:3] == (4, 6)       # PX4 AUTO / LAND


def test_altitude_test_returns_home_when_stopped(monkeypatch):
    def interrupted(*_):
        raise KeyboardInterrupt
    monkeypatch.setattr(altitude_test, "climb", interrupted)
    px4 = FakePX4(
        ack(mavlink.MAV_CMD_COMPONENT_ARM_DISARM), position(0.0),
        ack(mavlink.MAV_CMD_NAV_TAKEOFF), ack(mavlink.MAV_CMD_DO_SET_MODE),
        position(2.0), heartbeat(armed=False))
    assert not altitude_test.run_test(px4, 10.0)
    assert px4.sent[-1][1][1:3] == (4, 5)       # PX4 AUTO / RTL
    assert px4.messages == []                   # it waited for touchdown

"""ApLink against hand-made MAVLink messages (no ROS, no flight controller needed).

The flight itself is checked against ArduCopter SITL by scripts/ap_sitl_check.py.
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ardupilot_to_ros2.link import (
    GUIDED,
    POSITION_YAW_MASK,
    TAKEOFF_RETRY_S,
    ApLink,
    heading_deg,
    mavlink,
)

FC = (1, mavlink.MAV_COMP_ID_AUTOPILOT1)
GUIDED_NUM, LOITER_NUM, LAND_NUM = 4, 5, 9


class Log:
    def __init__(self):
        self.infos, self.errors = [], []

    def info(self, text):
        self.infos.append(text)

    def error(self, text):
        self.errors.append(text)


class FakeMav:
    def __init__(self):
        self.commands, self.targets = [], []

    def command_long_send(self, system, component, command, confirmation, *params):
        self.commands.append((command, params))

    def set_position_target_local_ned_send(self, *args):
        self.targets.append(args)


class FakeConn:
    target_system, target_component = 1, 1

    def __init__(self):
        self.mav = FakeMav()
        self.modes = []

    def mode_mapping(self):
        return {"GUIDED": GUIDED_NUM, "LOITER": LOITER_NUM, "LAND": LAND_NUM}

    def set_mode(self, num):
        self.modes.append(num)


def msg(m, src=FC):
    """Give a message the header it would have arriving from ``src`` (system, component)."""
    m.pack(mavlink.MAVLink(None, srcSystem=src[0], srcComponent=src[1]))
    return m


def heartbeat(mode=GUIDED_NUM, armed=False, src=FC):
    base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    hb = mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                           base, mode, mavlink.MAV_STATE_STANDBY, 3)
    return msg(hb, src)


def landed(state):
    return msg(mavlink.MAVLink_extended_sys_state_message(0, state))


@pytest.fixture
def link():
    k = ApLink("unused", log=Log())
    k.conn = FakeConn()
    return k


def quat_yaw(deg):
    r = math.radians(deg) / 2
    return (math.cos(r), 0.0, 0.0, math.sin(r))


@pytest.mark.parametrize(("yaw", "expected"), [(0, 0), (90, 90), (-90, 270), (180, 180), (359.5, 359.5)])
def test_heading_is_clockwise_from_north(yaw, expected):
    assert heading_deg(quat_yaw(yaw)) == pytest.approx(expected % 360, abs=1e-9)


class SilentConn:
    """Opens, but no flight controller answers."""

    def wait_heartbeat(self, timeout):
        return None


def test_connect_retries_until_the_flight_controller_listens(monkeypatch):
    """SITL starts after the bridge in the simulation: refused connections are retried."""
    clock, opened = [0.0], []

    def open_conn(url, **kw):
        opened.append(clock[0])
        if len(opened) < 3:
            raise ConnectionRefusedError(111, "Connection refused")
        return SilentConn()

    monkeypatch.setattr("ardupilot_to_ros2.link.mavutil.mavlink_connection", open_conn)
    monkeypatch.setattr("ardupilot_to_ros2.link.time.monotonic", lambda: clock[0])
    monkeypatch.setattr("ardupilot_to_ros2.link.time.sleep", lambda s: clock.__setitem__(0, clock[0] + s))
    with pytest.raises(TimeoutError, match="no heartbeat"):
        ApLink("tcp:127.0.0.1:5760", log=Log()).connect(timeout=10)
    assert opened == [0.0, 1.0, 2.0]


def test_connect_gives_up_after_the_timeout(monkeypatch):
    def refuse(url, **kw):
        raise ConnectionRefusedError(111, "Connection refused")

    clock = [0.0]
    monkeypatch.setattr("ardupilot_to_ros2.link.mavutil.mavlink_connection", refuse)
    monkeypatch.setattr("ardupilot_to_ros2.link.time.monotonic", lambda: clock[0])
    monkeypatch.setattr("ardupilot_to_ros2.link.time.sleep", lambda s: clock.__setitem__(0, clock[0] + s))
    with pytest.raises(TimeoutError, match="cannot open"):
        ApLink("tcp:127.0.0.1:5760", log=Log()).connect(timeout=5)
    assert clock[0] == 5.0


def test_heartbeat_gives_armed_and_arducopter_mode_name(link):
    assert link.handle(heartbeat(GUIDED_NUM, armed=True)) == "HEARTBEAT"
    assert link.state.armed and link.state.mode == GUIDED
    link.handle(heartbeat(LAND_NUM, armed=False))
    assert not link.state.armed and link.state.mode == "LAND"


def test_messages_from_others_are_ignored(link):
    link.handle(heartbeat(LAND_NUM, armed=True))
    gcs = heartbeat(GUIDED_NUM, armed=False, src=(255, 190))
    camera = heartbeat(GUIDED_NUM, armed=False, src=(1, mavlink.MAV_COMP_ID_CAMERA))
    assert link.handle(gcs) == "" and link.handle(camera) == ""
    assert link.state.armed and link.state.mode == "LAND"


def test_position_and_attitude(link):
    link.handle(msg(mavlink.MAVLink_local_position_ned_message(0, 1.0, 2.0, -3.0, 0, 0, 0)), now=5.0)
    link.handle(msg(mavlink.MAVLink_attitude_quaternion_message(0, *quat_yaw(90), 0, 0, 0)), now=6.0)
    assert link.state.ned == (1.0, 2.0, -3.0) and link.state.ned_t == 5.0
    assert heading_deg(link.state.attitude) == pytest.approx(90.0, abs=1e-5)


@pytest.mark.parametrize(("state", "name"), [
    (mavlink.MAV_LANDED_STATE_ON_GROUND, "ON_GROUND"), (mavlink.MAV_LANDED_STATE_TAKEOFF, "TAKING_OFF"),
    (mavlink.MAV_LANDED_STATE_IN_AIR, "IN_AIR"), (mavlink.MAV_LANDED_STATE_LANDING, "LANDING"),
    (mavlink.MAV_LANDED_STATE_UNDEFINED, "UNKNOWN")])
def test_landed_state_names_match_px4_bridge(link, state, name):
    link.handle(landed(state))
    assert link.state.landed == name


def sys_status(enabled, healthy, present=None):
    present = enabled if present is None else present
    return msg(mavlink.MAVLink_sys_status_message(present, enabled, healthy, 0, 12000, 0, 100,
                                                  0, 0, 0, 0, 0, 0))


def test_sensor_health_and_prearm(link):
    gyro, acc, mag = (mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO, mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL,
                      mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG)
    prearm = mavlink.MAV_SYS_STATUS_PREARM_CHECK
    link.handle(sys_status(gyro | acc | mag | prearm, gyro | acc))
    h = link.state.health
    assert h.gyro and h.acc and not h.mag and not h.armable
    # No compass enabled (e.g. heading from a dual-antenna RTK): nothing to wait for.
    link.handle(sys_status(gyro | acc | prearm, gyro | acc | prearm))
    assert h.mag and h.armable


def ekf(flags):
    return msg(mavlink.MAVLink_ekf_status_report_message(flags, 0, 0, 0, 0, 0))


def test_local_and_global_position_health(link):
    good = (mavlink.EKF_ATTITUDE | mavlink.EKF_VELOCITY_HORIZ | mavlink.EKF_POS_HORIZ_REL
            | mavlink.EKF_POS_VERT_ABS | mavlink.EKF_POS_HORIZ_ABS)
    link.handle(ekf(good))
    assert link.state.health.ned and not link.state.health.globalpos  # no 3D fix yet
    link.handle(msg(mavlink.MAVLink_gps_raw_int_message(0, 6, 0, 0, 0, 0, 0, 0, 0, 20)))  # RTK fixed
    link.handle(ekf(good))
    assert link.state.health.globalpos
    link.handle(ekf(good | mavlink.EKF_CONST_POS_MODE))
    assert not link.state.health.ned
    link.handle(ekf(good & ~mavlink.EKF_POS_HORIZ_REL))
    assert not link.state.health.ned


def home_msg(n, e, d):
    return msg(mavlink.MAVLink_home_position_message(0, 0, 0, n, e, d, [1, 0, 0, 0], 0, 0, 0))


def local(n, e, d):
    return msg(mavlink.MAVLink_local_position_ned_message(0, n, e, d, 0, 0, 0))


def test_position_is_relative_to_home(link):
    link.handle(local(-3.6, 5.8, -7.66))
    assert link.position() is None and not link.state.health.homepos  # no home yet: nothing to publish
    # Flight of 2026-12-08: home 1.64 m below the EKF origin's height, about 6.8 m away horizontally.
    link.handle(home_msg(-3.6, 5.8, -1.66))
    assert link.state.health.homepos
    assert link.position() == pytest.approx((0.0, 0.0, -6.0))


def test_home_without_ekf_origin_is_ignored(link):
    link.handle(home_msg(float("nan"), float("nan"), float("nan")))
    assert link.state.home is None and not link.state.health.homepos


def test_home_follows_arming_on_the_ground_but_not_in_the_air(link):
    link.handle(landed(mavlink.MAV_LANDED_STATE_ON_GROUND))
    link.handle(home_msg(0.0, 0.0, 0.0))  # set where the EKF first had GPS
    link.handle(home_msg(6.0, 0.0, -0.1))  # carried 6 m and armed: ArduPilot moves home
    assert link.state.home == (6.0, 0.0, -0.1) and "home moved 6.0 m" in link.log.infos[-1]
    link.handle(landed(mavlink.MAV_LANDED_STATE_IN_AIR))
    link.handle(home_msg(20.0, 0.0, 0.0))  # e.g. "set home here" from a ground station in flight
    assert link.state.home == (6.0, 0.0, -0.1) and "keeping the take-off home" in link.log.errors[-1]


def commands(link, command):
    return [p for c, p in link.conn.mav.commands if c == command]


def guided_armed_on_ground(link):
    link.set_guided(True)
    link.handle(heartbeat(GUIDED_NUM, armed=True))
    link.handle(landed(mavlink.MAV_LANDED_STATE_ON_GROUND))
    link.handle(home_msg(10.0, 20.0, -1.0))  # home away from the EKF origin


def test_set_guided_switches_modes(link):
    link.handle(heartbeat(LOITER_NUM))
    link.set_guided(True)
    assert link.conn.modes == [GUIDED_NUM]
    link.handle(heartbeat(GUIDED_NUM))
    link.set_guided(True)  # already there: no second request
    link.set_guided(False)
    assert link.conn.modes == [GUIDED_NUM, LOITER_NUM]


def test_take_off_command_then_targets_once_airborne(link, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr("ardupilot_to_ros2.link.time.monotonic", lambda: clock[0])
    guided_armed_on_ground(link)
    link.send_setpoint(0.0, 0.0, 0.0, 90.0)  # the mission's first setpoint: home, on the ground
    assert commands(link, mavlink.MAV_CMD_NAV_TAKEOFF) == [] and link.conn.mav.targets == []

    link.send_setpoint(0.1, 0.0, 1.5, 90.0)
    takeoffs = commands(link, mavlink.MAV_CMD_NAV_TAKEOFF)
    assert len(takeoffs) == 1 and takeoffs[0][6] == pytest.approx(1.5)
    assert link.conn.mav.targets == []  # held back on the ground (SITL: targets there block take-off)

    clock[0] += 1.0
    link.send_setpoint(0.1, 0.0, 1.6, 90.0)
    assert len(commands(link, mavlink.MAV_CMD_NAV_TAKEOFF)) == 1 and link.conn.mav.targets == []
    clock[0] += TAKEOFF_RETRY_S
    link.send_setpoint(0.1, 0.0, 1.6, 90.0)  # still on the ground: ask again
    assert len(commands(link, mavlink.MAV_CMD_NAV_TAKEOFF)) == 2

    link.handle(landed(mavlink.MAV_LANDED_STATE_TAKEOFF))
    link.send_setpoint(3.0, -2.0, 4.0, 90.0)
    assert len(link.conn.mav.targets) == 1
    t = link.conn.mav.targets[0]
    assert t[3] == mavlink.MAV_FRAME_LOCAL_NED and t[4] == POSITION_YAW_MASK
    assert t[5:8] == pytest.approx((13.0, 18.0, -5.0))  # home-relative -> EKF-origin frame, z down
    assert t[14] == pytest.approx(math.pi / 2)  # yaw in radians
    assert len(commands(link, mavlink.MAV_CMD_NAV_TAKEOFF)) == 2


def test_no_take_off_unless_guided_was_asked_for(link):
    link.handle(heartbeat(GUIDED_NUM, armed=True))  # e.g. the pilot switched to GUIDED
    link.handle(landed(mavlink.MAV_LANDED_STATE_ON_GROUND))
    link.send_setpoint(0.0, 0.0, 3.0, 0.0)
    assert commands(link, mavlink.MAV_CMD_NAV_TAKEOFF) == []


def test_no_targets_before_home_is_known(link):
    link.set_guided(True)
    link.handle(heartbeat(GUIDED_NUM, armed=True))
    link.handle(landed(mavlink.MAV_LANDED_STATE_IN_AIR))
    link.send_setpoint(1.0, 1.0, 5.0, 0.0)
    assert link.conn.mav.targets == [] and "no home position" in link.log.errors[-1]


def test_no_targets_outside_guided(link):
    link.set_guided(True)
    link.handle(heartbeat(LOITER_NUM, armed=True))  # pilot took over with the mode switch
    link.handle(landed(mavlink.MAV_LANDED_STATE_IN_AIR))
    link.send_setpoint(1.0, 1.0, 5.0, 0.0)
    assert link.conn.mav.targets == [] and commands(link, mavlink.MAV_CMD_NAV_TAKEOFF) == []


def test_arm_land_kill(link):
    link.arm(True)
    link.arm(False)
    link.kill()
    arms = commands(link, mavlink.MAV_CMD_COMPONENT_ARM_DISARM)
    assert [p[:2] for p in arms] == [(1.0, 0.0), (0.0, 0.0), (0.0, 21196.0)]
    link.land()
    assert link.conn.modes == [LAND_NUM]


def test_unknown_mode_is_logged_not_sent(link):
    link.set_mode("OFFBOARD")
    assert link.conn.modes == [] and "OFFBOARD" in link.log.errors[0]


def test_rejected_commands_are_logged_others_acks_ignored(link):
    ack = mavlink.MAVLink_command_ack_message
    link.handle(msg(ack(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, mavlink.MAV_RESULT_FAILED, 0, 0, 1, 191)))
    assert link.log.errors == ["flight controller rejected MAV_CMD_COMPONENT_ARM_DISARM: MAV_RESULT_FAILED"]
    link.handle(msg(ack(mavlink.MAV_CMD_NAV_TAKEOFF, mavlink.MAV_RESULT_FAILED, 0, 0, 255, 190)))
    link.handle(msg(ack(mavlink.MAV_CMD_NAV_TAKEOFF, mavlink.MAV_RESULT_ACCEPTED, 0, 0, 1, 191)))
    assert len(link.log.errors) == 1

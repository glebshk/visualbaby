"""MAVLink link to an ArduCopter flight controller (pymavlink), without ROS.

The ROS node (node.py) is a thin layer over this class, so the behaviour that matters can be tested
against ArduPilot SITL without ROS (scripts/ap_sitl_check.py) and unit-tested with plain MAVLink
messages (test/test_link.py).

What differs from PX4 and is handled here:
  - GUIDED is ArduCopter's mode for external position targets (PX4: OFFBOARD).
  - GUIDED does not take off from position targets: a landed copter stays on the ground until
    MAV_CMD_NAV_TAKEOFF (checked on ArduCopter 4.6.2 SITL). take_off_if_needed() sends it once
    the copter is armed, in GUIDED and on the ground, and a setpoint above ground has arrived.
  - GUIDED holds the last target; there is no offboard timeout to feed.
Frames: positions in and out are north, east, down relative to HOME, the take-off spot.
LOCAL_POSITION_NED is relative to the EKF origin instead, which is where the EKF first had a GPS
position (power-up, or wherever the drone was carried from): on the real drone's flight of
2026-12-08 home was 1.64 m away from it in height alone. ArduPilot moves home to the current spot at
each arming and reports it in HOME_POSITION; the link follows it while the copter is on the ground
and keeps it fixed in the air. ATTITUDE_QUATERNION rotates body FRD to NED, as PX4's attitude did.
"""

from __future__ import annotations

import math
import os
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

# MAVLink 2 messages (ArduPilot's default): without this pymavlink loads the MAVLink 1 dialect,
# whose message classes lack the extension fields (e.g. COMMAND_ACK's target_component).
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

mavlink = mavutil.mavlink

# SET_POSITION_TARGET_LOCAL_NED type_mask: use position and yaw; ignore velocity, acceleration, yaw rate.
POSITION_YAW_MASK = (
    mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)
# Streams the node publishes, and their rates (Hz). ArduPilot sends nothing it is not asked for.
STREAMS = {
    "LOCAL_POSITION_NED": 20.0,
    "ATTITUDE_QUATERNION": 50.0,  # tilt-corrects lidar points in the mission node
    "SYS_STATUS": 2.0,
    "EKF_STATUS_REPORT": 2.0,
    "EXTENDED_SYS_STATE": 5.0,
    "GPS_RAW_INT": 2.0,
    "HOME_POSITION": 0.5,  # also sent at once when home changes; this is the backup
}
# The names the mission node and the scripts know from PX4 (MAVSDK's LandedState).
LANDED_STATE_NAMES = {
    mavlink.MAV_LANDED_STATE_UNDEFINED: "UNKNOWN",
    mavlink.MAV_LANDED_STATE_ON_GROUND: "ON_GROUND",
    mavlink.MAV_LANDED_STATE_IN_AIR: "IN_AIR",
    mavlink.MAV_LANDED_STATE_TAKEOFF: "TAKING_OFF",
    mavlink.MAV_LANDED_STATE_LANDING: "LANDING",
}
GUIDED = "GUIDED"
HOLD_MODE = "LOITER"  # where "offboard off" leaves the copter: holds position on GPS
FORCE_DISARM_MAGIC = 21196  # MAV_CMD_COMPONENT_ARM_DISARM param2: disarm even in flight
TAKEOFF_MIN_SETPOINT_M = 0.5  # a setpoint below this is "stay on the ground"
TAKEOFF_RETRY_S = 5.0  # spool-up to lift-off took about 2 s in SITL
HOME_MOVE_LOG_M = 0.5  # report home changes larger than this
AIRBORNE = ("TAKING_OFF", "IN_AIR", "LANDING")


@dataclass
class Health:
    gyro: bool = False
    acc: bool = False
    mag: bool = False
    ned: bool = False  # local position usable
    globalpos: bool = False
    homepos: bool = False
    armable: bool = False


@dataclass
class State:
    """Latest telemetry. Times are time.monotonic() of reception (0: never received)."""

    heartbeat_t: float = 0.0
    armed: bool = False
    mode: str = ""
    ned: tuple[float, float, float] | None = None  # north, east, down (m) from the EKF origin
    home: tuple[float, float, float] | None = None  # home (take-off spot), same frame as ned
    ned_t: float = 0.0
    attitude: tuple[float, float, float, float] | None = None  # w, x, y, z: body FRD -> NED
    attitude_t: float = 0.0
    landed: str = "UNKNOWN"
    health: Health = field(default_factory=Health)
    gps_fix: int = 0


def heading_deg(q: tuple[float, float, float, float]) -> float:
    """Heading (deg, 0 = north, clockwise, [0, 360)) of a body FRD -> NED quaternion (w, x, y, z)."""
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    return yaw % 360.0


def sensors_ok(msg: Any, bit: int) -> bool:
    """A SYS_STATUS sensor is ok when it is healthy, or not enabled at all (nothing to wait for:
    e.g. no compass when the heading comes from RTK)."""
    if not msg.onboard_control_sensors_enabled & bit:
        return True
    return bool(msg.onboard_control_sensors_health & bit)


def ekf_local_ok(flags: int) -> bool:
    need = (mavlink.EKF_ATTITUDE | mavlink.EKF_VELOCITY_HORIZ | mavlink.EKF_POS_HORIZ_REL
            | mavlink.EKF_POS_VERT_ABS)
    return flags & need == need and not flags & mavlink.EKF_CONST_POS_MODE


class ApLink:
    """One MAVLink connection: a receive thread keeps ``state`` current; commands are thread-safe."""

    def __init__(self, url: str, baud: int = 460800, log: Any = None,
                 on_update: Callable[[str], None] | None = None) -> None:
        self.url = url
        self.baud = baud  # serial only
        self.log = log or _PrintLog()
        self.on_update = on_update  # called with the message type after ``state`` changed
        self.state = State()
        self.conn: Any = None
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.guided_wanted = False
        self.setpoint: tuple[float, float, float, float] | None = None  # north, east, up (m), yaw (deg)
        self._takeoff_sent_t = -math.inf

    # ------------------------------------------------------------------ connection

    def connect(self, timeout: float = 300.0) -> None:
        """Wait up to ``timeout`` s for the flight controller: the bridge may start before SITL
        listens (scripts/spawn-x500-aufdeckung.sh waits up to 3 min for Gazebo before SITL starts)
        or before the serial device exists."""
        deadline = time.monotonic() + timeout
        self.log.info(f"waiting for the flight controller on {self.url}")
        while True:
            try:
                # Companion computer: the vehicle's system id, component "onboard computer". Not
                # 255, which is the ground station's id (ArduPilot's GCS failsafe watches heartbeats
                # from SYSID_MYGCS). retries=1: one TCP attempt per call, this loop retries.
                self.conn = mavutil.mavlink_connection(
                    self.url, baud=self.baud, source_system=1,
                    source_component=mavlink.MAV_COMP_ID_ONBOARD_COMPUTER, retries=1)
                break
            except OSError as e:
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"cannot open {self.url} within {timeout:.0f} s: {e}") from e
                time.sleep(1.0)
        if self.conn.wait_heartbeat(timeout=max(deadline - time.monotonic(), 1.0)) is None:
            raise TimeoutError(f"no heartbeat on {self.url} within {timeout:.0f} s")
        self.log.info(f"flight controller found: system {self.conn.target_system}, "
                      f"autopilot type {self.conn.mav_type}")
        self.request_streams()
        self._thread = threading.Thread(target=self._receive, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self.conn is not None:
            self.conn.close()

    def request_streams(self) -> None:
        for name, hz in STREAMS.items():
            msg_id = getattr(mavlink, f"MAVLINK_MSG_ID_{name}")
            self._command(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        self._command(mavlink.MAV_CMD_REQUEST_MESSAGE, mavlink.MAVLINK_MSG_ID_HOME_POSITION)

    def _receive(self) -> None:
        while not self._stop.is_set():
            msg = self.conn.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            kind = self.handle(msg)
            if kind and self.on_update is not None:
                self.on_update(kind)

    # ------------------------------------------------------------------ telemetry

    def handle(self, msg: Any, now: float | None = None) -> str:
        """Update ``state`` from one MAVLink message; return its type ("" if ignored)."""
        now = time.monotonic() if now is None else now
        st = self.state
        kind = msg.get_type()
        if msg.get_srcSystem() != self.conn_target_system() or \
                msg.get_srcComponent() != mavlink.MAV_COMP_ID_AUTOPILOT1:
            return ""  # a ground station, a camera, a gimbal: not the flight controller
        if kind == "HEARTBEAT":
            st.heartbeat_t = now
            st.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            st.mode = mavutil.mode_string_v10(msg)
        elif kind == "LOCAL_POSITION_NED":
            st.ned, st.ned_t = (msg.x, msg.y, msg.z), now
        elif kind == "ATTITUDE_QUATERNION":
            st.attitude, st.attitude_t = (msg.q1, msg.q2, msg.q3, msg.q4), now
        elif kind == "EXTENDED_SYS_STATE":
            st.landed = LANDED_STATE_NAMES.get(msg.landed_state, "UNKNOWN")
        elif kind == "SYS_STATUS":
            h = st.health
            h.gyro = sensors_ok(msg, mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO)
            h.acc = sensors_ok(msg, mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL)
            h.mag = sensors_ok(msg, mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG)
            prearm = mavlink.MAV_SYS_STATUS_PREARM_CHECK
            h.armable = bool(msg.onboard_control_sensors_present & prearm
                             and msg.onboard_control_sensors_health & prearm)
        elif kind == "EKF_STATUS_REPORT":
            st.health.ned = ekf_local_ok(msg.flags)
            st.health.globalpos = bool(msg.flags & mavlink.EKF_POS_HORIZ_ABS) and st.gps_fix >= 3
        elif kind == "GPS_RAW_INT":
            st.gps_fix = msg.fix_type
        elif kind == "HOME_POSITION":
            self._update_home((msg.x, msg.y, msg.z))
        elif kind == "COMMAND_ACK":
            if msg.target_component not in (0, mavlink.MAV_COMP_ID_ONBOARD_COMPUTER):
                return ""  # the answer to someone else's command (e.g. the ground station's)
            if msg.result != mavlink.MAV_RESULT_ACCEPTED and msg.result != mavlink.MAV_RESULT_IN_PROGRESS:
                self.log.error(f"flight controller rejected {_enum_name('MAV_CMD', msg.command)}: "
                               f"{_enum_name('MAV_RESULT', msg.result)}")
        elif kind == "STATUSTEXT":
            self.log.info(f"flight controller: {msg.text}")
        else:
            return ""
        return kind

    def _update_home(self, home: tuple[float, float, float]) -> None:
        st = self.state
        if any(math.isnan(v) for v in home):
            return  # home set, but no EKF origin yet
        moved = math.dist(home, st.home) if st.home is not None else 0.0
        if st.home is not None and st.landed in AIRBORNE:
            if moved > HOME_MOVE_LOG_M:
                self.log.error(f"home moved {moved:.1f} m in flight (set from a ground station?): "
                               "keeping the take-off home as the frame")
            return
        if moved > HOME_MOVE_LOG_M:
            self.log.info(f"home moved {moved:.1f} m (ArduPilot sets it at each arming)")
        st.home = home
        st.health.homepos = True

    def position(self) -> tuple[float, float, float] | None:
        """North, east, down (m) relative to home; None until both are known."""
        st = self.state
        if st.ned is None or st.home is None:
            return None
        return (st.ned[0] - st.home[0], st.ned[1] - st.home[1], st.ned[2] - st.home[2])

    def conn_target_system(self) -> int:
        return int(self.conn.target_system) if self.conn is not None else 1

    # ------------------------------------------------------------------ commands

    def arm(self, on: bool = True) -> None:
        self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0 if on else 0.0)

    def kill(self) -> None:
        """Disarm at once, also in the air (the motors stop: the copter falls)."""
        self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE_DISARM_MAGIC)

    def set_mode(self, name: str) -> None:
        mapping = self.conn.mode_mapping() or {}
        if name not in mapping:
            self.log.error(f"flight controller has no mode {name!r} (known: {sorted(mapping)})")
            return
        with self._send_lock:
            self.conn.set_mode(mapping[name])

    def set_guided(self, on: bool) -> None:
        """PX4's offboard on/off: GUIDED, or hold position in LOITER."""
        self.guided_wanted = on
        if on and self.state.mode != GUIDED:
            self.set_mode(GUIDED)
        elif not on and self.state.mode == GUIDED:
            self.set_mode(HOLD_MODE)

    def land(self) -> None:
        self.set_mode("LAND")

    def send_setpoint(self, north: float, east: float, up: float, yaw_deg: float) -> None:
        """Position target relative to home (``up`` = height above home, positive)."""
        self.setpoint = (north, east, up, yaw_deg)
        if self.take_off_if_needed() or self.state.landed == "ON_GROUND":
            # Targets sent on the ground keep the copter there: with them forwarded right after the
            # take-off command, ArduCopter 4.6.2 SITL stayed ON_GROUND and auto-disarmed after 10 s.
            # Hold them back until it has lifted off.
            return
        if self.state.mode != GUIDED:
            return  # ArduPilot ignores targets outside GUIDED
        home = self.state.home
        if home is None:
            self.log.error("no home position yet: target not sent")
            return
        with self._send_lock:
            self.conn.mav.set_position_target_local_ned_send(
                0, self.conn.target_system, self.conn.target_component, mavlink.MAV_FRAME_LOCAL_NED,
                POSITION_YAW_MASK, north + home[0], east + home[1], -up + home[2],
                0, 0, 0, 0, 0, 0, math.radians(yaw_deg), 0)

    def take_off_if_needed(self, now: float | None = None) -> bool:
        """Send MAV_CMD_NAV_TAKEOFF when armed, in GUIDED, on the ground and asked to go up."""
        now = time.monotonic() if now is None else now
        st = self.state
        if not (self.guided_wanted and st.armed and st.mode == GUIDED and st.landed == "ON_GROUND"):
            return False
        if self.setpoint is None or self.setpoint[2] < TAKEOFF_MIN_SETPOINT_M:
            return False
        if now - self._takeoff_sent_t < TAKEOFF_RETRY_S:
            return False
        self._takeoff_sent_t = now
        alt = self.setpoint[2]  # ArduCopter's take-off altitude is above home
        self.log.info(f"on the ground in GUIDED: take-off command to {alt:.1f} m")
        self._command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        return True

    def _command(self, command: int, *params: float) -> None:
        p = [float(v) for v in params] + [0.0] * (7 - len(params))
        with self._send_lock:
            self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component,
                                            command, 0, *p)


def _enum_name(enum: str, value: int) -> str:
    entry = mavlink.enums.get(enum, {}).get(value)
    return entry.name if entry is not None else f"{enum} {value}"


class _PrintLog:
    def info(self, text: str) -> None:
        print(text)

    def error(self, text: str) -> None:
        print("ERROR:", text)

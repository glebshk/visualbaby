"""ROS 2 node: runs the aufdeckung MissionController against the flight controller: ArduCopter via
ardupilot_to_ros2, or PX4 via px4_to_ros2 (same topics).

Inputs
  /drone/out/pos/ned      geometry_msgs/PoseStamped  (x = N, y = E, z = D, from the local origin)
  /drone/out/heading      std_msgs/Float32            (deg, 0 = north)
  /drone/out/health       ros_msg/HEALTH
  /drone/out/state/land   std_msgs/String             (ON_GROUND / IN_AIR / ...)
  <lidar_topic>           sensor_msgs/PointCloud2     (sensor frame)
  /aufdeckung/rain        std_msgs/Float32MultiArray  optional active rain zones, cage ENU:
                                                      [x, y, r, x, y, r, ...]

Outputs
  /drone/in/arm, /drone/in/offboard/status, /drone/in/offboard/pos/ned, /drone/in/land
  /aufdeckung/phase       std_msgs/String
  /aufdeckung/route       nav_msgs/Path               (cage ENU, frame "map")
  /aufdeckung/height_map  nav_msgs/OccupancyGrid      (0..100 = 0..cage height)
  /aufdeckung/coverage    nav_msgs/OccupancyGrid      (100 = imaged)
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, QuaternionStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from ros_msg.msg import HEALTH, Vector4
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from aufdeckung.config import Config
from aufdeckung.planning.mission import MissionController, Phase
from aufdeckung.scenario.io import load_scenario
from aufdeckung.scenario.model import RainZone
from aufdeckung_ros.conversions import (
    SELF_FILTER_RADIUS_M,
    cage_enu_to_setpoint,
    cloud_xyz,
    enu_yaw_to_heading,
    heading_to_enu_yaw,
    lidar_to_world,
    px4_ned_to_cage_enu,
    tilt_deg,
)

QUEUE = 10
# The mode that follows /drone/in/offboard/pos/ned: PX4 OFFBOARD, ArduCopter GUIDED.
EXTERNAL_CONTROL_MODES = ("OFFBOARD", "GUIDED")


class AufdeckungNode(Node):
    def __init__(self) -> None:
        super().__init__("aufdeckung_mission")
        self.declare_parameter("home_x", 0.0)
        self.declare_parameter("home_y", -18.0)
        self.declare_parameter("config_file", "")
        self.declare_parameter("prior_scenario", "")
        self.declare_parameter("lidar_topic", "/lidar/points")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("auto_start", True)
        self.declare_parameter("lidar_self_filter", SELF_FILTER_RADIUS_M)
        # The mapping gates (tilt, range) are in the config (planner.lidar_max_tilt_deg,
        # planner.lidar_map_range), shared with the headless simulator and scripts/analyze_bag.py.
        # false: fly on the prior (layout plan) only, no lidar mapping. Separates "does the mission
        # fly" from "is the lidar map right" (Regelwerk 6.4: the layout plan is given in advance).
        self.declare_parameter("use_lidar", True)

        cfg = Config()
        cfg_file = str(self.get_parameter("config_file").value)
        if cfg_file:
            cfg = cfg.with_overrides(yaml.safe_load(Path(cfg_file).read_text()) or {})
        self.cfg = cfg
        self.home = (float(self.get_parameter("home_x").value), float(self.get_parameter("home_y").value))
        prior_file = str(self.get_parameter("prior_scenario").value)
        prior = load_scenario(prior_file).obstacles if prior_file else None
        self.ctrl = MissionController(cfg, self.home, prior=prior)
        self.beam_step = (cfg.lidar.v_max_deg - cfg.lidar.v_min_deg) / max(cfg.lidar.v_samples - 1, 1)

        self.pos: tuple[float, float, float] | None = None
        self.yaw = 0.0
        self.health_ok = False
        self.land_state = ""
        self.scan: tuple[np.ndarray, np.ndarray] | None = None
        self.rain: tuple[RainZone, ...] = ()
        self.started = False
        self.t0: float | None = None
        self.health: HEALTH | None = None
        self.attitude: tuple[float, float, float, float] | None = None
        self.attitude_time = -1e9
        self._warned_no_attitude = False
        self._scans_used = 0
        self._scans_skipped = 0
        self._last_gate_log = -1e9
        self.armed = False
        self.flight_mode = ""
        self._last_wait_log = -1e9
        self._last_retry = -1e9
        self._events_logged = 0
        self.finished = False

        self.sp_pub = self.create_publisher(Vector4, "/drone/in/offboard/pos/ned", QUEUE)
        self.arm_pub = self.create_publisher(Bool, "/drone/in/arm", QUEUE)
        self.offboard_pub = self.create_publisher(Bool, "/drone/in/offboard/status", QUEUE)
        self.land_pub = self.create_publisher(Bool, "/drone/in/land", QUEUE)
        self.phase_pub = self.create_publisher(String, "/aufdeckung/phase", QUEUE)
        self.route_pub = self.create_publisher(PathMsg, "/aufdeckung/route", QUEUE)
        self.height_pub = self.create_publisher(OccupancyGrid, "/aufdeckung/height_map", 1)
        self.cov_pub = self.create_publisher(OccupancyGrid, "/aufdeckung/coverage", 1)

        self.create_subscription(PoseStamped, "/drone/out/pos/ned", self.on_pose, QUEUE)
        self.create_subscription(Float32, "/drone/out/heading", self.on_heading, QUEUE)
        self.create_subscription(QuaternionStamped, "/drone/out/attitude", self.on_attitude, QUEUE)
        self.create_subscription(HEALTH, "/drone/out/health", self.on_health, QUEUE)
        self.create_subscription(String, "/drone/out/state/land", self.on_land_state, QUEUE)
        self.create_subscription(Bool, "/drone/out/armed", self.on_armed, QUEUE)
        self.create_subscription(String, "/drone/out/flightmode", self.on_flight_mode, QUEUE)
        self.create_subscription(PointCloud2, str(self.get_parameter("lidar_topic").value), self.on_lidar, 2)
        self.create_subscription(Float32MultiArray, "/aufdeckung/rain", self.on_rain, QUEUE)

        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self.tick)
        self.create_timer(1.0, self.publish_maps)
        self.get_logger().info(f"aufdeckung mission node ready, home {self.home}")

    # ------------------------------------------------------------------ callbacks

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self.pos = px4_ned_to_cage_enu(p.x, p.y, p.z, self.home)

    def on_attitude(self, msg: QuaternionStamped) -> None:
        q = msg.quaternion
        self.attitude = (q.w, q.x, q.y, q.z)
        self.attitude_time = self._now()

    def on_heading(self, msg: Float32) -> None:
        self.yaw = heading_to_enu_yaw(msg.data)

    def on_health(self, msg: HEALTH) -> None:
        self.health = msg
        self.health_ok = bool(msg.gyro and msg.acc and msg.mag and msg.ned and msg.globalpos
                              and msg.homepos and msg.armable)

    def on_armed(self, msg: Bool) -> None:
        if msg.data != self.armed:
            self.get_logger().info(f"flight controller {'armed' if msg.data else 'disarmed'}")
        self.armed = msg.data

    def on_flight_mode(self, msg: String) -> None:
        if msg.data != self.flight_mode:
            self.get_logger().info(f"flight mode: {msg.data}")
        self.flight_mode = msg.data

    def _waiting_for(self) -> str:
        """Human-readable reason why the mission has not started yet."""
        if self.pos is None:
            return "no position yet (/drone/out/pos/ned): is the bridge (ardupilot_to_ros2) connected?"
        if self.health is None:
            return "no health report yet (/drone/out/health)"
        missing = [name for name in ("gyro", "acc", "mag", "ned", "globalpos", "homepos", "armable")
                   if not getattr(self.health, name)]
        if missing:
            return "flight controller health checks not passed yet: " + ", ".join(missing)
        if not bool(self.get_parameter("auto_start").value):
            return "auto_start is false"
        return ""

    def on_land_state(self, msg: String) -> None:
        self.land_state = msg.data

    def on_lidar(self, msg: PointCloud2) -> None:
        if self.pos is None:
            return
        try:
            raw = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
            pts = cloud_xyz(raw)
        except Exception as exc:  # a bad scan must not take the whole mission down
            self.get_logger().error(f"lidar message skipped: {exc}", throttle_duration_sec=5.0)
            return
        now = self._now()
        if not bool(self.get_parameter("use_lidar").value):
            return
        attitude = self.attitude if now - self.attitude_time < 0.5 else None
        if attitude is None and not self._warned_no_attitude:
            self._warned_no_attitude = True
            self.get_logger().warning("no attitude on /drone/out/attitude: lidar is corrected for yaw only, "
                                      "tilt will put ground hits too high (rebuild px4_to_ros2?)")
        max_tilt = self.cfg.planner.lidar_max_tilt_deg
        if now - self._last_gate_log >= 10.0 and self._scans_used + self._scans_skipped:
            self._last_gate_log = now
            self.get_logger().info(f"lidar: {self._scans_used} scans mapped, {self._scans_skipped} skipped "
                                   f"(tilt > {max_tilt:.0f} deg)")
        if attitude is not None and tilt_deg(attitude) > max_tilt:
            self._scans_skipped += 1
            return
        self._scans_used += 1
        # max_range only drops no-return beams; the controller decides which hits are near enough to map.
        self.scan = lidar_to_world(pts, self.pos, self.yaw, self.cfg.lidar.v_max_deg, self.beam_step,
                                   min_range=float(self.get_parameter("lidar_self_filter").value),
                                   attitude_ned=attitude, max_range=self.cfg.lidar.max_range)

    def on_rain(self, msg: Float32MultiArray) -> None:
        vals = list(msg.data)
        self.rain = tuple(RainZone(vals[i], vals[i + 1], vals[i + 2]) for i in range(0, len(vals) - 2, 3))

    # ------------------------------------------------------------------ main loop

    def tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.finished:
            return
        if not self.started and (reason := self._waiting_for()):
            if now - self._last_wait_log >= 5.0:
                self._last_wait_log = now
                self.get_logger().info(f"waiting: {reason}")
            return
        if not self.started:
            self.get_logger().info("health ok: switching to offboard/GUIDED and arming")
            self.publish_setpoint(self.home[0], self.home[1], max(self.pos[2], 0.0), 0.0)
            # Mode first: ArduCopter arms in the mode it is in, and in its boot mode (STABILIZE)
            # arming depends on the RC throttle stick.
            self.offboard_pub.publish(Bool(data=True))
            self.arm_pub.publish(Bool(data=True))
            self.started = True
            self.t0 = now
            self._last_retry = now
        elif (self.ctrl.phase == Phase.TAKEOFF
              and not (self.armed and self.flight_mode in EXTERNAL_CONTROL_MODES)
              and now - self._last_retry >= 3.0):
            # Arming/offboard is rejected now and then (e.g. right after boot): ask again.
            self._last_retry = now
            self.get_logger().warn(f"not airborne yet (armed={self.armed}, mode={self.flight_mode or '?'}): "
                                   "requesting offboard/GUIDED + arm again")
            self.offboard_pub.publish(Bool(data=True))
            self.arm_pub.publish(Bool(data=True))
        t = now - (self.t0 or now)
        scan, self.scan = self.scan, None
        sp = self.ctrl.update(t, np.array(self.pos), scan, self.rain, yaw=self.yaw)
        for ev in self.ctrl.events[self._events_logged:]:
            self._log_event(ev.t, ev.kind, ev.detail)
        self._events_logged = len(self.ctrl.events)
        self.phase_pub.publish(String(data=sp.phase.value))
        if sp.phase == Phase.DONE:
            self.get_logger().info("mission done: landing")
            self.land_pub.publish(Bool(data=True))
            self.finished = True
            return
        self.publish_setpoint(sp.x, sp.y, sp.z, sp.yaw)

    def _log_event(self, t: float, kind: str, detail: str) -> None:
        # rclpy pins one severity to each logging call site ("Logger severity cannot be changed
        # between calls"), so warnings and infos need separate calls, not one shared one.
        text = f"[{t:6.1f}s] {kind}: {detail}"
        if kind in ("planning_error", "return_failed"):
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def publish_setpoint(self, x: float, y: float, z: float, yaw_enu: float) -> None:
        """Position and heading for the bridge. A nadir camera's mission holds yaw 0 (heading 90,
        east: the image's long side along cage x, as the planner assumes); a tilted camera's
        turns into the direction of flight."""
        n, e, alt, yaw = cage_enu_to_setpoint(x, y, z, self.home, enu_yaw_to_heading(yaw_enu))
        self.sp_pub.publish(Vector4(x=n, y=e, z=alt, w=yaw))

    def publish_maps(self) -> None:
        spec = self.ctrl.spec
        stamp = self.get_clock().now().to_msg()
        for pub, values in (
            (self.height_pub, np.clip(self.ctrl.hm.height / self.cfg.arena.height * 100, 0, 100)),
            (self.cov_pub, np.where(self.ctrl.coverage.covered, 100, 0)),
        ):
            grid = OccupancyGrid()
            grid.header.frame_id = "map"
            grid.header.stamp = stamp
            grid.info.resolution = float(spec.res)
            grid.info.width = spec.nx
            grid.info.height = spec.ny
            grid.info.origin.position.x = spec.xmin
            grid.info.origin.position.y = spec.ymin
            grid.data = [int(v) for v in values.astype(np.int8).ravel()]
            pub.publish(grid)
        path = PathMsg()
        path.header.frame_id = "map"
        path.header.stamp = stamp
        for w in self.ctrl.route:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = w.x, w.y, w.z
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.route_pub.publish(path)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AufdeckungNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

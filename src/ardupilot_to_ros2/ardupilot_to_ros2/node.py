"""ROS 2 node: ArduCopter over MAVLink (pymavlink), on the same /drone/in|out topics as px4_to_ros2.

Published (as px4_to_ros2 did; only what the mission node and the scripts use):
  /drone/out/pos/ned     geometry_msgs/PoseStamped        north, east, down (m) from home (take-off spot)
  /drone/out/attitude    geometry_msgs/QuaternionStamped  body FRD -> NED (w, x, y, z)
  /drone/out/heading     std_msgs/Float32                 deg, 0 = north, clockwise
  /drone/out/health      ros_msg/HEALTH
  /drone/out/armed       std_msgs/Bool
  /drone/out/flightmode  std_msgs/String                  ArduCopter's mode names: GUIDED, LAND, ...
  /drone/out/state/land  std_msgs/String                  ON_GROUND / TAKING_OFF / IN_AIR / LANDING
Subscribed:
  /drone/in/arm              std_msgs/Bool     arm (true) / disarm (false, refused in the air)
  /drone/in/offboard/status  std_msgs/Bool     GUIDED (true) / LOITER (false)
  /drone/in/offboard/pos/ned ros_msg/Vector4   x = north, y = east, z = height UP, w = yaw (deg), from home
  /drone/in/land             std_msgs/Bool     LAND mode
  /drone/in/kill             std_msgs/Bool     disarm at once, also in the air (the copter falls)

Parameters: ``connection`` (pymavlink URL: tcp:127.0.0.1:5760 for SITL; on the drone the companion's
serial device wired to the flight controller) and ``baud`` (serial only; 460800 = SERIAL6 in the
camera drone's parameter file, the likely companion port: which device on the Radxa Zero 3W it is
wired to is not known yet).
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped, QuaternionStamped
from rclpy.node import Node
from ros_msg.msg import HEALTH, Vector4
from std_msgs.msg import Bool, Float32, String

from ardupilot_to_ros2.link import ApLink, heading_deg

QUEUE = 10


class ArduPilotNode(Node):
    def __init__(self) -> None:
        super().__init__("ardupilot_to_ros2")
        self.declare_parameter("connection", "tcp:127.0.0.1:5760")
        self.declare_parameter("baud", 460800)
        pub = self.create_publisher
        self.pos_pub = pub(PoseStamped, "/drone/out/pos/ned", QUEUE)
        self.att_pub = pub(QuaternionStamped, "/drone/out/attitude", QUEUE)
        self.heading_pub = pub(Float32, "/drone/out/heading", QUEUE)
        self.health_pub = pub(HEALTH, "/drone/out/health", QUEUE)
        self.armed_pub = pub(Bool, "/drone/out/armed", QUEUE)
        self.mode_pub = pub(String, "/drone/out/flightmode", QUEUE)
        self.land_state_pub = pub(String, "/drone/out/state/land", QUEUE)

        self.link = ApLink(str(self.get_parameter("connection").value),
                           baud=int(self.get_parameter("baud").value),
                           log=_RosLog(self), on_update=self.publish)
        self.link.connect()

        sub = self.create_subscription
        sub(Bool, "/drone/in/arm", lambda m: self.link.arm(m.data), QUEUE)
        sub(Bool, "/drone/in/offboard/status", lambda m: self.link.set_guided(m.data), QUEUE)
        sub(Vector4, "/drone/in/offboard/pos/ned", self.on_setpoint, QUEUE)
        sub(Bool, "/drone/in/land", self.on_land, QUEUE)
        sub(Bool, "/drone/in/kill", self.on_kill, QUEUE)

    def on_land(self, m: Bool) -> None:
        if m.data:
            self.link.land()

    def on_kill(self, m: Bool) -> None:
        if m.data:
            self.get_logger().error("kill: disarming in flight")
            self.link.kill()

    def on_setpoint(self, m: Vector4) -> None:
        self.link.send_setpoint(m.x, m.y, m.z, m.w)

    def publish(self, kind: str) -> None:
        """Called from the link's receive thread for each message that changed its state."""
        st = self.link.state
        if kind == "LOCAL_POSITION_NED" and (pos := self.link.position()) is not None:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "ned"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pos
            msg.pose.orientation.w = 1.0
            self.pos_pub.publish(msg)
        elif kind == "ATTITUDE_QUATERNION" and st.attitude is not None:
            q = QuaternionStamped()
            q.header.stamp = self.get_clock().now().to_msg()
            q.header.frame_id = "ned"
            q.quaternion.w, q.quaternion.x, q.quaternion.y, q.quaternion.z = (float(v) for v in st.attitude)
            self.att_pub.publish(q)
            self.heading_pub.publish(Float32(data=heading_deg(st.attitude)))
        elif kind == "HEARTBEAT":
            self.armed_pub.publish(Bool(data=st.armed))
            self.mode_pub.publish(String(data=st.mode))
        elif kind == "EXTENDED_SYS_STATE":
            self.land_state_pub.publish(String(data=st.landed))
        elif kind in ("SYS_STATUS", "EKF_STATUS_REPORT", "HOME_POSITION"):
            h = st.health
            self.health_pub.publish(HEALTH(gyro=h.gyro, acc=h.acc, mag=h.mag, ned=h.ned,
                                           globalpos=h.globalpos, homepos=h.homepos, armable=h.armable))


class _RosLog:
    def __init__(self, node: Node) -> None:
        self.node = node

    def info(self, text: str) -> None:
        self.node.get_logger().info(text)

    def error(self, text: str) -> None:
        self.node.get_logger().error(text)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ArduPilotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.link.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

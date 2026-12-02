"""ROS 2 node: makes Gazebo's simulated L2 look like the real Unitree L2 driver.

Inputs (bridged from Gazebo, see simulation/gz-bridge.yaml)
  /l2/points   sensor_msgs/PointCloud2  gpu_lidar on l2_link (sensor frame, x forward, z away from the mount)
  /l2/imu      sensor_msgs/Imu          imu sensor on l2_link, at the real IMU's offset

Each cloud uses another random L2_RAYS_PER_SCAN of Gazebo's denser fixed grid, as the real L2 scans
non-repetitively (aufdeckung_ros.l2_format, pick_rays).

Outputs (exactly what unitree_lidar_ros2 publishes on the drone)
  /unilidar/cloud  x, y, z, intensity, ring, time fields (aufdeckung_ros.l2_format), frame unilidar_lidar
  /unilidar/imu    frame unilidar_imu

So Point-LIO and everything above it run unchanged in simulation and on the Pi 5.
Run with use_sim_time:=true: stamps are Gazebo time, which PX4 SITL runs in lockstep with.
"""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2

from aufdeckung_ros.l2_format import L2_FIELDS, pick_rays, to_l2_cloud, xyz_intensity


class L2Emulator(Node):
    def __init__(self) -> None:
        super().__init__("l2_emulator")
        self.declare_parameter("in_cloud", "/l2/points")
        self.declare_parameter("in_imu", "/l2/imu")
        self.declare_parameter("out_cloud", "/unilidar/cloud")
        self.declare_parameter("out_imu", "/unilidar/imu")
        self.declare_parameter("cloud_frame", "unilidar_lidar")
        self.declare_parameter("imu_frame", "unilidar_imu")
        self.declare_parameter("seed", 0)  # of the ray choice: the same flight gives the same clouds
        self.cloud_frame = str(self.get_parameter("cloud_frame").value)
        self.imu_frame = str(self.get_parameter("imu_frame").value)
        self.fields = [PointField(name=n, offset=o, datatype=d, count=c) for n, o, d, c in L2_FIELDS]
        self.cloud_pub = self.create_publisher(PointCloud2, str(self.get_parameter("out_cloud").value), 10)
        self.imu_pub = self.create_publisher(Imu, str(self.get_parameter("out_imu").value), 200)
        self.create_subscription(PointCloud2, str(self.get_parameter("in_cloud").value), self.on_cloud, 10)
        self.create_subscription(Imu, str(self.get_parameter("in_imu").value), self.on_imu, 200)
        self.clouds = 0
        self.rng = np.random.default_rng(int(self.get_parameter("seed").value))
        self.get_logger().info("L2 emulator ready: Gazebo /l2/* -> /unilidar/*")

    def on_cloud(self, msg: PointCloud2) -> None:
        names = [f.name for f in msg.fields]
        want = ("x", "y", "z", "intensity") if "intensity" in names else ("x", "y", "z")
        try:
            xyz, inten = xyz_intensity(point_cloud2.read_points(msg, field_names=want, skip_nans=False))
        except Exception as exc:  # a bad message must not stop the stream
            self.get_logger().error(f"cloud skipped: {exc}", throttle_duration_sec=5.0)
            return
        rays = pick_rays(len(xyz), self.rng)
        cloud = to_l2_cloud(xyz[rays], None if inten is None else inten[rays])
        out = PointCloud2()
        out.header.stamp = msg.header.stamp  # the instant Gazebo took the scan; point times start here
        out.header.frame_id = self.cloud_frame
        out.height = 1
        out.width = len(cloud)
        out.fields = self.fields
        out.is_bigendian = False
        out.point_step = cloud.dtype.itemsize
        out.row_step = out.point_step * out.width
        out.is_dense = True
        out.data = cloud.tobytes()
        self.cloud_pub.publish(out)
        self.clouds += 1
        if self.clouds == 1:
            self.get_logger().info(f"first cloud: {len(cloud)} points from {len(rays)} of {len(xyz)} rays")

    def on_imu(self, msg: Imu) -> None:
        msg.header.frame_id = self.imu_frame
        self.imu_pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = L2Emulator()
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

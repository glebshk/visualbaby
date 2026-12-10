"""ROS 2 node: a YOLO detector on the camera drone's images.

  /camera/front/rgb (sensor_msgs/Image, rgb8 or bgr8)  ->  /camera/front/detections
  (vision_msgs/Detection2DArray: box centre and size in pixels, class name and confidence)

The same message as Gazebo's perfect boxes on /camera/front/boxes, so scripts/count_dolls.py
counts either (--boxes yolo or gazebo). Each result keeps the image's time stamp: the doll is
georeferenced with the pose at the moment the picture was taken, not when inference finished.

Weights: a YOLO .pt file (ultralytics), e.g. the doll detector by Nikolai Dzhugas
(baby_detector_v3.pt, YOLOv8n); not in the repository. Needs ``pip install ultralytics``.
Images arriving while one is still being processed are dropped (queue of one), so on a slow CPU it
sees fewer frames instead of falling behind.

    ros2 run aufdeckung_ros doll_detector --ros-args -p weights:=/path/to/model.pt -p conf:=0.5
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class DollDetector(Node):
    def __init__(self) -> None:
        super().__init__("doll_detector")
        weights = str(self.declare_parameter("weights", "").value)
        self.conf = float(self.declare_parameter("conf", 0.5).value)
        self.imgsz = int(self.declare_parameter("imgsz", 640).value)
        self.device = str(self.declare_parameter("device", "").value)  # "" = GPU if there is one
        if not weights:
            raise SystemExit("doll_detector: set the weights parameter (-p weights:=/path/to/model.pt)")
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise SystemExit("doll_detector needs ultralytics: pip install ultralytics") from e
        self.model = YOLO(weights)
        self.names = self.model.names
        self.pub = self.create_publisher(Detection2DArray, "/camera/front/detections", 10)
        self.create_subscription(Image, "/camera/front/rgb", self.on_image, qos_profile_sensor_data)
        self.frames = self.boxes = 0
        self.busy = 0.0
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"{weights}: classes {self.names}, conf >= {self.conf}, imgsz {self.imgsz}")

    def on_image(self, msg: Image) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().error(f"image encoding {msg.encoding}: expected rgb8 or bgr8", once=True)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            img = img[:, :, ::-1]  # ultralytics takes numpy images as BGR, like OpenCV
        t0 = time.monotonic()
        result = self.model.predict(np.ascontiguousarray(img), conf=self.conf, imgsz=self.imgsz,
                                    device=self.device or None, verbose=False)[0]
        self.busy += time.monotonic() - t0
        out = Detection2DArray(header=msg.header)
        for (cx, cy, w, h), conf, cls in zip(result.boxes.xywh.tolist(), result.boxes.conf.tolist(),
                                             result.boxes.cls.tolist(), strict=True):
            det = Detection2D(header=msg.header)
            det.bbox.center.position.x, det.bbox.center.position.y = float(cx), float(cy)
            det.bbox.size_x, det.bbox.size_y = float(w), float(h)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(self.names[int(cls)])
            hyp.hypothesis.score = float(conf)
            det.results.append(hyp)
            out.detections.append(det)
        self.pub.publish(out)
        self.frames += 1
        self.boxes += len(out.detections)

    def report(self) -> None:
        if self.frames:
            self.get_logger().info(f"{self.frames} images, {self.boxes} boxes, "
                                   f"{1000 * self.busy / self.frames:.0f} ms per image")
        self.frames = self.boxes = 0
        self.busy = 0.0


def main() -> None:
    rclpy.init()
    node = DollDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

"""ROS 2 adapter that publishes one SpatialFrame as metre image, CameraInfo and cloud.

This node uses the Spatial API. It does not open a live camera unless the
caller passes --kind LIVE. P1 geometry is not published.
"""

from __future__ import annotations

import argparse

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import String

import ainstec_spatial as spatial


def _image(plane: dict, encoding: str, stamp, frame_id: str) -> Image:
    array = np.asarray(plane["data"])
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(array.shape[0])
    msg.width = int(array.shape[1])
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = int(array.strides[0])
    msg.data = array.tobytes()
    return msg


def _cloud(plane: dict, stamp, frame_id: str) -> PointCloud2:
    points = np.asarray(plane["data"], dtype=np.float32)
    mask = plane["valid_mask"]
    if mask is not None:
        points = points[np.asarray(mask).astype(bool)]
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(points.shape[0])
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    msg.data = np.ascontiguousarray(points).tobytes()
    return msg


class SpatialNode(Node):
    def __init__(self, kind: str, locator: str, profile_id: str):
        super().__init__("ainstec_spatial")
        self.rgb_pub = self.create_publisher(Image, "spatial/rgb", 2)
        self.depth_pub = self.create_publisher(Image, "spatial/depth", 2)
        self.info_pub = self.create_publisher(CameraInfo, "spatial/camera_info", 2)
        self.cloud_pub = self.create_publisher(PointCloud2, "spatial/points", 2)
        self.meta_pub = self.create_publisher(String, "spatial/frame", 2)
        ref = spatial.SourceRef()
        ref.kind = {
            "MOCK": spatial.SourceKind.MOCK,
            "PLAYBACK": spatial.SourceKind.PLAYBACK,
            "LIVE": spatial.SourceKind.LIVE,
        }[kind]
        ref.locator = locator
        self.session = spatial.open_session(ref)
        config = spatial.StreamConfig()
        config.profile_id = profile_id
        config.mode = spatial.Mode.MANUAL
        self.session.start(config)
        self.timer = self.create_timer(0.2, self.publish_once)

    def publish_once(self) -> None:
        frame = self.session.capture(1000)
        stamp = self.get_clock().now().to_msg()
        depth = frame.get_depth()
        self.depth_pub.publish(_image(depth, "32FC1", stamp, depth["frame_id"]))
        try:
            rgb = frame.get_rgb()
            self.rgb_pub.publish(_image(rgb, "rgb8", stamp, rgb["frame_id"]))
        except spatial.SpatialError:
            pass
        try:
            cloud = frame.get_pointcloud()
            self.cloud_pub.publish(_cloud(cloud, stamp, cloud["frame_id"]))
        except spatial.SpatialError:
            pass
        calibration = frame.get_calibration()
        model = calibration.intrinsics[0]
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = depth["frame_id"]
        info.width = model.width
        info.height = model.height
        info.k = [model.fx, 0.0, model.cx, 0.0, model.fy, model.cy, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)
        meta = String()
        meta.data = (
            f'{{"snapshot_id":"{frame.snapshot_id}","unit":"m",'
            f'"depth_valid":"{frame.quality.depth_valid}"}}'
        )
        self.meta_pub.publish(meta)

    def destroy_node(self) -> bool:
        self.session.close()
        return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--kind", default="MOCK", choices=["MOCK", "PLAYBACK", "LIVE"])
    parser.add_argument("--locator", default="rgbd")
    parser.add_argument("--profile", default="visual")
    args = parser.parse_args()
    rclpy.init()
    node = SpatialNode(args.kind, args.locator, args.profile)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

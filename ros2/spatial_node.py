"""ROS 2 adapter: publish SpatialFrame and expose read-only spatial queries.

Uses the Spatial API. Does not open a live camera unless --kind LIVE.
Query services return the same bounded JSON semantics as the MCP tools for
the latest captured snapshot (scene geometry, free space, local map).
"""

from __future__ import annotations

import argparse
import json
from typing import Any

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger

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
    msg.data = points.reshape(-1).astype(np.float32).tobytes()
    return msg


def _cells(values) -> list[int]:
    return [int(v) for v in list(values)]


class SpatialNode(Node):
    def __init__(self, kind: str, locator: str, profile: str) -> None:
        super().__init__("ainstec_spatial")
        self.declare_parameter("query_frame_id", "a/depth")
        self.declare_parameter("grid_origin_m", [-0.125, -0.125, 0.0])
        self.declare_parameter("grid_size_xyz", [1, 1, 6])
        self.declare_parameter("grid_resolution_m", 0.25)
        self.declare_parameter("map_window_frames", 1)

        self.depth_pub = self.create_publisher(Image, "spatial/depth", 10)
        self.rgb_pub = self.create_publisher(Image, "spatial/rgb", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "spatial/points", 10)
        self.info_pub = self.create_publisher(CameraInfo, "spatial/camera_info", 10)
        self.meta_pub = self.create_publisher(String, "spatial/meta", 10)
        self.geometry_pub = self.create_publisher(String, "spatial/scene_geometry", 10)
        self.free_pub = self.create_publisher(String, "spatial/free_space", 10)
        self.map_pub = self.create_publisher(String, "spatial/local_map", 10)

        self.create_service(Trigger, "spatial/query_scene_geometry", self.on_scene_geometry)
        self.create_service(Trigger, "spatial/query_free_space", self.on_free_space)
        self.create_service(Trigger, "spatial/create_local_map", self.on_create_local_map)
        self.create_service(Trigger, "spatial/integrate_local_map", self.on_integrate_local_map)
        self.create_service(Trigger, "spatial/get_local_map", self.on_get_local_map)

        ref = spatial.SourceRef()
        ref.kind = {
            "MOCK": spatial.SourceKind.MOCK,
            "PLAYBACK": spatial.SourceKind.PLAYBACK,
            "LIVE": spatial.SourceKind.LIVE,
        }[kind]
        ref.locator = locator
        self.session = spatial.open_session(ref)
        config = spatial.StreamConfig()
        config.profile_id = profile
        config.mode = spatial.Mode.MANUAL
        self.session.start(config)
        self.last_frame = None
        self.local_map = None
        self.timer = self.create_timer(0.2, self.publish_once)

    def _ensure_frame(self):
        if self.last_frame is None:
            self.last_frame = self.session.get_latest_frame()
        return self.last_frame

    def _grid(self) -> spatial.GridSpec:
        grid = spatial.GridSpec()
        grid.frame_id = str(self.get_parameter("query_frame_id").value)
        grid.origin_m = [float(v) for v in self.get_parameter("grid_origin_m").value]
        grid.size_xyz = [int(v) for v in self.get_parameter("grid_size_xyz").value]
        grid.resolution_m = float(self.get_parameter("grid_resolution_m").value)
        return grid

    def _geometry_payload(self, frame) -> dict[str, Any]:
        query = spatial.GeometryQuery()
        depth_or_points = None
        try:
            depth_or_points = frame.get_depth()
            query.input = spatial.GeometryInput.DEPTH
            query.frame_id = depth_or_points["frame_id"]
        except spatial.SpatialError:
            points = frame.get_pointcloud()
            query.input = spatial.GeometryInput.POINTS
            query.frame_id = points["frame_id"]
        scene = spatial.get_scene_geometry(frame, query)
        return {
            "snapshot_id": scene.meta.snapshot_id,
            "method_id": scene.meta.method_id,
            "frame_id": scene.meta.frame_id,
            "plane_count": len(scene.planes),
            "obstacle_count": len(scene.obstacles),
            "planes": [
                {
                    "normal": list(plane.normal),
                    "offset_m": plane.offset_m,
                    "residual_rms_m": plane.residual_rms_m,
                }
                for plane in scene.planes
            ],
            "obstacles": [
                {"min_m": list(item.bounds.min_m), "max_m": list(item.bounds.max_m)}
                for item in scene.obstacles
            ],
        }

    def _free_payload(self, frame) -> dict[str, Any]:
        grid = self._grid()
        try:
            frame.get_depth()
            input_kind = spatial.GeometryInput.DEPTH
        except spatial.SpatialError:
            input_kind = spatial.GeometryInput.POINTS
        free = spatial.get_free_space(frame, grid, input_kind)
        return {
            "snapshot_id": free.meta.snapshot_id,
            "method_id": free.meta.method_id,
            "cells": _cells(free.cells),
            "flags": list(free.meta.flags),
        }

    def _map_payload(self, snap) -> dict[str, Any]:
        return {
            "map_id": snap.map_id,
            "version": str(snap.version),
            "cells": _cells(snap.cells),
            "snapshot_ids": list(snap.snapshot_ids),
            "method_id": snap.method_id,
        }

    def on_scene_geometry(self, request, response):  # noqa: ARG002
        try:
            frame = self._ensure_frame()
            payload = self._geometry_payload(frame)
            self.geometry_pub.publish(String(data=json.dumps(payload)))
            response.success = True
            response.message = json.dumps(payload)
        except spatial.SpatialError as exc:
            response.success = False
            response.message = json.dumps({"code": exc.status, "message": str(exc)})
        return response

    def on_free_space(self, request, response):  # noqa: ARG002
        try:
            frame = self._ensure_frame()
            payload = self._free_payload(frame)
            self.free_pub.publish(String(data=json.dumps(payload)))
            response.success = True
            response.message = json.dumps(payload)
        except spatial.SpatialError as exc:
            response.success = False
            response.message = json.dumps({"code": exc.status, "message": str(exc)})
        return response

    def on_create_local_map(self, request, response):  # noqa: ARG002
        try:
            config = spatial.MapConfig()
            config.grid = self._grid()
            try:
                self._ensure_frame().get_depth()
                config.input = spatial.GeometryInput.DEPTH
            except spatial.SpatialError:
                config.input = spatial.GeometryInput.POINTS
            config.window_frames = int(self.get_parameter("map_window_frames").value)
            config.reference = spatial.MapReference.FIXED_CAMERA
            self.local_map = spatial.create_local_map(config)
            payload = {
                "created": True,
                "window_frames": config.window_frames,
                "reference": config.reference.name,
            }
            response.success = True
            response.message = json.dumps(payload)
        except spatial.SpatialError as exc:
            response.success = False
            response.message = json.dumps({"code": exc.status, "message": str(exc)})
        return response

    def on_integrate_local_map(self, request, response):  # noqa: ARG002
        try:
            if self.local_map is None:
                raise spatial.SpatialError("no local map is open")
            frame = self._ensure_frame()
            snap = self.local_map.integrate(frame)
            payload = self._map_payload(snap)
            self.map_pub.publish(String(data=json.dumps(payload)))
            response.success = True
            response.message = json.dumps(payload)
        except spatial.SpatialError as exc:
            response.success = False
            response.message = json.dumps({"code": getattr(exc, "status", "ERROR"), "message": str(exc)})
        return response

    def on_get_local_map(self, request, response):  # noqa: ARG002
        try:
            if self.local_map is None:
                raise spatial.SpatialError("no local map is open")
            snap = self.local_map.get_spatial_map()
            payload = self._map_payload(snap)
            self.map_pub.publish(String(data=json.dumps(payload)))
            response.success = True
            response.message = json.dumps(payload)
        except spatial.SpatialError as exc:
            response.success = False
            response.message = json.dumps({"code": getattr(exc, "status", "ERROR"), "message": str(exc)})
        return response

    def publish_once(self) -> None:
        frame = self.session.capture(1000)
        self.last_frame = frame
        stamp = self.get_clock().now().to_msg()
        try:
            depth = frame.get_depth()
            self.depth_pub.publish(_image(depth, "32FC1", stamp, depth["frame_id"]))
            depth_frame = depth["frame_id"]
        except spatial.SpatialError:
            depth = None
            depth_frame = None
        try:
            rgb = frame.get_rgb()
            self.rgb_pub.publish(_image(rgb, "rgb8", stamp, rgb["frame_id"]))
        except spatial.SpatialError:
            pass
        try:
            cloud = frame.get_pointcloud()
            self.cloud_pub.publish(_cloud(cloud, stamp, cloud["frame_id"]))
            if depth_frame is None:
                depth_frame = cloud["frame_id"]
        except spatial.SpatialError:
            pass
        try:
            calibration = frame.get_calibration()
            model = calibration.intrinsics[0]
            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = depth_frame or model.frame_id
            info.width = model.width
            info.height = model.height
            info.k = [model.fx, 0.0, model.cx, 0.0, model.fy, model.cy, 0.0, 0.0, 1.0]
            self.info_pub.publish(info)
        except spatial.SpatialError:
            pass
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

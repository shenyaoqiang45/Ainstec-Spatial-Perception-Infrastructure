"""Offline ROS 2 smoke: publish metres and answer read-only spatial query services."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("spatial_ros_probe")
        self.got: dict[str, object] = {}
        self.create_subscription(Image, "spatial/depth", self.on_depth, 10)
        self.create_subscription(PointCloud2, "spatial/points", self.on_cloud, 10)
        self.create_subscription(String, "spatial/meta", self.on_meta, 10)
        self.cli_geometry = self.create_client(Trigger, "spatial/query_scene_geometry")
        self.cli_free = self.create_client(Trigger, "spatial/query_free_space")
        self.cli_create = self.create_client(Trigger, "spatial/create_local_map")
        self.cli_integrate = self.create_client(Trigger, "spatial/integrate_local_map")
        self.cli_get = self.create_client(Trigger, "spatial/get_local_map")

    def on_depth(self, msg: Image) -> None:
        self.got["depth"] = msg

    def on_cloud(self, msg: PointCloud2) -> None:
        self.got["cloud"] = msg

    def on_meta(self, msg: String) -> None:
        self.got["meta"] = msg


def _call(node: Probe, client, timeout_sec: float = 5.0) -> dict:
    if not client.wait_for_service(timeout_sec=timeout_sec):
        raise SystemExit(f"service not ready: {client.srv_name}")
    future = client.call_async(Trigger.Request())
    start = time.time()
    while not future.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - start > timeout_sec:
            raise SystemExit(f"service timeout: {client.srv_name}")
    result = future.result()
    if result is None:
        raise SystemExit(f"service failed: {client.srv_name}")
    payload = json.loads(result.message)
    if not result.success:
        raise SystemExit(f"service error {client.srv_name}: {payload}")
    return payload


def main() -> None:
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(
        [os.path.join(root, "build", "python"), env.get("PYTHONPATH", "")]
    )
    node_cmd = [
        sys.executable,
        os.path.join(root, "ros2", "spatial_node.py"),
        "--kind",
        "MOCK",
        "--locator",
        "fixture-a",
        "--profile",
        "depth-only",
    ]
    proc = subprocess.Popen(node_cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    probe = Probe()
    try:
        deadline = time.time() + 8.0
        while time.time() < deadline and not {"depth", "meta"} <= set(probe.got):
            rclpy.spin_once(probe, timeout_sec=0.1)
        if "depth" not in probe.got:
            out = proc.stdout.read().decode("utf-8", errors="replace") if proc.stdout else ""
            raise SystemExit(f"missing ROS depth publish\n{out}")
        depth = probe.got["depth"]
        if depth.encoding != "32FC1":
            raise SystemExit(depth.encoding)
        values = np.frombuffer(depth.data, dtype=np.float32)
        if abs(float(values[0]) - 1.0) > 1e-5:
            raise SystemExit(f"unexpected metre depth {values[:2]}")

        # Align node parameters: fixture-a uses a/depth and §7.3 grid defaults already match.
        geometry = _call(probe, probe.cli_geometry)
        if geometry.get("snapshot_id") is None:
            raise SystemExit(f"geometry missing snapshot: {geometry}")
        free = _call(probe, probe.cli_free)
        if free.get("cells") != [0, 1, 1, 1, 2, 0]:
            raise SystemExit(f"free-space cells mismatch: {free}")
        if free.get("snapshot_id") != geometry.get("snapshot_id"):
            raise SystemExit("geometry/free_space snapshot mismatch")
        created = _call(probe, probe.cli_create)
        if not created.get("created"):
            raise SystemExit(created)
        integrated = _call(probe, probe.cli_integrate)
        if integrated.get("cells") != [0, 1, 1, 1, 2, 0]:
            raise SystemExit(f"map cells mismatch: {integrated}")
        fetched = _call(probe, probe.cli_get)
        if fetched.get("version") != integrated.get("version"):
            raise SystemExit("map version mismatch")
        if fetched.get("snapshot_ids") != integrated.get("snapshot_ids"):
            raise SystemExit("map snapshot_ids mismatch")
        print(
            "ros ok",
            depth.encoding,
            float(values[0]),
            geometry["snapshot_id"],
            free["cells"],
            fetched["version"],
        )
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()


if __name__ == "__main__":
    main()

import subprocess
import sys
import time

import numpy as np
import rclpy
from sensor_msgs.msg import Image, PointCloud2


def main() -> None:
    proc = subprocess.Popen(
        [sys.executable, "ros2/spatial_node.py", "--kind", "MOCK", "--locator", "rgbd", "--profile", "visual"]
    )
    rclpy.init()
    node = rclpy.create_node("spatial_check")
    got = {}
    node.create_subscription(Image, "spatial/depth", lambda msg: got.setdefault("depth", msg), 2)
    node.create_subscription(PointCloud2, "spatial/points", lambda msg: got.setdefault("cloud", msg), 2)
    deadline = time.time() + 8
    while time.time() < deadline and ("depth" not in got or "cloud" not in got):
        rclpy.spin_once(node, timeout_sec=0.2)
    proc.terminate()
    try:
        proc.wait(timeout=3)
    except Exception:
        proc.kill()
    node.destroy_node()
    rclpy.shutdown()
    if "depth" not in got or "cloud" not in got:
        raise SystemExit(f"missing ROS messages: {sorted(got)}")
    if got["depth"].encoding != "32FC1":
        raise SystemExit(got["depth"].encoding)
    depth = np.frombuffer(got["depth"].data, dtype=np.float32)
    cloud = np.frombuffer(got["cloud"].data, dtype=np.float32)
    if abs(float(depth[1]) - 1.0) > 1e-5 or cloud.size < 3 or abs(float(cloud[2]) - 1.0) > 1e-4:
        raise SystemExit(f"unexpected metre values {depth[1]} {cloud[:3]}")
    print("ros ok", got["depth"].encoding, float(depth[1]), float(cloud[2]), got["cloud"].header.frame_id)


if __name__ == "__main__":
    main()

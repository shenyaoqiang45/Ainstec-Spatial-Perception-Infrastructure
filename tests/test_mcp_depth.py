"""MCP stdio tests for spatial_get_depth (mock only, no live camera)."""

from __future__ import annotations

import base64
import io
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SERVER = ROOT / "python" / "mcp_server.py"
PYTHONPATH = os.environ.get("AINSTEC_SPATIAL_PYTHON") or str(ROOT / "build" / "python")


class McpClient:
    def __init__(self) -> None:
        env = os.environ.copy()
        env["PYTHONPATH"] = PYTHONPATH + os.pathsep + env.get("PYTHONPATH", "")
        self.proc = subprocess.Popen(
            [sys.executable, str(SERVER)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=env,
        )
        self._next_id = 1

    def close(self) -> None:
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()

    def request(self, method: str, params: dict | None = None) -> dict:
        assert self.proc.stdin is not None and self.proc.stdout is not None
        msg_id = self._next_id
        self._next_id += 1
        payload: dict = {"jsonrpc": "2.0", "id": msg_id, "method": method}
        if params is not None:
            payload["params"] = params
        body = json.dumps(payload).encode("utf-8")
        header = ("Content-Length: %d" % len(body)) + chr(13) + chr(10) + chr(13) + chr(10)
        self.proc.stdin.write(header.encode("ascii"))
        self.proc.stdin.write(body)
        self.proc.stdin.flush()
        return self._read()

    def _read(self) -> dict:
        assert self.proc.stdout is not None
        headers: dict[str, str] = {}
        while True:
            line = self.proc.stdout.readline()
            if not line:
                stderr = (
                    self.proc.stderr.read().decode("utf-8", errors="replace") if self.proc.stderr else ""
                )
                raise RuntimeError("MCP server closed early" + chr(10) + stderr)
            if line in (bytes([13, 10]), bytes([10])):
                break
            key, _, value = line.decode("ascii").partition(":")
            headers[key.strip().lower()] = value.strip()
        length = int(headers["content-length"])
        raw = self.proc.stdout.read(length)
        return json.loads(raw)


def _boot(client: McpClient, locator: str, profile: str) -> dict:
    client.request(
        "initialize",
        {
            "protocolVersion": "2024-11-05",
            "capabilities": {},
            "clientInfo": {"name": "test", "version": "0"},
        },
    )
    listed = client.request("tools/list")
    names = {tool["name"] for tool in listed["result"]["tools"]}
    assert "spatial_get_depth" in names
    opened = client.request(
        "tools/call", {"name": "spatial_open", "arguments": {"kind": "MOCK", "locator": locator}}
    )
    open_payload = json.loads(opened["result"]["content"][0]["text"])
    client.request(
        "tools/call",
        {"name": "spatial_start", "arguments": {"profile_id": profile, "mode": "MANUAL"}},
    )
    return open_payload


def _decode_png(part: dict) -> Image.Image:
    assert part["type"] == "image"
    assert part["mimeType"] == "image/png"
    return Image.open(io.BytesIO(base64.b64decode(part["data"])))


def test_rgbd_aligned_to_rgb():
    """Ainstec camera with RGB already TO_RGB: return RGBD without reprojection."""
    client = McpClient()
    try:
        opened = _boot(client, "rgbd", "visual")
        assert opened["camera_has_rgb"] is True
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture", "timeout_ms": 1000}},
        )
        assert "error" not in result, result
        content = result["result"]["content"]
        assert result["result"]["isError"] is False
        meta = json.loads(content[0]["text"])
        assert meta["product"] == "rgbd"
        assert meta["alignment"]["mode"] == "rgbd_to_rgb"
        assert meta["alignment"]["aligned_to_rgb"] is True
        assert meta["alignment"]["basis"] == "sdk_alignment_enum"
        assert meta["alignment"]["reprojected"] is False
        assert meta["alignment"]["depth_alignment"] == "TO_RGB"
        assert meta["alignment"]["depth_frame_id"] == meta["alignment"]["rgb_frame_id"]
        assert meta["width"] == 32 and meta["height"] == 24
        assert len(content) == 4
        assert [img["role"] for img in meta["images"]] == ["rgb", "depth_viz", "depth_metric"]
    finally:
        client.close()


def test_depth_aligned_to_mono_without_rgb_camera():
    """Camera without RGB: return depth aligned to mono depth camera."""
    client = McpClient()
    try:
        opened = _boot(client, "fixture-a", "depth-only")
        assert opened["camera_has_rgb"] is False
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture", "timeout_ms": 1000}},
        )
        assert result["result"]["isError"] is False, result
        content = result["result"]["content"]
        meta = json.loads(content[0]["text"])
        assert meta["product"] == "depth_mono"
        assert meta["alignment"]["mode"] == "depth_to_mono"
        assert meta["alignment"]["aligned_to_rgb"] is False
        assert meta["width"] == 2 and meta["height"] == 1
        assert len(content) == 3
        arr = np.array(_decode_png(content[2]))
        assert int(arr[0, 0]) == 1000
        assert int(arr[0, 1]) == 0
    finally:
        client.close()


def test_rgb_camera_depth_only_profile_still_returns_rgbd():
    """Camera has RGB even if started on depth-only: still return RGBD aligned to RGB."""
    client = McpClient()
    try:
        opened = _boot(client, "rgbd", "depth-only")
        assert opened["camera_has_rgb"] is True
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        assert result["result"]["isError"] is False, result
        meta = json.loads(result["result"]["content"][0]["text"])
        assert meta["product"] == "rgbd"
        assert meta["alignment"]["mode"] == "rgbd_to_rgb"
        assert meta["alignment"]["aligned_to_rgb"] is True
        assert meta["profile_id"] == "visual"
        assert len(result["result"]["content"]) == 4
    finally:
        client.close()


def test_rgb_camera_ir_aligned_depth_is_reprojected_to_rgb():
    """Camera has RGB but depth is IR-aligned: reproject onto RGB grid and return RGBD."""
    client = McpClient()
    try:
        opened = _boot(client, "rgbd-ir-align", "visual")
        assert opened["camera_has_rgb"] is True
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        assert result["result"]["isError"] is False, result
        content = result["result"]["content"]
        meta = json.loads(content[0]["text"])
        assert meta["product"] == "rgbd"
        assert meta["camera_has_rgb"] is True
        assert meta["alignment"]["mode"] == "rgbd_to_rgb"
        assert meta["alignment"]["aligned_to_rgb"] is True
        assert meta["alignment"]["reprojected"] is True
        assert meta["alignment"]["basis"] == "reproject_to_rgb"
        assert meta["alignment"]["source_depth_alignment"] == "TO_IR"
        assert meta["alignment"]["source_depth_frame_id"].endswith("/depth")
        assert meta["alignment"]["depth_frame_id"] == meta["alignment"]["rgb_frame_id"]
        assert meta["alignment"]["depth_frame_id"].endswith("/rgb")
        assert meta["alignment"]["reference"]["kind"] == "rgb"
        assert meta["width"] == meta["alignment"]["reference"]["width"] == 32
        assert meta["height"] == meta["alignment"]["reference"]["height"] == 24
        assert meta["valid_count"] > 0
        assert len(content) == 4
        assert [img["role"] for img in meta["images"]] == ["rgb", "depth_viz", "depth_metric"]
        rgb = _decode_png(content[1])
        assert rgb.size == (32, 24)
        assert rgb.mode == "RGB"
        metric = np.array(_decode_png(content[3]))
        assert metric.shape == (24, 32)
        nonzero = metric[metric > 0]
        assert nonzero.min() >= 900
        assert nonzero.max() <= 1300
        assert int(np.count_nonzero(metric)) >= 100
    finally:
        client.close()


def test_summary_tools_remain_summary_only():
    client = McpClient()
    try:
        _boot(client, "rgbd", "visual")
        client.request("tools/call", {"name": "spatial_capture", "arguments": {"timeout_ms": 1000}})
        latest = client.request("tools/call", {"name": "spatial_latest", "arguments": {}})
        summary = json.loads(latest["result"]["content"][0]["text"])
        assert "depth" in summary and "shape" in summary["depth"]
        assert "data" not in summary["depth"]
    finally:
        client.close()



def test_rgbd_sdk_aligned_depth_is_passthrough_with_rgb_intrinsics():
    """depthType=1 on an RGB camera: depthmap is returned unchanged (Z already in RGB frame)."""
    # Reference: the mock depth plane exactly as the SDK-aligned path delivers it.
    sys.path.insert(0, PYTHONPATH)
    import ainstec_spatial as spatial

    ref = spatial.SourceRef()
    ref.kind = spatial.SourceKind.MOCK
    ref.locator = "rgbd"
    session = spatial.open_session(ref)
    config = spatial.StreamConfig()
    config.profile_id = "visual"
    config.mode = spatial.Mode.MANUAL
    session.start(config)
    frame = session.capture(1000)
    depth = frame.get_depth()
    assert depth["alignment"].name == "TO_RGB"
    expected = np.asarray(depth["data"], dtype=np.float32).copy()
    mask = np.asarray(depth["valid_mask"]).astype(bool)
    expected_mm = np.zeros(expected.shape, dtype=np.uint16)
    expected_mm[mask] = np.rint(expected[mask] * 1000.0).astype(np.uint16)
    session.close()

    client = McpClient()
    try:
        _boot(client, "rgbd", "visual")
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        assert result["result"]["isError"] is False, result
        content = result["result"]["content"]
        meta = json.loads(content[0]["text"])
        align = meta["alignment"]
        assert align["reprojected"] is False
        assert align["depth_source"] == "sdk_depthmap"
        assert align["depth_values"] == "sdk_depthmap_passthrough"
        assert align["z_frame"] == "rgb"
        assert align["z_transformed"] is False
        metric = np.array(_decode_png(content[3]))
        assert metric.shape == expected_mm.shape
        np.testing.assert_array_equal(metric, expected_mm)
        k = align["rgb_intrinsics"]
        assert k is not None and k["id"] == "k-rgb"
        assert k["fx"] == 32 and k["fy"] == 32 and k["cx"] == 16 and k["cy"] == 12
        # X, Y in the RGB frame follow from these intrinsics and the returned Z.
        z = float(metric[12, 16]) / 1000.0
        assert abs((16 - k["cx"]) * z / k["fx"]) < 1e-9
    finally:
        client.close()


def test_rgbd_reprojection_reports_rgb_z_and_intrinsics():
    client = McpClient()
    try:
        _boot(client, "rgbd-ir-align", "visual")
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        assert result["result"]["isError"] is False, result
        meta = json.loads(result["result"]["content"][0]["text"])
        align = meta["alignment"]
        assert align["reprojected"] is True
        assert align["depth_source"] == "reprojected_from_ir_grid"
        assert align["z_frame"] == "rgb"
        assert align["rgb_intrinsics"]["id"] == "k-rgb"
    finally:
        client.close()


def test_no_rgb_depth_type_2_returns_remap_ir_plus_z():
    """No RGB + depthType=2: remapped IR (remapTexture) + Z, same IR grid, pixel-aligned."""
    client = McpClient()
    try:
        opened = _boot(client, "mono-ir", "visual")
        assert opened["camera_has_rgb"] is False
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture", "timeout_ms": 1000}},
        )
        assert result["result"]["isError"] is False, result
        content = result["result"]["content"]
        meta = json.loads(content[0]["text"])
        assert meta["product"] == "depth_ir"
        assert meta["camera_has_rgb"] is False
        align = meta["alignment"]
        assert align["mode"] == "depth_to_remap_ir"
        assert align["depth_alignment"] == "TO_IR"
        assert align["reprojected"] is False
        assert align["aligned_to_rgb"] is False
        assert align["same_resolution_as_ir"] is True
        assert align["ir_source"] == "sdk_remapTexture_left0"
        assert align["z_frame"] == "ir"
        assert align["depth_values"] == "sdk_depthmap_passthrough"
        assert meta["width"] == 32 and meta["height"] == 24
        assert [img["role"] for img in meta["images"]] == ["ir_remap", "depth_viz", "depth_metric"]
        assert len(content) == 4
        ir_img = _decode_png(content[1])
        assert ir_img.mode == "L"
        assert ir_img.size == (32, 24)
        ir_arr = np.array(ir_img)
        # Distinctive remapped-IR pattern from mock, not a flat fill and not depth viz.
        assert ir_arr[0, 0] == 20
        assert ir_arr[0, 1] == 21
        assert ir_arr[1, 0] == 23
        assert len(np.unique(ir_arr)) > 8
        metric = np.array(_decode_png(content[3]))
        assert metric.shape == (24, 32)
        # Z passthrough: mock depth is 1.0 m except invalid pixel 0.
        assert int(metric[0, 1]) == 1000
        assert int(metric[0, 0]) == 0
    finally:
        client.close()


def test_no_rgb_depth_type_2_switches_from_depth_only_profile():
    """No RGB: spatial_get_depth switches to a depth+IR profile when available."""
    client = McpClient()
    try:
        opened = _boot(client, "mono-ir", "depth-only")
        assert opened["camera_has_rgb"] is False
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        assert result["result"]["isError"] is False, result
        meta = json.loads(result["result"]["content"][0]["text"])
        assert meta["product"] == "depth_ir"
        assert meta["profile_id"] == "visual"
        assert meta["alignment"]["mode"] == "depth_to_remap_ir"
        assert [img["role"] for img in meta["images"]] == ["ir_remap", "depth_viz", "depth_metric"]
    finally:
        client.close()


def test_fixture_without_ir_still_returns_depth_mono():
    """Depth-only fixture without IR stream keeps the depth_mono fallback."""
    client = McpClient()
    try:
        opened = _boot(client, "fixture-a", "depth-only")
        assert opened["camera_has_rgb"] is False
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture", "timeout_ms": 1000}},
        )
        assert result["result"]["isError"] is False, result
        meta = json.loads(result["result"]["content"][0]["text"])
        assert meta["product"] == "depth_mono"
        assert meta["alignment"]["mode"] == "depth_to_mono"
        assert [img["role"] for img in meta["images"]] == ["depth_viz", "depth_metric"]
    finally:
        client.close()

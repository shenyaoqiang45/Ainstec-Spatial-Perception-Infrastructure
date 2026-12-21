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


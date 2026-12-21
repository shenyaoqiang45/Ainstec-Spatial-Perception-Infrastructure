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
        self.proc.stdin.write(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii"))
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
                raise RuntimeError(f"MCP server closed early\n{stderr}")
            if line in (b"\r\n", b"\n"):
                break
            key, _, value = line.decode("ascii").partition(":")
            headers[key.strip().lower()] = value.strip()
        length = int(headers["content-length"])
        raw = self.proc.stdout.read(length)
        return json.loads(raw)


def _boot(client: McpClient, locator: str, profile: str) -> None:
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
    assert "spatial_capture" in names
    client.request("tools/call", {"name": "spatial_open", "arguments": {"kind": "MOCK", "locator": locator}})
    client.request(
        "tools/call",
        {"name": "spatial_start", "arguments": {"profile_id": profile, "mode": "MANUAL"}},
    )


def _decode_png(part: dict) -> Image.Image:
    assert part["type"] == "image"
    assert part["mimeType"] == "image/png"
    return Image.open(io.BytesIO(base64.b64decode(part["data"])))


def test_rgbd_aligned_to_rgb():
    """Ainstec camera with RGB: MCP returns RGBD, depth aligned to RGB."""
    client = McpClient()
    try:
        _boot(client, "rgbd", "visual")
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
        assert meta["alignment"]["reference"]["kind"] == "rgb"
        assert meta["alignment"]["reference"]["width"] == 32
        assert meta["alignment"]["reference"]["height"] == 24
        assert meta["alignment"]["depth_alignment"] == "TO_RGB"
        assert meta["alignment"]["depth_frame_id"] == meta["alignment"]["rgb_frame_id"]
        assert meta["width"] == 32 and meta["height"] == 24
        assert meta["unit"] == "m"
        assert meta["dtype"] == "float32"
        assert meta["metric_png"]["scale_m_per_count"] == pytest.approx(0.001)
        assert meta["invalid"]["metric_png_value"] == 0
        assert len(content) == 4  # text + rgb + viz + metric
        roles = [img["role"] for img in meta["images"]]
        assert roles == ["rgb", "depth_viz", "depth_metric"]

        rgb = _decode_png(content[1])
        assert rgb.size == (32, 24)
        assert rgb.mode == "RGB"

        viz = _decode_png(content[2])
        assert viz.size == (32, 24)
        assert viz.mode == "L"

        metric = _decode_png(content[3])
        assert metric.size == (32, 24)
        arr = np.array(metric)
        assert arr.shape == (24, 32)
        nonzero = arr[arr > 0]
        assert nonzero.min() >= 900
        assert nonzero.max() <= 1300
    finally:
        client.close()


def test_depth_aligned_to_mono():
    """No RGB: MCP returns depth aligned to mono depth camera."""
    client = McpClient()
    try:
        _boot(client, "fixture-a", "depth-only")
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture", "timeout_ms": 1000}},
        )
        assert "error" not in result, result
        content = result["result"]["content"]
        meta = json.loads(content[0]["text"])
        assert meta["product"] == "depth_mono"
        assert meta["alignment"]["mode"] == "depth_to_mono"
        assert meta["alignment"]["reference"]["kind"] == "mono_depth"
        assert meta["alignment"]["rgb_frame_id"] is None
        assert meta["alignment"]["aligned_to_rgb"] is False
        assert meta["alignment"]["depth_alignment"] == "NATIVE"
        assert meta["width"] == 2 and meta["height"] == 1
        assert meta["alignment"]["reference"]["width"] == 2
        assert meta["alignment"]["reference"]["height"] == 1
        assert len(content) == 3  # text + viz + metric
        roles = [img["role"] for img in meta["images"]]
        assert roles == ["depth_viz", "depth_metric"]

        viz = _decode_png(content[1])
        assert viz.size == (2, 1)
        metric = _decode_png(content[2])
        assert metric.size == (2, 1)
        arr = np.array(metric)
        # fixture-a: 1.0 m valid, 1.25 m invalid -> only 1000 mm present
        assert int(arr[0, 0]) == 1000
        assert int(arr[0, 1]) == 0
    finally:
        client.close()


def test_rgbd_source_depth_only_profile_is_mono():
    """RGB-capable camera started without RGB stream => mono-aligned depth."""
    client = McpClient()
    try:
        _boot(client, "rgbd", "depth-only")
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        meta = json.loads(result["result"]["content"][0]["text"])
        assert meta["product"] == "depth_mono"
        assert meta["alignment"]["mode"] == "depth_to_mono"
        assert meta["alignment"]["depth_alignment"] == "NATIVE"
        assert meta["width"] == 32 and meta["height"] == 24
        assert len(result["result"]["content"]) == 3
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
        assert "rgb" in summary and "shape" in summary["rgb"]
    finally:
        client.close()

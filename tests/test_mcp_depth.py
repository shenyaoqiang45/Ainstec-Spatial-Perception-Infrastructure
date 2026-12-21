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
    """Ainstec camera with RGB: MCP returns RGBD, depth aligned to RGB."""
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
        assert meta["camera_has_rgb"] is True
        assert meta["alignment"]["mode"] == "rgbd_to_rgb"
        assert meta["alignment"]["aligned_to_rgb"] is True
        assert meta["alignment"]["basis"] == "sdk_alignment_enum"
        assert meta["alignment"]["reference"]["kind"] == "rgb"
        assert meta["alignment"]["depth_alignment"] == "TO_RGB"
        assert meta["alignment"]["depth_frame_id"] == meta["alignment"]["rgb_frame_id"]
        assert meta["width"] == 32 and meta["height"] == 24
        assert len(content) == 4
        roles = [img["role"] for img in meta["images"]]
        assert roles == ["rgb", "depth_viz", "depth_metric"]
        assert _decode_png(content[1]).mode == "RGB"
        assert _decode_png(content[2]).mode == "L"
        metric = np.array(_decode_png(content[3]))
        nonzero = metric[metric > 0]
        assert nonzero.min() >= 900 and nonzero.max() <= 1300
    finally:
        client.close()


def test_depth_aligned_to_mono_without_rgb_camera():
    """Camera without RGB: MCP returns depth aligned to mono depth camera."""
    client = McpClient()
    try:
        opened = _boot(client, "fixture-a", "depth-only")
        assert opened["camera_has_rgb"] is False
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture", "timeout_ms": 1000}},
        )
        assert "error" not in result, result
        content = result["result"]["content"]
        meta = json.loads(content[0]["text"])
        assert meta["product"] == "depth_mono"
        assert meta["camera_has_rgb"] is False
        assert meta["alignment"]["mode"] == "depth_to_mono"
        assert meta["alignment"]["reference"]["kind"] in ("mono_depth", "mono_ir")
        assert meta["alignment"]["rgb_frame_id"] is None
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
        assert meta["camera_has_rgb"] is True
        assert meta["alignment"]["mode"] == "rgbd_to_rgb"
        assert meta["alignment"]["aligned_to_rgb"] is True
        assert meta["alignment"]["depth_alignment"] == "TO_RGB"
        assert meta["profile_id"] == "visual"  # switched to RGBD profile
        assert len(result["result"]["content"]) == 4
        roles = [img["role"] for img in meta["images"]]
        assert roles == ["rgb", "depth_viz", "depth_metric"]
    finally:
        client.close()


def test_rgb_camera_ir_aligned_depth_fails_clearly():
    """Camera has RGB but depth is IR-aligned: do not claim rgbd_to_rgb."""
    client = McpClient()
    try:
        opened = _boot(client, "rgbd-ir-align", "visual")
        assert opened["camera_has_rgb"] is True
        result = client.request(
            "tools/call",
            {"name": "spatial_get_depth", "arguments": {"source": "capture"}},
        )
        assert result["result"]["isError"] is True
        payload = json.loads(result["result"]["content"][0]["text"])
        assert payload["code"] == "DEPTH_NOT_ALIGNED_TO_RGB"
        assert payload["aligned_to_rgb"] is False
        assert payload["camera_has_rgb"] is True
        assert payload["depth_alignment"] == "TO_IR"
        assert "mode" not in payload or payload.get("mode") != "rgbd_to_rgb"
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

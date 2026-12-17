"""Read-only MCP stdio adapter over the Spatial API.

The server never opens a live camera unless the caller explicitly passes a
LIVE locator. Geometry and map tools query the same core Spatial API.
"""

from __future__ import annotations

import json
import sys
from typing import Any

import ainstec_spatial as spatial


SESSION = None
LAST_FRAME = None
LOCAL_MAP = None


def _status(exc: spatial.SpatialError) -> dict[str, Any]:
    return {
        "code": exc.status,
        "message": str(exc),
        "source_id": exc.source_id or None,
        "stream_epoch": exc.stream_epoch or None,
        "snapshot_id": exc.snapshot_id or None,
    }


def _frame_summary(frame: spatial.SpatialFrame) -> dict[str, Any]:
    depth = None
    try:
        plane = frame.get_depth()
        depth = {
            "frame_id": plane["frame_id"],
            "shape": list(plane["shape"]),
            "unit": "m",
            "ray_model": plane["ray_model"].name,
        }
    except spatial.SpatialError as exc:
        depth = {"state": exc.status}
    return {
        "snapshot_id": frame.snapshot_id,
        "source_id": frame.source_id,
        "stream_epoch": frame.stream_epoch,
        "sequence": str(frame.sequence),
        "profile_id": frame.profile_id,
        "time": {
            "clock_id": frame.time.capture.clock_id,
            "value_ns": str(frame.time.capture.value_ns),
            "basis": frame.time.basis.name,
        },
        "depth": depth,
        "depth_valid": None if frame.quality.depth_valid is None else str(frame.quality.depth_valid),
        "imu": frame.imu.state.name,
    }


def _cells(values) -> list[int]:
    return [int(v) for v in list(values)]


TOOLS = [
    {
        "name": "spatial_discover",
        "description": "List MOCK sources. LIVE discovery is opt-in and not used by default.",
        "inputSchema": {
            "type": "object",
            "properties": {"kind": {"type": "string", "enum": ["MOCK", "LIVE"]}},
        },
    },
    {
        "name": "spatial_open",
        "description": "Open one session. Does not start capture.",
        "inputSchema": {
            "type": "object",
            "required": ["kind", "locator"],
            "properties": {
                "kind": {"type": "string", "enum": ["MOCK", "PLAYBACK", "LIVE"]},
                "locator": {"type": "string"},
            },
        },
    },
    {
        "name": "spatial_capabilities",
        "description": "Return the open session capabilities, including P1 feature support.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "spatial_start",
        "description": "Start a negotiated profile.",
        "inputSchema": {
            "type": "object",
            "required": ["profile_id"],
            "properties": {
                "profile_id": {"type": "string"},
                "mode": {"type": "string", "enum": ["MANUAL", "CONTINUOUS"]},
            },
        },
    },
    {
        "name": "spatial_capture",
        "description": "Capture one manual snapshot and return bounded metadata.",
        "inputSchema": {
            "type": "object",
            "properties": {"timeout_ms": {"type": "integer"}},
        },
    },
    {
        "name": "spatial_latest",
        "description": "Read the latest published snapshot without triggering capture.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "spatial_health",
        "description": "Read session health counters.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "spatial_close",
        "description": "Close the current session.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "spatial_scene_geometry",
        "description": "Read-only scene geometry for the latest snapshot.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "frame_id": {"type": "string"},
                "input": {"type": "string", "enum": ["DEPTH", "POINTS"]},
            },
        },
    },
    {
        "name": "spatial_free_space",
        "description": "Read-only three-state free-space grid for the latest snapshot.",
        "inputSchema": {
            "type": "object",
            "required": ["frame_id", "origin_m", "size_xyz", "resolution_m"],
            "properties": {
                "frame_id": {"type": "string"},
                "origin_m": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "size_xyz": {"type": "array", "items": {"type": "integer"}, "minItems": 3, "maxItems": 3},
                "resolution_m": {"type": "number"},
                "input": {"type": "string", "enum": ["DEPTH", "POINTS"]},
            },
        },
    },
    {
        "name": "spatial_create_local_map",
        "description": "Create a bounded three-state local map. Read-only agent tool; integrate is explicit.",
        "inputSchema": {
            "type": "object",
            "required": ["frame_id", "origin_m", "size_xyz", "resolution_m"],
            "properties": {
                "frame_id": {"type": "string"},
                "origin_m": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "size_xyz": {"type": "array", "items": {"type": "integer"}, "minItems": 3, "maxItems": 3},
                "resolution_m": {"type": "number"},
                "window_frames": {"type": "integer"},
                "input": {"type": "string", "enum": ["DEPTH", "POINTS"]},
                "reference": {"type": "string", "enum": ["FIXED_CAMERA", "EXTERNAL"]},
            },
        },
    },
    {
        "name": "spatial_integrate_local_map",
        "description": "Integrate the latest snapshot into the local map and return the committed version.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "spatial_get_local_map",
        "description": "Read the last committed local-map snapshot without capturing.",
        "inputSchema": {"type": "object", "properties": {}},
    },
]


def _kind(name: str) -> spatial.SourceKind:
    return {
        "MOCK": spatial.SourceKind.MOCK,
        "LIVE": spatial.SourceKind.LIVE,
        "PLAYBACK": spatial.SourceKind.PLAYBACK,
    }[name]


def _grid_from_args(args: dict[str, Any]) -> spatial.GridSpec:
    grid = spatial.GridSpec()
    grid.frame_id = args["frame_id"]
    grid.origin_m = [float(v) for v in args["origin_m"]]
    grid.size_xyz = [int(v) for v in args["size_xyz"]]
    grid.resolution_m = float(args["resolution_m"])
    return grid


def call_tool(name: str, args: dict[str, Any]) -> dict[str, Any]:
    global SESSION, LAST_FRAME, LOCAL_MAP
    if name == "spatial_discover":
        kind = _kind(args.get("kind", "MOCK"))
        sources = spatial.discover_sources(kind, 200)
        return {
            "sources": [
                {"kind": item.source.kind.name, "locator": item.source.locator, "source_id": item.source_id}
                for item in sources
            ]
        }
    if name == "spatial_open":
        if SESSION is not None:
            SESSION.close()
        ref = spatial.SourceRef()
        ref.kind = _kind(args["kind"])
        ref.locator = args["locator"]
        SESSION = spatial.open_session(ref)
        LAST_FRAME = None
        LOCAL_MAP = None
        caps = SESSION.get_capabilities()
        return {"source_id": caps.source_id, "build_id": caps.build_id}
    if SESSION is None and name != "spatial_close":
        raise spatial.SpatialError("no session is open")
    if name == "spatial_capabilities":
        caps = SESSION.get_capabilities()
        return {
            "source_id": caps.source_id,
            "build_id": caps.build_id,
            "streams": {key: value.name for key, value in caps.streams.items()},
            "features": {
                "scene_geometry": caps.scene_geometry.name,
                "free_space": caps.free_space.name,
                "local_map": caps.local_map.name,
            },
            "profiles": [profile.profile_id for profile in caps.profiles],
        }
    if name == "spatial_start":
        config = spatial.StreamConfig()
        config.profile_id = args["profile_id"]
        config.mode = spatial.Mode.CONTINUOUS if args.get("mode") == "CONTINUOUS" else spatial.Mode.MANUAL
        info = SESSION.start(config)
        return {"stream_epoch": info.stream_epoch, "profile_id": info.profile.profile_id}
    if name == "spatial_capture":
        LAST_FRAME = SESSION.capture(int(args.get("timeout_ms", 1000)))
        return _frame_summary(LAST_FRAME)
    if name == "spatial_latest":
        LAST_FRAME = SESSION.get_latest_frame()
        return _frame_summary(LAST_FRAME)
    if name == "spatial_health":
        health = SESSION.get_health()
        return {
            "state": health.state.name,
            "published_frames": str(health.published_frames),
            "capture_failures": str(health.capture_failures),
            "empty_frames": str(health.empty_frames),
        }
    if name == "spatial_close":
        if SESSION is not None:
            SESSION.close()
        SESSION = None
        LAST_FRAME = None
        LOCAL_MAP = None
        return {"closed": True}
    if name == "spatial_scene_geometry":
        if LAST_FRAME is None:
            LAST_FRAME = SESSION.get_latest_frame()
        query = spatial.GeometryQuery()
        query.frame_id = args.get("frame_id") or LAST_FRAME.get_depth()["frame_id"]
        query.input = (
            spatial.GeometryInput.POINTS if args.get("input") == "POINTS" else spatial.GeometryInput.DEPTH
        )
        scene = spatial.get_scene_geometry(LAST_FRAME, query)
        return {
            "snapshot_id": scene.meta.snapshot_id,
            "method_id": scene.meta.method_id,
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
    if name == "spatial_free_space":
        if LAST_FRAME is None:
            LAST_FRAME = SESSION.get_latest_frame()
        grid = _grid_from_args(args)
        input_kind = (
            spatial.GeometryInput.POINTS if args.get("input") == "POINTS" else spatial.GeometryInput.DEPTH
        )
        free = spatial.get_free_space(LAST_FRAME, grid, input_kind)
        return {
            "snapshot_id": free.meta.snapshot_id,
            "method_id": free.meta.method_id,
            "cells": _cells(free.cells),
            "flags": list(free.meta.flags),
        }
    if name == "spatial_create_local_map":
        config = spatial.MapConfig()
        config.grid = _grid_from_args(args)
        config.input = (
            spatial.GeometryInput.POINTS if args.get("input") == "POINTS" else spatial.GeometryInput.DEPTH
        )
        config.window_frames = int(args.get("window_frames", 1))
        config.reference = (
            spatial.MapReference.EXTERNAL
            if args.get("reference") == "EXTERNAL"
            else spatial.MapReference.FIXED_CAMERA
        )
        LOCAL_MAP = spatial.create_local_map(config)
        return {"created": True, "window_frames": config.window_frames, "reference": config.reference.name}
    if name == "spatial_integrate_local_map":
        if LOCAL_MAP is None:
            raise spatial.SpatialError("no local map is open")
        if LAST_FRAME is None:
            LAST_FRAME = SESSION.get_latest_frame()
        snap = LOCAL_MAP.integrate(LAST_FRAME)
        return {
            "map_id": snap.map_id,
            "version": str(snap.version),
            "cells": _cells(snap.cells),
            "snapshot_ids": list(snap.snapshot_ids),
            "method_id": snap.method_id,
        }
    if name == "spatial_get_local_map":
        if LOCAL_MAP is None:
            raise spatial.SpatialError("no local map is open")
        snap = LOCAL_MAP.get_spatial_map()
        return {
            "map_id": snap.map_id,
            "version": str(snap.version),
            "cells": _cells(snap.cells),
            "snapshot_ids": list(snap.snapshot_ids),
            "method_id": snap.method_id,
        }
    raise ValueError(f"unknown tool {name}")


def read_message() -> dict[str, Any] | None:
    headers = {}
    while True:
        line = sys.stdin.buffer.readline()
        if not line:
            return None
        if line in (b"\r\n", b"\n"):
            break
        key, _, value = line.decode("ascii").partition(":")
        headers[key.strip().lower()] = value.strip()
    length = int(headers.get("content-length", "0"))
    if length <= 0:
        return None
    return json.loads(sys.stdin.buffer.read(length))


def write_message(payload: dict[str, Any]) -> None:
    body = json.dumps(payload, ensure_ascii=True).encode("utf-8")
    sys.stdout.buffer.write(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii"))
    sys.stdout.buffer.write(body)
    sys.stdout.buffer.flush()


def main() -> None:
    while True:
        message = read_message()
        if message is None:
            return
        method = message.get("method")
        msg_id = message.get("id")
        if method == "notifications/initialized" or msg_id is None:
            continue
        try:
            if method == "initialize":
                result = {
                    "protocolVersion": "2024-11-05",
                    "capabilities": {"tools": {}},
                    "serverInfo": {"name": "ainstec-spatial", "version": spatial.sdk_build_id()},
                }
            elif method == "tools/list":
                result = {"tools": TOOLS}
            elif method == "tools/call":
                params = message.get("params") or {}
                payload = call_tool(params.get("name", ""), params.get("arguments") or {})
                result = {"content": [{"type": "text", "text": json.dumps(payload)}], "isError": False}
            elif method == "ping":
                result = {}
            else:
                write_message({"jsonrpc": "2.0", "id": msg_id, "error": {"code": -32601, "message": method}})
                continue
            write_message({"jsonrpc": "2.0", "id": msg_id, "result": result})
        except spatial.SpatialError as exc:
            if not hasattr(exc, "status"):
                write_message({"jsonrpc": "2.0", "id": msg_id, "error": {"code": -32000, "message": str(exc)}})
            else:
                result = {
                    "content": [{"type": "text", "text": json.dumps(_status(exc))}],
                    "isError": True,
                }
                write_message({"jsonrpc": "2.0", "id": msg_id, "result": result})
        except Exception as exc:  # noqa: BLE001
            write_message({"jsonrpc": "2.0", "id": msg_id, "error": {"code": -32000, "message": str(exc)}})


if __name__ == "__main__":
    main()

"""Read-only MCP stdio adapter over the Spatial API.

The server never opens a live camera unless the caller explicitly passes a
LIVE locator. Geometry and map tools query the same core Spatial API.

spatial_get_depth returns viewable depth (and RGB when available) as MCP
image content plus metadata for multimodal clients (GPT/Grok):

- Camera/frame with RGB: RGBD package; depth is aligned to the RGB image
  (Alignment.TO_RGB on the Ainstec LIVE path and on Mock visual profiles).
- No RGB: depth only, aligned to the mono depth camera (Alignment.NATIVE).

spatial_capture / spatial_latest still return bounded summaries only.
"""

from __future__ import annotations

import base64
import io
import json
import sys
from typing import Any

import numpy as np
from PIL import Image

import ainstec_spatial as spatial


SESSION = None
LAST_FRAME = None
LOCAL_MAP = None

# 16-bit metric PNG: pixel_count * METRIC_PNG_SCALE_M = depth meters; 0 = invalid.
METRIC_PNG_SCALE_M = 0.001
METRIC_PNG_MAX_MM = 65535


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
            "alignment": _enum_name(plane.get("alignment")),
        }
    except spatial.SpatialError as exc:
        depth = {"state": exc.status}
    rgb = None
    try:
        plane = frame.get_rgb()
        rgb = {"frame_id": plane["frame_id"], "shape": list(plane["shape"])}
    except spatial.SpatialError as exc:
        rgb = {"state": exc.status}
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
        "rgb": rgb,
        "depth_valid": None if frame.quality.depth_valid is None else str(frame.quality.depth_valid),
        "imu": frame.imu.state.name,
    }


def _cells(values) -> list[int]:
    return [int(v) for v in list(values)]


def _enum_name(value: Any) -> str | None:
    if value is None:
        return None
    return value.name if hasattr(value, "name") else str(value)


def _png_base64(image: Image.Image) -> str:
    buf = io.BytesIO()
    image.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _try_rgb(frame: spatial.SpatialFrame) -> dict[str, Any] | None:
    try:
        return frame.get_rgb()
    except spatial.SpatialError:
        return None


def _depth_arrays(plane: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    data = np.asarray(plane["data"], dtype=np.float32)
    if data.ndim != 2:
        raise ValueError("depth plane is not HxW")
    mask = plane.get("valid_mask")
    if mask is None:
        valid = np.isfinite(data) & (data > 0)
    else:
        valid = np.asarray(mask).astype(bool) & np.isfinite(data) & (data > 0)
    return data, valid


def _metric_png(data: np.ndarray, valid: np.ndarray) -> Image.Image:
    mm = np.zeros(data.shape, dtype=np.uint16)
    scaled = np.rint(data * 1000.0)
    scaled = np.clip(scaled, 0, METRIC_PNG_MAX_MM)
    mm[valid] = scaled[valid].astype(np.uint16)
    # Pillow rejects fromarray(..., mode="I;16"); plain fromarray keeps uint16 as I;16.
    return Image.fromarray(mm)


def _viz_png(data: np.ndarray, valid: np.ndarray) -> Image.Image:
    viz = np.zeros(data.shape, dtype=np.uint8)
    if np.any(valid):
        vals = data[valid]
        lo = float(vals.min())
        hi = float(vals.max())
        if hi <= lo:
            viz[valid] = 255
        else:
            norm = (data - lo) / (hi - lo)
            viz[valid] = np.clip(np.rint(norm[valid] * 255.0), 1, 255).astype(np.uint8)
    return Image.fromarray(viz, mode="L")


def _rgb_png(plane: dict[str, Any]) -> Image.Image:
    array = np.asarray(plane["data"], dtype=np.uint8)
    if array.ndim != 3 or array.shape[2] != 3:
        raise ValueError("rgb plane is not HxWx3")
    return Image.fromarray(array, mode="RGB")


def _alignment_block(
    *,
    has_rgb: bool,
    depth: dict[str, Any],
    rgb: dict[str, Any] | None,
    depth_h: int,
    depth_w: int,
) -> dict[str, Any]:
    depth_alignment = _enum_name(depth.get("alignment"))
    if has_rgb and rgb is not None:
        rgb_h, rgb_w = int(rgb["shape"][0]), int(rgb["shape"][1])
        aligned = depth_alignment == "TO_RGB" and depth["frame_id"] == rgb["frame_id"] and depth_h == rgb_h and depth_w == rgb_w
        return {
            "mode": "rgbd_to_rgb",
            "description": "RGBD: depth aligned to RGB image grid",
            "reference": {
                "kind": "rgb",
                "frame_id": rgb["frame_id"],
                "width": rgb_w,
                "height": rgb_h,
                "intrinsics_id": rgb.get("intrinsics_id"),
            },
            "depth_frame_id": depth["frame_id"],
            "depth_alignment": depth_alignment,
            "rgb_frame_id": rgb["frame_id"],
            "same_frame_as_rgb": depth["frame_id"] == rgb["frame_id"],
            "same_resolution_as_rgb": depth_h == rgb_h and depth_w == rgb_w,
            "aligned_to_rgb": aligned,
        }
    return {
        "mode": "depth_to_mono",
        "description": "Depth only: aligned to mono depth camera",
        "reference": {
            "kind": "mono_depth",
            "frame_id": depth["frame_id"],
            "width": depth_w,
            "height": depth_h,
            "intrinsics_id": depth.get("intrinsics_id"),
        },
        "depth_frame_id": depth["frame_id"],
        "depth_alignment": depth_alignment,
        "rgb_frame_id": None,
        "aligned_to_rgb": False,
    }


def _depth_payload(frame: spatial.SpatialFrame) -> list[dict[str, Any]]:
    depth = frame.get_depth()
    data, valid = _depth_arrays(depth)
    height, width = int(data.shape[0]), int(data.shape[1])
    rgb = _try_rgb(frame)
    has_rgb = rgb is not None
    metric = _metric_png(data, valid)
    viz = _viz_png(data, valid)
    alignment = _alignment_block(
        has_rgb=has_rgb, depth=depth, rgb=rgb, depth_h=height, depth_w=width
    )
    images: list[dict[str, Any]] = []
    content: list[dict[str, Any]] = []

    meta: dict[str, Any] = {
        "product": "rgbd" if has_rgb else "depth_mono",
        "snapshot_id": frame.snapshot_id,
        "source_id": frame.source_id,
        "stream_epoch": frame.stream_epoch,
        "sequence": str(frame.sequence),
        "profile_id": frame.profile_id,
        "width": width,
        "height": height,
        "shape": [height, width],
        "dtype": "float32",
        "format": _enum_name(depth.get("format")),
        "unit": "m",
        "axis": "+Z optical depth (not Euclidean range)",
        "invalid": {
            "valid_mask": "u8[H,W] with 0=invalid 1=valid when present",
            "metric_png_value": 0,
            "note": "Invalid or non-finite or non-positive depths are encoded as 0 in metric PNG and black in viz PNG.",
        },
        "metric_png": {
            "mime_type": "image/png",
            "mode": "I;16",
            "scale_m_per_count": METRIC_PNG_SCALE_M,
            "max_m": METRIC_PNG_MAX_MM * METRIC_PNG_SCALE_M,
            "formula": "depth_m = pixel_u16 * 0.001; 0 means invalid",
        },
        "viz_png": {
            "mime_type": "image/png",
            "mode": "L",
            "note": "8-bit normalized visualization of valid depths only; not metric.",
        },
        "valid_count": int(valid.sum()),
        "pixel_count": int(valid.size),
        "depth_min_m": None if not np.any(valid) else float(data[valid].min()),
        "depth_max_m": None if not np.any(valid) else float(data[valid].max()),
        "ray_model": _enum_name(depth.get("ray_model")),
        "free_from_m": None if depth.get("free_from_m") is None else float(depth["free_from_m"]),
        "intrinsics_id": depth.get("intrinsics_id"),
        "alignment": alignment,
    }

    # text first; image indices in meta.images are 1-based into content after text
    content.append({"type": "text", "text": json.dumps(meta, ensure_ascii=True)})

    if has_rgb and rgb is not None:
        rgb_img = _rgb_png(rgb)
        images.append(
            {
                "role": "rgb",
                "mime_type": "image/png",
                "index": len(content),
                "frame_id": rgb["frame_id"],
                "width": int(rgb["shape"][1]),
                "height": int(rgb["shape"][0]),
            }
        )
        content.append({"type": "image", "data": _png_base64(rgb_img), "mimeType": "image/png"})

    images.append(
        {
            "role": "depth_viz",
            "mime_type": "image/png",
            "index": len(content),
            "frame_id": depth["frame_id"],
            "width": width,
            "height": height,
        }
    )
    content.append({"type": "image", "data": _png_base64(viz), "mimeType": "image/png"})

    images.append(
        {
            "role": "depth_metric",
            "mime_type": "image/png",
            "index": len(content),
            "frame_id": depth["frame_id"],
            "width": width,
            "height": height,
        }
    )
    content.append({"type": "image", "data": _png_base64(metric), "mimeType": "image/png"})

    # Re-emit text with final image table
    meta["images"] = images
    content[0] = {"type": "text", "text": json.dumps(meta, ensure_ascii=True)}
    return content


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
        "description": "Capture one manual snapshot and return bounded metadata (no depth/RGB pixels).",
        "inputSchema": {
            "type": "object",
            "properties": {"timeout_ms": {"type": "integer"}},
        },
    },
    {
        "name": "spatial_latest",
        "description": "Read the latest published snapshot summary without triggering capture (no pixels).",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "spatial_get_depth",
        "description": (
            "Return depth for the latest snapshot (or capture one) as MCP images plus metadata. "
            "If the frame has RGB (Ainstec RGB-D camera), returns RGBD with depth aligned to RGB. "
            "If there is no RGB, returns depth aligned to the mono depth camera. "
            "Images: optional RGB PNG, 8-bit depth viz PNG, 16-bit metric PNG "
            "(pixel_u16 * 0.001 = depth meters; 0 = invalid)."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "source": {
                    "type": "string",
                    "enum": ["latest", "capture"],
                    "description": "latest uses the last published frame; capture takes a new snapshot first.",
                },
                "timeout_ms": {
                    "type": "integer",
                    "description": "Capture timeout when source=capture (default 1000).",
                },
            },
        },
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


def call_tool(name: str, args: dict[str, Any]) -> dict[str, Any] | list[dict[str, Any]]:
    """Return a JSON payload dict, or MCP content parts for depth/RGBD images."""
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
    if name == "spatial_get_depth":
        source = args.get("source", "latest")
        if source == "capture" or LAST_FRAME is None:
            LAST_FRAME = SESSION.capture(int(args.get("timeout_ms", 1000)))
        elif source == "latest":
            LAST_FRAME = SESSION.get_latest_frame()
        else:
            raise ValueError(f"unknown source {source}")
        return _depth_payload(LAST_FRAME)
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


def _tool_result_content(payload: dict[str, Any] | list[dict[str, Any]]) -> list[dict[str, Any]]:
    if isinstance(payload, list):
        return payload
    return [{"type": "text", "text": json.dumps(payload, ensure_ascii=True)}]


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
                result = {"content": _tool_result_content(payload), "isError": False}
            elif method == "ping":
                result = {}
            else:
                write_message({"jsonrpc": "2.0", "id": msg_id, "error": {"code": -32601, "message": method}})
                continue
            write_message({"jsonrpc": "2.0", "id": msg_id, "result": result})
        except spatial.SpatialError as exc:
            if not hasattr(exc, "status") or exc.status is None:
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

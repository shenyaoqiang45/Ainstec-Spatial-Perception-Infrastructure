"""Read-only MCP stdio adapter over the Spatial API.

The server never opens a live camera unless the caller explicitly passes a
LIVE locator. Geometry and map tools query the same core Spatial API.

spatial_get_depth returns viewable depth (and RGB when the *camera* has RGB)
as MCP image content plus metadata for multimodal clients (GPT/Grok):

- Ainstec camera with RGB capability: always returns RGBD with depth on the RGB
  grid (switches to an RGBD profile if needed). If the device depth is already
  TO_RGB (depthType=1), depthmap Z is already in the RGB frame and is returned
  unchanged. If depth is still IR-aligned (depthType=2), it is reprojected onto
  the RGB grid. Missing calibration inputs fail with an explicit error.
- Camera without RGB and depthType=2 (TO_IR): returns remapped IR (remapTexture,
  first left image) plus the depthmap Z on the same irWidth x irHeight grid.
  Both are pixel-aligned; the left remapped IR is not the raw mono original.
- Camera without RGB and no IR stream available: depth-only fallback.

Aligned-to-RGB claims require SDK TO_RGB or a completed reprojection — never
size matching alone, and never a mere relabel.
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
CURRENT_PROFILE_ID = None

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


def _try_ir(frame: spatial.SpatialFrame) -> dict[str, Any] | None:
    try:
        return frame.get_ir()
    except spatial.SpatialError:
        return None


class DepthDeliveryError(Exception):
    """Structured MCP tool failure for depth/RGBD delivery."""

    def __init__(self, payload: dict[str, Any]) -> None:
        self.payload = payload
        super().__init__(payload.get("message", "depth delivery failed"))


def _camera_has_rgb(caps: Any) -> bool:
    stream = caps.streams.get("rgb")
    return stream == spatial.Support.SUPPORTED


def _profile_stream_names(profile: Any) -> set[str]:
    streams = profile.streams
    # pybind may expose Profile.streams as a list of names or a name->spec map.
    if hasattr(streams, "keys"):
        return set(streams.keys())
    names: set[str] = set()
    for item in streams:
        if isinstance(item, str):
            names.add(item)
        elif hasattr(item, "name"):
            names.add(item.name)
        else:
            names.add(str(item))
    return names


def _pick_rgbd_profile(caps: Any) -> str | None:
    """Pick a profile with RGB+depth. Prefer TO_RGB; else prefer one that also has points."""
    to_rgb = None
    with_points = None
    any_rgbd = None
    for profile in caps.profiles:
        names = _profile_stream_names(profile)
        if "rgb" not in names or "depth" not in names:
            continue
        if any_rgbd is None:
            any_rgbd = profile.profile_id
        if "points" in names and with_points is None:
            with_points = profile.profile_id
        if _enum_name(getattr(profile, "depth_alignment", None)) == "TO_RGB" and to_rgb is None:
            to_rgb = profile.profile_id
    return to_rgb or with_points or any_rgbd


def _pick_mono_ir_profile(caps: Any) -> str | None:
    """Pick a no-RGB profile that exposes depth + remapped IR (for depthType=2)."""
    to_ir = None
    any_depth_ir = None
    for profile in caps.profiles:
        names = _profile_stream_names(profile)
        if "depth" not in names or "ir" not in names:
            continue
        if "rgb" in names:
            continue
        if any_depth_ir is None:
            any_depth_ir = profile.profile_id
        if _enum_name(getattr(profile, "depth_alignment", None)) == "TO_IR" and to_ir is None:
            to_ir = profile.profile_id
    return to_ir or any_depth_ir


def _ensure_frame_for_depth(args: dict[str, Any]) -> tuple[Any, bool]:
    """Capture a frame suitable for spatial_get_depth based on camera RGB capability."""
    global SESSION, LAST_FRAME, CURRENT_PROFILE_ID
    assert SESSION is not None
    caps = SESSION.get_capabilities()
    timeout_ms = int(args.get("timeout_ms", 1000))
    source = args.get("source", "latest")

    if _camera_has_rgb(caps):
        profile_id = _pick_rgbd_profile(caps)
        if profile_id is None:
            raise DepthDeliveryError(
                {
                    "code": "RGBD_PROFILE_UNAVAILABLE",
                    "message": "Camera reports RGB, but no profile exposes both rgb and depth.",
                    "camera_has_rgb": True,
                }
            )
        if CURRENT_PROFILE_ID != profile_id:
            SESSION.stop()
            config = spatial.StreamConfig()
            config.profile_id = profile_id
            config.mode = spatial.Mode.MANUAL
            info = SESSION.start(config)
            CURRENT_PROFILE_ID = info.profile.profile_id
        LAST_FRAME = SESSION.capture(timeout_ms)
        return LAST_FRAME, True

    # No RGB: prefer a profile that also streams remapped IR so depthType=2 can
    # return remapTexture + Z on the same IR grid. Fall back to the current
    # profile when the device exposes no IR stream (e.g. fixture depth-only).
    profile_id = _pick_mono_ir_profile(caps)
    switched_profile = False
    if profile_id is not None and CURRENT_PROFILE_ID != profile_id:
        SESSION.stop()
        config = spatial.StreamConfig()
        config.profile_id = profile_id
        config.mode = spatial.Mode.MANUAL
        info = SESSION.start(config)
        CURRENT_PROFILE_ID = info.profile.profile_id
        switched_profile = True
        LAST_FRAME = None

    if switched_profile or source == "capture" or LAST_FRAME is None:
        LAST_FRAME = SESSION.capture(timeout_ms)
    elif source == "latest":
        LAST_FRAME = SESSION.get_latest_frame()
    else:
        raise ValueError(f"unknown source {source}")
    return LAST_FRAME, False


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


def _find_camera_model(cal: Any, *, frame_id: str | None = None, intrinsics_id: str | None = None) -> Any | None:
    for model in cal.intrinsics:
        if intrinsics_id and model.id == intrinsics_id:
            return model
    for model in cal.intrinsics:
        if frame_id and model.frame_id == frame_id:
            return model
    return None


def _rigid_matrix(transform: Any) -> np.ndarray:
    """Row-major 4x4 [[R|t],[0 0 0 1]] from Spatial RigidTransform.matrix."""
    values = [float(v) for v in list(transform.matrix)]
    if len(values) != 16:
        raise ValueError("rigid transform must have 16 elements")
    return np.asarray(values, dtype=np.float64).reshape(4, 4)


def _apply_rigid(points: np.ndarray, matrix: np.ndarray) -> np.ndarray:
    rotation = matrix[:3, :3]
    translation = matrix[:3, 3]
    return (points @ rotation.T) + translation


def _unproject_depth(depth: dict[str, Any], model: Any) -> np.ndarray:
    data, valid = _depth_arrays(depth)
    vs, us = np.where(valid)
    z = data[valid].astype(np.float64)
    x = (us.astype(np.float64) - float(model.cx)) * z / float(model.fx)
    y = (vs.astype(np.float64) - float(model.cy)) * z / float(model.fy)
    return np.column_stack([x, y, z])


def _points_in_frame(frame: spatial.SpatialFrame, depth: dict[str, Any], cal: Any) -> tuple[np.ndarray, str, str]:
    """Return (Nx3 points metres, source_frame_id, method)."""
    try:
        plane = frame.get_pointcloud()
        points = np.asarray(plane["data"], dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("point cloud is not Nx3")
        mask = plane.get("valid_mask")
        if mask is not None:
            points = points[np.asarray(mask).astype(bool)]
        points = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
        if points.shape[0] == 0:
            raise DepthDeliveryError(
                {
                    "code": "NO_VALID_POINTS",
                    "message": "Point cloud has no valid points to reproject onto RGB.",
                    "camera_has_rgb": True,
                }
            )
        return points, str(plane["frame_id"]), "pointcloud"
    except spatial.SpatialError:
        pass

    depth_model = _find_camera_model(
        cal, frame_id=depth["frame_id"], intrinsics_id=depth.get("intrinsics_id")
    )
    if depth_model is None:
        raise DepthDeliveryError(
            {
                "code": "REPROJECT_INPUTS_MISSING",
                "message": (
                    "Camera has RGB but depth is not RGB-aligned. Need a point cloud or "
                    "depth intrinsics to unproject, plus depth->RGB extrinsics and RGB intrinsics."
                ),
                "camera_has_rgb": True,
                "missing": ["pointcloud", "depth_intrinsics"],
                "depth_frame_id": depth["frame_id"],
                "depth_alignment": _enum_name(depth.get("alignment")),
            }
        )
    points = _unproject_depth(depth, depth_model)
    if points.shape[0] == 0:
        raise DepthDeliveryError(
            {
                "code": "NO_VALID_DEPTH",
                "message": "No valid depth pixels to unproject onto RGB.",
                "camera_has_rgb": True,
            }
        )
    return points, str(depth["frame_id"]), "depth_unproject"


def _project_points_to_depth(points_rgb: np.ndarray, model: Any, height: int, width: int) -> tuple[np.ndarray, np.ndarray]:
    """Z-buffer project points (in RGB frame) onto an HxW depth map."""
    out = np.zeros((height, width), dtype=np.float32)
    valid = np.zeros((height, width), dtype=bool)
    if points_rgb.shape[0] == 0:
        return out, valid
    x = points_rgb[:, 0]
    y = points_rgb[:, 1]
    z = points_rgb[:, 2]
    u = float(model.fx) * (x / z) + float(model.cx)
    v = float(model.fy) * (y / z) + float(model.cy)
    ui = np.rint(u).astype(np.int32)
    vi = np.rint(v).astype(np.int32)
    in_bounds = (ui >= 0) & (ui < width) & (vi >= 0) & (vi < height) & np.isfinite(z) & (z > 0)
    ui = ui[in_bounds]
    vi = vi[in_bounds]
    z = z[in_bounds]
    if z.size == 0:
        return out, valid
    order = np.argsort(z)[::-1]
    ui = ui[order]
    vi = vi[order]
    z = z[order]
    out[vi, ui] = z.astype(np.float32)
    valid[vi, ui] = True
    return out, valid


def _reproject_depth_to_rgb(
    frame: spatial.SpatialFrame, depth: dict[str, Any], rgb: dict[str, Any]
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """Reproject IR/mono depth onto the RGB image grid. Returns data, valid, alignment meta."""
    rgb_h, rgb_w = int(rgb["shape"][0]), int(rgb["shape"][1])
    source_alignment = _enum_name(depth.get("alignment"))

    try:
        cal = frame.get_calibration()
    except spatial.SpatialError as exc:
        raise DepthDeliveryError(
            {
                "code": "CALIBRATION_MISSING",
                "message": (
                    "Camera has RGB but depth is not RGB-aligned. Calibration is required "
                    f"to reproject onto RGB ({exc})."
                ),
                "camera_has_rgb": True,
                "missing": ["calibration"],
                "depth_alignment": source_alignment,
                "depth_frame_id": depth["frame_id"],
                "rgb_frame_id": rgb["frame_id"],
            }
        ) from exc

    rgb_model = _find_camera_model(
        cal, frame_id=rgb["frame_id"], intrinsics_id=rgb.get("intrinsics_id")
    )
    if rgb_model is None:
        raise DepthDeliveryError(
            {
                "code": "RGB_INTRINSICS_MISSING",
                "message": "Camera has RGB but depth is not RGB-aligned. RGB intrinsics are required to reproject.",
                "camera_has_rgb": True,
                "missing": ["rgb_intrinsics"],
                "depth_alignment": source_alignment,
                "depth_frame_id": depth["frame_id"],
                "rgb_frame_id": rgb["frame_id"],
            }
        )

    points, points_frame, method = _points_in_frame(frame, depth, cal)
    if points_frame != rgb["frame_id"]:
        try:
            transform = frame.get_coordinate_transform(points_frame, rgb["frame_id"])
        except spatial.SpatialError as exc:
            raise DepthDeliveryError(
                {
                    "code": "DEPTH_TO_RGB_EXTRINSICS_MISSING",
                    "message": (
                        "Camera has RGB but depth is not RGB-aligned. Need extrinsics "
                        f"{points_frame} -> {rgb['frame_id']} to reproject ({exc})."
                    ),
                    "camera_has_rgb": True,
                    "missing": ["depth_to_rgb_extrinsics"],
                    "from_frame": points_frame,
                    "to_frame": rgb["frame_id"],
                    "depth_alignment": source_alignment,
                    "reproject_method": method,
                }
            ) from exc
        points = _apply_rigid(points, _rigid_matrix(transform))

    data, valid = _project_points_to_depth(points, rgb_model, rgb_h, rgb_w)
    if not np.any(valid):
        raise DepthDeliveryError(
            {
                "code": "REPROJECT_EMPTY",
                "message": "Reprojection produced no depth pixels on the RGB grid.",
                "camera_has_rgb": True,
                "depth_alignment": source_alignment,
                "reproject_method": method,
            }
        )

    alignment = {
        "mode": "rgbd_to_rgb",
        "description": "RGBD: depth reprojected onto RGB image grid",
        "basis": "reproject_to_rgb",
        "reprojected": True,
        "reproject_method": method,
        "depth_source": "reprojected_from_ir_grid",
        "z_frame": "rgb",
        "rgb_intrinsics": {
            "id": rgb_model.id,
            "frame_id": rgb_model.frame_id,
            "width": int(rgb_model.width),
            "height": int(rgb_model.height),
            "fx": float(rgb_model.fx),
            "fy": float(rgb_model.fy),
            "cx": float(rgb_model.cx),
            "cy": float(rgb_model.cy),
            "source": "frame calibration (SDK Get3DCameraIntrinsic CAM_RGB on LIVE)",
            "unproject": "X = (u - cx) * Z / fx; Y = (v - cy) * Z / fy; Z = depth pixel value",
        },
        "source_depth_alignment": source_alignment,
        "source_depth_frame_id": depth["frame_id"],
        "reference": {
            "kind": "rgb",
            "frame_id": rgb["frame_id"],
            "width": rgb_w,
            "height": rgb_h,
            "intrinsics_id": rgb_model.id,
        },
        "depth_frame_id": rgb["frame_id"],
        "depth_alignment": "TO_RGB",
        "rgb_frame_id": rgb["frame_id"],
        "same_frame_as_rgb": True,
        "same_resolution_as_rgb": True,
        "aligned_to_rgb": True,
    }
    return data, valid, alignment


def _rgb_intrinsics(frame: spatial.SpatialFrame, rgb: dict[str, Any]) -> dict[str, Any] | None:
    """RGB intrinsics so callers can recover X, Y in the RGB frame from aligned Z."""
    try:
        cal = frame.get_calibration()
    except spatial.SpatialError:
        return None
    model = _find_camera_model(cal, frame_id=rgb["frame_id"], intrinsics_id=rgb.get("intrinsics_id"))
    if model is None:
        return None
    return {
        "id": model.id,
        "frame_id": model.frame_id,
        "width": int(model.width),
        "height": int(model.height),
        "fx": float(model.fx),
        "fy": float(model.fy),
        "cx": float(model.cx),
        "cy": float(model.cy),
        "source": "frame calibration (SDK Get3DCameraIntrinsic CAM_RGB on LIVE)",
        "unproject": "X = (u - cx) * Z / fx; Y = (v - cy) * Z / fy; Z = depth pixel value",
    }


def _sdk_aligned_rgbd_block(
    depth: dict[str, Any],
    rgb: dict[str, Any],
    depth_h: int,
    depth_w: int,
    rgb_intrinsics: dict[str, Any] | None = None,
) -> dict[str, Any]:
    rgb_h, rgb_w = int(rgb["shape"][0]), int(rgb["shape"][1])
    return {
        "mode": "rgbd_to_rgb",
        "description": (
            "RGBD: depth SDK-aligned to RGB image grid (Alignment.TO_RGB, depthType=1). "
            "depthmap returned unchanged; each value is Z in the RGB coordinate system."
        ),
        "basis": "sdk_alignment_enum",
        "reprojected": False,
        "depth_source": "sdk_depthmap",
        "depth_values": "sdk_depthmap_passthrough",
        "z_frame": "rgb",
        "z_transformed": False,
        "rgb_intrinsics": rgb_intrinsics,
        "source_depth_alignment": "TO_RGB",
        "source_depth_frame_id": depth["frame_id"],
        "reference": {
            "kind": "rgb",
            "frame_id": rgb["frame_id"],
            "width": rgb_w,
            "height": rgb_h,
            "intrinsics_id": rgb.get("intrinsics_id"),
        },
        "depth_frame_id": depth["frame_id"],
        "depth_alignment": "TO_RGB",
        "rgb_frame_id": rgb["frame_id"],
        "same_frame_as_rgb": True,
        "same_resolution_as_rgb": depth_h == rgb_h and depth_w == rgb_w,
        "aligned_to_rgb": True,
    }


def _mono_alignment_block(depth: dict[str, Any], depth_h: int, depth_w: int) -> dict[str, Any]:
    depth_alignment = _enum_name(depth.get("alignment"))
    mono_kind = "mono_ir" if depth_alignment == "TO_IR" else "mono_depth"
    return {
        "mode": "depth_to_mono",
        "description": "Depth only: aligned to mono depth/IR camera (no remapped IR plane in this frame)",
        "basis": "sdk_alignment_enum",
        "reprojected": False,
        "reference": {
            "kind": mono_kind,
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


def _remap_ir_alignment_block(
    depth: dict[str, Any],
    ir: dict[str, Any],
    depth_h: int,
    depth_w: int,
) -> dict[str, Any]:
    ir_h, ir_w = int(ir["shape"][0]), int(ir["shape"][1])
    return {
        "mode": "depth_to_remap_ir",
        "description": (
            "No RGB, depthType=2: depthmap Z is point3D.Z on the IR grid "
            "(irWidth x irHeight), pixel-aligned with remapped IR (remapTexture)."
        ),
        "basis": "sdk_depthType_2_ir_grid",
        "reprojected": False,
        "depth_source": "sdk_depthmap",
        "depth_values": "sdk_depthmap_passthrough",
        "z_frame": "ir",
        "z_transformed": False,
        "ir_source": "sdk_remapTexture_left0",
        "ir_note": (
            "First left remapped IR image in remapTexture (offset 0, irWidth*irHeight). "
            "SDK Common.h: bright and normal for left (then right if binocular). "
            "util.hpp save_ir(isRemapTexture) writes L1,L2[,R1,R2]; bright vs normal "
            "index is not labeled — L0 follows existing camsdk IR plane and shares "
            "the depthType=2 grid with Z."
        ),
        "reference": {
            "kind": "remap_ir",
            "frame_id": ir["frame_id"],
            "width": ir_w,
            "height": ir_h,
            "intrinsics_id": ir.get("intrinsics_id") or depth.get("intrinsics_id"),
        },
        "depth_frame_id": depth["frame_id"],
        "depth_alignment": "TO_IR",
        "ir_frame_id": ir["frame_id"],
        "rgb_frame_id": None,
        "same_frame_as_ir": depth["frame_id"] == ir["frame_id"],
        "same_resolution_as_ir": depth_h == ir_h and depth_w == ir_w,
        "aligned_to_rgb": False,
    }


def _ir_png(ir: dict[str, Any]) -> Image.Image:
    data = np.asarray(ir["data"], dtype=np.uint8)
    if data.ndim != 2:
        raise ValueError("IR plane is not HxW")
    return Image.fromarray(data, mode="L")


def _prepare_rgbd_depth(
    frame: spatial.SpatialFrame, rgb: dict[str, Any]
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    depth = frame.get_depth()
    depth_alignment = _enum_name(depth.get("alignment"))
    data, valid = _depth_arrays(depth)
    height, width = int(data.shape[0]), int(data.shape[1])
    rgb_h, rgb_w = int(rgb["shape"][0]), int(rgb["shape"][1])
    sdk_aligned = depth_alignment == "TO_RGB" and depth["frame_id"] == rgb["frame_id"]
    if sdk_aligned:
        # depthType=1: depthmap is textureWidth x textureHeight and its Z is already
        # Z in the RGB coordinate system. Return it unchanged; never reproject it and
        # never use point3D (IR grid) for it.
        if (height, width) != (rgb_h, rgb_w):
            raise DepthDeliveryError(
                {
                    "code": "RGBD_SIZE_MISMATCH",
                    "message": (
                        "Depth is labelled RGB-aligned but its size differs from the RGB image; "
                        "refusing to relabel or reproject it."
                    ),
                    "camera_has_rgb": True,
                    "depth_shape": [height, width],
                    "rgb_shape": [rgb_h, rgb_w],
                    "depth_alignment": depth_alignment,
                }
            )
        return data, valid, _sdk_aligned_rgbd_block(
            depth, rgb, height, width, _rgb_intrinsics(frame, rgb)
        )
    # Depth still on the IR/mono grid (depthType=2): reproject as fallback.
    return _reproject_depth_to_rgb(frame, depth, rgb)


def _prepare_mono_ir_depth(
    frame: spatial.SpatialFrame,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any], dict[str, Any] | None]:
    """No-RGB path: depthType=2 returns remapTexture + Z; otherwise depth-only fallback."""
    depth = frame.get_depth()
    data, valid = _depth_arrays(depth)
    height, width = int(data.shape[0]), int(data.shape[1])
    depth_alignment = _enum_name(depth.get("alignment"))
    ir = _try_ir(frame)

    if depth_alignment == "TO_IR":
        if ir is None:
            raise DepthDeliveryError(
                {
                    "code": "REMAP_IR_MISSING",
                    "message": (
                        "depthType=2 depth is on the IR grid but remapped IR "
                        "(remapTexture) is missing from the frame; refusing to "
                        "deliver Z without the aligned IR image."
                    ),
                    "camera_has_rgb": False,
                    "depth_alignment": depth_alignment,
                    "depth_shape": [height, width],
                }
            )
        ir_h, ir_w = int(ir["shape"][0]), int(ir["shape"][1])
        if (height, width) != (ir_h, ir_w):
            raise DepthDeliveryError(
                {
                    "code": "REMAP_IR_SIZE_MISMATCH",
                    "message": (
                        "depthType=2 depthmap size differs from remapped IR; "
                        "refusing to claim pixel alignment."
                    ),
                    "camera_has_rgb": False,
                    "depth_shape": [height, width],
                    "ir_shape": [ir_h, ir_w],
                    "depth_alignment": depth_alignment,
                }
            )
        return data, valid, _remap_ir_alignment_block(depth, ir, height, width), ir

    # No TO_IR label: keep depth-only fallback (e.g. fixture depth-only mocks).
    return data, valid, _mono_alignment_block(depth, height, width), None


def _depth_payload(frame: spatial.SpatialFrame, *, camera_has_rgb: bool) -> list[dict[str, Any]]:
    ir: dict[str, Any] | None = None
    if camera_has_rgb:
        rgb = _try_rgb(frame)
        if rgb is None:
            raise DepthDeliveryError(
                {
                    "code": "RGB_MISSING",
                    "message": "Camera has RGB capability but the frame has no RGB plane.",
                    "camera_has_rgb": True,
                }
            )
        data, valid, alignment = _prepare_rgbd_depth(frame, rgb)
        height, width = int(data.shape[0]), int(data.shape[1])
    else:
        rgb = None
        data, valid, alignment, ir = _prepare_mono_ir_depth(frame)
        height, width = int(data.shape[0]), int(data.shape[1])

    metric = _metric_png(data, valid)
    viz = _viz_png(data, valid)
    images: list[dict[str, Any]] = []
    content: list[dict[str, Any]] = []

    product = "rgbd" if camera_has_rgb else (
        "depth_ir" if alignment.get("mode") == "depth_to_remap_ir" else "depth_mono"
    )
    meta: dict[str, Any] = {
        "product": product,
        "camera_has_rgb": camera_has_rgb,
        "snapshot_id": frame.snapshot_id,
        "source_id": frame.source_id,
        "stream_epoch": frame.stream_epoch,
        "sequence": str(frame.sequence),
        "profile_id": frame.profile_id,
        "width": width,
        "height": height,
        "shape": [height, width],
        "dtype": "float32",
        "format": "DEPTH_F32_M",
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
            "note": "8-bit normalized visualization of valid depths only; not metric; not a substitute for remapped IR.",
        },
        "valid_count": int(valid.sum()),
        "pixel_count": int(valid.size),
        "depth_min_m": None if not np.any(valid) else float(data[valid].min()),
        "depth_max_m": None if not np.any(valid) else float(data[valid].max()),
        "intrinsics_id": alignment["reference"].get("intrinsics_id"),
        "alignment": alignment,
    }

    content.append({"type": "text", "text": json.dumps(meta, ensure_ascii=True)})

    if camera_has_rgb and rgb is not None:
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

    if (not camera_has_rgb) and ir is not None:
        ir_img = _ir_png(ir)
        images.append(
            {
                "role": "ir_remap",
                "mime_type": "image/png",
                "index": len(content),
                "frame_id": ir["frame_id"],
                "width": int(ir["shape"][1]),
                "height": int(ir["shape"][0]),
                "note": "Remapped IR (remapTexture left0); pixel-aligned with depth_metric Z",
            }
        )
        content.append({"type": "image", "data": _png_base64(ir_img), "mimeType": "image/png"})

    depth_frame_id = alignment["depth_frame_id"]
    images.append(
        {
            "role": "depth_viz",
            "mime_type": "image/png",
            "index": len(content),
            "frame_id": depth_frame_id,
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
            "frame_id": depth_frame_id,
            "width": width,
            "height": height,
        }
    )
    content.append({"type": "image", "data": _png_base64(metric), "mimeType": "image/png"})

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
            "Return depth as MCP images plus metadata. Branching is by camera capability: "
            "if the Ainstec camera has RGB, always returns RGBD with depth on the RGB grid "
            "(depthType=1 passthrough; depthType=2 reprojects onto RGB, or fails if calibration is missing). "
            "If the camera has no RGB and depthType=2, returns remapped IR (remapTexture) plus "
            "depthmap Z on the same IR grid. "
            "Images: optional RGB or remapped-IR PNG, 8-bit depth viz PNG, 16-bit metric PNG "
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
    global SESSION, LAST_FRAME, LOCAL_MAP, CURRENT_PROFILE_ID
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
        CURRENT_PROFILE_ID = None
        caps = SESSION.get_capabilities()
        return {
            "source_id": caps.source_id,
            "build_id": caps.build_id,
            "camera_has_rgb": _camera_has_rgb(caps),
        }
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
        CURRENT_PROFILE_ID = info.profile.profile_id
        return {
            "stream_epoch": info.stream_epoch,
            "profile_id": info.profile.profile_id,
            "depth_alignment": _enum_name(getattr(info.profile, "depth_alignment", None)),
            "camera_has_rgb": _camera_has_rgb(SESSION.get_capabilities()),
        }
    if name == "spatial_capture":
        LAST_FRAME = SESSION.capture(int(args.get("timeout_ms", 1000)))
        return _frame_summary(LAST_FRAME)
    if name == "spatial_latest":
        LAST_FRAME = SESSION.get_latest_frame()
        return _frame_summary(LAST_FRAME)
    if name == "spatial_get_depth":
        frame, camera_has_rgb = _ensure_frame_for_depth(args)
        return _depth_payload(frame, camera_has_rgb=camera_has_rgb)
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
        CURRENT_PROFILE_ID = None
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
        except DepthDeliveryError as exc:
            result = {
                "content": [{"type": "text", "text": json.dumps(exc.payload, ensure_ascii=True)}],
                "isError": True,
            }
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

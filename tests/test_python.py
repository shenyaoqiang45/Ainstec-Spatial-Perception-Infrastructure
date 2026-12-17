import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.environ["AINSTEC_SPATIAL_PYTHON"])
import ainstec_spatial as spatial


def open_started(locator: str, profile: str):
    ref = spatial.SourceRef()
    ref.kind = spatial.SourceKind.MOCK
    ref.locator = locator
    session = spatial.open_session(ref)
    config = spatial.StreamConfig()
    config.profile_id = profile
    config.mode = spatial.Mode.MANUAL
    session.start(config)
    return session


def test_fixture_mask_and_readonly_view():
    session = open_started("fixture-a", "depth-only")
    frame = session.capture(1000)
    depth = frame.get_depth()
    data = depth["data"]
    assert data.shape == (1, 2)
    assert data[0, 0] == pytest.approx(1.0)
    assert data[0, 1] == pytest.approx(1.25)
    assert list(depth["valid_mask"][0]) == [1, 0]
    assert frame.quality.depth_valid == 1
    assert data.flags.writeable is False
    with pytest.raises(ValueError):
        data[0, 0] = 3
    session.close()
    assert float(data[0, 0]) == pytest.approx(1.0)


def test_latest_does_not_advance_and_geometry_works():
    session = open_started("fixture-a", "depth-only")
    frame = session.capture(1000)
    latest = session.get_latest_frame()
    assert latest.snapshot_id == frame.snapshot_id
    query = spatial.GeometryQuery()
    query.frame_id = frame.get_depth()["frame_id"]
    scene = spatial.get_scene_geometry(frame, query)
    assert scene.meta.snapshot_id == frame.snapshot_id
    assert len(scene.planes) == 0
    assert len(scene.obstacles) == 1

    grid = spatial.GridSpec()
    grid.frame_id = "a/depth"
    grid.origin_m = [-0.125, -0.125, 0.0]
    grid.size_xyz = [1, 1, 6]
    grid.resolution_m = 0.25
    free = spatial.get_free_space(frame, grid, spatial.GeometryInput.DEPTH)
    assert list(free.cells) == [0, 1, 1, 1, 2, 0]

    config = spatial.MapConfig()
    config.grid = grid
    config.input = spatial.GeometryInput.DEPTH
    config.window_frames = 1
    config.reference = spatial.MapReference.FIXED_CAMERA
    local_map = spatial.create_local_map(config)
    snap = local_map.integrate(frame)
    assert snap.version == 1
    assert list(snap.cells) == [0, 1, 1, 1, 2, 0]
    session.close()


def test_missing_transform_rejects_map_fusion():
    grid = spatial.GridSpec()
    grid.frame_id = "world"
    grid.origin_m = [-0.125, -0.125, 0.0]
    grid.size_xyz = [1, 1, 6]
    grid.resolution_m = 0.25
    config = spatial.MapConfig()
    config.grid = grid
    config.input = spatial.GeometryInput.DEPTH
    config.window_frames = 1
    config.reference = spatial.MapReference.EXTERNAL
    local_map = spatial.create_local_map(config)
    session = open_started("fixture-a", "depth-only")
    frame = session.capture(1000)
    with pytest.raises(spatial.SpatialError) as caught:
        local_map.integrate(frame)
    assert caught.value.code == spatial.Status.TRANSFORM_UNAVAILABLE
    with pytest.raises(spatial.SpatialError) as caught:
        local_map.get_spatial_map()
    assert caught.value.code == spatial.Status.NOT_READY
    session.close()


def test_no_imu_is_unsupported():
    session = open_started("rgbd", "visual")
    with pytest.raises(spatial.SpatialError) as caught:
        session.subscribe_imu(4)
    assert caught.value.code == spatial.Status.UNSUPPORTED
    session.close()



def test_plane_residual_is_auditable():
    session = open_started("fixture-plane", "points-only")
    frame = session.capture(1000)
    query = spatial.GeometryQuery()
    query.input = spatial.GeometryInput.POINTS
    query.frame_id = "a/depth"
    planes = spatial.get_planes(frame, query)
    assert len(planes.items) == 1
    plane = planes.items[0]
    assert plane.normal[0] == pytest.approx(0.0, abs=1e-6)
    assert plane.normal[1] == pytest.approx(0.0, abs=1e-6)
    assert plane.normal[2] == pytest.approx(1.0, abs=1e-6)
    assert plane.offset_m == pytest.approx(-1.0, abs=1e-6)
    assert plane.residual_rms_m == pytest.approx(0.0, abs=1e-9)
    session.close()

    noisy = open_started("fixture-plane-noisy", "points-only")
    frame = noisy.capture(1000)
    planes = spatial.get_planes(frame, query)
    assert len(planes.items) == 1
    # Best-fit plane at z=1.01 => residual 0.02 for displacements [-0.01]*4 + [0.04].
    assert planes.items[0].offset_m == pytest.approx(-1.01, abs=1e-5)
    assert planes.items[0].residual_rms_m == pytest.approx(0.02, abs=1e-5)
    noisy.close()

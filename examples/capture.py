import os
import sys

sys.path.insert(0, os.environ.get("AINSTEC_SPATIAL_PYTHON", os.path.join(os.path.dirname(__file__), "..", "build", "python")))

import ainstec_spatial as spatial


def main() -> None:
    sources = spatial.discover_sources(spatial.SourceKind.MOCK)
    ref = sources[0].source
    session = spatial.open_session(ref)
    caps = session.get_capabilities()
    config = spatial.StreamConfig()
    config.profile_id = caps.profiles[0].profile_id
    config.mode = spatial.Mode.MANUAL
    session.start(config)
    frame = session.capture(1000)
    depth = frame.get_depth()
    print(frame.snapshot_id, depth["data"].shape, int(depth["valid_mask"].sum()), "m")
    query = spatial.GeometryQuery()
    query.frame_id = depth["frame_id"]
    try:
        spatial.get_scene_geometry(frame, query)
    except spatial.SpatialError as exc:
        print("scene geometry", exc.status)
    session.close()


if __name__ == "__main__":
    main()

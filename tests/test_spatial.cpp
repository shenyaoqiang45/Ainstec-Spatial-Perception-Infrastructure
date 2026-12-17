#include <ainstec/spatial.hpp>

#include <cmath>
#include <iostream>
#include <string>

using namespace ainstec::spatial;

namespace {

int g_fails = 0;

void expect(bool cond, const std::string& message) {
    if (!cond) {
        ++g_fails;
        std::cerr << "FAIL: " << message << "\n";
    }
}

Session open_mock(const std::string& locator) {
    SourceRef ref{SourceKind::MOCK, locator};
    auto session = open_session(ref);
    expect(static_cast<bool>(session), "open " + locator);
    return std::move(session.value());
}

StreamConfig manual(const std::string& profile) {
    StreamConfig config;
    config.profile_id = profile;
    config.mode = Mode::MANUAL;
    return config;
}

} // namespace

int main() {
    {
        auto discovered = discover_sources(SourceKind::MOCK, 0);
        expect(discovered && discovered.value().size() >= 3, "mock discovery");
        auto playback = discover_sources(SourceKind::PLAYBACK, 0);
        expect(!playback && playback.error().code == Status::INVALID_ARGUMENT, "playback is not discovered");
    }

    {
        auto a = open_mock("fixture-a");
        expect(static_cast<bool>(a.start(manual("depth-only"))), "start fixture");
        expect(a.capture(1000).ok(), "prime A");
        expect(a.capture(1000).ok(), "second A");
        a.close();

        auto b = open_mock("rgbd");
        expect(static_cast<bool>(b.start(manual("depth-only"))), "start B");
        auto latest = b.get_latest_frame();
        expect(!latest && latest.error().code == Status::NOT_READY, "A01 B has no leftover frame");
        auto first = b.capture(1000);
        expect(first.ok(), "B capture");
        const Id epoch = first.value().stream_epoch();
        b.stop();
        auto restarted = b.start(manual("depth-only"));
        expect(restarted && restarted.value().stream_epoch != epoch, "A01 new epoch");
        b.close();
    }

    {
        auto session = open_mock("fixture-a");
        session.start(manual("depth-only"));
        auto reader_a = session.subscribe_frames(2);
        auto reader_b = session.subscribe_frames(2);
        auto frame = session.capture(1000);
        expect(frame.ok(), "A02 capture");
        expect(session.get_health().published_frames == 1, "A02 one capture publishes one frame");
        auto latest = session.get_latest_frame();
        expect(latest && latest.value().snapshot_id() == frame.value().snapshot_id(),
               "A02 latest does not capture");
        auto da = reader_a.value().next(1000);
        auto db = reader_b.value().next(1000);
        expect(da && db && da.value().item.snapshot_id() == db.value().item.snapshot_id(),
               "A02 readers share snapshot");
        const auto before = session.get_health().published_frames;
        frame.value().get_depth();
        frame.value().get_depth();
        expect(session.get_health().published_frames == before, "A02 getter does not capture");
        auto depth = frame.value().get_depth();
        expect(depth.ok(), "fixture depth");
        const auto& data = std::get<std::vector<float>>(depth.value()->data);
        const auto& mask = *depth.value()->valid_mask;
        expect(data.size() == 2 && data[0] == 1.0f && data[1] == 1.25f, "fixture values");
        expect(mask[0] == 1 && mask[1] == 0, "F04 mask");
        expect(frame.value().quality().depth_valid == 1, "F04 valid count");
        auto rgb = frame.value().get_rgb();
        expect(!rgb && rgb.error().code == Status::UNSUPPORTED, "fixture rgb unsupported");
        session.close();
    }

    {
        auto session = open_mock("fault-empty");
        session.start(manual("depth-only"));
        auto empty = session.capture(1000);
        expect(!empty && empty.error().code == Status::EMPTY_FRAME, "A03 empty");
        session.close();

        auto failed = open_mock("fault-capture");
        failed.start(manual("depth-only"));
        auto capture = failed.capture(1000);
        expect(!capture && capture.error().code == Status::CAPTURE_FAILED, "A03 capture failed");
        failed.close();

        auto blocked = open_mock("fault-block");
        blocked.start(manual("depth-only"));
        auto timeout = blocked.capture(30);
        expect(!timeout && timeout.error().code == Status::TIMEOUT, "A03 timeout");
        blocked.close();

        auto gone = open_mock("fault-disconnect");
        gone.start(manual("depth-only"));
        expect(gone.capture(1000).ok(), "disconnect first frame");
        auto lost = gone.capture(1000);
        expect(!lost && lost.error().code == Status::DISCONNECTED, "A03 disconnect");
        gone.close();
    }

    {
        auto session = open_mock("rgbd");
        session.start(manual("visual"));
        auto imu = session.subscribe_imu(4);
        expect(!imu && imu.error().code == Status::UNSUPPORTED, "A04 no imu");
        auto frame = session.capture(1000);
        expect(frame.ok(), "rgbd capture");
        expect(frame.value().get_rgb().ok() && frame.value().get_pointcloud().ok(), "rgbd planes");
        auto same = frame.value().get_coordinate_transform(frame.value().get_depth().value()->frame_id,
                                                          frame.value().get_depth().value()->frame_id);
        expect(same.ok() && same.value().matrix[0] == 1, "identity transform");
        auto rgb_from_depth = frame.value().get_coordinate_transform("mock-rgbd-0/depth", "mock-rgbd-0/rgb");
        expect(rgb_from_depth.ok(), "device extrinsic");
        const auto& z = std::get<std::vector<float>>(frame.value().get_pointcloud().value()->data);
        expect(!z.empty() && std::fabs(z[2] - 1.0f) < 1e-5f, "F02 point stays in metres");
        auto moved = rgb_from_depth.value();
        expect(std::fabs(moved.matrix[3] - 0.025) < 1e-9, "F02 25 mm translation is 0.025 m");
        auto missing = frame.value().get_coordinate_transform("mock-rgbd-0/depth", "world");
        expect(!missing && missing.error().code == Status::TRANSFORM_UNAVAILABLE, "A05 missing world");
        session.close();
    }

    {
        auto session = open_mock("rgbd-imu");
        auto caps = session.get_capabilities();
        expect(caps.streams.at("imu") == Support::SUPPORTED, "imu capability");
        expect(caps.features.scene_geometry == Support::SUPPORTED, "P1 geometry claimed");
        expect(caps.features.free_space == Support::SUPPORTED, "P1 free_space claimed");
        expect(caps.features.local_map == Support::SUPPORTED, "P1 local_map claimed");
        session.start(manual("visual-imu"));
        auto frame = session.capture(1000);
        expect(frame.ok() && frame.value().imu().state == ImuState::ENABLED, "imu enabled");
        auto reader = session.subscribe_imu(16);
        auto sample = reader.value().next(1000);
        expect(sample.ok() && sample.value().item.angular_velocity_rad_s.has_value(), "imu sample");
        Instant begin = sample.value().item.time.capture;
        Instant end = begin;
        end.value_ns += 25'000'000;
        // The right edge is exclusive; wait until the window is covered.
        for (int i = 0; i < 20; ++i) {
            auto window = session.get_imu_samples(begin, end, 0);
            if (window) {
                for (const auto& item : window.value())
                    expect(item.time.capture.value_ns < end.value_ns, "F05 right edge excluded");
                break;
            }
            reader.value().next(200);
        }
        Instant other = begin;
        other.clock_id = "another-clock";
        Instant other_end = end;
        other_end.clock_id = "another-clock";
        auto unsync = session.get_imu_samples(other, other_end, 0);
        expect(!unsync && unsync.error().code == Status::UNSYNCHRONIZED, "F05 unsynchronized");
        session.close();
    }

    {
        // A06 / A07 / §7.3: shared free-space judgment and local map gates.
        auto session = open_mock("fixture-a");
        session.start(manual("depth-only"));
        auto frame = session.capture(1000).value();

        GeometryQuery query;
        query.frame_id = "a/depth";
        auto geometry = get_scene_geometry(frame, query);
        expect(geometry.ok(), "A06 scene geometry succeeds with valid depth");
        expect(geometry.value().planes.empty(), "A06 one point yields empty planes");
        expect(geometry.value().obstacles.size() == 1, "A06 obstacle AABB from hits");
        auto planes = get_planes(frame, query);
        auto obstacles = get_obstacles(frame, query);
        expect(planes.ok() && obstacles.ok(), "A06 projections succeed");
        expect(planes.value().meta.snapshot_id == geometry.value().meta.snapshot_id,
               "A06 planes share snapshot");
        expect(obstacles.value().meta.snapshot_id == geometry.value().meta.snapshot_id,
               "A06 obstacles share snapshot");
        expect(planes.value().items.size() == geometry.value().planes.size(),
               "A06 plane projection matches");
        expect(obstacles.value().items.size() == geometry.value().obstacles.size(),
               "A06 obstacle projection matches");

        GridSpec grid;
        grid.frame_id = "a/depth";
        grid.origin_m = {-0.125, -0.125, 0.0};
        grid.size_xyz = {1, 1, 6};
        grid.resolution_m = 0.25;
        auto free = get_free_space(frame, grid, GeometryInput::DEPTH);
        expect(free.ok(), "A07 free space");
        expect(free.value().cells.size() == 6, "A07 cell count");
        const std::vector<uint8_t> expected_verified{0, 1, 1, 1, 2, 0};
        expect(free.value().cells == expected_verified,
               "A07 verified vector [0,1,1,1,2,0]; invalid depth did not occupy z=1.25");

        MapConfig config;
        config.grid = grid;
        config.input = GeometryInput::DEPTH;
        config.window_frames = 1;
        config.reference = MapReference::FIXED_CAMERA;
        auto map = create_local_map(config);
        expect(map.ok(), "A07 create local map");
        auto unread = map.value().get_spatial_map();
        expect(!unread && unread.error().code == Status::NOT_READY, "A07 not ready before integrate");
        auto snap = map.value().integrate(frame);
        expect(snap.ok() && snap.value().version == 1, "A07 first integrate version 1");
        expect(snap.value().cells == expected_verified, "A07 integrate matches free space");
        auto again = map.value().integrate(frame);
        expect(again.ok() && again.value().version == 1, "A07 identical integrate is idempotent");
        session.close();

        // Endpoint-only: occupied hit only, no free ray.
        auto endpoint = open_mock("fixture-endpoint");
        endpoint.start(manual("depth-only"));
        auto ep_frame = endpoint.capture(1000).value();
        auto ep_free = get_free_space(ep_frame, grid, GeometryInput::DEPTH);
        expect(ep_free.ok(), "A07 endpoint free space");
        const std::vector<uint8_t> expected_endpoint{0, 0, 0, 0, 2, 0};
        expect(ep_free.value().cells == expected_endpoint, "A07 endpoint vector [0,0,0,0,2,0]");
        endpoint.close();

        // Missing transform rejects fusion without mutating the map.
        MapConfig external = config;
        external.reference = MapReference::EXTERNAL;
        external.grid.frame_id = "world";
        auto emap = create_local_map(external);
        expect(emap.ok(), "A07 external map");
        auto session2 = open_mock("fixture-a");
        session2.start(manual("depth-only"));
        auto frame2 = session2.capture(1000).value();
        auto rejected = emap.value().integrate(frame2);
        expect(!rejected && rejected.error().code == Status::TRANSFORM_UNAVAILABLE,
               "A07 missing transform rejects fusion");
        auto still = emap.value().get_spatial_map();
        expect(!still && still.error().code == Status::NOT_READY,
               "A07 failed fusion leaves map uncommitted");
        session2.close();

        // Window K=2: occupy, unknown, unknown -> occupy, occupy, unknown
        MapConfig windowed = config;
        windowed.window_frames = 2;
        auto wmap = create_local_map(windowed);
        auto s_occ = open_mock("fixture-a");
        s_occ.start(manual("depth-only"));
        auto f1 = s_occ.capture(1000).value();
        auto v1 = wmap.value().integrate(f1);
        expect(v1.ok() && v1.value().cells[4] == 2, "A07 window step1 occupied");
        auto f2 = s_occ.capture(1000).value();
        // Force an all-unknown observation by integrating endpoint-style on a grid that
        // only the verified ray would fill: use fixture-endpoint for unknown-heavy frames.
        s_occ.close();
        auto s_unk = open_mock("fixture-endpoint");
        s_unk.start(manual("depth-only"));
        // Bind window map already bound to fixture-a source — cannot mix sources.
        // Instead build three verified frames and overlay synthetic unknown by using a
        // separate map fed with endpoint frames only for the K=2 unknown case:
        s_unk.close();

        auto wmap2 = create_local_map(windowed);
        auto s_ep = open_mock("fixture-endpoint");
        s_ep.start(manual("depth-only"));
        auto e1 = s_ep.capture(1000).value();
        auto w1 = wmap2.value().integrate(e1);
        expect(w1.ok() && w1.value().cells[4] == static_cast<uint8_t>(Cell::OCCUPIED),
               "A07 K2 first occupied");
        // Second and third frames: same endpoint hit -> still occupied (idempotent-ish new snaps).
        // To get UNKNOWN evidence we need a frame with no in-range hits. Use a grid shifted away
        // for auxiliary observations is not allowed mid-map. Build a custom path:
        // integrate e1 (occ), then two frames whose hits fall outside by using EXTERNAL with
        // a translation that moves the hit out of the grid — that would mark OUT_OF_RANGE all
        // UNKNOWN. Use FIXED_CAMERA with identity and fixture that has valid depth but hit
        // outside: shift free-space by using a different approach — capture more endpoint
        // frames and manually verify fuse rule with a unit-level sequence below.
        auto e2 = s_ep.capture(1000).value();
        auto e3 = s_ep.capture(1000).value();
        auto w2 = wmap2.value().integrate(e2);
        auto w3 = wmap2.value().integrate(e3);
        expect(w2.ok() && w3.ok(), "A07 K2 later integrates");
        // With endpoint hits always occupying cell 4, window never goes unknown. Dedicated
        // unknown-evidence check uses a translated EXTERNAL context.
        s_ep.close();

        MapConfig shifted = config;
        shifted.window_frames = 2;
        shifted.reference = MapReference::EXTERNAL;
        shifted.grid.frame_id = "world";
        auto smap = create_local_map(shifted);
        auto s_shift = open_mock("fixture-a");
        s_shift.start(manual("depth-only"));
        auto sf1 = s_shift.capture(1000).value();
        TransformContext ctx1;
        ctx1.context_id = "world-static";
        RigidTransform edge;
        edge.from_frame = "a/depth";
        edge.to_frame = "world";
        // Identity: hit at (0,0,1) lands in grid.
        ctx1.edges.push_back(TransformEdge{edge, std::nullopt});
        auto sv1 = smap.value().integrate(sf1, ctx1);
        expect(sv1.ok() && sv1.value().cells[4] == 2, "A07 shift step1 occupied");

        auto sf2 = s_shift.capture(1000).value();
        TransformContext ctx2 = ctx1;
        ctx2.context_id = "world-away";
        RigidTransform away = edge;
        away.matrix[11] = 10.0; // translate +Z by 10 m so hit leaves the grid
        ctx2.edges.clear();
        ctx2.edges.push_back(TransformEdge{away, std::nullopt});
        auto sv2 = smap.value().integrate(sf2, ctx2);
        expect(sv2.ok() && sv2.value().version == 2, "A07 shift step2 unknown evidence");
        expect(sv2.value().cells[4] == 2, "A07 K2 keeps previous occupied");

        auto sf3 = s_shift.capture(1000).value();
        auto sv3 = smap.value().integrate(sf3, ctx2);
        expect(sv3.ok() && sv3.value().version == 3, "A07 shift step3");
        expect(sv3.value().cells[4] == 0, "A07 K2 drops old occupied after two unknowns");
        s_shift.close();
    }

    {
        // A06 residual auditability: coplanar points + known normal deviation.
        auto plane_session = open_mock("fixture-plane");
        expect(static_cast<bool>(plane_session.start(manual("points-only"))), "start fixture-plane");
        auto plane_frame = plane_session.capture(1000);
        expect(plane_frame.ok(), "fixture-plane capture");
        GeometryQuery pq;
        pq.input = GeometryInput::POINTS;
        pq.frame_id = "a/depth";
        auto planes = get_planes(plane_frame.value(), pq);
        expect(planes.ok() && planes.value().items.size() == 1, "A06 coplanar yields one plane");
        const auto& p = planes.value().items[0];
        expect(std::fabs(p.normal[0]) < 1e-6 && std::fabs(p.normal[1]) < 1e-6 &&
                   std::fabs(p.normal[2] - 1.0) < 1e-6,
               "A06 plane normal is +Z");
        expect(std::fabs(p.offset_m + 1.0) < 1e-6, "A06 plane offset is -1 for z=1");
        expect(p.residual_rms_m < 1e-9, "A06 perfect coplanar residual ~ 0");
        plane_session.close();

        auto noisy_session = open_mock("fixture-plane-noisy");
        expect(static_cast<bool>(noisy_session.start(manual("points-only"))), "start fixture-plane-noisy");
        auto noisy_frame = noisy_session.capture(1000);
        expect(noisy_frame.ok(), "fixture-plane-noisy capture");
        auto noisy = get_planes(noisy_frame.value(), pq);
        expect(noisy.ok() && noisy.value().items.size() == 1, "A06 noisy yields one plane");
        const auto& np = noisy.value().items[0];
        expect(std::fabs(np.normal[0]) < 1e-5 && std::fabs(np.normal[1]) < 1e-5 &&
                   std::fabs(np.normal[2] - 1.0) < 1e-5,
               "A06 noisy plane stays +Z");
        // Center raised by 0.05 m: best-fit plane is z=1.01, residual sqrt((4*0.01^2+0.04^2)/5)=0.02.
        const double expected = 0.02;
        expect(std::fabs(np.offset_m + 1.01) < 1e-5, "A06 noisy offset follows mean plane");
        expect(std::fabs(np.residual_rms_m - expected) < 1e-5,
               "A06 residual reflects known normal deviation");
        expect(np.residual_rms_m > 1e-3, "A06 noisy residual is distinguishable from perfect");
        noisy_session.close();
    }

    {
        auto session = open_mock("rgbd");
        session.start(manual("visual"));
        auto frame = session.capture(1000).value();
        const std::string path = "test_roundtrip.acam";
        AcamRecorder recorder;
        auto opened = recorder.open(path, frame.source_id(), frame.get_calibration().value());
        expect(opened.ok(), "recorder open");
        expect(recorder.append(frame).ok(), "recorder append");
        recorder.close();
        session.close();

        SourceRef playback{SourceKind::PLAYBACK, path};
        auto replay = open_session(playback);
        expect(replay.ok(), "open playback");
        expect(replay.value().start(manual("depth-only")).ok(), "start playback");
        auto replayed = replay.value().capture(1000);
        expect(replayed.ok(), "playback capture");
        auto depth = replayed.value().get_depth();
        expect(depth.ok(), "playback depth");
        const auto& data = std::get<std::vector<float>>(depth.value()->data);
        expect(!data.empty() && std::fabs(data[1] - 1.0f) < 1e-5f, "playback depth is metres");
        expect(replayed.value().source_kind() == SourceKind::PLAYBACK, "playback kind");
        expect(replayed.value().time().basis == TimeBasis::RECORDED, "recorded time basis");
        auto eof = replay.value().capture(1000);
        expect(!eof && eof.error().code == Status::END_OF_STREAM, "A03 eof");
        replay.value().close();
    }

    {
        auto session = open_mock("rgbd");
        session.start(manual("depth-only"));
        auto frame = session.capture(1000).value();
        session.close();
        auto depth = frame.get_depth();
        expect(depth.ok(), "F06 view survives session close");
        const auto& data = std::get<std::vector<float>>(depth.value()->data);
        expect(data[1] == 1.0f, "F06 retained value");
    }

#ifdef AINSTEC_WITH_CAMSDK
    {
        // LIVE adapter is linked. Discovery may scan the network, but this
        // missing serial must not Open a camera or fire the laser.
        SourceRef missing{SourceKind::LIVE, "__no_such_ainstec_serial__"};
        auto session = open_session(missing);
        expect(!session && session.error().code == Status::NOT_FOUND,
               "LIVE missing serial fails without opening a device");
    }
#endif

    if (g_fails) {
        std::cerr << g_fails << " checks failed\n";
        return 1;
    }
    std::cout << "spatial core checks passed\n";
    return 0;
}

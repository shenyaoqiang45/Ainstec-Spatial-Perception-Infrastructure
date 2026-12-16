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
        expect(caps.features.scene_geometry == Support::UNSUPPORTED, "P1 not claimed");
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
        auto session = open_mock("fixture-a");
        session.start(manual("depth-only"));
        auto frame = session.capture(1000).value();
        GeometryQuery query;
        query.frame_id = "a/depth";
        auto geometry = get_scene_geometry(frame, query);
        expect(!geometry && geometry.error().code == Status::UNSUPPORTED, "P1 geometry unsupported");
        MapConfig config;
        auto map = create_local_map(config);
        expect(!map && map.error().code == Status::UNSUPPORTED, "P1 map unsupported");
        session.close();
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

    if (g_fails) {
        std::cerr << g_fails << " checks failed\n";
        return 1;
    }
    std::cout << "spatial core checks passed\n";
    return 0;
}

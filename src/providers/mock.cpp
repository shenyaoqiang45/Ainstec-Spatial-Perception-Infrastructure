#include "providers.hpp"
#include "internal.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>

namespace ainstec::spatial::providers {
namespace {

constexpr uint32_t kWidth = 32;
constexpr uint32_t kHeight = 24;

enum class Fault { NONE, EMPTY, CAPTURE, DISCONNECT, BLOCK };

struct MockSpec {
    std::string locator;
    std::string source_id;
    std::string display;
    bool rgb = true;
    bool imu = false;
    bool fixture = false;
    Fault fault = Fault::NONE;
    // When true, camera reports RGB but depth stays on the IR/mono grid (TO_IR),
    // simulating DEPTH_MAP_ALIGN_CAMERA on a device that still has an RGB module.
    bool ir_aligned_depth = false;
};

const std::vector<MockSpec>& catalog() {
    static const std::vector<MockSpec> items = {
        {"fixture-a", "fixture-a", "Fixture A depth", false, false, true, Fault::NONE},
        {"fixture-endpoint", "fixture-endpoint", "Fixture endpoint-only depth", false, false, true, Fault::NONE},
        {"fixture-plane", "fixture-plane", "Fixture coplanar points", false, false, true, Fault::NONE},
        {"fixture-plane-noisy", "fixture-plane-noisy", "Fixture plane with known residual", false, false, true, Fault::NONE},
        {"rgbd", "mock-rgbd-0", "Mock RGB-D", true, false, false, Fault::NONE, false},
        {"rgbd-imu", "mock-imu-0", "Mock RGB-D with IMU", true, true, false, Fault::NONE, false},
        {"rgbd-ir-align", "mock-rgbd-ir", "Mock RGB with IR-aligned depth", true, false, false, Fault::NONE, true},
        // No RGB, depthType=2 (TO_IR): depthmap Z on IR grid, paired with remapped IR.
        {"mono-ir", "mock-mono-ir", "Mock mono IR-aligned depth", false, false, false, Fault::NONE, true},
        {"fault-empty", "mock-empty", "Mock empty frame", false, false, false, Fault::EMPTY, false},
        {"fault-capture", "mock-capture-fail", "Mock capture failure", false, false, false, Fault::CAPTURE},
        {"fault-disconnect", "mock-disconnect", "Mock disconnect", false, false, false, Fault::DISCONNECT},
        {"fault-block", "mock-block", "Mock blocking capture", false, false, false, Fault::BLOCK},
    };
    return items;
}

const MockSpec* find_spec(const std::string& locator) {
    for (const auto& item : catalog())
        if (item.locator == locator) return &item;
    return nullptr;
}

Profile make_profile(const std::string& id, std::vector<std::string> streams, bool depth) {
    Profile profile;
    profile.profile_id = id;
    profile.modes = {Mode::MANUAL, Mode::CONTINUOUS};
    for (const auto& name : streams) {
        if (name == "imu") {
            profile.streams.push_back(name);
            continue;
        }
        PlaneSpec spec;
        if (name == "rgb") spec = {PlaneFormat::RGB8, false, {kHeight, kWidth, 3}};
        else if (name == "depth") spec = {PlaneFormat::DEPTH_F32_M, false, {kHeight, kWidth}};
        else if (name == "ir") spec = {PlaneFormat::IR8, false, {kHeight, kWidth}};
        else if (name == "points") spec = {PlaneFormat::XYZ_F32_M, true, {}};
        profile.add(name, spec);
    }
    if (depth) {
        const bool has_rgb = std::find(streams.begin(), streams.end(), "rgb") != streams.end();
        profile.depth_alignment = has_rgb ? Alignment::TO_RGB : Alignment::NATIVE;
    }
    return profile;
}

class MockSource final : public SensorSource {
public:
    explicit MockSource(MockSpec spec) : spec_(std::move(spec)) {}

    SourceKind kind() const noexcept override { return SourceKind::MOCK; }

    Capabilities capabilities() const override {
        Capabilities caps;
        caps.source_id = spec_.source_id;
        caps.streams["rgb"] = spec_.rgb ? Support::SUPPORTED : Support::UNSUPPORTED;
        caps.streams["depth"] = Support::SUPPORTED;
        caps.streams["points"] = Support::SUPPORTED;
        caps.streams["ir"] = spec_.fixture ? Support::UNSUPPORTED : Support::SUPPORTED;
        caps.streams["normals"] = Support::UNSUPPORTED;
        caps.streams["imu"] = spec_.imu ? Support::SUPPORTED : Support::UNSUPPORTED;
        caps.features.scene_geometry = Support::SUPPORTED;
        caps.features.free_space = Support::SUPPORTED;
        caps.features.local_map = Support::SUPPORTED;
        if (spec_.imu) {
            caps.imu.gyroscope = Support::SUPPORTED;
            caps.imu.accelerometer = Support::SUPPORTED;
            caps.imu.camera_time_sync = Support::SUPPORTED;
            caps.imu.camera_extrinsics = Support::SUPPORTED;
        }
        if (spec_.fixture) {
            if (spec_.locator == "fixture-plane" || spec_.locator == "fixture-plane-noisy") {
                Profile profile;
                profile.profile_id = "points-only";
                profile.modes = {Mode::MANUAL, Mode::CONTINUOUS};
                profile.add("points", PlaneSpec{PlaneFormat::XYZ_F32_M, false, {}});
                caps.profiles.push_back(profile);
                caps.streams["depth"] = Support::UNSUPPORTED;
                caps.streams["points"] = Support::SUPPORTED;
            } else {
                Profile profile;
                profile.profile_id = "depth-only";
                profile.modes = {Mode::MANUAL, Mode::CONTINUOUS};
                profile.add("depth", PlaneSpec{PlaneFormat::DEPTH_F32_M, false, {1, 2}});
                profile.depth_alignment = Alignment::NATIVE;
                caps.profiles.push_back(profile);
            }
        } else {
            std::vector<std::string> visual{"depth", "points"};
            if (spec_.rgb) visual.insert(visual.begin(), "rgb");
            if (!spec_.fixture) visual.push_back("ir");
            auto visual_profile = make_profile("visual", visual, true);
            auto depth_only_profile = make_profile("depth-only", {"depth"}, true);
            if (spec_.ir_aligned_depth) {
                visual_profile.depth_alignment = Alignment::TO_IR;
                depth_only_profile.depth_alignment = Alignment::TO_IR;
            }
            caps.profiles.push_back(visual_profile);
            caps.profiles.push_back(depth_only_profile);
            if (spec_.imu) {
                auto with_imu = visual;
                with_imu.push_back("imu");
                auto profile = make_profile("visual-imu", with_imu, true);
                profile.imu_hz = 100;
                caps.profiles.push_back(profile);
            }
        }
        return caps;
    }

    Result<void> start(const Profile& profile, const Id& epoch) override {
        std::lock_guard<std::mutex> lock(mu_);
        profile_ = profile;
        epoch_ = epoch;
        index_ = 0;
        imu_index_ = 0;
        captures_ = 0;
        cancel_ = false;
        clock_id_ = "sensor-" + spec_.source_id + "-" + epoch;
        return {};
    }

    Result<Observation> capture() override {
        std::unique_lock<std::mutex> lock(mu_);
        if (spec_.fault == Fault::BLOCK) {
            cv_.wait(lock, [&] { return cancel_; });
            return fail(Status::CANCELLED, "blocking mock capture cancelled");
        }
        if (spec_.fault == Fault::CAPTURE)
            return fail(Status::CAPTURE_FAILED, "mock capture failed");
        if (spec_.fault == Fault::DISCONNECT && captures_ > 0)
            return fail(Status::DISCONNECTED, "mock device disconnected");
        if (spec_.fault == Fault::EMPTY) {
            ++captures_;
            Observation empty;
            empty.time = now_time();
            return empty;
        }

        Observation observation;
        observation.source_index = index_;
        observation.time = now_time();
        observation.calibration = calibration();
        if (profile_.has("depth")) observation.planes["depth"] = make_depth();
        if (profile_.has("rgb")) observation.planes["rgb"] = make_rgb();
        if (profile_.has("ir")) observation.planes["ir"] = make_ir();
        if (profile_.has("points")) {
            if (spec_.locator == "fixture-plane" || spec_.locator == "fixture-plane-noisy")
                observation.planes["points"] = make_plane_points();
            else
                observation.planes["points"] = make_points(observation.planes.at("depth"));
        }
        ++index_;
        ++captures_;
        return observation;
    }

    std::optional<Id> imu_frame_id() const override {
        if (!spec_.imu) return std::nullopt;
        return spec_.source_id + "/imu";
    }

    Result<ImuSample> read_imu() override {
        std::unique_lock<std::mutex> lock(mu_);
        if (!spec_.imu) return fail(Status::UNSUPPORTED, "no IMU");
        if (cv_.wait_for(lock, std::chrono::milliseconds(10), [&] { return cancel_; }))
            return fail(Status::CANCELLED, "IMU read cancelled");
        ImuSample sample;
        sample.frame_id = spec_.source_id + "/imu";
        sample.time.capture = Instant{clock_id_, 1'000'000'000 + static_cast<int64_t>(imu_index_) * 10'000'000};
        sample.time.basis = TimeBasis::SENSOR;
        sample.time.received = host_now();
        sample.angular_velocity_rad_s = Vec3{0.01, 0.0, -0.02};
        sample.acceleration_m_s2 = Vec3{0.0, 0.0, 9.80665};
        ++imu_index_;
        return sample;
    }

    void cancel() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        cancel_ = true;
        cv_.notify_all();
    }

private:
    ObservationTime now_time() const {
        ObservationTime time;
        const int64_t base = spec_.fixture ? 1'250'000'000 : 1'000'000'000;
        time.capture = Instant{clock_id_, base + static_cast<int64_t>(index_) * 100'000'000};
        time.basis = TimeBasis::SENSOR;
        time.received = host_now();
        return time;
    }

    Calibration calibration() const {
        Calibration cal;
        if (spec_.fixture) {
            cal.calibration_id = "cal-a-1";
            CameraModel model;
            model.id = "k-d";
            model.frame_id = "a/depth";
            if (spec_.locator == "fixture-plane" || spec_.locator == "fixture-plane-noisy") {
                model.width = 3;
                model.height = 3;
                model.fx = model.fy = 16;
                model.cx = model.cy = 1;
            } else {
                model.width = 2;
                model.height = 1;
                model.fx = model.fy = 16;
                model.cx = model.cy = 0;
            }
            model.distortion = Distortion::NONE;
            cal.intrinsics.push_back(model);
            return cal;
        }
        cal.calibration_id = spec_.source_id + "-cal";
        const Id depth_frame = spec_.source_id + "/depth";
        CameraModel depth;
        depth.id = "k-depth";
        depth.frame_id = depth_frame;
        depth.width = kWidth;
        depth.height = kHeight;
        depth.fx = depth.fy = 32;
        depth.cx = 16;
        depth.cy = 12;
        depth.distortion = Distortion::NONE;
        cal.intrinsics.push_back(depth);
        if (spec_.rgb) {
            CameraModel rgb = depth;
            rgb.id = "k-rgb";
            rgb.frame_id = spec_.source_id + "/rgb";
            cal.intrinsics.push_back(rgb);
            RigidTransform ext;
            ext.from_frame = depth_frame;
            ext.to_frame = rgb.frame_id;
            ext.matrix = {1, 0, 0, 0.025, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            cal.extrinsics.push_back(ext);
        }
        if (spec_.imu) {
            RigidTransform ext;
            ext.from_frame = spec_.source_id + "/imu";
            ext.to_frame = depth_frame;
            ext.matrix = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0.01, 0, 0, 0, 1};
            cal.extrinsics.push_back(ext);
        }
        return cal;
    }

    Plane make_depth() const {
        Plane plane;
        if (spec_.fixture) {
            plane.frame_id = "a/depth";
            plane.format = PlaneFormat::DEPTH_F32_M;
            plane.shape = {1, 2};
            plane.data = std::vector<float>{1.0f, 1.25f};
            plane.valid_mask = std::vector<uint8_t>{1, 0};
            plane.intrinsics_id = "k-d";
            plane.alignment = Alignment::NATIVE;
            if (spec_.locator == "fixture-endpoint") {
                plane.ray_model = RayModel::ENDPOINT_ONLY;
            } else {
                plane.ray_model = RayModel::VERIFIED;
                plane.free_from_m = 0.25;
            }
            return plane;
        }
        // LIVE rule: RGB-capable devices with RGB texture alignment publish TO_RGB on
        // the RGB grid when RGB is streamed. IR-aligned devices (DEPTH_MAP_ALIGN_CAMERA)
        // stay on the mono/IR grid even if an RGB module exists.
        const bool align_rgb = profile_.has("rgb") && !spec_.ir_aligned_depth;
        plane.frame_id = align_rgb ? spec_.source_id + "/rgb" : spec_.source_id + "/depth";
        plane.format = PlaneFormat::DEPTH_F32_M;
        plane.shape = {kHeight, kWidth};
        plane.intrinsics_id = align_rgb ? "k-rgb" : "k-depth";
        if (align_rgb)
            plane.alignment = Alignment::TO_RGB;
        else if (spec_.ir_aligned_depth)
            plane.alignment = Alignment::TO_IR;
        else
            plane.alignment = Alignment::NATIVE;
        plane.ray_model = RayModel::VERIFIED;
        plane.free_from_m = 0.2;
        std::vector<float> data(kWidth * kHeight, 1.0f);
        std::vector<uint8_t> mask(kWidth * kHeight, 1);
        data[0] = 1.25f;
        mask[0] = 0;
        plane.data = std::move(data);
        plane.valid_mask = std::move(mask);
        return plane;
    }

    Plane make_rgb() const {
        Plane plane;
        plane.frame_id = spec_.source_id + "/rgb";
        plane.format = PlaneFormat::RGB8;
        plane.shape = {kHeight, kWidth, 3};
        plane.intrinsics_id = "k-rgb";
        std::vector<uint8_t> data(kWidth * kHeight * 3);
        for (uint32_t i = 0; i < kWidth * kHeight; ++i) {
            data[i * 3] = static_cast<uint8_t>(i % 255);
            data[i * 3 + 1] = 40;
            data[i * 3 + 2] = 80;
        }
        plane.data = std::move(data);
        return plane;
    }

    Plane make_ir() const {
        Plane plane;
        plane.frame_id = spec_.source_id + "/depth";
        plane.format = PlaneFormat::IR8;
        plane.shape = {kHeight, kWidth};
        // Distinctive remapped-IR pattern (not a flat fill) so MCP tests can tell
        // remapTexture apart from a depth visualization derived from Z.
        std::vector<uint8_t> data(kWidth * kHeight);
        for (uint32_t v = 0; v < kHeight; ++v) {
            for (uint32_t u = 0; u < kWidth; ++u) {
                data[static_cast<size_t>(v) * kWidth + u] =
                    static_cast<uint8_t>((u + 3 * v) % 200 + 20);
            }
        }
        plane.data = std::move(data);
        return plane;
    }

    Plane make_plane_points() const {
        // Known geometry in frame a/depth:
        // five samples on z=1 (perfect) or center raised by +0.05 m (noisy).
        // Perfect residual is 0; noisy best-fit residual is 0.02 (center +0.05 m).
        Plane plane;
        plane.frame_id = "a/depth";
        plane.format = PlaneFormat::XYZ_F32_M;
        const bool noisy = spec_.locator == "fixture-plane-noisy";
        const float center_z = noisy ? 1.05f : 1.0f;
        std::vector<float> xyz = {
            -0.1f, -0.1f, 1.0f,
             0.1f, -0.1f, 1.0f,
            -0.1f,  0.1f, 1.0f,
             0.1f,  0.1f, 1.0f,
             0.0f,  0.0f, center_z,
        };
        std::vector<uint8_t> valid(5, 1);
        plane.shape = {5, 3};
        plane.data = std::move(xyz);
        plane.valid_mask = std::move(valid);
        return plane;
    }

    Plane make_points(const Plane& depth) const {
        Plane plane;
        plane.frame_id = depth.frame_id;
        plane.format = PlaneFormat::XYZ_F32_M;
        const auto& z = std::get<std::vector<float>>(depth.data);
        const auto& mask = *depth.valid_mask;
        const auto cal = calibration();
        const CameraModel& model = cal.intrinsics.front();
        std::vector<float> xyz;
        std::vector<uint8_t> valid;
        for (uint32_t v = 0; v < depth.shape[0]; ++v) {
            for (uint32_t u = 0; u < depth.shape[1]; ++u) {
                const size_t i = static_cast<size_t>(v) * depth.shape[1] + u;
                if (!mask[i]) continue;
                const float Z = z[i];
                xyz.push_back(static_cast<float>((u - model.cx) * Z / model.fx));
                xyz.push_back(static_cast<float>((v - model.cy) * Z / model.fy));
                xyz.push_back(Z);
                valid.push_back(1);
            }
        }
        plane.shape = {static_cast<uint32_t>(valid.size()), 3};
        plane.data = std::move(xyz);
        plane.valid_mask = std::move(valid);
        return plane;
    }

    MockSpec spec_;
    Profile profile_;
    Id epoch_, clock_id_;
    uint64_t index_ = 0, imu_index_ = 0, captures_ = 0;
    bool cancel_ = false;
    std::mutex mu_;
    std::condition_variable cv_;
};

} // namespace

std::vector<SourceInfo> discover_mock() {
    std::vector<SourceInfo> out;
    for (const auto& item : catalog()) {
        if (item.fault != Fault::NONE) continue;
        out.push_back(SourceInfo{{SourceKind::MOCK, item.locator}, item.source_id, item.display});
    }
    return out;
}

Result<SourcePtr> open_mock(const std::string& locator) {
    const MockSpec* spec = find_spec(locator);
    if (!spec) return fail(Status::NOT_FOUND, "mock source was not found");
    return SourcePtr(std::make_unique<MockSource>(*spec));
}

} // namespace ainstec::spatial::providers

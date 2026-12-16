#include "providers.hpp"
#include "internal.hpp"

#include <Camera.h>

#include <cmath>
#include <cstring>
#include <mutex>

namespace ainstec::spatial::providers {
namespace {

std::mutex g_sdk_mu;
gen3d::Camera* g_sdk = nullptr;
int g_sdk_refs = 0;

gen3d::Camera* acquire_sdk() {
    std::lock_guard<std::mutex> lock(g_sdk_mu);
    if (!g_sdk) g_sdk = gen3d::CreateCamera(gen3d::CamType::CamPro);
    if (g_sdk) ++g_sdk_refs;
    return g_sdk;
}

void release_sdk() {
    std::lock_guard<std::mutex> lock(g_sdk_mu);
    if (g_sdk_refs > 0) --g_sdk_refs;
    if (g_sdk_refs == 0 && g_sdk) {
        gen3d::DestoryCamera(g_sdk);
        g_sdk = nullptr;
    }
}

Error sdk_error(const char* what, int code) {
    Error error(Status::CAPTURE_FAILED, std::string(what) + " failed");
    error.backend_code = std::to_string(code);
    return error;
}

class LiveSource final : public SensorSource {
public:
    LiveSource(gen3d::Camera* sdk, gen3d::CameraInfo info)
        : sdk_(sdk), info_(std::move(info)) {
        source_id_ = info_.serialNum.empty() ? info_.cameraName : info_.serialNum;
    }

    ~LiveSource() override {
        stop();
        release_sdk();
    }

    Result<void> open_device() {
        std::lock_guard<std::mutex> lock(mu_);
        const int opened = sdk_->Open(info_);
        if (opened != AC_OK) return sdk_error("Open", opened);
        // Software trigger is required by the vendor capture path. This adapter
        // does not change exposure, laser, or other imaging parameters.
        const int trigger = sdk_->SetValue(info_, "TriggerMode",
                                           static_cast<int>(gen3d::Camera_SoftTrigger));
        if (trigger != AC_OK) {
            sdk_->Close(info_);
            return sdk_error("SetValue(TriggerMode)", trigger);
        }
        opened_ = true;
        rgb_ok_ = info_.rgbStatus == 0;
        return load_calibration();
    }

    SourceKind kind() const noexcept override { return SourceKind::LIVE; }

    Capabilities capabilities() const override {
        Capabilities caps;
        caps.source_id = source_id_;
        caps.streams["rgb"] = rgb_ok_ ? Support::SUPPORTED : Support::UNSUPPORTED;
        caps.streams["depth"] = Support::SUPPORTED;
        caps.streams["points"] = Support::SUPPORTED;
        caps.streams["ir"] = Support::SUPPORTED;
        caps.streams["normals"] = Support::SUPPORTED;
        // No IMU API was found in the vendor headers used by this adapter.
        caps.streams["imu"] = Support::CAPABILITY_UNKNOWN;
        caps.imu.gyroscope = Support::CAPABILITY_UNKNOWN;
        caps.imu.accelerometer = Support::CAPABILITY_UNKNOWN;
        caps.imu.camera_time_sync = Support::CAPABILITY_UNKNOWN;
        caps.imu.camera_extrinsics = Support::CAPABILITY_UNKNOWN;

        auto add_profile = [&](const std::string& id, std::initializer_list<const char*> streams) {
            Profile profile;
            profile.profile_id = id;
            profile.modes = {Mode::MANUAL, Mode::CONTINUOUS};
            for (const char* name : streams) {
                PlaneSpec spec;
                if (std::string(name) == "rgb") spec.format = PlaneFormat::RGB8;
                else if (std::string(name) == "depth") spec.format = PlaneFormat::DEPTH_F32_M;
                else if (std::string(name) == "ir") spec.format = PlaneFormat::IR8;
                else if (std::string(name) == "points") spec.format = PlaneFormat::XYZ_F32_M;
                else spec.format = PlaneFormat::NORMAL_F32;
                profile.add(name, spec);
            }
            if (profile.has("depth"))
                profile.depth_alignment = info_.camParam.depthType == DEPTH_MAP_ALIGN_RGB
                                              ? Alignment::TO_RGB
                                              : Alignment::NATIVE;
            caps.profiles.push_back(profile);
        };
        add_profile("depth-points", {"depth", "points"});
        if (rgb_ok_) add_profile("rgbd", {"rgb", "depth", "points"});
        add_profile("all-visual", rgb_ok_ ? std::initializer_list<const char*>{"rgb", "depth", "points", "ir", "normals"}
                                          : std::initializer_list<const char*>{"depth", "points", "ir", "normals"});
        return caps;
    }

    Result<void> start(const Profile& profile, const Id& epoch) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!opened_) return fail(Status::INVALID_STATE, "live camera is not open");
        profile_ = profile;
        epoch_ = epoch;
        cancel_ = false;
        info_.outputSettings.sendPoint3D = profile.has("points");
        info_.outputSettings.sendDepthmap = profile.has("depth");
        info_.outputSettings.sendTexture = profile.has("rgb");
        info_.outputSettings.sendRemapTexture = profile.has("ir");
        info_.outputSettings.sendNormals = profile.has("normals");
        info_.outputSettings.sendPointUV = false;
        info_.outputSettings.sendTriangleIndices = false;
        info_.outputSettings.sendPointColor = false;
        return {};
    }

    Result<Observation> capture() override {
        std::lock_guard<std::mutex> lock(mu_);
        if (cancel_) return fail(Status::CANCELLED, "live capture cancelled");
        if (!opened_) return fail(Status::DISCONNECTED, "live camera is closed");
        gen3d::FrameData data;
        const int ret = sdk_->Capture(info_, data);
        if (cancel_) return fail(Status::CANCELLED, "live capture cancelled");
        if (ret != AC_OK) {
            Error error = sdk_error("Capture", ret);
            error.code = Status::DISCONNECTED;
            return error;
        }

        Observation observation;
        observation.source_index = data.frameInfo.frameIndex;
        observation.time.received = host_now();
        if (data.frameInfo.frameTimestamp > 0) {
            observation.time.capture = Instant{
                "vendor-clock:" + source_id_ + ":" + epoch_,
                static_cast<int64_t>(std::llround(data.frameInfo.frameTimestamp * 1e9))};
            observation.time.basis = TimeBasis::SENSOR;
        } else {
            observation.time.capture = observation.time.received;
            observation.time.basis = TimeBasis::HOST_ESTIMATE;
        }
        observation.calibration = calibration_;

        const bool aligned_rgb = info_.camParam.depthType == DEPTH_MAP_ALIGN_RGB;
        const Id depth_frame = source_id_ + (aligned_rgb ? "/rgb" : "/depth");
        const uint32_t depth_w = static_cast<uint32_t>(aligned_rgb ? info_.camParam.textureWidth
                                                                   : info_.camParam.irWidth);
        const uint32_t depth_h = static_cast<uint32_t>(aligned_rgb ? info_.camParam.textureHeight
                                                                   : info_.camParam.irHeight);
        const Alignment alignment = aligned_rgb ? Alignment::TO_RGB : Alignment::NATIVE;

        if (profile_.has("depth")) {
            if (!data.depthmap || data.depthmapSize < static_cast<size_t>(depth_w) * depth_h) {
                observation.invalid_streams.insert("depth");
            } else {
                std::vector<float> mm(data.depthmap, data.depthmap + static_cast<size_t>(depth_w) * depth_h);
                auto plane = depth_from_mm(depth_frame, depth_w, depth_h, std::move(mm), alignment,
                                           calibration_ ? std::optional<Id>("live-depth") : std::nullopt);
                observation.planes["depth"] = std::move(plane);
            }
        }
        if (profile_.has("points")) {
            if (!data.point3D || data.point3DSize < 3) {
                observation.invalid_streams.insert("points");
            } else {
                const size_t count = data.pointCount ? data.pointCount : data.point3DSize / 3;
                std::vector<float> mm(data.point3D, data.point3D + count * 3);
                observation.planes["points"] = points_from_mm(depth_frame, std::move(mm));
            }
        }
        if (profile_.has("rgb")) {
            const size_t need = static_cast<size_t>(info_.camParam.textureWidth) *
                                info_.camParam.textureHeight * 3;
            if (!data.texture || data.textureSize < need) {
                observation.invalid_streams.insert("rgb");
            } else {
                Plane plane;
                plane.frame_id = source_id_ + "/rgb";
                plane.format = PlaneFormat::RGB8;
                plane.shape = {static_cast<uint32_t>(info_.camParam.textureHeight),
                               static_cast<uint32_t>(info_.camParam.textureWidth), 3};
                plane.data = std::vector<uint8_t>(data.texture, data.texture + need);
                if (calibration_) plane.intrinsics_id = "live-rgb";
                observation.planes["rgb"] = std::move(plane);
            }
        }
        if (profile_.has("ir")) {
            const size_t need = static_cast<size_t>(info_.camParam.irWidth) * info_.camParam.irHeight;
            if (!data.remapTexture || data.remapTextureSize < need) {
                observation.invalid_streams.insert("ir");
            } else {
                Plane plane;
                plane.frame_id = source_id_ + "/depth";
                plane.format = PlaneFormat::IR8;
                plane.shape = {static_cast<uint32_t>(info_.camParam.irHeight),
                               static_cast<uint32_t>(info_.camParam.irWidth)};
                plane.data = std::vector<uint8_t>(data.remapTexture, data.remapTexture + need);
                observation.planes["ir"] = std::move(plane);
            }
        }
        if (profile_.has("normals")) {
            const size_t pixels = static_cast<size_t>(info_.camParam.irWidth) * info_.camParam.irHeight;
            if (!data.normals || data.normalsSize < pixels * 3) {
                observation.invalid_streams.insert("normals");
            } else {
                Plane plane;
                plane.frame_id = source_id_ + "/depth";
                plane.format = PlaneFormat::NORMAL_F32;
                plane.shape = {static_cast<uint32_t>(info_.camParam.irHeight),
                               static_cast<uint32_t>(info_.camParam.irWidth), 3};
                std::vector<float> values(data.normals, data.normals + pixels * 3);
                std::vector<uint8_t> mask(pixels, 0);
                for (size_t i = 0; i < pixels; ++i) {
                    if (std::isfinite(values[i * 3]) && std::isfinite(values[i * 3 + 1]) &&
                        std::isfinite(values[i * 3 + 2]))
                        mask[i] = 1;
                }
                plane.data = std::move(values);
                plane.valid_mask = std::move(mask);
                observation.planes["normals"] = std::move(plane);
            }
        }
        return observation;
    }

    void cancel() noexcept override { cancel_ = true; }

    void stop() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        if (opened_ && sdk_) {
            sdk_->Close(info_);
            opened_ = false;
        }
    }

private:
    Result<void> load_calibration() {
        Calibration cal;
        cal.calibration_id = source_id_ + "-live-cal";
        const bool aligned_rgb = info_.camParam.depthType == DEPTH_MAP_ALIGN_RGB;
        auto add = [&](gen3d::CAMERA_POSITION pos, const Id& id, const Id& frame, int w, int h) -> Result<void> {
            std::vector<double> k;
            const int ret = sdk_->Get3DCameraIntrinsic(info_, pos, k);
            if (ret != AC_OK || k.size() < 9) return sdk_error("Get3DCameraIntrinsic", ret);
            CameraModel model;
            model.id = id;
            model.frame_id = frame;
            model.width = static_cast<uint32_t>(w);
            model.height = static_cast<uint32_t>(h);
            model.fx = k[0];
            model.fy = k[4];
            model.cx = k[2];
            model.cy = k[5];
            model.distortion = Distortion::UNKNOWN;
            cal.intrinsics.push_back(model);
            return {};
        };
        auto depth = add(aligned_rgb ? gen3d::CAM_RGB : gen3d::CAM_LEFT, "live-depth",
                         source_id_ + (aligned_rgb ? "/rgb" : "/depth"),
                         aligned_rgb ? info_.camParam.textureWidth : info_.camParam.irWidth,
                         aligned_rgb ? info_.camParam.textureHeight : info_.camParam.irHeight);
        if (!depth) {
            calibration_.reset();
            return {};
        }
        if (rgb_ok_) {
            add(gen3d::CAM_RGB, "live-rgb", source_id_ + "/rgb", info_.camParam.textureWidth,
                info_.camParam.textureHeight);
            std::vector<double> matrix;
            if (sdk_->Get3DCameraExtrinsic(info_, gen3d::POINT_TO_CAM_RGB, matrix) == AC_OK &&
                matrix.size() >= 16) {
                RigidTransform transform;
                transform.from_frame = source_id_ + (aligned_rgb ? "/rgb" : "/depth");
                transform.to_frame = source_id_ + "/rgb";
                for (int i = 0; i < 16; ++i) transform.matrix[static_cast<size_t>(i)] = matrix[static_cast<size_t>(i)];
                transform.matrix[3] *= 0.001;
                transform.matrix[7] *= 0.001;
                transform.matrix[11] *= 0.001;
                cal.extrinsics.push_back(transform);
            }
        }
        calibration_ = std::move(cal);
        return {};
    }

    gen3d::Camera* sdk_;
    gen3d::CameraInfo info_;
    Id source_id_, epoch_;
    Profile profile_;
    std::optional<Calibration> calibration_;
    bool opened_ = false;
    bool rgb_ok_ = false;
    bool cancel_ = false;
    std::mutex mu_;
};

Result<std::vector<gen3d::CameraInfo>> discover_infos(uint32_t timeout_ms) {
    gen3d::Camera* sdk = acquire_sdk();
    if (!sdk) return fail(Status::CAPTURE_FAILED, "CreateCamera failed");
    std::vector<gen3d::CameraInfo> infos;
    const int ret = sdk->DiscoverCameras(infos, timeout_ms);
    release_sdk();
    if (ret != AC_OK && infos.empty()) {
        // An empty discovery is a successful scan with no device.
        if (ret != AC_OK) return std::vector<gen3d::CameraInfo>{};
    }
    return infos;
}

} // namespace

Result<std::vector<SourceInfo>> discover_live(uint32_t timeout_ms) {
    auto infos = discover_infos(timeout_ms);
    if (!infos) return infos.error();
    std::vector<SourceInfo> out;
    for (const auto& info : infos.value()) {
        const std::string locator = info.serialNum.empty() ? info.cameraName : info.serialNum;
        out.push_back(SourceInfo{{SourceKind::LIVE, locator}, locator, info.cameraName});
    }
    return out;
}

Result<SourcePtr> open_live(const std::string& serial) {
    auto infos = discover_infos(1000);
    if (!infos) return infos.error();
    for (auto info : infos.value()) {
        const std::string locator = info.serialNum.empty() ? info.cameraName : info.serialNum;
        if (locator != serial) continue;
        gen3d::Camera* sdk = acquire_sdk();
        if (!sdk) return fail(Status::CAPTURE_FAILED, "CreateCamera failed");
        auto source = std::make_unique<LiveSource>(sdk, info);
        auto opened = source->open_device();
        if (!opened) {
            return opened.error();
        }
        return SourcePtr(std::move(source));
    }
    return fail(Status::NOT_FOUND, "live camera was not found");
}

} // namespace ainstec::spatial::providers

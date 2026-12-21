#include "providers.hpp"
#include "internal.hpp"

#include <Camera.h>

#include <cmath>
#include <cstring>
#include <mutex>

namespace ainstec::spatial::providers {
namespace {

// LIVE adapter transplanted from the verified libainstecmono path
// (camsdk_c/src/ainstec_backend.cpp at e802942):
//   Open -> SetValue(TriggerMode=SoftTrigger)
//   each Capture() is one software-triggered grab
//   OutputSettings remapped every capture from the negotiated profile
//   vendor depth/points stay millimetres until depth_from_mm / points_from_mm
//   extrinsic translation is converted to metres at the SpatialFrame boundary
// Device stays open across Session stop/start; Close only runs on teardown.
// This adapter never changes exposure, laser power, or other imaging params.

std::mutex g_sdk_mu;
std::mutex g_discover_mu;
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

Error sdk_error(Status status, const char* what, int code) {
    Error error(status, std::string(what) + " failed");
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
        cancel_ = true;
        close_device();
        release_sdk();
    }

    Result<void> open_device() {
        std::lock_guard<std::mutex> lock(mu_);
        if (opened_) return {};
        try {
            // Exact verified bring-up order from ainstec_backend.cpp.
            const int opened = sdk_->Open(info_);
            if (opened != AC_OK) return sdk_error(Status::CAPTURE_FAILED, "Open", opened);
            const int trigger = sdk_->SetValue(info_, "TriggerMode",
                                               static_cast<int>(gen3d::Camera_SoftTrigger));
            if (trigger != AC_OK) {
                try { sdk_->Close(info_); } catch (...) {}
                return sdk_error(Status::CAPTURE_FAILED, "SetValue(TriggerMode)", trigger);
            }
        } catch (const std::exception& ex) {
            return fail(Status::CAPTURE_FAILED, std::string("Open threw: ") + ex.what());
        } catch (...) {
            return fail(Status::CAPTURE_FAILED, "Open threw an unknown exception");
        }
        opened_ = true;
        // rgbStatus is only valid after Open (libainstecmono architecture.md).
        rgb_ok_ = info_.rgbStatus == 0;
        if (rgb_ok_) request_rgb_aligned_depth_locked();
        else request_ir_aligned_depth_locked();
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
        // Vendor headers used here expose no IMU API.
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
            // libainstecmono architecture.md: DEPTH_MAP_ALIGN_CAMERA -> IR;
            // otherwise depth is on the RGB texture grid — but only label TO_RGB when
            // the device actually has an RGB module (rgb_ok_).
            if (profile.has("depth")) {
                if (info_.camParam.depthType == DEPTH_MAP_ALIGN_CAMERA)
                    profile.depth_alignment = Alignment::TO_IR;
                else if (rgb_ok_)
                    profile.depth_alignment = Alignment::TO_RGB;
                else
                    profile.depth_alignment = Alignment::NATIVE;
            }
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
        apply_output_settings_locked(profile_);
        return {};
    }

    Result<Observation> capture() override {
        std::lock_guard<std::mutex> lock(mu_);
        if (cancel_) return fail(Status::CANCELLED, "live capture cancelled");
        if (!opened_) return fail(Status::DISCONNECTED, "live camera is closed");

        // Remap outputs every grab, matching ainstec_backend capture().
        apply_output_settings_locked(profile_);

        gen3d::FrameData data;
        int ret = AC_OK;
        try {
            ret = sdk_->Capture(info_, data);
        } catch (const std::exception& ex) {
            return fail(Status::CAPTURE_FAILED, std::string("Capture threw: ") + ex.what());
        } catch (...) {
            return fail(Status::CAPTURE_FAILED, "Capture threw an unknown exception");
        }
        if (cancel_) return fail(Status::CANCELLED, "live capture cancelled");
        if (ret != AC_OK) return sdk_error(Status::CAPTURE_FAILED, "Capture", ret);
        // Re-read depthType so the depth size/alignment follow what the device
        // actually delivered (1 = texture/RGB alignment, textureWidth x textureHeight;
        // 2 = point cloud/IR alignment, irWidth x irHeight).
        refresh_depth_type_locked();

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

        // Size rule (architecture.md / ainstec_backend): CAMERA -> IR size; else texture size.
        // Label TO_RGB only when the camera has RGB and depth is not CAMERA-aligned.
        const bool align_camera = info_.camParam.depthType == DEPTH_MAP_ALIGN_CAMERA;
        const bool aligned_rgb = rgb_ok_ && !align_camera;
        const Id depth_frame = source_id_ + (aligned_rgb ? "/rgb" : "/depth");
        const uint32_t depth_w = static_cast<uint32_t>(
            align_camera ? info_.camParam.irWidth : info_.camParam.textureWidth);
        const uint32_t depth_h = static_cast<uint32_t>(
            align_camera ? info_.camParam.irHeight : info_.camParam.textureHeight);
        const Alignment alignment = aligned_rgb ? Alignment::TO_RGB
                                                : (align_camera ? Alignment::TO_IR : Alignment::NATIVE);

        if (profile_.has("depth")) {
            if (!data.depthmap || data.depthmapSize < static_cast<size_t>(depth_w) * depth_h) {
                observation.invalid_streams.insert("depth");
            } else {
                std::vector<float> mm(data.depthmap,
                                      data.depthmap + static_cast<size_t>(depth_w) * depth_h);
                auto plane = depth_from_mm(depth_frame, depth_w, depth_h, std::move(mm), alignment,
                                           calibration_ ? std::optional<Id>("live-depth")
                                                        : std::nullopt);
                observation.planes["depth"] = std::move(plane);
            }
        }
        if (profile_.has("points")) {
            if (!data.point3D || data.point3DSize < 3) {
                observation.invalid_streams.insert("points");
            } else {
                const size_t count = data.pointCount ? data.pointCount : data.point3DSize / 3;
                std::vector<float> mm(data.point3D, data.point3D + count * 3);
                // frameData.point3D is organised on the IR grid (irWidth * irHeight * 3)
                // whatever depthType is. Even when depthmap is RGB-aligned, point3D is
                // not an RGB-grid cloud, so it stays in the /depth frame.
                observation.planes["points"] = points_from_mm(source_id_ + "/depth", std::move(mm));
            }
        }
        if (profile_.has("rgb")) {
            const size_t need = static_cast<size_t>(info_.camParam.textureWidth) *
                                info_.camParam.textureHeight * 3;
            if (!rgb_ok_ || !data.texture || data.textureSize < need) {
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
            // remapTexture layout (Common.h + util.hpp save_ir with isRemapTexture):
            // each picture is irWidth*irHeight; for remap, perCount is forced to 2
            // (bright + normal). Order is left pictures first, then right when
            // reconstructionType != monocular: [L0, L1, (R0, R1)].
            // SDK does not label which of L0/L1 is bright vs normal; English comment
            // says "a bright and a normal picture", so L0 is treated as the first
            // left remapped IR. depthType=2 depthmap shares this same IR grid, so
            // L0 is pixel-aligned with Z. We publish L0 as the "ir" plane.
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
                if (calibration_) plane.intrinsics_id = "live-depth";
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
        // Verified ainstec_cam keeps the device open across pipeline stop/start.
        // Only cancel in-flight work here; Close happens in the destructor.
        cancel_ = true;
    }

private:
    void apply_output_settings_locked(const Profile& profile) {
        gen3d::OutputSettings os{};
        os.sendPoint3D = profile.has("points");
        os.sendDepthmap = profile.has("depth");
        os.sendTexture = profile.has("rgb");
        os.sendRemapTexture = profile.has("ir");
        os.sendNormals = profile.has("normals");
        os.sendPointUV = false;
        os.sendTriangleIndices = false;
        os.sendPointColor = false;
        info_.outputSettings = os;
    }

    // RGB cameras: ask the device for texture/RGB-aligned depth (Algo_DepthMapType = 1,
    // depthType = DEPTH_MAP_ALIGN_RGB) so frameData.depthmap is on the RGB grid and its
    // Z is already Z in the RGB coordinate system. The SDK default differs between
    // releases (1 or 2), so this is requested explicitly instead of assumed.
    // Failure is not fatal: depthType is re-read and the MCP falls back to
    // reprojecting IR-grid depth onto RGB.
    void request_rgb_aligned_depth_locked() noexcept {
        try {
            int32_t current = 0;
            const bool have_current =
                sdk_->GetValue(info_, gen3d::Algo_DepthMapType, current) == AC_OK;
            bool requested_ok = have_current && current == DEPTH_MAP_ALIGN_RGB;
            if (!requested_ok) {
                requested_ok = sdk_->SetValue(info_, gen3d::Algo_DepthMapType,
                                              static_cast<int32_t>(DEPTH_MAP_ALIGN_RGB)) == AC_OK;
            }
            int32_t applied = 0;
            if (sdk_->GetValue(info_, gen3d::Algo_DepthMapType, applied) == AC_OK) {
                if (applied == DEPTH_MAP_ALIGN_RGB || applied == DEPTH_MAP_ALIGN_CAMERA)
                    info_.camParam.depthType = applied;
            } else if (requested_ok) {
                // Read-back unavailable: trust a successful SetValue.
                info_.camParam.depthType = DEPTH_MAP_ALIGN_RGB;
            }
        } catch (...) {
            // Keep the depthType reported by the SDK.
        }
    }

    // No-RGB cameras: ask for point-cloud/IR-aligned depth (Algo_DepthMapType = 2,
    // depthType = DEPTH_MAP_ALIGN_CAMERA) so frameData.depthmap is irWidth x irHeight
    // and each value is Z of point3D on the remapped IR grid. Pair with remapTexture.
    void request_ir_aligned_depth_locked() noexcept {
        try {
            int32_t current = 0;
            const bool have_current =
                sdk_->GetValue(info_, gen3d::Algo_DepthMapType, current) == AC_OK;
            bool requested_ok = have_current && current == DEPTH_MAP_ALIGN_CAMERA;
            if (!requested_ok) {
                requested_ok = sdk_->SetValue(info_, gen3d::Algo_DepthMapType,
                                              static_cast<int32_t>(DEPTH_MAP_ALIGN_CAMERA)) == AC_OK;
            }
            int32_t applied = 0;
            if (sdk_->GetValue(info_, gen3d::Algo_DepthMapType, applied) == AC_OK) {
                if (applied == DEPTH_MAP_ALIGN_RGB || applied == DEPTH_MAP_ALIGN_CAMERA)
                    info_.camParam.depthType = applied;
            } else if (requested_ok) {
                info_.camParam.depthType = DEPTH_MAP_ALIGN_CAMERA;
            }
        } catch (...) {
            // Keep the depthType reported by the SDK.
        }
    }

    void refresh_depth_type_locked() noexcept {
        try {
            int32_t value = 0;
            if (sdk_->GetValue(info_, gen3d::Algo_DepthMapType, value) == AC_OK &&
                (value == DEPTH_MAP_ALIGN_RGB || value == DEPTH_MAP_ALIGN_CAMERA)) {
                info_.camParam.depthType = value;
            }
        } catch (...) {
        }
    }

    void close_device() noexcept {
        std::lock_guard<std::mutex> lock(mu_);
        if (!opened_ || !sdk_) return;
        try { sdk_->Close(info_); } catch (...) {}
        opened_ = false;
    }

    Result<void> load_calibration() {
        Calibration cal;
        cal.calibration_id = source_id_ + "-live-cal";
        // Same labeling as capture: TO_RGB only with an RGB module and non-CAMERA depthType.
        const bool align_camera = info_.camParam.depthType == DEPTH_MAP_ALIGN_CAMERA;
        const bool aligned_rgb = rgb_ok_ && !align_camera;
        auto add = [&](gen3d::CAMERA_POSITION pos, const Id& id, const Id& frame, int w,
                       int h) -> Result<void> {
            std::vector<double> k;
            const int ret = sdk_->Get3DCameraIntrinsic(info_, pos, k);
            if (ret != AC_OK || k.size() < 9)
                return sdk_error(Status::CAPTURE_FAILED, "Get3DCameraIntrinsic", ret);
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
        const int depth_w = align_camera ? info_.camParam.irWidth : info_.camParam.textureWidth;
        const int depth_h = align_camera ? info_.camParam.irHeight : info_.camParam.textureHeight;
        auto depth = add(aligned_rgb ? gen3d::CAM_RGB : gen3d::CAM_LEFT, "live-depth",
                         source_id_ + (aligned_rgb ? "/rgb" : "/depth"), depth_w, depth_h);
        if (!depth) {
            calibration_.reset();
            return {};
        }
        if (rgb_ok_) {
            auto rgb = add(gen3d::CAM_RGB, "live-rgb", source_id_ + "/rgb",
                           info_.camParam.textureWidth, info_.camParam.textureHeight);
            if (!rgb) {
                // Keep depth intrinsics; RGB remains optional.
            } else {
                std::vector<double> matrix;
                if (sdk_->Get3DCameraExtrinsic(info_, gen3d::POINT_TO_CAM_RGB, matrix) == AC_OK &&
                    matrix.size() >= 16) {
                    RigidTransform transform;
                    // POINT_TO_CAM_RGB is "point cloud -> RGB". The point cloud is the IR
                    // grid, so the source frame is /depth even if depthmap is RGB-aligned.
                    transform.from_frame = source_id_ + "/depth";
                    transform.to_frame = source_id_ + "/rgb";
                    for (int i = 0; i < 16; ++i)
                        transform.matrix[static_cast<size_t>(i)] = matrix[static_cast<size_t>(i)];
                    // Vendor extrinsic translation is millimetres (verified JSON contract).
                    transform.matrix[3] *= 0.001;
                    transform.matrix[7] *= 0.001;
                    transform.matrix[11] *= 0.001;
                    auto ok = validate_rigid(transform);
                    if (ok) cal.extrinsics.push_back(transform);
                }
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
    std::lock_guard<std::mutex> discover_lock(g_discover_mu);
    gen3d::Camera* sdk = acquire_sdk();
    if (!sdk) return fail(Status::CAPTURE_FAILED, "CreateCamera failed");
    std::vector<gen3d::CameraInfo> infos;
    int ret = AC_OK;
    try {
        ret = sdk->DiscoverCameras(infos, timeout_ms);
    } catch (const std::exception& ex) {
        release_sdk();
        return fail(Status::CAPTURE_FAILED, std::string("DiscoverCameras threw: ") + ex.what());
    } catch (...) {
        release_sdk();
        return fail(Status::CAPTURE_FAILED, "DiscoverCameras threw an unknown exception");
    }
    release_sdk();
    if (ret != AC_OK && infos.empty()) {
        // Empty discovery remains a successful scan with no device.
        return std::vector<gen3d::CameraInfo>{};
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
        if (!opened) return opened.error();
        return SourcePtr(std::move(source));
    }
    return fail(Status::NOT_FOUND, "live camera was not found");
}

} // namespace ainstec::spatial::providers

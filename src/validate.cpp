#include "internal.hpp"

#include <cmath>
#include <set>

namespace ainstec::spatial {
namespace {

size_t element_count(const std::vector<uint32_t>& shape) {
    size_t n = 1;
    for (uint32_t dim : shape) {
        if (dim == 0) return 0;
        n *= dim;
    }
    return n;
}

bool mask_ok(const std::vector<uint8_t>& mask, size_t count) {
    if (mask.size() != count) return false;
    for (uint8_t v : mask)
        if (v != 0 && v != 1) return false;
    return true;
}

Result<void> check_confidence(const Plane& plane, size_t count) {
    if (!plane.confidence) return {};
    if (plane.confidence->method.empty() || plane.confidence->values.size() != count)
        return fail(Status::INVALID_DATA, "confidence shape does not match the plane");
    for (float v : plane.confidence->values)
        if (!std::isfinite(v) || v < 0.f || v > 1.f)
            return fail(Status::INVALID_DATA, "confidence value is outside [0,1]");
    return {};
}

Result<Plane> validate_plane(const std::string& name, Plane plane,
                             const std::optional<Calibration>& calibration) {
    if (plane.frame_id.empty())
        return fail(Status::INVALID_DATA, name + " frame_id is empty");
    const size_t pixels = [&]() -> size_t {
        if (name == "points") {
            if (plane.shape.size() != 2 || plane.shape[1] != 3) return 0;
            return plane.shape[0];
        }
        if (name == "rgb" || name == "normals") {
            if (plane.shape.size() != 3 || plane.shape[2] != 3) return 0;
            return static_cast<size_t>(plane.shape[0]) * plane.shape[1];
        }
        if (plane.shape.size() != 2) return 0;
        return static_cast<size_t>(plane.shape[0]) * plane.shape[1];
    }();
    if (pixels == 0) return fail(Status::INVALID_DATA, name + " shape is invalid");

    const bool bytes = plane.format == PlaneFormat::RGB8 || plane.format == PlaneFormat::IR8;
    if (bytes != std::holds_alternative<std::vector<uint8_t>>(plane.data))
        return fail(Status::INVALID_DATA, name + " buffer type does not match the format");

    size_t scalars = pixels;
    if (name == "rgb" || name == "points" || name == "normals") scalars *= 3;
    if (bytes) {
        if (std::get<std::vector<uint8_t>>(plane.data).size() != scalars)
            return fail(Status::INVALID_DATA, name + " buffer length is invalid");
    } else if (std::get<std::vector<float>>(plane.data).size() != scalars) {
        return fail(Status::INVALID_DATA, name + " buffer length is invalid");
    }

    if (name == "depth" || name == "points" || name == "normals") {
        if (!plane.valid_mask || !mask_ok(*plane.valid_mask, pixels))
            return fail(Status::INVALID_DATA, name + " requires a 0/1 validity mask");
    } else if (plane.valid_mask && !mask_ok(*plane.valid_mask, pixels)) {
        return fail(Status::INVALID_DATA, name + " validity mask is invalid");
    }

    auto confidence = check_confidence(plane, pixels);
    if (!confidence) return confidence.error();

    if (name == "depth") {
        if (plane.format != PlaneFormat::DEPTH_F32_M || !plane.alignment || !plane.ray_model)
            return fail(Status::INVALID_DATA, "depth plane is missing format, alignment or ray model");
        if (*plane.ray_model == RayModel::VERIFIED) {
            if (!plane.free_from_m || !finite(*plane.free_from_m) || *plane.free_from_m < 0)
                return fail(Status::INVALID_DATA, "verified depth requires a finite free_from_m");
        } else if (plane.free_from_m) {
            return fail(Status::INVALID_DATA, "endpoint-only depth must not carry free_from_m");
        }
        const auto& data = std::get<std::vector<float>>(plane.data);
        for (size_t i = 0; i < pixels; ++i) {
            if ((*plane.valid_mask)[i] && (!std::isfinite(data[i]) || data[i] <= 0.f))
                return fail(Status::INVALID_DATA, "valid depth sample is not a positive finite Z");
        }
    } else if (name == "points") {
        if (plane.format != PlaneFormat::XYZ_F32_M)
            return fail(Status::INVALID_DATA, "points format must be XYZ_F32_M");
        const auto& data = std::get<std::vector<float>>(plane.data);
        for (size_t i = 0; i < pixels; ++i) {
            if (!(*plane.valid_mask)[i]) continue;
            if (!std::isfinite(data[i * 3]) || !std::isfinite(data[i * 3 + 1]) ||
                !std::isfinite(data[i * 3 + 2]))
                return fail(Status::INVALID_DATA, "valid point is not finite");
        }
    } else if (name == "rgb" && plane.format != PlaneFormat::RGB8) {
        return fail(Status::INVALID_DATA, "rgb format must be RGB8");
    } else if (name == "ir" && plane.format != PlaneFormat::IR8) {
        return fail(Status::INVALID_DATA, "ir format must be IR8");
    } else if (name == "normals" && plane.format != PlaneFormat::NORMAL_F32) {
        return fail(Status::INVALID_DATA, "normals format must be NORMAL_F32");
    }

    if (plane.intrinsics_id) {
        if (!calibration)
            return fail(Status::INVALID_DATA, name + " references intrinsics without calibration");
        const CameraModel* model = nullptr;
        for (const auto& item : calibration->intrinsics)
            if (item.id == *plane.intrinsics_id) model = &item;
        if (!model || model->frame_id != plane.frame_id)
            return fail(Status::INVALID_DATA, name + " intrinsics do not match the plane frame");
        if (name != "points") {
            const uint32_t height = plane.shape[0];
            const uint32_t width = plane.shape[1];
            if (model->width != width || model->height != height)
                return fail(Status::INVALID_DATA, name + " intrinsics size does not match the plane");
        }
    }
    return plane;
}

Result<void> validate_calibration(const Calibration& calibration) {
    if (calibration.calibration_id.empty())
        return fail(Status::INVALID_DATA, "calibration_id is empty");
    std::set<Id> ids;
    for (const auto& model : calibration.intrinsics) {
        if (model.id.empty() || model.frame_id.empty() || model.width == 0 || model.height == 0)
            return fail(Status::INVALID_DATA, "camera model identity or size is invalid");
        if (!ids.insert(model.id).second)
            return fail(Status::INVALID_DATA, "duplicate intrinsics id");
        if (!finite(model.fx) || !finite(model.fy) || model.fx <= 0 || model.fy <= 0 ||
            !finite(model.cx) || !finite(model.cy))
            return fail(Status::INVALID_DATA, "camera intrinsics are not finite and positive");
        if (model.distortion == Distortion::BROWN_5) {
            if (!model.coefficients) return fail(Status::INVALID_DATA, "BROWN_5 requires coefficients");
            for (double v : *model.coefficients)
                if (!finite(v)) return fail(Status::INVALID_DATA, "distortion coefficient is not finite");
        } else if (model.coefficients) {
            return fail(Status::INVALID_DATA, "only BROWN_5 may carry distortion coefficients");
        }
    }
    for (const auto& item : calibration.extrinsics) {
        auto ok = validate_rigid(item);
        if (!ok) return fail(Status::INVALID_DATA, ok.error().message);
    }
    return {};
}

Support stream_support(const Capabilities& capabilities, const std::string& name) {
    auto it = capabilities.streams.find(name);
    return it == capabilities.streams.end() ? Support::CAPABILITY_UNKNOWN : it->second;
}

} // namespace

Result<std::shared_ptr<const FrameData>> publish_observation(
    Observation observation, const Capabilities& capabilities, const Profile& profile,
    SourceKind kind, const Id& source_id, const Id& epoch, uint64_t sequence, const ImuLink& imu) {
    if (observation.time.capture.clock_id.empty() || observation.time.received.clock_id.empty())
        return fail(Status::INVALID_DATA, "observation clocks are incomplete");
    if (observation.calibration) {
        auto ok = validate_calibration(*observation.calibration);
        if (!ok) return ok.error();
    }

    auto frame = std::make_shared<FrameData>();
    frame->snapshot_id = new_id("snap");
    frame->source_id = source_id;
    frame->source_kind = kind;
    frame->stream_epoch = epoch;
    frame->sequence = sequence;
    frame->source_index = observation.source_index;
    frame->profile_id = profile.profile_id;
    frame->time = observation.time;
    frame->calibration = observation.calibration;
    frame->imu = imu;
    frame->quality.flags = observation.flags;

    bool any_present = false;
    bool any_invalid = false;
    bool incomplete = false;
    for (const char* name : visual_streams()) {
        Slot slot;
        const Support support = stream_support(capabilities, name);
        if (!profile.has(name)) {
            if (support == Support::UNSUPPORTED) slot.state = Status::UNSUPPORTED;
            else if (support == Support::CAPABILITY_UNKNOWN) slot.state = Status::CAPABILITY_UNKNOWN;
            else slot.state = Status::STREAM_DISABLED;
            frame->streams[name] = slot;
            continue;
        }
        if (observation.invalid_streams.count(name)) {
            slot.state = Status::INVALID_DATA;
            any_invalid = true;
            incomplete = true;
            frame->streams[name] = slot;
            continue;
        }
        auto found = observation.planes.find(name);
        if (found == observation.planes.end()) {
            slot.state = Status::DATA_MISSING;
            incomplete = true;
            frame->streams[name] = slot;
            continue;
        }
        auto plane = validate_plane(name, found->second, observation.calibration);
        if (!plane) {
            slot.state = Status::INVALID_DATA;
            any_invalid = true;
            incomplete = true;
            frame->streams[name] = slot;
            continue;
        }
        slot.state = Status::OK;
        slot.value = std::make_shared<const Plane>(std::move(plane.value()));
        any_present = true;
        if (std::string(name) == "depth") {
            const auto& mask = *slot.value->valid_mask;
            frame->quality.depth_count = mask.size();
            uint64_t valid = 0;
            for (uint8_t bit : mask) valid += bit;
            frame->quality.depth_valid = valid;
            if (valid == 0) frame->quality.flags.push_back("NO_VALID_DEPTH");
        }
        frame->streams[name] = std::move(slot);
    }

    if (!any_present)
        return fail(any_invalid ? Status::INVALID_DATA : Status::EMPTY_FRAME,
                    any_invalid ? "no visual plane could be constructed"
                                : "observation contains no visual payload");

    if (incomplete) frame->quality.flags.push_back("INCOMPLETE");
    if (observation.time.basis == TimeBasis::HOST_ESTIMATE)
        frame->quality.flags.push_back("HOST_ESTIMATED");
    if (!observation.calibration) frame->quality.flags.push_back("CALIBRATION_UNAVAILABLE");

    std::set<std::string> unique;
    std::vector<std::string> flags;
    for (auto& flag : frame->quality.flags)
        if (unique.insert(flag).second) flags.push_back(std::move(flag));
    frame->quality.flags = std::move(flags);
    return std::shared_ptr<const FrameData>(frame);
}

} // namespace ainstec::spatial

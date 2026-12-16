#include "internal.hpp"

namespace ainstec::spatial {
namespace {

const FrameData& require(const std::shared_ptr<const FrameData>& data) {
    return *data;
}

} // namespace

SpatialFrame::SpatialFrame(std::shared_ptr<const FrameData> data) : data_(std::move(data)) {}

Version SpatialFrame::schema_version() const { return require(data_).schema_version; }
const Id& SpatialFrame::snapshot_id() const { return require(data_).snapshot_id; }
const Id& SpatialFrame::source_id() const { return require(data_).source_id; }
SourceKind SpatialFrame::source_kind() const { return require(data_).source_kind; }
const Id& SpatialFrame::stream_epoch() const { return require(data_).stream_epoch; }
uint64_t SpatialFrame::sequence() const { return require(data_).sequence; }
std::optional<uint64_t> SpatialFrame::source_index() const { return require(data_).source_index; }
const Id& SpatialFrame::profile_id() const { return require(data_).profile_id; }
const ObservationTime& SpatialFrame::time() const { return require(data_).time; }
const ImuLink& SpatialFrame::imu() const { return require(data_).imu; }
const FrameQuality& SpatialFrame::quality() const { return require(data_).quality; }

const Slot& SpatialFrame::slot(const std::string& name) const {
    return require(data_).streams.at(name);
}

Result<PlaneView> SpatialFrame::plane(const char* name) const {
    if (!data_) return fail(Status::INVALID_STATE, "frame is empty");
    const auto& slot = require(data_).streams.at(name);
    if (slot.state != Status::OK || !slot.value)
        return fail(slot.state, std::string(name) + " is not present on this snapshot");
    return slot.value;
}

Result<PlaneView> SpatialFrame::get_rgb() const { return plane("rgb"); }
Result<PlaneView> SpatialFrame::get_depth() const { return plane("depth"); }
Result<PlaneView> SpatialFrame::get_pointcloud() const { return plane("points"); }
Result<PlaneView> SpatialFrame::get_ir() const { return plane("ir"); }
Result<PlaneView> SpatialFrame::get_normals() const { return plane("normals"); }

Result<Calibration> SpatialFrame::get_calibration() const {
    if (!data_) return fail(Status::INVALID_STATE, "frame is empty");
    if (!data_->calibration)
        return fail(Status::CALIBRATION_UNAVAILABLE, "snapshot has no calibration");
    return *data_->calibration;
}

Result<RigidTransform> SpatialFrame::get_coordinate_transform(
    const Id& from_frame, const Id& to_frame,
    const std::optional<TransformContext>& context) const {
    if (!data_) return fail(Status::INVALID_STATE, "frame is empty");
    return lookup_transform(*this, from_frame, to_frame, context);
}

} // namespace ainstec::spatial

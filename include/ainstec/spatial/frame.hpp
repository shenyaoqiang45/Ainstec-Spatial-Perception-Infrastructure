#pragma once

#include "types.hpp"

namespace ainstec::spatial {

struct FrameData;

// Immutable observation. Queries never trigger capture or advance a reader.
class SpatialFrame {
public:
    SpatialFrame() = default;
    explicit SpatialFrame(std::shared_ptr<const FrameData> data);

    bool valid() const noexcept { return static_cast<bool>(data_); }

    Version schema_version() const;
    const Id& snapshot_id() const;
    const Id& source_id() const;
    SourceKind source_kind() const;
    const Id& stream_epoch() const;
    uint64_t sequence() const;
    std::optional<uint64_t> source_index() const;
    const Id& profile_id() const;
    const ObservationTime& time() const;
    const ImuLink& imu() const;
    const FrameQuality& quality() const;
    const Slot& slot(const std::string& name) const;

    Result<PlaneView> get_rgb() const;
    Result<PlaneView> get_depth() const;
    Result<PlaneView> get_pointcloud() const;
    Result<PlaneView> get_ir() const;
    Result<PlaneView> get_normals() const;
    Result<Calibration> get_calibration() const;
    Result<RigidTransform> get_coordinate_transform(
        const Id& from_frame, const Id& to_frame,
        const std::optional<TransformContext>& context = std::nullopt) const;

private:
    Result<PlaneView> plane(const char* name) const;
    std::shared_ptr<const FrameData> data_;
};

} // namespace ainstec::spatial

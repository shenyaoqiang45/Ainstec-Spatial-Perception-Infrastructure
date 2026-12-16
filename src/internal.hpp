#pragma once

#include <ainstec/spatial/geometry.hpp>
#include <ainstec/spatial/session.hpp>
#include <ainstec/spatial/source.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

namespace ainstec::spatial {

struct FrameData {
    Version schema_version{1, 0};
    Id snapshot_id;
    Id source_id;
    SourceKind source_kind = SourceKind::MOCK;
    Id stream_epoch;
    uint64_t sequence = 0;
    std::optional<uint64_t> source_index;
    Id profile_id;
    ObservationTime time;
    std::optional<Calibration> calibration;
    std::map<std::string, Slot> streams;
    ImuLink imu;
    FrameQuality quality;
};

Error fail(Status code, std::string message);
Error with_ids(Error error, const Id& source_id, const Id& epoch = {}, const Id& snapshot = {});
Id new_id(const char* prefix);
bool finite(double value);
Result<void> validate_rigid(const RigidTransform& transform);
Result<RigidTransform> invert_rigid(const RigidTransform& transform);
RigidTransform multiply(const RigidTransform& left, const RigidTransform& right);
Result<RigidTransform> lookup_transform(const SpatialFrame& frame, const Id& from_frame,
                                        const Id& to_frame,
                                        const std::optional<TransformContext>& context);
Result<std::shared_ptr<const FrameData>> publish_observation(
    Observation observation, const Capabilities& capabilities, const Profile& profile,
    SourceKind kind, const Id& source_id, const Id& epoch, uint64_t sequence,
    const ImuLink& imu);

const std::vector<const char*>& visual_streams();

} // namespace ainstec::spatial

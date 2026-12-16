#pragma once

#include "types.hpp"

#include <set>

namespace ainstec::spatial {

// L1 hands over ownership of a single observation, already in SI units.
// L2 fills in source identity, sequence, slots and quality before publishing.
struct Observation {
    std::optional<uint64_t> source_index;
    ObservationTime time;
    std::optional<Calibration> calibration;
    std::map<std::string, Plane> planes;
    std::set<std::string> invalid_streams;
    std::vector<std::string> flags;
};

class SensorSource {
public:
    virtual ~SensorSource() = default;
    virtual SourceKind kind() const noexcept = 0;
    virtual Capabilities capabilities() const = 0;
    virtual Result<void> start(const Profile& profile, const Id& stream_epoch) = 0;
    // One serialized capture worker. Errors (including EOF) are delivered,
    // not interpreted as a missing frame.
    virtual Result<Observation> capture() = 0;

    // If enabled, read_imu runs independently at Profile::imu_hz.
    virtual std::optional<Id> imu_frame_id() const { return std::nullopt; }
    virtual Result<ImuSample> read_imu() {
        return Error{Status::UNSUPPORTED, "no IMU stream"};
    }

    // cancel may run concurrently with capture/read_imu. stop runs after join.
    virtual void cancel() noexcept {}
    virtual void stop() noexcept {}
};

using SourcePtr = std::unique_ptr<SensorSource>;

// L1 conversion helpers. The input is always the old manufacturer's millimetres.
Plane depth_from_mm(Id frame_id, uint32_t width, uint32_t height,
                    std::vector<float> mm, Alignment alignment,
                    std::optional<Id> intrinsics_id = std::nullopt);
Plane points_from_mm(Id frame_id, std::vector<float> xyz_mm);

} // namespace ainstec::spatial

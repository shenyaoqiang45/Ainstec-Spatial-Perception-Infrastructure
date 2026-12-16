#pragma once

#include "result.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

namespace ainstec::spatial {

using Id = std::string;
using Vec3 = std::array<double, 3>;
using Matrix4 = std::array<double, 16>;

struct Version {
    uint16_t major = 1, minor = 0;
};

enum class SourceKind { LIVE, MOCK, PLAYBACK };
enum class Mode { MANUAL, CONTINUOUS };
enum class Support { SUPPORTED, UNSUPPORTED, CAPABILITY_UNKNOWN };
enum class SessionState { OPEN, RUNNING, STOPPED, ENDED, FAILED, CLOSED };
enum class TimeBasis { SENSOR, HOST_ESTIMATE, RECORDED };
enum class PlaneFormat { RGB8, DEPTH_F32_M, XYZ_F32_M, IR8, NORMAL_F32 };
enum class Alignment { NATIVE, TO_RGB, TO_IR };
enum class RayModel { VERIFIED, ENDPOINT_ONLY };
enum class Distortion { NONE, BROWN_5, UNKNOWN };
enum class ImuState { ENABLED, UNSUPPORTED, CAPABILITY_UNKNOWN, STREAM_DISABLED };

struct Instant {
    Id clock_id;
    int64_t value_ns = 0;
};

struct ClockProjection {
    Instant at;
    Id mapping_id;
    uint64_t error_bound_ns = 0;
};

struct ObservationTime {
    Instant capture;
    TimeBasis basis = TimeBasis::SENSOR;
    Instant received;
    std::optional<ClockProjection> aligned;
};

// The host clock is local to this process. It is not UTC.
Instant host_now();
Result<Instant> project_time(const ObservationTime&, const Id& clock_id,
                             uint64_t max_error_ns);

struct CameraModel {
    Id id, frame_id;
    uint32_t width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    Distortion distortion = Distortion::UNKNOWN;
    std::optional<std::array<double, 5>> coefficients;
};

struct RigidTransform {
    Id from_frame, to_frame;
    // Row-major, acting on column vectors. Translation in metres.
    Matrix4 matrix{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
};

struct Calibration {
    Id calibration_id;
    std::vector<CameraModel> intrinsics;
    std::vector<RigidTransform> extrinsics;
};

struct TimeWindow {
    Instant begin, end;
};

struct TransformEdge {
    RigidTransform transform;
    std::optional<TimeWindow> validity; // absent only for explicitly static edges
};

struct TransformContext {
    Id context_id;
    std::vector<TransformEdge> edges;
    uint64_t max_error_ns = 0;
};

struct Confidence {
    Id method;
    std::vector<float> values;
};

struct Plane {
    Id frame_id;
    PlaneFormat format = PlaneFormat::DEPTH_F32_M;
    std::vector<uint32_t> shape;
    std::variant<std::vector<uint8_t>, std::vector<float>> data;
    std::optional<std::vector<uint8_t>> valid_mask;
    std::optional<Confidence> confidence;
    std::optional<Id> intrinsics_id;
    std::optional<Alignment> alignment;
    std::optional<RayModel> ray_model;
    std::optional<double> free_from_m;
};

using PlaneView = std::shared_ptr<const Plane>;

// OK is the only state with a payload (PRESENT in the wire schema).
struct Slot {
    Status state = Status::CAPABILITY_UNKNOWN;
    PlaneView value;
};

struct ImuLink {
    ImuState state = ImuState::CAPABILITY_UNKNOWN;
    std::optional<Id> frame_id;
};

struct ImuSample {
    Id source_id, stream_epoch;
    uint64_t imu_sequence = 0;
    Id frame_id;
    ObservationTime time;
    std::optional<Vec3> angular_velocity_rad_s;
    std::optional<Vec3> acceleration_m_s2;
};

struct FrameQuality {
    std::vector<std::string> flags;
    std::optional<uint64_t> depth_count, depth_valid;
};

struct SourceRef {
    SourceKind kind;
    std::string locator;
};

struct SourceInfo {
    SourceRef source;
    Id source_id;
    std::string display_name;
};

struct PlaneSpec {
    PlaneFormat format;
    bool derived = false;
    std::vector<uint32_t> shape; // empty for variable size
};

struct Profile {
    Id profile_id;
    std::vector<std::string> streams;
    std::vector<Mode> modes{Mode::MANUAL, Mode::CONTINUOUS};
    std::map<std::string, PlaneSpec> planes;
    std::optional<Alignment> depth_alignment;
    double imu_hz = 0;

    bool has(const std::string& name) const;
    void add(const std::string& name, PlaneSpec plane);
};

struct ImuCapabilities {
    Support gyroscope = Support::UNSUPPORTED;
    Support accelerometer = Support::UNSUPPORTED;
    Support camera_time_sync = Support::UNSUPPORTED;
    Support camera_extrinsics = Support::UNSUPPORTED;
};

struct Features {
    Support scene_geometry = Support::UNSUPPORTED;
    Support free_space = Support::UNSUPPORTED;
    Support local_map = Support::UNSUPPORTED;
};

struct Capabilities {
    Id source_id;
    Version api_version, schema_version;
    Id build_id;
    std::map<std::string, Support> streams{
        {"rgb", Support::UNSUPPORTED}, {"depth", Support::UNSUPPORTED},
        {"points", Support::UNSUPPORTED}, {"ir", Support::UNSUPPORTED},
        {"normals", Support::UNSUPPORTED}, {"imu", Support::UNSUPPORTED}};
    ImuCapabilities imu;
    Features features;
    std::vector<Profile> profiles;
};

struct StreamConfig {
    Id profile_id;
    Mode mode = Mode::MANUAL;
    std::optional<double> target_hz;
};

struct StreamInfo {
    Id source_id, stream_epoch;
    Profile profile;
    Mode mode;
};

struct Health {
    SessionState state = SessionState::OPEN;
    Id source_id;
    std::optional<Id> stream_epoch;
    uint64_t published_frames = 0, capture_failures = 0, empty_frames = 0;
    std::optional<uint64_t> source_drops;
    uint64_t reader_drops = 0;
    std::optional<Instant> last_success;
    std::optional<Error> last_error;
};

} // namespace ainstec::spatial

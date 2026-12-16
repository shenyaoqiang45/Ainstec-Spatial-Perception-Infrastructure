#pragma once

#include "frame.hpp"

#include <functional>

namespace ainstec::spatial {

template<class T>
struct Delivery {
    T item;
    uint64_t dropped_before = 0;
};

class FrameReader {
public:
    FrameReader() = default;
    explicit FrameReader(std::shared_ptr<void> impl);
    Result<Delivery<SpatialFrame>> next(uint32_t timeout_ms);
    void close();
    bool open() const noexcept;

private:
    std::shared_ptr<void> impl_;
};

class ImuReader {
public:
    ImuReader() = default;
    explicit ImuReader(std::shared_ptr<void> impl);
    Result<Delivery<ImuSample>> next(uint32_t timeout_ms);
    void close();
    bool open() const noexcept;

private:
    std::shared_ptr<void> impl_;
};

class Session {
public:
    Session() = default;
    explicit Session(std::shared_ptr<void> impl);
    ~Session();
    Session(Session&&) noexcept;
    Session& operator=(Session&&) noexcept;
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

    bool valid() const noexcept { return static_cast<bool>(impl_); }

    Capabilities get_capabilities() const;
    Result<StreamInfo> start(const StreamConfig& config);
    Result<void> stop();
    Result<void> close();

    Result<SpatialFrame> capture(uint32_t timeout_ms);
    Result<SpatialFrame> get_latest_frame(std::optional<uint32_t> max_age_ms = std::nullopt) const;
    Result<FrameReader> subscribe_frames(uint32_t capacity = 2);
    Result<ImuReader> subscribe_imu(uint32_t capacity);
    Result<std::vector<ImuSample>> get_imu_samples(const Instant& begin, const Instant& end,
                                                   uint64_t max_error_ns) const;
    Health get_health() const;

private:
    std::shared_ptr<void> impl_;
};

Result<std::vector<SourceInfo>> discover_sources(SourceKind kind, uint32_t timeout_ms);
Result<Session> open_session(const SourceRef& source, Version api_version = {});

// Offline .acam v1 writer. Payload millimetre units stay on disk.
class AcamRecorder {
public:
    AcamRecorder();
    ~AcamRecorder();
    AcamRecorder(AcamRecorder&&) noexcept;
    AcamRecorder& operator=(AcamRecorder&&) noexcept;
    AcamRecorder(const AcamRecorder&) = delete;
    AcamRecorder& operator=(const AcamRecorder&) = delete;

    Result<void> open(const std::string& path, const Id& source_id,
                      const std::optional<Calibration>& calibration);
    Result<void> append(const SpatialFrame& frame);
    Result<void> close();

private:
    std::shared_ptr<void> impl_;
};

const char* sdk_build_id() noexcept;
Version sdk_api_version() noexcept;
Version sdk_schema_version() noexcept;

} // namespace ainstec::spatial

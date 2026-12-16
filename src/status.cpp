#include "internal.hpp"

#include <atomic>
#include <cmath>
#include <sstream>

namespace ainstec::spatial {

const char* status_name(Status status) noexcept {
    switch (status) {
    case Status::OK: return "OK";
    case Status::NOT_FOUND: return "NOT_FOUND";
    case Status::INVALID_ARGUMENT: return "INVALID_ARGUMENT";
    case Status::INVALID_STATE: return "INVALID_STATE";
    case Status::BUSY: return "BUSY";
    case Status::VERSION_MISMATCH: return "VERSION_MISMATCH";
    case Status::RESOURCE_EXHAUSTED: return "RESOURCE_EXHAUSTED";
    case Status::UNSUPPORTED: return "UNSUPPORTED";
    case Status::CAPABILITY_UNKNOWN: return "CAPABILITY_UNKNOWN";
    case Status::STREAM_DISABLED: return "STREAM_DISABLED";
    case Status::DATA_MISSING: return "DATA_MISSING";
    case Status::INVALID_DATA: return "INVALID_DATA";
    case Status::EMPTY_FRAME: return "EMPTY_FRAME";
    case Status::NO_VALID_DATA: return "NO_VALID_DATA";
    case Status::NOT_READY: return "NOT_READY";
    case Status::TIMEOUT: return "TIMEOUT";
    case Status::CANCELLED: return "CANCELLED";
    case Status::CAPTURE_FAILED: return "CAPTURE_FAILED";
    case Status::DISCONNECTED: return "DISCONNECTED";
    case Status::END_OF_STREAM: return "END_OF_STREAM";
    case Status::HISTORY_LOST: return "HISTORY_LOST";
    case Status::STALE_FRAME: return "STALE_FRAME";
    case Status::CALIBRATION_UNAVAILABLE: return "CALIBRATION_UNAVAILABLE";
    case Status::TRANSFORM_UNAVAILABLE: return "TRANSFORM_UNAVAILABLE";
    case Status::UNSYNCHRONIZED: return "UNSYNCHRONIZED";
    }
    return "UNKNOWN";
}

Error fail(Status code, std::string message) {
    return Error(code, std::move(message));
}

Error with_ids(Error error, const Id& source_id, const Id& epoch, const Id& snapshot) {
    error.source_id = source_id;
    error.stream_epoch = epoch;
    error.snapshot_id = snapshot;
    return error;
}

Id new_id(const char* prefix) {
    static std::atomic<uint64_t> counter{1};
    const auto n = counter.fetch_add(1);
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    std::ostringstream out;
    out << prefix << '-' << std::hex << now << '-' << n;
    return out.str();
}

bool finite(double value) { return std::isfinite(value); }

bool Profile::has(const std::string& name) const {
    for (const auto& stream : streams)
        if (stream == name) return true;
    return false;
}

void Profile::add(const std::string& name, PlaneSpec plane) {
    streams.push_back(name);
    planes.emplace(name, std::move(plane));
}

const char* sdk_build_id() noexcept { return "ainstec-spatial-1.0.0"; }
Version sdk_api_version() noexcept { return Version{1, 0}; }
Version sdk_schema_version() noexcept { return Version{1, 0}; }

const std::vector<const char*>& visual_streams() {
    static const std::vector<const char*> names{"rgb", "depth", "points", "ir", "normals"};
    return names;
}

} // namespace ainstec::spatial

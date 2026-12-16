#include "internal.hpp"

#include <cmath>

namespace ainstec::spatial {
namespace {

const Id& host_clock_id() {
    static const Id id = "host-monotonic";
    return id;
}

} // namespace

Instant host_now() {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
    return Instant{host_clock_id(), static_cast<int64_t>(ns)};
}

Result<Instant> project_time(const ObservationTime& time, const Id& clock_id,
                             uint64_t max_error_ns) {
    if (clock_id.empty())
        return fail(Status::INVALID_ARGUMENT, "clock_id is empty");
    if (time.capture.clock_id == clock_id)
        return time.capture;
    if (time.aligned && time.aligned->at.clock_id == clock_id) {
        if (time.aligned->error_bound_ns > max_error_ns)
            return fail(Status::UNSYNCHRONIZED, "clock projection exceeds the error budget");
        return time.aligned->at;
    }
    if (time.basis == TimeBasis::HOST_ESTIMATE && time.received.clock_id == clock_id)
        return fail(Status::UNSYNCHRONIZED,
                    "host estimate has no verified error bound for synchronization");
    return fail(Status::UNSYNCHRONIZED, "no verified mapping into the requested clock");
}

} // namespace ainstec::spatial

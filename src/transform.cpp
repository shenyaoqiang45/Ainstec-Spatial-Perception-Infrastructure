#include "internal.hpp"

#include <cmath>
#include <deque>
#include <map>
#include <set>

namespace ainstec::spatial {
namespace {

constexpr double kTol = 1e-6;

double at(const Matrix4& m, int r, int c) { return m[static_cast<size_t>(r * 4 + c)]; }

bool close(double a, double b) { return std::fabs(a - b) <= kTol; }

} // namespace

Result<void> validate_rigid(const RigidTransform& transform) {
    if (transform.from_frame.empty() || transform.to_frame.empty())
        return fail(Status::INVALID_ARGUMENT, "transform frame ids must be non-empty");
    for (double v : transform.matrix)
        if (!finite(v)) return fail(Status::INVALID_ARGUMENT, "transform matrix is not finite");
    if (!close(at(transform.matrix, 3, 0), 0) || !close(at(transform.matrix, 3, 1), 0) ||
        !close(at(transform.matrix, 3, 2), 0) || !close(at(transform.matrix, 3, 3), 1))
        return fail(Status::INVALID_ARGUMENT, "transform last row must be [0,0,0,1]");

    for (int c = 0; c < 3; ++c) {
        double norm = 0;
        for (int r = 0; r < 3; ++r) norm += at(transform.matrix, r, c) * at(transform.matrix, r, c);
        if (!close(norm, 1)) return fail(Status::INVALID_ARGUMENT, "rotation is not orthonormal");
    }
    for (int a = 0; a < 3; ++a) {
        for (int b = a + 1; b < 3; ++b) {
            double dot = 0;
            for (int r = 0; r < 3; ++r)
                dot += at(transform.matrix, r, a) * at(transform.matrix, r, b);
            if (!close(dot, 0)) return fail(Status::INVALID_ARGUMENT, "rotation is not orthonormal");
        }
    }
    const double det =
        at(transform.matrix, 0, 0) *
            (at(transform.matrix, 1, 1) * at(transform.matrix, 2, 2) -
             at(transform.matrix, 1, 2) * at(transform.matrix, 2, 1)) -
        at(transform.matrix, 0, 1) *
            (at(transform.matrix, 1, 0) * at(transform.matrix, 2, 2) -
             at(transform.matrix, 1, 2) * at(transform.matrix, 2, 0)) +
        at(transform.matrix, 0, 2) *
            (at(transform.matrix, 1, 0) * at(transform.matrix, 2, 1) -
             at(transform.matrix, 1, 1) * at(transform.matrix, 2, 0));
    if (!close(det, 1)) return fail(Status::INVALID_ARGUMENT, "rotation determinant is not +1");
    return {};
}

Result<RigidTransform> invert_rigid(const RigidTransform& transform) {
    auto ok = validate_rigid(transform);
    if (!ok) return ok.error();
    RigidTransform inv;
    inv.from_frame = transform.to_frame;
    inv.to_frame = transform.from_frame;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            inv.matrix[static_cast<size_t>(r * 4 + c)] = at(transform.matrix, c, r);
    for (int r = 0; r < 3; ++r) {
        double t = 0;
        for (int c = 0; c < 3; ++c)
            t += at(inv.matrix, r, c) * at(transform.matrix, c, 3);
        inv.matrix[static_cast<size_t>(r * 4 + 3)] = -t;
    }
    inv.matrix[12] = inv.matrix[13] = inv.matrix[14] = 0;
    inv.matrix[15] = 1;
    return inv;
}

RigidTransform multiply(const RigidTransform& left, const RigidTransform& right) {
    RigidTransform out;
    out.from_frame = right.from_frame;
    out.to_frame = left.to_frame;
    out.matrix = {};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            double sum = 0;
            for (int k = 0; k < 4; ++k)
                sum += at(left.matrix, r, k) * at(right.matrix, k, c);
            out.matrix[static_cast<size_t>(r * 4 + c)] = sum;
        }
    }
    return out;
}

namespace {

struct Edge {
    RigidTransform transform;
    std::optional<TimeWindow> validity;
    bool from_calibration = false;
};

bool same_matrix(const Matrix4& a, const Matrix4& b) {
    for (size_t i = 0; i < 16; ++i)
        if (std::fabs(a[i] - b[i]) > 1e-5) return false;
    return true;
}

Result<Instant> observation_instant(const SpatialFrame& frame, const Id& clock_id,
                                    uint64_t max_error_ns) {
    return project_time(frame.time(), clock_id, max_error_ns);
}

Result<void> edge_covers(const Edge& edge, const SpatialFrame& frame, uint64_t max_error_ns) {
    if (!edge.validity) return {};
    const auto& window = *edge.validity;
    if (window.begin.clock_id.empty() || window.begin.clock_id != window.end.clock_id ||
        window.begin.value_ns >= window.end.value_ns)
        return fail(Status::INVALID_ARGUMENT, "dynamic transform window is invalid");
    auto instant = observation_instant(frame, window.begin.clock_id, max_error_ns);
    if (!instant) return instant.error();
    if (instant.value().value_ns < window.begin.value_ns ||
        instant.value().value_ns >= window.end.value_ns)
        return fail(Status::TRANSFORM_UNAVAILABLE, "transform is outside its validity window");
    if (frame.time().aligned &&
        frame.time().aligned->at.clock_id == window.begin.clock_id) {
        const int64_t bound = static_cast<int64_t>(frame.time().aligned->error_bound_ns);
        if (instant.value().value_ns - bound < window.begin.value_ns ||
            instant.value().value_ns + bound >= window.end.value_ns)
            return fail(Status::UNSYNCHRONIZED,
                        "time uncertainty crosses the transform validity window");
    }
    return {};
}

} // namespace

Result<RigidTransform> lookup_transform(const SpatialFrame& frame, const Id& from_frame,
                                        const Id& to_frame,
                                        const std::optional<TransformContext>& context) {
    if (from_frame.empty() || to_frame.empty())
        return fail(Status::INVALID_ARGUMENT, "frame ids must be non-empty");
    if (from_frame == to_frame) {
        RigidTransform identity;
        identity.from_frame = from_frame;
        identity.to_frame = to_frame;
        return identity;
    }

    std::vector<Edge> edges;
    bool have_calibration = false;
    auto calibration = frame.get_calibration();
    if (calibration) {
        have_calibration = true;
        for (const auto& item : calibration.value().extrinsics) {
            auto ok = validate_rigid(item);
            if (!ok) return ok.error();
            edges.push_back(Edge{item, std::nullopt, true});
            auto inv = invert_rigid(item);
            if (!inv) return inv.error();
            edges.push_back(Edge{inv.value(), std::nullopt, true});
        }
    }

    uint64_t max_error = 0;
    if (context) {
        if (context->context_id.empty())
            return fail(Status::INVALID_ARGUMENT, "transform context id is empty");
        max_error = context->max_error_ns;
        for (const auto& item : context->edges) {
            auto ok = validate_rigid(item.transform);
            if (!ok) return ok.error();
            Edge edge{item.transform, item.validity, false};
            auto covers = edge_covers(edge, frame, max_error);
            if (!covers) {
                if (covers.error().code == Status::TRANSFORM_UNAVAILABLE) continue;
                return covers.error();
            }
            edges.push_back(edge);
            auto inv = invert_rigid(item.transform);
            if (!inv) return inv.error();
            Edge reverse{inv.value(), item.validity, false};
            edges.push_back(std::move(reverse));
        }
    }

    std::map<Id, RigidTransform> reached;
    RigidTransform start;
    start.from_frame = from_frame;
    start.to_frame = from_frame;
    reached[from_frame] = start;
    std::deque<Id> queue{from_frame};
    while (!queue.empty()) {
        const Id current = queue.front();
        queue.pop_front();
        for (const auto& edge : edges) {
            if (edge.transform.from_frame != current) continue;
            RigidTransform composed = multiply(edge.transform, reached[current]);
            composed.from_frame = from_frame;
            composed.to_frame = edge.transform.to_frame;
            auto existing = reached.find(edge.transform.to_frame);
            if (existing == reached.end()) {
                reached.emplace(edge.transform.to_frame, composed);
                queue.push_back(edge.transform.to_frame);
            } else if (!same_matrix(existing->second.matrix, composed.matrix)) {
                return fail(Status::INVALID_ARGUMENT, "transform paths disagree");
            }
        }
    }

    auto found = reached.find(to_frame);
    if (found != reached.end()) return found->second;
    if (!have_calibration && !context)
        return fail(Status::CALIBRATION_UNAVAILABLE, "no calibration is available for this frame");
    return fail(Status::TRANSFORM_UNAVAILABLE, "no transform path between the requested frames");
}

} // namespace ainstec::spatial

#include <ainstec/spatial/geometry.hpp>

#include "internal.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace ainstec::spatial {
namespace {

constexpr const char* kFreeSpaceMethod = "v1.free_space.shared";
constexpr const char* kPlaneMethod = "v1.planes.pca";
constexpr const char* kObstacleMethod = "v1.obstacles.aabb";
constexpr const char* kMapMethod = "v1.local_map.window";
constexpr size_t kMaxCells = 16ull * 1024ull * 1024ull;

struct Hit {
    Vec3 camera_m{};
    Vec3 grid_m{};
    bool has_ray = false;
};

struct LocalMapState {
    MapConfig config;
    Id map_id;
    uint64_t version = 0;
    bool bound = false;
    Id bound_source_id;
    Id bound_stream_epoch;
    Id bound_calibration_id;
    Id last_snapshot_id;
    std::optional<Id> last_context_id;
    uint64_t last_sequence = 0;
    std::deque<ObservationGrid> window;
    MapSnapshot published;
};

bool finite_vec(const Vec3& v) {
    return finite(v[0]) && finite(v[1]) && finite(v[2]);
}

Result<void> validate_grid(const GridSpec& grid) {
    if (grid.frame_id.empty())
        return fail(Status::INVALID_ARGUMENT, "grid.frame_id must be non-empty");
    if (!finite_vec(grid.origin_m))
        return fail(Status::INVALID_ARGUMENT, "grid.origin_m must be finite");
    if (!(grid.resolution_m > 0) || !finite(grid.resolution_m))
        return fail(Status::INVALID_ARGUMENT, "grid.resolution_m must be a finite positive number");
    if (grid.size_xyz[0] == 0 || grid.size_xyz[1] == 0 || grid.size_xyz[2] == 0)
        return fail(Status::INVALID_ARGUMENT, "grid.size_xyz must be positive");
    const uint64_t cells = static_cast<uint64_t>(grid.size_xyz[0]) *
                           static_cast<uint64_t>(grid.size_xyz[1]) *
                           static_cast<uint64_t>(grid.size_xyz[2]);
    if (cells == 0 || cells > kMaxCells)
        return fail(Status::RESOURCE_EXHAUSTED, "grid capacity exceeds budget");
    return {};
}

size_t cell_count(const GridSpec& grid) {
    return static_cast<size_t>(grid.size_xyz[0]) * grid.size_xyz[1] * grid.size_xyz[2];
}

bool index_of(const GridSpec& grid, const Vec3& p, int& ix, int& iy, int& iz) {
    const double r = grid.resolution_m;
    const double fx = (p[0] - grid.origin_m[0]) / r;
    const double fy = (p[1] - grid.origin_m[1]) / r;
    const double fz = (p[2] - grid.origin_m[2]) / r;
    if (!(std::isfinite(fx) && std::isfinite(fy) && std::isfinite(fz))) return false;
    ix = static_cast<int>(std::floor(fx));
    iy = static_cast<int>(std::floor(fy));
    iz = static_cast<int>(std::floor(fz));
    return ix >= 0 && iy >= 0 && iz >= 0 &&
           ix < static_cast<int>(grid.size_xyz[0]) &&
           iy < static_cast<int>(grid.size_xyz[1]) &&
           iz < static_cast<int>(grid.size_xyz[2]);
}

size_t linear_index(const GridSpec& grid, int ix, int iy, int iz) {
    return static_cast<size_t>((iz * static_cast<int>(grid.size_xyz[1]) + iy) *
                                   static_cast<int>(grid.size_xyz[0]) +
                               ix);
}

void set_cell(std::vector<uint8_t>& cells, size_t idx, Cell value) {
    const auto current = static_cast<Cell>(cells[idx]);
    // OCCUPIED > FREE > UNKNOWN within one observation.
    if (static_cast<uint8_t>(value) > static_cast<uint8_t>(current))
        cells[idx] = static_cast<uint8_t>(value);
}

Vec3 apply_transform(const RigidTransform& t, const Vec3& p) {
    Vec3 out{};
    for (int r = 0; r < 3; ++r) {
        out[static_cast<size_t>(r)] =
            t.matrix[static_cast<size_t>(r * 4 + 0)] * p[0] +
            t.matrix[static_cast<size_t>(r * 4 + 1)] * p[1] +
            t.matrix[static_cast<size_t>(r * 4 + 2)] * p[2] +
            t.matrix[static_cast<size_t>(r * 4 + 3)];
    }
    return out;
}

ResultMeta make_meta(const SpatialFrame& frame, GeometryInput input, const Id& frame_id,
                     const std::optional<TransformContext>& context, const Id& method_id) {
    ResultMeta meta;
    meta.snapshot_id = frame.snapshot_id();
    meta.time = frame.time();
    meta.input = input;
    meta.frame_id = frame_id;
    auto cal = frame.get_calibration();
    if (cal) meta.calibration_id = cal.value().calibration_id;
    if (context) meta.context_id = context->context_id;
    meta.method_id = method_id;
    return meta;
}

Result<PlaneView> select_plane(const SpatialFrame& frame, GeometryInput input) {
    if (input == GeometryInput::DEPTH) return frame.get_depth();
    return frame.get_pointcloud();
}

Result<CameraModel> find_intrinsics(const SpatialFrame& frame, const Plane& plane) {
    auto cal = frame.get_calibration();
    if (!cal) return fail(Status::CALIBRATION_UNAVAILABLE, "frame has no calibration");
    if (!plane.intrinsics_id)
        return fail(Status::INVALID_DATA, "depth plane is missing intrinsics_id");
    for (const auto& model : cal.value().intrinsics) {
        if (model.id == *plane.intrinsics_id) return model;
    }
    return fail(Status::INVALID_DATA, "intrinsics_id is not in calibration");
}

Result<std::vector<Hit>> collect_depth_hits(const SpatialFrame& frame, const Plane& plane,
                                            const RigidTransform& to_grid) {
    if (plane.format != PlaneFormat::DEPTH_F32_M)
        return fail(Status::INVALID_DATA, "depth plane format must be DEPTH_F32_M");
    if (plane.shape.size() != 2)
        return fail(Status::INVALID_DATA, "depth plane shape must be [H,W]");
    const auto* data = std::get_if<std::vector<float>>(&plane.data);
    if (!data) return fail(Status::INVALID_DATA, "depth plane payload must be float32");
    if (!plane.valid_mask)
        return fail(Status::INVALID_DATA, "depth plane requires valid_mask");

    auto model = find_intrinsics(frame, plane);
    if (!model) return model.error();
    const uint32_t height = plane.shape[0];
    const uint32_t width = plane.shape[1];
    if (data->size() != static_cast<size_t>(width) * height ||
        plane.valid_mask->size() != data->size())
        return fail(Status::INVALID_DATA, "depth buffer size mismatch");
    if (model.value().width != width || model.value().height != height)
        return fail(Status::INVALID_DATA, "intrinsics size does not match depth plane");

    std::vector<Hit> hits;
    hits.reserve(64);
    for (uint32_t v = 0; v < height; ++v) {
        for (uint32_t u = 0; u < width; ++u) {
            const size_t idx = static_cast<size_t>(v) * width + u;
            if ((*plane.valid_mask)[idx] == 0) continue; // invalid depth never proves free/occ
            const float z = (*data)[idx];
            if (!(z > 0.0f) || !std::isfinite(z)) continue;
            Hit hit;
            hit.camera_m = {
                (static_cast<double>(u) - model.value().cx) * static_cast<double>(z) /
                    model.value().fx,
                (static_cast<double>(v) - model.value().cy) * static_cast<double>(z) /
                    model.value().fy,
                static_cast<double>(z)};
            if (!finite_vec(hit.camera_m)) continue;
            hit.grid_m = apply_transform(to_grid, hit.camera_m);
            if (!finite_vec(hit.grid_m)) continue;
            hit.has_ray = true;
            hits.push_back(hit);
        }
    }
    return hits;
}

Result<std::vector<Hit>> collect_point_hits(const Plane& plane, const RigidTransform& to_grid) {
    if (plane.format != PlaneFormat::XYZ_F32_M)
        return fail(Status::INVALID_DATA, "points plane format must be XYZ_F32_M");
    const auto* data = std::get_if<std::vector<float>>(&plane.data);
    if (!data) return fail(Status::INVALID_DATA, "points plane payload must be float32");
    if (data->size() % 3 != 0)
        return fail(Status::INVALID_DATA, "points buffer length must be a multiple of 3");

    std::vector<Hit> hits;
    const size_t count = data->size() / 3;
    for (size_t i = 0; i < count; ++i) {
        Hit hit;
        hit.camera_m = {(*data)[i * 3 + 0], (*data)[i * 3 + 1], (*data)[i * 3 + 2]};
        if (!finite_vec(hit.camera_m)) continue;
        if (plane.valid_mask && i < plane.valid_mask->size() && (*plane.valid_mask)[i] == 0)
            continue;
        hit.grid_m = apply_transform(to_grid, hit.camera_m);
        if (!finite_vec(hit.grid_m)) continue;
        hit.has_ray = false; // points cannot invent free space along a ray
        hits.push_back(hit);
    }
    return hits;
}

void mark_ray_free(std::vector<uint8_t>& cells, const GridSpec& grid, const Vec3& origin_grid,
                   const Vec3& hit_grid, double free_from_m, double hit_depth_m) {
    if (!(hit_depth_m > 0.0) || !(free_from_m >= 0.0) || !(free_from_m < hit_depth_m)) return;

    int hx = 0, hy = 0, hz = 0;
    const bool hit_in = index_of(grid, hit_grid, hx, hy, hz);

    // Walk optical-depth samples from free_from to hit (exclusive) and map onto the
    // transformed segment. Invalid / masked pixels never enter this function.
    const double step = std::min(grid.resolution_m * 0.25, (hit_depth_m - free_from_m) * 0.25);
    const double sample_step = step > 0.0 ? step : grid.resolution_m * 0.25;
    for (double d = free_from_m; d < hit_depth_m; d += sample_step) {
        const double depth = std::min(d, std::nextafter(hit_depth_m, 0.0));
        const double alpha = depth / hit_depth_m;
        Vec3 p{
            origin_grid[0] + (hit_grid[0] - origin_grid[0]) * alpha,
            origin_grid[1] + (hit_grid[1] - origin_grid[1]) * alpha,
            origin_grid[2] + (hit_grid[2] - origin_grid[2]) * alpha,
        };
        int ix = 0, iy = 0, iz = 0;
        if (!index_of(grid, p, ix, iy, iz)) continue;
        if (hit_in && ix == hx && iy == hy && iz == hz) continue;
        set_cell(cells, linear_index(grid, ix, iy, iz), Cell::FREE);
    }
}

Result<ObservationGrid> observe_grid(const SpatialFrame& frame, const GridSpec& grid,
                                     GeometryInput input,
                                     const std::optional<TransformContext>& context) {
    auto ok = validate_grid(grid);
    if (!ok) return ok.error();

    auto plane_result = select_plane(frame, input);
    if (!plane_result) {
        if (plane_result.error().code == Status::UNSUPPORTED ||
            plane_result.error().code == Status::STREAM_DISABLED ||
            plane_result.error().code == Status::DATA_MISSING)
            return fail(Status::NO_VALID_DATA, "requested geometry input is unavailable");
        return plane_result.error();
    }
    const Plane& plane = *plane_result.value();

    auto to_grid = frame.get_coordinate_transform(plane.frame_id, grid.frame_id, context);
    if (!to_grid) return to_grid.error();

    Result<std::vector<Hit>> hits_result =
        input == GeometryInput::DEPTH ? collect_depth_hits(frame, plane, to_grid.value())
                                      : collect_point_hits(plane, to_grid.value());
    if (!hits_result) return hits_result.error();
    const auto& hits = hits_result.value();
    if (hits.empty())
        return fail(Status::NO_VALID_DATA, "no valid spatial samples in observation");

    ObservationGrid out;
    out.meta = make_meta(frame, input, grid.frame_id, context, kFreeSpaceMethod);
    out.grid = grid;
    out.cells.assign(cell_count(grid), static_cast<uint8_t>(Cell::UNKNOWN));

    const Vec3 optical_center = apply_transform(to_grid.value(), Vec3{0, 0, 0});
    const bool verified = input == GeometryInput::DEPTH && plane.ray_model &&
                          *plane.ray_model == RayModel::VERIFIED && plane.free_from_m.has_value();

    bool touched = false;
    for (const auto& hit : hits) {
        int ix = 0, iy = 0, iz = 0;
        if (index_of(grid, hit.grid_m, ix, iy, iz)) {
            set_cell(out.cells, linear_index(grid, ix, iy, iz), Cell::OCCUPIED);
            touched = true;
        }
        if (verified && hit.has_ray) {
            mark_ray_free(out.cells, grid, optical_center, hit.grid_m, *plane.free_from_m,
                          hit.camera_m[2]);
            touched = true;
        }
    }

    if (!touched) out.meta.flags.push_back("OUT_OF_RANGE");
    return out;
}

Vec3 cross3(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

double norm3(const Vec3& v) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// Smallest-eigenvalue eigenvector of a 3x3 symmetric covariance via Jacobi.
Vec3 pca_normal(double cxx, double cxy, double cxz, double cyy, double cyz, double czz) {
    double a[3][3] = {{cxx, cxy, cxz}, {cxy, cyy, cyz}, {cxz, cyz, czz}};
    double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int iter = 0; iter < 32; ++iter) {
        int p = 0, q = 1;
        double max_off = std::fabs(a[0][1]);
        if (std::fabs(a[0][2]) > max_off) { max_off = std::fabs(a[0][2]); p = 0; q = 2; }
        if (std::fabs(a[1][2]) > max_off) { max_off = std::fabs(a[1][2]); p = 1; q = 2; }
        if (max_off < 1e-15) break;
        const double app = a[p][p], aqq = a[q][q], apq = a[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0 ? 1.0 : -1.0) / (std::fabs(tau) + std::sqrt(1.0 + tau * tau));
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = a[q][p] = 0;
        for (int r = 0; r < 3; ++r) {
            if (r == p || r == q) continue;
            const double arp = a[r][p], arq = a[r][q];
            a[r][p] = a[p][r] = c * arp - s * arq;
            a[r][q] = a[q][r] = s * arp + c * arq;
        }
        for (int r = 0; r < 3; ++r) {
            const double vrp = v[r][p], vrq = v[r][q];
            v[r][p] = c * vrp - s * vrq;
            v[r][q] = s * vrp + c * vrq;
        }
    }
    int best = 0;
    if (a[1][1] < a[best][best]) best = 1;
    if (a[2][2] < a[best][best]) best = 2;
    Vec3 normal{v[0][best], v[1][best], v[2][best]};
    const double n = norm3(normal);
    if (!(n > 1e-12)) return {0, 0, 1};
    normal[0] /= n;
    normal[1] /= n;
    normal[2] /= n;
    if (normal[2] < 0) {
        normal[0] = -normal[0];
        normal[1] = -normal[1];
        normal[2] = -normal[2];
    }
    return normal;
}

std::vector<PlaneGeometry> fit_planes(const std::vector<Hit>& hits) {
    std::vector<PlaneGeometry> planes;
    if (hits.size() < 3) return planes;

    Vec3 mean{};
    for (const auto& hit : hits) {
        mean[0] += hit.grid_m[0];
        mean[1] += hit.grid_m[1];
        mean[2] += hit.grid_m[2];
    }
    const double inv = 1.0 / static_cast<double>(hits.size());
    mean[0] *= inv;
    mean[1] *= inv;
    mean[2] *= inv;

    double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
    for (const auto& hit : hits) {
        const double dx = hit.grid_m[0] - mean[0];
        const double dy = hit.grid_m[1] - mean[1];
        const double dz = hit.grid_m[2] - mean[2];
        cxx += dx * dx;
        cxy += dx * dy;
        cxz += dx * dz;
        cyy += dy * dy;
        cyz += dy * dz;
        czz += dz * dz;
    }

    Vec3 normal = pca_normal(cxx, cxy, cxz, cyy, cyz, czz);
    if (!(norm3(normal) > 0)) {
        const Vec3& a = hits[0].grid_m;
        const Vec3& b = hits[1].grid_m;
        const Vec3& cpt = hits[2].grid_m;
        normal = cross3({b[0] - a[0], b[1] - a[1], b[2] - a[2]},
                        {cpt[0] - a[0], cpt[1] - a[1], cpt[2] - a[2]});
        const double n = norm3(normal);
        if (!(n > 1e-12)) normal = {0, 0, 1};
        else {
            normal[0] /= n;
            normal[1] /= n;
            normal[2] /= n;
            if (normal[2] < 0) {
                normal[0] = -normal[0];
                normal[1] = -normal[1];
                normal[2] = -normal[2];
            }
        }
    }

    PlaneGeometry plane;
    plane.normal = normal;
    plane.offset_m = -(normal[0] * mean[0] + normal[1] * mean[1] + normal[2] * mean[2]);

    double rss = 0;
    Vec3 bmin = hits[0].grid_m;
    Vec3 bmax = hits[0].grid_m;
    for (const auto& hit : hits) {
        const double d = normal[0] * hit.grid_m[0] + normal[1] * hit.grid_m[1] +
                         normal[2] * hit.grid_m[2] + plane.offset_m;
        rss += d * d;
        for (int i = 0; i < 3; ++i) {
            bmin[static_cast<size_t>(i)] =
                std::min(bmin[static_cast<size_t>(i)], hit.grid_m[static_cast<size_t>(i)]);
            bmax[static_cast<size_t>(i)] =
                std::max(bmax[static_cast<size_t>(i)], hit.grid_m[static_cast<size_t>(i)]);
        }
    }
    plane.residual_rms_m = std::sqrt(rss / static_cast<double>(hits.size()));
    plane.boundary.vertices_m = {bmin, {bmax[0], bmin[1], bmin[2]}, bmax,
                                 {bmin[0], bmax[1], bmax[2]}};
    plane.boundary.closed = true;
    planes.push_back(plane);
    return planes;
}

std::vector<ObstacleGeometry> fit_obstacles(const std::vector<Hit>& hits) {
    std::vector<ObstacleGeometry> obstacles;
    if (hits.empty()) return obstacles;
    AABB box;
    box.min_m = hits[0].grid_m;
    box.max_m = hits[0].grid_m;
    for (const auto& hit : hits) {
        for (int i = 0; i < 3; ++i) {
            box.min_m[static_cast<size_t>(i)] =
                std::min(box.min_m[static_cast<size_t>(i)], hit.grid_m[static_cast<size_t>(i)]);
            box.max_m[static_cast<size_t>(i)] =
                std::max(box.max_m[static_cast<size_t>(i)], hit.grid_m[static_cast<size_t>(i)]);
        }
    }
    ObstacleGeometry obstacle;
    obstacle.bounds = box;
    obstacles.push_back(obstacle);
    return obstacles;
}

Result<std::vector<Hit>> hits_for_query(const SpatialFrame& frame, const GeometryQuery& query) {
    auto plane_result = select_plane(frame, query.input);
    if (!plane_result) {
        if (plane_result.error().code == Status::UNSUPPORTED ||
            plane_result.error().code == Status::STREAM_DISABLED ||
            plane_result.error().code == Status::DATA_MISSING)
            return fail(Status::NO_VALID_DATA, "requested geometry input is unavailable");
        return plane_result.error();
    }
    const Plane& plane = *plane_result.value();
    Id target = query.frame_id.empty() ? plane.frame_id : query.frame_id;
    auto to_target = frame.get_coordinate_transform(plane.frame_id, target, query.context);
    if (!to_target) return to_target.error();
    if (query.input == GeometryInput::DEPTH)
        return collect_depth_hits(frame, plane, to_target.value());
    return collect_point_hits(plane, to_target.value());
}

MapSnapshot fuse_window(const LocalMapState& state) {
    MapSnapshot snap;
    snap.map_id = state.map_id;
    snap.version = state.version;
    snap.grid = state.config.grid;
    snap.cells.assign(cell_count(state.config.grid), static_cast<uint8_t>(Cell::UNKNOWN));
    snap.method_id = kMapMethod;
    snap.source_id = state.bound_source_id;
    snap.stream_epoch = state.bound_stream_epoch;
    if (state.window.empty()) return snap;

    // Newest non-UNKNOWN evidence wins.
    for (auto it = state.window.rbegin(); it != state.window.rend(); ++it) {
        for (size_t i = 0; i < snap.cells.size(); ++i) {
            if (snap.cells[i] != static_cast<uint8_t>(Cell::UNKNOWN)) continue;
            if (it->cells[i] != static_cast<uint8_t>(Cell::UNKNOWN)) snap.cells[i] = it->cells[i];
        }
        snap.snapshot_ids.push_back(it->meta.snapshot_id);
    }
    std::reverse(snap.snapshot_ids.begin(), snap.snapshot_ids.end());
    snap.first_capture = state.window.front().meta.time.capture;
    snap.last_capture = state.window.back().meta.time.capture;
    return snap;
}

} // namespace

Result<ObservationGrid> get_free_space(const SpatialFrame& frame, const GridSpec& grid,
                                       GeometryInput input,
                                       const std::optional<TransformContext>& context) {
    return observe_grid(frame, grid, input, context);
}

Result<SceneGeometry> get_scene_geometry(const SpatialFrame& frame, const GeometryQuery& query) {
    auto hits = hits_for_query(frame, query);
    if (!hits) return hits.error();
    Id target = query.frame_id;
    if (target.empty()) {
        auto plane = select_plane(frame, query.input);
        if (!plane) return plane.error();
        target = plane.value()->frame_id;
    }
    SceneGeometry scene;
    scene.meta = make_meta(frame, query.input, target, query.context, kPlaneMethod);
    scene.planes = fit_planes(hits.value());
    scene.obstacles = fit_obstacles(hits.value());
    for (const auto& plane : scene.planes) scene.boundaries.push_back(plane.boundary);
    return scene;
}

Result<GeometryResult<std::vector<PlaneGeometry>>> get_planes(const SpatialFrame& frame,
                                                              const GeometryQuery& query) {
    auto scene = get_scene_geometry(frame, query);
    if (!scene) return scene.error();
    GeometryResult<std::vector<PlaneGeometry>> out;
    out.meta = scene.value().meta;
    out.meta.method_id = kPlaneMethod;
    out.items = scene.value().planes;
    return out;
}

Result<GeometryResult<std::vector<ObstacleGeometry>>> get_obstacles(const SpatialFrame& frame,
                                                                    const GeometryQuery& query) {
    auto scene = get_scene_geometry(frame, query);
    if (!scene) return scene.error();
    GeometryResult<std::vector<ObstacleGeometry>> out;
    out.meta = scene.value().meta;
    out.meta.method_id = kObstacleMethod;
    out.items = scene.value().obstacles;
    return out;
}

LocalMap::LocalMap(std::shared_ptr<void> impl) : impl_(std::move(impl)) {}

Result<LocalMap> create_local_map(const MapConfig& config) {
    auto ok = validate_grid(config.grid);
    if (!ok) return ok.error();
    if (config.window_frames == 0)
        return fail(Status::INVALID_ARGUMENT, "window_frames must be greater than zero");
    if (config.window_frames > 64)
        return fail(Status::RESOURCE_EXHAUSTED, "window_frames exceeds capacity limit");

    auto state = std::make_shared<LocalMapState>();
    state->config = config;
    state->map_id = new_id("map");
    std::shared_ptr<void> erased(state, state.get());
    return LocalMap(std::move(erased));
}

Result<MapSnapshot> LocalMap::integrate(const SpatialFrame& frame,
                                        const std::optional<TransformContext>& context) {
    if (!impl_) return fail(Status::INVALID_STATE, "local map is not initialized");
    auto* state = static_cast<LocalMapState*>(impl_.get());

    if (state->config.reference == MapReference::EXTERNAL && !context)
        return fail(Status::TRANSFORM_UNAVAILABLE,
                    "EXTERNAL local map requires a transform context");

    const std::optional<Id> context_id =
        context ? std::optional<Id>(context->context_id) : std::nullopt;

    // Idempotent reread of the same snapshot and context.
    if (state->version > 0 && state->last_snapshot_id == frame.snapshot_id() &&
        state->last_context_id == context_id) {
        return state->published;
    }

    if (state->bound) {
        if (frame.source_id() != state->bound_source_id ||
            frame.stream_epoch() != state->bound_stream_epoch)
            return fail(Status::INVALID_STATE, "local map is bound to another session");
        auto cal = frame.get_calibration();
        const Id cal_id = cal ? cal.value().calibration_id : Id{};
        if (cal_id != state->bound_calibration_id)
            return fail(Status::INVALID_STATE, "calibration changed; create a new local map");
        if (frame.sequence() < state->last_sequence)
            return fail(Status::INVALID_STATE, "refusing out-of-order frame for local map");
        if (context_id != state->last_context_id && state->last_snapshot_id == frame.snapshot_id())
            return fail(Status::INVALID_STATE, "same frame with a different transform context");
    }

    auto grid = observe_grid(frame, state->config.grid, state->config.input, context);
    if (!grid) return grid.error(); // must not mutate map

    if (!state->bound) {
        state->bound = true;
        state->bound_source_id = frame.source_id();
        state->bound_stream_epoch = frame.stream_epoch();
        auto cal = frame.get_calibration();
        state->bound_calibration_id = cal ? cal.value().calibration_id : Id{};
    }

    state->window.push_back(std::move(grid.value()));
    while (state->window.size() > state->config.window_frames) state->window.pop_front();
    state->version += 1;
    state->last_snapshot_id = frame.snapshot_id();
    state->last_context_id = context_id;
    state->last_sequence = frame.sequence();
    state->published = fuse_window(*state);
    return state->published;
}

Result<MapSnapshot> LocalMap::get_spatial_map() const {
    if (!impl_) return fail(Status::INVALID_STATE, "local map is not initialized");
    const auto* state = static_cast<const LocalMapState*>(impl_.get());
    if (state->version == 0)
        return fail(Status::NOT_READY, "local map has no committed snapshot yet");
    return state->published;
}

} // namespace ainstec::spatial

#pragma once

#include "frame.hpp"

namespace ainstec::spatial {

// P1 scene geometry and bounded three-state local maps.
// Invalid depth never proves free space. Missing transforms reject fusion.

enum class GeometryInput { DEPTH, POINTS };
enum class MapReference { FIXED_CAMERA, EXTERNAL };
enum class Cell : uint8_t { UNKNOWN = 0, FREE = 1, OCCUPIED = 2 };

struct GeometryQuery {
    GeometryInput input = GeometryInput::DEPTH;
    Id frame_id;
    std::optional<TransformContext> context;
};

struct ResultMeta {
    Id snapshot_id;
    ObservationTime time;
    GeometryInput input = GeometryInput::DEPTH;
    Id frame_id;
    std::optional<Id> calibration_id;
    std::optional<Id> context_id;
    Id method_id;
    std::vector<std::string> flags;
};

template<class T>
struct GeometryResult {
    ResultMeta meta;
    T items;
};

struct Boundary3D {
    std::vector<Vec3> vertices_m;
    bool closed = false;
};

struct PlaneGeometry {
    Vec3 normal{0, 0, 1};
    double offset_m = 0;
    Boundary3D boundary;
    double residual_rms_m = 0;
    std::optional<float> confidence;
};

struct AABB {
    Vec3 min_m{};
    Vec3 max_m{};
};

struct ObstacleGeometry {
    AABB bounds;
    std::optional<Boundary3D> boundary;
    std::optional<float> confidence;
};

struct SceneGeometry {
    ResultMeta meta;
    std::vector<PlaneGeometry> planes;
    std::vector<ObstacleGeometry> obstacles;
    std::vector<Boundary3D> boundaries;
};

struct GridSpec {
    Id frame_id;
    Vec3 origin_m{};
    std::array<uint32_t, 3> size_xyz{0, 0, 0};
    double resolution_m = 0;
};

struct ObservationGrid {
    ResultMeta meta;
    GridSpec grid;
    std::vector<uint8_t> cells;
};

struct MapConfig {
    GridSpec grid;
    GeometryInput input = GeometryInput::DEPTH;
    uint32_t window_frames = 1;
    MapReference reference = MapReference::FIXED_CAMERA;
};

struct MapSnapshot {
    Id map_id;
    uint64_t version = 0;
    GridSpec grid;
    std::vector<uint8_t> cells;
    Id source_id, stream_epoch;
    std::vector<Id> snapshot_ids;
    Instant first_capture, last_capture;
    Id method_id;
};

class LocalMap {
public:
    LocalMap() = default;
    explicit LocalMap(std::shared_ptr<void> impl);
    Result<MapSnapshot> integrate(const SpatialFrame& frame,
                                  const std::optional<TransformContext>& context = std::nullopt);
    Result<MapSnapshot> get_spatial_map() const;
    bool valid() const noexcept { return static_cast<bool>(impl_); }

private:
    std::shared_ptr<void> impl_;
};

Result<SceneGeometry> get_scene_geometry(const SpatialFrame& frame, const GeometryQuery& query);
Result<GeometryResult<std::vector<PlaneGeometry>>> get_planes(const SpatialFrame& frame,
                                                              const GeometryQuery& query);
Result<GeometryResult<std::vector<ObstacleGeometry>>> get_obstacles(const SpatialFrame& frame,
                                                                    const GeometryQuery& query);
Result<ObservationGrid> get_free_space(const SpatialFrame& frame, const GridSpec& grid,
                                       GeometryInput input,
                                       const std::optional<TransformContext>& context = std::nullopt);
Result<LocalMap> create_local_map(const MapConfig& config);

} // namespace ainstec::spatial

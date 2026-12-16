#include <ainstec/spatial/geometry.hpp>

namespace ainstec::spatial {
namespace {

Error unsupported() {
    return Error(Status::UNSUPPORTED,
                 "P1 spatial geometry and local maps are interface-only in this release");
}

} // namespace

Result<SceneGeometry> get_scene_geometry(const SpatialFrame&, const GeometryQuery&) {
    return unsupported();
}

Result<GeometryResult<std::vector<PlaneGeometry>>> get_planes(const SpatialFrame&,
                                                              const GeometryQuery&) {
    return unsupported();
}

Result<GeometryResult<std::vector<ObstacleGeometry>>> get_obstacles(const SpatialFrame&,
                                                                    const GeometryQuery&) {
    return unsupported();
}

Result<ObservationGrid> get_free_space(const SpatialFrame&, const GridSpec&, GeometryInput,
                                       const std::optional<TransformContext>&) {
    return unsupported();
}

Result<LocalMap> create_local_map(const MapConfig&) { return unsupported(); }

Result<MapSnapshot> LocalMap::integrate(const SpatialFrame&,
                                        const std::optional<TransformContext>&) {
    return unsupported();
}

Result<MapSnapshot> LocalMap::get_spatial_map() const { return unsupported(); }

} // namespace ainstec::spatial

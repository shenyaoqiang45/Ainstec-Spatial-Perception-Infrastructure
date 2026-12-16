#include <ainstec/spatial/source.hpp>

#include <cmath>

namespace ainstec::spatial {

Plane depth_from_mm(Id frame_id, uint32_t width, uint32_t height, std::vector<float> mm,
                    Alignment alignment, std::optional<Id> intrinsics_id) {
    Plane plane;
    plane.frame_id = std::move(frame_id);
    plane.format = PlaneFormat::DEPTH_F32_M;
    plane.shape = {height, width};
    plane.alignment = alignment;
    plane.ray_model = RayModel::ENDPOINT_ONLY;
    plane.intrinsics_id = std::move(intrinsics_id);
    plane.valid_mask = std::vector<uint8_t>(static_cast<size_t>(width) * height, 0);
    std::vector<float> metres(mm.size(), 0.f);
    for (size_t i = 0; i < mm.size(); ++i) {
        const float z_mm = mm[i];
        if (std::isfinite(z_mm) && z_mm > 0.f) {
            metres[i] = z_mm * 0.001f;
            (*plane.valid_mask)[i] = 1;
        }
    }
    plane.data = std::move(metres);
    return plane;
}

Plane points_from_mm(Id frame_id, std::vector<float> xyz_mm) {
    Plane plane;
    plane.frame_id = std::move(frame_id);
    plane.format = PlaneFormat::XYZ_F32_M;
    const uint32_t count = static_cast<uint32_t>(xyz_mm.size() / 3);
    plane.shape = {count, 3};
    plane.valid_mask = std::vector<uint8_t>(count, 0);
    std::vector<float> metres(static_cast<size_t>(count) * 3, 0.f);
    for (uint32_t i = 0; i < count; ++i) {
        const float x = xyz_mm[i * 3], y = xyz_mm[i * 3 + 1], z = xyz_mm[i * 3 + 2];
        if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
            metres[i * 3] = x * 0.001f;
            metres[i * 3 + 1] = y * 0.001f;
            metres[i * 3 + 2] = z * 0.001f;
            (*plane.valid_mask)[i] = 1;
        }
    }
    plane.data = std::move(metres);
    return plane;
}

} // namespace ainstec::spatial

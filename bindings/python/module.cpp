#include <ainstec/spatial.hpp>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace ainstec::spatial;

namespace {

py::object spatial_error_type;

[[noreturn]] void raise_error(const Error& error) {
    py::object exc = spatial_error_type(error.message);
    exc.attr("code") = error.code;
    exc.attr("status") = status_name(error.code);
    exc.attr("source_id") = error.source_id;
    exc.attr("stream_epoch") = error.stream_epoch;
    exc.attr("snapshot_id") = error.snapshot_id;
    exc.attr("backend_code") = error.backend_code;
    PyErr_SetObject(spatial_error_type.ptr(), exc.ptr());
    throw py::error_already_set();
}

template<class T>
T unwrap(Result<T> result) {
    if (!result) raise_error(result.error());
    return std::move(result.value());
}

void unwrap(Result<void> result) {
    if (!result) raise_error(result.error());
}

py::capsule plane_owner(const PlaneView& plane) {
    auto* holder = new PlaneView(plane);
    return py::capsule(holder, [](void* ptr) { delete static_cast<PlaneView*>(ptr); });
}

void readonly(py::array& array) {
    reinterpret_cast<py::detail::PyArray_Proxy*>(array.ptr())->flags &= ~py::detail::npy_api::NPY_ARRAY_WRITEABLE_;
}

py::array plane_array(const PlaneView& plane) {
    py::object owner = plane_owner(plane);
    if (std::holds_alternative<std::vector<uint8_t>>(plane->data)) {
        const auto& data = std::get<std::vector<uint8_t>>(plane->data);
        std::vector<py::ssize_t> shape, strides;
        py::ssize_t stride = 1;
        for (auto it = plane->shape.rbegin(); it != plane->shape.rend(); ++it) {
            shape.insert(shape.begin(), *it);
            strides.insert(strides.begin(), stride);
            stride *= static_cast<py::ssize_t>(*it);
        }
        py::array array(py::dtype::of<uint8_t>(), shape, strides, data.data(), owner);
        readonly(array);
        return array;
    }
    const auto& data = std::get<std::vector<float>>(plane->data);
    std::vector<py::ssize_t> shape, strides;
    py::ssize_t stride = static_cast<py::ssize_t>(sizeof(float));
    for (auto it = plane->shape.rbegin(); it != plane->shape.rend(); ++it) {
        shape.insert(shape.begin(), *it);
        strides.insert(strides.begin(), stride);
        stride *= static_cast<py::ssize_t>(*it);
    }
    py::array array(py::dtype::of<float>(), shape, strides, data.data(), owner);
    readonly(array);
    return array;
}

py::array mask_array(const PlaneView& plane) {
    if (!plane->valid_mask) return py::array();
    py::object owner = plane_owner(plane);
    std::vector<py::ssize_t> shape;
    if (plane->format == PlaneFormat::XYZ_F32_M) shape = {static_cast<py::ssize_t>(plane->shape[0])};
    else shape = {static_cast<py::ssize_t>(plane->shape[0]), static_cast<py::ssize_t>(plane->shape[1])};
    py::array array(py::dtype::of<uint8_t>(), shape, plane->valid_mask->data(), owner);
    readonly(array);
    return array;
}

py::dict plane_dict(const PlaneView& plane) {
    py::dict out;
    out["frame_id"] = plane->frame_id;
    out["format"] = plane->format;
    out["shape"] = plane->shape;
    out["data"] = plane_array(plane);
    out["valid_mask"] = plane->valid_mask ? py::object(mask_array(plane)) : py::none();
    out["intrinsics_id"] = plane->intrinsics_id ? py::cast(*plane->intrinsics_id) : py::none();
    out["alignment"] = plane->alignment ? py::cast(*plane->alignment) : py::none();
    out["ray_model"] = plane->ray_model ? py::cast(*plane->ray_model) : py::none();
    out["free_from_m"] = plane->free_from_m ? py::cast(*plane->free_from_m) : py::none();
    return out;
}

} // namespace

PYBIND11_MODULE(ainstec_spatial, m) {
    m.doc() = "Ainstec Spatial Perception Infrastructure";

    py::enum_<Status>(m, "Status")
        .value("OK", Status::OK)
        .value("NOT_FOUND", Status::NOT_FOUND)
        .value("INVALID_ARGUMENT", Status::INVALID_ARGUMENT)
        .value("INVALID_STATE", Status::INVALID_STATE)
        .value("BUSY", Status::BUSY)
        .value("VERSION_MISMATCH", Status::VERSION_MISMATCH)
        .value("RESOURCE_EXHAUSTED", Status::RESOURCE_EXHAUSTED)
        .value("UNSUPPORTED", Status::UNSUPPORTED)
        .value("CAPABILITY_UNKNOWN", Status::CAPABILITY_UNKNOWN)
        .value("STREAM_DISABLED", Status::STREAM_DISABLED)
        .value("DATA_MISSING", Status::DATA_MISSING)
        .value("INVALID_DATA", Status::INVALID_DATA)
        .value("EMPTY_FRAME", Status::EMPTY_FRAME)
        .value("NO_VALID_DATA", Status::NO_VALID_DATA)
        .value("NOT_READY", Status::NOT_READY)
        .value("TIMEOUT", Status::TIMEOUT)
        .value("CANCELLED", Status::CANCELLED)
        .value("CAPTURE_FAILED", Status::CAPTURE_FAILED)
        .value("DISCONNECTED", Status::DISCONNECTED)
        .value("END_OF_STREAM", Status::END_OF_STREAM)
        .value("HISTORY_LOST", Status::HISTORY_LOST)
        .value("STALE_FRAME", Status::STALE_FRAME)
        .value("CALIBRATION_UNAVAILABLE", Status::CALIBRATION_UNAVAILABLE)
        .value("TRANSFORM_UNAVAILABLE", Status::TRANSFORM_UNAVAILABLE)
        .value("UNSYNCHRONIZED", Status::UNSYNCHRONIZED);

    spatial_error_type = py::reinterpret_borrow<py::object>(PyErr_NewException(
        "ainstec_spatial.SpatialError", PyExc_RuntimeError, nullptr));
    m.attr("SpatialError") = spatial_error_type;

    py::enum_<SourceKind>(m, "SourceKind")
        .value("LIVE", SourceKind::LIVE)
        .value("MOCK", SourceKind::MOCK)
        .value("PLAYBACK", SourceKind::PLAYBACK);
    py::enum_<Mode>(m, "Mode").value("MANUAL", Mode::MANUAL).value("CONTINUOUS", Mode::CONTINUOUS);
    py::enum_<Support>(m, "Support")
        .value("SUPPORTED", Support::SUPPORTED)
        .value("UNSUPPORTED", Support::UNSUPPORTED)
        .value("CAPABILITY_UNKNOWN", Support::CAPABILITY_UNKNOWN);
    py::enum_<SessionState>(m, "SessionState")
        .value("OPEN", SessionState::OPEN)
        .value("RUNNING", SessionState::RUNNING)
        .value("STOPPED", SessionState::STOPPED)
        .value("ENDED", SessionState::ENDED)
        .value("FAILED", SessionState::FAILED)
        .value("CLOSED", SessionState::CLOSED);
    py::enum_<TimeBasis>(m, "TimeBasis")
        .value("SENSOR", TimeBasis::SENSOR)
        .value("HOST_ESTIMATE", TimeBasis::HOST_ESTIMATE)
        .value("RECORDED", TimeBasis::RECORDED);
    py::enum_<PlaneFormat>(m, "PlaneFormat")
        .value("RGB8", PlaneFormat::RGB8)
        .value("DEPTH_F32_M", PlaneFormat::DEPTH_F32_M)
        .value("XYZ_F32_M", PlaneFormat::XYZ_F32_M)
        .value("IR8", PlaneFormat::IR8)
        .value("NORMAL_F32", PlaneFormat::NORMAL_F32);
    py::enum_<Alignment>(m, "Alignment")
        .value("NATIVE", Alignment::NATIVE)
        .value("TO_RGB", Alignment::TO_RGB)
        .value("TO_IR", Alignment::TO_IR);
    py::enum_<RayModel>(m, "RayModel")
        .value("VERIFIED", RayModel::VERIFIED)
        .value("ENDPOINT_ONLY", RayModel::ENDPOINT_ONLY);
    py::enum_<Distortion>(m, "Distortion")
        .value("NONE", Distortion::NONE)
        .value("BROWN_5", Distortion::BROWN_5)
        .value("UNKNOWN", Distortion::UNKNOWN);
    py::enum_<ImuState>(m, "ImuState")
        .value("ENABLED", ImuState::ENABLED)
        .value("UNSUPPORTED", ImuState::UNSUPPORTED)
        .value("CAPABILITY_UNKNOWN", ImuState::CAPABILITY_UNKNOWN)
        .value("STREAM_DISABLED", ImuState::STREAM_DISABLED);
    py::enum_<GeometryInput>(m, "GeometryInput")
        .value("DEPTH", GeometryInput::DEPTH)
        .value("POINTS", GeometryInput::POINTS);
    py::enum_<MapReference>(m, "MapReference")
        .value("FIXED_CAMERA", MapReference::FIXED_CAMERA)
        .value("EXTERNAL", MapReference::EXTERNAL);
    py::enum_<Cell>(m, "Cell")
        .value("UNKNOWN", Cell::UNKNOWN)
        .value("FREE", Cell::FREE)
        .value("OCCUPIED", Cell::OCCUPIED);

    py::class_<Version>(m, "Version")
        .def(py::init<>())
        .def_readwrite("major", &Version::major)
        .def_readwrite("minor", &Version::minor);
    py::class_<Instant>(m, "Instant")
        .def(py::init<>())
        .def_readwrite("clock_id", &Instant::clock_id)
        .def_readwrite("value_ns", &Instant::value_ns);
    py::class_<ObservationTime>(m, "ObservationTime")
        .def_readonly("capture", &ObservationTime::capture)
        .def_readonly("basis", &ObservationTime::basis)
        .def_readonly("received", &ObservationTime::received);
    py::class_<SourceRef>(m, "SourceRef")
        .def(py::init<>())
        .def_readwrite("kind", &SourceRef::kind)
        .def_readwrite("locator", &SourceRef::locator);
    py::class_<SourceInfo>(m, "SourceInfo")
        .def_readonly("source", &SourceInfo::source)
        .def_readonly("source_id", &SourceInfo::source_id)
        .def_readonly("display_name", &SourceInfo::display_name);
    py::class_<CameraModel>(m, "CameraModel")
        .def_readonly("id", &CameraModel::id)
        .def_readonly("frame_id", &CameraModel::frame_id)
        .def_readonly("width", &CameraModel::width)
        .def_readonly("height", &CameraModel::height)
        .def_readonly("fx", &CameraModel::fx)
        .def_readonly("fy", &CameraModel::fy)
        .def_readonly("cx", &CameraModel::cx)
        .def_readonly("cy", &CameraModel::cy)
        .def_readonly("distortion", &CameraModel::distortion);
    py::class_<RigidTransform>(m, "RigidTransform")
        .def(py::init<>())
        .def_readwrite("from_frame", &RigidTransform::from_frame)
        .def_readwrite("to_frame", &RigidTransform::to_frame)
        .def_property("matrix",
                      [](const RigidTransform& t) { return t.matrix; },
                      [](RigidTransform& t, const Matrix4& matrix) { t.matrix = matrix; });
    py::class_<Calibration>(m, "Calibration")
        .def_readonly("calibration_id", &Calibration::calibration_id)
        .def_readonly("intrinsics", &Calibration::intrinsics)
        .def_readonly("extrinsics", &Calibration::extrinsics);
    py::class_<Profile>(m, "Profile")
        .def_readonly("profile_id", &Profile::profile_id)
        .def_readonly("streams", &Profile::streams)
        .def_readonly("modes", &Profile::modes)
        .def_readonly("depth_alignment", &Profile::depth_alignment)
        .def_readonly("imu_hz", &Profile::imu_hz);
    py::class_<Capabilities>(m, "Capabilities")
        .def_readonly("source_id", &Capabilities::source_id)
        .def_readonly("api_version", &Capabilities::api_version)
        .def_readonly("schema_version", &Capabilities::schema_version)
        .def_readonly("build_id", &Capabilities::build_id)
        .def_readonly("streams", &Capabilities::streams)
        .def_readonly("profiles", &Capabilities::profiles)
        .def_property_readonly("scene_geometry", [](const Capabilities& c) { return c.features.scene_geometry; })
        .def_property_readonly("free_space", [](const Capabilities& c) { return c.features.free_space; })
        .def_property_readonly("local_map", [](const Capabilities& c) { return c.features.local_map; })
        .def_property_readonly("imu_gyroscope", [](const Capabilities& c) { return c.imu.gyroscope; });
    py::class_<StreamConfig>(m, "StreamConfig")
        .def(py::init<>())
        .def_readwrite("profile_id", &StreamConfig::profile_id)
        .def_readwrite("mode", &StreamConfig::mode)
        .def_readwrite("target_hz", &StreamConfig::target_hz);
    py::class_<StreamInfo>(m, "StreamInfo")
        .def_readonly("source_id", &StreamInfo::source_id)
        .def_readonly("stream_epoch", &StreamInfo::stream_epoch)
        .def_readonly("profile", &StreamInfo::profile)
        .def_readonly("mode", &StreamInfo::mode);
    py::class_<FrameQuality>(m, "FrameQuality")
        .def_readonly("flags", &FrameQuality::flags)
        .def_readonly("depth_count", &FrameQuality::depth_count)
        .def_readonly("depth_valid", &FrameQuality::depth_valid);
    py::class_<ImuLink>(m, "ImuLink")
        .def_readonly("state", &ImuLink::state)
        .def_readonly("frame_id", &ImuLink::frame_id);
    py::class_<ImuSample>(m, "ImuSample")
        .def_readonly("source_id", &ImuSample::source_id)
        .def_readonly("stream_epoch", &ImuSample::stream_epoch)
        .def_readonly("imu_sequence", &ImuSample::imu_sequence)
        .def_readonly("frame_id", &ImuSample::frame_id)
        .def_readonly("time", &ImuSample::time)
        .def_readonly("angular_velocity_rad_s", &ImuSample::angular_velocity_rad_s)
        .def_readonly("acceleration_m_s2", &ImuSample::acceleration_m_s2);
    py::class_<Health>(m, "Health")
        .def_readonly("state", &Health::state)
        .def_readonly("source_id", &Health::source_id)
        .def_readonly("stream_epoch", &Health::stream_epoch)
        .def_readonly("published_frames", &Health::published_frames)
        .def_readonly("capture_failures", &Health::capture_failures)
        .def_readonly("empty_frames", &Health::empty_frames)
        .def_readonly("reader_drops", &Health::reader_drops)
        .def_readonly("last_success", &Health::last_success);
    py::class_<TransformContext>(m, "TransformContext")
        .def(py::init<>())
        .def_readwrite("context_id", &TransformContext::context_id)
        .def_readwrite("max_error_ns", &TransformContext::max_error_ns)
        .def("add_static", [](TransformContext& ctx, const RigidTransform& transform) {
            ctx.edges.push_back(TransformEdge{transform, std::nullopt});
        });
    py::class_<GeometryQuery>(m, "GeometryQuery")
        .def(py::init<>())
        .def_readwrite("input", &GeometryQuery::input)
        .def_readwrite("frame_id", &GeometryQuery::frame_id)
        .def_readwrite("context", &GeometryQuery::context);
    py::class_<GridSpec>(m, "GridSpec")
        .def(py::init<>())
        .def_readwrite("frame_id", &GridSpec::frame_id)
        .def_readwrite("origin_m", &GridSpec::origin_m)
        .def_readwrite("size_xyz", &GridSpec::size_xyz)
        .def_readwrite("resolution_m", &GridSpec::resolution_m);

    py::class_<SpatialFrame>(m, "SpatialFrame")
        .def_property_readonly("snapshot_id", [](const SpatialFrame& f) { return f.snapshot_id(); })
        .def_property_readonly("source_id", [](const SpatialFrame& f) { return f.source_id(); })
        .def_property_readonly("source_kind", [](const SpatialFrame& f) { return f.source_kind(); })
        .def_property_readonly("stream_epoch", [](const SpatialFrame& f) { return f.stream_epoch(); })
        .def_property_readonly("sequence", [](const SpatialFrame& f) { return f.sequence(); })
        .def_property_readonly("source_index", [](const SpatialFrame& f) { return f.source_index(); })
        .def_property_readonly("profile_id", [](const SpatialFrame& f) { return f.profile_id(); })
        .def_property_readonly("time", [](const SpatialFrame& f) { return f.time(); })
        .def_property_readonly("imu", [](const SpatialFrame& f) { return f.imu(); })
        .def_property_readonly("quality", [](const SpatialFrame& f) { return f.quality(); })
        .def("slot_state", [](const SpatialFrame& f, const std::string& name) { return f.slot(name).state; })
        .def("get_rgb", [](const SpatialFrame& f) { return plane_dict(unwrap(f.get_rgb())); })
        .def("get_depth", [](const SpatialFrame& f) { return plane_dict(unwrap(f.get_depth())); })
        .def("get_pointcloud", [](const SpatialFrame& f) { return plane_dict(unwrap(f.get_pointcloud())); })
        .def("get_ir", [](const SpatialFrame& f) { return plane_dict(unwrap(f.get_ir())); })
        .def("get_normals", [](const SpatialFrame& f) { return plane_dict(unwrap(f.get_normals())); })
        .def("get_calibration", [](const SpatialFrame& f) { return unwrap(f.get_calibration()); })
        .def("get_coordinate_transform",
             [](const SpatialFrame& f, const Id& from_frame, const Id& to_frame,
                const std::optional<TransformContext>& context) {
                 return unwrap(f.get_coordinate_transform(from_frame, to_frame, context));
             },
             py::arg("from_frame"), py::arg("to_frame"), py::arg("context") = std::nullopt);

    py::class_<FrameReader>(m, "FrameReader")
        .def("next", [](FrameReader& reader, uint32_t timeout_ms) {
            auto delivery = unwrap(reader.next(timeout_ms));
            py::dict out;
            out["item"] = delivery.item;
            out["dropped_before"] = delivery.dropped_before;
            return out;
        })
        .def("close", &FrameReader::close);
    py::class_<ImuReader>(m, "ImuReader")
        .def("next", [](ImuReader& reader, uint32_t timeout_ms) {
            auto delivery = unwrap(reader.next(timeout_ms));
            py::dict out;
            out["item"] = delivery.item;
            out["dropped_before"] = delivery.dropped_before;
            return out;
        })
        .def("close", &ImuReader::close);

    py::class_<Session>(m, "Session")
        .def("get_capabilities", &Session::get_capabilities)
        .def("start", [](Session& s, const StreamConfig& config) { return unwrap(s.start(config)); })
        .def("stop", [](Session& s) { unwrap(s.stop()); })
        .def("close", [](Session& s) { unwrap(s.close()); })
        .def("capture", [](Session& s, uint32_t timeout_ms) { return unwrap(s.capture(timeout_ms)); })
        .def("get_latest_frame",
             [](Session& s, std::optional<uint32_t> max_age_ms) {
                 return unwrap(s.get_latest_frame(max_age_ms));
             },
             py::arg("max_age_ms") = std::nullopt)
        .def("subscribe_frames",
             [](Session& s, uint32_t capacity) { return unwrap(s.subscribe_frames(capacity)); },
             py::arg("capacity") = 2)
        .def("subscribe_imu",
             [](Session& s, uint32_t capacity) { return unwrap(s.subscribe_imu(capacity)); })
        .def("get_imu_samples",
             [](Session& s, const Instant& begin, const Instant& end, uint64_t max_error_ns) {
                 return unwrap(s.get_imu_samples(begin, end, max_error_ns));
             })
        .def("get_health", &Session::get_health)
        .def("__enter__", [](Session& s) -> Session& { return s; })
        .def("__exit__", [](Session& s, py::object, py::object, py::object) { unwrap(s.close()); });

    py::class_<AcamRecorder>(m, "AcamRecorder")
        .def(py::init<>())
        .def("open", [](AcamRecorder& r, const std::string& path, const Id& source_id,
                        const std::optional<Calibration>& calibration) {
            unwrap(r.open(path, source_id, calibration));
        }, py::arg("path"), py::arg("source_id"), py::arg("calibration") = std::nullopt)
        .def("append", [](AcamRecorder& r, const SpatialFrame& frame) { unwrap(r.append(frame)); })
        .def("close", [](AcamRecorder& r) { unwrap(r.close()); });

    m.def("discover_sources", [](SourceKind kind, uint32_t timeout_ms) {
        return unwrap(discover_sources(kind, timeout_ms));
    }, py::arg("kind"), py::arg("timeout_ms") = 1000);
    m.def("open_session", [](const SourceRef& source, Version version) {
        return unwrap(open_session(source, version));
    }, py::arg("source"), py::arg("api_version") = Version{});
    m.def("host_now", &host_now);
    m.def("sdk_build_id", &sdk_build_id);
    py::class_<ResultMeta>(m, "ResultMeta")
        .def_readonly("snapshot_id", &ResultMeta::snapshot_id)
        .def_readonly("frame_id", &ResultMeta::frame_id)
        .def_readonly("method_id", &ResultMeta::method_id)
        .def_readonly("flags", &ResultMeta::flags);
    py::class_<PlaneGeometry>(m, "PlaneGeometry")
        .def_readonly("normal", &PlaneGeometry::normal)
        .def_readonly("offset_m", &PlaneGeometry::offset_m)
        .def_readonly("residual_rms_m", &PlaneGeometry::residual_rms_m);
    py::class_<AABB>(m, "AABB")
        .def_readonly("min_m", &AABB::min_m)
        .def_readonly("max_m", &AABB::max_m);
    py::class_<ObstacleGeometry>(m, "ObstacleGeometry")
        .def_readonly("bounds", &ObstacleGeometry::bounds);
    py::class_<SceneGeometry>(m, "SceneGeometry")
        .def_readonly("meta", &SceneGeometry::meta)
        .def_readonly("planes", &SceneGeometry::planes)
        .def_readonly("obstacles", &SceneGeometry::obstacles);
    py::class_<ObservationGrid>(m, "ObservationGrid")
        .def_readonly("meta", &ObservationGrid::meta)
        .def_readonly("grid", &ObservationGrid::grid)
        .def_property_readonly("cells", [](const ObservationGrid& g) {
            return py::array_t<uint8_t>({static_cast<py::ssize_t>(g.cells.size())},
                                        {sizeof(uint8_t)},
                                        g.cells.data(),
                                        py::cast(g));
        });
    py::class_<MapSnapshot>(m, "MapSnapshot")
        .def_readonly("map_id", &MapSnapshot::map_id)
        .def_readonly("version", &MapSnapshot::version)
        .def_readonly("grid", &MapSnapshot::grid)
        .def_readonly("source_id", &MapSnapshot::source_id)
        .def_readonly("stream_epoch", &MapSnapshot::stream_epoch)
        .def_readonly("snapshot_ids", &MapSnapshot::snapshot_ids)
        .def_readonly("method_id", &MapSnapshot::method_id)
        .def_property_readonly("cells", [](const MapSnapshot& s) {
            return py::array_t<uint8_t>({static_cast<py::ssize_t>(s.cells.size())},
                                        {sizeof(uint8_t)},
                                        s.cells.data(),
                                        py::cast(s));
        });
    py::class_<LocalMap>(m, "LocalMap")
        .def("integrate",
             [](LocalMap& map, const SpatialFrame& frame,
                const std::optional<TransformContext>& context) {
                 return unwrap(map.integrate(frame, context));
             },
             py::arg("frame"), py::arg("context") = std::nullopt)
        .def("get_spatial_map", [](const LocalMap& map) { return unwrap(map.get_spatial_map()); });

    m.def("get_scene_geometry", [](const SpatialFrame& frame, const GeometryQuery& query) {
        return unwrap(get_scene_geometry(frame, query));
    });
    py::class_<GeometryResult<std::vector<PlaneGeometry>>>(m, "PlaneGeometryResult")
        .def_readonly("meta", &GeometryResult<std::vector<PlaneGeometry>>::meta)
        .def_readonly("items", &GeometryResult<std::vector<PlaneGeometry>>::items);
    py::class_<GeometryResult<std::vector<ObstacleGeometry>>>(m, "ObstacleGeometryResult")
        .def_readonly("meta", &GeometryResult<std::vector<ObstacleGeometry>>::meta)
        .def_readonly("items", &GeometryResult<std::vector<ObstacleGeometry>>::items);
    m.def("get_planes", [](const SpatialFrame& frame, const GeometryQuery& query) {
        return unwrap(get_planes(frame, query));
    });
    m.def("get_obstacles", [](const SpatialFrame& frame, const GeometryQuery& query) {
        return unwrap(get_obstacles(frame, query));
    });
    m.def("get_free_space",
          [](const SpatialFrame& frame, const GridSpec& grid, GeometryInput input,
             const std::optional<TransformContext>& context) {
              return unwrap(get_free_space(frame, grid, input, context));
          },
          py::arg("frame"), py::arg("grid"), py::arg("input"),
          py::arg("context") = std::nullopt);
    m.def("create_local_map", [](const MapConfig& config) { return unwrap(create_local_map(config)); });
    py::class_<MapConfig>(m, "MapConfig")
        .def(py::init<>())
        .def_readwrite("grid", &MapConfig::grid)
        .def_readwrite("input", &MapConfig::input)
        .def_readwrite("window_frames", &MapConfig::window_frames)
        .def_readwrite("reference", &MapConfig::reference);
}

#include "internal.hpp"
#include "json.hpp"

#include <ainstec/spatial/session.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstring>
#include <fstream>
#include <sstream>

namespace ainstec::spatial {
namespace {

constexpr char kMagic[4] = {'A', 'C', 'A', 'M'};
constexpr char kFrm1[4] = {'F', 'R', 'M', '1'};
constexpr char kEof1[4] = {'E', 'O', 'F', '1'};

template<class T>
bool write_pod(std::ostream& out, const T& value) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
    return static_cast<bool>(out);
}

template<class T>
bool read_pod(std::istream& in, T& value) {
    in.read(reinterpret_cast<char*>(&value), sizeof(T));
    return static_cast<bool>(in) && in.gcount() == static_cast<std::streamsize>(sizeof(T));
}

std::string number(double value) {
    std::ostringstream out;
    out.setf(std::ios::fmtflags(0), std::ios::floatfield);
    out.precision(10);
    out << value;
    return out.str();
}

std::string camera_json(const CameraModel& model) {
    std::ostringstream out;
    out << "{\"width\":" << model.width << ",\"height\":" << model.height
        << ",\"fx\":" << number(model.fx) << ",\"fy\":" << number(model.fy)
        << ",\"cx\":" << number(model.cx) << ",\"cy\":" << number(model.cy) << "}";
    return out.str();
}

const CameraModel* find_model(const Calibration& calibration, const Id& frame_id) {
    for (const auto& model : calibration.intrinsics)
        if (model.frame_id == frame_id) return &model;
    return nullptr;
}

} // namespace

struct AcamPlane {
    uint32_t type = 0, width = 0, height = 0;
    std::vector<uint8_t> bytes;
};

struct AcamFrame {
    uint64_t index = 0;
    double timestamp_s = 0;
    std::vector<AcamPlane> planes;
};

struct AcamHeader {
    std::string info_json = "{}";
    std::string calibration_json;
    std::string intrinsics_json;
};

class AcamFile {
public:
    Result<void> open_read(const std::string& path) {
        in_.open(path, std::ios::binary);
        if (!in_) return fail(Status::NOT_FOUND, "cannot open acam file");
        char magic[4] = {};
        uint32_t version = 0, header_len = 0;
        in_.read(magic, 4);
        if (!in_ || std::memcmp(magic, kMagic, 4) != 0)
            return fail(Status::INVALID_DATA, "not an acam file");
        if (!read_pod(in_, version) || version != 1)
            return fail(Status::VERSION_MISMATCH, "unsupported acam version");
        if (!read_pod(in_, header_len)) return fail(Status::INVALID_DATA, "truncated acam header");
        std::string doc(header_len, '\0');
        if (header_len && !in_.read(&doc[0], header_len))
            return fail(Status::INVALID_DATA, "truncated acam header body");
        json::Value root;
        if (!json::Parser(doc).parse(root) || root.kind != json::Value::Kind::OBJECT)
            return fail(Status::INVALID_DATA, "acam header is not JSON");
        header_.info_json = "{}";
        if (const auto* info = root.get("info")) header_.info_json = stringify(*info);
        if (const auto* cal = root.get("calibration")) header_.calibration_json = stringify(*cal);
        if (const auto* intr = root.get("intrinsics")) header_.intrinsics_json = stringify(*intr);
        path_ = path;
        return {};
    }

    const AcamHeader& header() const { return header_; }
    const std::string& path() const { return path_; }

    Result<AcamFrame> read_frame() {
        char tag[4] = {};
        if (!in_.read(tag, 4)) return fail(Status::END_OF_STREAM, "acam stream ended");
        if (std::memcmp(tag, kEof1, 4) == 0) return fail(Status::END_OF_STREAM, "acam stream ended");
        if (std::memcmp(tag, kFrm1, 4) != 0) return fail(Status::INVALID_DATA, "corrupt acam frameset");
        AcamFrame frame;
        uint32_t count = 0;
        if (!read_pod(in_, frame.index) || !read_pod(in_, frame.timestamp_s) || !read_pod(in_, count))
            return fail(Status::INVALID_DATA, "truncated acam frameset");
        if (count > 16) return fail(Status::INVALID_DATA, "acam plane count is unreasonable");
        for (uint32_t i = 0; i < count; ++i) {
            AcamPlane plane;
            uint64_t bytes = 0;
            if (!read_pod(in_, plane.type) || !read_pod(in_, plane.width) ||
                !read_pod(in_, plane.height) || !read_pod(in_, bytes))
                return fail(Status::INVALID_DATA, "truncated acam plane");
            if (bytes > 512ull * 1024ull * 1024ull)
                return fail(Status::INVALID_DATA, "acam plane is too large");
            plane.bytes.resize(static_cast<size_t>(bytes));
            if (bytes && !in_.read(reinterpret_cast<char*>(plane.bytes.data()),
                                   static_cast<std::streamsize>(bytes)))
                return fail(Status::INVALID_DATA, "truncated acam payload");
            frame.planes.push_back(std::move(plane));
        }
        return frame;
    }

    Result<void> open_write(const std::string& path, const std::string& header_json) {
        out_.open(path, std::ios::binary | std::ios::trunc);
        if (!out_) return fail(Status::CAPTURE_FAILED, "cannot create acam file");
        const uint32_t version = 1;
        const uint32_t length = static_cast<uint32_t>(header_json.size());
        out_.write(kMagic, 4);
        write_pod(out_, version);
        write_pod(out_, length);
        out_.write(header_json.data(), static_cast<std::streamsize>(header_json.size()));
        if (!out_) return fail(Status::CAPTURE_FAILED, "failed to write acam header");
        return {};
    }

    Result<void> write_frame(const AcamFrame& frame) {
        const uint32_t count = static_cast<uint32_t>(frame.planes.size());
        out_.write(kFrm1, 4);
        write_pod(out_, frame.index);
        write_pod(out_, frame.timestamp_s);
        write_pod(out_, count);
        for (const auto& plane : frame.planes) {
            const uint64_t bytes = plane.bytes.size();
            write_pod(out_, plane.type);
            write_pod(out_, plane.width);
            write_pod(out_, plane.height);
            write_pod(out_, bytes);
            if (bytes) out_.write(reinterpret_cast<const char*>(plane.bytes.data()),
                                  static_cast<std::streamsize>(bytes));
        }
        if (!out_) return fail(Status::CAPTURE_FAILED, "failed to write acam frame");
        return {};
    }

    Result<void> close_write() {
        if (!out_.is_open()) return {};
        out_.write(kEof1, 4);
        out_.close();
        return {};
    }

private:
    static std::string stringify(const json::Value& value) {
        std::ostringstream out;
        write_value(out, value);
        return out.str();
    }

    static void write_value(std::ostream& out, const json::Value& value) {
        switch (value.kind) {
        case json::Value::Kind::NUL: out << "null"; break;
        case json::Value::Kind::BOOL: out << (value.boolean ? "true" : "false"); break;
        case json::Value::Kind::NUMBER: out << number(value.number); break;
        case json::Value::Kind::STRING: out << json::escape(value.text); break;
        case json::Value::Kind::ARRAY:
            out << '[';
            for (size_t i = 0; i < value.array.size(); ++i) {
                if (i) out << ',';
                write_value(out, value.array[i]);
            }
            out << ']';
            break;
        case json::Value::Kind::OBJECT:
            out << '{';
            bool first = true;
            for (const auto& item : value.object) {
                if (!first) out << ',';
                first = false;
                out << json::escape(item.first) << ':';
                write_value(out, item.second);
            }
            out << '}';
            break;
        }
    }

    std::ifstream in_;
    std::ofstream out_;
    AcamHeader header_;
    std::string path_;
};

std::optional<Calibration> calibration_from_acam(const AcamHeader& header, const Id& source_id) {
    json::Value cal;
    const std::string& text = !header.calibration_json.empty() && header.calibration_json != "{}"
                                  ? header.calibration_json
                                  : header.intrinsics_json;
    if (text.empty() || text == "{}" || text == "null") return std::nullopt;
    if (!json::Parser(text).parse(cal)) return std::nullopt;

    Calibration out;
    out.calibration_id = source_id + "-recorded-cal";
    auto add_model = [&](const json::Value* node, const Id& id, const Id& frame) {
        if (!node || node->kind != json::Value::Kind::OBJECT) return;
        const auto* fx = node->get("fx");
        const auto* fy = node->get("fy");
        const auto* cx = node->get("cx");
        const auto* cy = node->get("cy");
        const auto* w = node->get("width");
        const auto* h = node->get("height");
        if (!fx || !fy || !cx || !cy || !w || !h) return;
        CameraModel model;
        model.id = id;
        model.frame_id = frame;
        model.width = static_cast<uint32_t>(w->number);
        model.height = static_cast<uint32_t>(h->number);
        model.fx = fx->number;
        model.fy = fy->number;
        model.cx = cx->number;
        model.cy = cy->number;
        model.distortion = Distortion::UNKNOWN;
        out.intrinsics.push_back(model);
    };

    if (cal.get("depth") || cal.get("rgb") || cal.get("points_to_rgb")) {
        add_model(cal.get("depth"), "recorded-depth", source_id + "/depth");
        add_model(cal.get("rgb"), "recorded-rgb", source_id + "/rgb");
        if (const auto* ext = cal.get("points_to_rgb");
            ext && ext->kind == json::Value::Kind::ARRAY && ext->array.size() >= 16) {
            RigidTransform transform;
            transform.from_frame = source_id + "/depth";
            transform.to_frame = source_id + "/rgb";
            for (int i = 0; i < 16; ++i) transform.matrix[static_cast<size_t>(i)] = ext->array[static_cast<size_t>(i)].number;
            transform.matrix[3] *= 0.001;
            transform.matrix[7] *= 0.001;
            transform.matrix[11] *= 0.001;
            out.extrinsics.push_back(transform);
        }
    } else {
        add_model(&cal, "recorded-depth", source_id + "/depth");
    }
    if (out.intrinsics.empty()) return std::nullopt;
    return out;
}

class PlaybackSource final : public SensorSource {
public:
    explicit PlaybackSource(std::string path) : path_(std::move(path)) {}

    Result<void> open() {
        auto ok = file_.open_read(path_);
        if (!ok) return ok;
        source_id_ = "playback/" + path_;
        for (char& c : source_id_)
            if (c == '\\') c = '/';
        calibration_ = calibration_from_acam(file_.header(), source_id_);
        return {};
    }

    SourceKind kind() const noexcept override { return SourceKind::PLAYBACK; }

    Capabilities capabilities() const override {
        Capabilities caps;
        caps.source_id = source_id_;
        // A recording proves only the streams that appear. Until the first
        // frame, support stays unknown except that playback never invents IMU.
        caps.streams["rgb"] = Support::CAPABILITY_UNKNOWN;
        caps.streams["depth"] = Support::CAPABILITY_UNKNOWN;
        caps.streams["points"] = Support::CAPABILITY_UNKNOWN;
        caps.streams["ir"] = Support::CAPABILITY_UNKNOWN;
        caps.streams["normals"] = Support::CAPABILITY_UNKNOWN;
        caps.streams["imu"] = Support::UNSUPPORTED;
        Profile all;
        all.profile_id = "recorded";
        all.modes = {Mode::MANUAL, Mode::CONTINUOUS};
        all.add("rgb", PlaneSpec{PlaneFormat::RGB8, false, {}});
        all.add("depth", PlaneSpec{PlaneFormat::DEPTH_F32_M, false, {}});
        all.add("points", PlaneSpec{PlaneFormat::XYZ_F32_M, false, {}});
        all.add("ir", PlaneSpec{PlaneFormat::IR8, false, {}});
        all.add("normals", PlaneSpec{PlaneFormat::NORMAL_F32, false, {}});
        all.depth_alignment = Alignment::NATIVE;
        caps.profiles.push_back(all);
        Profile depth;
        depth.profile_id = "depth-only";
        depth.modes = {Mode::MANUAL, Mode::CONTINUOUS};
        depth.add("depth", PlaneSpec{PlaneFormat::DEPTH_F32_M, false, {}});
        depth.depth_alignment = Alignment::NATIVE;
        caps.profiles.push_back(depth);
        return caps;
    }

    Result<void> start(const Profile& profile, const Id&) override {
        profile_ = profile;
        // Playback restarts from the current file position. Re-open on start so
        // a new epoch always begins at the first recorded frame.
        file_ = AcamFile{};
        auto ok = file_.open_read(path_);
        if (!ok) return ok;
        cancel_ = false;
        return {};
    }

    Result<Observation> capture() override {
        if (cancel_) return fail(Status::CANCELLED, "playback cancelled");
        auto recorded = file_.read_frame();
        if (!recorded) return recorded.error();
        Observation observation;
        observation.source_index = recorded.value().index;
        observation.time.capture = Instant{
            "acam:" + source_id_,
            static_cast<int64_t>(std::llround(recorded.value().timestamp_s * 1e9))};
        observation.time.basis = TimeBasis::RECORDED;
        observation.time.received = host_now();
        observation.calibration = calibration_;
        for (const auto& plane : recorded.value().planes) {
            if (plane.type == 1 && profile_.has("depth"))
                observation.planes["depth"] = decode_depth(plane);
            else if (plane.type == 2 && profile_.has("ir"))
                observation.planes["ir"] = decode_ir(plane);
            else if (plane.type == 3 && profile_.has("rgb"))
                observation.planes["rgb"] = decode_rgb(plane);
            else if (plane.type == 4 && profile_.has("points"))
                observation.planes["points"] = decode_points(plane);
            else if (plane.type == 5 && profile_.has("normals"))
                observation.planes["normals"] = decode_normals(plane);
        }
        return observation;
    }

    void cancel() noexcept override { cancel_ = true; }

private:
    Plane decode_depth(const AcamPlane& plane) const {
        std::vector<float> mm(plane.bytes.size() / sizeof(float));
        if (!mm.empty()) std::memcpy(mm.data(), plane.bytes.data(), mm.size() * sizeof(float));
        auto out = depth_from_mm(source_id_ + "/depth", plane.width, plane.height, std::move(mm),
                                 Alignment::NATIVE,
                                 calibration_ ? std::optional<Id>("recorded-depth") : std::nullopt);
        if (!calibration_) out.intrinsics_id.reset();
        return out;
    }

    Plane decode_rgb(const AcamPlane& plane) const {
        Plane out;
        out.frame_id = source_id_ + "/rgb";
        out.format = PlaneFormat::RGB8;
        out.shape = {plane.height, plane.width, 3};
        out.data = plane.bytes;
        if (calibration_ && find_model(*calibration_, out.frame_id)) out.intrinsics_id = "recorded-rgb";
        return out;
    }

    Plane decode_ir(const AcamPlane& plane) const {
        Plane out;
        out.frame_id = source_id_ + "/depth";
        out.format = PlaneFormat::IR8;
        out.shape = {plane.height, plane.width};
        out.data = plane.bytes;
        return out;
    }

    Plane decode_points(const AcamPlane& plane) const {
        std::vector<float> mm(plane.bytes.size() / sizeof(float));
        if (!mm.empty()) std::memcpy(mm.data(), plane.bytes.data(), mm.size() * sizeof(float));
        return points_from_mm(source_id_ + "/depth", std::move(mm));
    }

    Plane decode_normals(const AcamPlane& plane) const {
        Plane out;
        out.frame_id = source_id_ + "/depth";
        out.format = PlaneFormat::NORMAL_F32;
        out.shape = {plane.height, plane.width, 3};
        std::vector<float> data(plane.bytes.size() / sizeof(float));
        if (!data.empty()) std::memcpy(data.data(), plane.bytes.data(), data.size() * sizeof(float));
        std::vector<uint8_t> mask(static_cast<size_t>(plane.width) * plane.height, 0);
        for (size_t i = 0; i < mask.size() && i * 3 + 2 < data.size(); ++i) {
            if (std::isfinite(data[i * 3]) && std::isfinite(data[i * 3 + 1]) &&
                std::isfinite(data[i * 3 + 2]))
                mask[i] = 1;
        }
        out.data = std::move(data);
        out.valid_mask = std::move(mask);
        return out;
    }

    std::string path_;
    Id source_id_;
    AcamFile file_;
    Profile profile_;
    std::optional<Calibration> calibration_;
    bool cancel_ = false;
};

struct RecorderImpl {
    AcamFile file;
    Id source_id;
    bool open = false;
};

AcamRecorder::AcamRecorder() : impl_(std::make_shared<RecorderImpl>()) {}
AcamRecorder::~AcamRecorder() { close(); }
AcamRecorder::AcamRecorder(AcamRecorder&&) noexcept = default;
AcamRecorder& AcamRecorder::operator=(AcamRecorder&&) noexcept = default;

Result<void> AcamRecorder::open(const std::string& path, const Id& source_id,
                                const std::optional<Calibration>& calibration) {
    auto impl = std::static_pointer_cast<RecorderImpl>(impl_);
    std::ostringstream header;
    header << "{\"info\":{\"serial\":" << json::escape(source_id)
           << ",\"name\":\"spatial-record\"},\"attributes\":{\"attributes\":[]},\"values\":{},"
           << "\"intrinsics\":{},\"calibration\":";
    if (!calibration) {
        header << "{}";
    } else {
        const CameraModel* depth = nullptr;
        const CameraModel* rgb = nullptr;
        for (const auto& model : calibration->intrinsics) {
            if (!depth) depth = &model;
            if (model.frame_id.find("/rgb") != std::string::npos) rgb = &model;
            if (model.frame_id.find("/depth") != std::string::npos) depth = &model;
        }
        header << "{\"depth\":" << (depth ? camera_json(*depth) : "null")
               << ",\"rgb\":" << (rgb ? camera_json(*rgb) : "null") << ",\"points_to_rgb\":";
        const RigidTransform* ext = nullptr;
        if (rgb && depth) {
            for (const auto& item : calibration->extrinsics)
                if (item.from_frame == depth->frame_id && item.to_frame == rgb->frame_id) ext = &item;
        }
        if (!ext) {
            header << "null}";
        } else {
            header << '[';
            for (int i = 0; i < 16; ++i) {
                double v = ext->matrix[static_cast<size_t>(i)];
                if (i == 3 || i == 7 || i == 11) v *= 1000.0;
                if (i) header << ',';
                header << number(v);
            }
            header << "]}";
        }
    }
    header << "}";
    auto ok = impl->file.open_write(path, header.str());
    if (!ok) return ok;
    impl->source_id = source_id;
    impl->open = true;
    return {};
}

Result<void> AcamRecorder::append(const SpatialFrame& frame) {
    auto impl = std::static_pointer_cast<RecorderImpl>(impl_);
    if (!impl->open) return fail(Status::INVALID_STATE, "recorder is not open");
    AcamFrame recorded;
    recorded.index = frame.source_index().value_or(frame.sequence());
    recorded.timestamp_s = static_cast<double>(frame.time().capture.value_ns) / 1e9;

    auto add_float_plane = [&](uint32_t type, const PlaneView& plane, bool millimetres) {
        AcamPlane out;
        out.type = type;
        if (plane->shape.size() >= 2 && type != 4) {
            out.height = plane->shape[0];
            out.width = plane->shape[1];
        } else {
            out.width = plane->shape[0];
            out.height = 1;
        }
        const auto& data = std::get<std::vector<float>>(plane->data);
        std::vector<float> stored = data;
        if (millimetres)
            for (float& v : stored) v *= 1000.f;
        out.bytes.resize(stored.size() * sizeof(float));
        if (!stored.empty())
            std::memcpy(out.bytes.data(), stored.data(), out.bytes.size());
        recorded.planes.push_back(std::move(out));
    };
    auto add_byte_plane = [&](uint32_t type, const PlaneView& plane) {
        AcamPlane out;
        out.type = type;
        out.height = plane->shape[0];
        out.width = plane->shape[1];
        out.bytes = std::get<std::vector<uint8_t>>(plane->data);
        recorded.planes.push_back(std::move(out));
    };

    if (auto depth = frame.get_depth()) add_float_plane(1, depth.value(), true);
    if (auto ir = frame.get_ir()) add_byte_plane(2, ir.value());
    if (auto rgb = frame.get_rgb()) add_byte_plane(3, rgb.value());
    if (auto points = frame.get_pointcloud()) add_float_plane(4, points.value(), true);
    if (auto normals = frame.get_normals()) add_float_plane(5, normals.value(), false);
    return impl->file.write_frame(recorded);
}

Result<void> AcamRecorder::close() {
    if (!impl_) return {};
    auto impl = std::static_pointer_cast<RecorderImpl>(impl_);
    if (!impl->open) return {};
    impl->open = false;
    return impl->file.close_write();
}

namespace providers {

Result<SourcePtr> open_playback(const std::string& path) {
    auto source = std::make_unique<PlaybackSource>(path);
    auto ok = source->open();
    if (!ok) return ok.error();
    return SourcePtr(std::move(source));
}

} // namespace providers
} // namespace ainstec::spatial

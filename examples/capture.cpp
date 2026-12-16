#include <ainstec/spatial.hpp>

#include <iostream>

int main() {
    using namespace ainstec::spatial;
    auto sources = discover_sources(SourceKind::MOCK, 0);
    if (!sources || sources.value().empty()) {
        std::cerr << "no mock source\n";
        return 1;
    }
    auto session = open_session(sources.value().front().source);
    if (!session) {
        std::cerr << session.error().message << "\n";
        return 1;
    }
    const auto caps = session.value().get_capabilities();
    StreamConfig config;
    config.profile_id = caps.profiles.front().profile_id;
    config.mode = Mode::MANUAL;
    auto started = session.value().start(config);
    if (!started) {
        std::cerr << started.error().message << "\n";
        return 1;
    }
    auto frame = session.value().capture(1000);
    if (!frame) {
        std::cerr << frame.error().message << "\n";
        return 1;
    }
    auto depth = frame.value().get_depth();
    if (!depth) {
        std::cerr << depth.error().message << "\n";
        return 1;
    }
    std::cout << "snapshot " << frame.value().snapshot_id()
              << " depth " << depth.value()->shape[1] << "x" << depth.value()->shape[0]
              << " valid " << frame.value().quality().depth_valid.value_or(0) << "\n";
    GeometryQuery query;
    query.frame_id = depth.value()->frame_id;
    auto geometry = get_scene_geometry(frame.value(), query);
    std::cout << "scene geometry: " << status_name(geometry.error().code) << "\n";
    session.value().close();
    return geometry.error().code == Status::UNSUPPORTED ? 0 : 2;
}

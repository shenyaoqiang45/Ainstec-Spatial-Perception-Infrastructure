#pragma once

#include <ainstec/spatial/source.hpp>

namespace ainstec::spatial::providers {

std::vector<SourceInfo> discover_mock();
Result<SourcePtr> open_mock(const std::string& locator);
Result<SourcePtr> open_playback(const std::string& path);

#ifdef AINSTEC_WITH_CAMSDK
Result<std::vector<SourceInfo>> discover_live(uint32_t timeout_ms);
Result<SourcePtr> open_live(const std::string& serial);
#endif

} // namespace ainstec::spatial::providers

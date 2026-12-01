#include "flukt_revision.hpp"
#include "flukt_version.hpp"

#include <flukt/version.hpp>

namespace flukt {

std::string_view version() noexcept {
    return FLUKT_VERSION;
}

std::string_view git_revision() noexcept {
    return FLUKT_GIT_REVISION;
}

} // namespace flukt

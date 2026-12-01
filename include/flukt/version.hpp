#pragma once

#include <string_view>

namespace flukt {

/// The Flukt version, for example "0.1.0".
std::string_view version() noexcept;

/// The Git commit the library was built from. It ends in "-modified" if the working tree had
/// uncommitted changes, and is "unknown" if the source was not a Git repository.
std::string_view git_revision() noexcept;

} // namespace flukt

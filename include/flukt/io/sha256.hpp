#pragma once

#include <string>
#include <string_view>

namespace flukt {

/// The SHA-256 digest of the data (FIPS 180-4), as 64 lowercase hexadecimal digits.
std::string sha256_hex(std::string_view data);

} // namespace flukt

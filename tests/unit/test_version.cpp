#include <flukt/version.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <string>

TEST_CASE("version has the form major.minor.patch") {
    const std::string v{flukt::version()};
    CHECK(std::count(v.begin(), v.end(), '.') == 2);
    CHECK(v.find_first_not_of("0123456789.") == std::string::npos);
}

TEST_CASE("git revision is never empty") {
    CHECK_FALSE(flukt::git_revision().empty());
}

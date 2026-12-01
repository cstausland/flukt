#pragma once

// Data files that Flukt can use but does not ship, because they are large or change often:
// what `flukt download` fetches, and from where.

#include <string>
#include <vector>

namespace flukt {

struct DataFile {
    std::string name;        ///< What to ask for, such as "de440s".
    std::string file;        ///< The file's name on the disk, such as "de440s.bsp".
    std::string url;         ///< Where it comes from.
    std::string description; ///< What it is, for listings.
    /// How to check it: "spk" (positions), "pck" (orientation), "eop" (Earth orientation),
    /// "space_weather" or "ocean_tides".
    std::string kind;
};

/// The files `flukt download` knows.
const std::vector<DataFile>& data_files();

} // namespace flukt

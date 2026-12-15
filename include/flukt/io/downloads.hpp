#pragma once

// Data files that Flukt can use but does not ship, because they are large or change often:
// what `flukt download` and the MATLAB toolbox's flukt.download fetch, and from where.

#include <string>
#include <string_view>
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

/// The data file asked for by its name ("de440s") or its file name ("de440s.bsp"), or null.
const DataFile* find_data_file(std::string_view name);

/// Checks that the content fetched for a data file is that file and can be read: throws Error
/// if not.
void check_data_file(const DataFile& file, const std::string& content);

} // namespace flukt

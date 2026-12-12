#include "provenance.hpp"

#include <flukt/io/sha256.hpp>
#include <flukt/version.hpp>

#include <geodesic.h>

#if FLUKT_WITH_ERFA
#include <erfaextra.h>
#endif
#if FLUKT_WITH_LUA
#include <lua.h>
#endif

namespace flukt::detail {

std::string RecordingFileProvider::read(const std::string& path,
                                        const std::string& base_dir) const {
    std::string content = inner_->read(path, base_dir);
    const std::string key = resolve_path(path, base_dir);
    for (const Entry& e : entries_) {
        if (e.key == key) {
            return content;
        }
    }
    json record = {{"file", path}, {"bytes", content.size()}, {"sha256", sha256_hex(content)}};
    entries_.push_back({key, std::move(record)});
    return content;
}

void RecordingFileProvider::note(const std::string& path, const std::string& base_dir,
                                 const std::string& key, const std::string& value) const {
    const std::string k = resolve_path(path, base_dir);
    for (Entry& e : entries_) {
        if (e.key == k) {
            e.record[key] = value;
            return;
        }
    }
}

json RecordingFileProvider::files() const {
    json out = json::array();
    for (const Entry& e : entries_) {
        out.push_back(e.record);
    }
    return out;
}

json software_info() {
    json s = {{"name", "Flukt"},
              {"version", std::string(version())},
              {"revision", std::string(git_revision())}};
#if FLUKT_WITH_ERFA
    s["erfa"] = eraVersion();
#endif
#if FLUKT_WITH_LUA
    s["lua"] = LUA_RELEASE;
#endif
    s["geographiclib"] = std::to_string(GEODESIC_VERSION_MAJOR) + "." +
                         std::to_string(GEODESIC_VERSION_MINOR) + "." +
                         std::to_string(GEODESIC_VERSION_PATCH);
    return s;
}

json make_provenance(const json& resolved, const json& files, const json& vehicle) {
    json config = resolved;
    config.erase("provenance");
    json out = {{"software", software_info()},
                {"configuration_sha256", sha256_hex(config.dump())},
                {"files", files}};
    if (!vehicle.is_null()) {
        out["vehicle"] = vehicle;
    }
    return out;
}

} // namespace flukt::detail

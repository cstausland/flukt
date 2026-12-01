#include <flukt/core/error.hpp>
#include <flukt/io/files.hpp>

#include <filesystem>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace flukt {

namespace fs = std::filesystem;

namespace {

// Paths are UTF-8 in std::string throughout Flukt.
fs::path to_path(const std::string& s) {
    return fs::path(std::u8string(s.begin(), s.end()));
}

std::string from_path(const fs::path& p) {
    const std::u8string u = p.generic_u8string();
    return std::string(u.begin(), u.end());
}

} // namespace

std::string resolve_path(const std::string& path, const std::string& base_dir) {
    const fs::path p = to_path(path);
    if (p.is_absolute() || base_dir.empty()) {
        return from_path(p.lexically_normal());
    }
    return from_path((to_path(base_dir) / p).lexically_normal());
}

std::string parent_folder(const std::string& path) {
    return from_path(to_path(path).parent_path());
}

std::string data_folder() {
#ifdef _WIN32
    char* value = nullptr;
    std::size_t size = 0;
    std::string out;
    if (_dupenv_s(&value, &size, "FLUKT_DATA") == 0 && value != nullptr) {
        out = value;
    }
    std::free(value);
    return out;
#else
    const char* value = std::getenv("FLUKT_DATA");
    return value != nullptr ? std::string(value) : std::string();
#endif
}

std::string DiskFileProvider::read(const std::string& path, const std::string& base_dir) const {
    std::string full = resolve_path(path, base_dir);
    std::ifstream in(to_path(full), std::ios::binary);
    if (!in) {
        // A file that is not where the configuration says may be in the data folder.
        const std::string data = data_folder();
        const std::string other = data.empty() ? std::string() : resolve_path(path, data);
        if (!other.empty() && other != full) {
            in.open(to_path(other), std::ios::binary);
        }
        if (!in) {
            throw Error("cannot open the file '" + full + "'" +
                        (other.empty() ? std::string(" (and FLUKT_DATA names no data folder)")
                                       : " or '" + other + "' in the data folder FLUKT_DATA"));
        }
        full = other;
    }
    std::ostringstream content;
    content << in.rdbuf();
    if (in.bad()) {
        throw Error("cannot read the file '" + full + "'");
    }
    return content.str();
}

void MemoryFileProvider::add(const std::string& path, std::string content) {
    files_[resolve_path(path, {})] = std::move(content);
}

std::string MemoryFileProvider::read(const std::string& path, const std::string& base_dir) const {
    const std::string full = resolve_path(path, base_dir);
    const auto it = files_.find(full);
    if (it != files_.end()) {
        return it->second;
    }
    std::string known;
    for (const auto& [name, content] : files_) {
        known += (known.empty() ? "" : ", ") + name;
    }
    throw Error("there is no file '" + full + "' among the files given" +
                (known.empty() ? std::string(" (none were given)") : " (" + known + ")"));
}

} // namespace flukt

#include <flukt/core/error.hpp>
#include <flukt/io/files.hpp>

#include <filesystem>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <sstream>
#include <utility>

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

/// The content of a file, or nothing if it cannot be opened. Throws flukt::Error if it opens
/// but cannot be read.
std::optional<std::string> read_if_present(const std::string& path) {
    std::ifstream in(to_path(path), std::ios::binary);
    if (!in) {
        return std::nullopt;
    }
    std::ostringstream content;
    content << in.rdbuf();
    if (in.bad()) {
        throw Error("cannot read the file '" + path + "'");
    }
    return content.str();
}

/// A path made absolute and resolved, or empty if that fails.
fs::path resolved(const std::string& path) {
    std::error_code ec;
    const fs::path absolute = fs::absolute(to_path(path), ec);
    if (ec) {
        return {};
    }
    fs::path out = fs::weakly_canonical(absolute, ec);
    return ec ? fs::path() : out;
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
    const std::string full = resolve_path(path, base_dir);
    if (std::optional<std::string> content = read_if_present(full)) {
        return std::move(*content);
    }
    // A file that is not where the configuration says may be in the data folder.
    const std::string data = data_folder();
    const std::string other = data.empty() ? std::string() : resolve_path(path, data);
    if (!other.empty() && other != full) {
        if (std::optional<std::string> content = read_if_present(other)) {
            return std::move(*content);
        }
    }
    throw Error("cannot open the file '" + full + "'" +
                (other.empty() ? std::string(" (and FLUKT_DATA names no data folder)")
                               : " or '" + other + "' in the data folder FLUKT_DATA"));
}

bool is_inside(const std::string& path, const std::string& folder) {
    const fs::path p = resolved(path);
    const fs::path f = resolved(folder);
    if (p.empty() || f.empty()) {
        return false;
    }
    // Empty if they are on different drives; starts with ".." if the path is outside.
    const fs::path relative = p.lexically_relative(f);
    return !relative.empty() && *relative.begin() != "..";
}

ConfinedFileProvider::ConfinedFileProvider(const std::string& folder) {
    std::error_code ec;
    if (!fs::is_directory(to_path(folder), ec)) {
        throw Error("'" + folder + "' is not a folder");
    }
    folder_ = from_path(resolved(folder));
}

std::string ConfinedFileProvider::read(const std::string& path, const std::string& base_dir) const {
    const std::string full = resolve_path(path, base_dir);
    const std::string data = data_folder();
    const bool allowed = is_inside(full, folder_) || (!data.empty() && is_inside(full, data));
    if (allowed) {
        if (std::optional<std::string> content = read_if_present(full)) {
            return std::move(*content);
        }
    }
    // A file that is not where the configuration says may be in the data folder, but only
    // inside it.
    const std::string other = data.empty() ? std::string() : resolve_path(path, data);
    if (!other.empty() && other != full && is_inside(other, data)) {
        if (std::optional<std::string> content = read_if_present(other)) {
            return std::move(*content);
        }
    }
    if (!allowed) {
        throw Error("the file '" + full + "' is outside the folder '" + folder_ +
                    "' that files are confined to" +
                    (data.empty() ? std::string() : " and outside the data folder FLUKT_DATA"));
    }
    throw Error("cannot open the file '" + full + "'" +
                (other.empty() ? std::string(" (and FLUKT_DATA names no data folder)")
                               : " or '" + other + "' in the data folder FLUKT_DATA"));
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

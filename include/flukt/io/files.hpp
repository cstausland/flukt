#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <string>

namespace flukt {

/// Supplies the files that a configuration refers to, such as tables and included files.
///
/// The library never opens files directly. A host that keeps files in memory, such as a web
/// page, supplies its own provider.
class FileProvider {
public:
    virtual ~FileProvider() = default;

    /// Returns the content of the file `path`, as written in the configuration. A relative path
    /// is relative to `base_dir`, the folder of the configuration file that names it. Throws
    /// flukt::Error if the file cannot be read.
    virtual std::string read(const std::string& path, const std::string& base_dir) const = 0;

    /// Records a fact about a file that was read, such as the first date of predictions in it,
    /// for the provenance of results. Does nothing unless the provider records what it reads.
    virtual void note(const std::string& /*path*/, const std::string& /*base_dir*/,
                      const std::string& /*key*/, const std::string& /*value*/) const {}
};

/// The data folder that the environment variable FLUKT_DATA names, for large data files such as
/// JPL's ephemerides; empty if it is not set.
std::string data_folder();

/// Reads files from the disk. A file that is not found where the configuration says (relative to
/// it) is looked for in the data folder, under the same relative path.
class DiskFileProvider final : public FileProvider {
public:
    std::string read(const std::string& path, const std::string& base_dir) const override;
};

/// Reads files from the disk as DiskFileProvider does, but only inside one folder or in the
/// data folder: a configuration that names a file anywhere else is refused. For running
/// configurations that someone else wrote, such as an AI agent (flukt --confine).
class ConfinedFileProvider final : public FileProvider {
public:
    /// Throws flukt::Error if `folder` is not a folder.
    explicit ConfinedFileProvider(const std::string& folder);
    std::string read(const std::string& path, const std::string& base_dir) const override;
    /// The folder, absolute, with symbolic links resolved.
    const std::string& folder() const noexcept { return folder_; }

private:
    std::string folder_;
};

/// Whether `path` is `folder` or lies inside it. Both are made absolute (from the current
/// folder) and resolved, ".." and symbolic links included, so that no way of writing a path
/// leads outside; the path need not exist.
bool is_inside(const std::string& path, const std::string& folder);

/// Files held in memory, for hosts without a file system (a web page) or that keep their data
/// in memory. Each file is added under a path; a configuration refers to it by that path,
/// relative to the folder of the configuration that names it, as it would on the disk.
class MemoryFileProvider final : public FileProvider {
public:
    /// Adds or replaces a file. `path` is normalised ("a/./b/../c.csv" is "a/c.csv").
    void add(const std::string& path, std::string content);
    std::string read(const std::string& path, const std::string& base_dir) const override;
    std::size_t size() const noexcept { return files_.size(); }

private:
    std::map<std::string, std::string, std::less<>> files_;
};

/// Joins `base_dir` and a relative `path`. An absolute path is returned unchanged.
std::string resolve_path(const std::string& path, const std::string& base_dir);

/// The folder part of a file path, or an empty string.
std::string parent_folder(const std::string& path);

} // namespace flukt

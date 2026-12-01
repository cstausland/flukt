// What results are traced to: the software, the configuration and the data files read.
#pragma once

#include <flukt/io/files.hpp>
#include <flukt/io/json.hpp>

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace flukt::detail {

/// Reads files through another provider and records each one: its name as the configuration
/// gives it, its size and its SHA-256, and the notes readers add about it.
class RecordingFileProvider final : public FileProvider {
public:
    explicit RecordingFileProvider(std::shared_ptr<const FileProvider> inner)
        : inner_(std::move(inner)) {}

    std::string read(const std::string& path, const std::string& base_dir) const override;
    void note(const std::string& path, const std::string& base_dir, const std::string& key,
              const std::string& value) const override;

    /// The files read, in the order they were first read: [{"file", "bytes", "sha256", and the
    /// notes}].
    json files() const;

private:
    struct Entry {
        std::string key; // the resolved path
        json record;
    };
    std::shared_ptr<const FileProvider> inner_;
    mutable std::vector<Entry> entries_;
};

/// The software that computes the results: its name, version, revision and the versions of
/// the libraries that decide results (ERFA's leap seconds, Lua).
json software_info();

/// The provenance of a model's results: the software, the SHA-256 of the resolved
/// configuration (as compact JSON, without its provenance), the files read and, if the
/// configuration flies a vehicle file, that file's record (name, version, SHA-256, profile,
/// parameter values).
json make_provenance(const json& resolved, const json& files, const json& vehicle = json());

} // namespace flukt::detail

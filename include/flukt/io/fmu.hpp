#pragma once

// Functional Mock-up Units (FMI 2.0 and 3.0, co-simulation): a configuration packed with its
// files and Flukt into one .fmu file, for Simulink, Dymola, OpenModelica, FMPy and the other
// tools that import FMUs (docs/fmu.md).

#include <flukt/sim/model.hpp>

#include <limits>
#include <string>
#include <vector>

namespace flukt {

struct FmuOptions {
    std::string configuration{}; ///< The configuration file.
    std::string output{};        ///< The .fmu file to write; default <configuration's name>.fmu.
    int fmi_version = 2;         ///< 2 or 3.
    /// Stored variables (or components of them) that the importer sets between steps.
    std::vector<std::string> inputs{};
    /// Stored variables that the importer may set before the run starts.
    std::vector<std::string> parameters{};
    /// Variables the importer reads; vectors become their components. Empty: the variables of
    /// the configuration's first recorder.
    std::vector<std::string> outputs{};
    /// Flukt's FMU library (flukt_fmu.dll, .so or .dylib); empty: find_fmu_binary.
    std::string binary{};
    std::string model_name{}; ///< Default: the configuration's file name without its extension.
    double step = std::numeric_limits<double>::quiet_NaN();      ///< The suggested step.
    double stop_time = std::numeric_limits<double>::quiet_NaN(); ///< The suggested end.
    SetupOptions setup{}; ///< The model types (with plugins) to set the configuration up with.
};

struct FmuReport {
    std::string file;             ///< The .fmu written.
    std::string model_identifier; ///< The name of the FMU's library and of its model.
    std::string platform;         ///< The platform of its binary, such as "win64".
    std::vector<std::string> variables; ///< As the FMU names them, with their causality.
    std::vector<std::string> files;     ///< The configuration's files packed into it.
    std::size_t bytes = 0;
};

/// Packs a configuration into an FMU for co-simulation: its model description, Flukt's FMU
/// library for this platform, and as resources the configuration, every file it reads and the
/// plugins its types come from. The configuration is set up first, so a mistake in it is
/// reported here. Throws ConfigError or flukt::Error.
FmuReport export_fmu(const FmuOptions& options);

/// Where Flukt's FMU library is for a program at `program_path`: next to it, or in ../lib; the
/// environment variable FLUKT_FMU_BINARY overrides both. Empty if it is not found.
[[nodiscard]] std::string find_fmu_binary(const std::string& program_path);

/// The ZIP archive of `files` (name, content), stored without compression.
[[nodiscard]] std::string zip_archive(const std::vector<std::pair<std::string, std::string>>& files);

} // namespace flukt

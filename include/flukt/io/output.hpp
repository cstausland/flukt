#pragma once

#include <flukt/io/json.hpp>
#include <flukt/io/tables.hpp>

#include <string>
#include <utility>
#include <vector>

namespace flukt {

class Simulation;
class Group;
struct BatchResult;
struct Model;

/// Appends a number in the shortest form that reads back to the same value.
void append_number(std::string& out, double v);

/// A JSON file that Flukt writes beside the results (released bodies, sensitivities, a linear
/// model): `content` with "format_version": 1, the software and the provenance (without the
/// software, which it gives by itself), as results files have them.
json output_document(json content, const json& provenance);

/// Writes text into a file, creating its folder if needed. Throws flukt::Error on failure.
void write_text_file(const std::string& path, const std::string& content);

/// Writes bytes into a file, creating its folder if needed. Throws flukt::Error on failure.
void write_binary_file(const std::string& path, std::string_view content);

/// Writes the outputs of a simulation into `folder`, creating it if needed:
/// - one file for each recorder that names a "file", in the format its extension names (or for
///   every recorder if `all_recorders` is true; those without a file name are written as
///   <recorder>.json, or in `format`)
/// - the resolved configuration, as `resolved_name`, so that the results can be traced and
///   reproduced.
/// Returns the paths written. Throws flukt::Error if a file cannot be written.
std::vector<std::string> write_outputs(const Simulation& sim, const std::string& folder,
                                       const std::string& resolved_name,
                                       bool all_recorders = false,
                                       FileFormat format = FileFormat::json);

/// Writes the outputs of a group: its recorders' files (as write_outputs does for a
/// simulation's) and its resolved group file into `folder`, and each member's outputs, with its
/// resolved configuration, into a folder of its own, `folder/<member>`. Returns the paths
/// written.
std::vector<std::string> write_group_outputs(const Group& group, const std::string& folder,
                                             const std::string& resolved_name,
                                             bool all_recorders = false,
                                             FileFormat format = FileFormat::json);

/// The provenance of results (Model::provenance) as comment lines for CSV files: the SHA-256
/// of the configuration, and each file read with its size, SHA-256 and notes.
std::vector<std::string> provenance_comments(const json& provenance);
/// The results of a batch as a table named "runs", one row per run: the run's index, status
/// and end time, the extra columns (such as the values drawn for a Monte Carlo run), the
/// outputs (with the units and provenance of `model`), and the status message. A run that
/// failed during setup has no outputs (NaN).
ResultTable
batch_table(const std::vector<BatchResult>& results, const Model& model,
            const std::vector<std::string>& outputs,
            const std::vector<std::pair<std::string, std::vector<double>>>& extra_columns = {},
            const std::vector<std::string>& notes = {});
/// The same with the output columns' names and units, and the provenance, given (a group's).
ResultTable
batch_table(const std::vector<BatchResult>& results, const std::vector<std::string>& names,
            const std::vector<std::string>& units, const json& provenance,
            const std::vector<std::pair<std::string, std::vector<double>>>& extra_columns = {},
            const std::vector<std::string>& notes = {});
/// The event logs of a batch as a table named "events", one row per entry: the run's index,
/// the time, the phase, the text and the event outputs.
ResultTable batch_events_table(const std::vector<BatchResult>& results, const Model& model,
                               const std::vector<std::string>& event_outputs,
                               const std::vector<std::string>& notes = {});
ResultTable batch_events_table(const std::vector<BatchResult>& results,
                               const std::vector<std::string>& names,
                               const std::vector<std::string>& units, const json& provenance,
                               const std::vector<std::string>& notes = {});

} // namespace flukt

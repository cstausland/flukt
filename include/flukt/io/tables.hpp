#pragma once

// Tables of results and the file formats they are written in: JSON (the default), CSV, Parquet
// and MAT (MATLAB's version 5 format). The extension of a file's name chooses the format.

#include <flukt/io/json.hpp>

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

class Simulation;

/// The file formats Flukt writes results in.
// GCC's -Wshadow takes the scoped enumerator json for a second declaration of the type json,
// which it cannot be confused with (FileFormat::json).
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wshadow"
#endif
enum class FileFormat { json, csv, parquet, mat };
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

/// The format that a file name's extension names (.json, .csv, .parquet or .mat, in any
/// case), or nothing.
[[nodiscard]] std::optional<FileFormat> format_of_extension(std::string_view path);
/// The format that a file name's extension names. Throws flukt::Error, naming the formats, if
/// the extension names none.
[[nodiscard]] FileFormat format_of(std::string_view path);
/// The format with this name: "json", "csv", "parquet" or "mat". Throws flukt::Error otherwise.
[[nodiscard]] FileFormat format_named(std::string_view name);
/// The format's name ("json") and its extension (".json").
[[nodiscard]] std::string_view format_name(FileFormat format) noexcept;
[[nodiscard]] std::string_view format_extension(FileFormat format) noexcept;
/// Whether the format is text (JSON and CSV) rather than bytes (Parquet and MAT).
[[nodiscard]] bool is_text(FileFormat format) noexcept;

/// One column of a table of results.
struct ResultColumn {
    enum class Kind { number, integer, text };
    std::string name{};
    std::string unit{}; ///< Empty if the values have none.
    Kind kind = Kind::number;
    std::vector<double> numbers{};    ///< The values of a number or integer column; NaN if none.
    std::vector<std::string> texts{}; ///< The values of a text column.

    [[nodiscard]] std::size_t size() const noexcept {
        return kind == Kind::text ? texts.size() : numbers.size();
    }
};

/// A table of results, stored column by column, with where it came from.
struct ResultTable {
    std::string name;               ///< The recorder, or what the table holds ("monte_carlo").
    std::vector<std::string> notes; ///< Lines that describe the table.
    json provenance;                ///< Model::provenance, or null.
    std::vector<ResultColumn> columns;

    /// The number of rows. Throws flukt::Error if the columns differ in length.
    [[nodiscard]] std::size_t rows() const;
    /// The column with this name. Throws flukt::Error if there is none.
    [[nodiscard]] const ResultColumn& column(std::string_view name) const;
};

/// The table in a file format: text for JSON and CSV, bytes for Parquet and MAT.
/// - JSON: an object with the name, notes, software, provenance, the column names in order,
///   the units by column and the data by column. JSON has no NaN or infinity: they are null.
/// - CSV: comment lines (beginning with '#') with the notes, the software, the provenance and
///   the units, then the column names and one line per row.
/// - Parquet: one row group, plain encoding, uncompressed; the notes, software, provenance and
///   units are in the file's key-value metadata under "flukt", as JSON.
/// - MAT (version 5): a struct named after the table with one field per column, and a struct
///   <name>_info with the columns' names and units by field, the notes, the software and the
///   provenance. Names are made valid MATLAB names.
/// Throws flukt::Error if the table cannot be written in the format.
[[nodiscard]] std::string encode(const ResultTable& table, FileFormat format);

/// Reads a table written as JSON or CSV (by Flukt or in the same layout). `source` names it in
/// messages. Throws flukt::Error if the text cannot be read, or for Parquet and MAT.
[[nodiscard]] ResultTable decode(std::string_view text, FileFormat format,
                                 const std::string& source);

/// A recording of a simulation as a table, with the model's provenance.
[[nodiscard]] ResultTable recording_table(const Simulation& sim, std::string_view recorder);

/// The name made a valid MATLAB name: letters, digits and underscores, beginning with a letter,
/// at most 63 characters.
[[nodiscard]] std::string matlab_name(std::string_view name);

} // namespace flukt

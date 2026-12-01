#pragma once

#include <flukt/core/block.hpp>
#include <flukt/core/variables.hpp>
#include <flukt/io/json.hpp>
#include <flukt/math/table.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace flukt {

class FileProvider;
class LuaSetup;
struct Callbacks;

/// Where table files are read from while parsing a configuration.
struct FileContext {
    const FileProvider* files = nullptr; ///< May be null; then file references are an error.
    std::string base_dir;                ///< Folder of the configuration file.
};

/// One scalar definition from the configuration: a number, an expression, a table or a Lua
/// function.
struct ScalarDefinition {
    enum class Kind { constant, expression, table, lua, callback };

    Kind kind = Kind::constant;
    double constant = 0.0;
    std::string expression; ///< The expression, the Lua function, or the callback's name.
    std::shared_ptr<const Table> table;
    /// Table inputs, one variable name per axis; or the Lua function's arguments, in order.
    std::vector<std::string> inputs;
    /// Table values given as the names of stored variables: (grid point, name).
    std::vector<std::pair<std::size_t, std::string>> value_names;
    double value_scale = 1.0; ///< Applied to the named values when they are read.
    std::string where;        ///< The place in the configuration, for messages.
};

/// True if `value` is the stored form: an object with the key "initial".
bool is_stored_form(const json& value);

/// The units a definition is read in. A value with a unit ({"value": 3, "unit": "ft"}) is
/// converted to `target`, the unit of the variable defined; a table's "unit" converts its
/// values to `target`, and its "input_units" its breakpoints to the units of its inputs, which
/// `input` gives. Where they are not known, values with units are refused.
struct DefinitionUnits {
    std::optional<std::string> target{};
    std::function<std::optional<std::string>(const std::string& variable)> input{};
    std::string what{}; ///< What is defined, for messages: "'vehicle.mass'".
};

/// Parses a number, an expression string, a table object such as
///   { "table": "cd.csv", "inputs": ["aero.mach"], "out_of_range": "clamp" }
/// a Lua function with its inputs, such as
///   { "lua": "drag_coefficient", "inputs": ["aero.mach", "aero.alpha_total"] }
/// or a function of the host program: { "callback": "drag_coefficient", "inputs": [...] }
/// or a number with a unit: { "value": 35000, "unit": "ft" }.
/// Throws ConfigError, located at `where`, for anything else.
ScalarDefinition parse_scalar_definition(const json& value, const std::string& where,
                                         const FileContext& files,
                                         const DefinitionUnits& units = {});

/// Reads table data given inline as { "axes": [[...], ...], "values": [...] }, or from a file:
/// CSV for one or two inputs, or a JSON file with the inline form.
/// Inline values may also be the names of stored variables; they are returned in `names`
/// (grid point, name) and hold 0 in the table. Without `names`, a name is an error.
/// Breakpoints become x * input_scale + input_offset, values v * value_scale + value_offset.
std::shared_ptr<const Table>
parse_table(const json& spec, std::size_t inputs, std::vector<OutOfRange> modes,
            const std::vector<double>& input_scale, double value_scale, const std::string& where,
            const FileContext& files,
            std::vector<std::pair<std::size_t, std::string>>* names = nullptr,
            const std::vector<double>& input_offset = {}, double value_offset = 0.0);

/// Reads a table from CSV text. One input: two columns, input and value, with an optional
/// header line. Two inputs: a grid whose first row holds the second axis and whose first
/// column holds the first axis. Lines starting with # are comments. Separators may be commas,
/// semicolons, tabs or spaces.
void parse_csv_table(const std::string& text, std::size_t inputs,
                     std::vector<std::vector<double>>& axes, std::vector<double>& values,
                     const std::string& where);

/// A compiled definition: either a block that computes the target, or a constant value that
/// is written once when a phase starts.
struct CompiledDefinition {
    std::unique_ptr<Block> block;
    std::optional<double> constant;
};

/// Compiles a scalar definition for the value slot `target`. A Lua function is added to
/// `lua`; a callback is looked up in `callbacks`. Either may be null if not used.
CompiledDefinition compile_definition(const ScalarDefinition& definition, const VarRef& target,
                                      const VariableTable& vars, std::string label,
                                      LuaSetup* lua = nullptr,
                                      const Callbacks* callbacks = nullptr);

} // namespace flukt

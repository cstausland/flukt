#include <flukt/core/units_json.hpp>
#include <flukt/core/definition.hpp>
#include <flukt/core/error.hpp>
#include <flukt/core/expression.hpp>
#include <flukt/io/files.hpp>
#include <flukt/script/lua.hpp>
#include <flukt/sim/callbacks.hpp>

#include <array>
#include <cctype>
#include <charconv>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace flukt {

namespace {

// ---------------------------------------------------------------------------------------------
// Blocks

class ExpressionBlock final : public Block {
public:
    ExpressionBlock(std::string label, Expression expression, const VarRef& target)
        : Block(std::move(label)), expression_(std::move(expression)), out_(target.offset) {
        for (const VarRef& r : expression_.reads()) {
            add_read(r);
        }
        add_write(target);
    }

    void evaluate(EvalContext& ctx) const override {
        ctx.values[out_] = expression_.evaluate(ctx.values);
    }

private:
    Expression expression_;
    int out_;
};

/// An expression of a simple form, evaluated without the stack machine.
template <Expression::Pattern::Kind K>
class SimpleExpressionBlock final : public Block {
public:
    SimpleExpressionBlock(std::string label, const Expression& e, const Expression::Pattern& p,
                          const VarRef& target)
        : Block(std::move(label)), a_(p.a), b_(p.b), k_(p.k), out_(target.offset) {
        for (const VarRef& r : e.reads()) {
            add_read(r);
        }
        add_write(target);
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        using Kind = Expression::Pattern::Kind;
        if constexpr (K == Kind::copy) {
            v[out_] = v[a_];
        } else if constexpr (K == Kind::negate) {
            v[out_] = -v[a_];
        } else if constexpr (K == Kind::scale) {
            v[out_] = k_ * v[a_];
        } else if constexpr (K == Kind::product) {
            v[out_] = v[a_] * v[b_];
        } else if constexpr (K == Kind::sum) {
            v[out_] = v[a_] + v[b_];
        } else {
            v[out_] = v[a_] - v[b_];
        }
    }

private:
    int a_, b_;
    double k_;
    int out_;
};

/// Calls a Lua function with the values of its inputs.
class LuaBlock final : public Block {
public:
    LuaBlock(std::string label, int function, std::vector<VarRef> inputs, const VarRef& target)
        : Block(std::move(label)), function_(function), inputs_(std::move(inputs)),
          out_(target.offset) {
        for (const VarRef& r : inputs_) {
            add_read(r);
        }
        add_write(target);
    }

    void evaluate(EvalContext& ctx) const override {
        ctx.values[out_] = ctx.lua != nullptr ? ctx.lua->evaluate(function_, ctx.values, inputs_)
                                              : std::numeric_limits<double>::quiet_NaN();
    }

private:
    int function_;
    std::vector<VarRef> inputs_;
    int out_;
};

/// Calls a function of the host program with the values of its inputs.
class CallbackBlock final : public Block {
public:
    static constexpr int max_inputs = 64;

    CallbackBlock(std::string label, Callbacks::Function function, std::vector<VarRef> inputs,
                  const VarRef& target)
        : Block(std::move(label)), function_(std::move(function)), inputs_(std::move(inputs)),
          out_(target.offset) {
        for (const VarRef& r : inputs_) {
            add_read(r);
        }
        add_write(target);
    }

    void evaluate(EvalContext& ctx) const override {
        std::array<double, max_inputs> args{};
        std::size_t n = 0;
        for (const VarRef& r : inputs_) {
            for (int k = 0; k < r.size; ++k) {
                args[n++] = ctx.values[r.offset + k];
            }
        }
        try {
            ctx.values[out_] = function_(std::span<const double>(args.data(), n));
        } catch (const std::exception& e) {
            ctx.values[out_] = std::numeric_limits<double>::quiet_NaN();
            if (ctx.error != nullptr && ctx.error->empty()) {
                *ctx.error = label() + " failed: " + e.what();
            }
        }
    }

private:
    Callbacks::Function function_;
    std::vector<VarRef> inputs_;
    int out_;
};

std::unique_ptr<Block> make_expression_block(std::string label, Expression e,
                                             const VarRef& target) {
    using Kind = Expression::Pattern::Kind;
    const Expression::Pattern p = e.pattern();
    switch (p.kind) {
    case Kind::copy:
        return std::make_unique<SimpleExpressionBlock<Kind::copy>>(std::move(label), e, p, target);
    case Kind::negate:
        return std::make_unique<SimpleExpressionBlock<Kind::negate>>(std::move(label), e, p,
                                                                     target);
    case Kind::scale:
        return std::make_unique<SimpleExpressionBlock<Kind::scale>>(std::move(label), e, p, target);
    case Kind::product:
        return std::make_unique<SimpleExpressionBlock<Kind::product>>(std::move(label), e, p,
                                                                      target);
    case Kind::sum:
        return std::make_unique<SimpleExpressionBlock<Kind::sum>>(std::move(label), e, p, target);
    case Kind::difference:
        return std::make_unique<SimpleExpressionBlock<Kind::difference>>(std::move(label), e, p,
                                                                         target);
    case Kind::general:
        break;
    }
    return std::make_unique<ExpressionBlock>(std::move(label), std::move(e), target);
}

class TableBlock final : public Block {
public:
    TableBlock(std::string label, std::shared_ptr<const Table> table, std::vector<VarRef> inputs,
               const VarRef& target, std::vector<std::pair<std::size_t, VarRef>> named = {},
               double scale = 1.0)
        : Block(std::move(label)), table_(std::move(table)), out_(target.offset), scale_(scale) {
        for (const VarRef& r : inputs) {
            inputs_.push_back(r.offset);
            add_read(r);
        }
        if (!named.empty()) {
            node_slots_.assign(table_->values().size(), -1);
            for (const auto& [index, ref] : named) {
                node_slots_[index] = ref.offset;
                add_read(ref);
            }
        }
        add_write(target);
        set_cache_size(table_->dimensions());
    }

    void evaluate(EvalContext& ctx) const override {
        std::array<double, Table::max_dimensions> x;
        const std::size_t n = inputs_.size();
        for (std::size_t i = 0; i < n; ++i) {
            x[i] = ctx.values[inputs_[i]];
        }
        bool outside = false;
        if (node_slots_.empty()) {
            ctx.values[out_] = table_->lookup(x, cache(ctx), outside);
        } else {
            const std::span<const double> v = ctx.values;
            const std::vector<double>& fixed = table_->values();
            ctx.values[out_] =
                table_->interpolate(x, cache(ctx), outside, [&](std::size_t i) {
                    const int slot = node_slots_[i];
                    return slot >= 0 ? scale_ * v[slot] : fixed[i];
                });
        }
        if (outside && ctx.diagnostics != nullptr) {
            ctx.diagnostics->report_outside(this);
        }
    }

    void time_breakpoints(int time_slot, int phase_time_slot, std::vector<double>& absolute,
                          std::vector<double>& relative) const override {
        for (std::size_t i = 0; i < inputs_.size(); ++i) {
            const int slot = inputs_[i];
            if (slot == time_slot || slot == phase_time_slot) {
                const auto& axis = table_->axis(static_cast<int>(i));
                auto& out = slot == time_slot ? absolute : relative;
                out.insert(out.end(), axis.begin(), axis.end());
            }
        }
    }

    std::string explain_outside(std::span<const double> values,
                                const VariableTable& vars) const override {
        std::array<double, Table::max_dimensions> x;
        for (std::size_t i = 0; i < inputs_.size(); ++i) {
            x[i] = values[inputs_[i]];
        }
        const int axis = table_->first_outside(x);
        if (axis < 0) {
            return {};
        }
        const auto ua = static_cast<std::size_t>(axis);
        const auto& a = table_->axis(axis);
        std::ostringstream text;
        text.imbue(std::locale::classic());
        text << "the table of " << label() << " was looked up outside its range: input "
             << vars.name_of_slot(inputs_[ua]) << " = " << x[ua] << " is outside [" << a.front()
             << ", " << a.back()
             << "]. Extend the table, or choose \"out_of_range\": \"clamp\" or \"linear\".";
        return text.str();
    }

private:
    std::shared_ptr<const Table> table_;
    std::vector<int> inputs_;
    int out_;
    double scale_;
    std::vector<int> node_slots_; // per grid point: a variable's slot, or -1 for a fixed value
};

// ---------------------------------------------------------------------------------------------
// Parsing helpers

std::vector<double> number_list(const json& value, const std::string& where) {
    if (!value.is_array()) {
        throw ConfigError(where, "expected a list of numbers, found " + describe_type(value));
    }
    std::vector<double> out;
    out.reserve(value.size());
    for (std::size_t i = 0; i < value.size(); ++i) {
        out.push_back(get_number(value[i], index_path(where, i)));
    }
    return out;
}

void flatten_values(const json& value, std::vector<double>& out, const std::string& where,
                    std::vector<std::pair<std::size_t, std::string>>* names) {
    if (value.is_array()) {
        for (std::size_t i = 0; i < value.size(); ++i) {
            flatten_values(value[i], out, index_path(where, i), names);
        }
    } else if (value.is_string() && names != nullptr) {
        names->emplace_back(out.size(), value.get<std::string>());
        out.push_back(0.0);
    } else if (value.is_string()) {
        throw ConfigError(where, "table values in a file cannot name variables");
    } else {
        out.push_back(get_number(value, where));
    }
}

bool ends_with(const std::string& s, std::string_view suffix) {
    return s.size() >= suffix.size() &&
           s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool parse_cell(std::string_view cell, double& value) {
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
    if (!cell.empty() && cell.front() == '+') {
        cell.remove_prefix(1);
    }
    const auto result = std::from_chars(cell.data(), cell.data() + cell.size(), value);
    return result.ec == std::errc{} && result.ptr == cell.data() + cell.size();
#else
    std::istringstream in{std::string(cell)};
    in.imbue(std::locale::classic());
    in >> value;
    return !in.fail() && in.peek() == std::char_traits<char>::eof();
#endif
}

std::vector<std::string_view> split_cells(std::string_view line) {
    std::vector<std::string_view> cells;
    const bool has_delimiter = line.find_first_of(",;\t") != std::string_view::npos;
    std::size_t i = 0;
    while (i <= line.size()) {
        std::size_t end;
        if (has_delimiter) {
            end = line.find_first_of(",;\t", i);
        } else {
            while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i]))) {
                ++i;
            }
            if (i == line.size()) {
                break;
            }
            end = i;
            while (end < line.size() && !std::isspace(static_cast<unsigned char>(line[end]))) {
                ++end;
            }
        }
        if (end == std::string_view::npos) {
            end = line.size();
        }
        std::string_view cell = line.substr(i, end - i);
        while (!cell.empty() && std::isspace(static_cast<unsigned char>(cell.front()))) {
            cell.remove_prefix(1);
        }
        while (!cell.empty() && std::isspace(static_cast<unsigned char>(cell.back()))) {
            cell.remove_suffix(1);
        }
        cells.push_back(cell);
        i = end + 1;
        if (!has_delimiter && end == line.size()) {
            break;
        }
    }
    // Spreadsheet exports often end lines with a separator.
    while (!cells.empty() && cells.back().empty()) {
        cells.pop_back();
    }
    return cells;
}

} // namespace

// ---------------------------------------------------------------------------------------------

bool is_stored_form(const json& value) {
    return value.is_object() && value.contains("initial");
}

void parse_csv_table(const std::string& text, std::size_t inputs,
                     std::vector<std::vector<double>>& axes, std::vector<double>& values,
                     const std::string& where) {
    if (inputs != 1 && inputs != 2) {
        throw ConfigError(where, "a CSV table has one or two inputs; give tables with " +
                                     std::to_string(inputs) + " inputs inline or as a JSON file");
    }
    std::istringstream in(text);
    std::string line;
    std::size_t line_number = 0;
    bool first_data_row = true;
    axes.assign(inputs, {});
    values.clear();
    std::size_t columns = 0;
    auto fail = [&](const std::string& message) {
        throw ConfigError(where, "line " + std::to_string(line_number) + ": " + message);
    };
    while (std::getline(in, line)) {
        ++line_number;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        std::string_view trimmed = line;
        while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.front()))) {
            trimmed.remove_prefix(1);
        }
        if (trimmed.empty() || trimmed.front() == '#') {
            continue;
        }
        const auto cells = split_cells(trimmed);
        if (inputs == 1) {
            if (cells.size() != 2) {
                fail("expected two columns (input and value), found " +
                     std::to_string(cells.size()));
            }
            double x, v;
            const bool ok = parse_cell(cells[0], x) && parse_cell(cells[1], v);
            if (!ok) {
                if (first_data_row && values.empty()) {
                    first_data_row = false; // a header line
                    continue;
                }
                fail("expected two numbers");
            }
            first_data_row = false;
            axes[0].push_back(x);
            values.push_back(v);
        } else if (first_data_row) {
            // The first row: a corner cell, then the second axis.
            if (cells.size() < 3) {
                fail("the first row of a two-input table holds a corner cell and at least two "
                     "breakpoints of the second input");
            }
            for (std::size_t c = 1; c < cells.size(); ++c) {
                double x;
                if (!parse_cell(cells[c], x)) {
                    fail("'" + std::string(cells[c]) + "' is not a number");
                }
                axes[1].push_back(x);
            }
            columns = cells.size();
            first_data_row = false;
        } else {
            if (cells.size() != columns) {
                fail("expected " + std::to_string(columns) + " columns like the first row, found " +
                     std::to_string(cells.size()));
            }
            double x;
            if (!parse_cell(cells[0], x)) {
                fail("'" + std::string(cells[0]) + "' is not a number");
            }
            axes[0].push_back(x);
            for (std::size_t c = 1; c < cells.size(); ++c) {
                double v;
                if (!parse_cell(cells[c], v)) {
                    fail("'" + std::string(cells[c]) + "' is not a number");
                }
                values.push_back(v);
            }
        }
    }
}

std::shared_ptr<const Table> parse_table(const json& spec, std::size_t inputs,
                                         std::vector<OutOfRange> modes,
                                         const std::vector<double>& input_scale, double value_scale,
                                         const std::string& where, const FileContext& files,
                                         std::vector<std::pair<std::size_t, std::string>>* names,
                                         const std::vector<double>& input_offset,
                                         double value_offset) {
    std::vector<std::vector<double>> axes;
    std::vector<double> values;
    std::string source = where;

    json inline_spec;
    const json* data = &spec;
    if (spec.is_string()) {
        const std::string path = spec.get<std::string>();
        if (files.files == nullptr) {
            throw ConfigError(where, "the table refers to the file '" + path +
                                         "', but no files can be read here");
        }
        std::string content;
        try {
            content = files.files->read(path, files.base_dir);
        } catch (const Error& e) {
            throw ConfigError(where, e.what());
        }
        source = where + " (file '" + path + "')";
        if (ends_with(path, ".json") || ends_with(path, ".jsonc")) {
            inline_spec = parse_json(content, source);
            data = &inline_spec;
        } else {
            parse_csv_table(content, inputs, axes, values, source);
            data = nullptr;
        }
    }
    if (data != nullptr) {
        if (!data->is_object()) {
            throw ConfigError(where,
                              "a table is given as a file name or as an object with \"axes\" "
                              "and \"values\", not as " +
                                  describe_type(*data));
        }
        check_keys(*data, {"axes", "values"}, source);
        if (!data->contains("axes") || !data->contains("values")) {
            throw ConfigError(source, "a table needs both \"axes\" and \"values\"");
        }
        const json& ax = data->at("axes");
        if (!ax.is_array()) {
            throw ConfigError(join_path(source, "axes"),
                              "expected a list with one list of breakpoints per input");
        }
        for (std::size_t i = 0; i < ax.size(); ++i) {
            axes.push_back(number_list(ax[i], index_path(join_path(source, "axes"), i)));
        }
        flatten_values(data->at("values"), values, join_path(source, "values"),
                       data == &spec ? names : nullptr);
    }
    if (axes.size() != inputs) {
        throw ConfigError(source, "the table has " + std::to_string(axes.size()) +
                                      (axes.size() == 1 ? " axis" : " axes") + " but " +
                                      std::to_string(inputs) +
                                      (inputs == 1 ? " input" : " inputs"));
    }
    for (std::size_t a = 0; a < axes.size(); ++a) {
        const double scale = a < input_scale.size() ? input_scale[a] : 1.0;
        const double offset = a < input_offset.size() ? input_offset[a] : 0.0;
        for (double& x : axes[a]) {
            x = x * scale + offset;
        }
    }
    if (value_scale != 1.0 || value_offset != 0.0) {
        for (double& v : values) {
            v = v * value_scale + value_offset;
        }
    }
    try {
        return std::make_shared<const Table>(std::move(axes), std::move(values), std::move(modes));
    } catch (const std::invalid_argument& e) {
        throw ConfigError(source, e.what());
    }
}

ScalarDefinition parse_scalar_definition(const json& value, const std::string& where,
                                         const FileContext& files, const DefinitionUnits& units) {
    ScalarDefinition d;
    d.where = where;
    if (has_unit(value)) {
        if (!units.target) {
            throw ConfigError(where, "the unit wanted here is not known, so a value with a unit "
                                     "cannot be converted; give the number alone");
        }
        const json v = without_unit(value, *units.target, where, units.what);
        if (!v.is_number()) {
            throw ConfigError(join_path(where, "value"), "expected a single number");
        }
        d.kind = ScalarDefinition::Kind::constant;
        d.constant = v.get<double>();
        return d;
    }
    if (value.is_number()) {
        d.kind = ScalarDefinition::Kind::constant;
        d.constant = value.get<double>();
        return d;
    }
    if (value.is_string()) {
        d.kind = ScalarDefinition::Kind::expression;
        d.expression = value.get<std::string>();
        return d;
    }
    if (value.is_object() && value.contains("table")) {
        check_keys(value,
                   {"table", "inputs", "out_of_range", "input_scale", "value_scale", "unit",
                    "input_units"},
                   where);
        if (!value.contains("inputs")) {
            throw ConfigError(where,
                              "a table needs \"inputs\": the variables it is looked up with, "
                              "one per axis, such as [\"aero.mach\"]");
        }
        const json& in = value.at("inputs");
        const std::string in_where = join_path(where, "inputs");
        if (in.is_string()) {
            d.inputs.push_back(in.get<std::string>());
        } else if (in.is_array() && !in.empty()) {
            for (std::size_t i = 0; i < in.size(); ++i) {
                d.inputs.push_back(get_string(in[i], index_path(in_where, i)));
            }
        } else {
            throw ConfigError(in_where, "expected a list of variable names");
        }
        const std::size_t n = d.inputs.size();

        std::vector<OutOfRange> modes(n, OutOfRange::error);
        if (value.contains("out_of_range")) {
            const json& m = value.at("out_of_range");
            const std::string m_where = join_path(where, "out_of_range");
            auto parse_mode = [&](const json& item, const std::string& item_where) {
                OutOfRange mode = OutOfRange::error;
                if (!item.is_string() || !parse_out_of_range(item.get<std::string>(), mode)) {
                    throw ConfigError(item_where, "expected \"error\", \"clamp\" or \"linear\"");
                }
                return mode;
            };
            if (m.is_array()) {
                if (m.size() != n) {
                    throw ConfigError(m_where,
                                      "expected one mode per input (" + std::to_string(n) + ")");
                }
                for (std::size_t i = 0; i < n; ++i) {
                    modes[i] = parse_mode(m[i], index_path(m_where, i));
                }
            } else {
                modes.assign(n, parse_mode(m, m_where));
            }
        }
        std::vector<double> input_scale;
        std::vector<double> input_offset;
        if (value.contains("input_units")) {
            const std::string u_where = join_path(where, "input_units");
            if (value.contains("input_scale")) {
                throw ConfigError(u_where, "give \"input_units\" or \"input_scale\", not both");
            }
            const json& u = value.at("input_units");
            std::vector<std::string> given;
            if (u.is_string() && n == 1) {
                given.push_back(u.get<std::string>());
            } else if (u.is_array() && u.size() == n) {
                for (std::size_t i = 0; i < n; ++i) {
                    given.push_back(get_string(u[i], index_path(u_where, i)));
                }
            } else {
                throw ConfigError(u_where, "expected the unit of each input's breakpoints (" +
                                               std::to_string(n) + "), such as [\"ft\"]");
            }
            for (std::size_t i = 0; i < n; ++i) {
                const std::string i_where = n == 1 && u.is_string() ? u_where : index_path(u_where, i);
                const auto unit = units.input ? units.input(d.inputs[i]) : std::nullopt;
                if (!unit) {
                    throw ConfigError(i_where, "the unit of '" + d.inputs[i] +
                                                   "' is not known here");
                }
                try {
                    const Conversion c = conversion(given[i], *unit);
                    input_scale.push_back(c.a);
                    input_offset.push_back(c.b);
                } catch (const Error& e) {
                    throw ConfigError(i_where, std::string(e.what()) + " (the unit of '" +
                                                   d.inputs[i] + "')");
                }
            }
        }
        if (value.contains("input_scale")) {
            const json& s = value.at("input_scale");
            const std::string s_where = join_path(where, "input_scale");
            if (s.is_number() && n == 1) {
                input_scale.push_back(s.get<double>());
            } else {
                input_scale = number_list(s, s_where);
                if (input_scale.size() != n) {
                    throw ConfigError(s_where, "expected one scale factor per input (" +
                                                   std::to_string(n) + ")");
                }
            }
        }
        double value_scale = 1.0;
        double value_offset = 0.0;
        if (value.contains("value_scale")) {
            value_scale = get_number(value.at("value_scale"), join_path(where, "value_scale"));
        }
        if (value.contains("unit")) {
            const std::string u_where = join_path(where, "unit");
            if (value.contains("value_scale")) {
                throw ConfigError(u_where, "give \"unit\" or \"value_scale\", not both");
            }
            if (!units.target) {
                throw ConfigError(u_where, "the unit wanted here is not known, so the table's "
                                           "values cannot be converted");
            }
            try {
                const Conversion c = conversion(get_string(value.at("unit"), u_where),
                                                *units.target);
                value_scale = c.a;
                value_offset = c.b;
            } catch (const Error& e) {
                throw ConfigError(u_where, std::string(e.what()) + " (the unit of the variable "
                                                                   "the table defines)");
            }
        }
        d.kind = ScalarDefinition::Kind::table;
        d.table = parse_table(value.at("table"), n, std::move(modes), input_scale, value_scale,
                              join_path(where, "table"), files, &d.value_names, input_offset,
                              value_offset);
        if (value_offset != 0.0 && !d.value_names.empty()) {
            throw ConfigError(join_path(where, "unit"),
                              "a table whose values are variables cannot take a unit with "
                              "another zero (such as degC); give its values in " +
                                  *units.target);
        }
        d.value_scale = value_scale;
        return d;
    }
    if (value.is_object() && (value.contains("lua") || value.contains("callback"))) {
        const bool lua = value.contains("lua");
        const char* key = lua ? "lua" : "callback";
        check_keys(value, {key, "inputs"}, where);
        const std::string fw = join_path(where, key);
        d.kind = lua ? ScalarDefinition::Kind::lua : ScalarDefinition::Kind::callback;
        d.expression = get_string(value.at(key), fw);
        if (d.expression.empty()) {
            throw ConfigError(fw, lua ? "expected the name of a Lua function, or a function"
                                      : "expected the name of a callback");
        }
        if (value.contains("inputs")) {
            const json& in = value.at("inputs");
            const std::string in_where = join_path(where, "inputs");
            if (in.is_string()) {
                d.inputs.push_back(in.get<std::string>());
            } else if (in.is_array()) {
                for (std::size_t i = 0; i < in.size(); ++i) {
                    d.inputs.push_back(get_string(in[i], index_path(in_where, i)));
                }
            } else {
                throw ConfigError(in_where, "expected a list of variable names");
            }
        }
        return d;
    }
    if (is_stored_form(value)) {
        throw ConfigError(where, "a stored value ({\"initial\": ...}) is not allowed here");
    }
    throw ConfigError(where, "expected a number, a value with a unit ({\"value\": ..., "
                             "\"unit\": ...}), an expression in a string, a table "
                             "({\"table\": ..., \"inputs\": [...]}) or a Lua function "
                             "({\"lua\": ..., \"inputs\": [...]}), found " +
                                 describe_type(value));
}

CompiledDefinition compile_definition(const ScalarDefinition& d, const VarRef& target,
                                      const VariableTable& vars, std::string label, LuaSetup* lua,
                                      const Callbacks* callbacks) {
    CompiledDefinition out;
    switch (d.kind) {
    case ScalarDefinition::Kind::constant:
        out.constant = d.constant;
        return out;
    case ScalarDefinition::Kind::expression: {
        Expression e = Expression::compile(d.expression, vars, d.where);
        if (e.is_constant()) {
            out.constant = e.constant_value();
        } else {
            out.block = make_expression_block(std::move(label), std::move(e), target);
        }
        return out;
    }
    case ScalarDefinition::Kind::table: {
        std::vector<VarRef> inputs;
        for (std::size_t i = 0; i < d.inputs.size(); ++i) {
            const std::string w = index_path(join_path(d.where, "inputs"), i);
            const VarRef r = vars.resolve(d.inputs[i], w);
            if (r.size != 1) {
                throw ConfigError(w, "a table input must be a single number, but '" + d.inputs[i] +
                                         "' is a " +
                                         std::string(to_string(vars[r.variable].shape)) +
                                         "; use one of its components");
            }
            inputs.push_back(r);
        }
        std::vector<std::pair<std::size_t, VarRef>> named;
        for (const auto& [index, name] : d.value_names) {
            const std::string w = join_path(d.where, "table.values");
            const VarRef r = vars.resolve(name, w);
            if (vars[r.variable].origin != Origin::stored || r.size != 1) {
                throw ConfigError(w, "a table value given by name must be a stored variable "
                                     "({\"initial\": ...}), but '" +
                                         name + "' is not");
            }
            named.emplace_back(index, r);
        }
        out.block = std::make_unique<TableBlock>(std::move(label), d.table, std::move(inputs),
                                                 target, std::move(named), d.value_scale);
        return out;
    }
    case ScalarDefinition::Kind::lua: {
        if (lua == nullptr) {
            throw ConfigError(d.where, "a Lua function cannot be used here");
        }
        std::vector<VarRef> inputs;
        for (std::size_t i = 0; i < d.inputs.size(); ++i) {
            inputs.push_back(
                vars.resolve(d.inputs[i], index_path(join_path(d.where, "inputs"), i)));
        }
        const int function = lua->add_function(d.expression, join_path(d.where, "lua"));
        out.block =
            std::make_unique<LuaBlock>(std::move(label), function, std::move(inputs), target);
        return out;
    }
    case ScalarDefinition::Kind::callback: {
        const std::string fw = join_path(d.where, "callback");
        const auto found = callbacks != nullptr ? callbacks->functions.find(d.expression)
                                                : decltype(callbacks->functions.end()){};
        if (callbacks == nullptr || found == callbacks->functions.end()) {
            std::vector<std::string> names;
            if (callbacks != nullptr) {
                for (const auto& [name, f] : callbacks->functions) {
                    names.push_back(name);
                }
            }
            throw ConfigError(fw, "no callback function named '" + d.expression +
                                      "' was given to the setup." +
                                      did_you_mean(d.expression, names));
        }
        std::vector<VarRef> inputs;
        int count = 0;
        for (std::size_t i = 0; i < d.inputs.size(); ++i) {
            inputs.push_back(
                vars.resolve(d.inputs[i], index_path(join_path(d.where, "inputs"), i)));
            count += inputs.back().size;
        }
        if (count > CallbackBlock::max_inputs) {
            throw ConfigError(join_path(d.where, "inputs"),
                              "a callback takes at most " +
                                  std::to_string(CallbackBlock::max_inputs) + " values");
        }
        out.block = std::make_unique<CallbackBlock>(std::move(label), found->second,
                                                    std::move(inputs), target);
        return out;
    }
    }
    return out;
}

} // namespace flukt

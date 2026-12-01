#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// The shape of a variable's value.
enum class Shape : std::uint8_t {
    scalar, ///< one number
    vec3,   ///< three numbers, components x, y, z
    quat,   ///< four numbers, components w, x, y, z
    mat3    ///< nine numbers, row by row, components xx, xy, xz, yx, ..., zz
};

constexpr int size_of(Shape shape) noexcept {
    switch (shape) {
    case Shape::scalar:
        return 1;
    case Shape::vec3:
        return 3;
    case Shape::quat:
        return 4;
    case Shape::mat3:
        return 9;
    }
    return 1;
}

std::string_view to_string(Shape shape) noexcept;

/// How a variable gets its value.
enum class Origin : std::uint8_t {
    computed, ///< Computed by a model.
    defined,  ///< Defined in the configuration: number, expression, table, ...
    stored    ///< Kept by the simulation: integrated, or changed by one-time assignments.
};

std::string_view to_string(Origin origin) noexcept;

struct VariableInfo {
    std::string name;
    Shape shape = Shape::scalar;
    Origin origin = Origin::computed;
    std::string unit;
    std::string description;
    int offset = -1; ///< Index of the first value in the value array.
};

/// A resolved reference to a variable, or to one component of it.
struct VarRef {
    int variable = -1;  ///< Index in the variable table.
    int offset = -1;    ///< Index of the first referenced value in the value array.
    int size = 0;       ///< Number of values referenced.
    int component = -1; ///< Component index, or -1 for the whole variable.

    bool valid() const noexcept { return variable >= 0; }
};

/// All variables of a model, with their positions in the flat value array.
///
/// Names are resolved here once, at setup. During a run only offsets are used.
class VariableTable {
public:
    /// Adds a variable and returns its index. Throws ConfigError if the name is invalid or taken.
    int add(std::string name, Shape shape, Origin origin, std::string unit = {},
            std::string description = {});

    /// The index of a variable, or -1. Does not resolve components.
    int find(std::string_view name) const noexcept;

    const VariableInfo& operator[](int index) const {
        return vars_[static_cast<std::size_t>(index)];
    }
    int count() const noexcept { return static_cast<int>(vars_.size()); }

    /// The total number of values of all variables.
    int value_count() const noexcept { return values_; }

    /// A reference to a whole variable.
    VarRef ref(int index) const;

    /// Resolves "name" or "name.component" (such as "state.velocity.z"). Returns nothing if
    /// there is no such variable or component.
    std::optional<VarRef> try_resolve(std::string_view name) const;

    /// Like try_resolve, but throws ConfigError with a suggestion if the name is unknown.
    VarRef resolve(std::string_view name, const std::string& where) const;

    /// The name of a reference, such as "state.velocity.z".
    std::string name_of(const VarRef& ref) const;

    /// The name of the variable or component that holds a value slot.
    std::string name_of_slot(int slot) const;

    /// All variable names, in the order they were added.
    std::vector<std::string> names() const;

    void set_origin(int index, Origin origin);

    /// Component names of a shape, such as {"x", "y", "z"} for a 3-vector. Empty for scalars.
    static const std::vector<std::string>& component_names(Shape shape);

    /// True for words that may not be used as a variable name because expressions use them,
    /// such as "pi", "sin" or "if".
    static bool is_reserved(std::string_view name);

private:
    std::vector<VariableInfo> vars_;
    std::map<std::string, int, std::less<>> index_;
    std::vector<int> slot_owner_; // variable index per value slot
    int values_ = 0;
};

} // namespace flukt

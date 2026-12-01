#include <flukt/core/error.hpp>
#include <flukt/core/variables.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <utility>

namespace flukt {

namespace {

const std::vector<std::string> no_components{};
const std::vector<std::string> vec3_components{"x", "y", "z"};
const std::vector<std::string> quat_components{"w", "x", "y", "z"};
const std::vector<std::string> mat3_components{"xx", "xy", "xz", "yx", "yy",
                                               "yz", "zx", "zy", "zz"};

// Function and constant names used by expressions.
constexpr std::array<std::string_view, 32> reserved_words{
    "pi",    "if",   "and",  "or",    "not", "sin", "cos",   "tan",  "asin",  "acos",  "atan",
    "atan2", "sinh", "cosh", "tanh",  "exp", "log", "log10", "sqrt", "abs",   "floor", "ceil",
    "sign",  "min",  "max",  "hypot", "pow", "mod", "clamp", "true", "false", "inf"};

bool valid_segment(std::string_view s) {
    if (s.empty() || !(std::isalpha(static_cast<unsigned char>(s[0])) || s[0] == '_')) {
        return false;
    }
    return std::all_of(s.begin(), s.end(), [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
    });
}

bool valid_name(std::string_view name) {
    std::size_t start = 0;
    while (true) {
        const std::size_t dot = name.find('.', start);
        const std::string_view segment =
            name.substr(start, dot == std::string_view::npos ? dot : dot - start);
        if (!valid_segment(segment)) {
            return false;
        }
        if (dot == std::string_view::npos) {
            return true;
        }
        start = dot + 1;
    }
}

} // namespace

std::string_view to_string(Shape shape) noexcept {
    switch (shape) {
    case Shape::scalar:
        return "scalar";
    case Shape::vec3:
        return "3-vector";
    case Shape::quat:
        return "quaternion";
    case Shape::mat3:
        return "3x3 matrix";
    }
    return "scalar";
}

std::string_view to_string(Origin origin) noexcept {
    switch (origin) {
    case Origin::computed:
        return "computed";
    case Origin::defined:
        return "defined";
    case Origin::stored:
        return "stored";
    }
    return "computed";
}

const std::vector<std::string>& VariableTable::component_names(Shape shape) {
    switch (shape) {
    case Shape::scalar:
        return no_components;
    case Shape::vec3:
        return vec3_components;
    case Shape::quat:
        return quat_components;
    case Shape::mat3:
        return mat3_components;
    }
    return no_components;
}

bool VariableTable::is_reserved(std::string_view name) {
    return std::find(reserved_words.begin(), reserved_words.end(), name) != reserved_words.end();
}

int VariableTable::add(std::string name, Shape shape, Origin origin, std::string unit,
                       std::string description) {
    if (!valid_name(name)) {
        throw ConfigError("", "'" + name +
                                  "' is not a valid variable name. Names consist of parts "
                                  "separated by dots; each part starts with a letter or underscore "
                                  "and contains only letters, digits and underscores.");
    }
    if (is_reserved(name)) {
        throw ConfigError("",
                          "'" + name + "' cannot be a variable name, because expressions use it");
    }
    if (find(name) >= 0) {
        throw ConfigError("", "there is already a variable named '" + name + "'");
    }
    // A name must not be confused with a component of another variable, or the reverse.
    const std::size_t dot = name.rfind('.');
    if (dot != std::string::npos) {
        const int parent = find(std::string_view(name).substr(0, dot));
        if (parent >= 0) {
            const auto& comps = component_names(vars_[static_cast<std::size_t>(parent)].shape);
            if (std::find(comps.begin(), comps.end(), name.substr(dot + 1)) != comps.end()) {
                throw ConfigError("", "'" + name +
                                          "' cannot be a variable name, because it is a "
                                          "component of '" +
                                          name.substr(0, dot) + "'");
            }
        }
    }
    for (const std::string& c : component_names(shape)) {
        if (find(name + "." + c) >= 0) {
            throw ConfigError("", "'" + name + "' cannot be a " + std::string(to_string(shape)) +
                                      ", because '" + name + "." + c + "' already exists");
        }
    }

    VariableInfo info;
    info.name = std::move(name);
    info.shape = shape;
    info.origin = origin;
    info.unit = std::move(unit);
    info.description = std::move(description);
    info.offset = values_;
    const int index = count();
    index_.emplace(info.name, index);
    values_ += size_of(shape);
    slot_owner_.resize(static_cast<std::size_t>(values_), index);
    vars_.push_back(std::move(info));
    return index;
}

int VariableTable::find(std::string_view name) const noexcept {
    const auto it = index_.find(name);
    return it == index_.end() ? -1 : it->second;
}

VarRef VariableTable::ref(int index) const {
    const VariableInfo& v = (*this)[index];
    return VarRef{index, v.offset, size_of(v.shape), -1};
}

std::optional<VarRef> VariableTable::try_resolve(std::string_view name) const {
    if (const int whole = find(name); whole >= 0) {
        return ref(whole);
    }
    const std::size_t dot = name.rfind('.');
    if (dot == std::string_view::npos) {
        return std::nullopt;
    }
    const int parent = find(name.substr(0, dot));
    if (parent < 0) {
        return std::nullopt;
    }
    const VariableInfo& v = (*this)[parent];
    const auto& comps = component_names(v.shape);
    const auto it = std::find(comps.begin(), comps.end(), name.substr(dot + 1));
    if (it == comps.end()) {
        return std::nullopt;
    }
    const int component = static_cast<int>(it - comps.begin());
    return VarRef{parent, v.offset + component, 1, component};
}

VarRef VariableTable::resolve(std::string_view name, const std::string& where) const {
    if (auto r = try_resolve(name)) {
        return *r;
    }
    // A known variable with an unknown component gets a more specific message.
    const std::size_t dot = name.rfind('.');
    if (dot != std::string_view::npos) {
        const int parent = find(name.substr(0, dot));
        if (parent >= 0) {
            const VariableInfo& v = (*this)[parent];
            const auto& comps = component_names(v.shape);
            std::string list;
            for (const auto& c : comps) {
                list += (list.empty() ? "" : ", ") + c;
            }
            throw ConfigError(where, "'" + v.name + "' is a " + std::string(to_string(v.shape)) +
                                         (comps.empty() ? " and has no components"
                                                        : "; its components are " + list));
        }
    }
    throw ConfigError(where, "unknown variable '" + std::string(name) + "'." +
                                 did_you_mean(name, names()));
}

std::string VariableTable::name_of(const VarRef& r) const {
    const VariableInfo& v = (*this)[r.variable];
    if (r.component < 0) {
        return v.name;
    }
    return v.name + "." + component_names(v.shape)[static_cast<std::size_t>(r.component)];
}

std::string VariableTable::name_of_slot(int slot) const {
    const int owner = slot_owner_[static_cast<std::size_t>(slot)];
    const VariableInfo& v = (*this)[owner];
    if (v.shape == Shape::scalar) {
        return v.name;
    }
    return v.name + "." + component_names(v.shape)[static_cast<std::size_t>(slot - v.offset)];
}

std::vector<std::string> VariableTable::names() const {
    std::vector<std::string> out;
    out.reserve(vars_.size());
    for (const auto& v : vars_) {
        out.push_back(v.name);
    }
    return out;
}

void VariableTable::set_origin(int index, Origin origin) {
    vars_[static_cast<std::size_t>(index)].origin = origin;
}

} // namespace flukt

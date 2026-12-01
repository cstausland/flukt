#include <flukt/core/error.hpp>
#include <flukt/sim/action.hpp>

namespace flukt {

std::string ActionContext::name_of(const VarRef& r) const {
    const VariableTable& vars = host_.action_variables();
    return r.size == 1 ? vars.name_of_slot(r.offset) : vars[r.variable].name;
}

VarRef ActionContext::variable(std::string_view name) const {
    const VariableTable& vars = host_.action_variables();
    const auto r = vars.try_resolve(name);
    if (!r) {
        throw Error("unknown variable '" + std::string(name) + "'." +
                    did_you_mean(name, vars.names()));
    }
    return *r;
}

double ActionContext::get(const VarRef& ref) const {
    if (ref.size != 1) {
        throw Error("'" + name_of(ref) + "' has " + std::to_string(ref.size) +
                    " values; use get_values, or name one component");
    }
    return host_.action_read(ref)[0];
}

std::vector<double> ActionContext::get_values(std::string_view name) const {
    const VarRef r = variable(name);
    const std::span<const double> v = host_.action_read(r);
    return {v.begin(), v.end()};
}

void ActionContext::set(const VarRef& ref, double value) {
    if (ref.size != 1) {
        throw Error("'" + name_of(ref) + "' has " + std::to_string(ref.size) +
                    " values; use set_values, or name one component");
    }
    host_.action_write(ref, std::span<const double>(&value, 1));
}

void ActionContext::set_values(std::string_view name, std::span<const double> values) {
    const VarRef r = variable(name);
    if (static_cast<int>(values.size()) != r.size) {
        throw Error("'" + name_of(r) + "' takes " + std::to_string(r.size) + " values, not " +
                    std::to_string(values.size()));
    }
    host_.action_write(r, values);
}

} // namespace flukt

#pragma once

// What actions and controllers see of the simulation at the moment they run.

#include <flukt/core/variables.hpp>

#include <initializer_list>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// The simulation at the moment an action or a controller runs. The simulation implements it;
/// Lua actions, controllers and ActionContext use it. Every function may throw flukt::Error.
class ActionHost {
public:
    virtual ~ActionHost() = default;
    virtual const VariableTable& action_variables() const = 0;
    /// The current values of a variable. Throws if it has no value in the current phase.
    virtual std::span<const double> action_read(const VarRef& ref) = 0;
    /// Assigns a stored variable. Throws if it cannot be assigned. The assignment takes effect
    /// for the simulation, as one jump, when the action or controller returns.
    virtual void action_write(const VarRef& ref, std::span<const double> values) = 0;
    virtual double action_time() const = 0;
    virtual const std::string& action_phase() const = 0;
    virtual void action_log(const std::string& text) = 0;
    /// Ends the run, as finished, once the action or controller returns.
    virtual void action_stop(const std::string& reason) = 0;
};

/// What a controller written in C++ or Python can do when it runs: read any variable, assign
/// stored variables, write to the event log and end the run. Valid only during the call.
class ActionContext {
public:
    explicit ActionContext(ActionHost& host) : host_(host) {}

    double time() const { return host_.action_time(); }
    const std::string& phase() const { return host_.action_phase(); }

    /// Resolves a variable name once, for repeated use. Throws flukt::Error if it is unknown.
    VarRef variable(std::string_view name) const;

    /// The value of a scalar variable or one component.
    double get(const VarRef& ref) const;
    double get(std::string_view name) const { return get(variable(name)); }
    /// All values of a variable: three for a vector, and so on.
    std::vector<double> get_values(std::string_view name) const;

    /// Assigns a stored scalar variable or one component.
    void set(const VarRef& ref, double value);
    void set(std::string_view name, double value) { set(variable(name), value); }
    /// Assigns all values of a stored variable.
    void set_values(std::string_view name, std::span<const double> values);
    void set_values(std::string_view name, std::initializer_list<double> values) {
        set_values(name, std::span<const double>(values.begin(), values.size()));
    }

    void log(const std::string& text) { host_.action_log(text); }
    void stop(const std::string& reason) { host_.action_stop(reason); }

private:
    std::string name_of(const VarRef& ref) const;
    ActionHost& host_;
};

} // namespace flukt

#pragma once

// Functions that the program setting up a configuration supplies, for {"callback": name}.

#include <flukt/sim/action.hpp>

#include <cstddef>
#include <functional>
#include <map>
#include <span>
#include <string>

namespace flukt {

/// Functions supplied by the host program, named in the configuration with "callback".
struct Callbacks {
    /// For definitions, {"callback": name, "inputs": [...]}: the values of the inputs (all
    /// components, in order) give the value. Called at every integrator stage where the value is
    /// needed, so it must be a pure function of its inputs. It may throw; the run then fails.
    using Function = std::function<double(std::span<const double> inputs)>;
    /// For controllers, {"callback": name, "rate": ...}: runs the controller and returns the time
    /// until it runs next, or NaN to keep its schedule. It may throw; the run then fails.
    using Controller = std::function<double(ActionContext& context)>;

    std::map<std::string, Function, std::less<>> functions{};
    std::map<std::string, Controller, std::less<>> controllers{};
};

} // namespace flukt

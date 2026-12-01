#pragma once

#include <flukt/io/json.hpp>
#include <flukt/math/matrix.hpp>

#include <complex>
#include <map>
#include <string>
#include <vector>

namespace flukt {

/// What Simulation::linearize linearizes. See docs/analysis.md.
struct LinearizeOptions {
    /// Stored variables (or components) whose changes enter as inputs u: the columns of B and D.
    std::vector<std::string> inputs{};
    /// Any variables (or components) whose changes are the outputs y: the rows of C and D.
    std::vector<std::string> outputs{};
    /// The coordinates x of the state. Empty: the states integrated in the current phase, with
    /// the attitude as three small rotations of the body about its own axes
    /// (state.rotation.x, .y, .z). A list of such names keeps the other states fixed. Or as many
    /// variables as there are such states (such as aero.airspeed, aero.alpha, body.pitch, ...):
    /// the model in those coordinates.
    std::vector<std::string> states{};
    /// Perturbation sizes by the name of a state coordinate or input; a vector's name applies
    /// to its components. Default 1e-6 max(|value|, 1).
    std::map<std::string, double> steps{};
};

/// Options from JSON: {"inputs": [...], "outputs": [...], "states": [...], "steps": {name:
/// size}}, each optional. Throws flukt::Error for other keys or values of the wrong kind.
LinearizeOptions linearize_options(const json& options);

/// A linear model of the motion near the current point:
///   dx/dt = A x + B u,   y = C x + D u,
/// for small changes x, u and y from the values at the point.
struct LinearModel {
    double time = 0.0;
    std::string phase;
    std::vector<std::string> states, inputs, outputs;
    Matrix a, b, c, d;
    /// Estimated errors of the elements, from the differences with two perturbation sizes.
    Matrix a_error, b_error, c_error, d_error;
    /// The eigenvalues of A.
    std::vector<std::complex<double>> eigenvalues;

    json to_json() const;
};

/// The sensitivities of a run from the time they started (Simulation::sensitivities):
///   dx(t) = state_transition dx(t0) + parameter_sensitivity dp
/// for small changes dx(t0) of the state when they started and dp of the parameters. The
/// state is in the minimal form of LinearModel: the attitude as three small rotations.
struct Sensitivities {
    double start_time = 0.0;
    double time = 0.0;
    std::vector<std::string> states, parameters;
    Matrix state_transition;      ///< states x states
    Matrix parameter_sensitivity; ///< states x parameters
    /// Switches whose effect could not be differentiated, and other remarks.
    std::vector<std::string> notes;

    json to_json() const;
};

/// What a simulation keeps to carry its sensitivities along (internal).
struct SensitivityState {
    bool active = false;
    double start_time = 0.0;
    std::vector<std::string> states, parameters;
    std::vector<int> parameter_slots;
    std::vector<double> parameter_values; ///< Their values when last looked at.
    std::vector<char> held;               ///< Per parameter: not assigned since the start.
    Matrix m;                             ///< [state_transition parameter_sensitivity]
    std::vector<std::string> notes;
};

namespace detail {
/// What a switch (an event or the end of a phase) needs from before it, for the sensitivities.
struct PendingSwitch {
    double t = 0.0;
    long long entries = 0;       ///< Phase entries before the switch.
    Matrix h, hp;                ///< The jump of the state, by the state and by the parameters.
    std::vector<double> f_minus; ///< The state's rate before the switch.
    std::vector<double> d, d_p;  ///< The switching time, by the state and by the parameters.
    std::vector<char> held;
};
} // namespace detail

/// The modes of a set of eigenvalues, for printing: each real eigenvalue, and each complex
/// pair once, with its natural frequency, damping ratio, period, time constant or time to
/// double. Sorted from the slowest to the fastest.
json describe_modes(const std::vector<std::complex<double>>& eigenvalues);

} // namespace flukt

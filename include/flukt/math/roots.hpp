#pragma once

#include <algorithm>
#include <cmath>
#include <type_traits>

namespace flukt {

/// A function of time that gives a number, such as a condition's value along a step.
template <class F>
concept ScalarFunction = std::is_invocable_r_v<double, F&, double>;

/// A function of time that says whether something holds.
template <class F>
concept TimePredicate = std::is_invocable_r_v<bool, F&, double>;

/// Locates where a condition becomes true, for event location on the integrator's dense output.
///
/// The condition is "g(t) >= 0", or "g(t) > 0" when `strict`. It must be false at `t_false` and
/// true at `t_true`. The result is a time on the true side, at most `tolerance` from a time on
/// the false side. Uses the Anderson-Bjorck variant of regula falsi, which keeps a bracket at
/// every step and converges superlinearly, with bisection as a safeguard.
template <ScalarFunction G>
double locate_crossing(G&& g, double t_false, double g_false, double t_true, double g_true,
                       bool strict, double tolerance, int max_iterations = 200) {
    auto holds = [strict](double value) {
        return strict ? value > 0.0 : value >= 0.0;
    };
    double a = t_false, fa = g_false; // false side
    double b = t_true, fb = g_true;   // true side
    int last_side = 0;                // +1 if the true end moved last, -1 if the false end did
    for (int iteration = 0; iteration < max_iterations; ++iteration) {
        const double width = std::abs(b - a);
        if (width <= tolerance) {
            break;
        }
        double c;
        const double denominator = fb - fa;
        if (denominator != 0.0 && std::isfinite(denominator)) {
            c = b - fb * (b - a) / denominator;
        } else {
            c = 0.5 * (a + b);
        }
        // Keep the new point clearly inside the bracket, or bisect.
        const double lo = std::min(a, b), hi = std::max(a, b);
        const double margin = 0.25 * tolerance;
        if (!(c > lo + margin && c < hi - margin)) {
            c = 0.5 * (a + b);
        }
        const double fc = g(c);
        // When the same end is kept twice in a row, scale its value down so that the next
        // secant moves it (Anderson-Bjorck). Otherwise this is plain regula falsi.
        if (holds(fc)) {
            if (last_side == 1) {
                double m = fb != 0.0 ? 1.0 - fc / fb : 0.5;
                fa *= m > 0.0 ? m : 0.5;
            }
            b = c;
            fb = fc;
            last_side = 1;
        } else {
            if (last_side == -1) {
                double m = fa != 0.0 ? 1.0 - fc / fa : 0.5;
                fb *= m > 0.0 ? m : 0.5;
            }
            a = c;
            fa = fc;
            last_side = -1;
        }
    }
    return b;
}

/// Locates where a true/false condition switches from false (at `t_false`) to true (at
/// `t_true`), by bisection. Returns a time on the true side, at most `tolerance` from a time on
/// the false side.
template <TimePredicate P>
double locate_switch(P&& is_true, double t_false, double t_true, double tolerance,
                     int max_iterations = 200) {
    double a = t_false, b = t_true;
    for (int iteration = 0; iteration < max_iterations && std::abs(b - a) > tolerance;
         ++iteration) {
        const double c = 0.5 * (a + b);
        if (is_true(c)) {
            b = c;
        } else {
            a = c;
        }
    }
    return b;
}

} // namespace flukt

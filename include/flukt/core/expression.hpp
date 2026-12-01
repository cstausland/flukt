#pragma once

#include <flukt/core/variables.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// A mathematical expression of variables, compiled once at setup into a short list of
/// instructions for a small stack machine.
///
/// The language: numbers; variable names, including components such as state.velocity.z;
/// the constants pi, true, false and inf; the operators + - * / ^ (power, right-associative),
/// comparisons < <= > >= == !=, logical && || ! (or the words and, or, not), and parentheses;
/// the functions sin cos tan asin acos atan atan2 sinh cosh tanh exp log log10 sqrt abs floor
/// ceil sign min max hypot pow mod clamp, and if(condition, a, b).
///
/// Comparisons and logical operators give 1 for true and 0 for false. Every expression gives
/// one number. Constant parts are computed at setup.
class Expression {
public:
    /// The constant expression 0.
    Expression();

    /// Compiles `text`, resolving variable names in `vars`. Throws ConfigError, located at
    /// `where`, if the text is malformed or uses unknown names.
    static Expression compile(std::string_view text, const VariableTable& vars,
                              const std::string& where);

    /// An expression that always gives `value`.
    static Expression constant(double value);

    double evaluate(std::span<const double> values) const noexcept;

    bool is_constant() const noexcept;
    /// The value of a constant expression.
    double constant_value() const noexcept;

    /// The variables the expression reads, each once.
    const std::vector<VarRef>& reads() const noexcept { return reads_; }

    /// The value slots the expression's load instructions read, in the order they run (a slot
    /// read twice appears twice). With rate(), they let a caller give the rate of change of
    /// each value read.
    std::vector<int> load_slots() const;
    /// The rate of change of the expression's value, given the values and, in `load_rates`,
    /// the rate of change of the value each load instruction reads (see load_slots). The rules
    /// of differentiation, with these choices where the expression is not smooth: comparisons,
    /// logical operators, floor, ceil and sign have rate zero; if() follows the branch taken,
    /// min, max and clamp the argument chosen; abs uses the sign of its argument.
    double rate(std::span<const double> values, std::span<const double> load_rates) const noexcept;
    const std::string& text() const noexcept { return text_; }

    enum class Op : std::uint8_t {
        push,
        load,
        neg,
        logical_not,
        add,
        sub,
        mul,
        div,
        pow,
        lt,
        le,
        gt,
        ge,
        eq,
        ne,
        logical_and,
        logical_or,
        select,
        call1,
        call2,
        call3
    };
    struct Instr {
        Op op;
        std::int32_t arg;
    };

    static constexpr int max_stack = 32;

    /// Common simple forms, which blocks evaluate directly without the stack machine.
    struct Pattern {
        enum class Kind : std::uint8_t { general, copy, negate, scale, product, sum, difference };
        Kind kind = Kind::general;
        int a = -1; ///< Offset of the first variable.
        int b = -1; ///< Offset of the second variable.
        double k = 0.0;
    };
    /// Recognises "x", "-x", "k * x", "x * k", "x * y", "x + y" and "x - y".
    Pattern pattern() const noexcept;

private:
    friend class ExpressionBuilder;

    std::string text_;
    std::vector<Instr> code_;
    std::vector<double> constants_;
    std::vector<VarRef> reads_;
};

/// A condition such as "geo.altitude <= 0", used for phase ends, events and stop conditions.
///
/// A single comparison becomes a continuous function g whose sign decides the condition, so
/// that the time it becomes true can be found by root finding. Any other condition, such as a
/// combination with &&, gives g = 1 when true and -1 when false, located by bisection.
class Condition {
public:
    Condition() = default;

    /// Compiles a condition. Throws ConfigError, located at `where`, if it is malformed, or if
    /// it is a comparison with == or !=, which a continuous simulation cannot hit exactly.
    static Condition compile(std::string_view text, const VariableTable& vars,
                             const std::string& where);

    /// The value whose sign decides the condition.
    double value(std::span<const double> values) const noexcept { return g_.evaluate(values); }
    /// Whether the condition holds for a value of g.
    bool holds(double g) const noexcept { return strict_ ? g > 0.0 : g >= 0.0; }
    bool is_true(std::span<const double> values) const noexcept { return holds(value(values)); }

    /// True for a single comparison, which can be located by root finding.
    bool is_comparison() const noexcept { return comparison_; }
    bool strict() const noexcept { return strict_; }

    /// For a condition of the form "v >= c" (or "v > c", "c <= v", "c < v") where v is a whole
    /// scalar variable and c is a constant: the variable and the constant. The simulation uses
    /// this to stop exactly at times such as "phase.time >= 6".
    struct Threshold {
        int variable;
        double value;
    };
    const std::optional<Threshold>& rising_threshold() const noexcept { return threshold_; }

    const std::vector<VarRef>& reads() const noexcept { return g_.reads(); }
    const std::string& text() const noexcept { return text_; }

private:
    friend class ExpressionBuilder;

    Expression g_;
    bool comparison_ = false;
    bool strict_ = false;
    std::optional<Threshold> threshold_;
    std::string text_;
};

} // namespace flukt

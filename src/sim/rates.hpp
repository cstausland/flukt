#pragma once

// The rates of change of defined variables, by forward differentiation through their
// definitions: expressions and tables of variables whose rates are known (time, integrated
// variables, stored values). The equations of motion use them for the rates of the vehicle's
// centre of mass and inertia.

#include <flukt/core/block.hpp>
#include <flukt/core/expression.hpp>
#include <flukt/math/table.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace flukt::detail {

/// Where the rate of change of a value comes from.
struct RateSource {
    enum class Kind : std::uint8_t {
        zero,  ///< The value is constant between steps (a constant or a stored value).
        one,   ///< The value is the time.
        slot,  ///< A variable holds the rate (the rate of an integrated variable).
        local, ///< An earlier step of the rate program computes it.
    };
    Kind kind = Kind::zero;
    int index = 0; ///< The value slot (slot) or the step's local index (local).
};

/// One step of a rate program: the rate of change of a defined value.
struct RateStep {
    enum class Kind : std::uint8_t { expression, table };
    Kind kind = Kind::expression;
    Expression expression;
    std::shared_ptr<const Table> table;
    std::vector<int> table_inputs;   ///< Value slots of the table's inputs.
    std::vector<int> table_nodes;    ///< Value slots of the table's named values, or -1.
    double node_scale = 1.0;         ///< Scale of the named values.
    std::vector<RateSource> sources; ///< One per load of the expression, or per table input.
    int local = 0;                   ///< Where the step puts its rate.
};

/// A block that runs a rate program and writes rates to output slots.
class RatesBlock final : public Block {
public:
    static constexpr int max_locals = 256;
    static constexpr int max_sources = 256;

    RatesBlock(std::string label, std::vector<RateStep> steps,
               std::vector<std::pair<VarRef, RateSource>> outputs,
               const std::vector<VarRef>& reads);

    void evaluate(EvalContext& ctx) const override;

private:
    std::vector<RateStep> steps_;
    std::vector<std::pair<int, RateSource>> outputs_;
    std::vector<int> cache_offsets_; ///< Per step: offset of its table cache in the block's cache.
};

} // namespace flukt::detail

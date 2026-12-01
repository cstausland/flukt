#pragma once

#include <flukt/core/block.hpp>
#include <flukt/core/variables.hpp>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace flukt {

/// The blocks a phase evaluates, in dependency order.
struct Schedule {
    /// Blocks needed for the state derivatives. Evaluated at every integrator stage.
    std::vector<int> derivative;
    /// Further blocks needed only for outputs and conditions. Evaluated after the derivative
    /// blocks, at accepted points only.
    std::vector<int> output;
    /// Blocks that depend on each other through torn variables (ScheduleInputs::torn), such as
    /// forces that depend on the accelerations: together they are an equation for the torn
    /// variables, which make_loop_block solves.
    struct Loop {
        /// The blocks, in evaluation order. They follow each other in `derivative` or `output`.
        std::vector<int> blocks;
        /// Slots of torn variables that blocks of the loop read and a block of the loop writes:
        /// the unknowns of the equation.
        std::vector<int> unknowns;
    };
    std::vector<Loop> loops;
};

/// What the scheduler needs to know about value slots that no block writes.
struct ScheduleInputs {
    /// The candidate blocks of the phase. Indices in the result refer to this list.
    std::vector<const Block*> blocks;
    /// Slots the state derivatives depend on directly.
    std::vector<VarRef> derivative_needs;
    /// Slots that outputs and conditions read.
    std::vector<VarRef> output_needs;
    /// True if a slot has a value without being written by a block: a stored variable, the
    /// time, or a constant definition.
    std::function<bool(int slot)> is_provided;
    /// Called for a needed slot that no block writes and that is not provided. `needed_by`
    /// describes who needs it. Must throw a ConfigError that explains the problem.
    std::function<void(int slot, const std::string& needed_by)> on_missing;
    /// Variables whose readers may lead back to the block that writes them, such as the
    /// accelerations, which the equations of motion compute from forces that may depend on them
    /// (aero.alpha_rate, added mass). Such a circle is not an error: it becomes a Schedule::Loop.
    std::vector<VarRef> torn;
};

/// Chooses the blocks that are needed, and orders them so that every block runs after the
/// blocks that write what it reads. Blocks that nothing needs are left out.
///
/// Throws ConfigError if two blocks write the same slot, or if blocks depend on each other in
/// a circle that does not pass through a torn variable.
Schedule make_schedule(const ScheduleInputs& inputs, const VariableTable& vars);

/// A block that evaluates the blocks of a loop until the torn variables they read are the values
/// they compute: Newton's method from zero, with the Jacobian from one evaluation per unknown
/// (step 1). When the blocks' outputs are linear in the unknowns, as forces with alpha-dot terms
/// or added mass are in the accelerations, the first step lands on the solution and one more
/// evaluation confirms it; otherwise the steps go on with the same Jacobian until they are
/// within 1e-12 of the values. A loop that does not converge writes NaN into the unknowns and
/// reports why through EvalContext::error. The blocks are not owned.
std::unique_ptr<Block> make_loop_block(std::vector<const Block*> blocks, std::vector<int> unknowns,
                                       const VariableTable& vars);

} // namespace flukt

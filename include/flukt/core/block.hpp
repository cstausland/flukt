#pragma once

#include <flukt/core/variables.hpp>

#include <span>
#include <string>
#include <utility>
#include <vector>

namespace flukt {

class Block;
class LuaRuntime;

/// Problems noticed while evaluating blocks. Checked by the simulation after evaluations at
/// accepted points, never inside the integrator's trial steps.
struct Diagnostics {
    /// The first block that looked up a table outside an error-mode range, or null.
    const Block* outside = nullptr;

    void clear() noexcept { outside = nullptr; }
    void report_outside(const Block* block) noexcept {
        if (outside == nullptr) {
            outside = block;
        }
    }
};

/// What a block works on when it is evaluated: the value array, the cache and the numeric
/// memory of the run. Spans, so that every access is checked in builds with bounds checks.
/// Values that the host gives a simulation at any moment, such as what a group passes to its
/// members continuously (groups.md): input `index` at time t into `out` (its values).
class ExternalInputs {
public:
    virtual ~ExternalInputs() = default;
    virtual void input(int index, double t, std::span<double> out) const noexcept = 0;
};

struct EvalContext {
    std::span<double> values{};
    std::span<int> cache{};
    Diagnostics* diagnostics = nullptr;
    LuaRuntime* lua = nullptr; ///< The run's Lua state, if the model uses Lua.
    /// The first error of a callback in this run, kept until the run checks it. Blocks that call
    /// code that may fail write NaN and their message here instead of throwing.
    std::string* error = nullptr;
    std::span<double> memory{}; ///< The run's numeric memory, or empty; see Block::memory_size.
    const ExternalInputs* external = nullptr; ///< The host's inputs, or null.
};

/// A piece of model code: a gravity model, a table lookup, an expression, the equations of
/// motion. A block reads some value slots and writes others. It is immutable after setup and
/// shared between simulations; anything it must remember between evaluations lives in its
/// part of the run state's integer cache.
class Block {
public:
    virtual ~Block() = default;
    Block(const Block&) = delete;
    Block& operator=(const Block&) = delete;

    /// Computes the outputs from the inputs. Must not allocate, throw or touch anything except
    /// the values and cache in `ctx`.
    virtual void evaluate(EvalContext& ctx) const = 0;

    /// Explains a table range problem found in the last evaluation, using the current values.
    /// Only blocks that look up tables need to override it.
    virtual std::string explain_outside(std::span<const double> /*values*/,
                                        const VariableTable& /*vars*/) const {
        return {};
    }

    /// Adds the times at which the block's output has a kink, such as the breakpoints of a
    /// table of time, so that the integrator can stop exactly there instead of stepping across
    /// them. `absolute` receives times of the run, `relative` times since the phase began.
    virtual void time_breakpoints(int /*time_slot*/, int /*phase_time_slot*/,
                                  std::vector<double>& /*absolute*/,
                                  std::vector<double>& /*relative*/) const {}

    /// A short description for messages, such as "model 'drag'" or "the definition of drag.cd".
    const std::string& label() const noexcept { return label_; }
    const std::vector<VarRef>& reads() const noexcept { return reads_; }
    const std::vector<VarRef>& writes() const noexcept { return writes_; }
    /// Outputs whose zero crossings mark kinks of the block's outputs, such as entering a
    /// shadow. The integrator stops exactly at them instead of stepping across, which keeps its
    /// error estimate honest. Each is a scalar the block writes, continuous in time.
    const std::vector<VarRef>& kinks() const noexcept { return kinks_; }

    /// Integers of per-run memory this block needs, such as table interval caches.
    int cache_size() const noexcept { return cache_size_; }
    /// Where this block's cache starts; assigned when the model is built.
    int cache_offset() const noexcept { return cache_offset_; }
    void set_cache_offset(int offset) noexcept { cache_offset_ = offset; }
    /// Doubles of per-run memory this block needs, zero when a run starts. A block may only use
    /// it to avoid repeating work: its outputs must not depend on what the memory holds.
    int memory_size() const noexcept { return memory_size_; }
    int memory_offset() const noexcept { return memory_offset_; }
    void set_memory_offset(int offset) noexcept { memory_offset_ = offset; }

protected:
    explicit Block(std::string label) : label_(std::move(label)) {}

    void add_read(const VarRef& ref) { reads_.push_back(ref); }
    void add_write(const VarRef& ref) { writes_.push_back(ref); }
    void add_kink(const VarRef& ref) { kinks_.push_back(ref); }
    void set_cache_size(int size) noexcept { cache_size_ = size; }
    void set_memory_size(int size) noexcept { memory_size_ = size; }

    /// This block's part of the cache and of the memory; the memory is empty when the
    /// evaluation has none (such as a check outside a run).
    std::span<int> cache(EvalContext& ctx) const noexcept {
        return ctx.cache.subspan(static_cast<std::size_t>(cache_offset_),
                                 static_cast<std::size_t>(cache_size_));
    }
    std::span<double> memory(EvalContext& ctx) const noexcept {
        return ctx.memory.empty() ? std::span<double>{}
                                  : ctx.memory.subspan(static_cast<std::size_t>(memory_offset_),
                                                       static_cast<std::size_t>(memory_size_));
    }

private:
    std::string label_;
    std::vector<VarRef> reads_;
    std::vector<VarRef> writes_;
    std::vector<VarRef> kinks_;
    int cache_size_ = 0;
    int cache_offset_ = 0;
    int memory_size_ = 0;
    int memory_offset_ = 0;
};

} // namespace flukt

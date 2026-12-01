#include <flukt/core/error.hpp>
#include <flukt/core/schedule.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>

namespace flukt {

namespace {

class Scheduler {
public:
    Scheduler(const ScheduleInputs& in, const VariableTable& vars) : in_(in), vars_(vars) {
        writer_.assign(static_cast<std::size_t>(vars.value_count()), -1);
        torn_.assign(static_cast<std::size_t>(vars.value_count()), 0);
        state_.assign(in.blocks.size(), State::unvisited);
        for (std::size_t b = 0; b < in.blocks.size(); ++b) {
            for (const VarRef& w : in.blocks[b]->writes()) {
                for (int s = w.offset; s < w.offset + w.size; ++s) {
                    int& owner = writer_[static_cast<std::size_t>(s)];
                    if (owner >= 0 && owner != static_cast<int>(b)) {
                        throw ConfigError(
                            "", vars_.name_of_slot(s) + " is computed by both " +
                                    in.blocks[static_cast<std::size_t>(owner)]->label() + " and " +
                                    in.blocks[b]->label() + "; only one may compute it");
                    }
                    owner = static_cast<int>(b);
                }
            }
        }
        for (const VarRef& t : in.torn) {
            for (int s = t.offset; s < t.offset + t.size; ++s) {
                torn_[static_cast<std::size_t>(s)] = 1;
            }
        }
    }

    void need(const VarRef& ref, const std::string& needed_by) {
        for (int s = ref.offset; s < ref.offset + ref.size; ++s) {
            need_slot(s, needed_by);
        }
    }

    /// Visits the writers of the torn variables that were needed, until none is left.
    void flush() {
        while (!deferred_.empty()) {
            const auto [w, slot] = deferred_.back();
            deferred_.pop_back();
            visit(w, slot);
        }
    }

    /// The blocks visited since the last call, in an order that puts every block after the
    /// blocks it depends on, the writers of torn variables included; blocks that depend on each
    /// other through torn variables follow each other, and are added to `loops`.
    std::vector<int> take_order(std::vector<Schedule::Loop>& loops) {
        std::vector<int> order;
        order.swap(order_);
        return resolve(order, loops);
    }

private:
    enum class State { unvisited, visiting, done };

    void need_slot(int slot, const std::string& needed_by) {
        const int w = writer_[static_cast<std::size_t>(slot)];
        if (w < 0) {
            if (!in_.is_provided || !in_.is_provided(slot)) {
                if (in_.on_missing) {
                    in_.on_missing(slot, needed_by);
                }
                throw ConfigError("", vars_.name_of_slot(slot) + " is needed by " + needed_by +
                                          " but nothing computes or defines it");
            }
            return;
        }
        if (torn_[static_cast<std::size_t>(slot)] != 0) {
            // Visited later, so that a reader that leads back to the writer is not a circle.
            if (state_[static_cast<std::size_t>(w)] != State::done) {
                deferred_.emplace_back(w, slot);
            }
            return;
        }
        visit(w, slot);
    }

    void visit(int b, int via_slot) {
        const auto ub = static_cast<std::size_t>(b);
        if (state_[ub] == State::done) {
            return;
        }
        if (state_[ub] == State::visiting) {
            report_cycle(b, via_slot);
        }
        state_[ub] = State::visiting;
        path_.push_back({b, via_slot});
        const Block& block = *in_.blocks[ub];
        for (const VarRef& r : block.reads()) {
            for (int s = r.offset; s < r.offset + r.size; ++s) {
                need_slot(s, block.label());
            }
        }
        path_.pop_back();
        state_[ub] = State::done;
        order_.push_back(b);
    }

    [[noreturn]] void report_cycle(int b, int via_slot) {
        std::string text;
        bool in_cycle = false;
        for (const auto& [block, slot] : path_) {
            if (block == b) {
                in_cycle = true;
            }
            if (in_cycle) {
                text += in_.blocks[static_cast<std::size_t>(block)]->label() + " computes " +
                        vars_.name_of_slot(slot) + ", which needs ";
            }
        }
        text += vars_.name_of_slot(via_slot);
        throw ConfigError("", "circular dependency: " + text);
    }

    /// Orders `order` (an order without the torn variables' dependencies) with them: the
    /// strongly connected components of the dependencies, in an order of their own, each where
    /// its first block was as far as the dependencies allow.
    std::vector<int> resolve(const std::vector<int>& order, std::vector<Schedule::Loop>& loops) {
        const std::size_t n = order.size();
        std::vector<int> pos(in_.blocks.size(), -1);
        for (std::size_t i = 0; i < n; ++i) {
            pos[static_cast<std::size_t>(order[i])] = static_cast<int>(i);
        }
        // users[j]: the blocks that read what block j writes. torn_reads[i]: (writer, slot).
        std::vector<std::vector<int>> users(n);
        std::vector<std::vector<std::pair<int, int>>> torn_reads(n);
        bool any_torn = false;
        for (std::size_t i = 0; i < n; ++i) {
            for (const VarRef& r : in_.blocks[static_cast<std::size_t>(order[i])]->reads()) {
                for (int s = r.offset; s < r.offset + r.size; ++s) {
                    const int w = writer_[static_cast<std::size_t>(s)];
                    const int j = w >= 0 ? pos[static_cast<std::size_t>(w)] : -1;
                    if (j < 0) {
                        continue;
                    }
                    users[static_cast<std::size_t>(j)].push_back(static_cast<int>(i));
                    if (torn_[static_cast<std::size_t>(s)] != 0) {
                        torn_reads[i].emplace_back(j, s);
                        any_torn = true;
                    }
                }
            }
        }
        if (!any_torn) {
            return order; // the order is already complete
        }
        for (auto& u : users) {
            std::sort(u.begin(), u.end());
            u.erase(std::unique(u.begin(), u.end()), u.end());
        }

        // Tarjan's strongly connected components.
        std::vector<int> index(n, -1), low(n, 0), component(n, -1);
        std::vector<char> on_stack(n, 0);
        std::vector<int> stack;
        int next_index = 0;
        int components = 0;
        std::function<void(int)> connect = [&](int v) {
            const auto uv = static_cast<std::size_t>(v);
            index[uv] = low[uv] = next_index++;
            stack.push_back(v);
            on_stack[uv] = 1;
            for (const int w : users[uv]) {
                const auto uw = static_cast<std::size_t>(w);
                if (index[uw] < 0) {
                    connect(w);
                    low[uv] = std::min(low[uv], low[uw]);
                } else if (on_stack[uw] != 0) {
                    low[uv] = std::min(low[uv], index[uw]);
                }
            }
            if (low[uv] == index[uv]) {
                int w = -1;
                do {
                    w = stack.back();
                    stack.pop_back();
                    on_stack[static_cast<std::size_t>(w)] = 0;
                    component[static_cast<std::size_t>(w)] = components;
                } while (w != v);
                ++components;
            }
        };
        for (std::size_t v = 0; v < n; ++v) {
            if (index[v] < 0) {
                connect(static_cast<int>(v));
            }
        }

        // The components in an order of their dependencies, earliest first.
        const auto nc = static_cast<std::size_t>(components);
        std::vector<std::vector<int>> members(nc);
        for (std::size_t v = 0; v < n; ++v) {
            members[static_cast<std::size_t>(component[v])].push_back(static_cast<int>(v));
        }
        std::vector<int> indegree(nc, 0);
        std::vector<std::vector<int>> next(nc);
        for (std::size_t j = 0; j < n; ++j) {
            for (const int i : users[j]) {
                const int cj = component[j];
                const int ci = component[static_cast<std::size_t>(i)];
                if (cj != ci) {
                    next[static_cast<std::size_t>(cj)].push_back(ci);
                    ++indegree[static_cast<std::size_t>(ci)];
                }
            }
        }
        using Item = std::pair<int, int>; // (first position, component)
        std::priority_queue<Item, std::vector<Item>, std::greater<>> ready;
        for (std::size_t c = 0; c < nc; ++c) {
            if (indegree[c] == 0) {
                ready.emplace(members[c].front(), static_cast<int>(c));
            }
        }
        std::vector<int> out;
        while (!ready.empty()) {
            const auto c = static_cast<std::size_t>(ready.top().second);
            ready.pop();
            const std::vector<int>& m = members[c]; // in the order without torn dependencies
            bool loop = m.size() > 1;
            if (!loop) {
                const auto& u = users[static_cast<std::size_t>(m.front())];
                loop = std::binary_search(u.begin(), u.end(), m.front());
            }
            if (loop) {
                Schedule::Loop l;
                for (const int v : m) {
                    l.blocks.push_back(order[static_cast<std::size_t>(v)]);
                    for (const auto& [j, slot] : torn_reads[static_cast<std::size_t>(v)]) {
                        if (component[static_cast<std::size_t>(j)] == static_cast<int>(c)) {
                            l.unknowns.push_back(slot);
                        }
                    }
                }
                std::sort(l.unknowns.begin(), l.unknowns.end());
                l.unknowns.erase(std::unique(l.unknowns.begin(), l.unknowns.end()),
                                 l.unknowns.end());
                loops.push_back(std::move(l));
            }
            for (const int v : m) {
                out.push_back(order[static_cast<std::size_t>(v)]);
            }
            for (const int d : next[c]) {
                if (--indegree[static_cast<std::size_t>(d)] == 0) {
                    ready.emplace(members[static_cast<std::size_t>(d)].front(), d);
                }
            }
        }
        return out;
    }

    const ScheduleInputs& in_;
    const VariableTable& vars_;
    std::vector<int> writer_;
    std::vector<char> torn_;
    std::vector<State> state_;
    std::vector<int> order_;
    std::vector<std::pair<int, int>> path_;     // (block, slot it was visited for)
    std::vector<std::pair<int, int>> deferred_; // (writer of a torn variable, slot)
};

// ---------------------------------------------------------------------------------------------
// Loops

class LoopBlock final : public Block {
public:
    static constexpr std::size_t max_unknowns = 12;
    static constexpr int max_iterations = 30;

    LoopBlock(std::vector<const Block*> blocks, std::vector<int> unknowns,
              const VariableTable& vars)
        : Block(label_of(blocks)), blocks_(std::move(blocks)), unknowns_(std::move(unknowns)) {
        if (unknowns_.empty() || unknowns_.size() > max_unknowns) {
            throw std::invalid_argument("a loop needs 1 to 12 unknowns");
        }
        std::vector<char> written(static_cast<std::size_t>(vars.value_count()), 0);
        for (const Block* b : blocks_) {
            for (const VarRef& w : b->writes()) {
                add_write(w);
                for (int k = 0; k < w.size; ++k) {
                    written[static_cast<std::size_t>(w.offset + k)] = 1;
                }
            }
            for (const VarRef& k : b->kinks()) {
                add_kink(k);
            }
        }
        std::vector<std::pair<int, int>> seen;
        for (const Block* b : blocks_) {
            for (const VarRef& r : b->reads()) {
                bool inside = true;
                for (int k = 0; k < r.size; ++k) {
                    inside = inside && written[static_cast<std::size_t>(r.offset + k)] != 0;
                }
                const std::pair<int, int> key{r.offset, r.size};
                if (!inside && std::find(seen.begin(), seen.end(), key) == seen.end()) {
                    seen.push_back(key);
                    add_read(r);
                }
            }
        }
        for (const int s : unknowns_) {
            names_ += (names_.empty() ? "" : ", ") + vars.name_of_slot(s);
        }
    }

    void evaluate(EvalContext& ctx) const override {
        const std::size_t n = unknowns_.size();
        std::array<double, max_unknowns> x{}, g{}, dx{};
        std::array<double, max_unknowns * max_unknowns> lu{};
        std::array<std::size_t, max_unknowns> perm{};
        // The Jacobian of G(x) - x from steps of 1 away from x = 0, exact when G is linear.
        run(ctx, x, g);
        if (!jacobian(ctx, x, g, 1.0, lu, perm)) {
            return;
        }
        for (std::size_t i = 0; i < n; ++i) {
            dx[i] = x[i] - g[i];
        }
        solve(lu, perm, n, dx);
        double previous = std::numeric_limits<double>::infinity();
        for (int iteration = 0; iteration < max_iterations; ++iteration) {
            for (std::size_t i = 0; i < n; ++i) {
                x[i] += dx[i];
            }
            run(ctx, x, g);
            if (!finite(g, n)) {
                nan(ctx);
                return;
            }
            for (std::size_t i = 0; i < n; ++i) {
                dx[i] = x[i] - g[i];
            }
            solve(lu, perm, n, dx);
            // Done when the next step is negligible, or stays at the size of rounding.
            double size = 0.0;
            bool small = true;
            for (std::size_t i = 0; i < n; ++i) {
                const double scale = 1.0 + std::abs(x[i]);
                size = std::max(size, std::abs(dx[i]) / scale);
                small = small && std::abs(dx[i]) <= 1e-12 * scale;
            }
            if (small || (size <= 1e-9 && size >= 0.5 * previous)) {
                return; // the values are those at x
            }
            if (size > 0.25 * previous) {
                // Far from linear: a Jacobian here, from small steps.
                if (!jacobian(ctx, x, g, 0.0, lu, perm)) {
                    return;
                }
                for (std::size_t i = 0; i < n; ++i) {
                    dx[i] = x[i] - g[i];
                }
                solve(lu, perm, n, dx);
                size = std::numeric_limits<double>::infinity();
            }
            previous = size;
        }
        fail(ctx, "Newton's method did not converge in " + std::to_string(max_iterations) +
                      " steps; the forces depend on the accelerations in a way that is far from "
                      "linear");
    }

    void time_breakpoints(int time_slot, int phase_time_slot, std::vector<double>& absolute,
                          std::vector<double>& relative) const override {
        for (const Block* b : blocks_) {
            b->time_breakpoints(time_slot, phase_time_slot, absolute, relative);
        }
    }

private:
    /// The LU factors of the Jacobian of G(x) - x at x, where G(x) = g, from forward steps of
    /// `step`, or of 1e-7 (1 + |x|) when `step` is zero. False, with the run failed, if it
    /// cannot be had.
    bool jacobian(EvalContext& ctx, std::array<double, max_unknowns>& x,
                  const std::array<double, max_unknowns>& g, double step,
                  std::array<double, max_unknowns * max_unknowns>& lu,
                  std::array<std::size_t, max_unknowns>& perm) const {
        const std::size_t n = unknowns_.size();
        std::array<double, max_unknowns> moved{};
        for (std::size_t j = 0; j < n; ++j) {
            const double x0 = x[j];
            const double h = step > 0.0 ? step : 1e-7 * (1.0 + std::abs(x0));
            x[j] = x0 + h;
            run(ctx, x, moved);
            x[j] = x0;
            for (std::size_t i = 0; i < n; ++i) {
                lu[i * n + j] = (moved[i] - g[i]) / h - (i == j ? 1.0 : 0.0);
            }
        }
        if (!finite(g, n) || !finite(lu, n * n)) {
            nan(ctx);
            return false;
        }
        if (!factor(lu, perm, n)) {
            fail(ctx, "they depend on the accelerations so strongly that no accelerations fit "
                      "(the equations are singular)");
            return false;
        }
        return true;
    }

    static std::string label_of(const std::vector<const Block*>& blocks) {
        std::string text = "the equations of motion with forces that depend on the "
                           "accelerations (";
        for (std::size_t i = 0; i < blocks.size(); ++i) {
            text += (i > 0 ? ", " : "") + blocks[i]->label();
        }
        return text + ")";
    }

    template <std::size_t N>
    static bool finite(const std::array<double, N>& a, std::size_t n) {
        for (std::size_t i = 0; i < n; ++i) {
            if (!std::isfinite(a[i])) {
                return false;
            }
        }
        return true;
    }

    void run(EvalContext& ctx, const std::array<double, max_unknowns>& x,
             std::array<double, max_unknowns>& g) const {
        const std::size_t n = unknowns_.size();
        for (std::size_t i = 0; i < n; ++i) {
            ctx.values[static_cast<std::size_t>(unknowns_[i])] = x[i];
        }
        for (const Block* b : blocks_) {
            b->evaluate(ctx);
        }
        for (std::size_t i = 0; i < n; ++i) {
            g[i] = ctx.values[static_cast<std::size_t>(unknowns_[i])];
        }
    }

    void nan(EvalContext& ctx) const {
        for (const int s : unknowns_) {
            ctx.values[static_cast<std::size_t>(s)] = std::numeric_limits<double>::quiet_NaN();
        }
    }

    void fail(EvalContext& ctx, const std::string& why) const {
        nan(ctx);
        if (ctx.error != nullptr && ctx.error->empty()) {
            *ctx.error = "the forces and moments that depend on " + names_ +
                         " could not be solved for: " + why;
        }
    }

    /// LU factors with partial pivoting, in place. False if singular.
    static bool factor(std::array<double, max_unknowns * max_unknowns>& a,
                       std::array<std::size_t, max_unknowns>& perm, std::size_t n) {
        double largest = 0.0;
        for (std::size_t i = 0; i < n * n; ++i) {
            largest = std::max(largest, std::abs(a[i]));
        }
        for (std::size_t k = 0; k < n; ++k) {
            std::size_t p = k;
            for (std::size_t i = k + 1; i < n; ++i) {
                if (std::abs(a[i * n + k]) > std::abs(a[p * n + k])) {
                    p = i;
                }
            }
            perm[k] = p;
            if (!(std::abs(a[p * n + k]) > 1e-14 * largest)) {
                return false;
            }
            if (p != k) {
                for (std::size_t j = 0; j < n; ++j) {
                    std::swap(a[k * n + j], a[p * n + j]);
                }
            }
            for (std::size_t i = k + 1; i < n; ++i) {
                const double f = a[i * n + k] / a[k * n + k];
                a[i * n + k] = f;
                for (std::size_t j = k + 1; j < n; ++j) {
                    a[i * n + j] -= f * a[k * n + j];
                }
            }
        }
        return true;
    }

    static void solve(const std::array<double, max_unknowns * max_unknowns>& a,
                      const std::array<std::size_t, max_unknowns>& perm, std::size_t n,
                      std::array<double, max_unknowns>& b) {
        for (std::size_t k = 0; k < n; ++k) {
            std::swap(b[k], b[perm[k]]);
        }
        for (std::size_t i = 1; i < n; ++i) {
            for (std::size_t j = 0; j < i; ++j) {
                b[i] -= a[i * n + j] * b[j];
            }
        }
        for (std::size_t i = n; i-- > 0;) {
            for (std::size_t j = i + 1; j < n; ++j) {
                b[i] -= a[i * n + j] * b[j];
            }
            b[i] /= a[i * n + i];
        }
    }

    std::vector<const Block*> blocks_;
    std::vector<int> unknowns_;
    std::string names_;
};

} // namespace

Schedule make_schedule(const ScheduleInputs& inputs, const VariableTable& vars) {
    Scheduler s(inputs, vars);
    Schedule out;
    for (const VarRef& r : inputs.derivative_needs) {
        s.need(r, "the equations of motion");
    }
    s.flush();
    out.derivative = s.take_order(out.loops);
    for (const VarRef& r : inputs.output_needs) {
        s.need(r, "an output or condition");
    }
    s.flush();
    out.output = s.take_order(out.loops);
    return out;
}

std::unique_ptr<Block> make_loop_block(std::vector<const Block*> blocks, std::vector<int> unknowns,
                                       const VariableTable& vars) {
    return std::make_unique<LoopBlock>(std::move(blocks), std::move(unknowns), vars);
}

} // namespace flukt

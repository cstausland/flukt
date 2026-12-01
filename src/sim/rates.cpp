#include "rates.hpp"

#include <array>
#include <utility>

namespace flukt::detail {

RatesBlock::RatesBlock(std::string label, std::vector<RateStep> steps,
                       std::vector<std::pair<VarRef, RateSource>> outputs,
                       const std::vector<VarRef>& reads)
    : Block(std::move(label)), steps_(std::move(steps)) {
    for (const VarRef& r : reads) {
        add_read(r);
    }
    for (const auto& [ref, source] : outputs) {
        outputs_.emplace_back(ref.offset, source);
        add_write(ref);
    }
    int cache = 0;
    for (const RateStep& s : steps_) {
        cache_offsets_.push_back(cache);
        if (s.kind == RateStep::Kind::table) {
            cache += s.table->dimensions();
        }
    }
    set_cache_size(cache);
}

void RatesBlock::evaluate(EvalContext& ctx) const {
    const std::span<const double> v = ctx.values;
    std::array<double, max_locals> locals{};
    std::array<double, max_sources> rates{};
    auto rate_of = [&](const RateSource& s) {
        switch (s.kind) {
        case RateSource::Kind::one:
            return 1.0;
        case RateSource::Kind::slot:
            return v[s.index];
        case RateSource::Kind::local:
            return locals[static_cast<std::size_t>(s.index)];
        default:
            return 0.0;
        }
    };
    for (std::size_t i = 0; i < steps_.size(); ++i) {
        const RateStep& s = steps_[i];
        for (std::size_t k = 0; k < s.sources.size(); ++k) {
            rates[k] = rate_of(s.sources[k]);
        }
        double rate = 0.0;
        if (s.kind == RateStep::Kind::expression) {
            rate = s.expression.rate(v, rates);
        } else {
            std::array<double, Table::max_dimensions> x{};
            std::array<double, Table::max_dimensions> gradient{};
            for (std::size_t k = 0; k < s.table_inputs.size(); ++k) {
                x[k] = v[s.table_inputs[k]];
            }
            bool outside = false; // reported by the table's own block
            const std::span<int> c = cache(ctx).subspan(cache_offsets_[i]);
            const std::vector<double>& fixed = s.table->values();
            s.table->interpolate_gradient(
                x, c, outside,
                [&](std::size_t n) {
                    if (s.table_nodes.empty() || s.table_nodes[n] < 0) {
                        return fixed[n];
                    }
                    return s.node_scale * v[s.table_nodes[n]];
                },
                gradient);
            for (std::size_t k = 0; k < s.table_inputs.size(); ++k) {
                rate += gradient[k] * rates[k];
            }
        }
        locals[static_cast<std::size_t>(s.local)] = rate;
    }
    for (const auto& [slot, source] : outputs_) {
        ctx.values[slot] = rate_of(source);
    }
}

} // namespace flukt::detail

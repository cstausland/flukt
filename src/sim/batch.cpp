#include <flukt/core/units_json.hpp>
#include <flukt/core/error.hpp>
#include <flukt/io/files.hpp>
#include <flukt/math/random.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/sim/batch.hpp>
#include <flukt/sim/config.hpp>
#include <flukt/sim/vehicle.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>

#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
#define FLUKT_HAVE_THREADS 1
#include <thread>
#endif

namespace flukt {

// ---------------------------------------------------------------------------------------------
// Batch

Batch::Batch(std::shared_ptr<const Model> model) : model_(std::move(model)) {
    if (!model_) {
        throw Error("a batch needs a model");
    }
}

Batch::Batch(json config, std::string base_dir, SetupOptions options)
    : model_(build_model(config, base_dir, options)), config_(std::move(config)),
      base_dir_(std::move(base_dir)), setup_(std::move(options)) {}

std::vector<std::string> Batch::output_columns(const std::vector<std::string>& outputs) const {
    return model_->column_names(outputs);
}

BatchResult Batch::run_one(const Variant& variant, const BatchOptions& options) const {
    BatchResult result;
    try {
        std::shared_ptr<const Model> model = model_;
        if (!variant.overlay.is_null()) {
            if (config_.is_null()) {
                throw Error("a variant with an overlay needs a batch made from a configuration");
            }
            model = build_model(merge_settings(config_, variant.overlay), base_dir_, setup_);
        }
        Simulation sim(model, variant.start_values);
        if (!options.event_outputs.empty()) {
            // Start again, so that the first entries of the log carry the values too.
            sim.set_snapshot_variables(options.event_outputs);
            sim.initialize();
        }
        if (model->can_end && !std::isfinite(options.end_time)) {
            sim.run();
        } else if (std::isfinite(options.end_time)) {
            // Until the end time, or earlier if the configuration ends by itself.
            sim.advance_to(options.end_time);
        } else {
            throw Error("this configuration never ends by itself; give the batch an end time");
        }
        result.status = sim.status();
        if (result.status.running()) {
            result.status.code = RunStatus::Code::finished;
            result.status.message = "reached the end time";
        }
        result.end_time = sim.time();
        for (const std::string& name : options.outputs) {
            try {
                for (double v : sim.get_values(name)) {
                    result.outputs.push_back(v);
                }
            } catch (const Error&) {
                // No value in the final phase: keep the columns aligned.
                const VarRef r = sim.var(name);
                result.outputs.insert(result.outputs.end(), static_cast<std::size_t>(r.size),
                                      std::nan(""));
            }
        }
        result.events = sim.events();
        if (options.keep_recordings) {
            for (const std::string& name : sim.recorder_names()) {
                result.recordings.push_back(sim.results(name));
            }
        }
    } catch (const std::exception& e) {
        result.status.code = RunStatus::Code::failed;
        result.status.message = e.what();
    }
    return result;
}

std::vector<BatchResult> Batch::run(const std::vector<Variant>& variants,
                                    const BatchOptions& options) const {
    // Check the output names once, before any run.
    (void)output_columns(options.outputs);
    (void)output_columns(options.event_outputs);
    std::vector<BatchResult> results(variants.size());
#ifdef FLUKT_HAVE_THREADS
    unsigned threads = options.threads > 0 ? static_cast<unsigned>(options.threads)
                                           : std::max(1u, std::thread::hardware_concurrency());
    threads = std::min<unsigned>(threads,
                                 static_cast<unsigned>(std::max<std::size_t>(1, variants.size())));
    if (threads > 1) {
        std::atomic<std::size_t> next{0};
        auto worker = [&] {
            for (std::size_t i = next++; i < variants.size(); i = next++) {
                results[i] = run_one(variants[i], options);
            }
        };
        std::vector<std::thread> pool;
        for (unsigned t = 0; t < threads; ++t) {
            pool.emplace_back(worker);
        }
        for (std::thread& t : pool) {
            t.join();
        }
        return results;
    }
#endif
    for (std::size_t i = 0; i < variants.size(); ++i) {
        results[i] = run_one(variants[i], options);
    }
    return results;
}

// ---------------------------------------------------------------------------------------------
// Monte Carlo

namespace {

/// splitmix64: turns a seed into well-mixed 64-bit values.
std::uint64_t splitmix64(std::uint64_t& state) {
    std::uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

/// xoshiro256**: a fast generator with a fully specified output, so that runs repeat exactly
/// on every platform (the standard library's distributions differ between implementations).
class Random {
public:
    Random(std::uint64_t seed, std::uint64_t stream) {
        std::uint64_t sm = seed ^ (0xD1B54A32D192ED03ULL * (stream + 1));
        for (auto& s : s_) {
            s = splitmix64(sm);
        }
    }
    std::uint64_t next() {
        const std::uint64_t result = rotl(s_[1] * 5, 7) * 9;
        const std::uint64_t t = s_[1] << 17;
        s_[2] ^= s_[0];
        s_[3] ^= s_[1];
        s_[1] ^= s_[2];
        s_[0] ^= s_[3];
        s_[2] ^= t;
        s_[3] = rotl(s_[3], 45);
        return result;
    }
    /// Uniform in [0, 1).
    double uniform() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }
    /// Standard normal, by the polar method.
    double normal() {
        while (true) {
            const double u = 2.0 * uniform() - 1.0;
            const double v = 2.0 * uniform() - 1.0;
            const double s = u * u + v * v;
            if (s > 0.0 && s < 1.0) {
                return u * std::sqrt(-2.0 * std::log(s) / s);
            }
        }
    }

private:
    static std::uint64_t rotl(std::uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
    std::uint64_t s_[4];
};

/// A number of a distribution: in the variable's unit, or with a unit (then in SI units; a
/// standard deviation, a `spread`, without the offset of a temperature scale). Every number of
/// a distribution has a unit, or none.
double number(const json& object, const char* key, const std::string& where, Dispersion& d,
              bool spread = false) {
    if (!object.contains(key)) {
        throw ConfigError(where, std::string("needs \"") + key + "\"");
    }
    const json& v = object.at(key);
    const std::string w = join_path(where, key);
    std::size_t with_units = 0;
    for (const auto& item : object.items()) {
        with_units += has_unit(item.value()) ? 1 : 0;
    }
    if (with_units != 0 && with_units != object.size()) {
        throw ConfigError(where, "give every number of the distribution with a unit, or none");
    }
    if (!has_unit(v)) {
        return get_number(v, w);
    }
    check_keys(v, {"value", "unit"}, w);
    const std::string unit = get_string(v.at("unit"), join_path(w, "unit"));
    const auto u = parse_unit(unit);
    if (!u) {
        throw ConfigError(join_path(w, "unit"), "'" + unit + "' is not a unit Flukt knows");
    }
    if (!d.unit.empty() && !unit_of(d.unit).same_dimension(*u)) {
        throw ConfigError(join_path(w, "unit"), "'" + unit + "' and '" + d.unit +
                                                    "' measure different things");
    }
    if (d.unit.empty()) {
        d.unit = unit;
    }
    const double x = get_number(v.at("value"), join_path(w, "value"));
    return spread ? x * u->scale : x * u->scale + u->offset;
}

} // namespace

MonteCarloSpec parse_monte_carlo(const json& section, const std::string& where) {
    if (!section.is_object()) {
        throw ConfigError(where, "expected an object");
    }
    check_keys(section,
               {"runs", "seed", "dispersions", "outputs", "event_outputs", "end_time", "threads"},
               where);
    MonteCarloSpec spec;
    if (section.contains("runs")) {
        const double runs = get_number(section.at("runs"), where + ".runs");
        if (!(runs >= 1) || runs != std::floor(runs)) {
            throw ConfigError(where + ".runs", "expected a whole number of at least 1");
        }
        spec.runs = static_cast<std::size_t>(runs);
    }
    if (section.contains("seed")) {
        const json& s = section.at("seed");
        if (!s.is_number_integer() || s.get<long long>() < 0) {
            throw ConfigError(where + ".seed", "expected a non-negative whole number");
        }
        spec.seed = s.get<std::uint64_t>();
    }
    if (section.contains("dispersions")) {
        const json& ds = section.at("dispersions");
        const std::string dw = where + ".dispersions";
        if (!ds.is_object()) {
            throw ConfigError(dw, "expected an object of variables and their distributions");
        }
        for (const auto& item : ds.items()) {
            const std::string w = dw + "." + item.key();
            const json& d = item.value();
            if (!d.is_object() || d.size() != 1) {
                throw ConfigError(
                    w, "give one distribution: {\"normal\": {\"mean\": ..., \"sd\": ...}}, "
                       "{\"uniform\": {\"min\": ..., \"max\": ...}} or "
                       "{\"truncated_normal\": {\"mean\", \"sd\", \"min\", \"max\"}}");
            }
            Dispersion disp;
            disp.variable = item.key();
            if (d.contains("normal")) {
                const json& p = d.at("normal");
                check_keys(p, {"mean", "sd"}, w + ".normal");
                disp.kind = Dispersion::Kind::normal;
                disp.mean = number(p, "mean", w + ".normal", disp);
                disp.sd = number(p, "sd", w + ".normal", disp, true);
            } else if (d.contains("uniform")) {
                const json& p = d.at("uniform");
                check_keys(p, {"min", "max"}, w + ".uniform");
                disp.kind = Dispersion::Kind::uniform;
                disp.min = number(p, "min", w + ".uniform", disp);
                disp.max = number(p, "max", w + ".uniform", disp);
                if (!(disp.max >= disp.min)) {
                    throw ConfigError(w + ".uniform", "max must not be below min");
                }
            } else if (d.contains("truncated_normal")) {
                const json& p = d.at("truncated_normal");
                const std::string pw = w + ".truncated_normal";
                check_keys(p, {"mean", "sd", "min", "max"}, pw);
                disp.kind = Dispersion::Kind::truncated_normal;
                disp.mean = number(p, "mean", pw, disp);
                disp.sd = number(p, "sd", pw, disp, true);
                disp.min = number(p, "min", pw, disp);
                disp.max = number(p, "max", pw, disp);
                if (!(disp.max > disp.min)) {
                    throw ConfigError(pw, "max must be above min");
                }
            } else {
                check_keys(d, {"normal", "uniform", "truncated_normal"}, w);
            }
            if (disp.sd < 0.0) {
                throw ConfigError(w, "the standard deviation cannot be negative");
            }
            spec.dispersions.push_back(disp);
        }
    }
    auto names = [&](const char* key) {
        std::vector<std::string> out;
        if (section.contains(key)) {
            const json& list = section.at(key);
            const std::string lw = where + "." + key;
            if (!list.is_array()) {
                throw ConfigError(lw, "expected a list of variable names");
            }
            for (std::size_t i = 0; i < list.size(); ++i) {
                out.push_back(get_string(list[i], index_path(lw, i)));
            }
        }
        return out;
    };
    spec.options.outputs = names("outputs");
    spec.options.event_outputs = names("event_outputs");
    if (section.contains("end_time")) {
        spec.options.end_time = get_number(section.at("end_time"), where + ".end_time");
    }
    if (section.contains("threads")) {
        spec.options.threads =
            static_cast<int>(get_number(section.at("threads"), where + ".threads"));
    }
    return spec;
}

std::vector<std::pair<std::string, double>> sample_run(const std::vector<Dispersion>& dispersions,
                                                       std::uint64_t seed, std::size_t index) {
    Random random(seed, index);
    std::vector<std::pair<std::string, double>> out;
    for (const Dispersion& d : dispersions) {
        double x = 0.0;
        switch (d.kind) {
        case Dispersion::Kind::normal:
            x = d.mean + d.sd * random.normal();
            break;
        case Dispersion::Kind::uniform:
            x = d.min + (d.max - d.min) * random.uniform();
            break;
        case Dispersion::Kind::truncated_normal: {
            int tries = 0;
            do {
                if (++tries > 100000) {
                    throw Error("the truncated normal distribution of '" + d.variable +
                                "' lies too far in the tail; widen its range");
                }
                x = d.mean + d.sd * random.normal();
            } while (x < d.min || x > d.max);
            break;
        }
        }
        out.emplace_back(d.variable, x);
    }
    // The run's own seed for its random numbers (turbulence, sensors), unless dispersed.
    if (std::none_of(dispersions.begin(), dispersions.end(),
                     [](const Dispersion& d) { return d.variable == "random.seed"; })) {
        out.emplace_back("random.seed", rng::run_seed(seed, index));
    }
    return out;
}

std::vector<Variant> monte_carlo_variants(const MonteCarloSpec& spec) {
    std::vector<Variant> out(spec.runs);
    for (std::size_t i = 0; i < spec.runs; ++i) {
        out[i].start_values = sample_run(spec.dispersions, spec.seed, i);
    }
    return out;
}

void check_monte_carlo(const MonteCarloSpec& spec, const Model& model, const std::string& where) {
    for (const Dispersion& d : spec.dispersions) {
        const std::string w = where + ".dispersions." + d.variable;
        try {
            (void)model.start_slot(d.variable);
        } catch (const Error& e) {
            throw ConfigError(w, e.what());
        }
        if (!d.unit.empty()) {
            // Given with units, the numbers are in SI units: the variable's must be those.
            const auto r = model.vars.try_resolve(d.variable);
            const std::string unit = r ? model.vars[r->variable].unit : std::string();
            const auto u = parse_unit(unit);
            const Unit given = unit_of(d.unit);
            if (!u || !u->same_dimension(given)) {
                throw ConfigError(w, "'" + d.variable + "' is in '" + unit + "', which '" +
                                         d.unit + "' cannot be converted to");
            }
            if (u->scale != 1.0 || u->offset != 0.0) {
                throw ConfigError(w, "'" + d.variable + "' is in '" + unit +
                                         "': give its distribution in that unit");
            }
        }
    }
    for (const char* key : {"outputs", "event_outputs"}) {
        const auto& names =
            std::string(key) == "outputs" ? spec.options.outputs : spec.options.event_outputs;
        for (std::size_t i = 0; i < names.size(); ++i) {
            try {
                (void)model.column_names({names[i]});
            } catch (const Error& e) {
                throw ConfigError(index_path(where + "." + key, i), e.what());
            }
        }
    }
    if (!model.can_end && !std::isfinite(spec.options.end_time)) {
        throw ConfigError(where, "nothing ends this configuration; give \"end_time\"");
    }
}

json monte_carlo_section(const json& config, const std::string& base_dir,
                         const SetupOptions& options) {
    const DiskFileProvider disk;
    const FileProvider& files = options.files ? *options.files : disk;
    const json root =
        prepare_configuration(config, base_dir, files,
                              options.registry ? *options.registry
                                               : *ModelRegistry::with_builtins())
            .config;
    if (root.is_object() && root.contains("monte_carlo")) {
        return root.at("monte_carlo");
    }
    return nullptr;
}

} // namespace flukt

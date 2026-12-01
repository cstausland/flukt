#pragma once

#include <flukt/io/json.hpp>
#include <flukt/sim/model.hpp>
#include <flukt/sim/simulation.hpp>

#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace flukt {

/// One variant of a configuration in a batch.
struct Variant {
    /// Starting values of stored variables (the fast path: the model is shared).
    std::vector<std::pair<std::string, double>> start_values{};
    /// A configuration merged over the base configuration by the inheritance rules, or null.
    /// This rebuilds the model for the run, which is slower but can change anything.
    json overlay{};
};

struct BatchOptions {
    /// Variables recorded at the end of each run. Vectors give one column per component.
    std::vector<std::string> outputs{};
    /// Variables recorded with each entry of the event log (phase changes, events, the end).
    std::vector<std::string> event_outputs{};
    /// Keep the recorders' rows of every run. They can take a lot of memory.
    bool keep_recordings = false;
    /// Run until this time if the configuration has no end of its own; otherwise until it ends.
    double end_time = std::numeric_limits<double>::infinity();
    /// Threads to use; 0 uses all hardware threads.
    int threads = 0;
};

struct BatchResult {
    RunStatus status;
    double end_time = 0.0;
    std::vector<double> outputs; ///< In the order of BatchOptions::outputs, components flattened.
    std::vector<LogEntry> events;
    std::vector<Recording> recordings;
};

/// Runs many variants of one configuration, in parallel. The results do not depend on the
/// number of threads.
class Batch {
public:
    /// A batch of a built model. Variants with an overlay need the configuration instead.
    explicit Batch(std::shared_ptr<const Model> model);
    /// A batch of a configuration. Throws ConfigError if the base configuration is invalid.
    explicit Batch(json config, std::string base_dir = {}, SetupOptions options = {});

    /// Runs the variants. A variant that fails, or whose overlay is invalid, gives a result
    /// with a failed status and the reason; the others are not affected.
    std::vector<BatchResult> run(const std::vector<Variant>& variants,
                                 const BatchOptions& options = {}) const;

    /// The names of the output columns: one per component of each output.
    std::vector<std::string> output_columns(const std::vector<std::string>& outputs) const;

    const std::shared_ptr<const Model>& model() const noexcept { return model_; }

private:
    BatchResult run_one(const Variant& variant, const BatchOptions& options) const;

    std::shared_ptr<const Model> model_;
    json config_;
    std::string base_dir_;
    SetupOptions setup_;
};

/// A random distribution of one stored variable, for Monte Carlo runs.
struct Dispersion {
    enum class Kind { normal, uniform, truncated_normal };
    std::string variable{};
    Kind kind = Kind::normal;
    double mean = 0.0;
    double sd = 0.0;
    double min = 0.0;
    double max = 0.0;
    /// The unit the numbers were given in ({"value": 2, "unit": "deg"}), converted to SI; ""
    /// if they were given in the variable's unit.
    std::string unit{};
};

/// A Monte Carlo study: what is dispersed, how many runs, the seed, and what is collected.
struct MonteCarloSpec {
    std::size_t runs = 100;
    std::uint64_t seed = 1;
    std::vector<Dispersion> dispersions{};
    BatchOptions options{};
};

/// Reads the "monte_carlo" section of a configuration:
///   { "runs": 500, "seed": 7,
///     "dispersions": { "cd_scale": { "normal": { "mean": 1, "sd": 0.05 } },
///                      "elevation": { "uniform": { "min": 1.3, "max": 1.4 } },
///                      "thrust_scale": { "truncated_normal": { "mean": 1, "sd": 0.02,
///                                                             "min": 0.95, "max": 1.05 } } },
///     "outputs": ["time", "state.position"], "event_outputs": ["geo.altitude"],
///     "end_time": 600, "threads": 0 }
MonteCarloSpec parse_monte_carlo(const json& section, const std::string& where = "monte_carlo");

/// The starting values of one Monte Carlo run. They depend only on the seed and the run's
/// index, so any run can be repeated on its own, on any platform.
std::vector<std::pair<std::string, double>> sample_run(const std::vector<Dispersion>& dispersions,
                                                       std::uint64_t seed, std::size_t index);

/// The variants of a Monte Carlo study.
std::vector<Variant> monte_carlo_variants(const MonteCarloSpec& spec);

/// Checks a study against a model before any run: every dispersed variable must be able to
/// start from another value, and every output must exist. Throws ConfigError otherwise.
void check_monte_carlo(const MonteCarloSpec& spec, const Model& model,
                       const std::string& where = "monte_carlo");

/// The "monte_carlo" section of a configuration, looking in included files too, or null if
/// there is none. `base_dir` is the folder that relative file names refer to.
json monte_carlo_section(const json& config, const std::string& base_dir = {},
                         const SetupOptions& options = {});

} // namespace flukt

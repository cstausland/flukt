// Measures the framework's overhead: the same rocket flight through the framework and through
// the hand-written reference simulator (tests/validation/reference_rocket.hpp).
//
// The target: the framework takes at most 1.5 times as long as the reference.

#include "reference_rocket.hpp"

#include <flukt/flukt.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace flukt;
using Clock = std::chrono::steady_clock;

namespace {

template <class F>
double once(F&& body) {
    const auto t0 = Clock::now();
    body();
    return std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
}

/// Runs `body` repeatedly for about `budget` seconds and returns the fastest time per run in
/// microseconds. The minimum is the least disturbed by other activity on the machine.
template <class F>
double time_it(F&& body, double budget = 1.0) {
    double best = 1e300;
    const auto start = Clock::now();
    int n = 0;
    while (n < 5 || std::chrono::duration<double>(Clock::now() - start).count() < budget) {
        best = std::min(best, once(body));
        ++n;
    }
    return best;
}

/// Times two bodies alternately, so that changes in machine speed affect both alike.
template <class A, class B>
std::pair<double, double> time_pair(A&& a, B&& b, double budget = 2.0) {
    double best_a = 1e300, best_b = 1e300;
    const auto start = Clock::now();
    int n = 0;
    while (n < 5 || std::chrono::duration<double>(Clock::now() - start).count() < budget) {
        best_a = std::min(best_a, once(a));
        best_b = std::min(best_b, once(b));
        ++n;
    }
    return {best_a, best_b};
}

struct Row {
    std::string name;
    double reference_us;
    double framework_us;
    double setup_us;
    long long steps;
    long long evaluations;
};

Row measure(const std::string& name, const reference::RocketData& data, bool flat) {
    Row row;
    row.name = name;
    const json config = reference::rocket_config(data, flat);
    std::shared_ptr<const Model> model;
    row.setup_us = time_it([&] { model = build_model(config); }, 0.3);
    long long steps = 0;
    long long evaluations = 0;
    const auto [ref, fw] = time_pair(
        [&] {
            reference::Rocket rocket(data, flat);
            rocket.run();
        },
        [&] {
            Simulation sim(model);
            sim.run();
            steps = sim.statistics().steps;
            evaluations = sim.statistics().evaluations;
        });
    row.reference_us = ref;
    row.framework_us = fw;
    row.steps = steps;
    row.evaluations = evaluations;
    return row;
}

/// Batch runs of one model: how the throughput grows with threads, and what an overlay (a new
/// setup for each run) costs compared with starting values (a shared setup).
void batch_scaling() {
    reference::RocketData data;
    const json config = reference::rocket_config(data, false);
    const Batch batch(config);
    const std::size_t runs = 400;
    const std::vector<Variant> plain(runs);
    std::printf("\nBatch of %zu round-Earth flights (shared setup)\n\n", runs);
    std::printf("%8s %12s %10s\n", "threads", "runs/s", "speed-up");
    const unsigned hardware = std::max(1u, std::thread::hardware_concurrency());
    std::vector<unsigned> counts{1};
    for (unsigned n = 2; n < hardware; n *= 2) {
        counts.push_back(n);
    }
    if (hardware > 1) {
        counts.push_back(hardware);
    }
    double single = 0.0;
    for (unsigned n : counts) {
        BatchOptions options;
        options.threads = static_cast<int>(n);
        const double us = time_it([&] { (void)batch.run(plain, options); }, 1.0);
        const double rate = static_cast<double>(runs) / (us * 1e-6);
        if (n == 1) {
            single = rate;
        }
        std::printf("%8u %12.0f %10.2f\n", n, rate, rate / single);
    }
    // One thread, so that the cost per run is clear.
    std::vector<Variant> overlaid(runs / 4);
    for (Variant& v : overlaid) {
        v.overlay = json::object({{"description", "overlay"}});
    }
    BatchOptions one;
    one.threads = 1;
    const double with_overlay = time_it([&] { (void)batch.run(overlaid, one); }, 1.0) /
                                static_cast<double>(overlaid.size());
    std::printf(
        "\nOne thread: %.0f us per run with starting values, %.0f us per run with an overlay\n",
        1e6 / single, with_overlay);
}

#ifdef FLUKT_WITH_LUA
/// The cost of Lua: the flat-Earth rocket with its drag coefficient passed through one, then
/// four, Lua functions that return their input unchanged, so the flight is the same.
void lua_cost() {
    reference::RocketData data;
    const json base = reference::rocket_config(data, true);
    auto with_lua = [&](int functions) {
        json c = base;
        if (functions == 0) {
            return c;
        }
        json& s = c["setup"];
        s["variables"]["cd_0"] = s["models"]["drag"]["cd"];
        for (int k = 1; k <= functions; ++k) {
            s["variables"]["cd_" + std::to_string(k)] = json{
                {"lua", "function(x) return x end"}, {"inputs", {"cd_" + std::to_string(k - 1)}}};
        }
        s["models"]["drag"]["cd"] = "cd_" + std::to_string(functions);
        return c;
    };
    std::printf(
        "\nLua: the flat-Earth rocket with the drag coefficient passed through Lua functions\n\n");
    std::printf("%-20s %12s %12s\n", "case", "per run", "evaluations");
    double us[3] = {1e300, 1e300, 1e300};
    long long evaluations[3] = {};
    const int counts[3] = {0, 1, 4};
    std::shared_ptr<const Model> models[3];
    for (int i = 0; i < 3; ++i) {
        models[i] = build_model(with_lua(counts[i]));
    }
    // The three cases in turn, so that changes in machine speed affect them alike.
    const auto start = Clock::now();
    for (int n = 0; n < 5 || std::chrono::duration<double>(Clock::now() - start).count() < 3.0;
         ++n) {
        for (int i = 0; i < 3; ++i) {
            us[i] = std::min(us[i], once([&] {
                                 Simulation sim(models[i]);
                                 sim.run();
                                 evaluations[i] = sim.statistics().evaluations;
                             }));
        }
    }
    for (int i = 0; i < 3; ++i) {
        const std::string name = counts[i] == 0 ? "no Lua"
                                                : std::to_string(counts[i]) + " Lua function" +
                                                      (counts[i] == 1 ? "" : "s");
        std::printf("%-20s %9.1f us %12lld\n", name.c_str(), us[i], evaluations[i]);
    }
    if (evaluations[0] != evaluations[1] || evaluations[1] != evaluations[2]) {
        std::printf("The flights differ, so the cost of Lua cannot be separated.\n");
        return;
    }
    // Three more functions cost three calls per evaluation. The calls are counted at the
    // integrator's evaluations; event location adds a few, so this is slightly high.
    const double per_call_ns =
        (us[2] - us[1]) * 1000.0 / (3.0 * static_cast<double>(evaluations[1]));
    // What remains of the first function's cost is starting the run's Lua state.
    const double start_us =
        (us[1] - us[0]) - per_call_ns * 1e-3 * static_cast<double>(evaluations[1]);
    std::printf("\nAbout %.0f ns per Lua call, and %.0f us to start a run's Lua state.\n",
                per_call_ns, start_us);
}
#endif

#ifdef FLUKT_WITH_ERFA
/// The cost of the Earth orientation modes: one evaluation, with time advancing by a second per
/// call, and one exact computation with ERFA (which the full mode makes once per interval).
void orientation_cost() {
    std::printf("\nEarth orientation: one evaluation, time advancing 1 s per call\n\n");
    const Epoch epoch = Epoch::parse("2027-06-01T12:00:00Z");
    double sink = 0.0;
    const std::pair<const char*, OrientationMode> modes[] = {{"simple", OrientationMode::simple},
                                                             {"frozen", OrientationMode::frozen},
                                                             {"full", OrientationMode::full}};
    for (const auto& [name, mode] : modes) {
        BodyOrientation::Settings s;
        s.mode = mode;
        s.data.ut1_minus_utc = {0.05};
        s.data.x = {0.12 * 4.8481368e-6};
        s.data.y = {0.38 * 4.8481368e-6};
        const BodyOrientation o(s, epoch, earth_rotation_rate);
        std::vector<double> memory(static_cast<std::size_t>(o.memory_size()), 0.0);
        const int n = 200000;
        const double us = time_it([&] {
            for (int i = 0; i < n; ++i) {
                sink += o.at(static_cast<double>(i), memory).c_inertial_fixed.m[0];
            }
        });
        std::printf("%-8s %8.1f ns per evaluation\n", name, us * 1000.0 / n);
    }
    BodyOrientation::Settings full_settings;
    full_settings.mode = OrientationMode::full;
    const BodyOrientation full(full_settings, epoch, earth_rotation_rate);
    const double us = time_it([&] {
        Mat3 nm, wm;
        for (int i = 0; i < 100; ++i) {
            full.exact_parts(3600.0 * i, nm, wm);
            sink += nm.m[0] + wm.m[0];
        }
    });
    // Printing depends on `sink`, so the compiler cannot drop the work.
    std::printf("One exact computation with ERFA (IAU 2006/2000A): %.1f us%s\n", us / 100.0,
                sink == 0.123 ? " " : "");
}
#endif

} // namespace

int main() {
    std::printf("Framework overhead against the hand-written reference (fastest of many runs)\n\n");
    std::printf("%-34s %8s %8s %12s %12s %8s %12s\n", "case", "steps", "evals", "reference",
                "framework", "ratio", "setup");
    std::vector<Row> rows;
    reference::RocketData flat;
    rows.push_back(measure("3-DOF rocket, flat Earth", flat, true));
    reference::RocketData round;
    rows.push_back(measure("3-DOF rocket, round Earth, J2", round, false));
    reference::RocketData tight;
    tight.rtol = 1e-12;
    tight.atol = 1e-9;
    rows.push_back(measure("3-DOF rocket, round Earth, rtol 1e-12", tight, false));
    bool ok = true;
    for (const Row& r : rows) {
        const double ratio = r.framework_us / r.reference_us;
        ok = ok && ratio <= 1.5;
        std::printf("%-34s %8lld %8lld %9.1f us %9.1f us %8.2f %9.1f us\n", r.name.c_str(), r.steps,
                    r.evaluations, r.reference_us, r.framework_us, ratio, r.setup_us);
    }
    std::printf("\nTarget: ratio at most 1.5. %s\n", ok ? "Met." : "NOT MET.");
    batch_scaling();
#ifdef FLUKT_WITH_LUA
    lua_cost();
#endif
#ifdef FLUKT_WITH_ERFA
    orientation_cost();
#endif
    return ok ? 0 : 1;
}

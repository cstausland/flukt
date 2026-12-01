// Milestone 11: the NASA F-16 models (DAVE-ML), translated by tools/daveml_to_flukt.py into
// examples/data/f16, against the check cases inside the models themselves (tests/data/f16).

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace flukt;

namespace {

json read_json(const std::string& path) {
    std::ifstream in(path);
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return json::parse(s.str());
}

/// Runs every check case of one translated model; returns how many values were compared.
int check_model(const std::string& model) {
    const json checks =
        read_json(std::string(FLUKT_TEST_DATA_DIR) + "/f16/f16_" + model + "_checks.json");
    json config = json::parse(R"json({"format_version": 1, "run": {"central_body": "flat_earth"},
                                       "setup": {"stop": "time >= 1"}})json");
    config["include"] = {std::string(FLUKT_SOURCE_DIR) + "/examples/vehicles/f16/data/f16_" +
                         model + ".jsonc"};
    const auto m = build_model(config);
    int compared = 0;
    for (const json& shot : checks.at("shots")) {
        CAPTURE(shot.at("name").get<std::string>());
        std::vector<std::pair<std::string, double>> inputs;
        for (const auto& [name, value] : shot.at("inputs").items()) {
            inputs.emplace_back(name, value.get<double>());
        }
        Simulation sim(m, inputs);
        for (const auto& entry : shot.at("outputs").items()) {
            const auto& name = entry.key();
            const auto& expected = entry.value();
            CAPTURE(name);
            const double tol =
                expected.at("tol").is_null() ? 1e-6 : expected.at("tol").get<double>();
            CHECK(std::abs(sim.get(name) - expected.at("value").get<double>()) <= tol);
            ++compared;
        }
        // The intermediate values the model's authors listed, to the digits they gave.
        for (const auto& entry : shot.at("internal").items()) {
            const auto& name = entry.key();
            const auto& expected = entry.value();
            CAPTURE(name);
            const double e = expected.get<double>();
            CHECK(std::abs(sim.get(name) - e) <= 1e-6 * std::max(1.0, std::abs(e)));
            ++compared;
        }
    }
    return compared;
}

} // namespace

TEST_CASE("the translated F-16 aerodynamics and engine match the models' own check cases") {
    const int aero = check_model("aero");
    const int prop = check_model("prop");
    MESSAGE("compared " << aero << " aerodynamic and " << prop << " engine values");
    CHECK(aero > 300);
    CHECK(prop > 50);
}

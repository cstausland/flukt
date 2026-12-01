// The places that errors name, as data: the line and column of a JSON syntax error, and the place
// of a configuration error as a JSON pointer into the configuration as written (for editors that
// mark the place, such as a web editor's), and every variable of a model with its description.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <string>

using namespace flukt;

namespace {

/// The error that setting `config` up throws.
ConfigError setup_error(const std::string& config) {
    try {
        [[maybe_unused]] const auto model = build_model(parse_json(config, "configuration"));
    } catch (const ConfigError& e) {
        return e;
    }
    FAIL("the configuration was accepted: " << config);
    return ConfigError("", "");
}

} // namespace

TEST_CASE("a JSON syntax error gives the line and column of its message") {
    const std::string text = "// two lines of comment\n// and then\n{\n  \"a\": 1,\n  \"b\": ]\n}\n";
    try {
        parse_json(text, "configuration");
        FAIL("the text was accepted");
    } catch (const JsonSyntaxError& e) {
        CHECK(e.where() == "configuration");
        CHECK(e.line() == 5);
        CHECK(e.column() == 8);
        CHECK(std::string(e.what()).find("line 5, column 8") != std::string::npos);
    }
    // At the end of the text.
    try {
        parse_json("{\n  \"a\": 1,\n", "configuration");
        FAIL("the text was accepted");
    } catch (const JsonSyntaxError& e) {
        const std::string expected =
            "line " + std::to_string(e.line()) + ", column " + std::to_string(e.column());
        CHECK(e.line() == 3);
        CHECK(std::string(e.what()).find(expected) != std::string::npos);
    }
}

TEST_CASE("the place of an error is found in the configuration as written") {
    const json config = parse_json(R"({
        "format_version": 1,
        "include": ["base.jsonc"],
        "setup": {
            "models": { "drag": { "type": "drag_only", "cd": 0.5 } },
            "variables": { "launch_elevation": { "initial": 1.4 } },
            "record": { "track": { "variables": ["time", "geo.altitude"] } }
        },
        "phases": [
            { "name": "boost", "models": { "thrust": { "type": "thrust" } } },
            { "name": "coast", "at_start": { "vehicle.mass": "vehicle.mass - 3" },
              "until": "time > 20" }
        ]
    })",
                                   "test");
    const auto place = [&](const std::string& where) { return place_in_configuration(where, config); };

    CHECK(place("setup.models.drag.cd").pointer == "/setup/models/drag/cd");
    CHECK(place("setup.models.drag.cd").exact);
    CHECK(place("setup.record.track.variables[1]").pointer == "/setup/record/track/variables/1");
    CHECK(place("phases[1].until").pointer == "/phases/1/until");
    CHECK(place("include").pointer == "/include");
    // A phase by its name; a key with dots in it.
    CHECK(place("phase 'boost': models.thrust").pointer == "/phases/0/models/thrust");
    CHECK(place("phase 'coast': at_start.vehicle.mass").pointer == "/phases/1/at_start/vehicle.mass");
    CHECK(place("phase 'coast'").pointer == "/phases/1");
    CHECK(place("phase 'coast'").exact);
    // A setting the phase inherits from setup is found there.
    CHECK(place("phase 'coast': models.drag.cd").pointer == "/setup/models/drag/cd");
    CHECK(place("phase 'coast': models.drag.cd").exact);
    // As far as the configuration holds the place.
    const ConfigPlace partial = place("phase 'coast': models.parachute.area");
    CHECK(partial.pointer == "/phases/1");
    CHECK_FALSE(partial.exact);
    CHECK(place("setup.models.drag.reference_area").pointer == "/setup/models/drag");
    CHECK_FALSE(place("setup.models.drag.reference_area").exact);
    CHECK(place("phase 'gone': models.drag").pointer == "/setup/models/drag");
    CHECK(place("configuration").pointer.empty());
    CHECK_FALSE(place("configuration").exact);
    CHECK(place("").pointer.empty());
    CHECK(place("").exact);
    // "~" and "/" in keys are escaped as RFC 6901 says.
    const json odd = {{"a/b", {{"c~d", 1}}}};
    CHECK(place_in_configuration("a/b.c~d", odd).pointer == "/a~1b/c~0d");
}

TEST_CASE("a configuration without phases flies setup as its phase 'main'") {
    const std::string text = R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 1 },
            "models": { "gravity": { "type": "constant" }, "drag": { "type": "drag_only" } },
            "stop": "time > 1"
        }
    })";
    // The drag model has no "cd": Flukt names the phase, and the model in the message.
    const ConfigError e = setup_error(text);
    CAPTURE(std::string(e.what()));
    CHECK(e.where() == "phase 'main'");
    const ConfigPlace p = place_in_configuration(e.where(), parse_json(text, "configuration"));
    CHECK(p.pointer == "/setup");
    CHECK(p.exact);
    CHECK(place_in_configuration("phase 'main': models.drag", parse_json(text, "configuration"))
              .pointer == "/setup/models/drag");
}

TEST_CASE("the variables of a model are listed with their shape, origin, unit and description") {
    const auto model = build_model(parse_json(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 2 },
            "variables": { "boost": { "initial": 3, "unit": "N" }, "twice": "2 * boost" },
            "models": { "gravity": { "type": "constant" } },
            "stop": "time > 1"
        }
    })",
                                              "configuration"));
    const json list = variable_list(model->vars);
    REQUIRE(list.size() == static_cast<std::size_t>(model->vars.count()));
    std::string previous;
    for (const json& v : list) {
        CHECK(v.at("name").get<std::string>() > previous);
        previous = v.at("name").get<std::string>();
    }
    const auto find = [&](const std::string& name) {
        for (const json& v : list) {
            if (v.at("name") == name) {
                return v;
            }
        }
        FAIL("no variable " << name);
        return json();
    };
    CHECK(find("geo.altitude").at("unit") == "m");
    CHECK(find("geo.altitude").at("origin") == "computed");
    CHECK(find("state.velocity").at("shape") == "vector");
    CHECK(find("boost").at("origin") == "stored");
    CHECK(find("boost").at("unit") == "N");
    CHECK(find("twice").at("origin") == "defined");
    CHECK(find("vehicle.mass").at("unit") == "kg");
    CHECK_FALSE(find("vehicle.mass").at("description").get<std::string>().empty());
}

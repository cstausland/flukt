// Milestone 23: units in configurations ({"value": 35000, "unit": "ft"}) and in recordings. The
// Python tests compare every unit with pint (tests/python/test_units.py).

#include <flukt/flukt.hpp>
#include <flukt/core/units.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <numbers>
#include <string>

using namespace flukt;

namespace {

constexpr double pi = std::numbers::pi;

std::string error_of(const json& config) {
    try {
        (void)Simulation(build_model(config, ""));
    } catch (const ConfigError& e) {
        return e.what();
    }
    return "no error";
}

bool has(const std::string& text, const std::string& part) {
    if (text.find(part) == std::string::npos) {
        MESSAGE(text);
        return false;
    }
    return true;
}

/// A rocket over the flat Earth, with its numbers given as `numbers` says.
json rocket(const json& numbers) {
    json c = json::parse(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": {
                "position": { "local": { "altitude": 0 } },
                "velocity": { "launch": { "speed": 0, "azimuth": 0, "elevation": 0 } } },
            "vehicle": { "mass": 0, "reference_area": 0 },
            "variables": { "target": { "initial": 0 } },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "us1976" },
                "thrust": { "type": "thrust", "reference_force": 0 },
                "drag": { "type": "drag_only", "cd": 0.4 } },
            "integrator": { "max_step": 1 },
            "record": { "flight": { "variables": ["time", "geo.altitude", "aero.airspeed", "target"],
                                    "every": 0.5 } },
            "stop": "geo.altitude < 0 || time > 30"
        }
    })");
    json& s = c["setup"];
    s["initial_state"]["position"]["local"]["altitude"] = numbers.at("altitude");
    s["initial_state"]["velocity"]["launch"]["speed"] = numbers.at("speed");
    s["initial_state"]["velocity"]["launch"]["azimuth"] = numbers.at("azimuth");
    s["initial_state"]["velocity"]["launch"]["elevation"] = numbers.at("elevation");
    s["vehicle"]["mass"] = numbers.at("mass");
    s["vehicle"]["reference_area"] = numbers.at("area");
    s["variables"]["target"]["initial"] = numbers.at("target");
    s["models"]["thrust"]["reference_force"] = numbers.at("thrust");
    s["integrator"]["max_step"] = numbers.at("max_step");
    s["record"]["flight"]["every"] = numbers.at("every");
    return c;
}

json with_unit(double value, const char* unit) {
    return json{{"value", value}, {"unit", unit}};
}

} // namespace

TEST_CASE("units are read from their symbols, prefixes, powers, products and quotients") {
    const auto u = [](std::string_view text) { return unit_of(text); };
    CHECK(u("m").scale == 1.0);
    CHECK(u("km").scale == 1000.0);
    CHECK(u("ft").scale == 0.3048);
    CHECK(u("kg").scale == doctest::Approx(1.0).epsilon(1e-15));
    CHECK(u("ms").scale == doctest::Approx(1e-3).epsilon(1e-15));
    CHECK(u("min").scale == 60.0);
    CHECK(u("nm").scale == doctest::Approx(1e-9).epsilon(1e-15)); // nanometre, not nautical
    CHECK(u("nmi").scale == 1852.0);
    CHECK(u("kt").scale == 1852.0 / 3600.0);
    CHECK(u("hPa").scale == doctest::Approx(100.0).epsilon(1e-15));
    CHECK(u("\xC2\xB5s").scale == doctest::Approx(1e-6).epsilon(1e-15));
    CHECK(u("m^2").dimension == u("m m").dimension);
    CHECK(u("m\xC2\xB2").scale == 1.0);
    CHECK(u("kg m^2/s").same_dimension(u("N m s")));
    CHECK(u("N m").same_dimension(u("J")));
    CHECK(u("kg*m^2").same_dimension(u("kg m^2")));
    CHECK(u("kg/m s").same_dimension(u("kg m^-1 s^-1")));
    CHECK(u("1/s").same_dimension(u("Hz")));
    CHECK(u("rpm").scale == doctest::Approx(2 * pi / 60).epsilon(1e-15));
    CHECK(u("rpm").same_dimension(u("rad/s")));
    CHECK(u("deg/s").scale == doctest::Approx(pi / 180).epsilon(1e-15));
    CHECK(u("ft^2").scale == doctest::Approx(0.09290304).epsilon(1e-15));
    CHECK(u("lbf").scale == doctest::Approx(4.4482216152605).epsilon(1e-15));
    CHECK(u("slug").scale == doctest::Approx(14.593902937206365).epsilon(1e-15));
    CHECK(u("psi").scale == doctest::Approx(6894.757293168361).epsilon(1e-14));
    CHECK(u("%").scale == 0.01);
    CHECK(u("").dimension == u("1").dimension);
    // A temperature scale with another zero applies on its own; in a quotient it is a difference.
    CHECK(u("degC").offset == 273.15);
    CHECK(u("degC/s").offset == 0.0);
    CHECK(u("degF").scale == doctest::Approx(5.0 / 9.0).epsilon(1e-15));
    // Radians are not pure numbers: degrees cannot become a gain by mistake.
    CHECK(!u("rad").same_dimension(u("")));
    CHECK(!u("rad/s").same_dimension(u("Hz")));
    for (const char* wrong : {"furlong", "m^", "m^x", "/s", "kgg", "m//s", "Km", "mft"}) {
        CAPTURE(wrong);
        CHECK(!parse_unit(wrong));
    }
    CHECK_THROWS_WITH((void)unit_of("furlong"), doctest::Contains("not a unit Flukt knows"));
    CHECK(dimension_name(u("kt")) == "speed");
    CHECK(dimension_name(u("lbf")) == "force");
    CHECK(dimension_name(u("A s/kg")) == "quantity in kg^-1 s A");
    CHECK(si_unit(u("kt")) == "m/s");
    CHECK(si_unit(u("ft lbf")) == "kg m^2/s^2");
    CHECK(si_unit(u("deg/s^2")) == "rad/s^2");
    CHECK(si_unit(u("slug ft^2")) == "kg m^2");
    CHECK(si_unit(u("degF")) == "K");
    CHECK(si_unit(u("%")).empty());
    // Noise densities: half powers and square roots.
    CHECK(u("m/s^2 / sqrt(Hz)").same_dimension(u("m s^-1.5")));
    CHECK(u("rad/s / sqrt(s)").same_dimension(u("rad s^-1.5")));
    CHECK(u("deg/s/sqrt(h)").scale == doctest::Approx(pi / 180.0 / 60.0).epsilon(1e-15));
    CHECK(u("ug/sqrt(Hz)").scale == doctest::Approx(1e-9).epsilon(1e-15));
    CHECK(si_unit(u("m/s^2 / sqrt(Hz)")) == "m/s^1.5");
    CHECK(!parse_unit("sqrt(sqrt(Hz))"));
    CHECK(!parse_unit("sqrt(degC)"));
    CHECK(u("sfu").scale == 1e-22);
    CHECK(u("sfu").same_dimension(u("W/m^2/Hz")));
}

TEST_CASE("values convert between units, and only between units of one dimension") {
    CHECK(convert(35000.0, "ft", "m") == 35000.0 * 0.3048);
    CHECK(convert(250.0, "kt", "m/s") == doctest::Approx(250.0 * 1852.0 / 3600.0).epsilon(1e-15));
    CHECK(convert(100.0, "degC", "K") == doctest::Approx(373.15).epsilon(1e-15));
    CHECK(convert(212.0, "degF", "degC") == doctest::Approx(100.0).epsilon(1e-14));
    CHECK(convert(0.0, "degF", "K") == doctest::Approx(255.3722222222222).epsilon(1e-14));
    CHECK(convert(10.0, "degC/s", "K/s") == doctest::Approx(10.0).epsilon(1e-15));
    CHECK(convert(1.0, "atm", "psi") == doctest::Approx(14.695948775513449).epsilon(1e-14));
    CHECK(convert(90.0, "deg", "rad") == doctest::Approx(pi / 2).epsilon(1e-15));
    CHECK(convert(1.0, "rev", "deg") == doctest::Approx(360.0).epsilon(1e-15));
    CHECK(convert(1.0, "g0", "ft/s^2") == doctest::Approx(32.17404855643045).epsilon(1e-14));
    // A unit that is only a name converts to itself.
    CHECK(convert(3.0, "widgets", "widgets") == 3.0);
    CHECK_THROWS_WITH((void)convert(1.0, "ft", "s"),
                      doctest::Contains("'ft' is a length and 's' a time"));
    CHECK_THROWS_WITH((void)convert(1.0, "deg", ""), doctest::Contains("an angle"));
    const Conversion c = conversion("degC", "degF");
    CHECK(c(100.0) == doctest::Approx(212.0).epsilon(1e-14));
    CHECK(conversion("m", "m").identity());
}

TEST_CASE("every unit of the built-in variables and models is a unit Flukt knows") {
    // Every example, built: its variables are those of the models it uses.
    int checked = 0;
    for (const auto& entry :
         std::filesystem::directory_iterator(std::string(FLUKT_SOURCE_DIR) + "/examples")) {
        const std::string path = entry.path().generic_string();
        if (!path.ends_with(".jsonc")) {
            continue;
        }
        CAPTURE(path);
        std::shared_ptr<const Model> model;
        try {
            model = build_model(parse_json(DiskFileProvider().read(path, ""), path),
                                parent_folder(path));
        } catch (const Error&) {
            continue; // needs data files that are downloaded (JPL's ephemerides and the like)
        }
        for (const std::string& name : model->vars.names()) {
            const auto r = model->vars.try_resolve(name);
            const std::string& unit = model->vars[r->variable].unit;
            INFO(name << " in '" << unit << "'");
            CHECK(parse_unit(unit).has_value());
            ++checked;
        }
    }
    CHECK(checked > 1000);
}

TEST_CASE("a configuration with units flies as the same configuration in SI units") {
    const json si = {{"altitude", convert(30.0, "ft", "m")},
                     {"speed", convert(80.0, "kt", "m/s")},
                     {"azimuth", convert(45.0, "deg", "rad")},
                     {"elevation", convert(80.0, "deg", "rad")},
                     {"mass", convert(40.0, "lb", "kg")},
                     {"area", convert(0.25, "ft^2", "m^2")},
                     {"target", convert(3000.0, "ft", "m")},
                     {"thrust", convert(90.0, "lbf", "N")},
                     {"max_step", 0.25},
                     {"every", 0.5}};
    const json given = {{"altitude", with_unit(30.0, "ft")},
                        {"speed", with_unit(80.0, "kt")},
                        {"azimuth", with_unit(45.0, "deg")},
                        {"elevation", with_unit(80.0, "deg")},
                        {"mass", with_unit(40.0, "lb")},
                        {"area", with_unit(0.25, "ft^2")},
                        {"target", with_unit(3000.0, "ft")},
                        {"thrust", with_unit(90.0, "lbf")},
                        {"max_step", with_unit(250.0, "ms")},
                        {"every", with_unit(500.0, "ms")}};
    Simulation a(build_model(rocket(si), ""));
    Simulation b(build_model(rocket(given), ""));
    REQUIRE(a.run().finished());
    REQUIRE(b.run().finished());
    CHECK(a.results("flight").data == b.results("flight").data);
    CHECK(a.time() == b.time());
    // A stored variable given with a unit, and without one of its own, is in SI units.
    const auto target = b.model().vars.try_resolve("target");
    CHECK(b.model().vars[target->variable].unit == "m");
    CHECK(b.get("target") == doctest::Approx(914.4).epsilon(1e-15));

    // A recorder in other units.
    json in_feet = rocket(given);
    in_feet["setup"]["record"]["flight"]["units"] = {{"geo.altitude", "ft"},
                                                     {"aero.airspeed", "kt"}};
    Simulation c(build_model(in_feet, ""));
    REQUIRE(c.run().finished());
    const Recording& r = c.results("flight");
    CHECK(r.units == std::vector<std::string>{"s", "ft", "kt", "m"});
    const Recording& r_si = a.results("flight");
    for (std::size_t i = 0; i < r.rows(); ++i) {
        CHECK(r.data[1][i] == doctest::Approx(r_si.data[1][i] / 0.3048).epsilon(1e-15));
        CHECK(r.data[2][i] == doctest::Approx(r_si.data[2][i] * 3600.0 / 1852.0).epsilon(1e-15));
        CHECK(r.data[0][i] == r_si.data[0][i]);
    }
}

TEST_CASE("tables take the units of their values and breakpoints") {
    // A thrust curve in lbf against milliseconds equals the same curve in N against seconds.
    auto flight = [](const json& thrust) {
        json c = rocket({{"altitude", 0.0},
                         {"speed", 1.0},
                         {"azimuth", 0.0},
                         {"elevation", 1.4},
                         {"mass", 20.0},
                         {"area", 0.02},
                         {"target", 0.0},
                         {"thrust", thrust},
                         {"max_step", 0.25},
                         {"every", 0.5}});
        Simulation s(build_model(c, ""));
        REQUIRE(s.run().finished());
        return s.results("flight").data;
    };
    const double lbf = 4.4482216152605;
    const json si = {{"table", {{"axes", {{0.0, 1.5, 3.0}}}, {"values", {600.0 * lbf, 500.0 * lbf, 0.0}}}},
                     {"inputs", {"time"}},
                     {"out_of_range", "clamp"}};
    const json given = {{"table", {{"axes", {{0.0, 1500.0, 3000.0}}}, {"values", {600.0, 500.0, 0.0}}}},
                        {"inputs", {"time"}},
                        {"out_of_range", "clamp"},
                        {"unit", "lbf"},
                        {"input_units", {"ms"}}};
    const auto a = flight(si);
    const auto b = flight(given);
    REQUIRE(a.size() == b.size());
    for (std::size_t c = 0; c < a.size(); ++c) {
        REQUIRE(a[c].size() == b[c].size());
        for (std::size_t i = 0; i < a[c].size(); ++i) {
            CHECK(b[c][i] == doctest::Approx(a[c][i]).epsilon(1e-12));
        }
    }
    json wrong = given;
    wrong["unit"] = "m";
    json config = rocket({{"altitude", 0.0}, {"speed", 1.0}, {"azimuth", 0.0}, {"elevation", 1.4},
                          {"mass", 20.0}, {"area", 0.02}, {"target", 0.0}, {"thrust", wrong},
                          {"max_step", 0.25}, {"every", 0.5}});
    CHECK(has(error_of(config), "'m' is a length and 'N' a force"));
    wrong = given;
    wrong["value_scale"] = 2.0;
    config["setup"]["models"]["thrust"]["reference_force"] = wrong;
    CHECK(has(error_of(config), "give \"unit\" or \"value_scale\", not both"));
}

TEST_CASE("a value with a unit that does not fit is refused, with where and why") {
    json base = rocket({{"altitude", 0.0}, {"speed", 30.0}, {"azimuth", 0.0}, {"elevation", 1.4},
                        {"mass", 20.0}, {"area", 0.02}, {"target", 0.0}, {"thrust", 0.0},
                        {"max_step", 0.25}, {"every", 0.5}});
    json c = base;
    c["setup"]["vehicle"]["mass"] = with_unit(20.0, "m");
    CHECK(has(error_of(c), "vehicle.mass.unit: 'm' is a length, but 'vehicle.mass' is a mass "
                           "(in kg)"));
    c = base;
    c["setup"]["vehicle"]["mass"] = with_unit(20.0, "kilos");
    CHECK(has(error_of(c), "'kilos' is not a unit Flukt knows"));
    c = base;
    c["setup"]["models"]["drag"]["cd"] = with_unit(0.4, "deg");
    CHECK(has(error_of(c), "has no unit (it is a pure number)"));
    c = base;
    c["setup"]["initial_state"]["velocity"]["launch"]["elevation"] = with_unit(80.0, "ft");
    CHECK(has(error_of(c), "'ft' is a length, but the value here is an angle (in rad)"));
    c = base;
    c["run"]["max_steps"] = with_unit(10.0, "s");
    CHECK(has(error_of(c), "run.max_steps: this setting takes a number without a unit"));
    c = base;
    c["setup"]["record"]["flight"]["units"] = {{"geo.altitude", "kg"}};
    CHECK(has(error_of(c), "'m' is a length and 'kg' a mass"));
    c = base;
    c["setup"]["record"]["flight"]["units"] = {{"geo.speed", "kt"}};
    CHECK(has(error_of(c), "the recorder does not record 'geo.speed'"));
    c = base;
    c["setup"]["variables"]["target"] = {{"initial", with_unit(3.0, "ft")}, {"unit", "s"}};
    CHECK(has(error_of(c), "'ft' is a length, but 'target' is a time (in s)"));
    // A declared unit, and a value in another unit of the same dimension.
    c = base;
    c["setup"]["variables"]["target"] = {{"initial", with_unit(3.0, "ft")}, {"unit", "km"}};
    Simulation s(build_model(c, ""));
    CHECK(s.get("target") == doctest::Approx(3.0 * 0.3048 / 1000.0).epsilon(1e-15));
}

TEST_CASE("Monte Carlo dispersions may be given with units") {
    const MonteCarloSpec spec = parse_monte_carlo(json::parse(R"({
        "runs": 3,
        "dispersions": {
            "elevation": { "normal": { "mean": { "value": 80, "unit": "deg" },
                                       "sd": { "value": 30, "unit": "arcmin" } } },
            "temperature": { "uniform": { "min": { "value": 10, "unit": "degC" },
                                          "max": { "value": 20, "unit": "degC" } } } } })"));
    REQUIRE(spec.dispersions.size() == 2);
    const Dispersion& e = spec.dispersions[0].variable == "elevation" ? spec.dispersions[0]
                                                                       : spec.dispersions[1];
    const Dispersion& t = spec.dispersions[0].variable == "elevation" ? spec.dispersions[1]
                                                                       : spec.dispersions[0];
    CHECK(e.mean == doctest::Approx(80.0 * pi / 180.0).epsilon(1e-15));
    CHECK(e.sd == doctest::Approx(0.5 * pi / 180.0).epsilon(1e-15));
    CHECK(t.min == doctest::Approx(283.15).epsilon(1e-15));
    CHECK(t.max == doctest::Approx(293.15).epsilon(1e-15));
    CHECK_THROWS_WITH((void)parse_monte_carlo(json::parse(
                          R"({"dispersions": {"x": {"normal": {"mean": {"value": 1, "unit": "m"},
                                                               "sd": 0.1}}}})")),
                      doctest::Contains("give every number of the distribution with a unit, or none"));
    CHECK_THROWS_WITH((void)parse_monte_carlo(json::parse(
                          R"({"dispersions": {"x": {"uniform": {"min": {"value": 1, "unit": "m"},
                                                                "max": {"value": 1, "unit": "s"}}}}})")),
                      doctest::Contains("measure different things"));
}

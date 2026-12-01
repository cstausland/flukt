// Milestone 10 acceptance: orbits against Orekit (tests/data/orekit). Orekit was given the same
// gravity field, Earth orientation data and gravitational parameters; it uses JPL's DE440 for
// the Sun, the Moon and the planets, where Flukt uses ERFA's analytic ephemerides.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

#if FLUKT_WITH_ERFA

namespace {

json reference() {
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/orekit/orekit_reference.json");
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return json::parse(s.str());
}

Vec3 vec(const json& v) {
    return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

/// The configuration for one of the reference cases. With `jpl`, the Sun, the Moon and the
/// planets come from extracts of JPL's DE440 (tests/data/jpl), as in Orekit.
json configuration(const json& ref, const json& c, bool jpl = false) {
    const std::string name = c.at("name").get<std::string>();
    json cfg = json::parse(R"json({
        "format_version": 1,
        "setup": {
            "vehicle": { "mass": 100 },
            "integrator": { "method": "dop853", "rtol": 1e-13, "atol": 1e-9,
                            "tolerances": { "state.position": { "rtol": 0, "atol": 1e-6 } } }
        }
    })json");
    cfg["run"]["epoch"] = ref.at("epoch");
    if (jpl) {
        cfg["run"]["ephemerides"] = std::string(FLUKT_TEST_DATA_DIR) + "/jpl/de440s_extract.bsp";
    }
    json& s = cfg["setup"];
    s["initial_state"]["position"] = {{"cartesian", c.at("position")}, {"frame", "inertial"}};
    s["initial_state"]["velocity"] = {{"cartesian", c.at("velocity")}, {"frame", "inertial"}};
    if (name.starts_with("leo") || name.starts_with("geo")) {
        cfg["run"]["central_body"] = "earth";
        cfg["run"]["earth_orientation"] = {{"mode", "full"}, {"data", ref.at("earth_orientation")}};
    }
    if (name == "leo_eigen6s_20x20") {
        s["models"]["gravity"] = {
            {"type", "harmonics"},
            {"coefficients", std::string(FLUKT_TEST_DATA_DIR) + "/orekit/eigen6s_20x20.gfc"}};
    } else {
        s["models"]["gravity"] = {{"type", "point_mass"}, {"mu", c.at("mu")}};
    }
    if (name == "leo_sun_moon") {
        s["models"]["sun"] = {{"type", "third_body"}, {"body", "sun"}};
        s["models"]["moon"] = {{"type", "third_body"}, {"body", "moon"}};
    }
    if (name == "leo_srp_no_shadow") {
        s["models"]["light"] = {{"type", "radiation_pressure"},
                                {"area", c.at("area")},
                                {"cr", c.at("cr")},
                                {"shadow", "none"}};
    }
    if (name == "leo_sun_moon_srp" || name == "geo_sun_moon_srp") {
        s["models"]["sun"] = {{"type", "third_body"}, {"body", "sun"}};
        s["models"]["moon"] = {{"type", "third_body"}, {"body", "moon"}};
        s["models"]["light"] = {{"type", "radiation_pressure"},
                                {"area", c.at("area")},
                                {"cr", c.at("cr")},
                                {"shadow", "conical"}};
    }
    if (name == "leo_drag_nrlmsise00") {
        const json& a = c.at("activity");
        s["models"]["atmosphere"] = {{"type", "nrlmsise00"},
                                     {"f107", a.at("f107")},
                                     {"f107a", a.at("f107a")},
                                     {"ap", a.at("ap")}};
        s["models"]["drag"] = {{"type", "drag_only"}, {"cd", c.at("cd")}};
        s["vehicle"]["reference_area"] = c.at("area");
    }
    if (name == "leo_solid_tides") {
        s["models"]["tides"] = {{"type", "solid_tides"},
                                {"mu", c.at("mu")},
                                {"radius", c.at("radius")},
                                {"tide_system", "tide_free"},
                                {"pole_tide", false}};
    }
    if (name == "leo_ocean_tides") {
        s["models"]["tides"] = {
            {"type", "ocean_tides"},
            {"coefficients", std::string(FLUKT_TEST_DATA_DIR) + "/orekit/fes2004_20x20.dat"},
            {"degree", c.at("degree")},
            {"mu", c.at("mu")},
            {"radius", c.at("radius")},
            {"secondary_waves", false},
            {"pole_tide", false}};
    }
    if (name == "leo_tides_with_pole_tides") {
        s["models"]["solid"] = {{"type", "solid_tides"},   {"mu", c.at("mu")},
                                {"radius", c.at("radius")}, {"tide_system", "zero_tide"},
                                {"mean_pole", "2010"}};
        s["models"]["ocean"] = {
            {"type", "ocean_tides"},
            {"coefficients", std::string(FLUKT_TEST_DATA_DIR) + "/orekit/fes2004_20x20.dat"},
            {"degree", c.at("degree")},
            {"mu", c.at("mu")},
            {"radius", c.at("radius")},
            {"secondary_waves", false},
            {"mean_pole", "2010"}};
    }
    if (name == "moon_orbit_earth_sun") {
        cfg["run"]["central_body"] = "moon";
        cfg["run"]["orientation"] = "frozen";
        s["models"]["earth"] = {
            {"type", "third_body"}, {"body", "earth"}, {"mu", c.at("mu_earth")}};
        s["models"]["sun"] = {{"type", "third_body"}, {"body", "sun"}, {"mu", c.at("mu_sun")}};
    }
    if (name == "cruise_planets") {
        cfg["run"]["central_body"] = "sun";
        cfg["run"]["orientation"] = "frozen";
        for (const auto& [planet, mu] : c.at("planet_mu").items()) {
            s["models"][planet] = {{"type", "third_body"}, {"body", planet}, {"mu", mu}};
        }
    }
    return cfg;
}

/// The largest distance from Orekit's positions over the run, m.
double largest_difference(const json& ref, const json& c, bool jpl = false) {
    Simulation sim = Simulation::from_config(configuration(ref, c, jpl));
    double worst = 0.0;
    for (const json& p : c.at("trajectory")) {
        sim.advance_to(p.at("t").get<double>());
        const Vec3 r{sim.get("inertial.position.x"), sim.get("inertial.position.y"),
                     sim.get("inertial.position.z")};
        worst = std::max(worst, norm(r - vec(p.at("position"))));
    }
    return worst;
}

} // namespace

TEST_CASE("orbits match Orekit") {
    const json ref = reference();
    // How far Flukt may be from Orekit over the case's duration, m, and why. The results were
    // 0.9 mm, 1.0 mm, 0.9 mm, 0.3 mm, 0.65 m, 7.1 mm, 0.3 mm (three tide cases), 6.4 cm and
    // 15 m.
    const std::map<std::string, double> allowed{
        // Same field, same Earth orientation data: the integrators and the interpolation of the
        // data differ.
        {"leo_eigen6s_20x20", 0.01},
        // In low orbit, the Sun and the Moon pull too weakly for ERFA's errors in their positions
        // to show.
        {"leo_sun_moon_srp", 0.01},
        {"leo_sun_moon", 0.01},
        {"leo_srp_no_shadow", 0.01},
        // ERFA's Moon is a few arcseconds off DE440's, which moves an orbit in GEO by about a
        // metre in three days, and the Earth and the Sun seen from the Moon by about as much.
        {"geo_sun_moon_srp", 2.0},
        {"moon_orbit_earth_sun", 0.5},
        // ERFA's planets are off by thousands of kilometres.
        {"cruise_planets", 100.0},
        // Drag moves this orbit by 7.9 km in a day. Orekit, too, takes the local apparent solar
        // time and the density with anomalous oxygen: with the mean solar time Flukt would be
        // 0.9 m away, without anomalous oxygen 5.3 m.
        {"leo_drag_nrlmsise00", 0.05},
        // Tides (IERS Conventions 2010) move this orbit by 31 m (solid), 1.8 m (ocean, to degree
        // 20) and 6 cm (pole tides) in a day. The last case uses Orekit's mean pole of 2010;
        // with Flukt's default, the secular pole of 2018, it would end 33 cm away.
        {"leo_solid_tides", 0.01},
        {"leo_ocean_tides", 0.01},
        {"leo_tides_with_pole_tides", 0.01}};
    for (const json& c : ref.at("cases")) {
        const std::string name = c.at("name").get<std::string>();
        CAPTURE(name);
        const double d = largest_difference(ref, c);
        MESSAGE(name << ": largest distance from Orekit " << d << " m over "
                     << c.at("duration").get<double>() / 86400.0 << " days");
        CHECK(d < allowed.at(name));
    }
}

TEST_CASE("orbits match Orekit with JPL's DE440") {
    // The same cases with the positions of the Sun, the Moon and the planets from DE440, as in
    // Orekit. The results were 0.9 mm, 0.3 mm, 0.3 mm, 0.3 mm, 0.2 mm, 7.1 mm (drag), 0.3 mm
    // (three tide cases), 1.7 cm and 1.8 mm. Around the Moon 1.7 cm remain, which points of the ephemeris every 5 minutes
    // instead of every hour do not change; not investigated further.
    const json ref = reference();
    for (const json& c : ref.at("cases")) {
        const std::string name = c.at("name").get<std::string>();
        CAPTURE(name);
        const double d = largest_difference(ref, c, true);
        MESSAGE(name << " with DE440: largest distance from Orekit " << d << " m over "
                     << c.at("duration").get<double>() / 86400.0 << " days");
        CHECK(d < (name == "moon_orbit_earth_sun" ? 0.05 : 0.01));
    }
}

TEST_CASE("state transition matrices match Orekit's") {
    // Orekit integrates the variational equations with its own partial derivatives of the
    // forces (tests/data/orekit/make_stm.py); Flukt differentiates its models numerically.
    const json ref = reference();
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/orekit/orekit_stm.json");
    REQUIRE(in.good());
    std::stringstream text;
    text << in.rdbuf();
    const json stm = json::parse(text.str());
    const std::vector<std::string> names{"state.position.x", "state.position.y",
                                         "state.position.z", "state.velocity.x",
                                         "state.velocity.y", "state.velocity.z"};
    for (const json& c : stm.at("cases")) {
        const std::string name = c.at("name").get<std::string>();
        CAPTURE(name);
        const json* trajectory_case = nullptr;
        for (const json& t : ref.at("cases")) {
            if (t.at("name") == name) {
                trajectory_case = &t;
            }
        }
        REQUIRE(trajectory_case != nullptr);
        json cfg = configuration(ref, *trajectory_case);
        cfg["run"]["integration_frame"] = "earth_inertial";
        cfg["run"]["sensitivities"] = json::object();
        const bool drag = c.contains("parameters");
        if (drag) {
            cfg["setup"]["variables"]["drag_coefficient"] = {{"initial", trajectory_case->at("cd")}};
            cfg["setup"]["models"]["drag"]["cd"] = "drag_coefficient";
            cfg["run"]["sensitivities"]["parameters"] = {"drag_coefficient"};
            // The sensitivity to the drag coefficient is all drag, a millionth of gravity, which
            // the run's own steps (chosen for the position) resolve to 3e-5 only (analysis.md).
            cfg["setup"]["integrator"]["max_step"] = 10.0;
        }
        Simulation sim = Simulation::from_config(cfg);
        sim.advance_to(c.at("duration").get<double>());
        const Sensitivities s = sim.sensitivities();
        std::vector<std::size_t> rows;
        for (const std::string& n : names) {
            rows.push_back(static_cast<std::size_t>(
                std::find(s.states.begin(), s.states.end(), n) - s.states.begin()));
        }
        // Block by block (position and velocity, by position and velocity), relative to the
        // block's largest element.
        double worst = 0.0;
        for (int bi = 0; bi < 2; ++bi) {
            for (int bj = 0; bj < 2; ++bj) {
                double largest = 0.0, difference = 0.0;
                for (int i = 3 * bi; i < 3 * bi + 3; ++i) {
                    for (int j = 3 * bj; j < 3 * bj + 3; ++j) {
                        const double theirs = c.at("state_transition")[static_cast<std::size_t>(i)]
                                                  [static_cast<std::size_t>(j)].get<double>();
                        const double ours = s.state_transition(rows[static_cast<std::size_t>(i)],
                                                               rows[static_cast<std::size_t>(j)]);
                        largest = std::max(largest, std::abs(theirs));
                        difference = std::max(difference, std::abs(ours - theirs));
                    }
                }
                worst = std::max(worst, difference / largest);
            }
        }
        MESSAGE(name << ": state transition matrix within " << worst << " of Orekit's");
        CHECK(worst < 1e-6);
        if (drag) {
            const json theirs = c.at("parameters").begin().value(); // a copy (GCC: dangling)
            double largest = 0.0, difference = 0.0;
            for (std::size_t i = 0; i < 6; ++i) {
                largest = std::max(largest, std::abs(theirs[i].get<double>()));
                difference = std::max(difference, std::abs(s.parameter_sensitivity(rows[i], 0) -
                                                            theirs[i].get<double>()));
            }
            MESSAGE(name << ": sensitivity to the drag coefficient within " << difference / largest
                         << " of Orekit's");
            CHECK(difference / largest < 1e-5);
        }
    }
}

TEST_CASE("flat plates: sunlight and the Earth's albedo and infrared match Orekit") {
    // orekit_plates.json (make_plates.py): four plates in the attitude of the GCRF, at four
    // points on the sunlit side, against Orekit's panels; and the Earth's albedo and infrared
    // (Knocke's model) as the pressure vector Orekit adds up over the visible Earth.
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/orekit/orekit_plates.json");
    REQUIRE(in.good());
    std::stringstream text;
    text << in.rdbuf();
    const json plates = json::parse(text.str());
    const json ref = reference();
    constexpr double au = 149597870700.0;
    const double flux = plates.at("solar_flux").get<double>() *
                        std::pow(plates.at("reference_distance").get<double>() / au, 2);
    double worst_sun = 0.0, worst_earth = 0.0;
    for (const json& c : plates.at("cases")) {
        json cfg = json::parse(R"json({
            "format_version": 1,
            "run": { "central_body": "earth" },
            "setup": {
                "motion": "6dof",
                "vehicle": { "inertia": [10, 10, 10] },
                "initial_state": { "attitude": { "inertial": { "yaw": 0, "pitch": 0, "roll": 0 } },
                                   "angular_velocity": { "inertial": [0, 0, 0] } },
                "models": { "gravity": { "type": "point_mass" } }
            }
        })json");
        cfg["run"]["epoch"] = plates.at("epoch");
        cfg["run"]["earth_orientation"] = {{"mode", "full"}, {"data", ref.at("earth_orientation")}};
        cfg["run"]["ephemerides"] = std::string(FLUKT_TEST_DATA_DIR) + "/jpl/de440s_extract.bsp";
        json& s = cfg["setup"];
        s["vehicle"]["mass"] = plates.at("mass");
        s["initial_state"]["position"] = {{"cartesian", c.at("position")}, {"frame", "inertial"}};
        s["initial_state"]["velocity"] = {{"cartesian", c.at("velocity")}, {"frame", "inertial"}};
        s["models"]["sunlight"] = {{"type", "sunlight"}, {"solar_flux", flux}};
        s["models"]["plates"] = {{"type", "plates"},
                                 {"plates", plates.at("plates")},
                                 {"sunlight", "sunlight"},
                                 {"earth_radiation", true},
                                 {"earth_resolution", plates.at("resolution")}};
        Simulation sim = Simulation::from_config(cfg);
        auto inertial = [&](const char* name) {
            const std::vector<double> m = sim.get_values("body.c_int_body");
            const std::vector<double> f = sim.get_values(name);
            Vec3 out{};
            for (int i = 0; i < 3; ++i) {
                double x = 0.0;
                for (int k = 0; k < 3; ++k) {
                    x += m[static_cast<std::size_t>(3 * i + k)] * f[static_cast<std::size_t>(k)];
                }
                (i == 0 ? out.x : i == 1 ? out.y : out.z) = x;
            }
            return out / plates.at("mass").get<double>();
        };
        const Vec3 sun = inertial("plates.radiation_force_body");
        const Vec3 earth = vec(json(sim.get_values("plates.earth_flux")));
        const Vec3 sun_ref = vec(c.at("sunlight"));
        const Vec3 earth_ref = vec(c.at("earth_flux"));
        worst_sun = std::max(worst_sun, norm(sun - sun_ref) / norm(sun_ref));
        worst_earth = std::max(worst_earth, norm(earth - earth_ref) / norm(earth_ref));
    }
    MESSAGE("plates against Orekit: sunlight within " << worst_sun << ", albedo and infrared within "
                                                       << worst_earth << " (relative)");
    CHECK(worst_sun < 1e-9);
    CHECK(worst_earth < 1e-3);
}

#endif

// Milestone 24: the terrain, atmospheres off the standard, and buoyancy.

#include <flukt/flukt.hpp>
#include <flukt/frames/earth.hpp>
#include <flukt/models/physics.hpp>
#include <flukt/models/terrain.hpp>

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double deg = std::numbers::pi / 180.0;

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

// The standard's layers, written again here: geopotential base (m), temperature (K) and lapse
// rate (K/m).
struct StdLayer {
    double base, temp, lapse;
};
constexpr std::array<StdLayer, 7> std_layers{{{0, 288.15, -0.0065},
                                              {11000, 216.65, 0.0},
                                              {20000, 216.65, 0.001},
                                              {32000, 228.65, 0.0028},
                                              {47000, 270.65, 0.0},
                                              {51000, 270.65, -0.0028},
                                              {71000, 214.65, -0.002}}};
constexpr double gas_constant = 8.31432 / 0.0289644;
constexpr double g0 = 9.80665;
constexpr double r0 = 6356766.0;

/// The standard temperature and pressure at a geopotential altitude, layer by layer from sea
/// level.
void standard(double h, double& t, double& p) {
    p = 101325.0;
    for (std::size_t i = 0; i < std_layers.size(); ++i) {
        const StdLayer& l = std_layers[i];
        const double top = i + 1 < std_layers.size() ? std_layers[i + 1].base : 1e9;
        const double end = (i == 0 && h < 0.0) ? h : std::min(h, top);
        const double t_end = l.temp + l.lapse * (end - l.base);
        p *= l.lapse == 0.0 ? std::exp(-g0 * (end - l.base) / (gas_constant * l.temp))
                            : std::pow(t_end / l.temp, -g0 / (gas_constant * l.lapse));
        t = t_end;
        if (h < top) {
            return;
        }
    }
}

/// The pressure altitude of a pressure, by bisection.
double pressure_altitude(double p) {
    double lo = -5000.0, hi = 84852.0;
    for (int i = 0; i < 80; ++i) {
        const double mid = 0.5 * (lo + hi);
        double t = 0.0, pm = 0.0;
        standard(mid, t, pm);
        (pm > p ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

/// The temperature of the off-standard day at a pressure: the standard's at its pressure
/// altitude, plus the offset (in full below 71 km, fading out by 84.852 km).
double offset_temperature(double p, double dt) {
    const double h = pressure_altitude(p);
    double t = 0.0, ps = 0.0;
    standard(h, t, ps);
    const double share = h <= 71000.0 ? 1.0 : std::max(0.0, (84852.0 - h) / (84852.0 - 71000.0));
    return t + dt * share;
}

/// A body of 1 m^3 and the given mass, in a fluid of constant density, six degrees of freedom.
json floating(double mass, double density) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "inertia": [1, 1, 1] },
            "initial_state": { "position": { "local": { "altitude": -50 } },
                               "velocity": { "ned": [0, 0, 0] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "models": {
                "gravity": { "type": "constant", "g": 9.81 },
                "atmosphere": { "type": "custom", "pressure": 2e5, "temperature": 288.15 },
                "buoyancy": { "type": "buoyancy", "volume": 1 }
            },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
    c["setup"]["vehicle"]["mass"] = mass;
    c["setup"]["models"]["atmosphere"]["density"] = density;
    return c;
}

} // namespace

TEST_CASE("an atmosphere off the standard is hydrostatic with its own temperatures") {
    const double dt = 20.0, p0 = 99000.0;
    // Integrate dp/dz = -p g(z) / (R T(p)) upwards from the ground, independently, with RK4.
    double z = 0.0, p = p0;
    auto rate = [&](double zz, double pp) {
        const double g = g0 * (r0 / (r0 + zz)) * (r0 / (r0 + zz));
        return -pp * g / (gas_constant * offset_temperature(pp, dt));
    };
    const double step = 2.0;
    double worst_p = 0.0, worst_t = 0.0;
    for (int i = 0; i <= 40000; ++i) {
        if (i % 2500 == 0) {
            const AtmosphereState s = us1976(z, dt, p0);
            const double t = offset_temperature(p, dt);
            worst_p = std::max(worst_p, std::abs(s.pressure / p - 1.0));
            worst_t = std::max(worst_t, std::abs(s.temperature - t));
            CHECK(s.density == doctest::Approx(s.pressure / (gas_constant * s.temperature)).epsilon(1e-12));
        }
        const double k1 = rate(z, p);
        const double k2 = rate(z + step / 2, p + step / 2 * k1);
        const double k3 = rate(z + step / 2, p + step / 2 * k2);
        const double k4 = rate(z + step, p + step * k3);
        p += step / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        z += step;
    }
    MESSAGE("off-standard day against the hydrostatic equation to 80 km: pressure within "
            << worst_p << " (relative), temperature within " << worst_t << " K");
    CHECK(worst_p < 1e-8);
    CHECK(worst_t < 1e-6);
    // At the ground: the given pressure, and ISA + 20 at that pressure.
    const AtmosphereState ground = us1976(0.0, dt, p0);
    CHECK(ground.pressure == doctest::Approx(p0).epsilon(1e-12));
    CHECK(ground.temperature == doctest::Approx(offset_temperature(p0, dt)).epsilon(1e-10));
    // ISA + 15 at standard sea-level pressure: 303.15 K and the density of the ideal gas.
    const AtmosphereState hot = us1976(0.0, 15.0, 101325.0);
    CHECK(hot.temperature == doctest::Approx(303.15).epsilon(1e-13));
    CHECK(hot.density == doctest::Approx(101325.0 / (gas_constant * 303.15)).epsilon(1e-13));
    // Without an offset and at the standard pressure: the standard, bit for bit.
    for (double h : {0.0, 5000.0, 50000.0, 90000.0, 400000.0}) {
        CHECK(us1976(h, 0.0, 101325.0).density == us1976(h).density);
    }
    // Continuous where the upper atmosphere begins, wherever the offset has moved it.
    for (const double offset : {-30.0, 25.0}) {
        double lo = 80000.0, hi = 100000.0;
        // The joint is where the temperature stops following the fading offset; find it by
        // looking for the largest jump between neighbouring points.
        double biggest = 0.0;
        for (double h = lo; h < hi; h += 0.5) {
            const AtmosphereState a = us1976(h, offset, 101325.0);
            const AtmosphereState b = us1976(h + 0.5, offset, 101325.0);
            biggest = std::max(biggest, std::abs(b.pressure / a.pressure - 1.0));
        }
        CHECK(biggest < 1e-4); // the pressure falls by about 7e-5 in 0.5 m there
    }
}

TEST_CASE("the pressure altitude inverts the standard") {
    for (double z : {-500.0, 0.0, 3000.0, 11000.0, 25000.0, 60000.0, 80000.0}) {
        CAPTURE(z);
        const double h = us1976_earth_radius * z / (us1976_earth_radius + z);
        CHECK(us1976_pressure_altitude(us1976(z).pressure) == doctest::Approx(h).epsilon(1e-10));
    }
}

TEST_CASE("terrain over a flat Earth: a table over north and east, with its slope") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth",
                 "terrain": { "table": { "axes": [[-1000, 1000], [-1000, 1000]],
                                         "values": [-50, 50, 150, 250] },
                              "inputs": ["geo.north", "geo.east"] } },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 500 } },
                               "velocity": { "ned": [0, 0, 0] } }
        }
    })json");
    // h = 100 + 0.1 north + 0.05 east.
    c["setup"]["initial_state"]["position"]["local"]["north"] = 200;
    c["setup"]["initial_state"]["position"]["local"]["east"] = -400;
    Simulation sim = Simulation::from_config(c);
    CHECK(sim.get("geo.north") == doctest::Approx(200));
    CHECK(sim.get("geo.terrain_height") == doctest::Approx(100 + 20 - 20).epsilon(1e-14));
    CHECK(sim.get("geo.height_above_terrain") == doctest::Approx(500 - 100).epsilon(1e-14));
    // The normal leans away from the slope.
    const FrameSetup& f = sim.model().frames;
    std::array<int, 2> cache{};
    const TerrainPoint t = terrain_under(f, Vec3{200, -400, -500}, cache);
    CHECK(norm(t.normal - normalized(Vec3{-0.1, -0.05, -1.0})) <= 1e-15);
    CHECK(t.height_above == doctest::Approx(400).epsilon(1e-14));
    // Inside the table's range only, by default, where the terrain is needed.
    c["setup"]["initial_state"]["position"]["local"]["north"] = 5000;
    c["setup"]["stop"] = "geo.height_above_terrain < 0";
    Simulation outside = Simulation::from_config(c);
    outside.advance_to(1.0);
    CHECK(outside.status().failed());
    CHECK(outside.status().message.find("terrain") != std::string::npos);
}

TEST_CASE("terrain over the Earth: a table of latitude and longitude in degrees") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_fixed",
                 "terrain": { "table": { "axes": [[59, 61], [0, 360]],
                                         "values": [0, 3600, 2000, 5600] },
                              "inputs": ["geo.latitude", "geo.longitude"],
                              "input_units": ["deg", "deg"] } },
        "setup": {
            "initial_state": { "position": { "geodetic": { "latitude": { "value": 60.5, "unit": "deg" },
                                                           "longitude": { "value": -10, "unit": "deg" },
                                                           "altitude": 8000 } },
                               "velocity": { "ned": [0, 0, 0] } }
        }
    })json");
    Simulation sim = Simulation::from_config(c);
    // Longitude -10 deg is 350 deg on the table: 1000 per degree of latitude above 59, and 10
    // per degree of longitude.
    const double expected = 1000 * 1.5 + 10 * 350;
    CHECK(sim.get("geo.terrain_height") == doctest::Approx(expected).epsilon(1e-12));
    CHECK(sim.get("geo.height_above_terrain") == doctest::Approx(8000 - expected).epsilon(1e-11));
    // The terrain's normal against one from three points on its surface.
    const FrameSetup& f = sim.model().frames;
    std::array<int, 2> cache{};
    const double lat = 60.5 * deg, lon = -10 * deg, d = 1e-6;
    auto surface = [&](double la, double lo) {
        const double h = 1000 * (la / deg - 59) + 10 * (lo / deg + 360);
        return geodetic_to_fixed({la, lo, h}, f.body.ellipsoid);
    };
    const Vec3 n = normalized(cross(surface(lat, lon + d) - surface(lat, lon - d),
                                    surface(lat + d, lon) - surface(lat - d, lon)));
    const TerrainPoint t = terrain_under(f, geodetic_to_fixed({lat, lon, 8000}, f.body.ellipsoid), cache);
    CHECK(norm(t.normal - n) <= 1e-8);
    CHECK(std::acos(dot(t.normal, t.up)) > 0.008); // the slope is real: about 1000 m per 111 km
    CHECK(t.terrain_height == doctest::Approx(expected).epsilon(1e-12));
}

TEST_CASE("terrain as a constant height, with a unit") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth", "terrain": { "value": 1000, "unit": "ft" } },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 500 } },
                               "velocity": { "ned": [0, 0, 0] } },
            "models": { "gravity": { "type": "constant" } },
            "stop": "geo.height_above_terrain < 0"
        }
    })json");
    Simulation sim = Simulation::from_config(c);
    CHECK(sim.get("geo.terrain_height") == doctest::Approx(304.8).epsilon(1e-15));
    sim.run();
    CHECK(sim.get("geo.altitude") == doctest::Approx(304.8).epsilon(1e-9));
    c["run"]["terrain"] = {{"table", {{"axes", {{0, 1}}}, {"values", {1, 2}}}}, {"inputs", {"geo.north"}}};
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("geo.north and geo.east"));
    c["run"]["terrain"] = "120";
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("run.terrain"));
}

TEST_CASE("buoyancy: a body as heavy as the water it displaces floats where it is") {
    Simulation sim = Simulation::from_config(floating(1000.0, 1000.0));
    CHECK(norm(vec(sim.get_values("motion.acceleration"))) <= 1e-12);
    CHECK(sim.get("buoyancy.displaced_mass") == doctest::Approx(1000.0));
    sim.advance_to(10.0);
    CHECK(sim.get("geo.altitude") == doctest::Approx(-50.0).epsilon(1e-14));
}

TEST_CASE("buoyancy: a light sphere rises with its added mass") {
    // a = g (rho V - m) / (m + rho V / 2): Archimedes, and half the displaced water carried.
    json c = floating(300.0, 1000.0);
    c["setup"]["models"]["added"] = {{"type", "added_mass"}, {"mass", {500, 500, 500}}};
    Simulation sim = Simulation::from_config(c);
    const double a = 9.81 * (1000.0 - 300.0) / (300.0 + 500.0);
    CHECK(vec(sim.get_values("motion.acceleration")).z == doctest::Approx(-a).epsilon(1e-13));
    sim.advance_to(2.0);
    CHECK(sim.get("geo.altitude") == doctest::Approx(-50.0 + 0.5 * a * 4.0).epsilon(1e-11));
}

TEST_CASE("buoyancy: a centre of buoyancy above the centre of mass rights the body") {
    json c = floating(1000.0, 1000.0);
    c["setup"]["models"]["buoyancy"]["center_of_buoyancy"] = {0, 0, -0.5};
    c["setup"]["initial_state"]["attitude"]["euler"]["roll"] = 0.3;
    Simulation sim = Simulation::from_config(c);
    // Weight 9810 N down, buoyancy up at 0.5 m above: a moment of 9810 * 0.5 * sin(0.3) back.
    const Vec3 m = vec(sim.get_values("buoyancy.moment"));
    CHECK(m.x == doctest::Approx(-9810.0 * 0.5 * std::sin(0.3)).epsilon(1e-12));
    CHECK(std::abs(m.y) + std::abs(m.z) <= 1e-9);
}

TEST_CASE("buoyancy over the rotating Earth balances gravity and the rotation in either frame") {
    // A balloon exactly as heavy as the air it displaces, at rest relative to the ground, stays
    // there: the buoyancy holds against gravity and the centrifugal effect of the rotation.
    for (const char* frame : {"earth_fixed", "earth_inertial"}) {
        CAPTURE(frame);
        json c = json::parse(R"json({
            "format_version": 1,
            "run": { "central_body": "earth" },
            "setup": {
                "motion": "6dof",
                "vehicle": { "mass": 1200, "inertia": [1000, 1000, 1000] },
                "initial_state": { "position": { "geodetic": { "latitude": 0.8, "longitude": 0.3,
                                                               "altitude": 2000 } },
                                   "velocity": { "ned": [0, 0, 0] },
                                   "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } },
                                   "angular_velocity": { "earth": [0, 0, 0] } },
                "models": {
                    "gravity": { "type": "j2" },
                    "atmosphere": { "type": "custom", "density": 1.2, "pressure": 80000,
                                    "temperature": 275 },
                    "buoyancy": { "type": "buoyancy", "volume": 1000 }
                },
                "integrator": { "rtol": 1e-12, "atol": 1e-9 }
            }
        })json");
        c["run"]["integration_frame"] = frame;
        Simulation sim = Simulation::from_config(c);
        const Vec3 start = vec(sim.get_values("geo.position_fixed"));
        sim.advance_to(100.0);
        CHECK(norm(vec(sim.get_values("geo.position_fixed")) - start) <= 1e-6);
    }
}

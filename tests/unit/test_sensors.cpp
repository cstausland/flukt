// Milestone 20, part 2: sensors. Each measures the truth without errors; its noise, biases,
// random walks and correlated errors have the statistics they are given; and a run's errors
// depend on its seed only.

#include <flukt/flukt.hpp>
#include <flukt/math/quat.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

/// Whether a is within a fraction `rel` of b (doctest's Approx adds 1 to its scale, which
/// makes it absolute for small values).
bool near(double a, double b, double rel) {
    return std::abs(a - b) <= rel * std::abs(b);
}

/// A body over a flat Earth without gravity, turning at constant rates, pushed along its x axis
/// by 10 N per kg; with one sensor.
json turning_body(const json& sensor) {
    json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 1, 1]},
                "models": {"push": {"type": "force", "frame": "body", "components": [10, 0, 0]}},
                "initial_state": {"position": {"local": {"altitude": 1000}},
                                  "angular_velocity": {"inertial": [0.1, 0.2, 0.3]}},
                "stop": "time >= 1000"}})");
    c["setup"]["controllers"]["sensor"] = sensor;
    return c;
}

std::vector<double> values(Simulation& sim, const std::string& name) {
    return sim.get_values(name);
}

double mean(const std::vector<double>& x) {
    double s = 0.0;
    for (double v : x) {
        s += v;
    }
    return s / static_cast<double>(x.size());
}

double sd(const std::vector<double>& x) {
    const double m = mean(x);
    double s = 0.0;
    for (double v : x) {
        s += (v - m) * (v - m);
    }
    return std::sqrt(s / static_cast<double>(x.size()));
}

} // namespace

TEST_CASE("an IMU without errors measures the specific force and the rotation") {
    json c = turning_body(json::parse(R"({"type": "imu", "rate": 10})"));
    Simulation sim(build_model(c));
    // A sample is taken as each tenth of a second arrives.
    sim.advance_to(1.0);
    const auto f = values(sim, "sensor.specific_force");
    const auto w = values(sim, "sensor.angular_velocity");
    const auto truth = values(sim, "state.angular_velocity");
    CHECK(f[0] == doctest::Approx(10.0));
    CHECK(std::abs(f[1]) < 1e-12);
    CHECK(std::abs(f[2]) < 1e-12);
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(w[k] == doctest::Approx(truth[k]).epsilon(1e-12));
    }
    CHECK(sim.get("sensor.samples") == 11.0);
    // Between samples the measurement holds.
    sim.advance_to(1.05);
    CHECK(values(sim, "sensor.angular_velocity") == w);

    // Away from the centre of mass: the rotation's acceleration, here only centripetal, as the
    // rotation does not change about a principal axis of a sphere.
    json arm = turning_body(json::parse(R"({"type": "imu", "rate": 10, "position": [1, 0, 0]})"));
    arm["setup"]["models"] = json::object();
    arm["setup"]["initial_state"]["angular_velocity"] = {{"inertial", {0, 0, 0.5}}};
    Simulation lever(build_model(arm));
    lever.advance_to(1.0);
    CHECK(values(lever, "sensor.specific_force")[0] == doctest::Approx(-0.25));
    CHECK(std::abs(values(lever, "sensor.specific_force")[1]) < 1e-12);

    // Over the rotating Earth the gyros measure the rotation relative to inertial space, which
    // includes the Earth's, and gravity is not a specific force.
    json round = turning_body(json::parse(R"({"type": "imu", "rate": 10})"));
    round["run"] = {{"central_body", "earth"}, {"epoch", "2026-01-01T00:00:00 UTC"}};
    round["setup"]["initial_state"]["position"] = {
        {"geodetic", {{"latitude", 60.0}, {"longitude", 10.0}, {"altitude", 400000.0}}}};
    round["setup"]["initial_state"]["velocity"] = {{"ned", {7000.0, 0.0, 0.0}}};
    Simulation earth(build_model(round));
    earth.advance_to(1.0);
    const auto we = values(earth, "sensor.angular_velocity");
    const auto te = values(earth, "state.angular_velocity");
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(we[k] == doctest::Approx(te[k]).epsilon(1e-12));
    }
    const auto fe = values(earth, "sensor.specific_force");
    CHECK(std::hypot(fe[0], fe[1], fe[2]) == doctest::Approx(10.0).epsilon(1e-12));
}

TEST_CASE("an IMU's deterministic errors: bias, scale factor, misalignment, range, resolution") {
    json c = turning_body(json::parse(R"({"type": "imu", "rate": 10,
      "accel_bias": [0.1, -0.2, 0.3], "accel_scale_factor": [0.01, 0, 0]})"));
    Simulation sim(build_model(c));
    const auto f = values(sim, "sensor.specific_force");
    CHECK(f[0] == doctest::Approx(10.0 * 1.01 + 0.1));
    CHECK(f[1] == doctest::Approx(-0.2));
    CHECK(f[2] == doctest::Approx(0.3));

    // A small rotation of the sensor axes about z moves the force into y.
    json m =
        turning_body(json::parse(R"({"type": "imu", "rate": 10, "misalignment": [0, 0, 0.01]})"));
    Simulation turned(build_model(m));
    CHECK(values(turned, "sensor.specific_force")[1] == doctest::Approx(-0.1));

    json r = turning_body(json::parse(R"({"type": "imu", "rate": 10, "accel_range": 8,
      "accel_resolution": 0.5, "gyro_resolution": 0.25})"));
    Simulation limited(build_model(r));
    CHECK(values(limited, "sensor.specific_force")[0] == 8.0);
    CHECK(values(limited, "sensor.angular_velocity")[1] == 0.25); // 0.2 to the nearest 0.25
}

TEST_CASE("an IMU's noise, turn-on bias and random walk have their statistics") {
    // White noise: a density of 0.01 m/s^2/sqrt(Hz) at 100 Hz is 0.1 m/s^2 per sample.
    json c = turning_body(json::parse(R"({"type": "imu", "rate": 100,
      "accel_noise_density": [0.01, 0.02, 0.0], "gyro_noise_density": [0.001, 0, 0]})"));
    Simulation sim(build_model(c));
    std::vector<double> x, y, g;
    for (int i = 0; i < 4000; ++i) {
        sim.advance_to(0.005 + 0.01 * i);
        const auto f = values(sim, "sensor.specific_force");
        x.push_back(f[0]);
        y.push_back(f[1]);
        g.push_back(values(sim, "sensor.angular_velocity")[0] -
                    values(sim, "state.angular_velocity")[0]);
    }
    MESSAGE("noise " << sd(x) << ", " << sd(y) << ", " << sd(g));
    CHECK(near(sd(x), 0.1, 0.05));
    CHECK(near(sd(y), 0.2, 0.05));
    CHECK(near(sd(g), 0.01, 0.05));
    CHECK(near(mean(x), 10.0, 0.001));

    // Turn-on bias and random walk, across 400 runs (seeds).
    json b = turning_body(json::parse(R"({"type": "imu", "rate": 10,
      "accel_bias_sd": [0.05, 0, 0], "accel_bias_walk": [0, 0.01, 0]})"));
    const auto model = build_model(b);
    std::vector<double> turn_on, walk;
    for (int run = 0; run < 400; ++run) {
        Simulation s(model, {{"random.seed", static_cast<double>(run)}});
        turn_on.push_back(values(s, "sensor.specific_force")[0] - 10.0);
        s.advance_to(100.0);
        walk.push_back(values(s, "sensor.accel_walk")[1]);
    }
    MESSAGE("turn-on bias " << sd(turn_on) << ", walk after 100 s " << sd(walk));
    CHECK(near(sd(turn_on), 0.05, 0.1));
    CHECK(near(sd(walk), 0.1, 0.1)); // 0.01 * sqrt(100 s)

    // The same seed, the same errors; the turn-on bias stays through the run.
    Simulation a(model, {{"random.seed", 3.0}}), a2(model, {{"random.seed", 3.0}});
    a.advance_to(50.0);
    a2.advance_to(50.0);
    CHECK(values(a, "sensor.specific_force") == values(a2, "sensor.specific_force"));
}

TEST_CASE("a GNSS receiver measures position and velocity, with a correlated error") {
    json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial"},
      "setup": {"motion": "held", "vehicle": {"mass": 1},
                "models": {"gravity": {"type": "j2"}},
                "initial_state": {"position": {"geodetic": {"latitude": 0.6, "longitude": 0.2, "altitude": 100}}},
                "controllers": {"gnss": {"type": "gnss", "rate": 1}},
                "stop": "time >= 20000"}})");
    {
        Simulation sim(build_model(c));
        sim.advance_to(10.0);
        CHECK(sim.get("gnss.latitude") == doctest::Approx(0.6).epsilon(1e-12));
        CHECK(sim.get("gnss.longitude") == doctest::Approx(0.2).epsilon(1e-12));
        CHECK(sim.get("gnss.altitude") == doctest::Approx(100.0).epsilon(1e-9));
        for (std::size_t k = 0; k < 3; ++k) {
            CHECK(values(sim, "gnss.position_fixed")[k] ==
                  doctest::Approx(values(sim, "geo.position_fixed")[k]).epsilon(1e-12));
        }
    }
    // A Gauss-Markov error of 5 m with a correlation time of 10 s, sampled once a second.
    c["setup"]["controllers"]["gnss"]["position_error_sd"] = {5, 5, 8};
    c["setup"]["controllers"]["gnss"]["correlation_time"] = 10;
    c["setup"]["controllers"]["gnss"]["velocity_noise"] = {0.1, 0.1, 0.2};
    Simulation sim(build_model(c));
    std::vector<double> north, down, vn;
    for (int i = 0; i < 20000; ++i) {
        sim.advance_to(0.5 + i);
        north.push_back(values(sim, "gnss.position_error")[0]);
        down.push_back(sim.get("gnss.altitude") - 100.0);
        vn.push_back(values(sim, "gnss.velocity_ned")[0]);
    }
    double c10 = 0.0, c0 = 0.0;
    for (std::size_t i = 0; i + 10 < north.size(); ++i) {
        c10 += north[i] * north[i + 10];
    }
    for (double v : north) {
        c0 += v * v;
    }
    MESSAGE("error sd " << sd(north) << ", " << sd(down) << ", correlation at 10 s " << c10 / c0
                        << ", velocity noise " << sd(vn));
    CHECK(near(sd(north), 5.0, 0.1));
    CHECK(near(sd(down), 8.0, 0.1));
    CHECK(near(c10 / c0, std::exp(-1.0), 0.15));
    CHECK(near(sd(vn), 0.1, 0.05));
}

TEST_CASE("a barometric altimeter gives the pressure altitude") {
    auto at = [](double altitude, const json& extra) {
        json c = json::parse(R"({"format_version": 1, "run": {"central_body": "earth"},
          "setup": {"motion": "held", "vehicle": {"mass": 1},
                    "models": {"gravity": {"type": "j2"}, "atmosphere": {"type": "us1976"}},
                    "controllers": {"baro": {"type": "barometric_altimeter", "rate": 10}},
                    "stop": "time >= 1000"}})");
        c["setup"]["initial_state"]["position"] = {
            {"geodetic", {{"latitude", 0.6}, {"longitude", 0.2}, {"altitude", altitude}}}};
        for (const auto& item : extra.items()) {
            c["setup"]["controllers"]["baro"][item.key()] = item.value();
        }
        return Simulation(build_model(c));
    };
    // In the standard atmosphere the pressure altitude is the geopotential altitude.
    const double r0 = 6356766.0;
    for (const double h : {0.0, 5000.0, 15000.0, 25000.0, 40000.0, 60000.0}) {
        CAPTURE(h);
        Simulation sim = at(h, json::object());
        CHECK(sim.get("baro.altitude") == doctest::Approx(r0 * h / (r0 + h)).epsilon(1e-6));
        CHECK(sim.get("baro.pressure") == doctest::Approx(sim.get("atmosphere.pressure")));
    }
    // With the setting at the field's pressure (QFE), the field reads zero.
    Simulation field = at(500.0, json::object());
    Simulation set = at(500.0, json{{"setting", field.get("atmosphere.pressure")}});
    CHECK(std::abs(set.get("baro.altitude")) < 1e-6);
    // Noise of 10 Pa, about 0.85 m near the ground.
    Simulation noisy = at(0.0, json{{"noise", 10.0}});
    std::vector<double> p;
    for (int i = 0; i < 2000; ++i) {
        noisy.advance_to(0.05 + 0.1 * i);
        p.push_back(noisy.get("baro.pressure"));
    }
    MESSAGE("barometric noise " << sd(p));
    CHECK(near(sd(p), 10.0, 0.07));
}

TEST_CASE("a star tracker measures the attitude relative to the inertial frame") {
    json c = turning_body(json::parse(R"({"type": "star_tracker", "rate": 4})"));
    Simulation sim(build_model(c));
    sim.advance_to(2.0);
    // Over a flat Earth the inertial frame is the integration frame. The integrated quaternion
    // strays from unit length by rounding; the attitude is its normalised form.
    auto unit = [](const std::vector<double>& v) {
        return normalized(Quat{v[0], v[1], v[2], v[3]});
    };
    const Quat q = unit(values(sim, "sensor.attitude"));
    const Quat truth = unit(values(sim, "state.attitude"));
    const double sign = q.w * truth.w >= 0.0 ? 1.0 : -1.0;
    CHECK(q.w == doctest::Approx(sign * truth.w).epsilon(1e-12));
    CHECK(q.x == doctest::Approx(sign * truth.x).epsilon(1e-12));
    CHECK(q.y == doctest::Approx(sign * truth.y).epsilon(1e-12));
    CHECK(q.z == doctest::Approx(sign * truth.z).epsilon(1e-12));
    // Noise about the body axes: 1e-4 rad across the boresight, 1e-3 about it.
    c["setup"]["controllers"]["sensor"]["noise"] = {1e-4, 1e-4, 1e-3};
    Simulation noisy(build_model(c));
    std::vector<double> ex, ez;
    // At each sample, as it is taken.
    for (int i = 1; i <= 3000; ++i) {
        noisy.advance_to(0.25 * i);
        const auto m = values(noisy, "sensor.attitude");
        const auto t = values(noisy, "state.attitude");
        // The error rotation, body axes: conj(truth) * measured.
        const Quat e = conjugate(Quat{t[0], t[1], t[2], t[3]}) * Quat{m[0], m[1], m[2], m[3]};
        const double s = e.w >= 0.0 ? 2.0 : -2.0;
        ex.push_back(s * e.x);
        ez.push_back(s * e.z);
    }
    MESSAGE("star tracker noise " << sd(ex) << ", " << sd(ez));
    CHECK(near(sd(ex), 1e-4, 0.07));
    CHECK(near(sd(ez), 1e-3, 0.07));
}

TEST_CASE("each sensor draws from its own stream") {
    json c = turning_body(
        json::parse(R"({"type": "imu", "rate": 10, "accel_noise_density": [0.1, 0.1, 0.1]})"));
    c["setup"]["controllers"]["other"] = c["setup"]["controllers"]["sensor"];
    Simulation sim(build_model(c));
    sim.advance_to(1.0);
    CHECK(values(sim, "sensor.specific_force") != values(sim, "other.specific_force"));
    // The types exist as controllers.
    const auto registry = ModelRegistry::with_builtins();
    for (const char* t : {"imu", "gnss", "barometric_altimeter", "star_tracker"}) {
        CHECK(registry->find_controller(t) != nullptr);
    }
}

// Milestone 20: turbulence and discrete gusts. The spectra and MIL-F-8785C's intensities, the
// statistics of a realisation against exact correlation functions, the rotation of the air
// against the derivative of the gust field, seeds, and the one-minus-cosine gust.

#include <flukt/flukt.hpp>
#include <flukt/math/random.hpp>
#include <flukt/models/turbulence.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;
using turbulence::Form;

namespace {

/// Whether a is within a fraction `rel` of b (doctest's Approx adds 1 to its scale, which
/// makes it absolute for small values).
bool near(double a, double b, double rel) {
    return std::abs(a - b) <= rel * std::abs(b);
}

constexpr double foot = 0.3048;
constexpr double pi = std::numbers::pi;

/// The integral of f over 0 < Omega < infinity, on a logarithmic grid wide enough for the
/// spectra here (Simpson's rule in the logarithm).
template <class F>
double integral(F f) {
    const double a = std::log(1e-9), b = std::log(1e9);
    const int n = 400000;
    const double h = (b - a) / n;
    double sum = 0.0;
    for (int i = 0; i <= n; ++i) {
        const double x = a + i * h;
        const double w = (i == 0 || i == n) ? 1.0 : (i % 2 == 1 ? 4.0 : 2.0);
        sum += w * f(std::exp(x)) * std::exp(x);
    }
    return sum * h / 3.0;
}

/// A level flight at 100 m/s due north over a flat Earth, without gravity, with turbulence.
json level_flight(const json& turbulence, double altitude = 1000.0) {
    json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"vehicle": {"mass": 1},
                "initial_state": {"velocity": {"ned": [100, 0, 0]}},
                "stop": "time >= 1"}})");
    c["setup"]["initial_state"]["position"] = {{"local", {{"altitude", altitude}}}};
    c["setup"]["models"]["turbulence"] = turbulence;
    return c;
}

std::vector<double> column(const Recording& r, const std::string& name) {
    return r.column(name);
}

double mean(const std::vector<double>& x) {
    double s = 0.0;
    for (double v : x) {
        s += v;
    }
    return s / static_cast<double>(x.size());
}

/// The sample autocorrelation of x at a lag, over the sample variance.
double correlation(const std::vector<double>& x, std::size_t lag) {
    const double m = mean(x);
    double c0 = 0.0, c = 0.0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        c0 += (x[i] - m) * (x[i] - m);
        if (i + lag < x.size()) {
            c += (x[i] - m) * (x[i + lag] - m);
        }
    }
    return c / c0 * static_cast<double>(x.size()) / static_cast<double>(x.size() - lag);
}

double variance(const std::vector<double>& x) {
    const double m = mean(x);
    double s = 0.0;
    for (double v : x) {
        s += (v - m) * (v - m);
    }
    return s / static_cast<double>(x.size());
}

} // namespace

TEST_CASE("the turbulence spectra integrate to the variance") {
    for (const Form form : {Form::dryden, Form::von_karman}) {
        for (const double length : {30.0, 533.4, 762.0}) {
            CAPTURE(length);
            CHECK(integral([&](double w) {
                      return turbulence::longitudinal_spectrum(form, 2.0, length, w);
                  }) == doctest::Approx(4.0).epsilon(1e-5));
            CHECK(integral([&](double w) {
                      return turbulence::transverse_spectrum(form, 2.0, length, w);
                  }) == doctest::Approx(4.0).epsilon(1e-5));
        }
    }
    // The rolling gust: sigma_w^2 / L_w * 0.8 (pi L_w / 4b)^(1/3) * pi^2 / (8 b).
    const double sw = 1.5, lw = 300.0, b = 10.0;
    CHECK(integral([&](double w) { return turbulence::roll_spectrum(sw, lw, b, w); }) ==
          doctest::Approx(sw * sw / lw * 0.8 * std::cbrt(pi * lw / (4 * b)) * pi * pi / (8 * b))
              .epsilon(1e-6));
    // The von Karman constant: Gamma(1/3) / (sqrt(pi) Gamma(5/6)).
    CHECK(turbulence::von_karman_a ==
          doctest::Approx(std::tgamma(1.0 / 3.0) / (std::sqrt(pi) * std::tgamma(5.0 / 6.0)))
              .epsilon(1e-7));
}

TEST_CASE("MIL-F-8785C's intensities and scale lengths") {
    // Low altitude, 500 ft, a wind of 30 knots at 20 ft.
    const double w20 = 30 * 1852.0 / 3600.0;
    const turbulence::Intensities low = turbulence::low_altitude(500 * foot, w20);
    const double d = 0.177 + 0.000823 * 500;
    CHECK(low.sigma[2] == doctest::Approx(0.1 * w20));
    CHECK(low.sigma[0] == doctest::Approx(0.1 * w20 / std::pow(d, 0.4)));
    CHECK(low.sigma[1] == low.sigma[0]);
    CHECK(low.length[2] == doctest::Approx(500 * foot));
    CHECK(low.length[0] == doctest::Approx(500 / std::pow(d, 1.2) * foot));
    // Clamped to 10 ft and 1000 ft.
    CHECK(turbulence::low_altitude(0.0, w20).length[2] == doctest::Approx(10 * foot));
    CHECK(turbulence::low_altitude(5000.0, w20).length[2] == doctest::Approx(1000 * foot));

    // High altitude, from figure 7: 9.6 ft/s at 1750 ft for 1e-3; halfway between 3750 ft
    // (7.4) and 7500 ft (6.7) for 1e-2.
    CHECK(turbulence::high_altitude(Form::dryden, 1750 * foot, 1e-3).sigma[0] ==
          doctest::Approx(9.6 * foot));
    CHECK(turbulence::high_altitude(Form::dryden, 5625 * foot, 1e-2).sigma[1] ==
          doctest::Approx(7.05 * foot));
    CHECK(turbulence::high_altitude(Form::dryden, 9000.0, 1e-2).length[0] ==
          doctest::Approx(1750 * foot));
    CHECK(turbulence::high_altitude(Form::von_karman, 9000.0, 1e-2).length[2] ==
          doctest::Approx(2500 * foot));
    // Held beyond the table.
    CHECK(turbulence::high_altitude(Form::dryden, 40000.0, 1e-6).sigma[0] ==
          doctest::Approx(7.2 * foot));
    CHECK(!turbulence::tabulated_probability(0.5));
    CHECK_THROWS_AS((void)turbulence::high_altitude(Form::dryden, 9000.0, 0.5), Error);
}

TEST_CASE("a Dryden realisation has the correlations of its spectra") {
    // Custom intensities along the flight path's axes (north, east, down here), sampled every
    // 100 m over 2000 km.
    json t = json::parse(R"({"type": "turbulence", "spectrum": "dryden", "intensity": "custom",
      "sigma": [2.0, 1.5, 1.0], "scale_length": [500, 300, 200],
      "shortest_wavelength": 1, "longest_wavelength": 1e6})");
    json c = level_flight(t);
    c["setup"]["stop"] = "time >= 20000";
    c["setup"]["record"] = {
        {"field",
         {{"variables", {"time", "turbulence.velocity_path", "turbulence.distance"}},
          {"every", 1.0}}}};
    Simulation sim(build_model(c));
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("field");
    const auto u = column(r, "turbulence.velocity_path.x");
    const auto v = column(r, "turbulence.velocity_path.y");
    const auto w = column(r, "turbulence.velocity_path.z");
    CHECK(column(r, "turbulence.distance").back() == doctest::Approx(2e6));
    MESSAGE("variances " << variance(u) << ", " << variance(v) << ", " << variance(w));
    CHECK(near(variance(u), 4.0, 0.1));
    CHECK(near(variance(v), 2.25, 0.1));
    CHECK(near(variance(w), 1.0, 0.1));
    // Along the path: exp(-x / L); across it: exp(-x / L) (1 - x / (2 L)).
    const double ru = correlation(u, 5);  // 500 m = L_u
    const double rv3 = correlation(v, 3); // 300 m = L_v
    const double rv6 = correlation(v, 6); // 600 m = 2 L_v
    const double rw2 = correlation(w, 2); // 200 m = L_w
    MESSAGE("correlations " << ru << ", " << rv3 << ", " << rv6 << ", " << rw2);
    CHECK(near(ru, std::exp(-1.0), 0.15));
    CHECK(near(rv3, 0.5 * std::exp(-1.0), 0.25));
    CHECK(std::abs(rv6) < 0.06);
    CHECK(near(rw2, 0.5 * std::exp(-1.0), 0.25));
    // Independent components.
    double uv = 0.0;
    for (std::size_t i = 0; i < u.size(); ++i) {
        uv += (u[i] - mean(u)) * (v[i] - mean(v));
    }
    CHECK(std::abs(uv / static_cast<double>(u.size()) / std::sqrt(variance(u) * variance(v))) <
          0.06);
}

TEST_CASE("the rotation of the air follows the gradients of the gust field") {
    // With a tiny span the airframe's averaging filter vanishes: q = -dw/dx and r = dv/dx along
    // the flight path. Sampled every metre over 2 km.
    json t = json::parse(R"({"type": "turbulence", "spectrum": "von_karman",
      "intensity": "custom", "sigma": [2.0, 1.5, 1.0], "scale_length": [500, 300, 200],
      "span": 0.001, "shortest_wavelength": 20})");
    json c = level_flight(t);
    c["setup"]["stop"] = "time >= 20";
    c["setup"]["record"] = {
        {"field",
         {{"variables", {"time", "turbulence.velocity_path", "turbulence.angular_velocity"}},
          {"every", 0.01}}}};
    Simulation sim(build_model(c));
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("field");
    const auto v = column(r, "turbulence.velocity_path.y");
    const auto w = column(r, "turbulence.velocity_path.z");
    const auto q = column(r, "turbulence.angular_velocity.y");
    const auto rr = column(r, "turbulence.angular_velocity.z");
    double qq = 0, dd = 0, qd = 0, rr2 = 0, ee = 0, re = 0;
    for (std::size_t i = 1; i + 1 < w.size(); ++i) {
        const double dw = (w[i + 1] - w[i - 1]) / 2.0; // per metre
        const double dv = (v[i + 1] - v[i - 1]) / 2.0;
        qq += q[i] * q[i];
        dd += dw * dw;
        qd += q[i] * -dw;
        rr2 += rr[i] * rr[i];
        ee += dv * dv;
        re += rr[i] * dv;
    }
    MESSAGE("q against -dw/dx: " << qd / std::sqrt(qq * dd)
                                 << ", r against dv/dx: " << re / std::sqrt(rr2 * ee));
    CHECK(qd / std::sqrt(qq * dd) > 0.999);
    CHECK(near(std::sqrt(qq / dd), 1.0, 0.02));
    CHECK(re / std::sqrt(rr2 * ee) > 0.999);
    CHECK(near(std::sqrt(rr2 / ee), 1.0, 0.02));
}

TEST_CASE("the rolling gust has the variance of its spectrum") {
    json t = json::parse(R"({"type": "turbulence", "spectrum": "dryden", "intensity": "custom",
      "sigma": [1.0, 1.0, 1.5], "scale_length": [300, 300, 300], "span": 10,
      "shortest_wavelength": 0.5, "longest_wavelength": 1e6})");
    json c = level_flight(t);
    c["setup"]["stop"] = "time >= 5000";
    c["setup"]["record"] = {
        {"field", {{"variables", {"time", "turbulence.angular_velocity"}}, {"every", 0.5}}}};
    Simulation sim(build_model(c));
    REQUIRE(sim.run().finished());
    const auto p = column(sim.results("field"), "turbulence.angular_velocity.x");
    const double expected = 1.5 * 1.5 / 300 * 0.8 * std::cbrt(pi * 300 / 40.0) * pi * pi / 80.0;
    MESSAGE("roll variance " << variance(p) << ", spectrum " << expected);
    CHECK(near(variance(p), expected, 0.1));
}

TEST_CASE("MIL-F-8785C's altitude bands and the low-altitude axes") {
    json t = json::parse(R"({"type": "turbulence", "severity": "moderate", "from_direction": 0})");
    // 100 m: the low-altitude model, 30 knots at 20 ft by default for moderate turbulence.
    {
        Simulation sim(build_model(level_flight(t, 100.0)));
        const auto sigma = sim.get_values("turbulence.intensity");
        const turbulence::Intensities low = turbulence::low_altitude(100.0, 30 * 1852.0 / 3600.0);
        CHECK(sigma[0] == doctest::Approx(low.sigma[0]));
        CHECK(sigma[2] == doctest::Approx(low.sigma[2]));
        CHECK(sim.get_values("turbulence.scale_lengths")[0] == doctest::Approx(low.length[0]));
    }
    // 3000 m: the high-altitude model, 1e-3 for moderate turbulence, von Karman lengths.
    {
        Simulation sim(build_model(level_flight(t, 3000.0)));
        const turbulence::Intensities high =
            turbulence::high_altitude(Form::von_karman, 3000.0, 1e-3);
        CHECK(sim.get_values("turbulence.intensity")[1] == doctest::Approx(high.sigma[1]));
        CHECK(sim.get_values("turbulence.scale_lengths")[2] == doctest::Approx(762.0));
    }
    // 1500 ft: half of each, the low model at 1000 ft and the high one at 2000 ft.
    {
        Simulation sim(build_model(level_flight(t, 1500 * foot)));
        const double w20 = 30 * 1852.0 / 3600.0;
        const double expected =
            0.5 * turbulence::low_altitude(1000 * foot, w20).sigma[2] +
            0.5 * turbulence::high_altitude(Form::von_karman, 2000 * foot, 1e-3).sigma[2];
        CHECK(sim.get_values("turbulence.intensity")[2] == doctest::Approx(expected));
    }
    // Low altitude, the wind from the east: u along west, v along north... and w down. The
    // vertical component has the variance of w.
    t["from_direction"] = pi / 2;
    t["shortest_wavelength"] = 1;
    json c = level_flight(t, 200.0);
    c["setup"]["stop"] = "time >= 5000";
    c["setup"]["record"] = {
        {"field",
         {{"variables", {"time", "turbulence.velocity", "turbulence.intensity"}}, {"every", 1.0}}}};
    Simulation sim(build_model(c));
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("field");
    const double sw = column(r, "turbulence.intensity.z").front();
    const double su = column(r, "turbulence.intensity.x").front();
    CHECK(near(variance(column(r, "turbulence.velocity.z")), sw * sw, 0.15));
    CHECK(near(variance(column(r, "turbulence.velocity.y")), su * su, 0.15));
}

TEST_CASE("a realisation depends on the seed and the model's stream only") {
    json t = json::parse(R"({"type": "turbulence", "intensity": "custom",
      "sigma": [2.0, 1.5, 1.0], "scale_length": [500, 300, 200]})");
    json c = level_flight(t);
    c["setup"]["stop"] = "time >= 30";
    const auto model = build_model(c);
    auto at = [&](const std::vector<std::pair<std::string, double>>& start, double time) {
        Simulation sim(model, start);
        sim.advance_to(time);
        return sim.get_values("turbulence.velocity");
    };
    CHECK(at({}, 10.0) == at({}, 10.0));
    CHECK(at({}, 10.0) == at({{"random.seed", 1.0}}, 10.0)); // run.seed defaults to 1
    CHECK(at({}, 10.0) != at({{"random.seed", 2.0}}, 10.0));

    // Independent of how the integrator steps: the field is a function of the distance, which
    // the two runs integrate to within rounding.
    json fine = c;
    fine["setup"]["integrator"] = {{"max_step", 0.01}};
    Simulation a(build_model(c)), b(build_model(fine));
    a.advance_to(25.0);
    b.advance_to(25.0);
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(a.get_values("turbulence.velocity")[k] ==
              doctest::Approx(b.get_values("turbulence.velocity")[k]).epsilon(1e-7));
    }

    // Another name is another stream; the same "stream" is the same realisation.
    json two = c;
    two["setup"]["models"]["other"] = t;
    Simulation both(build_model(two));
    both.advance_to(10.0);
    CHECK(both.get_values("turbulence.velocity") != both.get_values("other.velocity"));
    two["setup"]["models"]["other"]["stream"] = "turbulence";
    Simulation same(build_model(two));
    same.advance_to(10.0);
    CHECK(same.get_values("turbulence.velocity") == same.get_values("other.velocity"));

    // run.seed, and its mistakes.
    c["run"]["seed"] = 7;
    CHECK(Simulation(build_model(c)).get("random.seed") == 7.0);
    c["run"]["seed"] = 1.5;
    CHECK_THROWS_AS((void)build_model(c), ConfigError);

    // Each Monte Carlo run has a seed of its own.
    const auto first = sample_run({}, 2026, 0);
    const auto second = sample_run({}, 2026, 1);
    REQUIRE(first.size() == 1);
    CHECK(first[0].first == "random.seed");
    CHECK(first[0].second != second[0].second);
    CHECK(first[0].second == rng::run_seed(2026, 0));
    CHECK(first[0].second < rng::max_seed);
}

TEST_CASE("the air data include the turbulence") {
    json t = json::parse(R"({"type": "turbulence", "intensity": "custom", "span": 9,
      "sigma": [2.0, 1.5, 1.0], "scale_length": [500, 300, 200]})");
    json c = level_flight(t, 1000.0);
    c["setup"]["models"]["atmosphere"] = {{"type", "us1976"}};
    c["setup"]["stop"] = "time >= 20";
    Simulation sim(build_model(c));
    sim.advance_to(10.0);
    const auto air = sim.get_values("aero.velocity");
    const auto ground = sim.get_values("state.velocity");
    const auto gust = sim.get_values("turbulence.velocity");
    const auto rates = sim.get_values("aero.angular_velocity");
    const auto air_rates = sim.get_values("turbulence.angular_velocity");
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(air[k] == doctest::Approx(ground[k] - gust[k]));
    }
    // The body itself does not turn (3-DOF): its rotation relative to the air is the air's,
    // reversed, in body axes.
    auto norm3 = [](const std::vector<double>& x) {
        return std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    };
    CHECK(norm3(rates) == doctest::Approx(norm3(air_rates)));
    CHECK(std::abs(gust[2]) > 0.0);
    CHECK(std::abs(air_rates[1]) > 0.0);
    // A model of the world: not in a vehicle file.
    CHECK(std::string(to_string(ModelRegistry::with_builtins()->find("turbulence")->role())) ==
          "gust");
}

TEST_CASE("a discrete gust rises and falls as one minus a cosine") {
    json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"vehicle": {"mass": 1},
                "initial_state": {"position": {"local": {"altitude": 1000}},
                                  "velocity": {"ned": [50, 0, 0]}},
                "models": {"gust": {"type": "discrete_gust", "amplitude": [0, 0, -5],
                                    "length": 25, "start": 2}},
                "stop": "time >= 5"}})");
    auto vz = [&](const json& config, double t) {
        Simulation sim(build_model(config));
        sim.advance_to(t);
        return sim.get_values("gust.velocity")[2];
    };
    CHECK(vz(c, 1.9) == 0.0);
    CHECK(vz(c, 2.25) == doctest::Approx(-2.5)); // 12.5 m in: half
    CHECK(vz(c, 2.5) == doctest::Approx(-5.0));  // 25 m in: the peak
    CHECK(vz(c, 2.75) == doctest::Approx(-2.5));
    CHECK(vz(c, 3.5) == 0.0); // past twice the length
    json ramp = c;
    ramp["setup"]["models"]["gust"]["shape"] = "ramp";
    CHECK(vz(ramp, 3.5) == doctest::Approx(-5.0));
    // Along the flight path's axes: here x points north and z down.
    json body = c;
    body["setup"]["models"]["gust"]["frame"] = "path";
    body["setup"]["models"]["gust"]["amplitude"] = {-5, 0, 0};
    Simulation sim(build_model(body));
    sim.advance_to(2.5);
    CHECK(sim.get_values("gust.velocity")[0] == doctest::Approx(-5.0));
    // The integrator stops where the vehicle enters the gust.
    Simulation stepped(build_model(c));
    bool at_start = false;
    while (stepped.status().running() && stepped.time() < 3.0) {
        stepped.step();
        at_start = at_start || std::abs(stepped.time() - 2.0) < 1e-8;
    }
    CHECK(at_start);
}

#pragma once

// A hand-written three-degree-of-freedom rocket simulator, written directly in C++ without the
// framework. It uses the same physics functions, tables and integrator as the framework, so
// the two must agree closely. It is both a check of the framework's plumbing and the reference
// for measuring the framework's overhead.
//
// The rocket and its motor are made up.

#include <flukt/frames/earth.hpp>
#include <flukt/integrators/runge_kutta.hpp>
#include <flukt/io/json.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/roots.hpp>
#include <flukt/math/table.hpp>
#include <flukt/models/physics.hpp>

#include <cmath>
#include <numbers>
#include <span>
#include <string>
#include <vector>

namespace flukt::reference {

struct RocketData {
    std::vector<double> thrust_time{0.0, 0.1, 0.5, 3.0, 3.5, 3.6};
    std::vector<double> thrust{0.0, 2500.0, 2200.0, 2000.0, 300.0, 0.0};
    std::vector<double> cd_mach{0.0, 0.6, 0.9, 1.1, 1.5, 3.0, 6.0};
    std::vector<double> cd{0.35, 0.36, 0.45, 0.60, 0.50, 0.35, 0.30};
    double specific_impulse = 230.0;
    double exit_area = 0.002;
    double reference_pressure = 101325.0;
    double reference_area = 0.0177;
    double mass = 25.0;
    double latitude = 1.07;  // about 61.3 degrees north
    double longitude = 0.27; // about 15.5 degrees east
    double altitude = 10.0;
    double azimuth = 1.0;
    double elevation = 1.4;
    double speed = 30.0; // leaving the launch rail
    double rtol = 1e-9;
    double atol = 1e-6;
};

/// The configuration that describes the same rocket to the framework.
inline json rocket_config(const RocketData& d, bool flat) {
    json c = json::parse(R"({
        "format_version": 1,
        "setup": {
            "models": {
                "atmosphere": { "type": "us1976" },
                "thrust": { "type": "thrust" },
                "drag": { "type": "drag_only" }
            },
            "stop": "geo.altitude < 0"
        }
    })");
    json& s = c["setup"];
    if (flat) {
        c["run"] = {{"central_body", "flat_earth"}};
        s["initial_state"]["position"]["local"] = {{"altitude", d.altitude}};
        s["models"]["gravity"] = {{"type", "constant"}};
    } else {
        c["run"] = {{"central_body", "earth"}, {"integration_frame", "earth_inertial"}};
        s["initial_state"]["position"]["geodetic"] = {
            {"latitude", d.latitude}, {"longitude", d.longitude}, {"altitude", d.altitude}};
        s["models"]["gravity"] = {{"type", "j2"}};
    }
    s["initial_state"]["velocity"]["launch"] = {
        {"speed", d.speed}, {"azimuth", d.azimuth}, {"elevation", d.elevation}};
    s["vehicle"] = {{"mass", {{"initial", d.mass}, {"rate", "-thrust.mass_flow"}}},
                    {"reference_area", d.reference_area}};
    json& t = s["models"]["thrust"];
    t["reference_force"] = {{"table", {{"axes", {d.thrust_time}}, {"values", d.thrust}}},
                            {"inputs", {"phase.time"}},
                            {"out_of_range", "clamp"}};
    t["specific_impulse"] = d.specific_impulse;
    t["exit_area"] = d.exit_area;
    t["reference_pressure"] = d.reference_pressure;
    s["models"]["drag"]["cd"] = {{"table", {{"axes", {d.cd_mach}}, {"values", d.cd}}},
                                 {"inputs", {"aero.mach"}},
                                 {"out_of_range", "clamp"}};
    s["integrator"] = {{"method", "dopri5"}, {"rtol", d.rtol}, {"atol", d.atol}};
    return c;
}

struct Result {
    double time = 0.0;
    Vec3 position;
    Vec3 velocity;
    double mass = 0.0;
    long long steps = 0;
};

class Rocket final : public OdeSystem {
public:
    Rocket(const RocketData& d, bool flat)
        : d_(d), flat_(flat), thrust_({d.thrust_time}, d.thrust, {OutOfRange::clamp}),
          cd_({d.cd_mach}, d.cd, {OutOfRange::clamp}) {}

    void derivatives(double t, std::span<const double> y, std::span<double> dydt) override {
        const Vec3 r = Vec3::load(y);
        const Vec3 v = Vec3::load(y.subspan(3));
        const double m = y[6];
        double altitude;
        Vec3 v_rel = v;
        Vec3 gravity;
        if (flat_) {
            altitude = -r.z;
            gravity = {0.0, 0.0, standard_gravity};
        } else {
            const Mat3 c_fixed_int = frame_rotation_z(theta0_ + earth_rotation_rate * t);
            altitude = fixed_to_geodetic(c_fixed_int * r).altitude;
            v_rel = v - cross(Vec3{0.0, 0.0, earth_rotation_rate}, r);
            gravity = gravity_j2(r, earth_mu, earth_j2, wgs84.a);
        }
        const AtmosphereState air = us1976(altitude);
        const double speed = norm(v_rel);
        const Vec3 x = v_rel / speed;
        bool outside = false;
        const double thrust_ref = thrust_.lookup({&t, 1}, {&thrust_cache_, 1}, outside);
        const double thrust = thrust_ref + (d_.reference_pressure - air.pressure) * d_.exit_area;
        const double mach = speed / air.speed_of_sound;
        const double cd = cd_.lookup({&mach, 1}, {&cd_cache_, 1}, outside);
        const double q = 0.5 * air.density * speed * speed;
        const Vec3 force = thrust * x - (q * d_.reference_area * cd) * x;
        const Vec3 a = force / m + gravity;
        v.store(dydt);
        a.store(dydt.subspan(3));
        dydt[6] = -thrust_ref / (d_.specific_impulse * standard_gravity);
    }

    double altitude(double t, std::span<const double> y) const {
        const Vec3 r = Vec3::load(y);
        if (flat_) {
            return -r.z;
        }
        return fixed_to_geodetic(frame_rotation_z(theta0_ + earth_rotation_rate * t) * r).altitude;
    }

    Result run() {
        // Initial state, as the framework computes it.
        double y[7];
        Vec3 r_fixed;
        Mat3 c_fixed_ned_0 = Mat3::identity();
        if (flat_) {
            r_fixed = {0.0, 0.0, -d_.altitude};
        } else {
            r_fixed = geodetic_to_fixed({d_.latitude, d_.longitude, d_.altitude});
            c_fixed_ned_0 = c_fixed_ned(d_.latitude, d_.longitude);
        }
        const Vec3 dir_ned{std::cos(d_.elevation) * std::cos(d_.azimuth),
                           std::cos(d_.elevation) * std::sin(d_.azimuth), -std::sin(d_.elevation)};
        Vec3 v = c_fixed_ned_0 * dir_ned * d_.speed;
        if (!flat_) {
            v += cross(Vec3{0.0, 0.0, earth_rotation_rate}, r_fixed);
        }
        r_fixed.store(y);
        v.store(y + 3);
        y[6] = d_.mass;

        IntegratorSettings s;
        s.rtol = d_.rtol;
        s.atol = d_.atol;
        RungeKutta rk(*find_method("dopri5"), s, 7);
        rk.reset(0.0, y);
        Result out;
        double h0 = altitude(0.0, y);
        const double inf = std::numeric_limits<double>::infinity();
        // Like the framework, stop exactly at the corners of the thrust curve.
        std::size_t kink = 0;
        while (true) {
            while (kink < d_.thrust_time.size() && d_.thrust_time[kink] <= rk.t()) {
                ++kink;
            }
            const double t_stop = kink < d_.thrust_time.size() ? d_.thrust_time[kink] : inf;
            if (rk.step(*this, t_stop) != StepStatus::ok) {
                break;
            }
            ++out.steps;
            const double h1 = altitude(rk.t(), rk.y());
            if (h1 < 0.0 && h0 >= 0.0) {
                double tmp[7];
                auto g = [&](double t) {
                    rk.interpolate(t, tmp);
                    return -altitude(t, tmp);
                };
                const double t_hit = locate_crossing(g, rk.t_previous(), -h0, rk.t(), -h1, true,
                                                     1e-12 * std::max(1.0, rk.t()));
                rk.interpolate(t_hit, tmp);
                out.time = t_hit;
                out.position = Vec3::load(tmp);
                out.velocity = Vec3::load(tmp + 3);
                out.mass = tmp[6];
                return out;
            }
            h0 = h1;
        }
        return out;
    }

private:
    RocketData d_;
    bool flat_;
    double theta0_ = 0.0;
    Table thrust_;
    Table cd_;
    int thrust_cache_ = 0;
    int cd_cache_ = 0;
};

} // namespace flukt::reference

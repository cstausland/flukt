// Milestone 11 acceptance: NASA's F-16 check cases (NASA/TM-2015-218675, atmospheric cases 11
// to 16), flown with examples/f16.jsonc and examples/f16_circle.jsonc. Flukt must stay within
// the range of the participating tools' results, widened by a margin per quantity: a fixed
// minimum, or 5 % of the tools' own range if that is larger. The reference data is in
// tests/data/nesc (atmos_11.csv and following); see its README.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double ft = 0.3048;
constexpr double lbf = 4.4482216152605;
constexpr double knot = 1852.0 / 3600.0;
constexpr double deg = std::numbers::pi / 180.0;

struct Envelope {
    std::vector<std::string> names;
    std::vector<std::vector<double>> rows; // time, then (min, max) per name
    double at(std::size_t row, const std::string& name, bool max) const {
        for (std::size_t i = 0; i < names.size(); ++i) {
            if (names[i] == name) {
                return rows[row][1 + 2 * i + (max ? 1 : 0)];
            }
        }
        return std::nan("");
    }
};

Envelope read_envelope(const std::string& path) {
    std::ifstream in(path);
    REQUIRE(in);
    Envelope e;
    std::string line;
    bool header = false;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::stringstream ss(line);
        std::string cell;
        std::vector<std::string> cells;
        while (std::getline(ss, cell, ',')) {
            cells.push_back(cell);
        }
        if (!header) {
            for (std::size_t i = 1; i < cells.size(); i += 2) {
                e.names.push_back(cells[i].substr(0, cells[i].size() - 4)); // drop "_min"
            }
            header = true;
            continue;
        }
        std::vector<double> row;
        for (const std::string& c : cells) {
            row.push_back(c.empty() ? std::nan("") : std::stod(c));
        }
        e.rows.push_back(row);
    }
    return e;
}

/// Margins added to the tools' range, in the data's units. The tools trimmed the F-16 a little
/// differently (pitch 2.6387 to 2.6433 degrees at the start of case 11; Flukt's own trim, 2.6408,
/// lies between them), and the autopilots, which regulate towards fixed trim values, turn such a
/// difference into small offsets: a few tenths of a foot of altitude after a climb, a few
/// hundredths of a degree per second. The margins allow for that; they are far below the tools'
/// own disagreements during the manoeuvres (1 ft of altitude, 4 degrees of heading, 16 degrees of
/// roll in case 13).
const std::map<std::string, double> margins{
    {"altitudeMsl_ft", 0.5},
    {"latitude_deg", 2e-5}, // about 2 m: a velocity within its margin, for a few seconds
    {"longitude_deg", 2e-5},
    {"eulerAngle_deg_Yaw", 0.2},
    {"eulerAngle_deg_Pitch", 0.05},
    {"eulerAngle_deg_Roll", 0.05},
    {"bodyAngularRateWrtEi_deg_s_Roll", 0.1},
    {"bodyAngularRateWrtEi_deg_s_Pitch", 0.1},
    {"bodyAngularRateWrtEi_deg_s_Yaw", 0.1},
    {"feVelocity_ft_s_X", 1.0},
    {"feVelocity_ft_s_Y", 1.0},
    {"feVelocity_ft_s_Z", 0.1},
    {"trueAirspeed_nmi_h", 0.05},
    {"mach", 1e-4},
    {"aero_bodyForce_lbf_X", 5.0},
    {"aero_bodyForce_lbf_Y", 5.0},
    {"aero_bodyForce_lbf_Z", 25.0},
    {"aero_bodyMoment_ftlbf_L", 10.0},
};

/// Aerodynamic forces and moments follow the control surfaces, which the autopilots drive from
/// limit to limit within tenths of a second during a command step; one frame of difference in
/// timing between the tools changes them by thousands of pounds. They are compared with the
/// tools' range over the neighbouring samples (half a second before and after).
bool follows_surfaces(const std::string& name) {
    return name.starts_with("aero_body");
}

/// The configuration of a case: the aircraft of the examples, recorded every half second.
json configuration(const std::string& example) {
    json c = json::object();
    c["format_version"] = 1;
    c["include"] = {std::string(FLUKT_SOURCE_DIR) + "/examples/" + example};
    c["setup"]["record"] = json::parse(R"json({
        "flight": null,
        "nesc": { "every": 0.5, "variables": [
            "time", "geo.altitude", "geo.latitude", "geo.longitude", "body.yaw", "body.pitch",
            "body.roll", "state.angular_velocity", "geo.velocity_ned", "aero.airspeed", "aero.mach",
            "aerodynamics.force_body", "aero.dynamic_pressure", "f16_aero.cl"] }
    })json");
    return c;
}

/// Flies a case and compares it with the tools' range. Returns, per quantity, how far Flukt
/// went outside the range at most. With `engaged_at_start`, a control law engages at time zero:
/// the tools give the trimmed forces there, before it first acts, so the forces at time zero are
/// not compared.
std::map<std::string, double> check_case(const std::string& number, const json& config,
                                         bool engaged_at_start = false) {
    CAPTURE(number);
    const Envelope env =
        read_envelope(std::string(FLUKT_TEST_DATA_DIR) + "/nesc/atmos_" + number + ".csv");
    Simulation sim = Simulation::from_config(config);
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("nesc");
    REQUIRE(r.rows() >= env.rows.size());

    // The aerodynamic model's reference lengths and area, ft and ft^2.
    const double area = 300.0, span = 30.0;
    std::map<std::string, std::vector<double>> ours;
    auto take = [&](const std::string& ref, const std::string& col, double scale) {
        std::vector<double> v;
        for (double x : r.column(col)) {
            v.push_back(x * scale);
        }
        ours[ref] = v;
    };
    take("altitudeMsl_ft", "geo.altitude", 1.0 / ft);
    take("latitude_deg", "geo.latitude", 1.0 / deg);
    take("longitude_deg", "geo.longitude", 1.0 / deg);
    take("eulerAngle_deg_Yaw", "body.yaw", 1.0 / deg);
    take("eulerAngle_deg_Pitch", "body.pitch", 1.0 / deg);
    take("eulerAngle_deg_Roll", "body.roll", 1.0 / deg);
    take("bodyAngularRateWrtEi_deg_s_Roll", "state.angular_velocity.x", 1.0 / deg);
    take("bodyAngularRateWrtEi_deg_s_Pitch", "state.angular_velocity.y", 1.0 / deg);
    take("bodyAngularRateWrtEi_deg_s_Yaw", "state.angular_velocity.z", 1.0 / deg);
    take("feVelocity_ft_s_X", "geo.velocity_ned.x", 1.0 / ft);
    take("feVelocity_ft_s_Y", "geo.velocity_ned.y", 1.0 / ft);
    take("feVelocity_ft_s_Z", "geo.velocity_ned.z", 1.0 / ft);
    take("trueAirspeed_nmi_h", "aero.airspeed", 1.0 / knot);
    take("mach", "aero.mach", 1.0);
    take("aero_bodyForce_lbf_X", "aerodynamics.force_body.x", 1.0 / lbf);
    take("aero_bodyForce_lbf_Y", "aerodynamics.force_body.y", 1.0 / lbf);
    take("aero_bodyForce_lbf_Z", "aerodynamics.force_body.z", 1.0 / lbf);
    // Of the aerodynamic moments only the rolling moment is compared: the tools give the
    // pitching and yawing moments about different points (sim 02 about the model's reference
    // point, sims 04 and 05 about the centre of mass; in trimmed flight 23,000 and 0 ft lbf), so
    // their range means nothing. The rolling moment is the same about both, which lie on the
    // body x axis.
    const double psf = lbf / (ft * ft);
    const std::vector<double>& q = r.column("aero.dynamic_pressure");
    const std::vector<double>& cl = r.column("f16_aero.cl");
    std::vector<double> roll_moment;
    for (std::size_t i = 0; i < cl.size(); ++i) {
        roll_moment.push_back(cl[i] * q[i] / psf * area * span);
    }
    ours["aero_bodyMoment_ftlbf_L"] = roll_moment;

    std::map<std::string, double> worst, worst_time;
    const std::vector<double>& times = r.column("time");
    std::size_t k = 0;
    for (std::size_t row = 0; row < env.rows.size(); ++row) {
        const double t = env.rows[row][0];
        while (k < times.size() && times[k] < t - 1e-9) {
            ++k;
        }
        REQUIRE(k < times.size());
        REQUIRE(std::abs(times[k] - t) < 1e-9);
        for (const auto& entry : ours) {
            const auto& name = entry.first;
            const auto& values = entry.second;
            if (follows_surfaces(name) && engaged_at_start && row == 0) {
                continue;
            }
            double lo = env.at(row, name, false);
            double hi = env.at(row, name, true);
            if (follows_surfaces(name)) {
                for (std::size_t n :
                     {row == 0 ? row : row - 1, row + 1 < env.rows.size() ? row + 1 : row}) {
                    lo = std::min(lo, env.at(n, name, false));
                    hi = std::max(hi, env.at(n, name, true));
                }
            }
            if (std::isnan(lo)) {
                continue;
            }
            double value = values[k];
            if (name == "eulerAngle_deg_Yaw" || name == "eulerAngle_deg_Roll" ||
                name == "longitude_deg") {
                const double mid = 0.5 * (lo + hi);
                value -= 360.0 * std::round((value - mid) / 360.0);
            }
            const double margin = std::max(margins.at(name), 0.05 * (hi - lo));
            const double outside = std::max({0.0, lo - value, value - hi});
            if (outside > (worst.count(name) ? worst[name] : -1.0)) {
                worst[name] = outside;
                worst_time[name] = t;
            }
            if (outside > margin) {
                CAPTURE(name);
                CAPTURE(t);
                CAPTURE(value);
                CAPTURE(lo);
                CAPTURE(hi);
                CHECK(outside <= margin);
            }
        }
    }
    std::ostringstream summary;
    for (const auto& [name, w] : worst) {
        summary << " " << name << " " << w << " (t = " << worst_time[name] << ");";
    }
    MESSAGE("F-16 case " << number << " outside the tools' range by at most:" << summary.str());
    return worst;
}

/// The F-16 of f16.jsonc with the autopilot of f16_control engaged at the start, holding the
/// altitude and equivalent airspeed it finds there and the heading of 45 degrees, and a second
/// phase from `step_time` on with other commands.
json autopilot_case(double step_time, const json& commands) {
    json c = configuration("f16.jsonc");
    c["vehicle"]["parameters"]["f16_control.baseChiCmd"] = 45.0;
    c["phases"] =
        json::array({{{"name", "hold"},
                      {"at_start",
                       {{"f16_control.apOn", 1},
                        {"f16_control.altCmd", "geo.altitude / 0.3048"},
                        {"f16_control.keasCmd", "aero.equivalent_airspeed * 3600 / 1852"}}},
                      {"until", "time >= " + std::to_string(step_time)}},
                     {{"name", "step"}, {"at_start", commands}}});
    return c;
}

} // namespace

TEST_CASE("NASA F-16 case 11: trimmed subsonic flight") {
    json c = configuration("f16.jsonc");
    check_case("11", c);
}

TEST_CASE("NASA F-16 case 12: trimmed supersonic flight") {
    json c = configuration("f16.jsonc");
    json& s = c["setup"];
    s["initial_state"]["position"]["geodetic"]["altitude"] = "30013 * 0.3048";
    s["initial_state"]["velocity"]["ned"] = {"2000 * 0.3048 / sqrt(2)", "2000 * 0.3048 / sqrt(2)",
                                             0};
    s["variables"]["pitch0"] = {{"initial", -0.013}};
    check_case("12", c);
}

TEST_CASE("NASA F-16 case 13.1: altitude change on the autopilot") {
    check_case("13p1", autopilot_case(5.0, {{"f16_control.altCmd", "f16_control.altCmd + 100"}}),
               true);
}

TEST_CASE("NASA F-16 case 13.2: airspeed change on the autopilot") {
    check_case("13p2", autopilot_case(5.0, {{"f16_control.keasCmd", "f16_control.keasCmd - 10"}}),
               true);
}

TEST_CASE("NASA F-16 case 13.3: heading change on the autopilot") {
    check_case("13p3", autopilot_case(15.0, {{"f16_control.baseChiCmd", 60.0}}), true);
}

TEST_CASE("NASA F-16 case 13.4: lateral offset on the autopilot") {
    // The lateral deviation is zero until the step at 20 s (the tools hold the heading of 45
    // degrees, drifting a little, without correcting it). From the step on it is the distance
    // to a track 2,000 ft to the right of the position at the step, along the same course,
    // positive to the right: -2,000 ft at first. The distances are measured north and east of
    // the start, with the radii of curvature of the WGS-84 ellipsoid there.
    json c = autopilot_case(20.0, {{"tracking", 1}, {"track_at_step", "cross_track_ft"}});
    json& v = c["setup"]["variables"];
    v["tracking"] = {{"initial", 0.0}};
    v["track_at_step"] = {{"initial", 0.0}};
    v["north_ft"] = "(geo.latitude - 36.019167 * pi / 180) * 6386149.0 / 0.3048";
    v["east_ft"] =
        "(geo.longitude + 75.674444 * pi / 180) * 6385898.0 * cos(geo.latitude) / 0.3048";
    v["cross_track_ft"] = "-north_ft * sin(45 * pi / 180) + east_ft * cos(45 * pi / 180)";
    c["vehicle"]["inputs"]["f16_control.latOffset"] =
        "tracking * (cross_track_ft - track_at_step - 2000)";
    check_case("13p4", c, true);
}

TEST_CASE("NASA F-16 case 15: circling the North Pole") {
    check_case("15", configuration("f16_circle.jsonc"), true);
}

TEST_CASE("NASA F-16 case 16: circling the equator at the date line") {
    json c = configuration("f16_circle.jsonc");
    json& s = c["setup"];
    c["vehicle"]["parameters"]["f16_gnc.circlePoleSW"] = 0;
    s["initial_state"]["position"]["geodetic"] = {
        {"latitude", 0.0}, {"longitude", "-179.95 * pi / 180"}, {"altitude", "10000 * 0.3048"}};
    s["initial_state"]["velocity"]["ned"] = {"563.6364851 * 0.3048", 0, 0};
    s["initial_state"]["attitude"]["euler"]["yaw"] = 0;
    check_case("16", c, true);
}

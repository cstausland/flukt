#include "initial_state.hpp"

#include <flukt/core/units_json.hpp>
#include <flukt/core/error.hpp>
#include <flukt/frames/earth.hpp>
#include <flukt/frames/ephemeris.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/sgp4.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

namespace flukt::detail {

std::vector<std::pair<int, double>> initial_state_values(const InitialState& s,
                                                         const VariableTable& vars) {
    std::vector<std::pair<int, double>> out;
    double buffer[4];
    auto put = [&](const char* name, int n) {
        const int o = vars.resolve(name, "").offset;
        for (int i = 0; i < n; ++i) {
            out.emplace_back(o + i, buffer[i]);
        }
    };
    s.position.store(buffer);
    put("state.position", 3);
    s.velocity.store(buffer);
    put("state.velocity", 3);
    s.launch_fixed.store(buffer);
    put("launch.position_fixed", 3);
    s.direction_fixed.store(buffer);
    put("launch.direction_fixed", 3);
    buffer[0] = s.launch_azimuth;
    put("launch.azimuth", 1);
    s.attitude.store(buffer);
    put("state.attitude", 4);
    s.angular_velocity.store(buffer);
    put("state.angular_velocity", 3);
    return out;
}

namespace {

class Reader {
public:
    explicit Reader(const NumberSource& number) : number_(number) {}

    double number_in(const json& object, const char* key, const std::string& where,
                     std::string_view unit, std::optional<double> def) const {
        if (!object.contains(key)) {
            if (def) {
                return *def;
            }
            throw ConfigError(where, std::string("needs \"") + key + "\"");
        }
        return number_(object.at(key), join_path(where, key), unit);
    }

    /// The attitude quaternion [w, x, y, z] of a list, normalised.
    Quat quat_in(const json& value, const std::string& where) const {
        if (!value.is_array() || value.size() != 4) {
            throw ConfigError(where, "expected a list of four numbers [w, x, y, z]");
        }
        const Quat q{number_(value[0], index_path(where, 0), ""),
                     number_(value[1], index_path(where, 1), ""),
                     number_(value[2], index_path(where, 2), ""),
                     number_(value[3], index_path(where, 3), "")};
        if (!(norm(q) > 0.0)) {
            throw ConfigError(where, "the quaternion is zero");
        }
        return normalized(q);
    }

    /// Three numbers in `unit`: a list (of numbers, values with units or expressions), or a
    /// value with a unit whose value is a list.
    Vec3 vec3_in(const json& given, const std::string& where, std::string_view unit) const {
        const json value = without_unit(given, unit, where);
        if (!value.is_array() || value.size() != 3) {
            throw ConfigError(where, "expected a list of three numbers or expressions");
        }
        return {number_(value[0], index_path(where, 0), unit),
                number_(value[1], index_path(where, 1), unit),
                number_(value[2], index_path(where, 2), unit)};
    }

private:
    const NumberSource& number_;
};

} // namespace

namespace {

/// The frame named by "frame" next to a Cartesian position or velocity: "integration" (the
/// default), "inertial" or "j2000" (EME2000).
std::string cartesian_frame(const json& form, const std::string& where, const FrameSetup& f) {
    if (!form.contains("frame")) {
        return "integration";
    }
    const json& v = form.at("frame");
    const std::string name = v.is_string() ? v.get<std::string>() : "";
    if (name != "integration" && name != "inertial" && name != "j2000") {
        throw ConfigError(where + ".frame", "expected \"integration\", \"inertial\" or "
                                            "\"j2000\"");
    }
    if (name == "j2000" && f.flat()) {
        throw ConfigError(where + ".frame", "a flat Earth has no J2000 frame");
    }
    return name;
}

/// Checks that an object holds one of `forms`, and at most a "frame" besides.
void check_one_form(const json& v, const std::vector<std::string>& forms, const std::string& where,
                    const std::string& message) {
    if (!v.is_object()) {
        throw ConfigError(where, message);
    }
    int count = 0;
    for (const std::string& form : forms) {
        count += v.contains(form) ? 1 : 0;
    }
    const std::size_t extra = v.contains("frame") ? 1 : 0;
    if (count != 1 || v.size() != 1 + extra || (extra == 1 && !v.contains("cartesian"))) {
        throw ConfigError(where, message);
    }
}

/// Position and velocity of an orbit of semi-major axis a (negative when hyperbolic),
/// eccentricity e, inclination i, right ascension of the ascending node raan, argument of
/// periapsis w and true anomaly nu about a body of gravitational parameter mu, in the frame of
/// the elements.
void from_elements(double mu, double a, double e, double i, double raan, double w, double nu,
                   Vec3& r, Vec3& v) {
    const double p = a * (1.0 - e * e);
    const double radius = p / (1.0 + e * std::cos(nu));
    const double k = std::sqrt(mu / p);
    const Vec3 r_pf{radius * std::cos(nu), radius * std::sin(nu), 0.0};
    const Vec3 v_pf{-k * std::sin(nu), k * (e + std::cos(nu)), 0.0};
    // Perifocal to the frame of the elements: R3(-raan) R1(-i) R3(-w).
    const Mat3 c = transpose(frame_rotation_z(w) * frame_rotation_x(i) * frame_rotation_z(raan));
    r = c * r_pf;
    v = c * v_pf;
}

/// The true anomaly of a mean anomaly, by Newton's method on Kepler's equation: M = E - e sin E
/// for an ellipse, M = e sinh H - H for a hyperbola.
double true_from_mean(double m, double e) {
    if (e < 1.0) {
        m = std::remainder(m, 2.0 * std::numbers::pi);
        double big_e = e < 0.8 ? m : (m < 0.0 ? -std::numbers::pi : std::numbers::pi);
        for (int k = 0; k < 50; ++k) {
            const double step = (big_e - e * std::sin(big_e) - m) / (1.0 - e * std::cos(big_e));
            big_e -= step;
            if (std::abs(step) < 1e-15) {
                break;
            }
        }
        return 2.0 * std::atan2(std::sqrt(1.0 + e) * std::sin(big_e / 2.0),
                                std::sqrt(1.0 - e) * std::cos(big_e / 2.0));
    }
    double h = std::asinh(m / e);
    for (int k = 0; k < 100; ++k) {
        const double step = (e * std::sinh(h) - h - m) / (e * std::cosh(h) - 1.0);
        h -= step;
        if (std::abs(step) < 1e-15 * std::max(1.0, std::abs(h))) {
            break;
        }
    }
    return 2.0 * std::atan(std::sqrt((e + 1.0) / (e - 1.0)) * std::tanh(h / 2.0));
}

} // namespace

InitialState compute_initial_state(const json& s, const FrameSetup& f, const NumberSource& number) {
    const Reader in(number);
    const std::string where = "setup.initial_state";
    check_keys(s, {"position", "velocity", "orbit", "tle", "attitude", "angular_velocity", "launch"},
               where);
    const bool flat = f.flat();
    // The body-fixed frame at time zero.
    const IntegrationFrameMotion start = integration_frame_motion(f, 0.0, {});
    const Mat3 c_int_fixed = start.c_int_fixed;
    // Maps inertial components to the integration frame: the identity, except in a body-fixed
    // integration frame.
    const Mat3 c_int_inertial = (!f.flat() && f.frame == IntegrationFrame::fixed)
                                    ? transpose(start.inertial.c_inertial_fixed)
                                    : Mat3::identity();
    // Maps J2000 components to the inertial frame.
    const Mat3 c_inertial_j2000 =
        f.orientation ? transpose(f.orientation->icrf_from_inertial()) * icrf_from_j2000()
                      : Mat3::identity();
    auto to_integration = [&](const Vec3& v, const std::string& frame) {
        if (frame == "integration") {
            return v;
        }
        return c_int_inertial * (frame == "j2000" ? c_inertial_j2000 * v : v);
    };

    // An orbit, as elements or a TLE, gives the position and velocity together: in the
    // integration frame, the velocity inertial (made relative to the frame below if it turns).
    std::optional<std::pair<Vec3, Vec3>> orbit;
    if (s.contains("orbit") || s.contains("tle")) {
        const std::string form = s.contains("orbit") ? "orbit" : "tle";
        const std::string ow = where + "." + form;
        if (s.contains("position") || s.contains("velocity") ||
            (s.contains("orbit") && s.contains("tle"))) {
            throw ConfigError(ow, "an orbit gives the position and the velocity: give either "
                                  "\"orbit\", \"tle\" or \"position\" and \"velocity\"");
        }
        if (flat) {
            throw ConfigError(ow, "a flat Earth has no orbits");
        }
        if (form == "orbit") {
            const json& o = s.at("orbit");
            check_keys(o, {"semi_major_axis", "eccentricity", "inclination", "right_ascension",
                           "argument_of_periapsis", "true_anomaly", "mean_anomaly", "mu", "frame"},
                       ow);
            const double mu = in.number_in(o, "mu", ow, "m^3/s^2", f.body.mu);
            const double a = in.number_in(o, "semi_major_axis", ow, "m", std::nullopt);
            const double e = in.number_in(o, "eccentricity", ow, "", 0.0);
            if (!(e >= 0.0) || e == 1.0) {
                throw ConfigError(ow + ".eccentricity",
                                  "expected 0 or more, and not 1: a parabola has no semi-major axis");
            }
            if (e < 1.0 ? !(a > 0.0) : !(a < 0.0)) {
                throw ConfigError(ow + ".semi_major_axis",
                                  e < 1.0 ? "an ellipse has a positive semi-major axis"
                                          : "a hyperbola (eccentricity above 1) has a negative "
                                            "semi-major axis");
            }
            if (o.contains("true_anomaly") == o.contains("mean_anomaly")) {
                throw ConfigError(ow, "give one of \"true_anomaly\" and \"mean_anomaly\"");
            }
            const double nu =
                o.contains("true_anomaly")
                    ? in.number_in(o, "true_anomaly", ow, "rad", std::nullopt)
                    : true_from_mean(in.number_in(o, "mean_anomaly", ow, "rad", std::nullopt), e);
            if (!(1.0 + e * std::cos(nu) > 0.0)) {
                throw ConfigError(ow + ".true_anomaly",
                                  "a hyperbola does not reach this true anomaly");
            }
            Vec3 r, v;
            from_elements(mu, a, e, in.number_in(o, "inclination", ow, "rad", 0.0),
                          in.number_in(o, "right_ascension", ow, "rad", 0.0),
                          in.number_in(o, "argument_of_periapsis", ow, "rad", 0.0), nu, r, v);
            std::string frame = "inertial";
            if (o.contains("frame")) {
                frame = o.at("frame").is_string() ? o.at("frame").get<std::string>() : "";
                if (frame != "inertial" && frame != "j2000") {
                    throw ConfigError(ow + ".frame", "expected \"inertial\" or \"j2000\"");
                }
                if (frame == "j2000" && !f.orientation) {
                    throw ConfigError(ow + ".frame", "this central body has no J2000 frame");
                }
            }
            orbit = std::pair<Vec3, Vec3>{to_integration(r, frame), to_integration(v, frame)};
        } else {
            const json& t = s.at("tle");
            if (!t.is_array() || t.size() < 2 || t.size() > 3 || !t.back().is_string() ||
                !t[t.size() - 2].is_string()) {
                throw ConfigError(ow, "expected the two lines of a TLE as a list of strings "
                                      "(three with a name line first)");
            }
            if (!f.body.earth() || !f.epoch || !f.orientation) {
                throw ConfigError(ow, "a TLE needs the Earth as the central body and the date: "
                                      "set run.epoch");
            }
            try {
                const Sgp4 tle(t[t.size() - 2].get<std::string>(), t.back().get<std::string>());
                Sgp4::State st = tle.at(tle.seconds_until(*f.epoch) / 60.0);
                if (st.error != 0) {
                    throw ConfigError(ow, Sgp4::error_text(st.error) + " at the epoch");
                }
                teme_to_fixed(f, 0.0, st.position, st.velocity);
                // An inertial velocity in the integration frame's components.
                const Vec3 r = c_int_fixed * st.position;
                orbit = std::pair<Vec3, Vec3>{r, c_int_fixed * st.velocity + cross(start.omega, r)};
            } catch (const ConfigError&) {
                throw;
            } catch (const Error& e) {
                throw ConfigError(ow, e.what());
            }
        }
        if (f.frame == IntegrationFrame::fixed) {
            orbit->second -= cross(start.omega, orbit->first);
        }
    }

    // A position in one of its forms: its body-fixed coordinates, and its geodetic ones if
    // given so.
    auto read_position = [&](const json& p, const std::string& pw,
                             std::optional<Geodetic>& geodetic) -> Vec3 {
        check_one_form(p, {"geodetic", "local", "cartesian"}, pw,
                       "give the position in one form: \"geodetic\", \"local\" or \"cartesian\" "
                       "(with \"frame\" if not the integration frame)");
        if (p.contains("geodetic")) {
            if (flat) {
                throw ConfigError(pw, "a flat Earth has no geodetic coordinates; use \"local\"");
            }
            const json& g = p.at("geodetic");
            const std::string gw = pw + ".geodetic";
            check_keys(g, {"latitude", "longitude", "altitude"}, gw);
            geodetic = Geodetic{in.number_in(g, "latitude", gw, "rad", std::nullopt),
                                in.number_in(g, "longitude", gw, "rad", std::nullopt),
                                in.number_in(g, "altitude", gw, "m", 0.0)};
            return geodetic_to_fixed(*geodetic, f.body.ellipsoid);
        }
        if (p.contains("local")) {
            if (!flat) {
                throw ConfigError(pw, "\"local\" positions are for a flat Earth; use \"geodetic\"");
            }
            const json& l = p.at("local");
            const std::string lw = pw + ".local";
            check_keys(l, {"north", "east", "altitude"}, lw);
            return {in.number_in(l, "north", lw, "m", 0.0), in.number_in(l, "east", lw, "m", 0.0),
                    -in.number_in(l, "altitude", lw, "m", 0.0)};
        }
        const Vec3 r = to_integration(in.vec3_in(p.at("cartesian"), pw + ".cartesian", "m"),
                                      cartesian_frame(p, pw, f));
        return transpose(c_int_fixed) * r;
    };

    // Position.
    Vec3 r_fixed{};
    std::optional<Geodetic> geodetic; // as given, if given so
    if (orbit) {
        r_fixed = transpose_times(c_int_fixed, orbit->first);
    } else if (s.contains("position")) {
        r_fixed = read_position(s.at("position"), where + ".position", geodetic);
    } else if (!flat) {
        throw ConfigError(where, "needs a \"position\", for example {\"geodetic\": {\"latitude\": "
                                 "0.5, \"longitude\": 0.2, \"altitude\": 0}}");
    }
    Vec3 r_int = orbit ? orbit->first : c_int_fixed * r_fixed;
    if (geodetic) {
        // Converting to the integration frame and back, as the simulation does, can put the
        // start a nanometre or so below the given altitude through rounding. A flight that
        // starts on the ground would then already be below it, and a stop condition such as
        // geo.altitude < 0 would end it at once. Move the start up by the few nanometres needed.
        const Vec3 up =
            c_int_fixed * (c_fixed_ned(geodetic->latitude, geodetic->longitude).column(2) * -1.0);
        // The target has a margin of two units in the last place of the position (a few
        // nanometres), in case the simulation's own computation rounds once differently.
        const double ulp = std::numeric_limits<double>::epsilon() * norm(r_int);
        const double target = geodetic->altitude + 2.0 * ulp;
        for (int i = 0; i < 8; ++i) {
            const double h =
                fixed_to_geodetic(transpose_times(c_int_fixed, r_int), f.body.ellipsoid).altitude;
            if (h >= target) {
                break;
            }
            r_int += up * (target - h + ulp);
        }
    }

    // The local north-east-down frame at the start.
    Mat3 c_fixed_ned_0 = Mat3::identity();
    if (!flat) {
        const Geodetic g = fixed_to_geodetic(r_fixed, f.body.ellipsoid);
        c_fixed_ned_0 = c_fixed_ned(g.latitude, g.longitude);
    }
    auto launch_angles = [&](const json& obj, const std::string& w2) {
        return EulerAngles{in.number_in(obj, "azimuth", w2, "rad", std::nullopt),
                           in.number_in(obj, "elevation", w2, "rad", std::nullopt), 0.0};
    };
    auto direction_ned = [](const EulerAngles& e) {
        return Vec3{std::cos(e.pitch) * std::cos(e.yaw), std::cos(e.pitch) * std::sin(e.yaw),
                    -std::sin(e.pitch)};
    };

    // Velocity, relative to the surface unless given in the integration frame.
    Vec3 v_int{};
    // The attitude relative to north-east-down: straight up unless given.
    EulerAngles attitude{0.0, std::numbers::pi / 2, 0.0};
    const Vec3 omega = start.omega; // the body's rotation, integration frame
    const Vec3 transport =
        (!flat && f.frame == IntegrationFrame::inertial) ? cross(omega, r_int) : Vec3{};
    if (orbit) {
        v_int = orbit->second;
    } else if (s.contains("velocity")) {
        const json& v = s.at("velocity");
        const std::string vw = where + ".velocity";
        check_one_form(v, {"launch", "ned", "cartesian"}, vw,
                       "give the velocity in one form: \"launch\", \"ned\" or \"cartesian\" "
                       "(with \"frame\" if not the integration frame)");
        if (v.contains("launch")) {
            const json& l = v.at("launch");
            const std::string lw = vw + ".launch";
            check_keys(l, {"speed", "azimuth", "elevation"}, lw);
            attitude = launch_angles(l, lw);
            v_int = c_int_fixed * (c_fixed_ned_0 * direction_ned(attitude) *
                                   in.number_in(l, "speed", lw, "m/s", std::nullopt)) +
                    transport;
        } else if (v.contains("ned")) {
            v_int =
                c_int_fixed * (c_fixed_ned_0 * in.vec3_in(v.at("ned"), vw + ".ned", "m/s")) + transport;
        } else if (v.contains("cartesian")) {
            const std::string frame = cartesian_frame(v, vw, f);
            v_int = to_integration(in.vec3_in(v.at("cartesian"), vw + ".cartesian", "m/s"), frame);
            if (frame != "integration" && !flat && f.frame == IntegrationFrame::fixed) {
                // An inertial velocity, made relative to the rotating frame.
                v_int -= cross(omega, r_int);
            }
        } else {
            check_keys(v, {"launch", "ned", "cartesian"}, vw);
        }
    } else {
        v_int = transport;
    }
    // The local orbit frame (LVLH): z towards the centre, y against the orbit's angular
    // momentum, x along the motion; from the inertial velocity.
    const Vec3 v_inertial =
        (!flat && f.frame == IntegrationFrame::fixed) ? v_int + cross(omega, r_int) : v_int;
    auto c_int_lvlh = [&](const std::string& w) {
        if (flat) {
            throw ConfigError(w, "a flat Earth has no orbits, so no local orbit frame");
        }
        const Vec3 h = cross(r_int, v_inertial);
        if (norm(h) == 0.0) {
            throw ConfigError(w, "the local orbit frame needs a velocity that is not along the "
                                 "position");
        }
        const Vec3 z = r_int * (-1.0 / norm(r_int));
        const Vec3 y = h * (-1.0 / norm(h));
        return Mat3::from_columns(cross(y, z), y, z);
    };
    // Euler angles in a sequence, "321" (yaw, pitch, roll; the default) or "123" (roll, pitch,
    // yaw): the matrix from body components to the reference frame's.
    auto euler_matrix = [&](const json& e, const std::string& ew) {
        check_keys(e, {"yaw", "pitch", "roll", "sequence"}, ew);
        const double yaw = in.number_in(e, "yaw", ew, "rad", 0.0);
        const double pitch = in.number_in(e, "pitch", ew, "rad", 0.0);
        const double roll = in.number_in(e, "roll", ew, "rad", 0.0);
        const std::string sequence = e.value("sequence", std::string("321"));
        if (sequence == "321") {
            return to_matrix(from_euler(EulerAngles{yaw, pitch, roll}));
        }
        if (sequence == "123") {
            // Roll about x first, then pitch about the new y, then yaw about the new z.
            return transpose(frame_rotation_z(yaw) * frame_rotation_y(pitch) *
                             frame_rotation_x(roll));
        }
        throw ConfigError(ew + ".sequence", "expected \"321\" (yaw, pitch, roll) or \"123\" "
                                            "(roll, pitch, yaw)");
    };
    // An attitude relative to the local orbit frame or to the inertial frame, if given so.
    std::optional<Mat3> c_int_body_given;
    std::optional<Mat3> c_ned_body_given;
    if (s.contains("attitude")) {
        const json& a = s.at("attitude");
        const std::string aw = where + ".attitude";
        const bool quaternion_in_frame =
            a.is_object() && a.size() == 2 && a.contains("quaternion") && a.contains("frame");
        if (!a.is_object() || (a.size() != 1 && !quaternion_in_frame) ||
            !(a.contains("launch") || a.contains("euler") || a.contains("lvlh") ||
              a.contains("inertial") || a.contains("quaternion"))) {
            throw ConfigError(aw, "give the attitude as {\"launch\": {\"azimuth\": ..., "
                                  "\"elevation\": ...}}, as Euler angles {\"yaw\": ..., "
                                  "\"pitch\": ..., \"roll\": ...} relative to north-east-down "
                                  "(\"euler\"), the local orbit frame (\"lvlh\") or the inertial "
                                  "frame (\"inertial\"), or as a quaternion [w, x, y, z] relative "
                                  "to north-east-down (\"quaternion\"), or with \"frame\": "
                                  "\"inertial\" or \"lvlh\" to another frame");
        }
        if (a.contains("lvlh") || a.contains("inertial")) {
            const bool lvlh = a.contains("lvlh");
            const std::string ew = aw + (lvlh ? ".lvlh" : ".inertial");
            const Mat3 c_ref_body = euler_matrix(lvlh ? a.at("lvlh") : a.at("inertial"), ew);
            c_int_body_given = (lvlh ? c_int_lvlh(ew) : c_int_inertial) * c_ref_body;
        } else if (a.contains("quaternion")) {
            // The quaternion maps body components to the reference frame's, as the Euler
            // angles' does.
            const Mat3 c_ref_body = to_matrix(in.quat_in(a.at("quaternion"), aw + ".quaternion"));
            const std::string frame =
                a.contains("frame") ? get_string(a.at("frame"), aw + ".frame") : "ned";
            if (frame == "ned") {
                c_ned_body_given = c_ref_body;
            } else if (frame == "inertial") {
                c_int_body_given = c_int_inertial * c_ref_body;
            } else if (frame == "lvlh") {
                c_int_body_given = c_int_lvlh(aw + ".frame") * c_ref_body;
            } else {
                throw ConfigError(aw + ".frame",
                                  "expected \"ned\" (north-east-down, the default), \"inertial\" "
                                  "or \"lvlh\" (the local orbit frame)." +
                                      did_you_mean(frame, {"ned", "inertial", "lvlh"}));
            }
        } else if (a.contains("launch")) {
            check_keys(a.at("launch"), {"azimuth", "elevation"}, aw + ".launch");
            attitude = launch_angles(a.at("launch"), aw + ".launch");
        } else {
            const json& e = a.at("euler");
            const std::string ew = aw + ".euler";
            if (e.is_object() && e.value("sequence", json("321")) != json("321")) {
                c_ned_body_given = euler_matrix(e, ew);
            } else {
                check_keys(e, {"yaw", "pitch", "roll", "sequence"}, ew);
                attitude = EulerAngles{in.number_in(e, "yaw", ew, "rad", 0.0),
                                       in.number_in(e, "pitch", ew, "rad", 0.0),
                                       in.number_in(e, "roll", ew, "rad", 0.0)};
            }
        }
    }
    const Mat3 c_ned_body =
        c_ned_body_given ? *c_ned_body_given : to_matrix(from_euler(attitude));
    const Mat3 c_int_body =
        c_int_body_given ? *c_int_body_given : c_int_fixed * c_fixed_ned_0 * c_ned_body;

    // Angular velocity: relative to the central body unless given as inertial.
    const Vec3 body_rotation = transpose_times(c_int_body, omega);
    Vec3 w_body = body_rotation;
    if (s.contains("angular_velocity")) {
        const json& rates = s.at("angular_velocity");
        const std::string ww = where + ".angular_velocity";
        if (!rates.is_object() || rates.size() != 1 ||
            !(rates.contains("earth") || rates.contains("inertial") || rates.contains("ned") ||
              rates.contains("lvlh"))) {
            throw ConfigError(ww, "give body rates as {\"earth\": [p, q, r]} (relative to the "
                                  "central body), {\"ned\": [p, q, r]} (relative to the local "
                                  "north-east-down frame, which turns as the vehicle moves), "
                                  "{\"lvlh\": [p, q, r]} (relative to the local orbit frame, "
                                  "which turns with the orbit) or {\"inertial\": [p, q, r]}");
        }
        if (rates.contains("inertial")) {
            w_body = in.vec3_in(rates.at("inertial"), ww + ".inertial", "rad/s");
        } else if (rates.contains("lvlh")) {
            // The local orbit frame turns about the orbit's angular momentum at h / r^2 (its
            // turn about the radius, from accelerations across the orbit's plane, is left out).
            (void)c_int_lvlh(ww + ".lvlh");
            const Vec3 lvlh_rotation =
                cross(r_int, v_inertial) * (1.0 / (norm(r_int) * norm(r_int)));
            w_body = in.vec3_in(rates.at("lvlh"), ww + ".lvlh", "rad/s") +
                     transpose_times(c_int_body, lvlh_rotation);
        } else if (rates.contains("earth")) {
            w_body = in.vec3_in(rates.at("earth"), ww + ".earth", "rad/s") + body_rotation;
        } else {
            // The local north-east-down frame turns relative to the central body as the
            // vehicle moves over its curved surface (the transport rate), in NED components:
            // (v_east / (N + h), -v_north / (M + h), -v_east tan(lat) / (N + h)).
            Vec3 transport_rate{};
            if (!flat) {
                const Geodetic g = fixed_to_geodetic(r_fixed, f.body.ellipsoid);
                const double e2 = f.body.ellipsoid.f * (2.0 - f.body.ellipsoid.f);
                const double sin_lat = std::sin(g.latitude);
                const double w = std::sqrt(1.0 - e2 * sin_lat * sin_lat);
                const double n = f.body.ellipsoid.a / w + g.altitude;
                const double m = f.body.ellipsoid.a * (1.0 - e2) / (w * w * w) + g.altitude;
                const Vec3 v_rel =
                    f.frame == IntegrationFrame::inertial ? v_int - transport : v_int;
                const Vec3 v_ned =
                    transpose_times(c_fixed_ned_0, transpose_times(c_int_fixed, v_rel));
                transport_rate = {v_ned.y / n, -v_ned.x / m, -v_ned.y * std::tan(g.latitude) / n};
            }
            const Vec3 ned_rotation =
                transpose_times(c_int_body, c_int_fixed * (c_fixed_ned_0 * transport_rate));
            w_body = in.vec3_in(rates.at("ned"), ww + ".ned", "rad/s") + body_rotation + ned_rotation;
        }
    }

    InitialState out;
    out.position = r_int;
    out.velocity = v_int;
    out.position_fixed = r_fixed;
    out.direction_fixed = transpose_times(c_int_fixed, c_int_body.column(0));

    // The launch point, and the direction of the line that launch.downrange and
    // launch.crossrange are measured along: the starting position and the azimuth of the
    // starting attitude, unless "launch" gives others. The azimuth is the one given in the
    // "launch" and "euler" forms (north for the default attitude, straight up), so that a
    // vertical launch keeps its azimuth; for the other forms, the horizontal direction of the
    // body's x axis, or north when it points straight up or down.
    out.launch_fixed = r_fixed;
    out.launch_azimuth = attitude.yaw;
    if (c_ned_body_given || c_int_body_given) {
        const Vec3 x = transpose_times(c_fixed_ned_0, out.direction_fixed);
        out.launch_azimuth = std::hypot(x.x, x.y) > 1e-9 ? std::atan2(x.y, x.x) : 0.0;
    }
    if (s.contains("launch")) {
        const json& l = s.at("launch");
        const std::string lw = where + ".launch";
        if (!l.is_object()) {
            throw ConfigError(lw, "expected an object with \"position\" (the launch point) and "
                                  "\"azimuth\" (the direction downrange), or one of them");
        }
        check_keys(l, {"position", "azimuth"}, lw);
        if (l.contains("position")) {
            std::optional<Geodetic> unused;
            out.launch_fixed = read_position(l.at("position"), lw + ".position", unused);
        }
        out.launch_azimuth = in.number_in(l, "azimuth", lw, "rad", out.launch_azimuth);
    }
    out.attitude = from_matrix(c_int_body);
    out.angular_velocity = w_body;
    return out;
}

} // namespace flukt::detail

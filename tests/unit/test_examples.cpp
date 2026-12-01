// The example configurations must keep working.

#include <flukt/flukt.hpp>
#include <flukt/io/output.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

Simulation example(const char* name) {
    return Simulation::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/" + name);
}

} // namespace

TEST_CASE("the flat-Earth example flies to apogee and back") {
    Simulation sim = example("flat_earth_rocket.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("trajectory");
    double apogee = 0.0;
    for (double h : r.column("geo.altitude")) {
        apogee = std::max(apogee, h);
    }
    MESSAGE("apogee " << apogee << " m after a flight of " << sim.time() << " s");
    CHECK(apogee > 2000.0);
    CHECK(sim.time() > 30.0);
    CHECK(std::abs(sim.get("geo.altitude")) < 1e-6);
    CHECK(sim.get("vehicle.mass") < 25.0);
    CHECK(r.columns.size() == 12); // vectors are recorded as three columns
}

TEST_CASE("the round-Earth example lifts off and flies") {
    Simulation sim = example("round_earth_rocket.jsonc");
    REQUIRE(sim.run().finished());
    bool lifted_off = false;
    for (const LogEntry& e : sim.events()) {
        if (e.text.find("phase 'lift-off' ended") != std::string::npos) {
            lifted_off = true;
            CHECK(e.time > 0.1);
            CHECK(e.time < 1.0);
        }
    }
    CHECK(lifted_off);
    CHECK(sim.phase() == "flight");
    CHECK(sim.get("launch.slant_range") > 1000.0);
}

TEST_CASE("the 6-DOF example weathercocks into the wind and settles") {
    Simulation sim = example("six_dof_rocket.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("trajectory");
    const auto& t = r.column("time");
    const auto& alpha = r.column("aero.alpha_total");
    const auto& cg = r.column("vehicle.center_of_mass.x");
    double late_alpha = 0.0;
    for (std::size_t i = 0; i < t.size(); ++i) {
        if (t[i] > 3.0 && t[i] < 15.0) {
            late_alpha = std::max(late_alpha, alpha[i]);
        }
    }
    CHECK(late_alpha < 0.01);      // below about half a degree once settled
    CHECK(cg.back() > cg.front()); // the centre of mass moves forward as propellant burns
    CHECK(sim.phase() == "flight");
}

TEST_CASE("the sensors of the rocket measure its flight, with their errors") {
    Simulation sim = example("rocket_sensors.jsonc");
    // Near the apogee, where the altitude hardly changes between samples.
    sim.advance_to(22.6);
    const double h = sim.get("geo.altitude");
    const double baro = sim.get("baro.altitude");
    const double gnss = sim.get("gnss.altitude");
    const auto w = sim.get_values("state.angular_velocity");
    const auto gyro = sim.get_values("imu.angular_velocity");
    MESSAGE("altitude " << h << ", barometric " << baro - h << ", GNSS " << gnss - h << " m");
    CHECK(h > 2000.0);
    CHECK(baro != h);
    CHECK(std::abs(baro - h) < 5.0);  // a 10 Pa bias is about 1 m; geopotential 1 m
    CHECK(std::abs(gnss - h) < 15.0); // 3 m of correlated error
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(gyro[k] != w[k]);
        CHECK(std::abs(gyro[k] - w[k]) < 0.03); // biases of 0.0035 rad/s
    }
    REQUIRE(sim.run().finished());
}

TEST_CASE("the launch-to-orbit example reaches its orbit") {
    Simulation sim = example("launch_to_orbit.jsonc");
    REQUIRE(sim.run().finished());
    CHECK(sim.phase() == "second_stage");
    CHECK(sim.get("orbit.periapsis_altitude") == doctest::Approx(200e3).epsilon(1e-5));
    CHECK(sim.get("orbit.apoapsis_altitude") > sim.get("orbit.periapsis_altitude"));
    CHECK(sim.get("vehicle.mass") > 400.0); // propellant left
    // The first stage is released at separation, for a run of its own.
    REQUIRE(sim.releases().size() == 1);
    const json& r = sim.releases()[0];
    CHECK(r.at("name") == "first_stage");
    CHECK(r.at("vehicle") == "vehicles/example_first_stage/vehicle.jsonc");
    CHECK(r.at("profile") == "falling");
    CHECK(r.at("parameters").at("residual_propellant") == 0.0);
    CHECK(r.at("initial_state").at("position").at("geodetic").at("altitude") > 50e3);
}

TEST_CASE("the F-16 holds its altitude in moderate turbulence") {
    Simulation sim = example("f16_turbulence.jsonc");
    const double start = sim.get("geo.altitude");
    double lowest = start, highest = start;
    while (sim.time() < 30.0 && sim.status().running()) {
        sim.advance_by(0.5);
        lowest = std::min(lowest, sim.get("geo.altitude"));
        highest = std::max(highest, sim.get("geo.altitude"));
    }
    REQUIRE(sim.status().running());
    MESSAGE("altitude within " << lowest - start << " and " << highest - start << " m");
    CHECK(highest - lowest > 1.0);  // the turbulence moves it
    CHECK(highest - lowest < 60.0); // the autopilot holds it
    // Moderate turbulence at 10,000 ft: about 9.4 ft/s.
    CHECK(sim.get_values("turbulence.intensity")[0] == doctest::Approx(9.4 * 0.3048).epsilon(0.02));
}

TEST_CASE("the example vehicles pass their check cases") {
    for (const char* v : {"example_rocket", "example_launcher", "f16"}) {
        CAPTURE(v);
        const json report = check_vehicle(std::string(FLUKT_SOURCE_DIR) + "/examples/vehicles/" +
                                              v + "/vehicle.jsonc",
                                          true);
        CHECK(report.at("checks").size() == 1);
        for (const json& c : report.at("checks")) {
            CAPTURE(c.dump());
            CHECK(c.at("passed") == true);
        }
    }
}

TEST_CASE("the Monte Carlo example's study runs and is written as JSON and CSV") {
    const std::string path = std::string(FLUKT_SOURCE_DIR) + "/examples/monte_carlo_rocket.jsonc";
    const json config = parse_json(DiskFileProvider().read(path, ""), path);
    const std::string base = parent_folder(path);
    MonteCarloSpec spec = parse_monte_carlo(monte_carlo_section(config, base));
    CHECK(spec.runs == 1000);
    CHECK(spec.dispersions.size() == 5);
    spec.runs = 20;
    const Batch batch(config, base);
    const auto results = batch.run(monte_carlo_variants(spec), spec.options);
    for (const BatchResult& r : results) {
        CHECK(r.status.finished());
    }
    const ResultTable table = batch_table(results, *batch.model(), spec.options.outputs,
                                          {{"drawn", std::vector<double>(20, 0.5)}}, {"a comment"});
    CHECK(table.rows() == 20);
    CHECK(table.column("geo.speed").unit == "m/s");
    const std::string csv = encode(table, FileFormat::csv);
    CHECK(csv.starts_with("# a comment\n# software version"));
    CHECK(csv.find("\n# configuration sha256 ") != std::string::npos);
    CHECK(csv.find("\nrun,status,end_time,drawn,time,geo.latitude,geo.longitude,") !=
          std::string::npos);
    // The vehicle's uncertainties are among the dispersions.
    CHECK(std::any_of(spec.dispersions.begin(), spec.dispersions.end(),
                      [](const Dispersion& d) { return d.variable == "thrust_factor"; }));
    CHECK(csv.find("\n19,finished,") != std::string::npos);
    // The message holds quotes, so it is quoted with the quotes doubled.
    CHECK(csv.find(",\"stop condition \"\"geo.altitude < 0\"\"\"\n") != std::string::npos);
    const std::string events = encode(
        batch_events_table(results, *batch.model(), spec.options.event_outputs), FileFormat::csv);
    CHECK(events.find("\nrun,time,phase,event,geo.altitude,geo.speed,aero.mach\n") !=
          std::string::npos);
    CHECK(events.find("\n0,0,rail,start,10.0000") != std::string::npos);
    // As JSON, the same values, read back.
    const ResultTable read = decode(encode(table, FileFormat::json), FileFormat::json, "runs");
    REQUIRE(read.columns.size() == table.columns.size());
    for (std::size_t c = 0; c < table.columns.size(); ++c) {
        CHECK(read.columns[c].name == table.columns[c].name);
        CHECK(read.columns[c].unit == table.columns[c].unit);
        CHECK(read.columns[c].texts == table.columns[c].texts);
        CHECK(read.columns[c].numbers == table.columns[c].numbers);
    }
}

#ifdef FLUKT_WITH_LUA
TEST_CASE("the Lua recovery example opens both parachutes and lands gently") {
    Simulation sim = example("lua_recovery.jsonc");
    REQUIRE(sim.run().finished());
    CHECK(sim.phase() == "main");
    int opened = 0;
    for (const LogEntry& e : sim.events()) {
        if (e.text.find("drogue open at") == 0 ||
            e.text.find("main parachute open at 250 m") == 0) {
            ++opened;
        }
    }
    CHECK(opened == 2);
    CHECK(sim.get("chute_area") == 2.5);
    CHECK(sim.get("geo.speed") < 12.0);
    CHECK(sim.get("max_dynamic_pressure") > 10000.0);
}
#endif

TEST_CASE("the controlled rocket follows its pitch program while the autopilot runs") {
    Simulation sim = example("controlled_rocket.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("trajectory");
    const auto& t = r.column("time");
    const auto& pitch = r.column("body.pitch");
    const auto& program = r.column("pitch_program");
    double largest = 0.0;
    for (std::size_t i = 0; i < t.size(); ++i) {
        if (t[i] >= 1.0 && t[i] <= 12.0) {
            largest = std::max(largest, std::abs(pitch[i] - program[i]));
        }
    }
    MESSAGE("largest pitch error " << largest * 180 / 3.141592653589793 << " degrees");
    CHECK(largest < 2.0 * 3.141592653589793 / 180);
    CHECK(sim.get("fins.position") == doctest::Approx(0.0).epsilon(1e-6));
}

#if FLUKT_WITH_ERFA
TEST_CASE("the Earth orientation example orbits for three hours with consistent frames") {
    Simulation sim = example("earth_orientation.jsonc");
    REQUIRE(sim.run().finished());
    CHECK(sim.time() == doctest::Approx(10800.0));
    CHECK(sim.get("orbit.periapsis_altitude") > 400000.0);
    // The two recorded positions are one position in two frames.
    const std::vector<double> c = sim.get_values("frame.c_inertial_fixed");
    const std::vector<double> fixed = sim.get_values("geo.position_fixed");
    const std::vector<double> inertial = sim.get_values("inertial.position");
    for (int i = 0; i < 3; ++i) {
        double x = 0.0;
        for (int j = 0; j < 3; ++j) {
            x += c[static_cast<std::size_t>(3 * i + j)] * fixed[static_cast<std::size_t>(j)];
        }
        CHECK(x == doctest::Approx(inertial[static_cast<std::size_t>(i)]).epsilon(1e-12));
    }
}
#endif

#if FLUKT_WITH_ERFA
TEST_CASE("the satellite example keeps its orbit and points at the Earth for a day") {
    Simulation sim = example("satellite_orbit.jsonc");
    REQUIRE(sim.run().finished());
    CHECK(sim.time() == doctest::Approx(86400.0));
    CHECK(sim.get("geo.altitude") > 480000.0);
    CHECK(sim.get("geo.altitude") < 520000.0);
    // The gravity-gradient torque keeps it close to the local orbit frame.
    for (const char* angle : {"body.lvlh_yaw", "body.lvlh_pitch", "body.lvlh_roll"}) {
        CHECK(std::abs(sim.get(angle)) < 0.02);
    }
}

TEST_CASE("the decay example falls through NRLMSISE-00 for ten days") {
    Simulation sim = example("satellite_decay.jsonc");
    REQUIRE(sim.run().finished());
    CHECK(sim.time() == doctest::Approx(864000.0));
    // The semi-major axis, averaged over each day (J2 makes it swing by several kilometres
    // around each orbit), falls faster as the satellite sinks into denser air.
    const Recording& r = sim.results("decay");
    const auto& a = r.column("orbit.semi_major_axis");
    REQUIRE(a.size() == 2881); // every 300 s for ten days
    std::vector<double> daily;
    for (std::size_t d = 0; d < 10; ++d) {
        double sum = 0.0;
        for (std::size_t i = d * 288; i < (d + 1) * 288; ++i) {
            sum += a[i];
        }
        daily.push_back(sum / 288.0);
    }
    const double first = daily[1] - daily[0], last = daily[9] - daily[8];
    MESSAGE("mean semi-major axis " << (daily[9] - daily[0]) / 1000.0 << " km in nine days; "
            << first / 1000.0 << " km from the first day to the second, " << last / 1000.0
            << " km from the ninth to the tenth");
    CHECK(daily[9] - daily[0] < -20000.0);
    CHECK(last < 1.5 * first);
}

TEST_CASE("the lunar example orbits the Moon for two days") {
    Simulation sim = example("lunar_orbit.jsonc");
    REQUIRE(sim.run().finished());
    CHECK(sim.time() == doctest::Approx(172800.0));
    CHECK(sim.get("orbit.periapsis_altitude") == doctest::Approx(100000.0).epsilon(0.03));
    CHECK(sim.get("orbit.apoapsis_altitude") == doctest::Approx(3000000.0).epsilon(0.01));
}
#endif

TEST_CASE("the F-16 example trims and flies level for three minutes") {
    Simulation sim = example("f16.jsonc");
    bool trimmed = false;
    for (const LogEntry& e : sim.events()) {
        trimmed = trimmed || e.text.starts_with("trim: ");
    }
    CHECK(trimmed);
    // NASA's trim: stick 12.96 % aft, throttle 13.90 %, pitch 2.6538 degrees, at the slightly
    // different conditions of its own simulation.
    CHECK(sim.get("f16_control.longStkTrim") == doctest::Approx(0.1296).epsilon(0.01));
    CHECK(sim.get("f16_control.throttleTrim") == doctest::Approx(0.1390).epsilon(0.01));
    CHECK(sim.get("pitch0") * 180 / 3.141592653589793 == doctest::Approx(2.65).epsilon(0.01));
    const double h0 = sim.get("geo.altitude");
    REQUIRE(sim.run().finished());
    CHECK(std::abs(sim.get("geo.altitude") - h0) < 30.0); // the open-loop F-16 drifts slowly
}

TEST_CASE("the F-16 circles the North Pole on its autopilot") {
    Simulation sim = example("f16_circle.jsonc");
    REQUIRE(sim.run().finished());
    // On a circle about the pole, a little wider than the 3 nautical miles commanded (the
    // autopilot has no integral action), where NASA's tools are too: at 89.94881 degrees.
    CHECK(sim.get("geo.latitude") * 180 / 3.141592653589793 ==
          doctest::Approx(89.94881).epsilon(1e-6));
    CHECK(sim.get("body.roll") * 180 / 3.141592653589793 == doctest::Approx(-28.2).epsilon(0.01));
}

namespace {

/// The largest value of a recorded column.
double largest(const Recording& r, const char* column) {
    const std::vector<double>& c = r.column(column);
    return *std::max_element(c.begin(), c.end());
}

/// The time a phase began, from the event log, or -1.
double phase_start(const Simulation& sim, const std::string& phase) {
    for (const LogEntry& e : sim.events()) {
        if (e.phase == phase && e.text.find("started") != std::string::npos) {
            return e.time;
        }
    }
    return -1.0;
}

} // namespace

TEST_CASE("the weather balloon rises, bursts at some 30 km and comes down on its parachute") {
    Simulation sim = example("weather_balloon.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("flight");
    const double burst = largest(r, "geo.altitude");
    MESSAGE("weather balloon: burst at " << burst << " m after " << phase_start(sim, "descent")
                                         << " s, landed after " << sim.time() << " s");
    CHECK(burst > 28000.0);
    CHECK(burst < 36000.0);
    // It lands at the parachute's terminal speed, sqrt(2 m g / (rho CdS)).
    const double terminal = std::sqrt(2 * 1.1 * 9.81 / (sim.get("atmosphere.density") * 0.8));
    CHECK(sim.get_values("geo.velocity_ned")[2] == doctest::Approx(terminal).epsilon(2e-3));
    CHECK(sim.get("geo.height_above_terrain") == doctest::Approx(0.0).epsilon(1e-6));
}

TEST_CASE("the airship trims, cruises level and turns on its rudder") {
    Simulation sim = example("airship.jsonc");
    REQUIRE(sim.advance_to(60.0).running());
    CHECK(sim.get("geo.altitude") == doctest::Approx(500.0).epsilon(1e-6));
    CHECK(sim.get("aero.airspeed") == doctest::Approx(15.0).epsilon(1e-4));
    // Buoyancy carries almost all its weight; the hull's lift the rest.
    CHECK(sim.get("lift.displaced_mass") > 0.98 * 4845);
    REQUIRE(sim.run().finished());
    // It turns right through south (the recording is in degrees).
    const double turned = largest(sim.results("flight"), "body.yaw");
    MESSAGE("airship: turned right through " << turned << " deg");
    CHECK(turned > 150.0);
}

TEST_CASE("the light aircraft takes off, flies a circuit's legs and lands") {
    Simulation sim = example("light_aircraft.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("flight");
    for (const char* phase : {"rotate", "climb", "cruise", "approach", "flare", "rollout"}) {
        CAPTURE(phase);
        CHECK(phase_start(sim, phase) > 0.0);
    }
    CHECK(largest(r, "geo.height_above_terrain") == doctest::Approx(300.0).epsilon(0.02));
    // Stopped on its wheels, the struts carrying its weight.
    CHECK(sim.get("geo.speed") < 0.2);
    const double load = sim.get("nose_gear.normal_force") + sim.get("left_gear.normal_force") +
                        sim.get("right_gear.normal_force");
    CHECK(load == doctest::Approx(1000 * 9.81).epsilon(0.02));
    // The propeller turned near its rated speed in the climb.
    CHECK(largest(r, "vehicle.propeller.speed") > 2400);
}

TEST_CASE("the F-16 lands from its glide path and brakes to a stop") {
    Simulation sim = example("f16_landing.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("landing");
    const double touchdown = phase_start(sim, "rollout");
    MESSAGE("F-16: touchdown after " << touchdown << " s, stopped after " << sim.time() << " s");
    CHECK(touchdown > 15.0);
    CHECK(largest(r, "tail_skid.normal_force") == 0.0); // no tail strike
    CHECK(largest(r, "body.pitch") < 14.0);
    CHECK(sim.get("geo.speed") < 0.5);
}

TEST_CASE("the Mars probe heats up, slows down and opens its parachute") {
    Simulation sim = example("mars_entry.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("entry");
    const double peak = largest(r, "heating.heat_flux");
    const double chute = phase_start(sim, "parachute");
    std::size_t at_chute = 0;
    while (r.column("time")[at_chute] < chute) {
        ++at_chute;
    }
    const double chute_altitude = r.column("geo.altitude")[at_chute];
    MESSAGE("Mars entry: peak heat flux " << peak / 1e4 << " W/cm^2, heat load "
                                          << sim.get("heating.heat_load") / 1e4
                                          << " J/cm^2, parachute at " << chute_altitude << " m");
    CHECK(peak > 2e5);
    CHECK(peak < 5e5);
    CHECK(chute_altitude > 10000.0);
    CHECK(chute_altitude < 20000.0);
    // The heat load is the integral of the heat flux: against the recording's trapezoids.
    const auto& t = r.column("time");
    const auto& q = r.column("heating.heat_flux");
    double load = 0.0;
    for (std::size_t i = 1; i < t.size(); ++i) {
        load += 0.5 * (q[i] + q[i - 1]) * (t[i] - t[i - 1]);
    }
    CHECK(r.column("heating.heat_load").back() == doctest::Approx(load).epsilon(1e-3));
    CHECK(sim.get("geo.altitude") == doctest::Approx(2000.0).epsilon(1e-9));
}

TEST_CASE("the CubeSat's magnetorquers slow its tumbling with the B-dot law") {
    Simulation sim = example("cubesat_detumble.jsonc");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("detumble");
    const double start = r.column("spin_rate").front();
    const double end = r.column("spin_rate").back();
    MESSAGE("CubeSat: tumbling at " << start << " deg/s, after three hours " << end << " deg/s");
    CHECK(start > 9.0);
    CHECK(end < 0.05 * start);
    // Within the torquers' limits.
    CHECK(largest(r, "dipole_x") <= 0.2);
    CHECK(largest(r, "dipole_y") <= 0.2);
}

#ifdef FLUKT_WITH_LUA
TEST_CASE("the rendezvous group brings the supply craft to its hold point behind the station") {
    Group group =
        Group::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/rendezvous/rendezvous.jsonc");
    REQUIRE(group.run().finished());
    const Recording& r = group.results("approach");
    const double x = r.column("approach.position.x").back();
    const double z = r.column("approach.position.z").back();
    MESSAGE("rendezvous: the craft ends at (" << x << ", " << r.column("approach.position.y").back()
                                              << ", " << z << ") m from the station");
    CHECK(std::abs(x + 100.0) < 0.5);
    CHECK(std::abs(z) < 0.5);
    CHECK(std::abs(r.column("approach.range_rate").back()) < 1e-3);
    // The thrusters' force stays within 0.02 m/s^2 of the craft's 8 t.
    double most = 0.0;
    for (std::size_t i = 0; i < r.rows(); ++i) {
        most = std::max(most, std::hypot(r.column("chaser.thrust.x")[i], r.column("chaser.thrust.y")[i],
                                          r.column("chaser.thrust.z")[i]));
    }
    CHECK(most <= 160.0 * (1 + 1e-12));
}
#endif

#ifdef FLUKT_WITH_LUA
TEST_CASE("the supply craft reaches its hold point steering by the station's radar") {
    Group group = Group::from_file(std::string(FLUKT_SOURCE_DIR) +
                                   "/examples/rendezvous/radar_approach.jsonc");
    REQUIRE(group.run().finished());
    const Recording& r = group.results("approach");
    // Over the last ten minutes it holds 100 m behind the station, and its estimate is close.
    double farthest = 0.0, worst_estimate = 0.0;
    for (std::size_t i = 0; i < r.rows(); ++i) {
        if (r.column("time")[i] < 3000.0) {
            continue;
        }
        const Vec3 truth{r.column("approach.position.x")[i], r.column("approach.position.y")[i],
                         r.column("approach.position.z")[i]};
        const Vec3 estimate{r.column("chaser.estimate_position.x")[i],
                            r.column("chaser.estimate_position.y")[i],
                            r.column("chaser.estimate_position.z")[i]};
        farthest = std::max(farthest, norm(truth - Vec3{-100.0, 0.0, 0.0}));
        worst_estimate = std::max(worst_estimate, norm(truth - estimate));
    }
    MESSAGE("radar approach: within " << farthest << " m of the hold point, the estimate within "
                                      << worst_estimate << " m");
    CHECK(farthest < 1.5);
    CHECK(worst_estimate < 1.5);
}
#endif

TEST_CASE("the surveillance radar follows the light aircraft while it is above the horizon") {
    Group group = Group::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/airport_radar.jsonc");
    REQUIRE(group.run().finished());
    double above = -1.0, below = -1.0;
    for (const LogEntry& e : group.events()) {
        if (e.text.find("rises above") != std::string::npos) {
            above = e.time;
        }
        if (e.text.find("sinks below") != std::string::npos) {
            below = e.time;
        }
    }
    MESSAGE("airport radar: the aircraft rose above the horizon at " << above << " s and sank "
                                                                     << "below it at " << below << " s");
    // Seen and lost at the radar's measurements, every 4.8 s, in the climb and the approach.
    CHECK(above == doctest::Approx(9 * 4.8).epsilon(1e-12));
    CHECK(below == doctest::Approx(45 * 4.8).epsilon(1e-12));
    // Each measurement shows in the row 0.8 s after it; its range's error is as large as the
    // definition says (with the 5 m steps of its resolution).
    const Recording& r = group.results("radar");
    double sum = 0.0, sq = 0.0;
    std::size_t n = 0;
    for (std::size_t i = 0; i < r.rows(); ++i) {
        if (r.column("radar.valid")[i] != 1.0 || std::abs(r.column("radar.age")[i] - 0.8) > 1e-9) {
            continue;
        }
        const double truth = r.column("radar.true_range")[i];
        const double sd = std::hypot(15.0 + 2e-4 * truth, 5.0 / std::sqrt(12.0));
        const double e = (r.column("radar.range")[i] - truth) / sd;
        sum += e;
        sq += e * e;
        ++n;
    }
    const double mean = sum / static_cast<double>(n);
    const double spread = std::sqrt(sq / static_cast<double>(n) - mean * mean);
    MESSAGE("airport radar: " << n << " echoes, normalised range error " << mean << " +- " << spread);
    CHECK(n >= 25);
    CHECK(std::abs(mean) < 0.6);
    CHECK(spread > 0.7);
    CHECK(spread < 1.4);
}

#ifdef FLUKT_WITH_LUA
TEST_CASE("the camera drone keeps station beside the light aircraft through its flight") {
    Group group = Group::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/chase/chase.jsonc");
    REQUIRE(group.run().finished());
    const Recording& r = group.results("chase");
    // Its station is 40 m west and 15 m above: 42.7 m away.
    double nearest = 1e9, farthest = 0.0;
    for (double range : r.column("camera.range")) {
        nearest = std::min(nearest, range);
        farthest = std::max(farthest, range);
    }
    MESSAGE("chase: the drone stayed " << nearest << " to " << farthest
                                       << " m from the aircraft for " << group.time() << " s");
    CHECK(group.member("plane").status().finished());
    CHECK(group.time() > 200.0);
    CHECK(nearest > 41.7);
    CHECK(farthest < 43.7);
}
#endif

#ifdef FLUKT_WITH_LUA
TEST_CASE("the camera drone joins when the main parachute opens and films the descent") {
    Group group =
        Group::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/camera_drone_group.jsonc");
    REQUIRE(group.run().finished());
    double joined = -1.0;
    for (const LogEntry& e : group.events()) {
        if (e.text == "member 'drone' joined") {
            joined = e.time;
        }
    }
    // The rocket opened its main parachute then: its chute area changed.
    CHECK(joined > 50.0);
    CHECK(group.member("drone").time() == doctest::Approx(group.time() - joined).epsilon(1e-12));
    // At the landing, 20 m east of the rocket, within a few metres.
    const Vec3 r{group.get("filming.position.x"), group.get("filming.position.y"),
                 group.get("filming.position.z")};
    const double off = norm(r - Vec3{0, -20, 0});
    MESSAGE("camera drone: joined at " << joined << " s, " << off
                                       << " m from its station at the landing");
    CHECK(off < 3.0);
}
#endif

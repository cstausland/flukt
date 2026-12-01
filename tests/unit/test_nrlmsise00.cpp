// Milestone 16: NRLMSISE-00 against NRL's own test cases and NRL's code, the space weather it
// reads, and the nrlmsise00 atmosphere in a flight.

#include <flukt/flukt.hpp>
#include <flukt/models/nrlmsise00.hpp>
#include <flukt/models/space_weather.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>

using namespace flukt;

namespace {

struct NrlCase {
    int day;
    double sec, alt, lat, lon, lst, f107a, f107, ap;
    bool history;
    // Expected: exospheric temperature, temperature (K); He, O, N2, O2, Ar, H, N, anomalous O
    // (1/cm^3); mass density (g/cm^3).
    double tinf, tg, he, o, n2, o2, ar, h, n, anm, rho;
};

// The output of NRL's driver (third_party/nrlmsise00/nrlmsise00_output.txt): cases 1 to 15 from
// its tables, to four digits; cases 16 and 17 (the 3-hour history of Ap, all 100) from its
// listing, to three digits for densities.
const NrlCase nrl_cases[] = {
    {172,     29000,   400,     60,      -70,     16,      150,
     150,     4,       false,   1250.54, 1241.42, 6.665e5, 1.139e8,
     1.998e7, 4.023e5, 3.557e3, 3.475e4, 4.096e6, 2.667e4, 4.075e-15},
    {81,      29000,   400,     60,      -70,     16,      150,
     150,     4,       false,   1166.75, 1161.71, 3.407e6, 1.586e8,
     1.391e7, 3.263e5, 1.560e3, 4.854e4, 4.381e6, 6.957e3, 5.002e-15},
    {172,     75000,    1000,     60,      -70,     16,      150,
     150,     4,        false,    1239.89, 1239.89, 1.124e5, 6.934e4,
     4.247e1, 1.323e-1, 2.619e-5, 2.017e4, 5.741e3, 2.374e4, 2.757e-18},
    {172,      29000,    100,      60,      -70,     16,      150,
     150,      4,        false,    1027.32, 206.89,  5.412e7, 1.919e11,
     6.116e12, 1.225e12, 6.023e10, 1.060e7, 2.616e5, 0.0,     3.584e-10},
    {172,     29000,   400,     0,       -70,     16,      150,
     150,     4,       false,   1212.40, 1208.14, 1.851e6, 1.477e8,
     1.579e7, 2.634e5, 1.589e3, 5.816e4, 5.479e6, 1.264e3, 4.810e-15},
    {172,     29000,   400,     60,      0,       16,      150,
     150,     4,       false,   1220.15, 1212.71, 8.673e5, 1.279e8,
     1.823e7, 2.922e5, 2.403e3, 3.686e4, 3.897e6, 2.667e4, 4.356e-15},
    {172,     29000,   400,     60,      -70,     4,       150,
     150,     4,       false,   1116.39, 1113.00, 5.776e5, 6.979e7,
     1.237e7, 2.493e5, 1.406e3, 5.292e4, 1.070e6, 2.667e4, 2.471e-15},
    {172,     29000,   400,     60,      -70,     16,      70,
     150,     4,       false,   1031.25, 1024.85, 3.740e5, 4.783e7,
     5.240e6, 1.760e5, 5.502e2, 8.897e4, 1.980e6, 9.122e3, 1.572e-15},
    {172,     29000,   400,     60,      -70,     16,      150,
     180,     4,       false,   1306.05, 1293.37, 6.748e5, 1.245e8,
     2.369e7, 4.912e5, 4.579e3, 3.245e4, 5.371e6, 2.667e4, 4.564e-15},
    {172,     29000,   400,     60,      -70,     16,      150,
     150,     40,      false,   1361.87, 1347.39, 5.529e5, 1.198e8,
     3.496e7, 9.340e5, 1.096e4, 2.686e4, 4.890e6, 2.805e4, 4.975e-15},
    {172,    29000,    0,   60,       -70,      16,       150, 150, 4,   false,   1027.32,
     281.46, 1.375e14, 0.0, 2.050e19, 5.499e18, 2.452e17, 0.0, 0.0, 0.0, 1.261e-3},
    {172,    29000,    10,  60,       -70,      16,       150, 150, 4,   false,   1027.32,
     227.42, 4.427e13, 0.0, 6.598e18, 1.770e18, 7.892e16, 0.0, 0.0, 0.0, 4.059e-4},
    {172,    29000,    30,  60,       -70,      16,       150, 150, 4,   false,   1027.32,
     237.44, 2.128e12, 0.0, 3.171e17, 8.506e16, 3.793e15, 0.0, 0.0, 0.0, 1.951e-5},
    {172,    29000,    50,  60,       -70,      16,       150, 150, 4,   false,   1027.32,
     279.56, 1.412e11, 0.0, 2.104e16, 5.645e15, 2.517e14, 0.0, 0.0, 0.0, 1.295e-6},
    {172,    29000,    70,  60,       -70,      16,       150, 150, 4,   false,   1027.32,
     219.07, 1.255e10, 0.0, 1.875e15, 4.923e14, 2.240e13, 0.0, 0.0, 0.0, 1.148e-7},
    {172,  29000,  400,    60,     -70,    16,     150,    150,    100,    true,    1426,
     1409, 5.20e5, 1.27e8, 4.85e7, 1.72e6, 2.35e4, 2.50e4, 6.28e6, 2.67e4, 5.88e-15},
    {172,   29000,  100,     60,      -70,     16,      150,    150,    100, true,    1027,
     193.4, 4.26e7, 1.24e11, 4.93e12, 1.05e12, 4.99e10, 8.83e6, 2.25e5, 0.0, 2.91e-10},
};

} // namespace

TEST_CASE("NRLMSISE-00 reproduces NRL's test cases") {
    int index = 0;
    for (const NrlCase& k : nrl_cases) {
        ++index;
        CAPTURE(index);
        Nrlmsise00Input in;
        in.day_of_year = k.day;
        in.seconds = k.sec;
        in.altitude = k.alt;
        in.latitude = k.lat;
        in.longitude = k.lon;
        in.local_solar_time = k.lst;
        in.f107a = k.f107a;
        in.f107 = k.f107;
        in.ap.fill(k.ap);
        in.ap_history = k.history;
        const Nrlmsise00Output out = nrlmsise00(in);
        // Four digits are rounded by up to 5e-4 of the value; three by 5e-3.
        const double digits = k.history ? 5e-3 : 5e-4;
        // Temperatures to 0.01 K (cases 16 and 17: four digits); NRL computed in single
        // precision, which adds up to a few thousandths of a kelvin.
        const double kelvin = k.history ? 0.5 * (k.tg < 1000 ? 0.1 : 1.0) : 0.006;
        CHECK(std::abs(out.exospheric_temperature - k.tinf) <= (k.history ? 0.5 : kelvin));
        CHECK(std::abs(out.temperature - k.tg) <= kelvin);
        CHECK(out.he == doctest::Approx(k.he * 1e6).epsilon(digits));
        CHECK(out.o == doctest::Approx(k.o * 1e6).epsilon(digits));
        CHECK(out.n2 == doctest::Approx(k.n2 * 1e6).epsilon(digits));
        CHECK(out.o2 == doctest::Approx(k.o2 * 1e6).epsilon(digits));
        CHECK(out.ar == doctest::Approx(k.ar * 1e6).epsilon(digits));
        CHECK(out.h == doctest::Approx(k.h * 1e6).epsilon(digits));
        CHECK(out.n == doctest::Approx(k.n * 1e6).epsilon(digits));
        CHECK(out.anomalous_o == doctest::Approx(k.anm * 1e6).epsilon(digits));
        CHECK(out.density == doctest::Approx(k.rho * 1e3).epsilon(digits));
    }
}

TEST_CASE("NRLMSISE-00 agrees with NRL's Fortran (through pymsis) at random inputs") {
    // 300 cases from the ground to 1000 km, a third with the 3-hour history of Ap
    // (tests/data/nrlmsise00/make_reference.py). pymsis computes in single precision: the
    // largest differences, up to 1e-4, are in densities of a gas that has almost vanished (Ar at
    // 940 km: 0.002 per cubic metre), where a small error in the exponent shows.
    std::ifstream file(std::string(FLUKT_TEST_DATA_DIR) + "/nrlmsise00/reference.json",
                       std::ios::binary);
    REQUIRE(file.good());
    const json ref = json::parse(file);
    REQUIRE(ref.at("cases").size() == 300);
    double worst_species = 0.0, worst_density = 0.0, worst_temperature = 0.0;
    int index = 0;
    for (const json& c : ref.at("cases")) {
        CAPTURE(index);
        Nrlmsise00Input in;
        in.day_of_year = c.at("day").get<int>();
        in.seconds = c.at("seconds").get<double>();
        in.altitude = c.at("altitude").get<double>();
        in.latitude = c.at("latitude").get<double>();
        in.longitude = c.at("longitude").get<double>();
        // As pymsis computes it, not wrapped into 0 to 24 hours.
        in.local_solar_time = in.seconds / 3600.0 + in.longitude / 15.0;
        in.f107a = c.at("f107a").get<double>();
        in.f107 = c.at("f107").get<double>();
        for (std::size_t i = 0; i < 7; ++i) {
            in.ap[i] = c.at("ap")[i].get<double>();
        }
        in.ap_history = c.at("ap_history").get<bool>();
        const Nrlmsise00Output out = nrlmsise00(in);
        const json& e = c.at("expected");
        auto relative = [&](double value, const char* name) {
            const double expected = e.at(name).get<double>();
            return expected == 0.0 ? std::abs(value) : std::abs(value / expected - 1.0);
        };
        // Anomalous oxygen is compared relative to a millionth of all gases at least: low down
        // it is many orders of magnitude below the rest (1e-32 per cubic metre at 110 km), and
        // the single precision of pymsis decides its digits.
        const double all = out.he + out.o + out.n2 + out.o2 + out.ar + out.h + out.n;
        const double anomalous_o = e.at("anomalous_o").get<double>();
        const double species =
            std::max({relative(out.he, "he"), relative(out.o, "o"), relative(out.n2, "n2"),
                      relative(out.o2, "o2"), relative(out.ar, "ar"), relative(out.h, "h"),
                      relative(out.n, "n"),
                      std::abs(out.anomalous_o - anomalous_o) / std::max(anomalous_o, 1e-6 * all)});
        // pymsis's mass density is the one for drag, with anomalous oxygen.
        const double density = relative(out.effective_density, "density");
        const double temperature = relative(out.temperature, "temperature");
        CHECK(species < 2e-4);
        CHECK(density < 5e-5);
        CHECK(temperature < 2e-5);
        worst_species = std::max(worst_species, species);
        worst_density = std::max(worst_density, density);
        worst_temperature = std::max(worst_temperature, temperature);
        ++index;
    }
    MESSAGE("largest relative differences from pymsis: number densities "
            << worst_species << ", mass density " << worst_density << ", temperature "
            << worst_temperature);
}

TEST_CASE("calendar dates and modified Julian days") {
    CHECK(mjd_from_civil({2000, 1, 1}) == 51544);
    CHECK(mjd_from_civil({1858, 11, 17}) == 0);
    CHECK(mjd_from_civil({2024, 5, 11}) == 60441);
    for (const long mjd : {0L, 51544L, 60441L, 60675L, 88069L}) {
        const CivilDate d = civil_from_mjd(mjd);
        CHECK(mjd_from_civil(d) == mjd);
    }
    CHECK(day_of_year({2024, 12, 31}) == 366);
    CHECK(day_of_year({2023, 12, 31}) == 365);
    CHECK(day_of_year({2024, 3, 1}) == 61);
}

namespace {

std::string read_text(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

const std::string storm_file = std::string(FLUKT_TEST_DATA_DIR) + "/space_weather/sw_2024_may.csv";

} // namespace

TEST_CASE("CelesTrak's space weather gives NRLMSISE-00 its indices") {
    const SpaceWeather sw = SpaceWeather::parse_celestrak(read_text(storm_file));
    CHECK(sw.first_day() == mjd_from_civil({2024, 4, 28}));
    CHECK(sw.last_day() == mjd_from_civil({2024, 5, 31}));
    // 2024-05-11, 13:30 UTC, in the great storm: F10.7 of the day before, the 81-day mean of the
    // day, its daily Ap, then the 3-hour values from 12:00, 09:00, 06:00 and 03:00, and the means
    // of the eight before those and the eight before them.
    const SolarActivity a = sw.at(60441.0 + 13.5 / 24.0);
    CHECK(a.f107 == 223.4);
    CHECK(a.f107a == 177.1);
    const std::array<double, 7> ap{271.0, 300.0, 400.0, 236.0, 236.0, 153.625, 6.125};
    for (std::size_t i = 0; i < 7; ++i) {
        CAPTURE(i);
        CHECK(a.ap[i] == doctest::Approx(ap[i]).epsilon(1e-15));
    }
    // At midnight the new day's first interval begins.
    const SolarActivity m = sw.at(60441.0);
    CHECK(m.ap[1] == 400.0);
    CHECK(m.ap[4] == 179.0);
    CHECK(m.ap[5] == doctest::Approx(10.25));
    CHECK(m.ap[6] == doctest::Approx(4.25));
    // Outside the file: nothing.
    CHECK(std::isnan(sw.at(60000.0).f107));
    CHECK(std::isnan(sw.at(60500.0).ap[0]));
}

TEST_CASE("monthly predictions of space weather stand for their month") {
    const std::string text =
        "DATE,BSRN,ND,KP1,KP2,KP3,KP4,KP5,KP6,KP7,KP8,KP_SUM,AP1,AP2,AP3,AP4,AP5,AP6,AP7,AP8,"
        "AP_AVG,CP,C9,ISN,F10.7_OBS,F10.7_ADJ,F10.7_DATA_TYPE,F10.7_OBS_CENTER81,F10.7_OBS_LAST81,"
        "F10.7_ADJ_CENTER81,F10.7_ADJ_LAST81\n"
        "2026-12-29,2637,11,13,13,13,13,13,13,13,13,104,5,5,5,5,5,5,5,5,5,0.2,1,72,124.1,120.0,PRD,"
        "116.4,114.9,112.9,112.4\n"
        "2026-12-30,2637,12,22,22,22,22,22,22,22,22,176,8,8,8,8,8,8,8,8,8,0.4,2,72,129.3,125.0,PRD,"
        "116.5,114.9,112.9,112.4\n"
        "2027-01-01,2637,14,,,,,,,,,,,,,,,,,,,,,70,117.5,113.6,PRM,116.7,114.9,113.1,112.3\n"
        "2027-02-01,2638,18,,,,,,,,,,,,,,,,,,,,,68,115.1,111.7,PRM,115.6,116.7,112.5,113.2\n";
    const SpaceWeather sw = SpaceWeather::parse_celestrak(text);
    const long dec31 = mjd_from_civil({2026, 12, 31});
    CHECK(sw.last_day() == mjd_from_civil({2027, 2, 28}));
    CHECK(sw.last_day_with_ap() == mjd_from_civil({2026, 12, 30}));
    // The day between the daily and the monthly predictions takes January's.
    CHECK(sw.at(dec31 + 0.5).f107 == 129.3);
    CHECK(sw.at(dec31 + 0.5).f107a == 116.7);
    CHECK(sw.at(dec31 + 1.5).f107 == 117.5);
    CHECK(sw.at(dec31 + 40.5).f107 == 115.1);
    CHECK(std::isnan(sw.at(dec31 + 0.5).ap[0]));
    CHECK(sw.at(dec31 - 0.5).ap[0] == 8.0);
    CHECK_THROWS_WITH_AS((void)SpaceWeather::parse_celestrak("a,b\n1,2\n"),
                         doctest::Contains("not CelesTrak's space weather file"), Error);
}

namespace {

/// A satellite at 400 km in the storm of May 2024, with NRLMSISE-00 for the air.
json storm_flight(const json& atmosphere) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "epoch": "2024-05-11T13:00:00Z", "orientation": "simple" },
        "setup": {
            "models": {
                "gravity": { "type": "point_mass" },
                "drag": { "type": "drag_only", "cd": 2.2 }
            },
            "vehicle": { "mass": 100, "reference_area": 1 },
            "integrator": { "method": "dop853", "rtol": 1e-10, "atol": 1e-6 },
            "initial_state": {
                "position": { "geodetic": { "latitude": 0.35, "longitude": 0.52, "altitude": 400000 } },
                "velocity": { "ned": [0, 7250, 0] }
            }
        }
    })json");
    c["setup"]["models"]["atmosphere"] = atmosphere;
    return c;
}

/// The UTC date of the flight now, as the model computes it.
double utc(const Simulation& sim) {
    if (has_time_scales()) {
        return sim.get("time.mjd_utc");
    }
    // Without ERFA the run's seconds count as UTC seconds from the epoch.
    return Epoch::parse("2024-05-11T13:00:00Z").utc.plus_seconds(sim.time()).mjd();
}

/// NRLMSISE-00 called directly where the flight is now.
Nrlmsise00Output direct(const Simulation& sim, const SolarActivity& a, bool history) {
    Nrlmsise00Input in;
    const double mjd = utc(sim);
    in.day_of_year = 132;
    in.seconds = (mjd - 60441.0) * 86400.0;
    in.altitude = sim.get("geo.altitude") / 1000.0;
    in.latitude = sim.get("geo.latitude") * 180.0 / std::numbers::pi;
    in.longitude = sim.get("geo.longitude") * 180.0 / std::numbers::pi;
    const double lst = in.seconds / 3600.0 + in.longitude / 15.0;
    in.local_solar_time = lst - 24.0 * std::floor(lst / 24.0);
    in.f107 = a.f107;
    in.f107a = a.f107a;
    in.ap = a.ap;
    in.ap_history = history;
    return nrlmsise00(in);
}

} // namespace

TEST_CASE("the nrlmsise00 atmosphere follows the space weather along a flight") {
    const SpaceWeather sw = SpaceWeather::parse_celestrak(read_text(storm_file));
    json atmosphere = {{"type", "nrlmsise00"},
                       {"space_weather", storm_file},
                       {"geomagnetic", "3_hour"},
                       {"local_time", "mean"}};
    Simulation sim = Simulation::from_config(storm_flight(atmosphere));
    // On both sides of 15:00 UTC, where the 3-hour Ap changes from 300 to 236.
    for (const double t : {600.0, 7199.0, 7201.0}) {
        CAPTURE(t);
        const RunStatus& status = sim.advance_to(t);
        INFO(status.message);
        REQUIRE(status.running());
        CHECK(sim.time() == t);
        CHECK(sim.get("geo.altitude") > 350000.0);
        const SolarActivity a = sw.at(utc(sim));
        const Nrlmsise00Output out = direct(sim, a, true);
        CHECK(sim.get("atmosphere.density") ==
              doctest::Approx(out.effective_density).epsilon(1e-12));
        CHECK(sim.get("atmosphere.temperature") == doctest::Approx(out.temperature).epsilon(1e-12));
        CHECK(sim.get("atmosphere.n_o") == doctest::Approx(out.o).epsilon(1e-12));
        CHECK(sim.get("atmosphere.exospheric_temperature") ==
              doctest::Approx(out.exospheric_temperature).epsilon(1e-12));
        CHECK(sim.get("atmosphere.solar_flux") == 223.4);
        CHECK(sim.get("atmosphere.geomagnetic_index") == 271.0);
        // Pressure from the gases at the local temperature, and the speed of sound of their mix.
        const double n = out.he + out.o + out.n2 + out.o2 + out.ar + out.h + out.n;
        const double p = n * 1.380649e-23 * out.temperature;
        CHECK(sim.get("atmosphere.pressure") == doctest::Approx(p).epsilon(1e-12));
        const double gamma = sim.get("atmosphere.speed_of_sound") *
                             sim.get("atmosphere.speed_of_sound") * out.density / p;
        CHECK(gamma > 1.4);
        CHECK(gamma < 5.0 / 3.0);
    }
    // The integrator stops where Ap changes, rather than stepping across.
    Simulation stepper = Simulation::from_config(storm_flight(atmosphere));
    stepper.advance_to(7000.0);
    bool stopped = false;
    while (stepper.time() < 7300.0 && stepper.status().running()) {
        stepper.step();
        stopped = stopped || std::abs(stepper.time() - 7200.0) < 1e-6;
    }
    CHECK(stopped);
    // Numbers instead of the file, and the density without anomalous oxygen.
    atmosphere = {{"type", "nrlmsise00"}, {"f107", 150},
                  {"f107a", 140},         {"ap", 15},
                  {"local_time", "mean"}, {"anomalous_oxygen", false}};
    Simulation fixed = Simulation::from_config(storm_flight(atmosphere));
    fixed.advance_to(600.0);
    SolarActivity a;
    a.f107 = 150.0;
    a.f107a = 140.0;
    a.ap.fill(15.0);
    CHECK(fixed.get("atmosphere.density") ==
          doctest::Approx(direct(fixed, a, false).density).epsilon(1e-12));
    // The local apparent solar time, from the Sun: on 11 May the Sun crosses the meridian 3.6
    // minutes before noon of mean time (the equation of time).
    if (has_time_scales()) {
        atmosphere["local_time"] = "apparent";
        Simulation apparent = Simulation::from_config(storm_flight(atmosphere));
        apparent.advance_to(600.0);
        const double mean = fixed.get("atmosphere.local_time");
        CHECK(mean == doctest::Approx((13.0 + 600.0 / 3600.0) +
                                      fixed.get("geo.longitude") * 12.0 / std::numbers::pi));
        CHECK((apparent.get("atmosphere.local_time") - mean) * 60.0 ==
              doctest::Approx(3.65).epsilon(0.02));
    }
}

TEST_CASE("mistakes with nrlmsise00 give clear messages") {
    json c = storm_flight({{"type", "nrlmsise00"}, {"f107", 150}});
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("set the parameter f107a"),
                         ConfigError);
    c = storm_flight({{"type", "nrlmsise00"}, {"f107", 150}, {"f107a", 150}, {"ap", 4}});
    c["run"].erase("epoch");
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("set run.epoch"),
                         ConfigError);
    c = storm_flight({{"type", "nrlmsise00"}, {"space_weather", "no_such_file.csv"}});
    CHECK_THROWS_AS((void)Simulation::from_config(c), ConfigError);
    // Beyond the file's last day.
    c = storm_flight(
        {{"type", "nrlmsise00"}, {"space_weather", storm_file}, {"local_time", "mean"}});
    c["run"]["epoch"] = "2024-06-02T00:00:00Z";
    Simulation late = Simulation::from_config(c);
    const RunStatus& status = late.advance_to(10.0);
    CHECK(status.failed());
    CHECK(status.message.find("the space weather file has no F10.7 of the day before for "
                              "2024-06-02; set the parameter f107") != std::string::npos);
}

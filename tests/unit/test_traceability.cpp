// Milestone 18: Earth orientation data from the files of the IERS, and the provenance of
// results (the software, the configuration and the data files they were computed from).

#include <flukt/flukt.hpp>
#include <flukt/io/output.hpp>
#include <flukt/io/sha256.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>

using namespace flukt;

namespace {

const std::string eop_folder = std::string(FLUKT_TEST_DATA_DIR) + "/eop";
const std::string finals = eop_folder + "/finals2000A_extract.all";
const std::string c04 = eop_folder + "/eop_20_c04_extract.txt";
constexpr double arcsecond = std::numbers::pi / (180.0 * 3600.0);

std::string read_text(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

std::size_t row(const EarthOrientationData& d, double mjd) {
    for (std::size_t i = 0; i < d.mjd.size(); ++i) {
        if (d.mjd[i] == mjd) {
            return i;
        }
    }
    FAIL("no row for MJD " << mjd);
    return 0;
}

} // namespace

TEST_CASE("SHA-256 gives the digests of FIPS 180-4's examples") {
    CHECK(sha256_hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    CHECK(sha256_hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(sha256_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
          "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    CHECK(sha256_hex(std::string(1000000, 'a')) ==
          "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    // Lengths around the end of a block.
    CHECK(sha256_hex(std::string(55, 'x')) != sha256_hex(std::string(56, 'x')));
    CHECK(sha256_hex(std::string(64, 'x')).size() == 64);
}

TEST_CASE("Earth orientation data are read from the IERS's finals2000A and EOP 20 C04") {
    const EarthOrientationFile a = read_earth_orientation(read_text(finals));
    const EarthOrientationFile b = read_earth_orientation(read_text(c04));
    CHECK(a.format == "finals2000A");
    CHECK(b.format == "EOP 20 C04");
    // 2024-09-01: finals2000A's final values (Bulletin B) are those of EOP 20 C04.
    const std::size_t i = row(a.data, 60554.0), j = row(b.data, 60554.0);
    CHECK(a.data.x[i] == doctest::Approx(0.208342 * arcsecond).epsilon(1e-12));
    CHECK(a.data.y[i] == doctest::Approx(0.447441 * arcsecond).epsilon(1e-12));
    CHECK(a.data.ut1_minus_utc[i] == doctest::Approx(0.0518497).epsilon(1e-12));
    CHECK(a.data.dx[i] == doctest::Approx(0.000404 * arcsecond).epsilon(1e-12));
    CHECK(a.data.lod[i] == doctest::Approx(-0.7105e-3).epsilon(1e-12));
    CHECK(b.data.x[j] == a.data.x[i]);
    CHECK(b.data.y[j] == a.data.y[i]);
    CHECK(b.data.ut1_minus_utc[j] == a.data.ut1_minus_utc[i]);
    CHECK(b.data.lod[j] == doctest::Approx(-0.0007288).epsilon(1e-12));
    CHECK(std::isnan(b.predictions_from));
    // Its rapid values and predictions: no length of day in the predictions, and nothing in
    // the rows beyond them.
    CHECK(a.predictions_from == 61357.0);
    const std::size_t p = row(a.data, 61360.0);
    CHECK(std::isnan(a.data.lod[p]));
    CHECK(std::isfinite(a.data.ut1_minus_utc[p]));
    CHECK(a.data.mjd.back() == 61362.0);
    CHECK_THROWS_WITH_AS((void)read_earth_orientation("not a file\nof the IERS\n"),
                         doctest::Contains("not Earth orientation data of the IERS"), Error);
}

#if FLUKT_WITH_ERFA

namespace {

json orbit(const json& data) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "epoch": "2024-09-01T18:30:00Z", "integration_frame": "earth_inertial" },
        "setup": {
            "models": { "gravity": { "type": "j2" } },
            "vehicle": { "mass": 500 },
            "initial_state": {
                "position": { "geodetic": { "latitude": 0.5, "longitude": -1.2, "altitude": 420000 } },
                "velocity": { "launch": { "speed": 7330, "azimuth": 1.2, "elevation": 0.0 } }
            },
            "integrator": { "rtol": 1e-12, "atol": 1e-6 }
        }
    })json");
    c["run"]["earth_orientation"] = {{"mode", "full"}, {"data", data}};
    return c;
}

} // namespace

TEST_CASE("a file of Earth orientation data gives the same flight as the same rows as a table") {
    const EarthOrientationFile f = read_earth_orientation(read_text(c04));
    json table = {{"mjd", f.data.mjd}};
    auto arcseconds = [](const std::vector<double>& v) {
        std::vector<double> out;
        for (double x : v) {
            out.push_back(x / arcsecond);
        }
        return out;
    };
    table["ut1_minus_utc"] = f.data.ut1_minus_utc;
    table["lod"] = f.data.lod;
    table["x"] = arcseconds(f.data.x);
    table["y"] = arcseconds(f.data.y);
    table["dx"] = arcseconds(f.data.dx);
    table["dy"] = arcseconds(f.data.dy);
    Simulation from_file = Simulation::from_config(orbit(c04));
    Simulation from_table = Simulation::from_config(orbit(table));
    from_file.advance_to(10800.0);
    from_table.advance_to(10800.0);
    for (const char* v : {"geo.position_fixed.x", "geo.position_fixed.y", "geo.position_fixed.z"}) {
        CHECK(from_file.get(v) == doctest::Approx(from_table.get(v)).epsilon(1e-12));
    }
    // finals2000A, with its final values for these days, gives the same Earth-fixed position to
    // within the rounding of the files.
    Simulation from_finals = Simulation::from_config(orbit(finals));
    from_finals.advance_to(10800.0);
    CHECK(std::abs(from_finals.get("geo.position_fixed.x") -
                   from_file.get("geo.position_fixed.x")) < 1e-3);
    // A file that is not one, and one that does not cover the epoch.
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(orbit(std::string(FLUKT_TEST_DATA_DIR) +
                                                       "/space_weather/sw_2024_may.csv")),
                         doctest::Contains("not Earth orientation data"), ConfigError);
    json late = orbit(c04);
    late["run"]["epoch"] = "2024-10-01T00:00:00Z";
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(late), doctest::Contains("cover MJD"),
                         ConfigError);
}

TEST_CASE("results name the software, the configuration and the data files they come from") {
    Simulation sim = Simulation::from_config(orbit(finals));
    const json& p = sim.provenance();
    CHECK(p.at("software").at("name") == "Flukt");
    CHECK(p.at("software").at("version") == std::string(version()));
    CHECK(p.at("software").contains("erfa"));
    CHECK(p.at("configuration_sha256").get<std::string>().size() == 64);
    REQUIRE(p.at("files").size() == 1);
    const json& f = p.at("files")[0];
    CHECK(f.at("file") == finals);
    const std::string content = read_text(finals);
    CHECK(f.at("bytes") == content.size());
    CHECK(f.at("sha256") == sha256_hex(content));
    CHECK(f.at("format") == "finals2000A");
    CHECK(f.at("predictions_from") == "2026-11-13");
    // In the resolved configuration too; the same configuration has the same digest.
    CHECK(sim.resolved_config().at("provenance") == p);
    Simulation again = Simulation::from_config(orbit(finals));
    CHECK(again.provenance().at("configuration_sha256") == p.at("configuration_sha256"));
    // Another configuration has another digest.
    json other = orbit(finals);
    other["setup"]["vehicle"]["mass"] = 501;
    CHECK(Simulation::from_config(other).provenance().at("configuration_sha256") !=
          p.at("configuration_sha256"));
    // Recorded results carry it as comment lines.
    json recorded = orbit(c04);
    recorded["setup"]["stop"] = "time >= 60";
    recorded["setup"]["record"] = {{"track", {{"variables", {"time", "geo.altitude"}}}}};
    Simulation run = Simulation::from_config(recorded);
    REQUIRE(run.run().finished());
    const std::string csv = run.csv("track");
    CHECK(csv.find("# configuration sha256 " +
                   run.provenance().at("configuration_sha256").get<std::string>()) !=
          std::string::npos);
    CHECK(csv.find("# file " + c04 + ": " + std::to_string(read_text(c04).size()) +
                   " bytes, sha256 " + sha256_hex(read_text(c04)) + ", format EOP 20 C04") !=
          std::string::npos);
    const std::vector<std::string> lines = provenance_comments(run.provenance());
    CHECK(lines.size() == 2);
}

#endif

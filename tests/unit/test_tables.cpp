// Milestone 23: tables of results in JSON (the default), CSV, Parquet and MAT. The Python tests
// read the Parquet and MAT files with pyarrow and SciPy (tests/python/test_formats.py).

#include <flukt/flukt.hpp>
#include <flukt/io/output.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

using namespace flukt;

namespace {

constexpr double nan = std::numeric_limits<double>::quiet_NaN();
constexpr double inf = std::numeric_limits<double>::infinity();

/// A table with every kind of column, and values that need care.
ResultTable sample() {
    ResultTable t;
    t.name = "sample";
    t.notes = {"a note", "a second, with a comma"};
    t.provenance = json{{"configuration_sha256", std::string(64, 'a')}, {"files", json::array()}};
    t.columns = {
        {.name = "time", .unit = "s", .numbers = {0.0, 0.1, 1e-300}},
        {.name = "geo.altitude", .unit = "m", .numbers = {-0.0, nan, 123456.789}},
        {.name = "run", .kind = ResultColumn::Kind::integer, .numbers = {0, 1, 2}},
        {.name = "speed", .unit = "m/s", .numbers = {inf, -inf, 1.0 / 3.0}},
        {.name = "message",
         .kind = ResultColumn::Kind::text,
         .texts = {"plain", "with \"quotes\", a comma\nand a line break", "\xC3\xA6\xC3\xB8\xC3\xA5 \xE2\x9C\x93"}},
    };
    return t;
}

std::uint32_t u32(const std::string& bytes, std::size_t at) {
    std::uint32_t v = 0;
    for (int k = 3; k >= 0; --k) {
        v = (v << 8) | static_cast<unsigned char>(bytes[at + static_cast<std::size_t>(k)]);
    }
    return v;
}

std::string read_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

Simulation flight() {
    return Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "launch": { "speed": 100, "azimuth": 0, "elevation": 0.7 } } },
            "models": { "gravity": { "type": "constant" } },
            "record": { "track": { "variables": ["time", "geo.altitude", "state.velocity"], "every": 0.5 } },
            "stop": "geo.altitude < 0"
        }
    })");
}

} // namespace

TEST_CASE("the extension of a file's name chooses the format of results") {
    CHECK(format_of("out/flight.json") == FileFormat::json);
    CHECK(format_of("flight.CSV") == FileFormat::csv);
    CHECK(format_of("a.b/flight.parquet") == FileFormat::parquet);
    CHECK(format_of("C:\\results\\flight.Mat") == FileFormat::mat);
    CHECK(!format_of_extension("flight.txt"));
    CHECK(!format_of_extension("results.d/flight"));
    CHECK_THROWS_WITH((void)format_of("flight.dat"),
                      doctest::Contains("must end in .json, .csv, .parquet or .mat"));
    CHECK(format_named("Parquet") == FileFormat::parquet);
    CHECK_THROWS_WITH((void)format_named("xlsx"), doctest::Contains("json, csv, parquet and mat"));
    CHECK(format_extension(FileFormat::mat) == ".mat");
    CHECK(is_text(FileFormat::csv));
    CHECK(!is_text(FileFormat::parquet));
}

TEST_CASE("results as JSON: columns in order, units, provenance, and null for NaN") {
    const ResultTable t = sample();
    const std::string text = encode(t, FileFormat::json);
    const json j = json::parse(text);
    CHECK(j.at("format_version") == 1);
    CHECK(j.at("name") == "sample");
    CHECK(j.at("notes") == json({"a note", "a second, with a comma"}));
    CHECK(j.at("software").at("name") == "Flukt");
    CHECK(j.at("software").at("version") == std::string(version()));
    CHECK(j.at("provenance").at("configuration_sha256") == std::string(64, 'a'));
    CHECK(j.at("columns") == json({"time", "geo.altitude", "run", "speed", "message"}));
    CHECK(j.at("units").at("speed") == "m/s");
    CHECK(j.at("units").at("run") == "");
    // The columns appear in their order in the text, too.
    CHECK(text.find("\"time\": [") < text.find("\"geo.altitude\": ["));
    CHECK(j.at("data").at("geo.altitude")[1].is_null());
    CHECK(j.at("data").at("speed")[0].is_null());
    CHECK(j.at("data").at("time")[2].get<double>() == 1e-300);
    CHECK(j.at("data").at("message")[1] == "with \"quotes\", a comma\nand a line break");
    CHECK(j.at("data").at("run") == json({0, 1, 2}));

    // Read back: the same, except that infinities were written as null too.
    const ResultTable back = decode(text, FileFormat::json, "sample.json");
    CHECK(back.name == "sample");
    CHECK(back.notes == t.notes);
    REQUIRE(back.columns.size() == t.columns.size());
    CHECK(back.column("time").numbers == t.columns[0].numbers);
    CHECK(std::signbit(back.column("geo.altitude").numbers[0]));
    CHECK(std::isnan(back.column("geo.altitude").numbers[1]));
    CHECK(std::isnan(back.column("speed").numbers[0]));
    CHECK(back.column("speed").numbers[2] == 1.0 / 3.0);
    CHECK(back.column("message").texts == t.columns[4].texts);
    CHECK(back.column("speed").unit == "m/s");

    CHECK_THROWS_WITH((void)decode("{\"columns\": []}", FileFormat::json, "x.json"),
                      doctest::Contains("has no \"data\""));
    CHECK_THROWS_WITH((void)decode(R"({"data": {"a": [1, 2], "b": [1]}})", FileFormat::json,
                                   "x.json"),
                      doctest::Contains("has 1 values"));
    CHECK_THROWS_WITH((void)decode("", FileFormat::parquet, "x.parquet"),
                      doctest::Contains("Flukt reads results written as JSON or CSV"));
}

TEST_CASE("results as CSV: comment lines, quoted text, and the same numbers read back") {
    const ResultTable t = sample();
    const std::string text = encode(t, FileFormat::csv);
    CHECK(text.starts_with("# a note\n# a second, with a comma\n# software version "));
    CHECK(text.find("\n# configuration sha256 aaaa") != std::string::npos);
    CHECK(text.find("\n# units: s, m, -, m/s, -\n") != std::string::npos);
    CHECK(text.find("\ntime,geo.altitude,run,speed,message\n0,-0,0,inf,plain\n") !=
          std::string::npos);
    CHECK(text.find(",\"with \"\"quotes\"\", a comma\nand a line break\"\n") != std::string::npos);

    const ResultTable back = decode(text, FileFormat::csv, "sample.csv");
    REQUIRE(back.columns.size() == t.columns.size());
    CHECK(back.rows() == 3);
    CHECK(back.column("time").numbers == t.columns[0].numbers);
    CHECK(std::isnan(back.column("geo.altitude").numbers[1]));
    CHECK(back.column("speed").numbers[0] == inf);
    CHECK(back.column("speed").numbers[1] == -inf);
    CHECK(back.column("message").kind == ResultColumn::Kind::text);
    CHECK(back.column("message").texts == t.columns[4].texts);
    CHECK(back.column("speed").unit == "m/s");
    CHECK(back.column("run").unit.empty());
    CHECK_THROWS_WITH((void)decode("# only\na,b\n1,2\n3\n", FileFormat::csv, "x.csv"),
                      doctest::Contains("x.csv, line 4: 1 values for 2 columns"));
}

TEST_CASE("results as Parquet: the file's frame and metadata") {
    const std::string bytes = encode(sample(), FileFormat::parquet);
    REQUIRE(bytes.size() > 12);
    CHECK(bytes.substr(0, 4) == "PAR1");
    CHECK(bytes.substr(bytes.size() - 4) == "PAR1");
    const std::uint32_t footer = u32(bytes, bytes.size() - 8);
    CHECK(footer < bytes.size() - 12);
    // The metadata holds the units and the provenance as JSON.
    const std::string metadata = bytes.substr(bytes.size() - 8 - footer, footer);
    CHECK(metadata.find("\"units\":{\"geo.altitude\":\"m\"") != std::string::npos);
    CHECK(metadata.find("configuration_sha256") != std::string::npos);
    CHECK(metadata.find("Flukt version " + std::string(version())) != std::string::npos);
}

TEST_CASE("results as MAT: the header, and valid MATLAB names") {
    const std::string bytes = encode(sample(), FileFormat::mat);
    REQUIRE(bytes.size() > 128);
    CHECK(bytes.starts_with("MATLAB 5.0 MAT-file"));
    CHECK(bytes[124] == '\0');
    CHECK(bytes[125] == '\x01');
    CHECK(bytes.substr(126, 2) == "IM");
    CHECK((bytes.size() - 128) % 8 == 0);
    CHECK(u32(bytes, 128) == 14); // a matrix: the struct of the columns

    CHECK(matlab_name("geo.altitude") == "geo_altitude");
    CHECK(matlab_name("f16_control.el") == "f16_control_el");
    CHECK(matlab_name("state.velocity.x") == "state_velocity_x");
    CHECK(matlab_name("1st") == "x1st");
    CHECK(matlab_name("_hidden") == "x_hidden");
    CHECK(matlab_name("a  b--c.") == "a_b_c");
    CHECK(matlab_name("") == "x");
    CHECK(matlab_name(std::string(80, 'a')).size() == 63);
}

TEST_CASE("a recording in each format, and a recorder's file in the format its name ends in") {
    Simulation sim = flight();
    REQUIRE(sim.run().finished());
    const ResultTable t = recording_table(sim, "track");
    CHECK(t.name == "track");
    CHECK(t.columns.size() == 5);
    CHECK(t.column("state.velocity.x").unit == "m/s");
    CHECK(t.provenance == sim.model().provenance);
    CHECK(sim.recording("track") == encode(t, FileFormat::json));
    CHECK(sim.csv("track") == encode(t, FileFormat::csv));
    CHECK(sim.csv("track").starts_with("# recorder: track\n# software version "));
    const ResultTable back = decode(sim.recording("track"), FileFormat::json, "track.json");
    for (std::size_t c = 0; c < t.columns.size(); ++c) {
        CHECK(back.columns[c].numbers == t.columns[c].numbers);
    }

    // In the folder the tests run in (WebAssembly's file system under Node has no /tmp).
    const std::filesystem::path folder = "flukt_test_tables";
    std::filesystem::remove_all(folder);
    sim.write_recording("track", (folder / "track.parquet").string());
    CHECK(read_file(folder / "track.parquet") == sim.recording("track", FileFormat::parquet));
    // Recorders without a file, as JSON or in the format asked for.
    const auto written = write_outputs(sim, folder.string(), "", true);
    REQUIRE(written.size() == 1);
    CHECK(written[0].ends_with("/track.json"));
    CHECK(read_file(folder / "track.json") == sim.recording("track"));
    (void)write_outputs(sim, folder.string(), "", true, FileFormat::mat);
    CHECK(read_file(folder / "track.mat") == sim.recording("track", FileFormat::mat));
    std::filesystem::remove_all(folder);
}

TEST_CASE("a recorder's file must name a format of results") {
    const char* config = R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "record": { "track": { "variables": ["time"], "every": 1, "file": "track.txt" } },
            "stop": "time > 1"
        }
    })";
    try {
        (void)Simulation::from_text(config);
        FAIL("expected an error");
    } catch (const ConfigError& e) {
        CHECK(e.where().ends_with("record.track.file"));
        CHECK(e.message().find("must end in .json, .csv, .parquet or .mat") != std::string::npos);
    }
}

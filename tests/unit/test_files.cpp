// Files for configurations that someone else wrote, such as an AI agent: read only inside one
// folder, or in the data folder (ConfinedFileProvider, flukt --confine).

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

using namespace flukt;
namespace fs = std::filesystem;

namespace {

/// A new, empty folder for one test, removed at its end. Where there is no folder for
/// temporary files (WebAssembly run by node on Windows, which has no "/tmp"), it is not usable
/// and the tests that need it are skipped.
struct TempFolder {
    fs::path path;
    explicit TempFolder(const std::string& name) {
        std::error_code ec;
        const fs::path temporary = fs::temp_directory_path(ec);
        if (ec) {
            MESSAGE("skipped: there is no folder for temporary files");
            return;
        }
        path = temporary / ("flukt_test_" + name);
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TempFolder() {
        std::error_code ec;
        if (!path.empty()) {
            fs::remove_all(path, ec);
        }
    }
    bool usable() const { return !path.empty(); }
    TempFolder(const TempFolder&) = delete;
    TempFolder& operator=(const TempFolder&) = delete;
    /// A path in the folder, as Flukt writes paths.
    std::string at(const std::string& sub = "") const {
        return (sub.empty() ? path : path / sub).generic_string();
    }
};

void write(const fs::path& file, const std::string& text) {
    fs::create_directories(file.parent_path());
    std::ofstream(file, std::ios::binary) << text;
}

/// Sets FLUKT_DATA for one test, and restores it at its end.
struct DataFolder {
    std::string before;
    bool was_set = false;
    explicit DataFolder(const std::string& folder) {
        before = data_folder();
        was_set = !before.empty();
        set(folder);
    }
    ~DataFolder() { set(was_set ? before : std::string()); }
    DataFolder(const DataFolder&) = delete;
    DataFolder& operator=(const DataFolder&) = delete;
    static void set(const std::string& value) {
#ifdef _WIN32
        _putenv_s("FLUKT_DATA", value.c_str());
#else
        if (value.empty()) {
            unsetenv("FLUKT_DATA");
        } else {
            setenv("FLUKT_DATA", value.c_str(), 1);
        }
#endif
    }
};

} // namespace

TEST_CASE("no way of writing a path leads outside the folder") {
    const TempFolder t("inside");
    if (!t.usable()) {
        return;
    }
    fs::create_directories(t.path / "work" / "data");
    const std::string work = t.at("work");
    CHECK(is_inside(work, work));
    CHECK(is_inside(work + "/data/table.csv", work));
    CHECK(is_inside(work + "/new/folder/file.csv", work)); // it need not exist
    CHECK(is_inside(work + "/data/../table.csv", work));
    CHECK_FALSE(is_inside(work + "/../secret.txt", work));
    CHECK_FALSE(is_inside(work + "/data/../../secret.txt", work));
    CHECK_FALSE(is_inside(work + "/missing/../../secret.txt", work));
    CHECK_FALSE(is_inside(t.at("work2/file.csv"), work)); // a name that begins the same
    CHECK_FALSE(is_inside(t.at(), work));
    // A symbolic link inside that leads outside (where links can be made: on Windows only with
    // the right to make them).
    std::error_code ec;
    fs::create_directory_symlink(t.path, t.path / "work" / "link", ec);
    if (!ec) {
        CHECK_FALSE(is_inside(work + "/link/secret.txt", work));
    }
}

TEST_CASE("a confined file provider reads only inside its folder and the data folder") {
    const TempFolder t("confined");
    if (!t.usable()) {
        return;
    }
    write(t.path / "work" / "data" / "table.csv", "time,value\n0,1\n");
    write(t.path / "secret.txt", "secret");
    write(t.path / "data_folder" / "ephemeris.txt", "from the data folder");
    const DataFolder data(t.at("data_folder"));
    const ConfinedFileProvider files(t.at("work"));
    CHECK(is_inside(files.folder(), t.at("work")));
    CHECK(is_inside(t.at("work"), files.folder()));

    CHECK(files.read("data/table.csv", t.at("work")) == "time,value\n0,1\n");
    CHECK(files.read(t.at("work/data/table.csv"), "") == "time,value\n0,1\n");
    CHECK_THROWS_WITH((void)files.read("../secret.txt", t.at("work")),
                      doctest::Contains("is outside the folder"));
    CHECK_THROWS_WITH((void)files.read(t.at("secret.txt"), ""),
                      doctest::Contains("is outside the folder"));
    CHECK_THROWS_WITH((void)files.read("data/missing.csv", t.at("work")),
                      doctest::Contains("cannot open the file"));
    // The data folder, as DiskFileProvider looks there: by the same relative path, or by a
    // path in it; but not out of it.
    CHECK(files.read("ephemeris.txt", t.at("work")) == "from the data folder");
    CHECK(files.read(t.at("data_folder/ephemeris.txt"), "") == "from the data folder");
    CHECK_THROWS_WITH((void)files.read("../secret.txt", t.at("data_folder")),
                      doctest::Contains("is outside the folder"));
    CHECK_THROWS_WITH(ConfinedFileProvider(t.at("work/data/table.csv")),
                      doctest::Contains("is not a folder"));
}

TEST_CASE("a configuration set up with confined files cannot include a file outside") {
    const TempFolder t("confined_setup");
    if (!t.usable()) {
        return;
    }
    const std::string inside = R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "launch": { "speed": 100, "azimuth": 0, "elevation": 0.7 } } },
            "models": { "gravity": { "type": "constant" } },
            "stop": "time >= 1"
        }
    })json";
    write(t.path / "work" / "main.jsonc",
          R"json({"format_version": 1, "include": "parts/vehicle.jsonc"})json");
    write(t.path / "work" / "parts" / "vehicle.jsonc", inside);
    write(t.path / "work" / "escape.jsonc",
          R"json({"format_version": 1, "include": "../outside.jsonc"})json");
    write(t.path / "outside.jsonc", inside);
    SetupOptions options;
    options.files = std::make_shared<ConfinedFileProvider>(t.at("work"));
    CHECK_NOTHROW((void)Simulation::from_file(t.at("work/main.jsonc"), options));
    CHECK_THROWS_WITH((void)Simulation::from_file(t.at("work/escape.jsonc"), options),
                      doctest::Contains("is outside the folder"));
    CHECK_THROWS_WITH((void)Simulation::from_file(t.at("outside.jsonc"), options),
                      doctest::Contains("is outside the folder"));
    // Without confinement, the same configuration reads the file outside.
    CHECK_NOTHROW((void)Simulation::from_file(t.at("work/escape.jsonc")));
}

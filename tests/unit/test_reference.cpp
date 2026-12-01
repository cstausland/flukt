// Milestone 13: the reference (docs/reference.md) and the schemas (schema/flukt.schema.json,
// and since milestone 19 schema/flukt-vehicle.schema.json) are generated from the code; the
// committed files must be the generated ones.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <fstream>
#include <set>
#include <sstream>
#include <string>

using namespace flukt;

namespace {

// Unused in builds without ERFA or Lua, where the comparison with the committed files is skipped.
[[maybe_unused]] std::string read(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    std::string text = s.str();
    // A checkout may have turned the line ends into CR LF.
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (!(text[i] == '\r' && i + 1 < text.size() && text[i + 1] == '\n')) {
            out += text[i];
        }
    }
    return out;
}

} // namespace

TEST_CASE("every model type and built-in variable is described") {
    const auto registry = ModelRegistry::with_builtins();
    const json types = type_reference(*registry);
    CHECK(types.at("models").size() == registry->types().size());
    for (const json& t : types.at("models")) {
        CAPTURE(t.at("type").get<std::string>());
        CHECK_FALSE(t.at("description").get<std::string>().empty());
        for (const json& p : t.at("parameters")) {
            CAPTURE(p.at("name").get<std::string>());
            CHECK_FALSE(p.at("description").get<std::string>().empty());
        }
        for (const json& o : t.at("outputs")) {
            CAPTURE(o.at("name").get<std::string>());
            CHECK_FALSE(o.at("description").get<std::string>().empty());
        }
    }
    std::set<std::string> names;
    for (const json& v : variable_reference()) {
        CAPTURE(v.at("name").get<std::string>());
        CHECK_FALSE(v.at("description").get<std::string>().empty());
        names.insert(v.at("name").get<std::string>());
    }
    for (const char* n : {"time", "state.position", "geo.altitude", "aero.mach", "body.yaw",
                          "orbit.inclination", "frame.c_int_ned", "vehicle.mass"}) {
        CHECK(names.count(n) == 1);
    }
}

#if FLUKT_WITH_ERFA && FLUKT_WITH_LUA
TEST_CASE("the committed reference and schema are up to date") {
    // Flukt's own types: without any plugin another test has loaded.
    const auto registry = std::make_shared<ModelRegistry>();
    register_builtin_types(*registry);
    const std::string source = FLUKT_SOURCE_DIR;
    INFO("regenerate them: flukt reference --out docs/reference.md; "
         "flukt schema schema/flukt.schema.json; "
         "flukt schema --vehicle schema/flukt-vehicle.schema.json; "
         "flukt schema --group schema/flukt-group.schema.json");
    CHECK(read(source + "/docs/reference.md") == reference_markdown(*registry));
    CHECK(read(source + "/schema/flukt.schema.json") ==
          configuration_schema(*registry).dump(2) + "\n");
    CHECK(read(source + "/schema/flukt-vehicle.schema.json") ==
          vehicle_schema(*registry).dump(2) + "\n");
    CHECK(read(source + "/schema/flukt-group.schema.json") == group_schema().dump(2) + "\n");
}
#endif

TEST_CASE("the reference looks up one name at a time") {
    const auto registry = std::make_shared<ModelRegistry>();
    register_builtin_types(*registry);
    auto match = [&](const char* query) {
        return reference_lookup(*registry, query).at("match").get<std::string>();
    };
    CHECK(match("drag_only") == "model_type");
    CHECK(match("pid") == "controller_type");
    CHECK(match("geo.altitude") == "variable");
    CHECK(match("geo.velocity_ned.z") == "variable");
    CHECK(match("aero") == "variables");
    CHECK(match("aero.*") == "variables");
    CHECK(match("thrust.mass_flow") == "model_type"); // a model named after its type
    CHECK(match("units") == "units");
    CHECK(match("methods") == "methods");
    CHECK(match("parachute") == "model_type");
    CHECK(match("canopy") == "search");
    CHECK(match("zzzz") == "none");

    const json drag = reference_lookup(*registry, "drag_only");
    REQUIRE(drag.at("model_types").size() == 1);
    CHECK(drag.at("model_types").front().at("role") == "force");
    const json group = reference_lookup(*registry, "aero");
    CHECK(group.at("variables").size() > 10);
    for (const json& v : group.at("variables")) {
        CHECK(v.at("name").get<std::string>().starts_with("aero."));
    }
    // A search finds names and descriptions, in any case.
    const json found = reference_lookup(*registry, "Altitud");
    bool altitude = false;
    for (const json& v : found.at("variables")) {
        altitude = altitude || v.at("name") == "geo.altitude";
    }
    CHECK(found.at("match") == "search");
    CHECK(altitude);
    CHECK(reference_lookup(*registry, "geo.altitud").at("match") == "search");
    CHECK(reference_lookup(*registry, "dragonly").at("suggestion") == "drag_only");

    const std::string md = reference_lookup_markdown(*registry, "drag_only");
    CHECK(md.starts_with("## Model type `drag_only` (role force)\n\n"));
    CHECK(md.find("| `cd` | scalar | none |") != std::string::npos);
    CHECK(reference_lookup_markdown(*registry, "zzzz").empty());
    CHECK(reference_lookup_markdown(*registry, "units").starts_with("## Units\n\n"));
}

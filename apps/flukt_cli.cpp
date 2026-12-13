// The command-line program: runs, checks and resolves configuration files.

#include "embedded.hpp"

#include <flukt/flukt.hpp>
#include <flukt/io/fmu.hpp>
#include <flukt/io/output.hpp>
#include <flukt/models/plugins.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <cstdint>
#include <mach-o/dyld.h>
#endif

using namespace flukt;

namespace {

/// What every command takes, in the usage.
constexpr const char* common_options =
    "  Every command takes --plugin <file> (as often as needed) to load a plugin\n"
    "  with more model and controller types first (plugins.md), and --json to\n"
    "  write one JSON document instead of text, for programs, errors included\n"
    "  (\"ok\": false, with the error's kind, place, message and suggestion).\n"
    "  run, check and monte-carlo report what was found and warn of what is\n"
    "  allowed but probably not meant.\n"
    "  --confine <folder> is for configurations that someone else wrote, such\n"
    "  as an AI agent: every file they read or write must be inside the folder\n"
    "  (or, for reading, in the data folder FLUKT_DATA), and they cannot open\n"
    "  Lua's io, os, package or debug libraries, unless --allow-lua <names>\n"
    "  allows some (names separated by commas). fmu and download are not\n"
    "  available then.\n";

/// The usage of each command, in the order "flukt --help" lists them.
struct CommandUsage {
    std::string_view command;
    const char* text;
};
constexpr CommandUsage command_usages[] = {
    {"guide", "  flukt guide\n"
              "      Prints the short guide to writing a configuration: the steps, the\n"
              "      parts, the easy mistakes and the warnings. Start here.\n"},
    {"docs", "  flukt docs [<topic>]\n"
             "      Lists the pages of the documentation of this version, or prints one.\n"},
    {"examples", "  flukt examples [<name>] [--copy <folder>]\n"
                 "      Lists the examples with what each shows, prints one, or copies them\n"
                 "      all, with their data files, into a folder.\n"},
    {"run", "  flukt run <configuration or group> [--out <folder>] [--all] [--format <format>]\n"
            "            [--save-at <time>] [--save <file>] [--restore <file>]\n"
            "      Runs the configuration and writes the files of its recorders, and the\n"
            "      resolved configuration, into the folder (default: the current folder).\n"
            "      Prints the events, the values at the end, each recorded column's first,\n"
            "      last, smallest and largest value, and warnings.\n"
            "      A recorder's file is written in the format its extension names: .json,\n"
            "      .csv, .parquet or .mat (MATLAB). --all also writes recorders without a\n"
            "      \"file\", as <recorder>.json, or in the --format (json, csv, parquet or\n"
            "      mat).\n"
            "      --save-at saves the run at the end of the first step at or after that\n"
            "      time (to --save, default <name>.snapshot.json in the folder) and goes on;\n"
            "      --restore continues a saved run of the same configuration instead of\n"
            "      starting it. Either way the results are those of the run without them.\n"
            "      A group file (\"kind\": \"group\", groups.md) runs its members together;\n"
            "      each member's files go into a folder of its own, <folder>/<member>.\n"},
    {"check", "  flukt check <configuration, group or vehicle file> [--variables] [--run]\n"
              "      Sets up the configuration and reports any problem, without running it,\n"
              "      and with --variables lists all its variables; or checks a vehicle file\n"
              "      and sets up its check cases, and with --run runs them and compares\n"
              "      them with their reference results.\n"},
    {"resolve", "  flukt resolve <configuration> [--phase <name>]\n"
                "      Prints the configuration with all inheritance resolved, or one phase.\n"},
    {"monte-carlo",
     "  flukt monte-carlo <configuration> [--runs <n>] [--seed <n>] [--threads <n>]\n"
     "                    [--out <folder>] [--format <format>]\n"
     "      Runs the study in the configuration's \"monte_carlo\" section and writes\n"
     "      <name>.monte_carlo.json (one row per run, with the drawn values and the\n"
     "      outputs), <name>.monte_carlo_events.json and the resolved configuration;\n"
     "      or in the --format (json, csv, parquet or mat). A group file's study\n"
     "      (groups.md) runs the whole group for each run. Prints the mean,\n"
     "      standard deviation, extremes and percentiles of each column.\n"},
    {"fmu", "  flukt fmu <configuration> [--fmi 2|3] [--inputs <names>]\n"
            "            [--parameters <names>] [--outputs <names>] [--out <file>]\n"
            "            [--step <s>] [--stop-time <s>] [--binary <file>]\n"
            "      Packs the configuration, its files and Flukt into a Functional Mock-up\n"
            "      Unit for co-simulation (FMI 2.0, or 3.0), for Simulink and other tools:\n"
            "      inputs and parameters are stored variables, outputs any variables\n"
            "      (default: those of the first recorder). Names are separated by commas.\n"
            "      See fmu.md.\n"},
    {"linearize", "  flukt linearize <configuration> [--at <time>] [--inputs <names>]\n"
                  "                  [--outputs <names>] [--states <names>] [--out <file>]\n"
                  "      Linearizes the motion at the start (after any trim) or at a time: prints\n"
                  "      its modes, and writes the matrices A, B, C and D with their estimated\n"
                  "      errors as JSON (default <name>.linear.json). Names are separated by\n"
                  "      commas. See analysis.md.\n"},
    {"reference", "  flukt reference [<name>] [--out <file>]\n"
                  "      Prints the reference of built-in variables, model types and controller\n"
                  "      types, in Markdown (as in docs/reference.md), or writes it into a\n"
                  "      file; with a name, what it says about a model or controller type\n"
                  "      (drag_only), a variable (geo.altitude), a group of variables (aero),\n"
                  "      units or methods, or else the types and variables that mention it.\n"},
    {"schema", "  flukt schema [--vehicle | --group] [<file>]\n"
               "      Writes the JSON schema of configuration files (as in\n"
               "      schema/flukt.schema.json), with --vehicle of vehicle files (as in\n"
               "      schema/flukt-vehicle.schema.json), or with --group of group files (as\n"
               "      in schema/flukt-group.schema.json), for editors to complete and check\n"
               "      them.\n"},
    {"download", "  flukt download <name>... [--to <folder>]\n"
                 "      Fetches data files that Flukt does not ship, such as JPL's\n"
                 "      ephemerides, into the folder (default: the data folder FLUKT_DATA,\n"
                 "      else the current folder). It needs curl. \"flukt download\" alone lists\n"
                 "      them.\n"},
    {"version", "  flukt version\n"},
};

void usage(std::FILE* out) {
    std::fprintf(out, "Usage:\n%s", common_options);
    for (const CommandUsage& c : command_usages) {
        std::fprintf(out, "%s", c.text);
    }
}

/// The usage of one command, with what every command takes; null for an unknown command.
const char* command_usage(std::string_view command) {
    for (const CommandUsage& c : command_usages) {
        if (c.command == command) {
            return c.text;
        }
    }
    return nullptr;
}

/// --json: commands write one JSON document to the standard output instead of text, for
/// programs (writing_configurations.md).
bool json_output = false;

/// Writes a JSON document to the standard output.
void print_json(const json& j) {
    const std::string text = j.dump(2, ' ', false, json::error_handler_t::replace);
    std::printf("%s\n", text.c_str());
}

/// A mistake in the command line: says what, and returns the exit code 64.
int bad_usage(const std::string& message, bool with_usage = false) {
    if (json_output) {
        print_json({{"ok", false},
                    {"error",
                     {{"kind", "usage"},
                      {"message", message.empty() ? "unknown command or option; flukt --help "
                                                    "lists them"
                                                  : message}}}});
        return 64;
    }
    if (!message.empty()) {
        std::fprintf(stderr, "%s\n", message.c_str());
    }
    if (with_usage) {
        if (!message.empty()) {
            std::fprintf(stderr, "\n");
        }
        usage(stderr);
    }
    return 64;
}

/// A number in short form, for text output.
std::string short_number(const json& v) {
    if (!v.is_number()) {
        return "NaN";
    }
    const double x = v.get<double>();
    char text[64];
    std::snprintf(text, sizeof text, "%.6g", x == 0.0 ? 0.0 : x); // no "-0"
    return text;
}

/// Prints warnings, one paragraph each.
void print_warnings(const json& warnings) {
    for (const json& w : warnings) {
        const std::string where = w.at("where").get<std::string>();
        std::printf("Warning (%s): %s%s\n", w.at("code").get<std::string>().c_str(),
                    where.empty() ? "" : (where + ": ").c_str(),
                    w.at("message").get<std::string>().c_str());
    }
}

/// Prints the summary of one recording (summary.hpp), column by column.
void print_recording(const std::string& title, const json& r) {
    const json& columns = r.at("columns");
    const bool timed = columns.contains("time");
    std::string line = title + ": " + std::to_string(r.at("rows").get<std::size_t>()) + " rows";
    if (timed && r.at("rows").get<std::size_t>() > 0) {
        line += ", from " + short_number(columns.at("time").at("first")) + " to " +
                short_number(columns.at("time").at("last")) + " s";
    }
    std::printf("%s\n", line.c_str());
    if (r.at("rows").get<std::size_t>() == 0) {
        return;
    }
    for (const json& n : r.at("names")) {
        const std::string name = n.get<std::string>();
        const json& c = columns.at(name);
        if (name == "time") {
            continue;
        }
        const std::string unit = c.at("unit").get<std::string>();
        std::string text = "  " + name + (unit.empty() ? "" : " [" + unit + "]") + ": " +
                           short_number(c.at("first")) + " to " + short_number(c.at("last")) +
                           "; min " + short_number(c.at("min"));
        if (timed && c.at("min").is_number()) {
            text += " at " + short_number(c.at("min_time")) + " s";
        }
        text += ", max " + short_number(c.at("max"));
        if (timed && c.at("max").is_number()) {
            text += " at " + short_number(c.at("max_time")) + " s";
        }
        if (c.at("nan_count").get<std::size_t>() > 0) {
            text += "; " + std::to_string(c.at("nan_count").get<std::size_t>()) + " not numbers";
        }
        std::printf("%s\n", text.c_str());
    }
}

/// Prints the end of a run and its recordings' summaries (summary.hpp), after the events.
void print_run_summary(const json& s, const std::string& indent = "") {
    std::string end = indent + "At the end, " + short_number(s.at("time")) + " s in phase '" +
                      s.at("phase").get<std::string>() + "'";
    std::string values;
    for (const auto& [name, v] : s.at("end_values").items()) {
        const std::string unit = v.at("unit").get<std::string>();
        values += (values.empty() ? ": " : ", ") + name + " " + short_number(v.at("value")) +
                  (unit.empty() ? "" : " " + unit);
    }
    std::printf("%s%s\n", end.c_str(), values.c_str());
    for (const auto& [name, r] : s.at("recorders").items()) {
        print_recording(indent + "Recorder '" + name + "'", r);
    }
}

/// The path of a file name in UTF-8.
std::filesystem::path to_path(const std::string& name) {
    return std::filesystem::path(std::u8string(name.begin(), name.end()));
}

/// --confine <folder>: the folder that every file must be inside (resolved), or empty.
std::string confined_folder;

/// The options every configuration is set up with: with --confine, the files of the folder
/// only, and the Lua libraries that --allow-lua names.
SetupOptions setup_options;

/// The files that configurations are read from: the disk, or with --confine its folder only.
const FileProvider& config_files() {
    static const DiskFileProvider disk;
    return setup_options.files ? *setup_options.files : disk;
}

/// `file` in `folder`, as the outputs are written: an absolute file name stays as it is.
std::string in_folder(const std::string& folder, const std::string& file) {
    const std::u8string u = (to_path(folder) / to_path(file)).generic_u8string();
    return std::string(u.begin(), u.end());
}

/// With --confine, refuses a file or folder to write outside the folder.
void confine_output(const std::string& path) {
    if (!confined_folder.empty() && !is_inside(path, confined_folder)) {
        throw Error("'" + path + "' is outside the folder '" + confined_folder +
                    "' that files are confined to");
    }
}

/// With --confine, refuses outputs of a model's recorders outside the folder, before the run
/// (the files that write_outputs writes).
void confine_recordings(const Model& model, const std::string& folder, bool all,
                        FileFormat format) {
    if (confined_folder.empty()) {
        return;
    }
    confine_output(folder);
    for (const RecorderSpec& r : model.recorders) {
        if (!r.file.empty() || all) {
            confine_output(in_folder(
                folder, r.file.empty() ? r.name + std::string(format_extension(format)) : r.file));
        }
    }
}

/// The same for a group: its recorders, and its members' in folders of their own.
void confine_group_recordings(const Group& group, const std::string& folder, bool all,
                              FileFormat format) {
    if (confined_folder.empty()) {
        return;
    }
    confine_output(folder);
    for (const std::string& name : group.recorder_names()) {
        const std::string named = group.recorder_file(name);
        if (!named.empty() || all) {
            confine_output(in_folder(
                folder, named.empty() ? name + std::string(format_extension(format)) : named));
        }
    }
    for (const std::string& name : group.member_names()) {
        confine_recordings(group.member(name).model(), in_folder(folder, name), all, format);
    }
}

/// The text of a configuration, group or vehicle file; one that cannot be read is a problem of
/// the configuration.
std::string read_configuration(const FileProvider& files, const std::string& path) {
    try {
        return files.read(path, "");
    } catch (const ConfigError&) {
        throw;
    } catch (const Error& e) {
        throw ConfigError("", e.what());
    }
}

/// Fetches data files with curl, and checks that they can be read.
int download(const std::vector<std::string>& args) {
    std::vector<std::string> names;
    std::string folder;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--to" && i + 1 < args.size()) {
            folder = args[++i];
        } else if (args[i] == "--list") {
            names.clear();
            break;
        } else {
            names.push_back(args[i]);
        }
    }
    if (names.empty()) {
        std::printf("Data files that \"flukt download <name>\" fetches:\n");
        for (const DataFile& f : data_files()) {
            std::printf("  %-14s %s\n                 %s\n", f.name.c_str(),
                        f.description.c_str(), f.url.c_str());
        }
        std::printf("Configurations name them by file name, such as \"run\": {\"ephemerides\": "
                    "\"de440s.bsp\"}, or \"space_weather\": \"SW-All.csv\" in an nrlmsise00 "
                    "atmosphere. A file that is not next to the configuration is looked for in "
                    "the data folder that the environment variable FLUKT_DATA names. Fetching a "
                    "file again replaces it.\n");
        return 0;
    }
    std::vector<const DataFile*> wanted;
    for (const std::string& n : names) {
        const DataFile* found = nullptr;
        for (const DataFile& f : data_files()) {
            if (f.name == n || f.file == n) {
                found = &f;
            }
        }
        if (found == nullptr) {
            std::fprintf(stderr, "Unknown data file '%s'; \"flukt download\" lists them.\n",
                         n.c_str());
            return 64;
        }
        wanted.push_back(found);
    }
    if (folder.empty()) {
        folder = data_folder();
    }
    if (folder.empty()) {
        folder = ".";
    }
    std::filesystem::create_directories(to_path(folder));
#ifdef _WIN32
    const char* quiet = " > NUL 2>&1";
#else
    const char* quiet = " > /dev/null 2>&1";
#endif
    if (std::system((std::string("curl --version") + quiet).c_str()) != 0) {
        std::fprintf(stderr, "flukt download needs the program curl, which was not found. "
                             "Install curl, or fetch the files yourself from the addresses that "
                             "\"flukt download\" lists.\n");
        return 1;
    }
    for (const DataFile* f : wanted) {
        const std::filesystem::path target = to_path(folder) / to_path(f->file);
        std::filesystem::path part = target;
        part += ".part";
        const std::u8string part_text = part.u8string();
        const std::string part_name(part_text.begin(), part_text.end());
        std::printf("fetching %s from %s\n", f->file.c_str(), f->url.c_str());
        std::fflush(stdout);
        const std::string command =
            "curl -fL --retry 3 --progress-bar -o \"" + part_name + "\" \"" + f->url + "\"";
        if (std::system(command.c_str()) != 0) {
            std::filesystem::remove(part);
            std::fprintf(stderr, "Could not fetch %s.\n", f->url.c_str());
            return 1;
        }
        // Check the file before putting it in place.
        try {
            std::ifstream in(part, std::ios::binary);
            std::ostringstream content;
            content << in.rdbuf();
            if (f->kind == "spk") {
                JplEphemeris check(content.str(), f->file);
            } else if (f->kind == "pck") {
                JplOrientation check(content.str(), f->file);
            } else if (f->kind == "space_weather") {
                SpaceWeather::parse_celestrak(content.str());
            } else if (f->kind == "eop") {
                read_earth_orientation(content.str());
            } else if (content.str().find("Doodson Darw") == std::string::npos) {
                throw Error("it is not the IERS file of ocean tide coefficients");
            }
        } catch (const std::exception& e) {
            std::filesystem::remove(part);
            std::fprintf(stderr, "The file fetched from %s cannot be read: %s\n", f->url.c_str(),
                         e.what());
            return 1;
        }
        std::filesystem::rename(part, target);
        const std::u8string written = target.u8string();
        std::printf("wrote %s\n", std::string(written.begin(), written.end()).c_str());
    }
    if (data_folder().empty()) {
        std::printf("To use the files from any configuration, set the environment variable "
                    "FLUKT_DATA to this folder.\n");
    }
    return 0;
}

std::string stem(const std::string& path) {
    const std::filesystem::path p(std::u8string(path.begin(), path.end()));
    const std::u8string s = p.stem().u8string();
    std::string out(s.begin(), s.end());
    // "rocket.jsonc" -> "rocket"
    return out;
}

/// Runs a group file and writes its outputs, and its members' into folders of their own.
int run_group(const std::string& path, const std::string& folder, bool all, FileFormat format) {
    Group group = Group::from_file(path, setup_options);
    confine_group_recordings(group, folder, all, format);
    const RunStatus& status = group.run();
    const std::vector<std::string> files =
        write_group_outputs(group, folder, stem(path) + ".resolved.json", all, format);
    const json summary = group_summary(group);
    if (json_output) {
        json out = {{"ok", !status.failed()}, {"kind", "group"}};
        out.update(summary);
        out["files"] = files;
        print_json(out);
        return status.failed() ? 2 : 0;
    }
    for (const LogEntry& e : group.events()) {
        std::printf("%14.6f s  %-16s %s\n", e.time, e.phase.c_str(), e.text.c_str());
    }
    std::printf("\n");
    for (const std::string& name : group.member_names()) {
        const RunStatistics stats = group.member(name).statistics();
        std::printf("member %-16s %lld steps (%lld rejected), %lld evaluations\n", name.c_str(),
                    stats.steps, stats.rejected_steps, stats.evaluations);
    }
    for (const auto& [name, r] : summary.at("recorders").items()) {
        std::printf("\n");
        print_recording("Group recorder '" + name + "'", r);
    }
    for (const auto& [name, s] : summary.at("members").items()) {
        std::printf("\nMember %s. ", name.c_str());
        print_run_summary(s);
    }
    std::printf("\n");
    for (const std::string& written : files) {
        std::printf("wrote %s\n", written.c_str());
    }
    print_warnings(summary.at("warnings"));
    if (status.failed()) {
        std::fprintf(stderr, "\nThe group failed: %s\n", status.message.c_str());
        return 2;
    }
    return 0;
}

int run(const std::vector<std::string>& args) {
    if (args.empty()) {
        return bad_usage("flukt run needs a configuration or group file", true);
    }
    std::string folder = ".";
    bool all = false;
    FileFormat format = FileFormat::json;
    double save_at = 0.0;
    bool saving = false;
    std::string save_file, restore_file;
    for (std::size_t i = 1; i < args.size(); ++i) {
        if (args[i] == "--out" && i + 1 < args.size()) {
            folder = args[++i];
        } else if (args[i] == "--all") {
            all = true;
        } else if (args[i] == "--format" && i + 1 < args.size()) {
            format = format_named(args[++i]);
        } else if (args[i] == "--save-at" && i + 1 < args.size()) {
            save_at = std::stod(args[++i]);
            saving = true;
        } else if (args[i] == "--save" && i + 1 < args.size()) {
            save_file = args[++i];
        } else if (args[i] == "--restore" && i + 1 < args.size()) {
            restore_file = args[++i];
        } else {
            return bad_usage("Unknown option '" + args[i] + "'.");
        }
    }
    const json file = parse_json(read_configuration(config_files(), args[0]), args[0]);
    if (file.is_object() && file.value("kind", json()) == "group") {
        if (saving || !restore_file.empty()) {
            return bad_usage("--save-at and --restore are for single configurations.");
        }
        return run_group(args[0], folder, all, format);
    }
    const std::shared_ptr<const Model> model =
        build_model(file, parent_folder(args[0]), setup_options);
    confine_recordings(*model, folder, all, format);
    if (saving) {
        confine_output(save_file.empty() ? folder : save_file);
    }
    Simulation sim =
        restore_file.empty()
            ? Simulation(model)
            : Simulation::restore(model,
                                  parse_json(config_files().read(restore_file, ""), restore_file));
    json notes = json::object();
    if (!restore_file.empty()) {
        notes["restored"] = {{"time", sim.time()}, {"file", restore_file}};
        if (!json_output) {
            std::printf("restored at %g s from %s\n", sim.time(), restore_file.c_str());
        }
    }
    if (saving) {
        // At the end of the first step at or after that time: stopping there exactly would cut
        // a step, and the saved run would no longer be the run without saving.
        while (sim.status().running() && sim.time() < save_at) {
            sim.step();
        }
        std::string path = save_file;
        if (path.empty()) {
            std::filesystem::create_directories(to_path(folder));
            path = folder + "/" + stem(args[0]) + ".snapshot.json";
        }
        std::ofstream out(to_path(path), std::ios::binary);
        if (!out) {
            std::fprintf(stderr, "Cannot write %s\n", path.c_str());
            return 1;
        }
        out << sim.save().dump() << "\n";
        notes["saved"] = {{"time", sim.time()}, {"file", path}};
        if (!json_output) {
            std::printf("saved at %g s to %s\n", sim.time(), path.c_str());
        }
    }
    const RunStatus& status = sim.run();
    const std::vector<std::string> files =
        write_outputs(sim, folder, stem(args[0]) + ".resolved.json", all, format);
    const json summary = run_summary(sim);
    if (json_output) {
        json out = {{"ok", !status.failed()}, {"kind", "configuration"}};
        out.update(summary);
        out.update(notes);
        out["files"] = files;
        print_json(out);
        return status.failed() ? 2 : 0;
    }
    for (const LogEntry& e : sim.events()) {
        std::printf("%14.6f s  %-16s %s\n", e.time, e.phase.c_str(), e.text.c_str());
    }
    const RunStatistics stats = sim.statistics();
    std::printf("\n%lld steps (%lld rejected), %lld evaluations\n\n", stats.steps,
                stats.rejected_steps, stats.evaluations);
    print_run_summary(summary);
    std::printf("\n");
    for (const std::string& path : files) {
        std::printf("wrote %s\n", path.c_str());
    }
    print_warnings(summary.at("warnings"));
    if (status.failed()) {
        std::fprintf(stderr, "\nThe run failed: %s\n", status.message.c_str());
        return 2;
    }
    return 0;
}

/// Names separated by commas.
std::vector<std::string> split_names(const std::string& text) {
    std::vector<std::string> out;
    std::string current;
    auto flush = [&] {
        const auto first = current.find_first_not_of(" \t");
        if (first != std::string::npos) {
            const auto last = current.find_last_not_of(" \t");
            out.push_back(current.substr(first, last - first + 1));
        }
        current.clear();
    };
    for (char ch : text) {
        if (ch == ',') {
            flush();
        } else {
            current += ch;
        }
    }
    flush();
    return out;
}

int linearize(const std::vector<std::string>& args) {
    if (args.empty()) {
        return bad_usage("flukt linearize needs a configuration file", true);
    }
    LinearizeOptions o;
    std::string out = stem(args[0]) + ".linear.json";
    double at = 0.0;
    bool has_at = false;
    for (std::size_t i = 1; i < args.size(); ++i) {
        const std::string& a = args[i];
        if (i + 1 >= args.size()) {
            return bad_usage("Option '" + a + "' needs a value.");
        }
        if (a == "--at") {
            at = std::stod(args[++i]);
            has_at = true;
        } else if (a == "--inputs") {
            o.inputs = split_names(args[++i]);
        } else if (a == "--outputs") {
            o.outputs = split_names(args[++i]);
        } else if (a == "--states") {
            o.states = split_names(args[++i]);
        } else if (a == "--out") {
            out = args[++i];
        } else {
            return bad_usage("Unknown option '" + a + "'.");
        }
    }
    confine_output(out);
    Simulation sim = Simulation::from_file(args[0], setup_options);
    if (has_at) {
        sim.advance_to(at);
    }
    if (!sim.status().running()) {
        if (json_output) {
            print_json({{"ok", false},
                        {"error",
                         {{"kind", "run"},
                          {"message", "the run ended before it could be linearized: " +
                                          sim.status().message}}}});
            return 2;
        }
        std::fprintf(stderr, "The run ended before it could be linearized: %s\n",
                     sim.status().message.c_str());
        return 2;
    }
    const LinearModel lm = sim.linearize(o);
    if (json_output) {
        std::ofstream file(to_path(out), std::ios::binary);
        if (!file) {
            throw Error("cannot write " + out);
        }
        file << output_document(lm.to_json(), sim.provenance()).dump(2) << "\n";
        print_json({{"ok", true},
                    {"kind", "linear_model"},
                    {"time", lm.time},
                    {"phase", lm.phase},
                    {"states", lm.states},
                    {"inputs", lm.inputs},
                    {"outputs", lm.outputs},
                    {"modes", describe_modes(lm.eigenvalues)},
                    {"files", json::array({out})}});
        return 0;
    }
    std::printf("Linear model at %g s in phase '%s': %zu states, %zu inputs, %zu outputs.\n\n",
                lm.time, lm.phase.c_str(), lm.states.size(), lm.inputs.size(),
                lm.outputs.size());
    std::printf("Modes, from the slowest:\n");
    for (const json& m : describe_modes(lm.eigenvalues)) {
        const double re = m.at("eigenvalue")[0].get<double>();
        const double im = m.at("eigenvalue")[1].get<double>();
        const std::string kind = m.at("kind").get<std::string>();
        if (kind == "oscillation") {
            std::printf("  %-12s %11.4g +- %-10.4gi frequency %.4g rad/s, damping ratio %.3g, "
                        "period %.4g s\n",
                        kind.c_str(), re, im, m.at("natural_frequency").get<double>(),
                        m.at("damping_ratio").get<double>(), m.at("period").get<double>());
        } else if (kind == "decay") {
            std::printf("  %-12s %11.4g %15s time constant %.4g s\n", kind.c_str(), re, "",
                        m.at("time_constant").get<double>());
        } else if (kind == "growth") {
            std::printf("  %-12s %11.4g %15s doubles in %.4g s\n", kind.c_str(), re, "",
                        m.at("time_to_double").get<double>());
        } else {
            std::printf("  %-12s %11.4g\n", kind.c_str(), re);
        }
    }
    std::ofstream file(to_path(out), std::ios::binary);
    if (!file) {
        std::fprintf(stderr, "Cannot write %s\n", out.c_str());
        return 1;
    }
    file << output_document(lm.to_json(), sim.provenance()).dump(2) << "\n";
    std::printf("\nwrote %s\n", out.c_str());
    return 0;
}

/// Checks a vehicle file on its own and says what it offers; sets up its check cases, and with
/// `run` runs them.
int check_vehicle_file(const std::string& path, bool run) {
    const json report = check_vehicle(path, run, "", setup_options);
    if (json_output) {
        json out = {{"ok", report.at("passed").get<bool>()}, {"kind", "vehicle"}};
        out.update(report);
        print_json(out);
        return report.at("passed").get<bool>() ? 0 : 1;
    }
    const json& v = report.at("vehicle");
    std::string line = "OK: vehicle file '" + v.at("name").get<std::string>() + "'";
    if (v.contains("version")) {
        line += " " + v.at("version").get<std::string>();
    }
    std::printf("%s\n", line.c_str());
    auto names = [](const json& object) {
        std::string out;
        for (const auto& item : object.items()) {
            out += (out.empty() ? "" : ", ") + item.key();
        }
        return out.empty() ? std::string("none") : out;
    };
    std::printf("  parameters: %s\n", names(v.at("parameters")).c_str());
    std::printf("  inputs: %s\n", names(v.at("inputs")).c_str());
    std::printf("  outputs: %s\n", names(v.value("outputs", json::object())).c_str());
    std::string modes;
    for (const json& m : v.at("modes")) {
        modes += (modes.empty() ? "" : ", ") + m.get<std::string>();
    }
    std::printf("  modes: %s\n", modes.empty() ? "none" : modes.c_str());
    std::string profiles;
    for (const auto& item : v.at("profiles").items()) {
        profiles += (profiles.empty() ? "" : ", ") + item.key();
        if (v.value("default_profile", json()) == item.key()) {
            profiles += " (default)";
        }
    }
    std::printf("  profiles: %s\n", profiles.empty() ? "none" : profiles.c_str());
    const json& checks = report.at("checks");
    if (checks.empty()) {
        std::printf("It has no check cases; a vehicle is set up in full only by a configuration "
                    "that flies it.\n");
        return 0;
    }
    for (const json& c : checks) {
        const std::string name = c.at("name").get<std::string>();
        if (c.contains("message")) {
            std::printf("  check '%s': FAILED: %s\n", name.c_str(),
                        c.at("message").get<std::string>().c_str());
            continue;
        }
        if (!run) {
            std::printf("  check '%s': sets up\n", name.c_str());
            continue;
        }
        std::printf("  check '%s': %s, %zu rows\n", name.c_str(),
                    c.at("passed").get<bool>() ? "passed" : "FAILED",
                    c.at("rows").get<std::size_t>());
        for (const json& d : c.at("largest_differences")) {
            if (d.is_null()) {
                continue;
            }
            std::printf("    %-28s largest difference %.3g (allowed %.3g) at %g s\n",
                        d.at("column").get<std::string>().c_str(), d.at("difference").get<double>(),
                        d.at("allowed").get<double>(), d.at("time").get<double>());
        }
    }
    if (!run) {
        std::printf("\"flukt check %s --run\" runs them and compares them with their reference "
                    "results.\n",
                    path.c_str());
    }
    return report.at("passed").get<bool>() ? 0 : 1;
}

/// The phases of a model, by name.
json phase_names(const Model& m) {
    json out = json::array();
    for (const PhaseProgram& p : m.phases) {
        out.push_back(p.name);
    }
    return out;
}

/// Prints the variables of a model: name, unit and description.
void print_variables(const VariableTable& vars) {
    for (const json& v : variable_list(vars)) {
        const std::string unit = v.at("unit").get<std::string>();
        std::printf("  %-36s %-10s %s\n", v.at("name").get<std::string>().c_str(),
                    unit.empty() ? "-" : unit.c_str(), v.at("description").get<std::string>().c_str());
    }
}

int check(const std::vector<std::string>& args) {
    bool run = false, variables = false;
    for (std::size_t i = 1; i < args.size(); ++i) {
        if (args[i] == "--run") {
            run = true;
        } else if (args[i] == "--variables") {
            variables = true;
        } else {
            return bad_usage("Unknown option '" + args[i] + "'.");
        }
    }
    if (args.empty()) {
        return bad_usage("flukt check needs a configuration, group or vehicle file", true);
    }
    const std::string& path = args[0];
    const json file = parse_json(read_configuration(config_files(), path), path);
    if (file.is_object() && file.value("kind", json()) == "vehicle") {
        return check_vehicle_file(path, run);
    }
    if (run) {
        return bad_usage("--run is for vehicle files, which run their check cases; \"flukt run\" "
                         "runs a configuration.");
    }
    if (file.is_object() && file.value("kind", json()) == "group") {
        const Group group = Group::from_file(path, setup_options);
        const json warnings = group_summary(group).at("warnings");
        json members = json::object();
        for (const std::string& name : group.member_names()) {
            const Model& m = group.member(name).model();
            members[name] = {{"phases", phase_names(m)},
                             {"variables", m.vars.count()},
                             {"integrated_values", m.state_size}};
            if (variables) {
                members[name]["variable_list"] = variable_list(m.vars);
            }
        }
        if (json_output) {
            json out = {{"ok", true},
                        {"kind", "group"},
                        {"group_variables", group.variables().count()},
                        {"members", members},
                        {"warnings", warnings}};
            if (variables) {
                out["variable_list"] = variable_list(group.variables());
            }
            print_json(out);
            return 0;
        }
        std::printf("OK: a group of %zu members, %d group variables\n",
                    group.member_names().size(), group.variables().count());
        if (variables) {
            print_variables(group.variables());
        }
        for (const std::string& name : group.member_names()) {
            const Model& m = group.member(name).model();
            std::printf("  member %s: %zu phase%s, %d variables, %d integrated values\n",
                        name.c_str(), m.phases.size(), m.phases.size() == 1 ? "" : "s",
                        m.vars.count(), m.state_size);
            if (variables) {
                print_variables(m.vars);
            }
        }
        print_warnings(warnings);
        return 0;
    }
    Simulation sim = Simulation::from_file(path, setup_options);
    const Model& m = sim.model();
    json out = {{"ok", true},
                {"kind", "configuration"},
                {"phases", phase_names(m)},
                {"variables", m.vars.count()},
                {"integrated_values", m.state_size},
                {"can_end", m.can_end}};
    if (m.provenance.contains("vehicle")) {
        const json& v = m.provenance.at("vehicle");
        out["vehicle"] = {{"name", v.at("name")},
                          {"version", v.value("version", json())},
                          {"profile", v.at("profile")}};
    }
    // The Monte Carlo study, if there is one: its table is its record.
    const json section = monte_carlo_section(file, parent_folder(path), setup_options);
    if (!section.is_null()) {
        const MonteCarloSpec spec = parse_monte_carlo(section);
        check_monte_carlo(spec, m);
        out["monte_carlo"] = {{"runs", spec.runs}, {"dispersed", spec.dispersions.size()}};
    }
    json warnings = json::array();
    for (const json& w : to_json(run_warnings(sim))) {
        if (section.is_null() || w.at("code") != "nothing_recorded") {
            warnings.push_back(w);
        }
    }
    out["warnings"] = warnings;
    if (variables) {
        out["variable_list"] = variable_list(m.vars);
    }
    if (json_output) {
        print_json(out);
        return 0;
    }
    std::printf("OK: %zu phase%s, %d variables, %d integrated values\n", m.phases.size(),
                m.phases.size() == 1 ? "" : "s", m.vars.count(), m.state_size);
    if (out.contains("vehicle")) {
        const json& v = out.at("vehicle");
        std::string line = "Vehicle: " + v.at("name").get<std::string>();
        if (v.at("version").is_string()) {
            line += " " + v.at("version").get<std::string>();
        }
        line += v.at("profile").is_string()
                    ? ", profile " + v.at("profile").get<std::string>()
                    : std::string(", with this configuration's own phases");
        std::printf("%s\n", line.c_str());
    }
    if (out.contains("monte_carlo")) {
        const std::size_t dispersed = out.at("monte_carlo").at("dispersed").get<std::size_t>();
        std::printf("Monte Carlo study: %zu runs, %zu dispersed variable%s\n",
                    out.at("monte_carlo").at("runs").get<std::size_t>(), dispersed,
                    dispersed == 1 ? "" : "s");
    }
    if (variables) {
        print_variables(m.vars);
    }
    if (!m.can_end) {
        std::printf(
            "Note: nothing ends this configuration; 'flukt run' needs \"stop\" or \"until\".\n");
    }
    print_warnings(warnings);
    return 0;
}

int resolve(const std::vector<std::string>& args) {
    if (args.empty()) {
        return bad_usage("flukt resolve needs a configuration file", true);
    }
    std::string phase;
    for (std::size_t i = 1; i < args.size(); ++i) {
        if (args[i] == "--phase" && i + 1 < args.size()) {
            phase = args[++i];
        } else {
            return bad_usage("Unknown option '" + args[i] + "'.");
        }
    }
    const Simulation sim = Simulation::from_file(args[0], setup_options);
    std::printf("%s\n", sim.resolved_config(phase).dump(2).c_str());
    return 0;
}

long long whole_number(const std::string& option, const std::string& text) {
    std::size_t used = 0;
    long long value = 0;
    try {
        value = std::stoll(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used == 0 || used != text.size() || value < 0) {
        throw Error(option + " expects a whole number of at least 0, not '" + text + "'");
    }
    return value;
}

int monte_carlo(const std::vector<std::string>& args) {
    if (args.empty()) {
        return bad_usage("flukt monte-carlo needs a configuration or group file", true);
    }
    std::string folder = ".";
    FileFormat format = FileFormat::json;
    json overrides = json::object();
    for (std::size_t i = 1; i < args.size(); ++i) {
        const std::string& a = args[i];
        if ((a == "--runs" || a == "--seed" || a == "--threads") && i + 1 < args.size()) {
            overrides[a.substr(2)] = whole_number(a, args[++i]);
        } else if (a == "--out" && i + 1 < args.size()) {
            folder = args[++i];
        } else if (a == "--format" && i + 1 < args.size()) {
            format = format_named(args[++i]);
        } else {
            return bad_usage("Unknown option '" + a + "'.");
        }
    }
    const std::string& path = args[0];
    confine_output(folder);
    const json config = parse_json(read_configuration(config_files(), path), path);
    const std::string base = parent_folder(path);
    const bool is_group = config.is_object() && config.value("kind", json()) == "group";
    std::optional<Group> group;
    if (is_group) {
        group.emplace(Group::from_file(path, setup_options));
    }
    json section =
        is_group ? group->study_section() : monte_carlo_section(config, base, setup_options);
    if (section.is_null()) {
        throw ConfigError("monte_carlo", "the configuration has no \"monte_carlo\" section");
    }
    for (const auto& item : overrides.items()) {
        section[item.key()] = item.value();
    }
    const MonteCarloSpec spec = parse_monte_carlo(section);
    std::optional<Batch> batch;
    if (is_group) {
        group->check_study(spec);
    } else {
        batch.emplace(config, base, setup_options);
        check_monte_carlo(spec, *batch->model());
    }
    const std::vector<Variant> variants = monte_carlo_variants(spec);

    const auto start = std::chrono::steady_clock::now();
    const std::vector<BatchResult> results =
        is_group ? group->study(spec) : batch->run(variants, spec.options);
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    std::size_t failed = 0;
    json failures = json::array(); // the first few
    for (std::size_t i = 0; i < results.size(); ++i) {
        if (results[i].status.failed()) {
            if (failed < 20) {
                failures.push_back({{"run", i}, {"message", results[i].status.message}});
            }
            if (failed < 5 && !json_output) {
                std::fprintf(stderr, "run %zu failed: %s\n", i, results[i].status.message.c_str());
            }
            ++failed;
        }
    }
    if (!json_output) {
        std::printf("%zu runs, seed %llu: %zu finished, %zu failed, in %.2f s\n", results.size(),
                    static_cast<unsigned long long>(spec.seed), results.size() - failed, failed,
                    seconds);
    }

    // The drawn values, and each run's seed for its random numbers.
    std::vector<std::pair<std::string, std::vector<double>>> drawn;
    const std::size_t columns = variants.empty() ? 0 : variants.front().start_values.size();
    for (std::size_t k = 0; k < columns; ++k) {
        std::vector<double> column;
        for (const Variant& v : variants) {
            column.push_back(v.start_values[k].second);
        }
        drawn.emplace_back(variants.front().start_values[k].first, std::move(column));
    }
    const std::vector<std::string> notes = {"monte carlo study of " + path,
                                            "runs " + std::to_string(spec.runs) + ", seed " +
                                                std::to_string(spec.seed)};
    const std::string name = stem(path);
    const std::filesystem::path out(std::u8string(folder.begin(), folder.end()));
    auto file = [&](const std::string& file_name) {
        const std::u8string u =
            (out / std::u8string(file_name.begin(), file_name.end())).generic_u8string();
        return std::string(u.begin(), u.end());
    };
    const std::string extension(format_extension(format));
    ResultTable runs =
        is_group ? batch_table(results, group->column_names(spec.options.outputs),
                               group->column_units(spec.options.outputs), group->provenance(),
                               drawn, notes)
                 : batch_table(results, *batch->model(), spec.options.outputs, drawn, notes);
    runs.name = "monte_carlo";
    const json statistics = table_summary(runs);
    if (!json_output) {
        std::printf("\n%-32s %-8s %12s %12s %12s %12s %12s %12s %12s\n", "column", "unit", "mean",
                    "sd", "min", "5%", "median", "95%", "max");
        for (const ResultColumn& c : runs.columns) {
            if (!statistics.contains(c.name)) {
                continue;
            }
            const std::string& column = c.name;
            const json& s = statistics.at(column);
            std::printf("%-32s %-8s %12s %12s %12s %12s %12s %12s %12s\n", column.c_str(),
                        s.at("unit").get<std::string>().c_str(), short_number(s.at("mean")).c_str(),
                        short_number(s.at("sd")).c_str(), short_number(s.at("min")).c_str(),
                        short_number(s.at("p5")).c_str(), short_number(s.at("p50")).c_str(),
                        short_number(s.at("p95")).c_str(), short_number(s.at("max")).c_str());
        }
        std::printf("\n");
    }
    std::vector<std::string> written;
    const std::string results_path = file(name + ".monte_carlo" + extension);
    write_binary_file(results_path, encode(runs, format));
    written.push_back(results_path);
    ResultTable events =
        is_group ? batch_events_table(results, group->column_names(spec.options.event_outputs),
                                      group->column_units(spec.options.event_outputs),
                                      group->provenance(), notes)
                 : batch_events_table(results, *batch->model(), spec.options.event_outputs, notes);
    events.name = "monte_carlo_events";
    const std::string events_path = file(name + ".monte_carlo_events" + extension);
    write_binary_file(events_path, encode(events, format));
    written.push_back(events_path);
    const std::string resolved_path = file(name + ".resolved.json");
    const json resolved =
        is_group ? group->resolved_config() : Simulation(batch->model()).resolved_config();
    write_text_file(resolved_path, resolved.dump(2) + "\n");
    written.push_back(resolved_path);
    if (json_output) {
        print_json({{"ok", failed == 0},
                    {"kind", "monte_carlo"},
                    {"runs", results.size()},
                    {"seed", spec.seed},
                    {"finished", results.size() - failed},
                    {"failed", failed},
                    {"failures", failures},
                    {"seconds", seconds},
                    {"columns", statistics},
                    {"files", written}});
    } else {
        for (const std::string& w : written) {
            std::printf("wrote %s\n", w.c_str());
        }
    }
    return failed > 0 ? 2 : 0;
}

/// The path of this program, for the files that come with it.
std::string program_path() {
#if defined(_WIN32)
    std::wstring buffer(32768, L'\0');
    const DWORD n = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
    buffer.resize(n);
    const std::u8string u = std::filesystem::path(buffer).generic_u8string();
    return std::string(u.begin(), u.end());
#elif defined(__APPLE__)
    char buffer[4096];
    std::uint32_t size = sizeof buffer;
    return _NSGetExecutablePath(buffer, &size) == 0 ? std::string(buffer) : std::string();
#else
    std::error_code ec;
    return std::filesystem::read_symlink("/proc/self/exe", ec).string();
#endif
}

/// A list of names separated by commas.
std::vector<std::string> names_of(const std::string& text) {
    std::vector<std::string> out;
    std::size_t start = 0;
    while (start <= text.size()) {
        const std::size_t comma = text.find(',', start);
        const std::string name =
            text.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
        if (!name.empty()) {
            out.push_back(name);
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1;
    }
    return out;
}

int fmu(const std::vector<std::string>& args) {
    if (args.empty()) {
        return bad_usage("flukt fmu needs a configuration file", true);
    }
    FmuOptions o;
    o.configuration = args[0];
    for (std::size_t i = 1; i < args.size(); ++i) {
        const std::string& a = args[i];
        if (i + 1 >= args.size()) {
            return bad_usage("Unknown option '" + a + "'.");
        }
        const std::string& value = args[++i];
        if (a == "--fmi") {
            o.fmi_version = value == "2" || value == "2.0" ? 2 : value == "3" || value == "3.0" ? 3 : 0;
        } else if (a == "--inputs") {
            o.inputs = names_of(value);
        } else if (a == "--parameters") {
            o.parameters = names_of(value);
        } else if (a == "--outputs") {
            o.outputs = names_of(value);
        } else if (a == "--out") {
            o.output = value;
        } else if (a == "--binary") {
            o.binary = value;
        } else if (a == "--step") {
            o.step = std::stod(value);
        } else if (a == "--stop-time") {
            o.stop_time = std::stod(value);
        } else {
            return bad_usage("Unknown option '" + a + "'.");
        }
    }
    if (o.binary.empty()) {
        o.binary = find_fmu_binary(program_path());
    }
    const FmuReport r = export_fmu(o);
    if (json_output) {
        print_json({{"ok", true},
                    {"kind", "fmu"},
                    {"fmi_version", o.fmi_version},
                    {"platform", r.platform},
                    {"variables", r.variables},
                    {"bytes", r.bytes},
                    {"files", json::array({r.file})}});
        return 0;
    }
    std::printf("wrote %s: FMI %d.0 co-simulation, %s, %zu variables, %zu files, %zu bytes\n",
                r.file.c_str(), o.fmi_version, r.platform.c_str(), r.variables.size(),
                r.files.size(), r.bytes);
    for (const std::string& v : r.variables) {
        std::printf("  %s\n", v.c_str());
    }
    return 0;
}

// -- The documentation and the examples that come with the program ---------------------------

/// The first sentence of a description.
std::string first_sentence(const std::string& text) {
    const std::size_t end = text.find(". ");
    return end == std::string::npos ? text : text.substr(0, end + 1);
}

/// The cells of a Markdown table row: "| `a` | b |" -> {"`a`", "b"}, "| `a` | b | |" ->
/// {"`a`", "b", ""}.
std::vector<std::string> table_cells(std::string_view row) {
    std::vector<std::string> cells;
    if (!row.starts_with("| ") || !row.ends_with(" |")) {
        return cells;
    }
    row = row.substr(2, row.size() - 3); // "`a` | b " or "`a` | b | "
    std::size_t start = 0;
    while (true) {
        const std::size_t bar = row.find(" | ", start);
        if (bar == std::string_view::npos) {
            std::string_view last = row.substr(start);
            cells.emplace_back(last.ends_with(' ') ? last.substr(0, last.size() - 1) : last);
            return cells;
        }
        cells.emplace_back(row.substr(start, bar - start));
        start = bar + 3;
    }
}

/// The name in a cell written as code: "`flat_earth_rocket.jsonc`" -> "flat_earth_rocket.jsonc".
std::string code_in(const std::string& cell) {
    if (cell.size() < 2 || cell.front() != '`' || cell.back() != '`') {
        return {};
    }
    return cell.substr(1, cell.size() - 2);
}

/// The lines of a text.
std::vector<std::string_view> lines_of(std::string_view text) {
    std::vector<std::string_view> lines;
    std::size_t start = 0;
    while (start < text.size()) {
        const std::size_t end = text.find('\n', start);
        lines.push_back(text.substr(start, end == text.npos ? text.npos : end - start));
        if (end == text.npos) {
            break;
        }
        start = end + 1;
    }
    return lines;
}

const flukt_cli::EmbeddedFile* embedded(std::span<const flukt_cli::EmbeddedFile> files,
                                        std::string_view path) {
    for (const flukt_cli::EmbeddedFile& f : files) {
        if (f.path == path) {
            return &f;
        }
    }
    return nullptr;
}

/// The pages of the documentation in the order to read them, with a line about each: from the
/// user guide's table of further reading, else the page's first sentence.
json doc_topics() {
    std::vector<std::pair<std::string, std::string>> listed; // page, description
    if (const auto* guide = embedded(flukt_cli::embedded_docs(), "user_guide.md")) {
        bool reading = false;
        for (std::string_view line : lines_of(guide->content)) {
            reading = reading || line == "## Further reading";
            const std::vector<std::string> cells = table_cells(line);
            if (reading && cells.size() == 2 && !code_in(cells[0]).empty()) {
                listed.emplace_back(code_in(cells[0]), cells[1]);
            }
        }
    }
    auto description = [&](const std::string& page) -> std::string {
        for (const auto& [name, text] : listed) {
            if (name == page) {
                return text;
            }
        }
        if (const auto* f = embedded(flukt_cli::embedded_docs(), page)) {
            for (std::string_view line : lines_of(f->content)) {
                if (!line.empty() && !line.starts_with("#")) {
                    return first_sentence(std::string(line));
                }
            }
        }
        return {};
    };
    std::vector<std::string> order{"writing_configurations.md", "user_guide.md"};
    for (const auto& [name, text] : listed) {
        order.push_back(name);
    }
    for (const flukt_cli::EmbeddedFile& f : flukt_cli::embedded_docs()) {
        order.emplace_back(f.path);
    }
    json topics = json::array();
    std::vector<std::string> seen;
    for (const std::string& page : order) {
        const bool exists = page == "reference.md" || embedded(flukt_cli::embedded_docs(), page);
        if (!exists || std::find(seen.begin(), seen.end(), page) != seen.end()) {
            continue;
        }
        seen.push_back(page);
        topics.push_back({{"name", page.substr(0, page.size() - 3)},
                          {"description", description(page)}});
    }
    return topics;
}

/// flukt docs [<topic>]: the pages of the documentation of this version.
int docs(const std::vector<std::string>& args) {
    if (args.size() > 1) {
        return bad_usage("flukt docs takes one topic; \"flukt docs\" lists them.");
    }
    const json topics = doc_topics();
    if (args.empty()) {
        if (json_output) {
            print_json({{"ok", true}, {"topics", topics}});
            return 0;
        }
        std::printf("The documentation of Flukt %s. \"flukt docs <topic>\" prints a page; "
                    "\"flukt guide\" the guide to writing a configuration.\n\n",
                    std::string(version()).c_str());
        for (const json& t : topics) {
            std::printf("  %-28s %s\n", t.at("name").get<std::string>().c_str(),
                        t.at("description").get<std::string>().c_str());
        }
        return 0;
    }
    std::string topic = args[0];
    if (topic.ends_with(".md")) {
        topic.resize(topic.size() - 3);
    }
    std::string text;
    if (topic == "reference") {
        text = reference_markdown(*ModelRegistry::with_builtins());
    } else if (const auto* f = embedded(flukt_cli::embedded_docs(), topic + ".md")) {
        text = std::string(f->content);
    } else {
        std::vector<std::string> names;
        for (const json& t : topics) {
            names.push_back(t.at("name").get<std::string>());
        }
        return bad_usage("No page '" + topic + "'." + did_you_mean(topic, names) +
                         " \"flukt docs\" lists them.");
    }
    if (json_output) {
        print_json({{"ok", true}, {"topic", topic}, {"text", text}});
        return 0;
    }
    std::fwrite(text.data(), 1, text.size(), stdout);
    return 0;
}

struct Example {
    std::string file;
    std::string section;
    std::string description;
};

/// The examples that the examples' README describes, in its order, with their sections.
std::vector<Example> example_list() {
    std::vector<Example> out;
    const auto* readme = embedded(flukt_cli::embedded_examples(), "README.md");
    if (readme == nullptr) {
        return out;
    }
    std::string section;
    for (std::string_view line : lines_of(readme->content)) {
        if (line.starts_with("## ")) {
            section = std::string(line.substr(3));
        }
        const std::vector<std::string> cells = table_cells(line);
        if (cells.size() >= 2 && !code_in(cells[0]).empty()) {
            out.push_back({code_in(cells[0]), section, cells[1]});
        }
    }
    return out;
}

/// flukt examples [<name>] [--copy <folder>]: the examples of this version.
int examples(const std::vector<std::string>& args) {
    std::string name, folder;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--copy" && i + 1 < args.size()) {
            folder = args[++i];
        } else if (name.empty() && !args[i].starts_with("--")) {
            name = args[i];
        } else {
            return bad_usage("Unknown option '" + args[i] + "'.");
        }
    }
    const std::span<const flukt_cli::EmbeddedFile> files = flukt_cli::embedded_examples();
    const std::vector<Example> list = example_list();
    if (!folder.empty()) {
        if (!name.empty()) {
            return bad_usage("--copy copies all the examples, which use each other's files; leave "
                             "out the name.");
        }
        confine_output(folder);
        json written = json::array();
        for (const flukt_cli::EmbeddedFile& f : files) {
            const std::string path = folder + "/" + std::string(f.path);
            write_text_file(path, std::string(f.content));
            written.push_back(path);
        }
        if (json_output) {
            print_json({{"ok", true}, {"kind", "examples"}, {"folder", folder}, {"files", written}});
        } else {
            std::printf("copied %zu files into %s; try: flukt run %s/flat_earth_rocket.jsonc\n",
                        files.size(), folder.c_str(), folder.c_str());
        }
        return 0;
    }
    if (name.empty()) {
        if (json_output) {
            json out = json::array();
            for (const Example& e : list) {
                out.push_back(
                    {{"file", e.file}, {"section", e.section}, {"description", e.description}});
            }
            print_json({{"ok", true}, {"examples", out}});
            return 0;
        }
        std::printf("The examples of Flukt %s. \"flukt examples <name>\" prints one; \"flukt "
                    "examples --copy <folder>\" copies them all, with their data.\n",
                    std::string(version()).c_str());
        std::string section;
        for (const Example& e : list) {
            if (e.section != section) {
                section = e.section;
                std::printf("\n%s\n", section.c_str());
            }
            std::printf("  %-34s %s\n", e.file.c_str(), first_sentence(e.description).c_str());
        }
        return 0;
    }
    // In this order: the file at that path (with or without ".jsonc"); the files of a folder;
    // a file of that name (with or without ".jsonc") in any folder, if there is one only; the
    // files of that name, if there are several.
    const flukt_cli::EmbeddedFile* found = embedded(files, name);
    if (found == nullptr) {
        found = embedded(files, name + ".jsonc");
    }
    std::vector<std::string> paths, inside, same_name;
    for (const flukt_cli::EmbeddedFile& f : files) {
        const std::string path(f.path);
        paths.push_back(path);
        const std::string file_name = path.substr(path.rfind('/') + 1);
        if (path.starts_with(name + "/")) {
            inside.push_back(path);
        }
        if (file_name == name || file_name == name + ".jsonc") {
            same_name.push_back(path);
        }
    }
    if (found == nullptr && inside.empty() && same_name.size() == 1) {
        found = embedded(files, same_name.front());
    }
    if (found == nullptr) {
        if (!inside.empty() || same_name.size() > 1) {
            const std::vector<std::string>& listed = inside.empty() ? same_name : inside;
            if (json_output) {
                print_json({{"ok", true}, {"files", listed}});
                return 0;
            }
            for (const std::string& p : listed) {
                std::printf("%s\n", p.c_str());
            }
            return 0;
        }
        return bad_usage("No example '" + name + "'." + did_you_mean(name, paths) +
                         " \"flukt examples\" lists them.");
    }
    if (json_output) {
        json out = {{"ok", true}, {"file", found->path}, {"text", found->content}};
        for (const Example& e : list) {
            if (e.file == found->path) {
                out["description"] = e.description;
            }
        }
        print_json(out);
        return 0;
    }
    std::fwrite(found->content.data(), 1, found->content.size(), stdout);
    return 0;
}

/// flukt reference [<name>] [--out <file>]: the reference, or what it says about one name.
int reference(const std::vector<std::string>& args) {
    std::string name, out;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--out" && i + 1 < args.size()) {
            out = args[++i];
        } else if (name.empty() && !args[i].starts_with("--")) {
            name = args[i];
        } else {
            return bad_usage("Unknown option '" + args[i] + "'.");
        }
    }
    const auto registry = ModelRegistry::with_builtins();
    if (name.empty()) {
        if (json_output) {
            json all = type_reference(*registry);
            all["variables"] = variable_reference();
            all["ok"] = true;
            print_json(all);
            return 0;
        }
        const std::string text = reference_markdown(*registry);
        if (out.empty()) {
            std::fwrite(text.data(), 1, text.size(), stdout);
            return 0;
        }
        confine_output(out);
        write_text_file(out, text);
        std::printf("wrote %s\n", out.c_str());
        return 0;
    }
    if (!out.empty()) {
        return bad_usage("--out writes the whole reference; leave out the name.");
    }
    json found = reference_lookup(*registry, name);
    if (found.at("match") == "none") {
        std::string message = "Nothing in the reference matches '" + name + "'.";
        if (found.contains("suggestion")) {
            message += " Did you mean '" + found.at("suggestion").get<std::string>() + "'?";
        }
        if (name.ends_with(".md")) {
            message += " To write the reference into a file: flukt reference --out " + name;
        }
        if (json_output) {
            json error = {{"kind", "not_found"}, {"message", message}};
            if (found.contains("suggestion")) {
                error["suggestion"] = found.at("suggestion");
            }
            print_json({{"ok", false}, {"error", error}});
        } else {
            std::fprintf(stderr, "%s\n", message.c_str());
        }
        return 1;
    }
    if (json_output) {
        found["ok"] = true;
        print_json(found);
        return 0;
    }
    const std::string text = reference_lookup_markdown(*registry, name);
    std::fwrite(text.data(), 1, text.size(), stdout);
    return 0;
}

/// Writes generated text to a file (with LF line ends on every platform) or to the console.
int write_generated(const std::vector<std::string>& args, const std::string& text) {
    // An option it does not know is not a file name.
    if (args.size() > 1 || (!args.empty() && args[0].size() > 1 && args[0][0] == '-')) {
        return bad_usage("Unknown option, or more than one file name.", true);
    }
    if (args.empty()) {
        std::fwrite(text.data(), 1, text.size(), stdout);
        return 0;
    }
    confine_output(args[0]);
    write_text_file(args[0], text);
    std::printf("wrote %s\n", args[0].c_str());
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    std::vector<std::string> args(argv + 1, argv + argc);
    // --json, anywhere: one JSON document on the standard output, errors too.
    if (const auto j = std::find(args.begin(), args.end(), "--json"); j != args.end()) {
        json_output = true;
        args.erase(j);
    }
    // --confine <folder> and --allow-lua <names>, anywhere: for configurations that someone
    // else wrote.
    std::string confine;
    std::optional<std::vector<std::string>> allowed_lua;
    for (std::size_t i = 0; i < args.size();) {
        if ((args[i] == "--confine" || args[i] == "--allow-lua") && i + 1 < args.size()) {
            if (args[i] == "--confine") {
                confine = args[i + 1];
            } else {
                if (!allowed_lua) {
                    allowed_lua.emplace();
                }
                for (const std::string& name : split_names(args[i + 1])) {
                    if (name != "io" && name != "os" && name != "package" && name != "debug") {
                        return bad_usage("--allow-lua takes io, os, package or debug, not '" +
                                         name + "'; the other libraries need no permission.");
                    }
                    allowed_lua->push_back(name);
                }
            }
            args.erase(args.begin() + static_cast<std::ptrdiff_t>(i),
                       args.begin() + static_cast<std::ptrdiff_t>(i + 2));
        } else {
            ++i;
        }
    }
    if (allowed_lua && confine.empty()) {
        return bad_usage("--allow-lua goes with --confine <folder>; without it, a configuration "
                         "may open any Lua library.");
    }
    if (args.empty()) {
        return bad_usage("", true);
    }
    // flukt <command> --help (or -h), and flukt help <command>: that command's usage.
    std::string help_for;
    if (args[0] == "-h" || args[0] == "--help" || args[0] == "help") {
        if (args.size() == 1) {
            usage(stdout);
            return 0;
        }
        help_for = args[1];
    } else if (std::find(args.begin(), args.end(), "--help") != args.end() ||
               std::find(args.begin(), args.end(), "-h") != args.end()) {
        help_for = args[0];
    }
    if (!help_for.empty()) {
        const char* text = command_usage(help_for == "--version" ? "version" : help_for);
        if (text == nullptr) {
            std::vector<std::string> commands;
            for (const CommandUsage& c : command_usages) {
                commands.emplace_back(c.command);
            }
            return bad_usage("Unknown command '" + help_for + "'." +
                             did_you_mean(help_for, commands) + " flukt --help lists them.");
        }
        const std::string full = std::string("Usage:\n") + text + "\n" + common_options;
        if (json_output) {
            print_json({{"ok", true}, {"command", help_for}, {"usage", full}});
        } else {
            std::fputs(full.c_str(), stdout);
        }
        return 0;
    }
    const std::string command = args[0];
    args.erase(args.begin());
    try {
        if (!confine.empty()) {
            if (command == "fmu" || command == "download") {
                return bad_usage("flukt " + command + " is not available with --confine.");
            }
            const auto provider = std::make_shared<const ConfinedFileProvider>(confine);
            confined_folder = provider->folder();
            setup_options.files = provider;
            setup_options.allowed_lua_libraries = allowed_lua.value_or(std::vector<std::string>{});
        }
        // Plugins the user names, for any command: --plugin <file>, as often as needed.
        for (std::size_t i = 0; i < args.size();) {
            if (args[i] == "--plugin" && i + 1 < args.size()) {
                const PluginInfo& p = load_plugin(args[i + 1]);
                std::fprintf(stderr, "loaded the plugin %s %s from %s\n", p.name.c_str(),
                             p.version.c_str(), args[i + 1].c_str());
                args.erase(args.begin() + static_cast<std::ptrdiff_t>(i),
                           args.begin() + static_cast<std::ptrdiff_t>(i + 2));
            } else {
                ++i;
            }
        }
        if (command == "run") {
            return run(args);
        }
        if (command == "fmu") {
            return fmu(args);
        }
        if (command == "check") {
            return check(args);
        }
        if (command == "resolve") {
            return resolve(args);
        }
        if (command == "monte-carlo") {
            return monte_carlo(args);
        }
        if (command == "linearize") {
            return linearize(args);
        }
        if (command == "reference") {
            return reference(args);
        }
        if (command == "docs") {
            return docs(args);
        }
        if (command == "guide") {
            if (!args.empty()) {
                return bad_usage("flukt guide takes nothing; \"flukt docs <topic>\" prints other pages.");
            }
            return docs({"writing_configurations"});
        }
        if (command == "examples") {
            return examples(args);
        }
        if (command == "schema") {
            const auto group = std::find(args.begin(), args.end(), "--group");
            if (group != args.end()) {
                args.erase(group);
                return write_generated(args, group_schema().dump(2) + "\n");
            }
            const auto vehicle = std::find(args.begin(), args.end(), "--vehicle");
            if (vehicle != args.end()) {
                args.erase(vehicle);
                return write_generated(
                    args, vehicle_schema(*ModelRegistry::with_builtins()).dump(2) + "\n");
            }
            return write_generated(
                args, configuration_schema(*ModelRegistry::with_builtins()).dump(2) + "\n");
        }
        if (command == "download") {
            if (json_output) {
                return bad_usage("flukt download writes text only; leave out --json");
            }
            return download(args);
        }
        if (command == "version" || command == "--version") {
            if (json_output) {
#ifdef FLUKT_WITH_LUA
                const bool lua = true;
#else
                const bool lua = false;
#endif
                print_json({{"ok", true},
                            {"version", version()},
                            {"revision", git_revision()},
                            {"erfa", has_time_scales()},
                            {"lua", lua}});
                return 0;
            }
            std::printf("%s (%s)\n", std::string(version()).c_str(),
                        std::string(git_revision()).c_str());
            return 0;
        }
        std::vector<std::string> commands;
        for (const CommandUsage& c : command_usages) {
            commands.emplace_back(c.command);
        }
        return bad_usage("Unknown command '" + command + "'." + did_you_mean(command, commands),
                         true);
    } catch (const ConfigError& e) {
        if (json_output) {
            json error = {{"kind", "configuration"}, {"where", e.where()}, {"message", e.message()}};
            const std::string suggestion = suggestion_in(e.message());
            if (!suggestion.empty()) {
                error["suggestion"] = suggestion;
            }
            print_json({{"ok", false}, {"error", error}});
            return 1;
        }
        std::fprintf(stderr, "Configuration error: %s\n", e.what());
        return 1;
    } catch (const std::exception& e) {
        if (json_output) {
            print_json({{"ok", false}, {"error", {{"kind", "error"}, {"message", e.what()}}}});
            return 1;
        }
        std::fprintf(stderr, "Error: %s\n", e.what());
        return 1;
    }
}

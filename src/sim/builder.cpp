// Setup: from a configuration tree to an immutable Model.

#include "builtin_blocks.hpp"
#include "initial_state.hpp"
#include "mass.hpp"
#include "provenance.hpp"
#include "rates.hpp"

#include <flukt/core/definition.hpp>
#include <flukt/core/error.hpp>
#include <flukt/core/schedule.hpp>
#include <flukt/core/units_json.hpp>
#include <flukt/frames/jpl.hpp>
#include <flukt/io/files.hpp>
#include <flukt/io/tables.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/math/random.hpp>
#include <flukt/models/plugins.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/models/terrain.hpp>
#include <flukt/sim/config.hpp>
#include <flukt/sim/model.hpp>
#include <flukt/sim/vehicle.hpp>
#include <flukt/version.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace flukt {

int Model::phase_index(std::string_view name) const {
    for (std::size_t i = 0; i < phases.size(); ++i) {
        if (phases[i].name == name) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

int Model::start_slot(std::string_view name) const {
    const auto r = vars.try_resolve(name);
    if (!r) {
        throw Error("unknown variable '" + std::string(name) + "'." +
                    did_you_mean(name, vars.names()));
    }
    const VariableInfo& info = vars[r->variable];
    const bool own = info.name.starts_with("state.") || info.name.starts_with("launch.") ||
                     info.name == "time" || info.name == "phase.time";
    if (info.origin != Origin::stored || own || r->size != 1) {
        throw Error("'" + std::string(name) +
                    "' cannot be given a starting value: only stored variables (or their "
                    "components) can, and the state follows from setup.initial_state");
    }
    return r->offset;
}

std::vector<std::string> Model::column_names(const std::vector<std::string>& names) const {
    std::vector<std::string> out;
    for (const std::string& name : names) {
        const auto r = vars.try_resolve(name);
        if (!r) {
            throw Error("unknown variable '" + name + "'." + did_you_mean(name, vars.names()));
        }
        if (r->size == 1) {
            out.push_back(name);
        } else {
            for (const std::string& c : VariableTable::component_names(vars[r->variable].shape)) {
                out.push_back(name + "." + c);
            }
        }
    }
    return out;
}

std::vector<std::string> Model::column_units(const std::vector<std::string>& names) const {
    std::vector<std::string> out;
    for (const std::string& name : names) {
        const auto r = vars.try_resolve(name);
        if (!r) {
            throw Error("unknown variable '" + name + "'." + did_you_mean(name, vars.names()));
        }
        out.insert(out.end(), static_cast<std::size_t>(r->size), vars[r->variable].unit);
    }
    return out;
}

namespace {

constexpr std::array<std::string_view, 18> reserved_prefixes{
    "time", "phase", "state",    "motion",  "geo",      "frame",
    "aero", "body",  "launch",   "vehicle", "gravity",  "atmosphere",
    "wind", "orbit", "inertial", "random",  "magnetic", "flukt"};

std::string first_segment(const std::string& name) {
    return name.substr(0, name.find('.'));
}

struct ModelInfo {
    std::string name;
    const ModelType* type = nullptr;
    std::vector<ParamSpec> params;
    std::vector<OptionSpec> options;
    std::vector<OutputSpec> outputs;
    std::vector<StateSpec> states;
    std::vector<json> config; // per phase: the merged model object, or null if absent
};

/// A controller, as configured in each phase.
struct ControllerInfo {
    enum class Form { type, lua, callback };
    std::string name;
    Form form = Form::type;
    const ControllerType* type = nullptr;
    std::vector<ParamSpec> params;
    std::vector<OptionSpec> options;
    std::vector<MemorySpec> memory;
    std::vector<json> config; // per phase: the merged controller object, or null if absent
};

/// A variable the user defines or stores: own variables and vehicle properties.
/// A variable that the host gives at every moment (SetupOptions::external_inputs).
class ExternalInputBlock final : public Block {
public:
    ExternalInputBlock(const VariableTable& vars, const VarRef& target, int index)
        : Block("the input of " + vars.name_of(target) + " from the host"), index_(index),
          time_(vars.resolve("time", "").offset), offset_(target.offset), size_(target.size) {
        add_read(vars.resolve("time", ""));
        add_write(target);
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> out =
            ctx.values.subspan(static_cast<std::size_t>(offset_), static_cast<std::size_t>(size_));
        if (ctx.external == nullptr) {
            std::fill(out.begin(), out.end(), std::numeric_limits<double>::quiet_NaN());
            return;
        }
        ctx.external->input(index_, ctx.values[static_cast<std::size_t>(time_)], out);
    }

private:
    int index_, time_, offset_, size_;
};

struct UserVariable {
    std::string name;    ///< Full variable name.
    std::string key;     ///< Key in the configuration section.
    std::string section; ///< "variables" or "vehicle".
    Shape shape = Shape::scalar;
    bool stored = false;
    bool integrated = false;
    json initial;
    std::string unit; ///< Declared with the stored form ({"initial": ..., "unit": ...}), or "".
    std::vector<json> definition; // per phase, null if not set
};

/// A part of the vehicle (vehicle.parts): its shape and the phases it is in.
struct PartInfo {
    std::string name;
    detail::PartSpec::Shape shape = detail::PartSpec::Shape::general;
    json spec;                 ///< The part's settings without its mass, as first given.
    std::vector<bool> present; ///< Per phase.
};

/// A rotor of the vehicle (vehicle.rotors): a part that spins relative to the body.
struct RotorInfo {
    std::string name;
    std::vector<bool> present; ///< Per phase.
    bool diameter = false;     ///< It has a diameter, and so an advance ratio.
    bool position = false;     ///< It has a position (the hub).
};

struct PhaseData {
    std::vector<int> blocks;
    std::vector<std::pair<int, double>> constants;
    std::vector<int> zero_slots;
};

/// Why a variable may be missing, for error messages.
struct VariableNote {
    enum class Kind { none, model_param, model_output, vehicle, user, motion } kind = Kind::none;
    std::string owner; ///< Model name, or the configuration key.
    std::string key;   ///< Parameter or output name.
};

class Builder {
    std::string orientation_key_ = "run.earth_orientation";
    bool custom_rotation_ = false;

public:
    Builder(const ResolvedConfig& cfg, std::string base_dir, const SetupOptions& opt)
        : cfg_(cfg), base_dir_(std::move(base_dir)), registry_(opt.registry), files_(opt.files),
          callbacks_(opt.callbacks), external_inputs_(opt.external_inputs),
          allowed_lua_libraries_(opt.allowed_lua_libraries) {
        if (!registry_) {
            registry_ = ModelRegistry::with_builtins();
        }
        if (!files_) {
            files_ = std::make_shared<DiskFileProvider>();
        }
        // Every file read is recorded, for the provenance of the results.
        recorder_ = std::make_shared<detail::RecordingFileProvider>(files_);
        files_ = recorder_;
        m_ = std::make_shared<Model>();
    }

    std::shared_ptr<Model> build() {
        parse_run();
        add_builtin_variables();
        collect_models();
        collect_controllers();
        collect_user_variables();
        register_variables();
        parse_initial_state();
        build_stops();
        build_recorders();
        for (std::size_t p = 0; p < cfg_.phases.size(); ++p) {
            build_phase(p);
        }
        parse_trim();
        check_sensitivities();
        finish();
        return m_;
    }

private:
    // -----------------------------------------------------------------------------------------
    // Run settings and frames

    void parse_run() {
        const json& run = cfg_.run;
        check_keys(run,
                   {"epoch", "central_body", "integration_frame", "orientation",
                    "earth_orientation", "ephemerides", "max_steps", "lua", "seed",
                    "sensitivities", "terrain"},
                   "run");
        if (run.contains("sensitivities")) {
            const json& s = run.at("sensitivities");
            const std::string w = "run.sensitivities";
            if (!s.is_object()) {
                throw ConfigError(w, "expected an object: {\"parameters\": [...]}, or {} for "
                                     "the state transition matrix alone");
            }
            check_keys(s, {"parameters"}, w);
            std::vector<std::string> names;
            if (s.contains("parameters")) {
                const std::string pw = w + ".parameters";
                if (!s.at("parameters").is_array()) {
                    throw ConfigError(pw, "expected a list of stored variables");
                }
                for (std::size_t i = 0; i < s.at("parameters").size(); ++i) {
                    names.push_back(get_string(s.at("parameters")[i], index_path(pw, i)));
                }
            }
            m_->sensitivities = names;
        }
        if (run.contains("seed")) {
            const double s = get_number(run.at("seed"), "run.seed");
            if (!(s >= 0.0 && s <= rng::max_seed && s == std::floor(s))) {
                throw ConfigError("run.seed", "expected a whole number from 0 to 2^53 - 1");
            }
            seed_ = s;
        }
        if (run.contains("lua")) {
            parse_lua(run.at("lua"));
        }
        FrameSetup& f = m_->frames;
        parse_central_body(run);
        if (run.contains("terrain")) {
            parse_terrain(run.at("terrain"));
        }
        if (run.contains("epoch")) {
            const std::string text = get_string(run.at("epoch"), "run.epoch");
            try {
                f.epoch = Epoch::parse(text);
            } catch (const Error& e) {
                throw ConfigError("run.epoch", e.what());
            }
        }
        // "orientation", or for the Earth also "earth_orientation".
        const char* orientation_key =
            run.contains("earth_orientation") ? "earth_orientation" : "orientation";
        if (run.contains("earth_orientation") && run.contains("orientation")) {
            throw ConfigError("run.earth_orientation",
                              "give either \"orientation\" or \"earth_orientation\", not both");
        }
        if (run.contains("earth_orientation") && !f.body.earth() && !f.flat()) {
            throw ConfigError("run.earth_orientation", "the central body is not the Earth; use "
                                                       "\"orientation\"");
        }
        orientation_key_ = std::string("run.") + orientation_key;
        if (f.flat()) {
            if (run.contains(orientation_key)) {
                throw ConfigError(orientation_key_,
                                  "a flat Earth does not turn; leave the orientation out");
            }
        } else {
            // The default is the frozen orientation when there is an epoch, unless this build has
            // no ERFA (for the Earth). The mode used is written to the resolved configuration.
            BodyOrientation::Settings os;
            const bool erfa_needed = f.body.earth();
            os.mode = f.epoch && (has_time_scales() || !erfa_needed) && !custom_rotation_
                          ? OrientationMode::frozen
                          : OrientationMode::simple;
            if (run.contains(orientation_key)) {
                parse_orientation(run.at(orientation_key), os);
            }
            if (custom_rotation_ && os.mode != OrientationMode::simple) {
                throw ConfigError("run.central_body.rotation_rate",
                                  "a rotation rate of its own needs the \"simple\" orientation; "
                                  "\"frozen\" and \"full\" follow the body's rotation model");
            }
            try {
                f.orientation = std::make_shared<const BodyOrientation>(
                    os, f.epoch, f.body.rotation_rate, f.body.earth() ? nullptr : f.body.data);
            } catch (const ConfigError&) {
                throw;
            } catch (const Error& e) {
                throw ConfigError(orientation_key_, e.what());
            }
        }
        // Where the positions of the Sun, the Moon and the planets come from.
        f.ephemeris = analytic_ephemeris();
        if (run.contains("ephemerides")) {
            const std::string w = "run.ephemerides";
            const std::string source = get_string(run.at("ephemerides"), w);
            if (source == "erfa") {
                if (!f.ephemeris) {
                    throw ConfigError(w, "this build of Flukt has no ERFA; give a JPL file");
                }
            } else {
                f.ephemeris = jpl_ephemeris(
                    std::make_shared<const JplEphemeris>(read_data_file(source, w), source));
            }
        }
        if (run.contains("max_steps")) {
            const double n = get_number(run.at("max_steps"), "run.max_steps");
            if (!(n >= 1)) {
                throw ConfigError("run.max_steps", "must be at least 1");
            }
            m_->max_steps = static_cast<long long>(n);
        }
    }

    /// run.terrain: the height of the ground, a number or a table over geo.latitude and
    /// geo.longitude (geo.north and geo.east on a flat Earth).
    void parse_terrain(const json& t) {
        const std::string w = "run.terrain";
        FrameSetup& f = m_->frames;
        if (t.is_number() || has_unit(t)) {
            f.terrain = std::make_shared<const Terrain>(number_in(t, "m", w));
            return;
        }
        const std::string first = f.flat() ? "geo.north" : "geo.latitude";
        const std::string second = f.flat() ? "geo.east" : "geo.longitude";
        const std::string example =
            "expected the height of the ground above " +
            std::string(f.flat() ? "the flat Earth" : "the ellipsoid") +
            ": a number, or a table over " + first + " and " + second +
            ", such as {\"table\": \"terrain.csv\", \"inputs\": [\"" + first + "\", \"" +
            second + "\"]" + (f.flat() ? "" : ", \"input_units\": [\"deg\", \"deg\"]") + "}";
        if (!t.is_object() || !t.contains("table")) {
            throw ConfigError(w, example);
        }
        DefinitionUnits units{"m",
                              [&](const std::string& name) -> std::optional<std::string> {
                                  if (name == first || name == second) {
                                      return f.flat() ? "m" : "rad";
                                  }
                                  return std::nullopt;
                              },
                              "the terrain"};
        const FileContext fc{files_.get(), base_dir_};
        const ScalarDefinition sd = parse_scalar_definition(t, w, fc, units);
        if (sd.kind != ScalarDefinition::Kind::table || sd.inputs.size() != 2 ||
            !sd.value_names.empty()) {
            throw ConfigError(w, example);
        }
        const bool straight = sd.inputs[0] == first && sd.inputs[1] == second;
        const bool swapped = sd.inputs[0] == second && sd.inputs[1] == first;
        if (!straight && !swapped) {
            throw ConfigError(w + ".inputs", "the terrain is a table over " + first + " and " +
                                                 second + ", in either order");
        }
        f.terrain = std::make_shared<const Terrain>(sd.table, swapped, !f.flat());
    }

    /// run.central_body: a name ("earth", "flat_earth", "moon", "mars", "sun", ...), or an object
    /// with "name" and constants that replace the body's own. Also run.integration_frame.
    void parse_central_body(const json& run) {
        FrameSetup& f = m_->frames;
        const std::string w = "run.central_body";
        std::string name = "earth";
        const json* changes = nullptr;
        if (run.contains("central_body")) {
            const json& c = run.at("central_body");
            if (c.is_object()) {
                check_keys(c,
                           {"name", "mu", "equatorial_radius", "flattening", "polar_radius",
                            "rotation_rate", "j2"},
                           w);
                if (!c.contains("name")) {
                    throw ConfigError(w, "needs a \"name\": the body whose data the other keys "
                                         "change, such as \"earth\"");
                }
                name = get_string(c.at("name"), w + ".name");
                changes = &c;
            } else {
                name = get_string(c, w);
            }
        }
        std::vector<std::string> names = body_names();
        names.insert(names.begin(), "flat_earth");
        f.body = CentralBody{};
        if (name == "flat_earth") {
            f.body.name = "flat_earth";
            f.body.kind = CentralBodyKind::flat;
            f.body.rotation_rate = 0.0;
            f.body.data = find_body("earth");
            f.frame = IntegrationFrame::flat;
            if (changes != nullptr) {
                throw ConfigError(w, "the flat Earth has no constants to change");
            }
            if (run.contains("integration_frame") && run.at("integration_frame") != "flat") {
                throw ConfigError("run.integration_frame",
                                  "a flat Earth is always integrated in its own "
                                  "frame; leave \"integration_frame\" out or set it to \"flat\"");
            }
            return;
        }
        const BodyData* data = find_body(name);
        if (data == nullptr) {
            throw ConfigError(changes != nullptr ? w + ".name" : w,
                              "unknown central body \"" + name + "\"; available: " + join(names) +
                                  "." + did_you_mean(name, names));
        }
        f.body.name = name;
        f.body.data = data;
        if (name != "earth") {
            // The body's own data; the Earth keeps WGS84 and its J2.
            constexpr double deg = std::numbers::pi / 180.0;
            f.body.mu = data->gm;
            f.body.ellipsoid = Ellipsoid{data->radii[0], 1.0 - data->radii[2] / data->radii[0]};
            f.body.j2 = std::nan("");
            f.body.rotation_rate = data->rotation.pm[1] * deg / 86400.0;
        }
        if (changes != nullptr) {
            const json& c = *changes;
            if (c.contains("mu")) {
                f.body.mu = positive(c.at("mu"), w + ".mu", "m^3/s^2");
            }
            if (c.contains("equatorial_radius")) {
                f.body.ellipsoid.a =
                    positive(c.at("equatorial_radius"), w + ".equatorial_radius", "m");
            }
            if (c.contains("flattening") && c.contains("polar_radius")) {
                throw ConfigError(w, "give \"flattening\" or \"polar_radius\", not both");
            }
            if (c.contains("flattening")) {
                f.body.ellipsoid.f = get_number(c.at("flattening"), w + ".flattening");
                if (!(f.body.ellipsoid.f >= 0.0 && f.body.ellipsoid.f < 1.0)) {
                    throw ConfigError(w + ".flattening", "must be at least 0 and less than 1");
                }
            }
            if (c.contains("polar_radius")) {
                const double b = positive(c.at("polar_radius"), w + ".polar_radius", "m");
                if (b > f.body.ellipsoid.a) {
                    throw ConfigError(w + ".polar_radius", "must not exceed the equatorial radius");
                }
                f.body.ellipsoid.f = 1.0 - b / f.body.ellipsoid.a;
            }
            if (c.contains("rotation_rate")) {
                f.body.rotation_rate =
                    number_in(c.at("rotation_rate"), "rad/s", w + ".rotation_rate");
                custom_rotation_ = true;
            }
            if (c.contains("j2")) {
                f.body.j2 = get_number(c.at("j2"), w + ".j2");
            }
        }
        // Integration frames: "inertial" and "fixed", also as "<body>_inertial" and
        // "<body>_fixed" (such as "earth_inertial").
        const std::string frame =
            run.contains("integration_frame")
                ? get_string(run.at("integration_frame"), "run.integration_frame")
                : "inertial";
        if (frame == "inertial" || frame == name + "_inertial") {
            f.frame = IntegrationFrame::inertial;
        } else if (frame == "fixed" || frame == name + "_fixed") {
            f.frame = IntegrationFrame::fixed;
        } else {
            const std::vector<std::string> frames{"inertial", "fixed", name + "_inertial",
                                                  name + "_fixed"};
            throw ConfigError("run.integration_frame", "expected \"" + name + "_inertial\" or \"" +
                                                           name + "_fixed\"." +
                                                           did_you_mean(frame, frames));
        }
    }

    double positive(const json& value, const std::string& where, std::string_view unit) const {
        const double v = number_in(value, unit, where);
        if (!(v > 0.0)) {
            throw ConfigError(where, "must be positive");
        }
        return v;
    }

    /// run.earth_orientation: "simple", "frozen", "full", or
    /// {"mode": ..., "interval": seconds, "data": {"mjd": [...], "ut1_minus_utc": ..., "x": ...,
    ///  "lod": ..., "y": ..., "dx": ..., "dy": ...}}, with angles in arcseconds and times in s.
    /// Reads a data file named in the configuration, such as a JPL file.
    std::string read_data_file(const std::string& name, const std::string& where) const {
        try {
            return files_->read(name, base_dir_);
        } catch (const Error& e) {
            throw ConfigError(where, std::string(e.what()) +
                                         ". \"flukt download\" lists the data files it can fetch");
        }
    }

    /// run.orientation.file: JPL's orientation of the Moon, in its principal axes or its
    /// mean-Earth frame.
    void parse_orientation_file(const json& o, BodyOrientation::Settings& s) {
        const std::string w = orientation_key_;
        const FrameSetup& f = m_->frames;
        if (f.body.name != "moon") {
            throw ConfigError(w + ".file", "Flukt reads orientation files for the Moon (such as "
                                           "JPL's moon_pa_de440_200625.bpc); other bodies follow "
                                           "their IAU models");
        }
        const std::string name = get_string(o.at("file"), w + ".file");
        std::shared_ptr<const JplOrientation> file;
        try {
            file = std::make_shared<const JplOrientation>(read_data_file(name, w + ".file"), name);
        } catch (const ConfigError&) {
            throw;
        } catch (const Error& e) {
            throw ConfigError(w + ".file", e.what());
        }
        // DE440's principal-axis frame of the Moon is frame 31008.
        constexpr int de440_principal_axes = 31008;
        const std::vector<int> frames = file->frames();
        int frame = 0;
        if (std::find(frames.begin(), frames.end(), de440_principal_axes) != frames.end()) {
            frame = de440_principal_axes;
        } else if (frames.size() == 1) {
            frame = frames[0];
        } else {
            throw ConfigError(w + ".file", "the file orients several frames; Flukt needs one "
                                           "frame of the Moon, such as DE440's principal axes");
        }
        const std::string which = o.contains("frame")
                                      ? get_string(o.at("frame"), w + ".frame")
                                      : std::string("mean_earth");
        if (which == "mean_earth") {
            if (frame != de440_principal_axes) {
                throw ConfigError(w + ".frame",
                                  "the mean-Earth frame is defined for DE440's principal axes "
                                  "(frame 31008); this file has frame " +
                                      std::to_string(frame) + ". Use \"principal_axes\".");
            }
            // From NAIF's moon_de440_250416.tf: the mean-Earth frame (MOON_ME_DE440_ME421) is
            // the principal-axis frame turned by 67.8526, 78.6944 and 0.2785 arcseconds about
            // its axes 3, 2 and 1. This maps mean-Earth components to principal-axis ones.
            constexpr double arcsecond = std::numbers::pi / (180.0 * 3600.0);
            s.file_from_fixed = frame_rotation_z(67.8526 * arcsecond) *
                                frame_rotation_y(78.6944 * arcsecond) *
                                frame_rotation_x(0.2785 * arcsecond);
        } else if (which != "principal_axes") {
            throw ConfigError(w + ".frame",
                              "expected \"mean_earth\" or \"principal_axes\"." +
                                  did_you_mean(which, {"mean_earth", "principal_axes"}));
        }
        s.file = file;
        s.file_frame = frame;
    }

    void parse_orientation(const json& o, BodyOrientation::Settings& s) {
        const std::string w = orientation_key_;
        auto mode = [&](const json& value, const std::string& where) {
            const std::string m = get_string(value, where);
            if (m == "simple") {
                s.mode = OrientationMode::simple;
            } else if (m == "frozen") {
                s.mode = OrientationMode::frozen;
            } else if (m == "full") {
                s.mode = OrientationMode::full;
            } else {
                throw ConfigError(where, "expected \"simple\", \"frozen\" or \"full\"." +
                                             did_you_mean(m, {"simple", "frozen", "full"}));
            }
        };
        if (o.is_string()) {
            mode(o, w);
            return;
        }
        if (!o.is_object()) {
            throw ConfigError(w, "expected \"simple\", \"frozen\" or \"full\", or an object with "
                                 "\"mode\" and, if needed, \"interval\" and \"data\"");
        }
        check_keys(o, {"mode", "interval", "data", "file", "frame"}, w);
        if (o.contains("mode")) {
            mode(o.at("mode"), w + ".mode");
        }
        if (o.contains("file")) {
            parse_orientation_file(o, s);
        } else if (o.contains("frame")) {
            throw ConfigError(w + ".frame", "\"frame\" chooses the Moon's frame in an orientation "
                                           "file; give the \"file\" too");
        }
        if (o.contains("interval")) {
            s.interval = number_in(o.at("interval"), "s", w + ".interval");
            if (!(s.interval > 0.0 && s.interval <= 86400.0)) {
                throw ConfigError(w + ".interval", "must be more than 0 and at most 86400 s");
            }
        }
        if (!o.contains("data")) {
            return;
        }
        const json& data = o.at("data");
        const std::string dw = w + ".data";
        if (data.is_string()) {
            // A file of the IERS: finals2000A or EOP 20 C04.
            const std::string name = data.get<std::string>();
            const std::string text = read_data_file(name, dw);
            try {
                EarthOrientationFile file = read_earth_orientation(text);
                s.data = std::move(file.data);
                files_->note(name, base_dir_, "format", file.format);
                if (std::isfinite(file.predictions_from)) {
                    const CivilDate c = civil_from_mjd(static_cast<long>(file.predictions_from));
                    char date[16];
                    std::snprintf(date, sizeof date, "%04d-%02d-%02d", c.year, c.month, c.day);
                    files_->note(name, base_dir_, "predictions_from", date);
                }
            } catch (const Error& e) {
                throw ConfigError(dw, name + ": " + e.what());
            }
            return;
        }
        if (!data.is_object()) {
            throw ConfigError(dw, "expected the name of a file of the IERS (finals2000A or EOP 20 "
                                  "C04; \"flukt download eop\"), or an object such as "
                                  "{\"ut1_minus_utc\": 0.05, \"x\": 0.12, \"y\": 0.35}");
        }
        check_keys(data, {"mjd", "ut1_minus_utc", "lod", "x", "y", "dx", "dy"}, dw);
        const bool table = data.contains("mjd");
        constexpr double arcsecond = std::numbers::pi / (180.0 * 3600.0);
        auto read = [&](const char* key, double scale) {
            std::vector<double> out;
            if (!data.contains(key)) {
                return out;
            }
            const json& v = data.at(key);
            const std::string kw = dw + "." + key;
            if (table) {
                if (!v.is_array()) {
                    throw ConfigError(kw, "with \"mjd\", expected a list with one value per date");
                }
                for (std::size_t i = 0; i < v.size(); ++i) {
                    out.push_back(get_number(v[i], index_path(kw, i)) * scale);
                }
            } else {
                if (!v.is_number()) {
                    throw ConfigError(kw, "expected a number (or give \"mjd\" and a list per "
                                          "quantity for a table)");
                }
                out.push_back(v.get<double>() * scale);
            }
            return out;
        };
        EarthOrientationData& d = s.data;
        d.mjd = read("mjd", 1.0);
        d.ut1_minus_utc = read("ut1_minus_utc", 1.0);
        d.lod = read("lod", 1.0);
        d.x = read("x", arcsecond);
        d.y = read("y", arcsecond);
        d.dx = read("dx", arcsecond);
        d.dy = read("dy", arcsecond);
        for (double v : d.ut1_minus_utc) {
            if (std::abs(v) > 1.0) {
                throw ConfigError(dw + ".ut1_minus_utc",
                                  "UT1 - UTC is always within 0.9 s; check the values (seconds)");
            }
        }
    }

    // -----------------------------------------------------------------------------------------
    // Variables

    int add_var(const std::string& name, Shape shape, Origin origin, const std::string& unit,
                const std::string& description, const std::string& where = "") {
        try {
            return m_->vars.add(name, shape, origin, unit, description);
        } catch (const ConfigError& e) {
            throw ConfigError(where, e.message());
        }
    }

    /// run.lua: { "scripts": { "name": "file.lua", "other": { "code": "..." } },
    ///            "libraries": ["io"] }
    void parse_lua(const json& l) {
        const std::string w = "run.lua";
        if (!l.is_object()) {
            throw ConfigError(w,
                              "expected an object with \"scripts\" and, if needed, \"libraries\"");
        }
        check_keys(l, {"scripts", "libraries"}, w);
        if (l.contains("libraries")) {
            const json& libs = l.at("libraries");
            const std::string lw = w + ".libraries";
            if (!libs.is_array()) {
                throw ConfigError(lw, "expected a list of library names, such as [\"io\"]");
            }
            for (std::size_t i = 0; i < libs.size(); ++i) {
                const std::string iw = index_path(lw, i);
                const std::string name = get_string(libs[i], iw);
                // Libraries that reach outside the simulation, if the host limits them.
                const bool reaches_out =
                    name == "io" || name == "os" || name == "package" || name == "debug";
                if (reaches_out && allowed_lua_libraries_ &&
                    std::find(allowed_lua_libraries_->begin(), allowed_lua_libraries_->end(),
                              name) == allowed_lua_libraries_->end()) {
                    throw ConfigError(
                        iw, "the Lua library '" + name +
                                "' is not allowed here: it can reach outside the simulation "
                                "(files, programs or Lua's internals), and this program runs "
                                "configurations confined (with flukt --confine, --allow-lua " +
                                name + " allows it)");
                }
                lua_->add_library(name, iw);
            }
        }
        if (l.contains("scripts")) {
            const json& scripts = l.at("scripts");
            const std::string sw = w + ".scripts";
            if (!scripts.is_object()) {
                throw ConfigError(
                    sw, "expected named scripts, such as {\"guidance\": \"guidance.lua\"} "
                        "or {\"helpers\": {\"code\": \"...\"}}");
            }
            for (const auto& item : scripts.items()) {
                const std::string iw = sw + "." + item.key();
                const json& v = item.value();
                if (v.is_null()) {
                    continue;
                }
                if (v.is_string()) {
                    const std::string file = v.get<std::string>();
                    std::string text;
                    try {
                        text = files_->read(file, base_dir_);
                    } catch (const Error& e) {
                        throw ConfigError(iw, e.what());
                    }
                    lua_->add_script(item.key(), "@" + file, std::move(text), iw);
                } else if (v.is_object()) {
                    check_keys(v, {"code"}, iw);
                    if (!v.contains("code")) {
                        throw ConfigError(
                            iw, "needs \"code\": the Lua code, as text or as a list of lines");
                    }
                    const json& c = v.at("code");
                    std::string code;
                    if (c.is_string()) {
                        code = c.get<std::string>();
                    } else if (c.is_array()) {
                        for (std::size_t i = 0; i < c.size(); ++i) {
                            code += get_string(c[i], index_path(iw + ".code", i)) + "\n";
                        }
                    } else {
                        throw ConfigError(iw + ".code",
                                          "expected the Lua code, as text or as a list of lines");
                    }
                    lua_->add_script(item.key(), "=" + item.key(), std::move(code), iw + ".code");
                } else {
                    throw ConfigError(iw, "expected a file name, or {\"code\": ...}");
                }
            }
        }
    }

    /// A Lua function used by an action: its name or its text.
    int lua_function(const json& value, const std::string& where) {
        if (!value.is_string() || value.get<std::string>().empty()) {
            throw ConfigError(where, "expected the name of a Lua function, or a function such as "
                                     "\"function() flukt.log('here') end\"");
        }
        lua_actions_ = true;
        return lua_->add_function(value.get<std::string>(), where);
    }

    void add_builtin_variables() {
        VariableTable& v = m_->vars;
        const bool flat = m_->frames.flat();
        m_->time_slot =
            v[add_var("time", Shape::scalar, Origin::stored, "s", "Simulation time")].offset;
        m_->phase_time_slot = v[add_var("phase.time", Shape::scalar, Origin::stored, "s",
                                        "Time since the current phase began")]
                                  .offset;
        {
            const int seed = add_var("random.seed", Shape::scalar, Origin::stored, "",
                                     "Seed of the run's random numbers (turbulence, sensors): "
                                     "run.seed, or each Monte Carlo run's own");
            m_->initial_values.emplace_back(v[seed].offset, seed_);
        }
        add_var("state.position", Shape::vec3, Origin::stored, "m", "Position, integration frame");
        add_var("state.velocity", Shape::vec3, Origin::stored, "m/s",
                "Velocity, integration frame");
        add_var("motion.acceleration", Shape::vec3, Origin::computed, "m/s^2",
                "Acceleration, integration frame");
        add_var("motion.specific_force", Shape::vec3, Origin::computed, "m/s^2",
                "Non-gravitational force per unit mass, integration frame");
        add_var("geo.altitude", Shape::scalar, Origin::computed, "m",
                flat ? "Height above the flat Earth" : "Height above the ellipsoid");
        const int lat =
            add_var("geo.latitude", Shape::scalar, Origin::computed, "rad", "Geodetic latitude");
        const int lon =
            add_var("geo.longitude", Shape::scalar, Origin::computed, "rad", "Longitude");
        if (flat) {
            unavailable_[lat] = "a flat Earth has no latitude or longitude";
            unavailable_[lon] = unavailable_[lat];
        }
        const int north = add_var("geo.north", Shape::scalar, Origin::computed, "m",
                                  "Distance north of the flat Earth's origin");
        const int east = add_var("geo.east", Shape::scalar, Origin::computed, "m",
                                 "Distance east of the flat Earth's origin");
        if (!flat) {
            unavailable_[north] = "a round body has latitude and longitude instead";
            unavailable_[east] = unavailable_[north];
        }
        add_var("geo.terrain_height", Shape::scalar, Origin::computed, "m",
                flat ? "Height of the ground under the vehicle above the flat Earth (run.terrain)"
                     : "Height of the ground under the vehicle above the ellipsoid (run.terrain)");
        add_var("geo.height_above_terrain", Shape::scalar, Origin::computed, "m",
                "Height above the ground under the vehicle: geo.altitude - geo.terrain_height");
        add_var("geo.position_fixed", Shape::vec3, Origin::computed, "m",
                "Position, body-fixed frame");
        add_var("geo.velocity_relative", Shape::vec3, Origin::computed, "m/s",
                "Velocity relative to the central body's surface, integration frame");
        add_var("geo.velocity_ned", Shape::vec3, Origin::computed, "m/s",
                "Velocity relative to the surface, north-east-down");
        add_var("geo.speed", Shape::scalar, Origin::computed, "m/s",
                "Speed relative to the surface");
        add_var("geo.flight_path_angle", Shape::scalar, Origin::computed, "rad",
                "Angle of the surface-relative velocity above the horizontal");
        add_var("geo.heading", Shape::scalar, Origin::computed, "rad",
                "Direction of the surface-relative velocity, clockwise from north");
        add_var("frame.c_int_ned", Shape::mat3, Origin::computed, "",
                "Maps north-east-down components at the vehicle to the integration frame");
        add_var("frame.c_int_fixed", Shape::mat3, Origin::computed, "",
                "Maps body-fixed components to the integration frame");
        add_var("frame.c_inertial_fixed", Shape::mat3, Origin::computed, "",
                "Maps body-fixed components to the inertial frame (the GCRS with frozen or full "
                "Earth orientation)");
        add_var("frame.angular_velocity", Shape::vec3, Origin::computed, "rad/s",
                "Angular velocity of the body-fixed frame relative to inertial space, "
                "integration frame");
        add_var("frame.angular_acceleration", Shape::vec3, Origin::computed, "rad/s^2",
                "Rate of change of frame.angular_velocity, integration frame");
        add_var("frame.rotation_angle", Shape::scalar, Origin::computed, "rad",
                "Rotation angle of the central body, in [0, 2 pi): the Earth rotation angle "
                "with an epoch");
        add_var("inertial.position", Shape::vec3, Origin::computed, "m",
                "Position, inertial frame (the GCRS with frozen or full Earth orientation)");
        add_var("inertial.velocity", Shape::vec3, Origin::computed, "m/s",
                "Velocity relative to inertial space, inertial frame");
        add_var("geo.velocity_fixed", Shape::vec3, Origin::computed, "m/s",
                "Velocity relative to the central body, body-fixed frame");
        const char* time_names[][2] = {
            {"time.mjd_utc", "UTC as a modified Julian date (JD - 2400000.5)"},
            {"time.mjd_tai", "TAI as a modified Julian date"},
            {"time.mjd_tt", "TT as a modified Julian date"},
            {"time.mjd_tdb", "TDB (at the geocentre) as a modified Julian date"},
            {"time.mjd_ut1", "UT1 as a modified Julian date, as the Earth orientation uses it"}};
        for (const auto& tn : time_names) {
            const int id = add_var(tn[0], Shape::scalar, Origin::computed, "d", tn[1]);
            if (!m_->frames.epoch) {
                unavailable_[id] = "dates need an epoch (run.epoch)";
            } else if (!has_time_scales()) {
                unavailable_[id] =
                    "time scales need ERFA, which this build of Flukt does not have";
            }
        }
        const char* calendar_names[][3] = {
            {"time.year", "", "Year of the UTC date"},
            {"time.month", "", "Month of the UTC date, 1 to 12"},
            {"time.day", "", "Day of the month of the UTC date, 1 to 31"},
            {"time.day_of_year", "d",
             "Day of the year in UTC: 1 at the start of 1 January, with the fraction of the day "
             "that has passed"},
            {"time.seconds_of_day", "s",
             "UTC seconds since midnight (a day that ends with a leap second has 86401)"}};
        for (const auto& cn : calendar_names) {
            const int id = add_var(cn[0], Shape::scalar, Origin::computed, cn[1], cn[2]);
            if (!m_->frames.epoch) {
                unavailable_[id] = "dates need an epoch (run.epoch)";
            }
        }
        add_var("body.x_axis", Shape::vec3, Origin::computed, "",
                "Body x axis (the nose direction), integration frame");
        add_var("body.c_int_body", Shape::mat3, Origin::computed, "",
                "Maps body-frame components to the integration frame");
        add_var("body.angular_velocity_earth", Shape::vec3, Origin::computed, "rad/s",
                "Angular velocity relative to the central body, body frame (zero in 3-DOF phases)");
        add_var("body.yaw", Shape::scalar, Origin::computed, "rad",
                "Yaw relative to the local north-east-down frame (3-2-1 Euler angles)");
        add_var("body.pitch", Shape::scalar, Origin::computed, "rad",
                "Pitch relative to the local north-east-down frame");
        add_var("body.roll", Shape::scalar, Origin::computed, "rad",
                "Roll relative to the local north-east-down frame");
        const char* attitude_names[][2] = {
            {"body.lvlh_yaw", "Yaw relative to the local orbit frame (3-2-1 Euler angles)"},
            {"body.lvlh_pitch", "Pitch relative to the local orbit frame"},
            {"body.lvlh_roll", "Roll relative to the local orbit frame"},
            {"body.inertial_yaw", "Yaw relative to the inertial frame (3-2-1 Euler angles)"},
            {"body.inertial_pitch", "Pitch relative to the inertial frame"},
            {"body.inertial_roll", "Roll relative to the inertial frame"}};
        for (const auto& an : attitude_names) {
            const int id = add_var(an[0], Shape::scalar, Origin::computed, "rad", an[1]);
            if (flat && std::string_view(an[0]).find("lvlh") != std::string_view::npos) {
                unavailable_[id] = "a flat Earth has no orbits, so no local orbit frame";
            }
        }
        add_var("state.attitude", Shape::quat, Origin::stored, "",
                "Attitude quaternion q_int_body: maps body components to the integration frame");
        add_var("state.angular_velocity", Shape::vec3, Origin::stored, "rad/s",
                "Angular velocity relative to inertial space, body frame");
        add_var("motion.attitude_rate", Shape::quat, Origin::computed, "1/s",
                "Time derivative of the attitude quaternion");
        add_var("motion.angular_acceleration", Shape::vec3, Origin::computed, "rad/s^2",
                "Angular acceleration relative to inertial space, body frame");
        add_var("motion.moment", Shape::vec3, Origin::computed, "N m",
                "Total moment about the centre of mass, body frame");
        add_var("motion.variable_mass_force", Shape::vec3, Origin::computed, "N",
                "Force of the changing mass (the Coriolis force of the flow inside the vehicle), "
                "integration frame; zero without a nozzle or outside six degrees of freedom");
        add_var("motion.variable_mass_moment", Shape::vec3, Origin::computed, "N m",
                "Moment of the changing mass (jet damping, the changing inertia, the moving "
                "centre of mass), body frame");
        add_var("launch.position_fixed", Shape::vec3, Origin::stored, "m",
                "Launch point, body-fixed frame: the starting position unless "
                "initial_state.launch gives another");
        add_var("launch.direction_fixed", Shape::vec3, Origin::stored, "",
                "Launch direction, body-fixed frame (straight up if not given)");
        add_var("launch.azimuth", Shape::scalar, Origin::stored, "rad",
                "Direction of the line that launch.downrange and launch.crossrange are measured "
                "along, at the launch point, clockwise from north: the starting attitude's "
                "azimuth unless initial_state.launch gives another");
        const int pitch_cmd =
            add_var("motion.pitch_command", Shape::scalar, Origin::defined, "rad",
                    "Commanded pitch above the local horizon (attitude \"command\")");
        const int yaw_cmd = add_var("motion.yaw_command", Shape::scalar, Origin::defined, "rad",
                                    "Commanded yaw, clockwise from north (attitude \"command\")");
        notes_[pitch_cmd] = {VariableNote::Kind::motion, "motion", "pitch"};
        notes_[yaw_cmd] = {VariableNote::Kind::motion, "motion", "yaw"};
        const char* orbit_names[][3] = {
            {"orbit.semi_major_axis", "m",
             "Semi-major axis of the osculating orbit (negative when hyperbolic)"},
            {"orbit.eccentricity", "", "Eccentricity of the osculating orbit"},
            {"orbit.inclination", "rad",
             "Inclination to the central body's equator (perpendicular to its rotation axis)"},
            {"orbit.periapsis_altitude", "m", "Periapsis radius minus the equatorial radius"},
            {"orbit.apoapsis_altitude", "m",
             "Apoapsis radius minus the equatorial radius (infinite when not bound)"},
            {"orbit.specific_energy", "J/kg", "Orbital energy per unit mass"},
            {"orbit.inertial_speed", "m/s", "Speed relative to inertial space"}};
        for (const auto& o : orbit_names) {
            const int id = add_var(o[0], Shape::scalar, Origin::computed, o[1], o[2]);
            if (flat) {
                unavailable_[id] = "a flat Earth has no orbits";
            }
        }
        add_var("launch.slant_range", Shape::scalar, Origin::computed, "m",
                "Straight distance from the launch point");
        add_var("launch.ground_range", Shape::scalar, Origin::computed, "m",
                "Distance from the launch point to the point under the vehicle, along the "
                "shortest path on the central body's ellipsoid (over a flat Earth, the "
                "horizontal distance)");
        add_var("launch.downrange", Shape::scalar, Origin::computed, "m",
                "Distance along the line that leaves the launch point at launch.azimuth (a "
                "geodesic of the ellipsoid) to the point of it nearest the point under the "
                "vehicle; negative behind the launch point");
        add_var("launch.crossrange", Shape::scalar, Origin::computed, "m",
                "Distance of the point under the vehicle from the line that leaves the launch "
                "point at launch.azimuth; positive to the right of it");
    }

    void collect_models() {
        std::map<std::string, std::size_t> index;
        for (std::size_t p = 0; p < cfg_.phases.size(); ++p) {
            const ResolvedPhase& phase = cfg_.phases[p];
            if (!phase.settings.contains("models")) {
                continue;
            }
            const json& models = phase.settings.at("models");
            const std::string where = phase_where(p) + "models";
            if (!models.is_object()) {
                throw ConfigError(where, "expected an object of named models");
            }
            for (const auto& item : models.items()) {
                const std::string mwhere = where + "." + item.key();
                const json& mc = item.value();
                if (!mc.is_object()) {
                    throw ConfigError(mwhere, "expected an object with a \"type\"");
                }
                if (!mc.contains("type")) {
                    throw ConfigError(mwhere, "the model needs a \"type\". Available types: " +
                                                  join(registry_->types()));
                }
                const std::string type_name = get_string(mc.at("type"), mwhere + ".type");
                const ModelType* type = registry_->find(type_name);
                if (type == nullptr) {
                    throw ConfigError(mwhere + ".type",
                                      "unknown model type '" + type_name + "'." +
                                          did_you_mean(type_name, registry_->types()) +
                                          " Available types: " + join(registry_->types()));
                }
                auto it = index.find(item.key());
                if (it == index.end()) {
                    check_model_name(item.key(), *type, mwhere);
                    type->check(m_->frames, mwhere);
                    ModelInfo info;
                    info.name = item.key();
                    info.type = type;
                    info.params = type->parameters(m_->frames);
                    info.options = type->options();
                    info.outputs = type->outputs();
                    info.config.assign(cfg_.phases.size(), json());
                    if (type->role() == ModelRole::atmosphere) {
                        has_atmosphere_ = true;
                    }
                    if (type->role() == ModelRole::wind) {
                        has_wind_ = true;
                    }
                    it = index.emplace(item.key(), models_.size()).first;
                    models_.push_back(std::move(info));
                } else if (models_[it->second].type != type) {
                    throw ConfigError(mwhere + ".type",
                                      "model '" + item.key() + "' has type '" +
                                          models_[it->second].type->type() +
                                          "' elsewhere; a model cannot change type between phases");
                }
                ModelInfo& info = models_[it->second];
                std::vector<std::string_view> allowed{"type", "active"};
                for (const auto& ps : info.params) {
                    allowed.push_back(ps.name);
                }
                for (const auto& os : info.options) {
                    allowed.push_back(os.name);
                }
                check_keys_list(mc, allowed, mwhere);
                if (mc.contains("active") && !mc.at("active").is_boolean()) {
                    throw ConfigError(mwhere + ".active", "expected true or false");
                }
                if (std::all_of(info.config.begin(), info.config.end(),
                                [](const json& c) { return c.is_null(); })) {
                    info.states =
                        info.type->states(model_options(info.options, mc, mwhere), mwhere);
                }
                info.config[p] = mc;
            }
        }
    }

    void collect_controllers() {
        std::map<std::string, std::size_t> index;
        for (std::size_t p = 0; p < cfg_.phases.size(); ++p) {
            const json& s = cfg_.phases[p].settings;
            if (!s.contains("controllers") || s.at("controllers").is_null()) {
                continue;
            }
            const json& all = s.at("controllers");
            const std::string where = phase_where(p) + "controllers";
            if (!all.is_object()) {
                throw ConfigError(where, "expected an object of named controllers");
            }
            for (const auto& item : all.items()) {
                const std::string cw = where + "." + item.key();
                const json& cc = item.value();
                if (!cc.is_object()) {
                    throw ConfigError(cw,
                                      "expected an object with \"type\", \"lua\" or \"callback\", "
                                      "and \"rate\" or \"period\"");
                }
                const int forms = static_cast<int>(cc.contains("type")) +
                                  static_cast<int>(cc.contains("lua")) +
                                  static_cast<int>(cc.contains("callback"));
                if (forms != 1) {
                    throw ConfigError(
                        cw, "give exactly one of \"type\" (a controller type such as "
                            "\"pid\"), \"lua\" (a Lua function) or \"callback\" (a function "
                            "of the host program)");
                }
                ControllerInfo::Form form = cc.contains("type")  ? ControllerInfo::Form::type
                                            : cc.contains("lua") ? ControllerInfo::Form::lua
                                                                 : ControllerInfo::Form::callback;
                const ControllerType* type = nullptr;
                if (form == ControllerInfo::Form::type) {
                    const std::string type_name = get_string(cc.at("type"), cw + ".type");
                    type = registry_->find_controller(type_name);
                    if (type == nullptr) {
                        const auto types = registry_->controller_types();
                        throw ConfigError(cw + ".type", "unknown controller type '" + type_name +
                                                            "'." + did_you_mean(type_name, types) +
                                                            " Available types: " + join(types));
                    }
                }
                auto it = index.find(item.key());
                if (it == index.end()) {
                    check_controller_name(item.key(), cw);
                    ControllerInfo info;
                    info.name = item.key();
                    info.form = form;
                    info.type = type;
                    if (type != nullptr) {
                        info.params = type->parameters();
                        info.options = type->options();
                        info.memory = type->memory();
                    }
                    info.config.assign(cfg_.phases.size(), json());
                    it = index.emplace(item.key(), controllers_.size()).first;
                    controllers_.push_back(std::move(info));
                } else if (controllers_[it->second].form != form ||
                           controllers_[it->second].type != type) {
                    throw ConfigError(
                        cw, "controller '" + item.key() +
                                "' is of another kind elsewhere; a controller cannot change "
                                "its type between phases");
                }
                ControllerInfo& info = controllers_[it->second];
                std::vector<std::string_view> allowed{"type", "lua",    "callback",
                                                      "rate", "period", "active"};
                for (const auto& ps : info.params) {
                    allowed.push_back(ps.name);
                }
                for (const auto& os : info.options) {
                    allowed.push_back(os.name);
                }
                check_keys_list(cc, allowed, cw);
                if (cc.contains("active") && !cc.at("active").is_boolean()) {
                    throw ConfigError(cw + ".active", "expected true or false");
                }
                info.config[p] = cc;
            }
        }
        for (const ControllerInfo& c : controllers_) {
            m_->controller_names.push_back(c.name);
        }
    }

    void check_controller_name(const std::string& name, const std::string& where) const {
        if (name.find('.') != std::string::npos) {
            throw ConfigError(where, "a controller name cannot contain a dot");
        }
        for (std::string_view r : reserved_prefixes) {
            if (name == r) {
                throw ConfigError(where,
                                  "\"" + name + "\" is reserved and cannot name a controller");
            }
        }
        for (const ModelInfo& mi : models_) {
            if (mi.name == name) {
                throw ConfigError(where, "there is already a model named '" + name + "'");
            }
        }
    }

    /// The options of a model in one phase, with defaults filled in.
    static json model_options(const std::vector<OptionSpec>& specs, const json& mc,
                              const std::string& mw) {
        json options = json::object();
        for (const OptionSpec& os : specs) {
            if (mc.contains(os.name)) {
                const json& value = mc.at(os.name);
                if (!os.choices.empty()) {
                    const std::string text = value.is_string() ? value.get<std::string>() : "";
                    if (std::find(os.choices.begin(), os.choices.end(), text) == os.choices.end()) {
                        throw ConfigError(mw + "." + os.name,
                                          "expected one of: " + join(os.choices) + "." +
                                              did_you_mean(text, os.choices));
                    }
                }
                options[os.name] = value;
            } else if (os.required) {
                throw ConfigError(mw,
                                  "needs \"" + os.name + "\": " + os.description +
                                      (os.choices.empty() ? "" : " (" + join(os.choices) + ")"));
            } else {
                options[os.name] = os.default_value;
            }
        }
        return options;
    }

    static bool is_6dof(const json& motion) {
        if (motion.is_string()) {
            return motion.get<std::string>() == "6dof";
        }
        return motion.is_object() && motion.contains("type") && motion.at("type") == "6dof";
    }

    void check_model_name(const std::string& name, const ModelType& type,
                          const std::string& where) {
        if (type.role() == ModelRole::gravity && name != "gravity") {
            throw ConfigError(where, "a gravity model must be named \"gravity\"");
        }
        if (type.role() == ModelRole::atmosphere && name != "atmosphere") {
            throw ConfigError(where, "an atmosphere model must be named \"atmosphere\"");
        }
        if (type.role() == ModelRole::wind && name != "wind") {
            throw ConfigError(where, "a wind model must be named \"wind\"");
        }
        if (type.role() == ModelRole::magnetic && name != "magnetic") {
            throw ConfigError(where, "a magnetic field model must be named \"magnetic\"");
        }
        if (type.role() == ModelRole::force || type.role() == ModelRole::other ||
            type.role() == ModelRole::perturbation || type.role() == ModelRole::gust) {
            if (name.find('.') != std::string::npos) {
                throw ConfigError(where, "a model name cannot contain a dot");
            }
            for (std::string_view r : reserved_prefixes) {
                if (name == r) {
                    throw ConfigError(where, "\"" + name + "\" is reserved and cannot name a " +
                                                 std::string(to_string(type.role())) + " model");
                }
            }
        }
    }

    void collect_user_variables() {
        const char* vehicle_keys[] = {"mass", "reference_area", "reference_length",
                                      "center_of_mass", "inertia"};
        for (const ResolvedPhase& ph : cfg_.phases) {
            if (ph.settings.contains("motion") && is_6dof(ph.settings.at("motion"))) {
                has_6dof_ = true;
            }
        }
        std::map<std::string, std::size_t> index;
        auto get = [&](const std::string& name, const std::string& key,
                       const std::string& section) -> UserVariable& {
            auto it = index.find(name);
            if (it == index.end()) {
                UserVariable u;
                u.name = name;
                u.key = key;
                u.section = section;
                u.definition.assign(cfg_.phases.size(), json());
                if (section == "vehicle") {
                    u.shape = vehicle_shape(key);
                }
                it = index.emplace(name, user_vars_.size()).first;
                user_vars_.push_back(std::move(u));
            }
            return user_vars_[it->second];
        };
        for (const ResolvedPhase& ph : cfg_.phases) {
            if (ph.settings.contains("vehicle") && ph.settings.at("vehicle").is_object() &&
                ph.settings.at("vehicle").contains("parts")) {
                has_parts_ = true;
            }
        }
        // Vehicle properties always exist, so that a missing one gives a clear message. With
        // parts, the mass, centre of mass and inertia follow from them instead.
        for (const char* k : vehicle_keys) {
            const std::string key = k;
            if (!has_parts_ || key == "reference_area" || key == "reference_length") {
                get("vehicle." + key, key, "vehicle");
            }
        }
        for (std::size_t p = 0; p < cfg_.phases.size(); ++p) {
            const json& s = cfg_.phases[p].settings;
            if (s.contains("vehicle")) {
                const json& veh = s.at("vehicle");
                const std::string where = phase_where(p) + "vehicle";
                if (!veh.is_object()) {
                    throw ConfigError(where, "expected an object");
                }
                check_keys(veh,
                           {"mass", "reference_area", "reference_length", "center_of_mass",
                            "inertia", "parts", "rotors"},
                           where);
                for (const auto& item : veh.items()) {
                    if (item.key() == "parts") {
                        collect_parts(p, item.value(), where + ".parts", get);
                        continue;
                    }
                    if (item.key() == "rotors") {
                        collect_rotors(p, item.value(), where + ".rotors", get);
                        continue;
                    }
                    if (has_parts_ && (item.key() == "mass" || item.key() == "center_of_mass" ||
                                       item.key() == "inertia")) {
                        throw ConfigError(where + "." + item.key(),
                                          "the vehicle has \"parts\", so its mass, centre of mass "
                                          "and inertia follow from them; give them for each part "
                                          "instead");
                    }
                    get("vehicle." + item.key(), item.key(), "vehicle").definition[p] =
                        item.value();
                }
            }
            if (has_parts_ && !(s.contains("vehicle") && s.at("vehicle").contains("parts"))) {
                throw ConfigError(phase_where(p) + "vehicle",
                                  "the vehicle has \"parts\" in other phases but none here; "
                                  "every phase needs at least one part");
            }
            if (s.contains("variables")) {
                const json& vars = s.at("variables");
                const std::string where = phase_where(p) + "variables";
                if (!vars.is_object()) {
                    throw ConfigError(where, "expected an object of named variables");
                }
                for (const auto& item : vars.items()) {
                    const std::string seg = first_segment(item.key());
                    for (std::string_view r : reserved_prefixes) {
                        if (seg == r) {
                            throw ConfigError(where + "." + item.key(),
                                              "names beginning with \"" + seg +
                                                  "\" are reserved for built-in variables");
                        }
                    }
                    for (const ModelInfo& mi : models_) {
                        if (seg == mi.name) {
                            throw ConfigError(where + "." + item.key(),
                                              "names beginning with \"" + seg +
                                                  ".\" belong to model '" + seg + "'");
                        }
                    }
                    for (const ControllerInfo& ci : controllers_) {
                        if (seg == ci.name) {
                            throw ConfigError(where + "." + item.key(),
                                              "names beginning with \"" + seg +
                                                  ".\" belong to controller '" + seg + "'");
                        }
                    }
                    get(item.key(), item.key(), "variables").definition[p] = item.value();
                }
            }
        }
        for (const RotorInfo& r : rotors_) {
            for (const PartInfo& pi : parts_) {
                if (pi.name == r.name) {
                    throw ConfigError("vehicle.rotors." + r.name,
                                      "a part has the same name; a rotor needs a name of its own");
                }
            }
        }
        // Kind and shape must agree across phases.
        for (UserVariable& u : user_vars_) {
            bool first = true;
            for (std::size_t p = 0; p < cfg_.phases.size(); ++p) {
                const json& d = u.definition[p];
                if (d.is_null()) {
                    continue;
                }
                const std::string where = phase_where(p) + u.section + "." + u.key;
                const bool stored = is_stored_form(d);
                Shape shape = Shape::scalar;
                // A value with a unit holds its list in "value".
                const json& written = stored ? d.at("initial") : d;
                const json& given = has_unit(written) ? written.at("value") : written;
                if (stored) {
                    check_keys(d, {"initial", "rate", "unit"}, where);
                    shape = given.is_array() ? Shape::vec3 : Shape::scalar;
                } else if (given.is_array()) {
                    shape = Shape::vec3;
                }
                if (u.section == "vehicle") {
                    const Shape fixed = vehicle_shape(u.key);
                    if (fixed != Shape::scalar) {
                        if (stored) {
                            throw ConfigError(where, "'" + u.name + "' cannot be stored");
                        }
                        const std::size_t n = given.is_array() ? given.size() : 0;
                        const bool ok = fixed == Shape::vec3 ? n == 3 : (n == 3 || n == 9);
                        if (!ok) {
                            throw ConfigError(where,
                                              fixed == Shape::vec3
                                                  ? "expected a list of three values"
                                                  : "expected the three principal moments of "
                                                    "inertia, or all nine elements of the "
                                                    "inertia tensor, row by row");
                        }
                    } else if (shape != Shape::scalar) {
                        throw ConfigError(where, "expected a single value, not a list");
                    }
                    shape = fixed;
                } else if (shape == Shape::vec3 && given.size() != 3) {
                    throw ConfigError(where, "a vector needs exactly three values");
                }
                const std::string declared =
                    stored && d.contains("unit") ? get_string(d.at("unit"), where + ".unit") : "";
                if (first) {
                    u.stored = stored;
                    u.shape = shape;
                    if (stored) {
                        u.initial = d.at("initial");
                        u.unit = declared;
                    }
                    first = false;
                } else {
                    if (stored && declared != u.unit) {
                        throw ConfigError(where + ".unit", "the unit of '" + u.name +
                                                               "' differs between phases");
                    }
                    if (stored != u.stored) {
                        throw ConfigError(
                            where,
                            "'" + u.name + "' is " + (u.stored ? "stored" : "defined") +
                                " in another phase; a variable is either stored ({\"initial\": "
                                "...}) or defined in every phase");
                    }
                    if (shape != u.shape) {
                        throw ConfigError(where, "'" + u.name +
                                                     "' has a different shape in another phase");
                    }
                    if (stored && d.at("initial") != u.initial) {
                        throw ConfigError(where + ".initial",
                                          "the initial value of '" + u.name +
                                              "' differs between phases; it applies only at the "
                                              "start. Change a stored value with a one-time "
                                              "assignment instead.");
                    }
                }
                if (stored && d.contains("rate")) {
                    u.integrated = true;
                }
            }
        }
        // Stored variables that the host gives at every moment instead.
        for (std::size_t i = 0; i < external_inputs_.size(); ++i) {
            const std::string& name = external_inputs_[i];
            auto u = std::find_if(user_vars_.begin(), user_vars_.end(),
                                  [&](const UserVariable& v) { return v.name == name; });
            if (u == user_vars_.end() || u->section != "variables" || !u->stored ||
                u->integrated) {
                throw ConfigError("variables", "'" + name +
                                                   "' should be given at every moment by the host "
                                                   "(a group's continuous link), so it must be a "
                                                   "stored variable ({\"initial\": ...}) that is "
                                                   "not integrated");
            }
            u->stored = false;
            for (json& d : u->definition) {
                if (!d.is_null()) {
                    d = json{{"external_input", static_cast<int>(i)}};
                }
            }
        }
    }

    /// Reads vehicle.parts of one phase: the parts' masses (and, for parts without a shape,
    /// their centres of mass and inertias) become variables of the vehicle.
    template <class Get>
    void collect_parts(std::size_t p, const json& parts, const std::string& where, Get& get) {
        using PS = detail::PartSpec::Shape;
        if (!parts.is_object() || parts.empty()) {
            throw ConfigError(where, "expected an object of named parts, such as {\"structure\": "
                                     "{\"mass\": 12, \"center_of_mass\": [-0.8, 0, 0], "
                                     "\"inertia\": [0.05, 4, 4]}}");
        }
        static const std::array<std::string_view, 9> reserved{
            "mass",           "center_of_mass", "inertia",      "reference_area",
            "reference_length", "parts",        "mass_rate",    "center_of_mass_rate",
            "inertia_rate"};
        for (const auto& item : parts.items()) {
            const std::string& name = item.key();
            const std::string w = where + "." + name;
            if (name.empty() || name.find('.') != std::string::npos ||
                std::find(reserved.begin(), reserved.end(), name) != reserved.end()) {
                throw ConfigError(w, "a part needs a name without dots that is not one of the "
                                     "vehicle's own properties");
            }
            const json& spec = item.value();
            if (!spec.is_object()) {
                throw ConfigError(w, "expected an object with the part's \"mass\"");
            }
            const std::string shape_name =
                spec.contains("shape") ? get_string(spec.at("shape"), w + ".shape") : "";
            PS shape = PS::general;
            if (shape_name == "cylinder") {
                shape = PS::cylinder;
                check_keys(spec, {"mass", "shape", "radius", "length", "position", "axis"}, w);
            } else if (shape_name == "hollow_cylinder") {
                shape = PS::hollow_cylinder;
                check_keys(spec,
                           {"mass", "shape", "radius", "length", "density", "position", "axis"},
                           w);
            } else if (shape_name == "tank") {
                shape = PS::tank;
                check_keys(spec,
                           {"mass", "shape", "radius", "length", "density", "position", "axis"},
                           w);
            } else if (shape_name.empty()) {
                check_keys(spec, {"mass", "shape", "center_of_mass", "inertia"}, w);
            } else {
                throw ConfigError(w + ".shape", "unknown shape \"" + shape_name +
                                                    "\"; available: \"cylinder\", "
                                                    "\"hollow_cylinder\", \"tank\"." +
                                                    did_you_mean(shape_name,
                                                                 {"cylinder", "hollow_cylinder",
                                                                  "tank"}));
            }
            if (!spec.contains("mass")) {
                throw ConfigError(w, "a part needs its \"mass\": a number, an expression, or "
                                     "{\"initial\": ..., \"rate\": ...} for propellant that is "
                                     "used up");
            }
            json rest = spec;
            rest.erase("mass");
            auto found = std::find_if(parts_.begin(), parts_.end(),
                                      [&](const PartInfo& pi) { return pi.name == name; });
            if (found == parts_.end()) {
                PartInfo pi;
                pi.name = name;
                pi.shape = shape;
                pi.spec = rest;
                pi.present.assign(cfg_.phases.size(), false);
                parts_.push_back(pi);
                found = parts_.end() - 1;
                if (shape != PS::general) {
                    parse_shape(name, shape, rest, w); // checks the numbers once
                }
            } else if (found->spec != rest) {
                throw ConfigError(w, "part '" + name +
                                         "' differs from the same part in another phase; only "
                                         "its mass can change between phases");
            }
            found->present[p] = true;
            const std::string base = "vehicle." + name;
            get(base + ".mass", "parts." + name + ".mass", "vehicle").definition[p] =
                spec.at("mass");
            if (shape == PS::general) {
                if (!spec.contains("center_of_mass")) {
                    throw ConfigError(w, "a part without a \"shape\" needs its "
                                         "\"center_of_mass\" (and its \"inertia\" about it, "
                                         "unless it is a point mass)");
                }
                get(base + ".center_of_mass", "parts." + name + ".center_of_mass", "vehicle")
                    .definition[p] = spec.at("center_of_mass");
                get(base + ".inertia", "parts." + name + ".inertia", "vehicle").definition[p] =
                    spec.contains("inertia") ? spec.at("inertia") : json::array({0.0, 0.0, 0.0});
            }
        }
    }

    /// Reads vehicle.rotors of one phase: each rotor's spin axis, polar inertia and speed
    /// become variables of the vehicle.
    template <class Get>
    void collect_rotors(std::size_t p, const json& rotors, const std::string& where, Get& get) {
        if (!rotors.is_object() || rotors.empty()) {
            throw ConfigError(where, "expected an object of named rotors, such as {\"propeller\": "
                                     "{\"axis\": [1, 0, 0], \"inertia\": 1.6, \"speed\": "
                                     "\"engine.speed\"}}");
        }
        static const std::array<std::string_view, 12> reserved{
            "mass",           "center_of_mass",      "inertia",         "reference_area",
            "reference_length", "parts",             "rotors",          "mass_rate",
            "center_of_mass_rate", "inertia_rate",   "rotor_angular_momentum",
            "rotor_angular_momentum_rate"};
        for (const auto& item : rotors.items()) {
            const std::string& name = item.key();
            const std::string w = where + "." + name;
            if (name.empty() || name.find('.') != std::string::npos ||
                std::find(reserved.begin(), reserved.end(), name) != reserved.end()) {
                throw ConfigError(w, "a rotor needs a name without dots that is not one of the "
                                     "vehicle's own properties");
            }
            const json& spec = item.value();
            if (!spec.is_object()) {
                throw ConfigError(w, "expected an object with the rotor's \"axis\", "
                                     "\"inertia\" and \"speed\"");
            }
            check_keys(spec, {"axis", "inertia", "speed", "diameter", "position"}, w);
            for (const char* key : {"axis", "inertia", "speed"}) {
                if (!spec.contains(key)) {
                    throw ConfigError(w, std::string("a rotor needs its \"") + key +
                                             "\": its spin axis (body frame), its moment of "
                                             "inertia about that axis and its speed of rotation "
                                             "relative to the body (positive by the right-hand "
                                             "rule about the axis)");
                }
            }
            auto found = std::find_if(rotors_.begin(), rotors_.end(),
                                      [&](const RotorInfo& r) { return r.name == name; });
            if (found == rotors_.end()) {
                rotors_.push_back({name, std::vector<bool>(cfg_.phases.size(), false),
                                   spec.contains("diameter"), spec.contains("position")});
                found = rotors_.end() - 1;
            } else if (found->diameter != spec.contains("diameter") ||
                       found->position != spec.contains("position")) {
                throw ConfigError(w, "rotor '" + name + "' has a \"diameter\" or a \"position\" "
                                     "in another phase but not here, or the other way round");
            }
            found->present[p] = true;
            for (const char* key : {"axis", "inertia", "speed", "diameter", "position"}) {
                if (spec.contains(key)) {
                    get("vehicle." + name + "." + key, "rotors." + name + "." + key, "vehicle")
                        .definition[p] = spec.at(key);
                }
            }
        }
    }

    /// The numbers of a shaped part.
    detail::PartSpec parse_shape(const std::string& name, detail::PartSpec::Shape shape,
                                 const json& spec, const std::string& w) const {
        using PS = detail::PartSpec::Shape;
        detail::PartSpec part;
        part.name = name;
        part.shape = shape;
        auto number = [&](const char* key, bool required) {
            if (!spec.contains(key)) {
                if (required) {
                    throw ConfigError(w, std::string("a ") +
                                             (shape == PS::tank ? "tank" : "cylinder") +
                                             " needs its \"" + key + "\"");
                }
                return 0.0;
            }
            const double x = number_in(spec.at(key), std::string_view(key) == "density" ? "kg/m^3" : "m",
                                       w + "." + key);
            if (!(x > 0.0) || !std::isfinite(x)) {
                throw ConfigError(w + "." + key, "expected a positive number");
            }
            return x;
        };
        auto triple = [&](const char* key, const Vec3& fallback) {
            if (!spec.contains(key)) {
                return fallback;
            }
            const std::string kw = w + "." + key;
            const json a = without_unit(spec.at(key), "m", kw);
            if (!a.is_array() || a.size() != 3) {
                throw ConfigError(kw, "expected three numbers");
            }
            return Vec3{number_in(a[0], "m", index_path(kw, 0)),
                        number_in(a[1], "m", index_path(kw, 1)),
                        number_in(a[2], "m", index_path(kw, 2))};
        };
        part.radius = number("radius", true);
        part.length = number("length", shape != PS::tank);
        part.density = number("density", shape != PS::cylinder);
        if (!spec.contains("position")) {
            throw ConfigError(w, shape == PS::tank
                                     ? "a tank needs its \"position\": the centre of the end its "
                                       "liquid settles at, body frame"
                                     : "a cylinder needs its \"position\": its centre, body frame");
        }
        part.position = triple("position", Vec3{});
        const Vec3 axis = triple("axis", Vec3{1.0, 0.0, 0.0});
        if (norm(axis) == 0.0) {
            throw ConfigError(w + ".axis", "the axis cannot be zero");
        }
        part.axis = normalized(axis);
        return part;
    }

    void register_variables() {
        for (const ModelInfo& mi : models_) {
            const std::string where = "models." + mi.name;
            for (const OutputSpec& o : mi.outputs) {
                const int id = add_var(mi.name + "." + o.name, o.shape, Origin::computed, o.unit,
                                       o.description, where);
                notes_[id] = {VariableNote::Kind::model_output, mi.name, o.name};
            }
            for (const ParamSpec& ps : mi.params) {
                const int id = add_var(mi.name + "." + ps.name, ps.shape, Origin::defined, ps.unit,
                                       ps.description, where);
                notes_[id] = {VariableNote::Kind::model_param, mi.name, ps.name};
            }
            for (const StateSpec& st : mi.states) {
                const int id = add_var(mi.name + "." + st.name, Shape::scalar, Origin::stored,
                                       st.unit, st.description, where);
                notes_[id] = {VariableNote::Kind::model_output, mi.name, st.name};
                m_->initial_values.emplace_back(m_->vars[id].offset, st.initial);
            }
        }
        for (const ControllerInfo& ci : controllers_) {
            const std::string where = "controllers." + ci.name;
            for (const ParamSpec& ps : ci.params) {
                const int id = add_var(ci.name + "." + ps.name, ps.shape, Origin::defined, ps.unit,
                                       ps.description, where);
                notes_[id] = {VariableNote::Kind::model_param, ci.name, ps.name};
            }
            for (const MemorySpec& ms : ci.memory) {
                const int id = add_var(ci.name + "." + ms.name, ms.shape, Origin::stored,
                                       ms.unit, ms.description, where);
                notes_[id] = {VariableNote::Kind::model_output, ci.name, ms.name};
                for (int k = 0; k < size_of(ms.shape); ++k) {
                    m_->initial_values.emplace_back(m_->vars[id].offset + k, ms.initial);
                }
            }
        }
        const int vel = add_var("aero.velocity", Shape::vec3, Origin::computed, "m/s",
                                "Air-relative velocity, integration frame");
        const int speed =
            add_var("aero.airspeed", Shape::scalar, Origin::computed, "m/s", "Airspeed");
        const int mach = add_var("aero.mach", Shape::scalar, Origin::computed, "", "Mach number");
        const int q = add_var("aero.dynamic_pressure", Shape::scalar, Origin::computed, "Pa",
                              "Dynamic pressure");
        const int vb = add_var("aero.velocity_body", Shape::vec3, Origin::computed, "m/s",
                               "Air-relative velocity, body frame");
        const int alpha = add_var("aero.alpha", Shape::scalar, Origin::computed, "rad",
                                  "Angle of attack, atan2(w, u)");
        const int beta = add_var("aero.beta", Shape::scalar, Origin::computed, "rad",
                                 "Sideslip angle, asin(v / V)");
        const int total = add_var("aero.alpha_total", Shape::scalar, Origin::computed, "rad",
                                  "Total angle of attack");
        const int roll = add_var("aero.roll_angle", Shape::scalar, Origin::computed, "rad",
                                 "Aerodynamic roll angle, atan2(v, w)");
        const int eas = add_var("aero.equivalent_airspeed", Shape::scalar, Origin::computed, "m/s",
                                "Equivalent airspeed, V sqrt(rho / rho0)");
        const int cas = add_var("aero.calibrated_airspeed", Shape::scalar, Origin::computed, "m/s",
                                "Calibrated airspeed, from the impact pressure");
        const int speed_rate =
            add_var("aero.airspeed_rate", Shape::scalar, Origin::computed, "m/s^2",
                    "Rate of change of the airspeed (six degrees of freedom)");
        const int alpha_rate = add_var("aero.alpha_rate", Shape::scalar, Origin::computed, "rad/s",
                                       "Rate of change of the angle of attack (six degrees of "
                                       "freedom)");
        const int beta_rate = add_var("aero.beta_rate", Shape::scalar, Origin::computed, "rad/s",
                                      "Rate of change of the sideslip angle (six degrees of "
                                      "freedom)");
        const int air_rates =
            add_var("aero.angular_velocity", Shape::vec3, Origin::computed, "rad/s",
                    "Angular velocity relative to the air: relative to the central body, less "
                    "the rotation of the air in turbulence; body frame");
        const int vb_rate =
            add_var("aero.velocity_body_rate", Shape::vec3, Origin::computed, "m/s^2",
                    "Rate of change of the body-frame components of aero.velocity_body (six "
                    "degrees of freedom)");
        const int air_accel =
            add_var("aero.angular_acceleration", Shape::vec3, Origin::computed, "rad/s^2",
                    "Rate of change of the body-frame components of aero.angular_velocity, with "
                    "the air's rotation in turbulence held (six degrees of freedom)");
        if (!has_atmosphere_) {
            const std::string reason =
                "the aero.* variables need an atmosphere model; add one under "
                "\"models\", such as \"atmosphere\": {\"type\": \"us1976\"}";
            for (int id : {vel, speed, mach, q, vb, alpha, beta, total, roll, eas, cas, speed_rate,
                           alpha_rate, beta_rate, air_rates, vb_rate, air_accel}) {
                unavailable_[id] = reason;
            }
        } else {
            const std::string reason =
                "the rates of the airspeed and the aerodynamic angles need the body's rotation, "
                "which only six-degree-of-freedom phases integrate (\"motion\": \"6dof\")";
            for (int id : {speed_rate, alpha_rate, beta_rate, vb_rate, air_accel}) {
                unavailable_[id] = reason;
            }
        }
        for (UserVariable& u : user_vars_) {
            const VariableNote::Kind kind =
                u.section == "vehicle" ? VariableNote::Kind::vehicle : VariableNote::Kind::user;
            const bool rotor = u.key.starts_with("rotors.");
            const std::string unit = rotor && ends_with_key(u.key, "speed") ? "rad/s"
                                     : rotor && ends_with_key(u.key, "axis") ? ""
                                     : rotor && (ends_with_key(u.key, "diameter") ||
                                                 ends_with_key(u.key, "position"))
                                         ? "m"
                                     : ends_with_key(u.key, "mass")             ? "kg"
                                     : u.key == "reference_area"                ? "m^2"
                                     : u.key == "reference_length"              ? "m"
                                     : ends_with_key(u.key, "center_of_mass") ? "m"
                                     : ends_with_key(u.key, "inertia")        ? "kg m^2"
                                                                                : "";
            // Parameters and inputs of a vehicle file carry their units and descriptions.
            std::string user_unit = u.section == "vehicle" ? unit : u.unit;
            std::string description;
            if (cfg_.vehicle && u.section == "variables") {
                for (const VehicleInterface::Parameter& vp : cfg_.vehicle->parameters) {
                    if (vp.name == u.name) {
                        user_unit = vp.unit;
                        description = vp.description;
                    }
                }
                for (const VehicleInterface::Input& vi : cfg_.vehicle->inputs) {
                    if (vi.name == u.name) {
                        user_unit = vi.unit;
                        description = vi.description;
                    }
                }
            }
            const std::string initial_where = u.section + "." + u.key + ".initial";
            if (u.stored && !u.unit.empty() && user_unit != u.unit) {
                throw ConfigError(u.section + "." + u.key + ".unit",
                                  "the vehicle file gives the unit of '" + u.name + "': " +
                                      user_unit);
            }
            // A variable without a unit, given as a value with a unit, has the SI unit of
            // the value's: {"value": 35000, "unit": "ft"} makes a variable in metres.
            const json* first_given = u.stored ? &u.initial : nullptr;
            for (const json& def : u.definition) {
                if (first_given == nullptr && !def.is_null()) {
                    first_given = &def;
                }
            }
            if (user_unit.empty() && first_given != nullptr && has_unit(*first_given)) {
                const std::string given = get_string(first_given->at("unit"), initial_where + ".unit");
                const auto parsed = parse_unit(given);
                if (!parsed) {
                    throw ConfigError(initial_where + ".unit",
                                      "'" + given + "' is not a unit Flukt knows");
                }
                user_unit = si_unit(*parsed);
            }
            const int id = add_var(u.name, u.shape, u.stored ? Origin::stored : Origin::defined,
                                   user_unit, description, u.section + "." + u.key);
            notes_[id] = {kind, u.section, u.key};
            if (u.integrated) {
                const int rid = add_var(u.name + ".rate", u.shape, Origin::defined, "",
                                        "Rate of change of " + u.name, u.section + "." + u.key);
                notes_[rid] = {kind, u.section, u.key + ".rate"};
            }
            if (u.stored) {
                const VariableInfo& info = m_->vars[id];
                const json initial =
                    without_unit(u.initial, user_unit, initial_where, "'" + u.name + "'");
                if (u.shape == Shape::scalar) {
                    m_->initial_values.emplace_back(info.offset,
                                                    number_in(initial, user_unit, initial_where));
                } else {
                    for (std::size_t k = 0; k < 3; ++k) {
                        m_->initial_values.emplace_back(
                            info.offset + static_cast<int>(k),
                            number_in(initial[k], user_unit, index_path(initial_where, k)));
                    }
                }
            }
        }
        // The rates of the mass properties, and with parts the properties themselves.
        add_var("vehicle.center_of_mass_rate", Shape::vec3, Origin::computed, "m/s",
                "Rate of change of the centre of mass, body frame");
        add_var("vehicle.inertia_rate", Shape::mat3, Origin::computed, "kg m^2/s",
                "Rate of change of the inertia tensor about the centre of mass, body frame");
        if (has_parts_) {
            add_var("vehicle.mass", Shape::scalar, Origin::computed, "kg",
                    "Mass: the sum of the parts' masses");
            add_var("vehicle.center_of_mass", Shape::vec3, Origin::computed, "m",
                    "Centre of mass, body frame, from the vehicle's reference point");
            add_var("vehicle.inertia", Shape::mat3, Origin::computed, "kg m^2",
                    "Inertia tensor about the centre of mass, from the parts");
            for (const PartInfo& pi : parts_) {
                const std::string base = "vehicle." + pi.name;
                add_var(base + ".mass_rate", Shape::scalar, Origin::computed, "kg/s",
                        "Rate of change of the part's mass", "vehicle.parts." + pi.name);
                if (pi.shape == detail::PartSpec::Shape::general) {
                    add_var(base + ".center_of_mass_rate", Shape::vec3, Origin::computed, "m/s",
                            "Rate of change of the part's centre of mass",
                            "vehicle.parts." + pi.name);
                    add_var(base + ".inertia_rate", Shape::mat3, Origin::computed, "kg m^2/s",
                            "Rate of change of the part's inertia", "vehicle.parts." + pi.name);
                } else {
                    add_var(base + ".center_of_mass", Shape::vec3, Origin::computed, "m",
                            "The part's centre of mass, body frame", "vehicle.parts." + pi.name);
                    add_var(base + ".inertia", Shape::mat3, Origin::computed, "kg m^2",
                            "The part's inertia about its own centre of mass",
                            "vehicle.parts." + pi.name);
                }
            }
        }
        if (!rotors_.empty()) {
            add_var("vehicle.rotor_angular_momentum", Shape::vec3, Origin::computed, "kg m^2/s",
                    "Angular momentum of the rotors' spin relative to the body, body frame");
            add_var("vehicle.rotor_angular_momentum_rate", Shape::vec3, Origin::computed,
                    "kg m^2/s^2", "Rate of change of the body-frame components of "
                                  "vehicle.rotor_angular_momentum");
            for (const RotorInfo& r : rotors_) {
                const std::string base = "vehicle." + r.name;
                const std::string where = "vehicle.rotors." + r.name;
                add_var(base + ".axis_rate", Shape::vec3, Origin::computed, "1/s",
                        "Rate of change of the rotor's spin axis", where);
                add_var(base + ".inertia_rate", Shape::scalar, Origin::computed, "kg m^2/s",
                        "Rate of change of the rotor's moment of inertia", where);
                add_var(base + ".speed_rate", Shape::scalar, Origin::computed, "rad/s^2",
                        "Rate of change of the rotor's speed", where);
                if (r.diameter) {
                    const int id =
                        add_var(base + ".advance_ratio", Shape::scalar, Origin::computed, "",
                                "Advance ratio J = V / (n D): the air's speed along the axis at "
                                "the hub over the turns per second times the diameter",
                                where);
                    if (!has_atmosphere_) {
                        unavailable_[id] = "the advance ratio needs an atmosphere model";
                    }
                }
            }
        }
        // The integrated state: position, velocity, then the user's integrated variables.
        auto add_state = [&](const std::string& name) {
            const VarRef r = m_->vars.resolve(name, "");
            m_->states.push_back({r.variable, r.offset, r.size});
            m_->state_size += r.size;
        };
        add_state("state.position");
        add_state("state.velocity");
        if (has_6dof_) {
            m_->attitude_index = m_->state_size;
            add_state("state.attitude");
            add_state("state.angular_velocity");
        }
        for (const UserVariable& u : user_vars_) {
            if (u.integrated) {
                add_state(u.name);
            }
        }
        for (std::size_t i = 0; i < models_.size(); ++i) {
            for (const StateSpec& st : models_[i].states) {
                const std::string name = models_[i].name + "." + st.name;
                add_state(name);
                model_state_rates_.emplace(name,
                                           std::make_pair(i, models_[i].name + "." + st.rate));
            }
        }
    }

    // -----------------------------------------------------------------------------------------
    // Initial state

    void parse_initial_state() {
        m_->initial_state = cfg_.initial_state;
        // The starting values of stored variables, to check the initial state now.
        std::vector<double> values(static_cast<std::size_t>(m_->vars.value_count()), 0.0);
        for (const auto& [slot, value] : m_->initial_values) {
            values[static_cast<std::size_t>(slot)] = value;
        }
        const detail::NumberSource number = [&](const json& v, const std::string& w,
                                                std::string_view unit) -> double {
            if (v.is_number()) {
                check_angle(v.get<double>(), unit, w);
                return v.get<double>();
            }
            if (has_unit(v)) {
                return number_in(v, unit, w);
            }
            if (!v.is_string()) {
                throw ConfigError(w,
                                  "expected a number, a value with a unit ({\"value\": ..., "
                                  "\"unit\": ...}) or an expression of stored variables, found " +
                                      describe_type(v));
            }
            Expression e = Expression::compile(v.get<std::string>(), m_->vars, w);
            for (const VarRef& r : e.reads()) {
                const VariableInfo& info = m_->vars[r.variable];
                const bool own = info.name.starts_with("state.") ||
                                 info.name.starts_with("launch.") || info.name == "time" ||
                                 info.name == "phase.time";
                if (info.origin != Origin::stored || own) {
                    throw ConfigError(
                        w, "the initial state can use numbers and stored variables (such "
                           "as {\"initial\": ...} under \"variables\"), but not '" +
                               info.name + "'");
                }
            }
            const double x = e.evaluate(values);
            check_angle(x, unit, w); // a stored variable that starts in degrees, say
            m_->initial_expressions.insert_or_assign(w, std::move(e));
            return x;
        };
        const detail::InitialState s0 =
            detail::compute_initial_state(cfg_.initial_state, m_->frames, number);
        if (m_->initial_expressions.empty()) {
            // Nothing depends on the stored variables: compute it once, not for every run.
            m_->initial_state_values = detail::initial_state_values(s0, m_->vars);
            m_->initial_state_fixed = true;
        }
    }

    // -----------------------------------------------------------------------------------------
    // Trim

    /// setup.trim: {"adjust": [stored variables], "zero": [variables], "tolerance": x,
    /// "max_iterations": n}. As many components must be zero as variables are adjusted.
    /// The parameters of run.sensitivities must be stored variables.
    void check_sensitivities() {
        if (!m_->sensitivities) {
            return;
        }
        const std::string w = "run.sensitivities.parameters";
        for (std::size_t i = 0; i < m_->sensitivities->size(); ++i) {
            const std::string& name = (*m_->sensitivities)[i];
            const auto r = m_->vars.try_resolve(name);
            if (!r) {
                throw ConfigError(index_path(w, i), "unknown variable '" + name + "'." +
                                                        did_you_mean(name, m_->vars.names()));
            }
            const VariableInfo& info = m_->vars[r->variable];
            if (info.origin != Origin::stored || r->offset == m_->time_slot ||
                r->offset == m_->phase_time_slot) {
                throw ConfigError(index_path(w, i),
                                  "'" + name + "' is " + std::string(to_string(info.origin)) +
                                      "; parameters must be stored variables ({\"initial\": ...})");
            }
        }
    }

    void parse_trim() {
        if (cfg_.trim.is_null()) {
            return;
        }
        const json& t = cfg_.trim;
        const std::string w = "setup.trim";
        check_keys(t, {"adjust", "zero", "tolerance", "max_iterations"}, w);
        Model::Trim trim;
        auto names = [&](const char* key) {
            const std::string kw = w + "." + key;
            if (!t.contains(key) || !t.at(key).is_array() || t.at(key).empty()) {
                throw ConfigError(kw, "expected a list of variable names");
            }
            std::vector<std::string> out;
            for (std::size_t i = 0; i < t.at(key).size(); ++i) {
                out.push_back(get_string(t.at(key)[i], index_path(kw, i)));
            }
            return out;
        };
        const std::vector<std::string> adjust = names("adjust");
        for (std::size_t i = 0; i < adjust.size(); ++i) {
            try {
                trim.adjust.push_back(m_->start_slot(adjust[i]));
            } catch (const Error& e) {
                throw ConfigError(index_path(w + ".adjust", i),
                                  std::string(e.what()) +
                                      "; to adjust part of the initial state, give it as a "
                                      "stored variable (under \"variables\") and use that in "
                                      "setup.initial_state");
            }
            trim.adjust_names.push_back(adjust[i]);
        }
        const std::vector<std::string> zero = names("zero");
        const PhaseProgram& p0 = m_->phases.front();
        for (std::size_t i = 0; i < zero.size(); ++i) {
            const std::string zw = index_path(w + ".zero", i);
            const auto r = m_->vars.try_resolve(zero[i]);
            if (!r) {
                throw ConfigError(zw, "unknown variable '" + zero[i] + "'." +
                                          did_you_mean(zero[i], m_->vars.names()));
            }
            const std::vector<std::string> components =
                r->size == 1 ? std::vector<std::string>{zero[i]} : m_->column_names({zero[i]});
            for (int k = 0; k < r->size; ++k) {
                const int slot = r->offset + k;
                if (p0.available[static_cast<std::size_t>(slot)] == 0) {
                    const auto reason = unavailable_.find(r->variable);
                    throw ConfigError(
                        zw,
                        "'" + zero[i] + "' has no value at the start (phase '" + p0.name + "')" +
                            (reason != unavailable_.end() ? ": " + reason->second : std::string()));
                }
                trim.zero.push_back(slot);
                trim.zero_names.push_back(components[static_cast<std::size_t>(k)]);
            }
        }
        if (trim.zero.size() != trim.adjust.size()) {
            throw ConfigError(w, "adjusts " + std::to_string(trim.adjust.size()) +
                                     " variables to make " + std::to_string(trim.zero.size()) +
                                     " values zero; give as many of one as of the other (a "
                                     "vector counts as three)");
        }
        if (t.contains("tolerance")) {
            trim.tolerance = get_number(t.at("tolerance"), w + ".tolerance");
            if (!(trim.tolerance > 0.0)) {
                throw ConfigError(w + ".tolerance", "must be positive");
            }
        }
        if (t.contains("max_iterations")) {
            const double n = get_number(t.at("max_iterations"), w + ".max_iterations");
            if (!(n >= 1 && n == std::floor(n))) {
                throw ConfigError(w + ".max_iterations", "expected a whole number of at least 1");
            }
            trim.max_iterations = static_cast<int>(n);
        }
        m_->trim = std::move(trim);
    }

    // -----------------------------------------------------------------------------------------
    // Conditions and recorders

    EndCondition make_condition(const json& text, const std::string& where, int next) {
        EndCondition e;
        e.condition = Condition::compile(get_string(text, where), m_->vars, where);
        e.next = next;
        e.where = where;
        if (const auto& t = e.condition.rising_threshold()) {
            const int time_var = m_->vars.find("time");
            const int phase_time_var = m_->vars.find("phase.time");
            if (t->variable == time_var || t->variable == phase_time_var) {
                e.has_time = true;
                e.phase_relative = t->variable == phase_time_var;
                e.time = t->value;
            }
        }
        return e;
    }

    void build_stops() {
        const json& stop = cfg_.stop;
        if (stop.is_null()) {
            return;
        }
        if (stop.is_string()) {
            m_->stops.push_back(make_condition(stop, "setup.stop", -1));
        } else if (stop.is_array()) {
            for (std::size_t i = 0; i < stop.size(); ++i) {
                m_->stops.push_back(make_condition(stop[i], index_path("setup.stop", i), -1));
            }
        } else {
            throw ConfigError("setup.stop",
                              "expected a condition such as \"time >= 600\", or a list of them");
        }
    }

    void build_recorders() {
        std::map<std::string, std::size_t> index;
        for (std::size_t p = 0; p < cfg_.phases.size(); ++p) {
            const json& s = cfg_.phases[p].settings;
            if (!s.contains("record")) {
                continue;
            }
            const json& rec = s.at("record");
            const std::string where = phase_where(p) + "record";
            if (!rec.is_object()) {
                throw ConfigError(where, "expected an object of named recorders");
            }
            for (const auto& item : rec.items()) {
                const std::string rw = where + "." + item.key();
                const json& r = item.value();
                if (!r.is_object()) {
                    throw ConfigError(rw, "expected an object with \"variables\"");
                }
                check_keys(r, {"variables", "every", "file", "active", "units"}, rw);
                if (!r.contains("variables") || !r.at("variables").is_array() ||
                    r.at("variables").empty()) {
                    throw ConfigError(rw,
                                      "a recorder needs \"variables\": a list of variable names");
                }
                auto it = index.find(item.key());
                if (it == index.end()) {
                    RecorderSpec spec;
                    spec.name = item.key();
                    std::vector<std::string> listed; // per column, the name as listed
                    const json& list = r.at("variables");
                    for (std::size_t i = 0; i < list.size(); ++i) {
                        const std::string vw = index_path(rw + ".variables", i);
                        const std::string name = get_string(list[i], vw);
                        const VarRef ref = m_->vars.resolve(name, vw);
                        const VariableInfo& info = m_->vars[ref.variable];
                        const auto& comps = VariableTable::component_names(info.shape);
                        for (int k = 0; k < ref.size; ++k) {
                            spec.slots.push_back(ref.offset + k);
                            spec.columns.push_back(
                                ref.size == 1 ? m_->vars.name_of(ref)
                                              : name + "." + comps[static_cast<std::size_t>(k)]);
                            spec.units.push_back(info.unit);
                            listed.push_back(name);
                        }
                    }
                    spec.conversions.assign(spec.columns.size(), Conversion{});
                    if (r.contains("units")) {
                        // Other units for some columns: {"geo.altitude": "ft"}, by variable
                        // (all its components) or by column.
                        const json& units = r.at("units");
                        const std::string uw = rw + ".units";
                        if (!units.is_object()) {
                            throw ConfigError(uw, "expected the units to record variables in, "
                                                  "such as {\"geo.altitude\": \"ft\"}");
                        }
                        for (const auto& u : units.items()) {
                            const std::string kw = join_path(uw, u.key());
                            const std::string unit = get_string(u.value(), kw);
                            bool found = false;
                            for (std::size_t c = 0; c < spec.columns.size(); ++c) {
                                if (listed[c] != u.key() && spec.columns[c] != u.key()) {
                                    continue;
                                }
                                try {
                                    spec.conversions[c] = conversion(spec.units[c], unit);
                                } catch (const Error& e) {
                                    throw ConfigError(kw, std::string(e.what()) + " ('" +
                                                              spec.columns[c] + "' is in '" +
                                                              spec.units[c] + "')");
                                }
                                spec.units[c] = unit;
                                found = true;
                            }
                            if (!found) {
                                throw ConfigError(kw, "the recorder does not record '" + u.key() +
                                                          "'");
                            }
                        }
                    }
                    if (r.contains("file")) {
                        spec.file = get_string(r.at("file"), rw + ".file");
                        if (!format_of_extension(spec.file)) {
                            throw ConfigError(rw + ".file",
                                              "the file's name must end in .json, .csv, .parquet "
                                              "or .mat, which name the format to write");
                        }
                    }
                    spec.phases.assign(cfg_.phases.size(), RecorderPhase{});
                    it = index.emplace(item.key(), m_->recorders.size()).first;
                    m_->recorders.push_back(std::move(spec));
                    recorder_config_.push_back(r);
                } else {
                    const json& first = recorder_config_[it->second];
                    if (r.at("variables") != first.at("variables") ||
                        r.value("file", "") != first.value("file", "") ||
                        r.value("units", json()) != first.value("units", json())) {
                        throw ConfigError(
                            rw,
                            "a recorder must record the same variables in the same units to the "
                            "same file in every phase; use a second recorder instead");
                    }
                }
                if (r.contains("active") && !r.at("active").is_boolean()) {
                    throw ConfigError(rw + ".active", "expected true or false");
                }
                RecorderPhase rp;
                rp.active = !r.contains("active") || r.at("active").get<bool>();
                if (r.contains("every")) {
                    const json e = without_unit(r.at("every"), "s", rw + ".every");
                    if (e.is_string() && e.get<std::string>() == "step") {
                        rp.interval = 0.0;
                    } else if (e.is_number() && e.get<double>() > 0.0) {
                        rp.interval = e.get<double>();
                    } else {
                        throw ConfigError(
                            rw + ".every",
                            "expected a positive time interval, or \"step\" for every step");
                    }
                }
                m_->recorders[it->second].phases[p] = rp;
            }
        }
    }

    // -----------------------------------------------------------------------------------------
    // Phases

    std::string phase_where(std::size_t p) const { return "phase '" + cfg_.phases[p].name + "': "; }

    int add_block(const std::string& key, std::unique_ptr<Block> block) {
        const auto it = block_keys_.find(key);
        if (it != block_keys_.end()) {
            return it->second;
        }
        const int index = static_cast<int>(m_->blocks.size());
        m_->blocks.push_back(std::move(block));
        block_keys_.emplace(key, index);
        return index;
    }

    /// Records a warning (Model::warnings), once: a definition that later phases inherit is
    /// warned of where it is first found.
    void warn(Warning w) {
        const bool known = std::any_of(m_->warnings.begin(), m_->warnings.end(), [&](const Warning& k) {
            return k.code == w.code && k.message == w.message;
        });
        if (!known) {
            m_->warnings.push_back(std::move(w));
        }
    }

    /// Warns of an angle given as a plain number (or an expression of numbers) that is more
    /// than a full turn: almost always degrees written where radians are expected.
    void check_angle(double value, std::string_view unit, const std::string& where) {
        if (unit != "rad" || !(std::abs(value) > 2.0 * std::numbers::pi)) {
            return;
        }
        char text[64];
        std::snprintf(text, sizeof text, "%.6g", value);
        char turned[64];
        std::snprintf(turned, sizeof turned, "%.6g", value * 180.0 / std::numbers::pi);
        warn({"angle_in_degrees", where,
              std::string(text) + " rad is more than a full turn (" + turned +
                  " degrees). Angles are in radians; if " + text +
                  " degrees was meant, write {\"value\": " + text + ", \"unit\": \"deg\"}."});
    }

    /// The units of definitions of a variable in `unit`: tables look up their inputs' units.
    DefinitionUnits definition_units(const std::string& unit, const std::string& var) const {
        return {unit,
                [this](const std::string& name) -> std::optional<std::string> {
                    const auto r = m_->vars.try_resolve(name);
                    if (!r) {
                        return std::nullopt;
                    }
                    return m_->vars[r->variable].unit;
                },
                "'" + var + "'"};
    }

    /// Compiles the definition of a scalar or vector variable for one phase.
    void define(PhaseData& d, const std::string& var, const json& given, const std::string& where) {
        const VarRef target = m_->vars.resolve(var, where);
        if (given.is_object() && given.contains("external_input") &&
            std::find(external_inputs_.begin(), external_inputs_.end(), var) !=
                external_inputs_.end()) {
            const std::string key = "external:" + var;
            const auto found = block_keys_.find(key);
            d.blocks.push_back(found != block_keys_.end()
                                   ? found->second
                                   : add_block(key, std::make_unique<ExternalInputBlock>(
                                                        m_->vars, target,
                                                        given.at("external_input").get<int>())));
            return;
        }
        const Shape shape = m_->vars[target.variable].shape;
        const std::string unit = m_->vars[target.variable].unit;
        const DefinitionUnits units = definition_units(unit, var);
        // A value with a unit for a whole vector: {"value": [1, 2, 3], "unit": "ft"}.
        const json def = shape == Shape::scalar ? given
                                                : without_unit(given, unit, where, "'" + var + "'");
        // Values given with their unit are as meant, whatever their size.
        const bool with_unit = has_unit(given);
        const FileContext fc{files_.get(), base_dir_};
        auto one = [&](const VarRef& slot, const json& value, const std::string& w,
                       const std::string& name) {
            const ScalarDefinition sd = parse_scalar_definition(value, w, fc, units);
            if (sd.kind == ScalarDefinition::Kind::constant && !with_unit && !has_unit(value)) {
                check_angle(sd.constant, unit, w);
            }
            const std::string key = "def:" + name + ":" + value.dump();
            const auto found = block_keys_.find(key);
            if (found != block_keys_.end()) {
                d.blocks.push_back(found->second);
                return;
            }
            CompiledDefinition c = compile_definition(
                sd, slot, m_->vars, "the definition of " + name, lua_.get(), callbacks_.get());
            if (c.constant) {
                if (sd.kind == ScalarDefinition::Kind::expression && !with_unit) {
                    check_angle(*c.constant, unit, w); // such as "80": numbers only
                }
                d.constants.emplace_back(slot.offset, *c.constant);
            } else {
                d.blocks.push_back(add_block(key, std::move(c.block)));
            }
        };
        if (shape == Shape::scalar) {
            one(target, def, where, var);
            return;
        }
        if (shape == Shape::mat3 && def.is_array() && def.size() == 3) {
            // The three principal moments: a diagonal matrix.
            const json full = json::array({def[0], 0.0, 0.0, 0.0, def[1], 0.0, 0.0, 0.0, def[2]});
            define(d, var, full, where);
            return;
        }
        if (!def.is_array() || static_cast<int>(def.size()) != size_of(shape)) {
            throw ConfigError(where, "'" + var + "' is a " + std::string(to_string(shape)) +
                                         "; give a list of " + std::to_string(size_of(shape)) +
                                         " values");
        }
        const auto& comps = VariableTable::component_names(shape);
        for (std::size_t k = 0; k < def.size(); ++k) {
            const VarRef slot{target.variable, target.offset + static_cast<int>(k), 1,
                              static_cast<int>(k)};
            one(slot, def[k], index_path(where, k), var + "." + comps[k]);
        }
    }

    /// The parts' blocks (with parts), and the rates of the centre of mass and the inertia,
    /// found by differentiating their definitions. If the rates cannot be found, the terms of
    /// the changing mass cannot be computed: an error where they are needed, and a note for
    /// messages elsewhere.
    /// The angular momentum of the rotors present in a six-degree-of-freedom phase.
    void build_rotors(std::size_t p, PhaseData& d) {
        std::vector<std::string> present;
        RateCompiler rc(*this, p);
        std::string key;
        for (const RotorInfo& r : rotors_) {
            if (!r.present[p]) {
                continue;
            }
            present.push_back(r.name);
            key += r.name + ",";
            const std::string base = "vehicle." + r.name;
            for (const std::string part : {".axis", ".inertia", ".speed"}) {
                rc.target(m_->vars.resolve(base + part, ""),
                          m_->vars.resolve(base + part + "_rate", ""));
            }
            if (!rc.error().empty()) {
                throw ConfigError(phase_where(p) + "vehicle.rotors." + r.name,
                                  "the rotor's angular momentum changes with its axis, inertia "
                                  "and speed, so their rates of change are needed, but " +
                                      rc.error() +
                                      ". Define them with numbers, expressions or tables of time "
                                      "and of stored or integrated variables (such as "
                                      "{\"initial\": 250, \"rate\": \"...\"} for the speed), "
                                      "or the states of models.");
            }
        }
        if (present.empty()) {
            for (const char* name :
                 {"vehicle.rotor_angular_momentum", "vehicle.rotor_angular_momentum_rate"}) {
                const VarRef r = m_->vars.resolve(name, "");
                for (int k = 0; k < r.size; ++k) {
                    d.constants.emplace_back(r.offset + k, 0.0);
                }
            }
            return;
        }
        d.blocks.push_back(add_block("rotor_rates:" + std::to_string(p), rc.make_block()));
        d.blocks.push_back(add_block("rotors:" + key,
                                     std::make_unique<detail::RotorsBlock>(m_->vars, present)));
    }

    void build_mass_properties(std::size_t p, PhaseData& d, bool needed) {
        const std::string pw = phase_where(p);
        RateCompiler rc(*this, p);
        std::vector<detail::PartSpec> parts;
        std::string part_key;
        if (has_parts_) {
            for (const PartInfo& pi : parts_) {
                if (!pi.present[p]) {
                    continue;
                }
                detail::PartSpec part;
                if (pi.shape != detail::PartSpec::Shape::general) {
                    part = parse_shape(pi.name, pi.shape, pi.spec, pw + "vehicle.parts." + pi.name);
                }
                part.name = pi.name;
                part.shape = pi.shape;
                const std::string base = "vehicle." + pi.name;
                const VarRef mass = m_->vars.resolve(base + ".mass", "");
                part.mass = mass.offset;
                part.mass_rate = m_->vars.resolve(base + ".mass_rate", "").offset;
                part.center_of_mass = m_->vars.resolve(base + ".center_of_mass", "").offset;
                part.inertia = m_->vars.resolve(base + ".inertia", "").offset;
                rc.target(mass, m_->vars.resolve(base + ".mass_rate", ""));
                if (pi.shape == detail::PartSpec::Shape::general) {
                    part.center_of_mass_rate =
                        m_->vars.resolve(base + ".center_of_mass_rate", "").offset;
                    part.inertia_rate = m_->vars.resolve(base + ".inertia_rate", "").offset;
                    rc.target(m_->vars.resolve(base + ".center_of_mass", ""),
                              m_->vars.resolve(base + ".center_of_mass_rate", ""));
                    rc.target(m_->vars.resolve(base + ".inertia", ""),
                              m_->vars.resolve(base + ".inertia_rate", ""));
                }
                parts.push_back(part);
                part_key += pi.name + ",";
            }
            d.blocks.push_back(add_block("parts:" + part_key,
                                         std::make_unique<detail::PartsBlock>(m_->vars, parts)));
        } else {
            rc.target(m_->vars.resolve("vehicle.center_of_mass", ""),
                      m_->vars.resolve("vehicle.center_of_mass_rate", ""));
            rc.target(m_->vars.resolve("vehicle.inertia", ""),
                      m_->vars.resolve("vehicle.inertia_rate", ""));
        }
        if (!rc.error().empty()) {
            if (needed) {
                throw ConfigError(pw + "motion",
                                  "the terms of the changing mass need the rates of change of "
                                  "the vehicle's centre of mass and inertia, but " +
                                      rc.error() +
                                      ". Define them with expressions or tables of time and of "
                                      "stored or integrated variables (such as vehicle.mass), or "
                                      "switch the terms off with \"motion\": {\"type\": \"6dof\", "
                                      "\"variable_mass\": false}.");
            }
            for (const char* name : {"vehicle.center_of_mass_rate", "vehicle.inertia_rate"}) {
                phase_unavailable_[{p, m_->vars.find(name)}] = rc.error();
            }
            return;
        }
        d.blocks.push_back(add_block("rates:" + std::to_string(p), rc.make_block()));
        if (has_parts_) {
            d.blocks.push_back(
                add_block("parts_rates:" + part_key,
                          std::make_unique<detail::PartsRatesBlock>(m_->vars, parts)));
        }
    }

    /// Compiles the rates of change of defined variables, by differentiating their definitions
    /// down to variables whose rates are known: time, integrated variables (their "rate"),
    /// stored values and constants (zero), and the states of models (their rate outputs).
    class RateCompiler {
    public:
        RateCompiler(Builder& b, std::size_t p) : b_(b), p_(p) {}

        /// Asks for the rate of `of` (each component) to be written to `to`.
        void target(const VarRef& of, const VarRef& to) {
            for (int k = 0; k < of.size; ++k) {
                if (!error_.empty()) {
                    return;
                }
                const detail::RateSource s = source(of.offset + k);
                const VarRef out{to.variable, to.offset + k, 1, k};
                outputs_.emplace_back(out, s);
            }
        }
        const std::string& error() const { return error_; }

        std::unique_ptr<Block> make_block() {
            return std::make_unique<detail::RatesBlock>("the rates of the mass properties",
                                                        std::move(steps_), std::move(outputs_),
                                                        reads_);
        }

    private:
        using Source = detail::RateSource;

        Source fail(const std::string& why) {
            if (error_.empty()) {
                error_ = why;
            }
            return Source{};
        }

        Source source(int slot) {
            if (const auto it = memo_.find(slot); it != memo_.end()) {
                return it->second;
            }
            const Source s = find(slot);
            memo_[slot] = s;
            return s;
        }

        Source find(int slot) {
            const VariableTable& vars = b_.m_->vars;
            int var = -1;
            for (int id = 0; id < vars.count(); ++id) {
                const VariableInfo& info = vars[id];
                if (slot >= info.offset && slot < info.offset + size_of(info.shape)) {
                    var = id;
                    break;
                }
            }
            const VariableInfo& info = vars[var];
            const int k = slot - info.offset;
            const std::string name = vars.name_of_slot(slot);
            if (info.name == "time" || info.name == "phase.time") {
                return Source{Source::Kind::one, 0};
            }
            // A variable of the user or of the vehicle.
            for (const UserVariable& u : b_.user_vars_) {
                if (u.name != info.name) {
                    continue;
                }
                if (u.stored) {
                    if (!u.integrated) {
                        return Source{}; // changes only between steps
                    }
                    const VarRef rate = vars.resolve(u.name + ".rate", "");
                    reads_.push_back(rate);
                    return Source{Source::Kind::slot, rate.offset + k};
                }
                json def = u.definition[p_];
                if (def.is_null() && u.name == "vehicle.center_of_mass") {
                    def = json::array({0.0, 0.0, 0.0});
                }
                if (def.is_null()) {
                    return fail(name + " is not defined in this phase");
                }
                return component(def, info.shape, info.unit, k, name,
                                 b_.phase_where(p_) + u.section + "." + u.key);
            }
            // A model's parameter or state.
            for (const ModelInfo& mi : b_.models_) {
                if (!info.name.starts_with(mi.name + ".")) {
                    continue;
                }
                const std::string key = info.name.substr(mi.name.size() + 1);
                for (const ParamSpec& ps : mi.params) {
                    if (ps.name != key) {
                        continue;
                    }
                    const json& mc = mi.config[p_];
                    const json def = (!mc.is_null() && mc.contains(key)) ? mc.at(key)
                                                                         : ps.default_value;
                    if (def.is_null()) {
                        return fail(name + " is not set");
                    }
                    return component(def, info.shape, info.unit, k, name,
                                     b_.phase_where(p_) + "models." + mi.name + "." + key);
                }
                for (const StateSpec& st : mi.states) {
                    if (st.name == key && !st.rate.empty()) {
                        const VarRef rate = vars.resolve(mi.name + "." + st.rate, "");
                        reads_.push_back(rate);
                        return Source{Source::Kind::slot, rate.offset};
                    }
                }
            }
            return fail("they depend on " + name +
                        ", which is computed, not defined, so its rate of change is not known");
        }

        /// The rate of one component of a definition.
        Source component(const json& given, Shape shape, const std::string& unit, int k,
                         const std::string& name, const std::string& where) {
            const json def = shape == Shape::scalar ? given : without_unit(given, unit, where);
            json value = def;
            if (shape != Shape::scalar) {
                if (shape == Shape::mat3 && def.is_array() && def.size() == 3) {
                    value = (k == 0 || k == 4 || k == 8) ? def[static_cast<std::size_t>(k / 4)]
                                                         : json(0.0);
                } else if (def.is_array() && static_cast<int>(def.size()) > k) {
                    value = def[static_cast<std::size_t>(k)];
                } else {
                    return fail(name + " has no definition for this component");
                }
            }
            const FileContext fc{b_.files_.get(), b_.base_dir_};
            const ScalarDefinition sd =
                parse_scalar_definition(value, where, fc, b_.definition_units(unit, name));
            const VariableTable& vars = b_.m_->vars;
            switch (sd.kind) {
            case ScalarDefinition::Kind::constant:
                return Source{};
            case ScalarDefinition::Kind::expression: {
                detail::RateStep step;
                step.kind = detail::RateStep::Kind::expression;
                step.expression = Expression::compile(sd.expression, vars, where);
                for (const VarRef& r : step.expression.reads()) {
                    reads_.push_back(r);
                }
                for (int s : step.expression.load_slots()) {
                    step.sources.push_back(source(s));
                }
                return add(std::move(step));
            }
            case ScalarDefinition::Kind::table: {
                detail::RateStep step;
                step.kind = detail::RateStep::Kind::table;
                step.table = sd.table;
                for (const std::string& in : sd.inputs) {
                    const VarRef r = vars.resolve(in, where);
                    reads_.push_back(r);
                    step.table_inputs.push_back(r.offset);
                    step.sources.push_back(source(r.offset));
                }
                if (!sd.value_names.empty()) {
                    step.table_nodes.assign(sd.table->values().size(), -1);
                    for (const auto& [index, node] : sd.value_names) {
                        const VarRef r = vars.resolve(node, where);
                        reads_.push_back(r);
                        step.table_nodes[index] = r.offset;
                    }
                    step.node_scale = sd.value_scale;
                }
                return add(std::move(step));
            }
            default:
                return fail(name + " is computed by Lua or by the host program, so its rate of "
                                   "change is not known");
            }
        }

        Source add(detail::RateStep step) {
            if (!error_.empty()) {
                return Source{};
            }
            if (step.sources.size() > static_cast<std::size_t>(detail::RatesBlock::max_sources) ||
                steps_.size() >= static_cast<std::size_t>(detail::RatesBlock::max_locals)) {
                return fail("their definitions are too long to differentiate");
            }
            step.local = static_cast<int>(steps_.size());
            steps_.push_back(std::move(step));
            return Source{Source::Kind::local, steps_.back().local};
        }

        Builder& b_;
        std::size_t p_;
        std::vector<detail::RateStep> steps_;
        std::vector<std::pair<VarRef, Source>> outputs_;
        std::vector<VarRef> reads_;
        std::map<int, Source> memo_;
        std::string error_;
    };

    /// A controller given as a callback of the host program.
    class CallbackController final : public Controller {
    public:
        explicit CallbackController(Callbacks::Controller f) : f_(std::move(f)) {}
        double run(ActionContext& context) const override { return f_(context); }

    private:
        Callbacks::Controller f_;
    };

    void build_controllers(std::size_t p, PhaseData& d, PhaseProgram& prog) {
        const std::string pw = phase_where(p);
        for (std::size_t id = 0; id < controllers_.size(); ++id) {
            const ControllerInfo& ci = controllers_[id];
            const json& cc = ci.config[p];
            if (cc.is_null() || !cc.value("active", true)) {
                continue;
            }
            const std::string cw = pw + "controllers." + ci.name;
            ControllerProgram cp;
            cp.id = static_cast<int>(id);
            cp.name = ci.name;
            // The schedule.
            if (cc.contains("rate") == cc.contains("period")) {
                throw ConfigError(
                    cw, "give how often the controller runs: \"rate\" (runs per second) or "
                        "\"period\" (seconds between runs)");
            }
            const bool rate = cc.contains("rate");
            const double value = number_in(cc.at(rate ? "rate" : "period"), rate ? "Hz" : "s",
                                           cw + (rate ? ".rate" : ".period"));
            if (!(value > 0.0) || !std::isfinite(value)) {
                throw ConfigError(cw + (rate ? ".rate" : ".period"), "expected a positive number");
            }
            cp.period = rate ? 1.0 / value : value;
            switch (ci.form) {
            case ControllerInfo::Form::lua:
                cp.lua = lua_function(cc.at("lua"), cw + ".lua");
                break;
            case ControllerInfo::Form::callback: {
                const std::string name = get_string(cc.at("callback"), cw + ".callback");
                const auto found = callbacks_ ? callbacks_->controllers.find(name)
                                              : decltype(callbacks_->controllers.end()){};
                if (!callbacks_ || found == callbacks_->controllers.end()) {
                    std::vector<std::string> names;
                    if (callbacks_) {
                        for (const auto& [n, f] : callbacks_->controllers) {
                            names.push_back(n);
                        }
                    }
                    throw ConfigError(cw + ".callback", "no callback controller named '" + name +
                                                            "' was given to the setup." +
                                                            did_you_mean(name, names));
                }
                cp.controller = std::make_shared<CallbackController>(found->second);
                lua_actions_ = true; // a callback may end the run
                break;
            }
            case ControllerInfo::Form::type: {
                const json options = model_options(ci.options, cc, cw);
                std::vector<std::string> defined;
                for (const ParamSpec& ps : ci.params) {
                    const json* def = nullptr;
                    if (cc.contains(ps.name)) {
                        def = &cc.at(ps.name);
                    } else if (!ps.default_value.is_null()) {
                        def = &ps.default_value;
                    }
                    if (def != nullptr) {
                        if (is_stored_form(*def)) {
                            throw ConfigError(
                                cw + "." + ps.name,
                                "a controller parameter cannot be stored; define a stored "
                                "variable under \"variables\" and use its name here");
                        }
                        define(d, ci.name + "." + ps.name, *def, cw + "." + ps.name);
                        defined.push_back(ps.name);
                    }
                }
                const ControllerSetup setup(ci.name, options, m_->vars, cw, defined, cp.period);
                std::string key = "controller:" + ci.name + ":" + options.dump() + ":" +
                                  json(cp.period).dump() + ":";
                for (const auto& name : defined) {
                    key += name + ",";
                }
                const auto found = controller_keys_.find(key);
                if (found != controller_keys_.end()) {
                    cp.controller = found->second;
                } else {
                    cp.controller = std::shared_ptr<const Controller>(ci.type->create(setup));
                    controller_keys_.emplace(key, cp.controller);
                }
                break;
            }
            }
            prog.controllers.push_back(std::move(cp));
        }
        std::sort(
            prog.controllers.begin(), prog.controllers.end(),
            [](const ControllerProgram& a, const ControllerProgram& b) { return a.name < b.name; });
    }

    void build_phase(std::size_t p) {
        const ResolvedPhase& phase = cfg_.phases[p];
        const json& s = phase.settings;
        const std::string pw = phase_where(p);
        PhaseData d;
        PhaseProgram prog;
        prog.name = phase.name;

        // Motion.
        bool variable_mass = true;
        detail::AttitudeRule rule = has_atmosphere_ ? detail::AttitudeRule::air_velocity
                                                    : detail::AttitudeRule::earth_velocity;
        std::string rule_name = has_atmosphere_ ? "air_velocity" : "earth_velocity";
        if (s.contains("motion")) {
            const json& mo = s.at("motion");
            std::string type;
            if (mo.is_string()) {
                type = mo.get<std::string>();
            } else if (mo.is_object()) {
                check_keys(mo, {"type", "attitude", "pitch", "yaw", "variable_mass"},
                           pw + "motion");
                type = mo.contains("type") ? get_string(mo.at("type"), pw + "motion.type") : "3dof";
                if (mo.contains("attitude")) {
                    rule_name = get_string(mo.at("attitude"), pw + "motion.attitude");
                    if (rule_name == "air_velocity") {
                        if (!has_atmosphere_) {
                            throw ConfigError(pw + "motion.attitude",
                                              "\"air_velocity\" needs an atmosphere model");
                        }
                        rule = detail::AttitudeRule::air_velocity;
                    } else if (rule_name == "earth_velocity") {
                        rule = detail::AttitudeRule::earth_velocity;
                    } else if (rule_name == "inertial_velocity") {
                        rule = detail::AttitudeRule::inertial_velocity;
                    } else if (rule_name == "launch") {
                        rule = detail::AttitudeRule::launch;
                    } else if (rule_name == "command") {
                        rule = detail::AttitudeRule::command;
                    } else {
                        throw ConfigError(
                            pw + "motion.attitude",
                            "expected \"air_velocity\", \"earth_velocity\", \"inertial_velocity\", "
                            "\"launch\" or \"command\"." +
                                did_you_mean(rule_name,
                                             {"air_velocity", "earth_velocity", "inertial_velocity",
                                              "launch", "command"}));
                    }
                }
            } else {
                throw ConfigError(pw + "motion", "expected \"3dof\" or an object with \"type\"");
            }
            if (mo.is_object() && (mo.contains("pitch") || mo.contains("yaw"))) {
                if (rule != detail::AttitudeRule::command) {
                    throw ConfigError(pw + "motion", "\"pitch\" and \"yaw\" are used with "
                                                     "\"attitude\": \"command\"");
                }
                if (mo.contains("pitch")) {
                    define(d, "motion.pitch_command", mo.at("pitch"), pw + "motion.pitch");
                }
                if (mo.contains("yaw")) {
                    define(d, "motion.yaw_command", mo.at("yaw"), pw + "motion.yaw");
                }
            }
            if (mo.is_object() && mo.contains("variable_mass")) {
                if (type != "6dof") {
                    throw ConfigError(pw + "motion.variable_mass",
                                      "the terms of the changing mass act only with six degrees "
                                      "of freedom (\"type\": \"6dof\")");
                }
                if (!mo.at("variable_mass").is_boolean()) {
                    throw ConfigError(pw + "motion.variable_mass", "expected true or false");
                }
                variable_mass = mo.at("variable_mass").get<bool>();
            }
            if (type == "6dof") {
                if (mo.is_object() && mo.contains("attitude")) {
                    throw ConfigError(pw + "motion.attitude",
                                      "with six degrees of freedom the attitude is integrated; "
                                      "\"attitude\" cannot be set");
                }
                prog.rotation = true;
            } else if (type == "rail" || type == "held") {
                if (mo.is_object() && mo.contains("attitude")) {
                    throw ConfigError(pw + "motion.attitude",
                                      "on a rail or when held, the body points along the launch "
                                      "direction; \"attitude\" cannot be set");
                }
                prog.motion = type == "rail" ? MotionKind::rail : MotionKind::held;
                rule = detail::AttitudeRule::launch;
                rule_name = "launch";
            } else if (type != "3dof") {
                throw ConfigError(pw + "motion",
                                  "unknown motion \"" + type +
                                      "\"; available: \"3dof\", \"6dof\", \"rail\", \"held\"." +
                                      did_you_mean(type, {"3dof", "6dof", "rail", "held"}));
            }
        }

        // Built-in blocks. The scheduler leaves out those whose outputs nothing needs.
        const FrameSetup& f = m_->frames;
        const bool inertial = !f.flat() && f.frame == IntegrationFrame::inertial;
        auto constant_values = [&](const char* name, const double* values) {
            const VarRef r = m_->vars.resolve(name, "");
            for (int k = 0; k < r.size; ++k) {
                d.constants.emplace_back(r.offset + k, values[k]);
            }
        };
        auto constant_matrix = [&](const char* name) {
            const Mat3 identity = Mat3::identity();
            constant_values(name, identity.m.data());
        };
        auto constant_vector = [&](const char* name, const Vec3& v) {
            const double values[3] = {v.x, v.y, v.z};
            constant_values(name, values);
        };
        if (f.flat()) {
            // The flat Earth's frame is inertial and does not turn.
            constant_matrix("frame.c_int_fixed");
            constant_matrix("frame.c_inertial_fixed");
            constant_vector("frame.angular_velocity", Vec3{});
            constant_vector("frame.angular_acceleration", Vec3{});
            const double zero = 0.0;
            constant_values("frame.rotation_angle", &zero);
        } else {
            d.blocks.push_back(
                add_block("orientation", detail::make_orientation_block(m_->vars, f)));
            d.blocks.push_back(
                add_block("rotation_angle", detail::make_rotation_angle_block(m_->vars, f)));
            if (inertial) {
                d.blocks.push_back(
                    add_block("inertial_matrix", detail::make_inertial_matrix_block(m_->vars)));
            } else {
                constant_matrix("frame.c_int_fixed");
            }
            if (f.constant_rotation()) {
                const IntegrationFrameMotion start = integration_frame_motion(f, 0.0, {});
                constant_vector("frame.angular_velocity", start.omega);
                constant_vector("frame.angular_acceleration", Vec3{});
            }
        }
        d.blocks.push_back(
            add_block("inertial_state", detail::make_inertial_state_block(m_->vars, f)));
        d.blocks.push_back(
            add_block("attitude_angles", detail::make_attitude_angles_block(m_->vars, f)));
        d.blocks.push_back(
            add_block("fixed_velocity", detail::make_fixed_velocity_block(m_->vars)));
        if (f.epoch) {
            d.blocks.push_back(add_block("calendar", detail::make_calendar_block(m_->vars, f)));
        }
        if (f.epoch && has_time_scales()) {
            d.blocks.push_back(add_block("dates", detail::make_date_block(m_->vars, f, false)));
            d.blocks.push_back(add_block("date_tdb", detail::make_date_block(m_->vars, f, true)));
        }
        if (f.flat()) {
            constant_matrix("frame.c_int_ned");
        } else {
            d.blocks.push_back(add_block("local_frame", detail::make_local_frame_block(m_->vars)));
        }
        d.blocks.push_back(add_block("position", detail::make_position_block(m_->vars, f)));
        for (const RotorInfo& r : rotors_) {
            if (r.diameter && r.present[p] && has_atmosphere_) {
                d.blocks.push_back(add_block(
                    "advance_ratio:" + r.name,
                    std::make_unique<detail::AdvanceRatioBlock>(m_->vars, r.name, r.position)));
            }
        }
        d.blocks.push_back(add_block("terrain", detail::make_terrain_block(m_->vars, f)));
        d.blocks.push_back(
            add_block("relative_velocity", detail::make_relative_velocity_block(m_->vars, f)));
        d.blocks.push_back(add_block("flight_angles", detail::make_flight_angles_block(m_->vars)));
        d.blocks.push_back(add_block("launch", detail::make_launch_block(m_->vars)));
        d.blocks.push_back(
            add_block("ground_range", detail::make_ground_range_block(m_->vars, f, false)));
        d.blocks.push_back(
            add_block("range_components", detail::make_ground_range_block(m_->vars, f, true)));
        // Gusts and turbulence active in this phase: the air's motion added to the wind.
        std::vector<VarRef> gust_velocities;
        std::vector<VarRef> gust_rates;
        std::string gust_key;
        for (const ModelInfo& mi : models_) {
            const json& mc = mi.config[p];
            if (mi.type->role() != ModelRole::gust || mc.is_null() || !mc.value("active", true)) {
                continue;
            }
            gust_velocities.push_back(m_->vars.resolve(mi.name + ".velocity", ""));
            gust_rates.push_back(m_->vars.resolve(mi.name + ".angular_velocity", ""));
            gust_key += ":" + mi.name;
        }
        if (has_atmosphere_) {
            d.blocks.push_back(add_block("airdata" + gust_key,
                                         detail::make_air_data_block(m_->vars, f, has_wind_,
                                                                     gust_velocities)));
            d.blocks.push_back(add_block("air_rates" + gust_key,
                                         detail::make_air_rates_block(m_->vars, gust_rates)));
        }
        if (prog.rotation) {
            d.blocks.push_back(
                add_block("quaternion_attitude", detail::make_quaternion_attitude_block(m_->vars)));
            d.blocks.push_back(add_block("earth_rate", detail::make_earth_rate_block(m_->vars, f)));
        } else {
            d.blocks.push_back(
                add_block("body_axis:" + rule_name, detail::make_body_axis_block(m_->vars, rule)));
            d.blocks.push_back(add_block("body_frame", detail::make_body_frame_block(m_->vars)));
            // Without integrated rotation there are no body rates.
            const int o = m_->vars.resolve("body.angular_velocity_earth", "").offset;
            for (int k = 0; k < 3; ++k) {
                d.constants.emplace_back(o + k, 0.0);
            }
        }
        d.blocks.push_back(add_block("euler", detail::make_euler_block(m_->vars)));
        if (!f.flat()) {
            d.blocks.push_back(add_block("orbit", detail::make_orbit_block(m_->vars, f)));
        }
        if (has_atmosphere_) {
            d.blocks.push_back(add_block("aero_angles", detail::make_aero_angles_block(m_->vars)));
            d.blocks.push_back(add_block("airspeeds", detail::make_airspeeds_block(m_->vars)));
            if (prog.rotation) {
                d.blocks.push_back(
                    add_block("aero_rates", detail::make_aero_rates_block(m_->vars, f)));
                d.blocks.push_back(add_block("aero_angular_acceleration",
                                             detail::make_aero_angular_acceleration_block(
                                                 m_->vars, f)));
            }
        }

        // Models.
        std::vector<VarRef> forces;
        std::string force_key;
        std::vector<VarRef> moments;
        std::string moment_key;
        std::vector<VarRef> accelerations;
        std::string acceleration_key;
        std::vector<detail::NozzleSlots> nozzles;
        std::string nozzle_key;
        bool gravity = false;
        for (const ModelInfo& mi : models_) {
            const json& mc = mi.config[p];
            const bool active = !mc.is_null() && mc.value("active", true);
            if (!active) {
                for (const OutputSpec& o : mi.outputs) {
                    const VarRef r = m_->vars.resolve(mi.name + "." + o.name, "");
                    for (int k = 0; k < r.size; ++k) {
                        d.zero_slots.push_back(r.offset + k);
                    }
                }
                continue;
            }
            const std::string mw = pw + "models." + mi.name;
            const json options = model_options(mi.options, mc, mw);
            // The states must be the same in every phase.
            {
                const std::vector<StateSpec> states = mi.type->states(options, mw);
                bool same = states.size() == mi.states.size();
                for (std::size_t k = 0; same && k < states.size(); ++k) {
                    same = states[k].name == mi.states[k].name &&
                           states[k].rate == mi.states[k].rate &&
                           states[k].initial == mi.states[k].initial;
                }
                if (!same) {
                    throw ConfigError(mw, "the options of model '" + mi.name +
                                              "' give it other states than in its first phase; the "
                                              "states of a model cannot change between phases");
                }
            }
            // Parameters.
            std::vector<std::string> defined;
            for (const ParamSpec& ps : mi.params) {
                const json* def = nullptr;
                if (mc.contains(ps.name)) {
                    def = &mc.at(ps.name);
                } else if (!ps.default_value.is_null()) {
                    def = &ps.default_value;
                }
                if (def != nullptr) {
                    if (is_stored_form(*def)) {
                        throw ConfigError(mw + "." + ps.name,
                                          "a model parameter cannot be stored; define a stored "
                                          "variable under \"variables\" and use its name here");
                    }
                    define(d, mi.name + "." + ps.name, *def, mw + "." + ps.name);
                    defined.push_back(ps.name);
                }
            }
            const ModelContext ctx(mi.name, options, m_->vars, m_->frames, mw, defined,
                                   files_.get(), base_dir_);
            std::string key = "model:" + mi.name + ":" + options.dump() + ":";
            for (const auto& name : defined) {
                key += name + ",";
            }
            const auto found = block_keys_.find(key);
            if (found != block_keys_.end()) {
                d.blocks.push_back(found->second);
            } else {
                d.blocks.push_back(add_block(key, mi.type->create(ctx)));
            }
            if (const std::optional<NozzleSpec> nz = mi.type->nozzle()) {
                // A nozzle counts where its position is set and the model writes its flow.
                const VarRef flow = m_->vars.resolve(mi.name + "." + nz->mass_flow, mw);
                const Block& block = *m_->blocks[static_cast<std::size_t>(d.blocks.back())];
                const bool writes_flow =
                    std::any_of(block.writes().begin(), block.writes().end(),
                                [&](const VarRef& w) { return w.variable == flow.variable; });
                auto is_defined = [&](const std::string& n) {
                    return !n.empty() &&
                           std::find(defined.begin(), defined.end(), n) != defined.end();
                };
                if (writes_flow && is_defined(nz->position)) {
                    detail::NozzleSlots n;
                    n.mass_flow = flow;
                    n.position = m_->vars.resolve(mi.name + "." + nz->position, mw);
                    if (is_defined(nz->direction)) {
                        n.direction = m_->vars.resolve(mi.name + "." + nz->direction, mw);
                    }
                    if (is_defined(nz->exit_area)) {
                        n.exit_area = m_->vars.resolve(mi.name + "." + nz->exit_area, mw);
                    }
                    nozzles.push_back(n);
                    nozzle_key += mi.name + ",";
                }
            }
            if (mi.type->role() == ModelRole::force) {
                for (const OutputSpec& o : mi.outputs) {
                    if (o.name == "force") {
                        forces.push_back(m_->vars.resolve(mi.name + ".force", mw));
                        force_key += mi.name + ",";
                    } else if (o.name == "moment") {
                        moments.push_back(m_->vars.resolve(mi.name + ".moment", mw));
                        moment_key += mi.name + ",";
                    }
                }
            } else if (mi.type->role() == ModelRole::gravity) {
                gravity = true;
            } else if (mi.type->role() == ModelRole::perturbation) {
                accelerations.push_back(m_->vars.resolve(mi.name + ".acceleration", mw));
                acceleration_key += mi.name + ",";
            }
        }
        // The terms of the changing mass: in six degrees of freedom, with a nozzle.
        const bool with_variable_mass = prog.rotation && variable_mass && !nozzles.empty();
        if (with_variable_mass) {
            forces.push_back(m_->vars.resolve("motion.variable_mass_force", ""));
            force_key += "variable_mass,";
            moments.push_back(m_->vars.resolve("motion.variable_mass_moment", ""));
            moment_key += "variable_mass,";
        } else {
            for (const char* name : {"motion.variable_mass_force", "motion.variable_mass_moment"}) {
                const VarRef r = m_->vars.resolve(name, "");
                for (int k = 0; k < r.size; ++k) {
                    d.constants.emplace_back(r.offset + k, 0.0);
                }
            }
        }
        const std::string motion_key = prog.motion == MotionKind::rail   ? "rail"
                                       : prog.motion == MotionKind::held ? "held"
                                                                         : "free";
        d.blocks.push_back(
            add_block("eom:" + motion_key + ":" + force_key + (gravity ? "gravity" : "") + ":" +
                          acceleration_key,
                      detail::make_eom_block(m_->vars, m_->frames, forces, gravity, accelerations,
                                             prog.motion, "the equations of motion")));
        if (prog.rotation) {
            d.blocks.push_back(
                add_block("rotation:" + moment_key,
                          detail::make_rotation_block_6dof(m_->vars, m_->frames, moments,
                                                           !rotors_.empty())));
            if (!rotors_.empty()) {
                build_rotors(p, d);
            }
        }

        // The user's variables and vehicle properties.
        for (const UserVariable& u : user_vars_) {
            const json& def = u.definition[p];
            const std::string uw = pw + u.section + "." + u.key;
            if (u.stored) {
                if (u.integrated) {
                    const json rate =
                        (!def.is_null() && def.contains("rate"))
                            ? def.at("rate")
                            : (u.shape == Shape::scalar ? json(0.0) : json::array({0.0, 0.0, 0.0}));
                    define(d, u.name + ".rate", rate, uw + ".rate");
                }
            } else if (!def.is_null()) {
                define(d, u.name, def, uw);
            } else if (u.name == "vehicle.center_of_mass") {
                define(d, u.name, json::array({0.0, 0.0, 0.0}), uw);
            }
        }

        build_mass_properties(p, d, with_variable_mass);
        if (with_variable_mass) {
            d.blocks.push_back(
                add_block("variable_mass:" + nozzle_key,
                          std::make_unique<detail::VariableMassBlock>(m_->vars, nozzles)));
        }

        build_controllers(p, d, prog);

        // State derivatives.
        std::vector<VarRef> derivative_needs;
        for (const StateEntry& st : m_->states) {
            const std::string& name = m_->vars[st.variable].name;
            if ((name == "state.attitude" || name == "state.angular_velocity") && !prog.rotation) {
                prog.rate_offsets.push_back(-1); // held while the attitude follows a rule
                continue;
            }
            if (const auto ms = model_state_rates_.find(name); ms != model_state_rates_.end()) {
                const json& mc = models_[ms->second.first].config[p];
                if (mc.is_null() || !mc.value("active", true)) {
                    prog.rate_offsets.push_back(-1); // held while the model is off
                    continue;
                }
                const VarRef r = m_->vars.resolve(ms->second.second, "");
                prog.rate_offsets.push_back(r.offset);
                derivative_needs.push_back(r);
                continue;
            }
            std::string rate = name == "state.position"           ? "state.velocity"
                               : name == "state.velocity"         ? "motion.acceleration"
                               : name == "state.attitude"         ? "motion.attitude_rate"
                               : name == "state.angular_velocity" ? "motion.angular_acceleration"
                                                                  : name + ".rate";
            const VarRef r = m_->vars.resolve(rate, "");
            prog.rate_offsets.push_back(r.offset);
            derivative_needs.push_back(r);
        }

        // End conditions.
        const int last = static_cast<int>(cfg_.phases.size()) - 1;
        const int default_next = static_cast<int>(p) < last ? static_cast<int>(p) + 1 : -1;
        auto add_end = [&](const json& item, const std::string& w) {
            if (item.is_string()) {
                prog.ends.push_back(make_condition(item, w, default_next));
            } else if (item.is_object()) {
                check_keys(item, {"when", "next"}, w);
                if (!item.contains("when")) {
                    throw ConfigError(w, "needs \"when\": the condition");
                }
                int next = default_next;
                if (item.contains("next")) {
                    const std::string n = get_string(item.at("next"), w + ".next");
                    if (n == "end") {
                        next = -1;
                    } else {
                        next = -1;
                        for (std::size_t q = 0; q < cfg_.phases.size(); ++q) {
                            if (cfg_.phases[q].name == n) {
                                next = static_cast<int>(q);
                            }
                        }
                        if (next < 0) {
                            std::vector<std::string> names{"end"};
                            for (const auto& ph : cfg_.phases) {
                                names.push_back(ph.name);
                            }
                            throw ConfigError(w + ".next", "there is no phase named '" + n + "'." +
                                                               did_you_mean(n, names));
                        }
                    }
                }
                prog.ends.push_back(make_condition(item.at("when"), w + ".when", next));
            } else {
                throw ConfigError(w, "expected a condition, or {\"when\": ..., \"next\": ...}");
            }
        };
        const json& until = phase.until;
        if (until.is_array()) {
            for (std::size_t i = 0; i < until.size(); ++i) {
                add_end(until[i], index_path(pw + "until", i));
            }
        } else if (!until.is_null()) {
            add_end(until, pw + "until");
        }

        // Lua actions.
        if (!phase.lua_at_start.is_null()) {
            prog.lua_at_start = lua_function(phase.lua_at_start, pw + "lua_at_start");
        }
        if (!phase.lua_at_end.is_null()) {
            prog.lua_at_end = lua_function(phase.lua_at_end, pw + "lua_at_end");
        }
        if (s.contains("lua_after_step") && !s.at("lua_after_step").is_null()) {
            prog.lua_after_step = lua_function(s.at("lua_after_step"), pw + "lua_after_step");
        }

        // One-time assignments when the phase begins.
        if (!phase.at_start.is_null()) {
            prog.at_start = make_assignments(phase.at_start, pw + "at_start");
        }
        // Bodies that leave the vehicle as the phase begins.
        if (!phase.releases.is_null()) {
            prog.releases = make_releases(phase.releases, pw + "releases");
        }
        // Events.
        if (s.contains("events")) {
            const json& evs = s.at("events");
            const std::string ew = pw + "events";
            if (!evs.is_object()) {
                throw ConfigError(ew, "expected an object of named events");
            }
            for (const auto& item : evs.items()) {
                const std::string w = ew + "." + item.key();
                const json& ev = item.value();
                if (!ev.is_object()) {
                    throw ConfigError(w, "expected an object with \"when\"");
                }
                check_keys(ev, {"when", "set", "lua", "stop", "message", "active"}, w);
                if (ev.contains("active") && !ev.at("active").is_boolean()) {
                    throw ConfigError(w + ".active", "expected true or false");
                }
                if (!ev.value("active", true)) {
                    continue;
                }
                if (!ev.contains("when")) {
                    throw ConfigError(w, "an event needs \"when\": the condition that triggers it");
                }
                EventSpec spec;
                spec.name = item.key();
                spec.when = make_condition(ev.at("when"), w + ".when", -1);
                if (ev.contains("set")) {
                    spec.set = make_assignments(ev.at("set"), w + ".set");
                }
                if (ev.contains("lua")) {
                    spec.lua = lua_function(ev.at("lua"), w + ".lua");
                }
                if (ev.contains("stop")) {
                    if (!ev.at("stop").is_boolean()) {
                        throw ConfigError(w + ".stop", "expected true or false");
                    }
                    spec.ends_run = ev.at("stop").get<bool>();
                }
                if (ev.contains("message")) {
                    spec.message = get_string(ev.at("message"), w + ".message");
                }
                prog.events.push_back(std::move(spec));
            }
        }

        // The vehicle's envelope: leaving it is an event, logged or ending the run.
        if (cfg_.vehicle) {
            for (const VehicleInterface::Limit& limit : cfg_.vehicle->envelope) {
                for (const bool above : {false, true}) {
                    const double bound = above ? limit.max : limit.min;
                    if (!std::isfinite(bound)) {
                        continue;
                    }
                    const std::string number = shortest_text(bound);
                    EventSpec spec;
                    spec.name = "envelope";
                    spec.when = make_condition(
                        json(limit.variable + (above ? " > " : " < ") + number),
                        "the vehicle's envelope: " + limit.variable, -1);
                    spec.message = "outside the vehicle's envelope: " + limit.variable +
                                   (above ? " above " : " below ") + number;
                    spec.ends_run = cfg_.vehicle->stop_outside_envelope;
                    spec.fires_at_start = true;
                    prog.events.push_back(std::move(spec));
                }
            }
        }

        std::vector<VarRef> output_needs;
        for (const EventSpec& e : prog.events) {
            for (const VarRef& r : e.when.condition.reads()) {
                output_needs.push_back(r);
            }
            for (const Assignment& a : e.set) {
                for (const Expression& x : a.values) {
                    output_needs.insert(output_needs.end(), x.reads().begin(), x.reads().end());
                }
            }
        }
        for (const RecorderSpec& r : m_->recorders) {
            if (r.phases[p].active) {
                for (int slot : r.slots) {
                    output_needs.push_back(VarRef{-1, slot, 1, -1});
                }
            }
        }
        for (const EndCondition& e : prog.ends) {
            for (const VarRef& r : e.condition.reads()) {
                output_needs.push_back(r);
            }
        }
        for (const EndCondition& e : m_->stops) {
            for (const VarRef& r : e.condition.reads()) {
                output_needs.push_back(r);
            }
        }

        // Integrator.
        IntegratorSettings is;
        if (s.contains("integrator")) {
            const json& ij = s.at("integrator");
            const std::string iw = pw + "integrator";
            check_keys(ij,
                       {"method", "rtol", "atol", "tolerances", "step", "max_step", "initial_step"},
                       iw);
            if (ij.contains("method")) {
                is.method = get_string(ij.at("method"), iw + ".method");
            }
            if (ij.contains("rtol")) {
                is.rtol = get_number(ij.at("rtol"), iw + ".rtol");
            }
            if (ij.contains("atol")) {
                is.atol = get_number(ij.at("atol"), iw + ".atol");
            }
            if (ij.contains("step")) {
                is.step = number_in(ij.at("step"), "s", iw + ".step");
            }
            if (ij.contains("max_step")) {
                is.max_step = number_in(ij.at("max_step"), "s", iw + ".max_step");
            }
            if (ij.contains("initial_step")) {
                is.initial_step = number_in(ij.at("initial_step"), "s", iw + ".initial_step");
            }
        }
        // Tolerances per state, such as an absolute tolerance for positions in an Earth-centred
        // frame: {"state.position": {"atol": 1e-3, "rtol": 0}}.
        if (s.contains("integrator") && s.at("integrator").contains("tolerances")) {
            const json& tj = s.at("integrator").at("tolerances");
            const std::string tw = pw + "integrator.tolerances";
            if (!tj.is_object()) {
                throw ConfigError(tw, "expected an object such as {\"state.position\": "
                                      "{\"atol\": 0.001, \"rtol\": 0}}");
            }
            prog.atol.assign(static_cast<std::size_t>(m_->state_size), is.atol);
            prog.rtol.assign(static_cast<std::size_t>(m_->state_size), is.rtol);
            std::vector<std::string> state_names;
            for (const StateEntry& st : m_->states) {
                state_names.push_back(m_->vars[st.variable].name);
            }
            for (const auto& item : tj.items()) {
                const std::string ew = tw + "." + item.key();
                int position = 0;
                const StateEntry* entry = nullptr;
                for (const StateEntry& st : m_->states) {
                    if (m_->vars[st.variable].name == item.key()) {
                        entry = &st;
                        break;
                    }
                    position += st.size;
                }
                if (entry == nullptr) {
                    throw ConfigError(ew, "'" + item.key() +
                                              "' is not integrated, so it has no tolerance. The "
                                              "integrated variables are: " +
                                              join(state_names) + "." +
                                              did_you_mean(item.key(), state_names));
                }
                const json& v = item.value();
                if (!v.is_object()) {
                    throw ConfigError(ew, "expected {\"atol\": ..., \"rtol\": ...}");
                }
                check_keys(v, {"atol", "rtol"}, ew);
                for (int k = 0; k < entry->size; ++k) {
                    const auto slot = static_cast<std::size_t>(position + k);
                    if (v.contains("atol")) {
                        prog.atol[slot] = get_number(v.at("atol"), ew + ".atol");
                    }
                    if (v.contains("rtol")) {
                        prog.rtol[slot] = get_number(v.at("rtol"), ew + ".rtol");
                    }
                    if (!(prog.atol[slot] >= 0.0) || !(prog.rtol[slot] >= 0.0) ||
                        (prog.atol[slot] == 0.0 && prog.rtol[slot] == 0.0)) {
                        throw ConfigError(ew, "the tolerances must be non-negative and not both "
                                              "zero");
                    }
                }
            }
        }
        prog.method = find_method(is.method);
        if (prog.method == nullptr) {
            throw ConfigError(pw + "integrator.method",
                              "unknown method '" + is.method +
                                  "'. Available: " + join(method_names()) + "." +
                                  did_you_mean(is.method, method_names()));
        }
        try {
            RungeKutta check(*prog.method, is, 1);
        } catch (const std::invalid_argument& e) {
            throw ConfigError(pw + "integrator", e.what());
        }
        prog.integrator = is;

        // Schedule.
        std::vector<char> provided(static_cast<std::size_t>(m_->vars.value_count()), 0);
        for (int id = 0; id < m_->vars.count(); ++id) {
            const VariableInfo& info = m_->vars[id];
            if (info.origin == Origin::stored) {
                for (int k = 0; k < size_of(info.shape); ++k) {
                    provided[static_cast<std::size_t>(info.offset + k)] = 1;
                }
            }
        }
        for (const auto& [slot, value] : d.constants) {
            provided[static_cast<std::size_t>(slot)] = 1;
        }
        for (int slot : d.zero_slots) {
            provided[static_cast<std::size_t>(slot)] = 1;
        }
        std::sort(d.blocks.begin(), d.blocks.end());
        d.blocks.erase(std::unique(d.blocks.begin(), d.blocks.end()), d.blocks.end());

        ScheduleInputs in;
        for (int b : d.blocks) {
            in.blocks.push_back(m_->blocks[static_cast<std::size_t>(b)].get());
        }
        in.derivative_needs = derivative_needs;
        in.output_needs = output_needs;
        in.is_provided = [&provided](int slot) {
            return provided[static_cast<std::size_t>(slot)] != 0;
        };
        in.on_missing = [&](int slot, const std::string& needed_by) {
            report_missing(p, slot, needed_by);
        };
        // Forces may depend on the accelerations (aero.alpha_rate, added mass): such a loop is
        // solved where it is evaluated.
        for (const char* name :
             {"motion.acceleration", "motion.specific_force", "motion.angular_acceleration"}) {
            in.torn.push_back(m_->vars.resolve(name, ""));
        }
        Schedule sched;
        try {
            sched = make_schedule(in, m_->vars);
        } catch (const ConfigError& e) {
            if (e.where().empty()) {
                throw ConfigError("phase '" + phase.name + "'", e.message());
            }
            throw;
        }
        // The blocks of a loop become one block that solves it.
        auto with_loops = [&](const std::vector<int>& list, std::vector<const Block*>& out) {
            std::size_t i = 0;
            while (i < list.size()) {
                const Schedule::Loop* loop = nullptr;
                for (const Schedule::Loop& l : sched.loops) {
                    if (l.blocks.front() == list[i]) {
                        loop = &l;
                    }
                }
                if (loop == nullptr) {
                    out.push_back(in.blocks[static_cast<std::size_t>(list[i])]);
                    ++i;
                    continue;
                }
                std::vector<const Block*> members;
                std::string key = "loop:";
                for (const int b : loop->blocks) {
                    members.push_back(in.blocks[static_cast<std::size_t>(b)]);
                    key += std::to_string(d.blocks[static_cast<std::size_t>(b)]) + ",";
                }
                for (const int unknown : loop->unknowns) {
                    key += ":" + std::to_string(unknown);
                }
                const int index =
                    add_block(key, make_loop_block(std::move(members), loop->unknowns, m_->vars));
                out.push_back(m_->blocks[static_cast<std::size_t>(index)].get());
                i += loop->blocks.size();
            }
        };
        with_loops(sched.derivative, prog.derivative);
        with_loops(sched.output, prog.output);

        // Blocks nothing needs but whose results can still be read: those whose inputs are all
        // available in this phase.
        std::vector<char> scheduled(in.blocks.size(), 0);
        for (int i : sched.derivative) {
            scheduled[static_cast<std::size_t>(i)] = 1;
        }
        for (int i : sched.output) {
            scheduled[static_cast<std::size_t>(i)] = 1;
        }
        std::vector<VarRef> extra_needs;
        for (std::size_t b = 0; b < in.blocks.size(); ++b) {
            if (scheduled[b] != 0) {
                continue;
            }
            ScheduleInputs probe = in;
            probe.derivative_needs.clear();
            probe.output_needs = in.blocks[b]->writes();
            probe.on_missing = nullptr;
            try {
                (void)make_schedule(probe, m_->vars);
                extra_needs.insert(extra_needs.end(), probe.output_needs.begin(),
                                   probe.output_needs.end());
            } catch (const ConfigError&) {
                // Its inputs are missing in this phase; reading its outputs gives an error.
            }
        }
        ScheduleInputs all = in;
        all.derivative_needs.clear();
        all.output_needs = extra_needs;
        const Schedule extra = make_schedule(all, m_->vars);
        for (int i : extra.output) {
            if (scheduled[static_cast<std::size_t>(i)] == 0) {
                prog.extra.push_back(in.blocks[static_cast<std::size_t>(i)]);
            }
        }
        prog.available = provided;
        for (const auto* list : {&prog.derivative, &prog.output, &prog.extra}) {
            for (const Block* b : *list) {
                for (const VarRef& w : b->writes()) {
                    for (int k = 0; k < w.size; ++k) {
                        prog.available[static_cast<std::size_t>(w.offset + k)] = 1;
                    }
                }
            }
        }
        // Blocks whose inputs are all constant in this phase need to run only when it starts.
        std::vector<char> constant(static_cast<std::size_t>(m_->vars.value_count()), 0);
        for (const auto& [slot, value] : d.constants) {
            constant[static_cast<std::size_t>(slot)] = 1;
        }
        for (int slot : d.zero_slots) {
            constant[static_cast<std::size_t>(slot)] = 1;
        }
        auto all_constant = [&](const Block* b) {
            for (const VarRef& r : b->reads()) {
                for (int k = 0; k < r.size; ++k) {
                    if (constant[static_cast<std::size_t>(r.offset + k)] == 0) {
                        return false;
                    }
                }
            }
            return true;
        };
        for (auto* list : {&prog.derivative, &prog.output, &prog.extra}) {
            std::vector<const Block*> keep;
            for (const Block* b : *list) {
                if (all_constant(b)) {
                    prog.entry.push_back(b);
                    for (const VarRef& w : b->writes()) {
                        for (int k = 0; k < w.size; ++k) {
                            constant[static_cast<std::size_t>(w.offset + k)] = 1;
                        }
                    }
                } else {
                    keep.push_back(b);
                }
            }
            *list = std::move(keep);
        }
        for (const Block* b : prog.derivative) {
            b->time_breakpoints(m_->time_slot, m_->phase_time_slot, prog.breakpoints_absolute,
                                prog.breakpoints_relative);
            for (const VarRef& k : b->kinks()) {
                prog.kinks.push_back(k.offset);
            }
        }
        for (auto* list : {&prog.breakpoints_absolute, &prog.breakpoints_relative}) {
            std::sort(list->begin(), list->end());
            list->erase(std::unique(list->begin(), list->end()), list->end());
        }
        prog.constants = std::move(d.constants);
        prog.zero_slots = std::move(d.zero_slots);
        m_->phases.push_back(std::move(prog));
    }

    /// A value assigned once: a number, an expression, or with `unit` (the unit of what it is
    /// assigned to) a value with a unit, {"value": 10, "unit": "deg"}.
    Expression assignment_value(const json& value, const std::string& where,
                                const std::optional<std::string>& unit = std::nullopt) {
        if (value.is_number()) {
            return Expression::constant(value.get<double>());
        }
        if (unit && has_unit(value)) {
            return Expression::constant(number_in(value, *unit, where));
        }
        if (value.is_string()) {
            return Expression::compile(value.get<std::string>(), m_->vars, where);
        }
        throw ConfigError(where,
                          "expected a number or an expression, found " + describe_type(value));
    }

    /// The shortest text that reads back as the same number.
    static std::string shortest_text(double x) {
        for (int digits = 6; digits <= 17; ++digits) {
            char buffer[40];
            std::snprintf(buffer, sizeof buffer, "%.*g", digits, x);
            if (std::strtod(buffer, nullptr) == x) {
                return buffer;
            }
        }
        return std::to_string(x);
    }

    /// "releases": [{"name", "vehicle", "profile", "position", "parameters"}].
    std::vector<ReleaseSpec> make_releases(const json& list, const std::string& where) {
        if (!list.is_array()) {
            throw ConfigError(where, "expected a list of released bodies, such as [{\"name\": "
                                     "\"first_stage\", \"vehicle\": \"stage1.jsonc\", "
                                     "\"position\": [-12, 0, 0]}]");
        }
        std::vector<ReleaseSpec> out;
        for (std::size_t i = 0; i < list.size(); ++i) {
            const std::string w = index_path(where, i);
            const json& r = list[i];
            if (!r.is_object()) {
                throw ConfigError(w, "expected an object with the body's \"name\"");
            }
            check_keys(r, {"name", "vehicle", "profile", "position", "parameters"}, w);
            ReleaseSpec spec;
            spec.where = w;
            if (!r.contains("name")) {
                throw ConfigError(w, "a released body needs a \"name\"");
            }
            spec.name = get_string(r.at("name"), w + ".name");
            for (const ReleaseSpec& other : out) {
                if (other.name == spec.name) {
                    throw ConfigError(w + ".name", "this phase already releases a body named '" +
                                                       spec.name + "'");
                }
            }
            if (r.contains("vehicle")) {
                spec.vehicle = get_string(r.at("vehicle"), w + ".vehicle");
            }
            if (r.contains("profile")) {
                spec.profile = get_string(r.at("profile"), w + ".profile");
            }
            if (r.contains("position")) {
                const json& p = r.at("position");
                if (!p.is_array() || p.size() != 3) {
                    throw ConfigError(w + ".position",
                                      "expected the body's centre of mass, body frame from the "
                                      "vehicle's reference point: three numbers or expressions");
                }
                for (std::size_t k = 0; k < 3; ++k) {
                    spec.position[k] =
                        assignment_value(p[k], index_path(w + ".position", k), "m");
                }
                spec.at_center_of_mass = false;
            }
            if (r.contains("parameters")) {
                const json& ps = r.at("parameters");
                if (!ps.is_object()) {
                    throw ConfigError(w + ".parameters",
                                      "expected an object of the body's parameters and their "
                                      "values, numbers or expressions");
                }
                for (const auto& item : ps.items()) {
                    spec.parameters.emplace_back(
                        item.key(),
                        assignment_value(item.value(), w + ".parameters." + item.key()));
                }
            }
            out.push_back(std::move(spec));
        }
        return out;
    }

    std::vector<Assignment> make_assignments(const json& set, const std::string& where) {
        if (!set.is_object()) {
            throw ConfigError(where, "expected an object of assignments, such as "
                                     "{\"vehicle.mass\": \"vehicle.mass - 12\"}");
        }
        std::vector<Assignment> out;
        for (const auto& item : set.items()) {
            const std::string w = where + "." + item.key();
            const VarRef r = m_->vars.resolve(item.key(), w);
            const VariableInfo& info = m_->vars[r.variable];
            if (r.offset == m_->time_slot || r.offset == m_->phase_time_slot) {
                throw ConfigError(w, "the time cannot be assigned");
            }
            if (info.origin == Origin::computed) {
                throw ConfigError(w, "'" + item.key() +
                                         "' is computed by a model and cannot be assigned");
            }
            if (info.origin == Origin::defined) {
                throw ConfigError(
                    w, "'" + item.key() +
                           "' is defined, so a one-time assignment would be overwritten at once. "
                           "Either give it a new definition in this phase, or declare it as "
                           "stored ({\"initial\": ...}).");
            }
            Assignment a;
            a.where = w;
            if (r.size == 1) {
                a.slots.push_back(r.offset);
                a.values.push_back(assignment_value(item.value(), w, info.unit));
            } else {
                const json list = without_unit(item.value(), info.unit, w, "'" + item.key() + "'");
                if (!list.is_array() || static_cast<int>(list.size()) != r.size) {
                    throw ConfigError(w, "'" + item.key() + "' has " + std::to_string(r.size) +
                                             " values; give a list of " + std::to_string(r.size) +
                                             ", or assign one component such as " + item.key() +
                                             ".x");
                }
                for (int k = 0; k < r.size; ++k) {
                    const auto uk = static_cast<std::size_t>(k);
                    a.slots.push_back(r.offset + k);
                    a.values.push_back(assignment_value(list[uk], index_path(w, uk), info.unit));
                }
            }
            out.push_back(std::move(a));
        }
        return out;
    }

    [[noreturn]] void report_missing(std::size_t p, int slot, const std::string& needed_by) {
        const std::string where = "phase '" + cfg_.phases[p].name + "'";
        // Find the variable that owns the slot.
        int var = -1;
        for (int id = 0; id < m_->vars.count(); ++id) {
            const VariableInfo& info = m_->vars[id];
            if (slot >= info.offset && slot < info.offset + size_of(info.shape)) {
                var = id;
                break;
            }
        }
        const std::string name = m_->vars.name_of_slot(slot);
        if (const auto it = phase_unavailable_.find({p, var}); it != phase_unavailable_.end()) {
            throw ConfigError(where, name + " is needed by " + needed_by + ", but " + it->second);
        }
        if (const auto it = unavailable_.find(var); it != unavailable_.end()) {
            throw ConfigError(where, name + " is needed by " + needed_by + ", but " + it->second);
        }
        const std::string head = name + " is needed by " + needed_by + ", but ";
        const auto note = notes_.find(var);
        if (note != notes_.end()) {
            const VariableNote& n = note->second;
            switch (n.kind) {
            case VariableNote::Kind::model_param:
                throw ConfigError(where, head + "it is not set. Set \"" + n.key + "\" in model '" +
                                             n.owner + "'.");
            case VariableNote::Kind::model_output:
                throw ConfigError(where,
                                  head + "model '" + n.owner +
                                      "' does not compute it with its current "
                                      "parameters." +
                                      (n.key == "mass_flow"
                                           ? " Set \"propellant_flow\" or \"specific_impulse\"."
                                           : ""));
            case VariableNote::Kind::vehicle:
                throw ConfigError(where,
                                  head + "it is not set. Set \"" + n.key + "\" under \"vehicle\".");
            case VariableNote::Kind::motion:
                throw ConfigError(where, head + "it is not set. Give \"" + n.key +
                                             "\" in \"motion\", with \"attitude\": \"command\".");
            case VariableNote::Kind::user:
                throw ConfigError(where, head + "it is not defined in this phase.");
            default:
                break;
            }
        }
        throw ConfigError(where, head + "nothing computes or defines it here");
    }

    void finish() {
        int cache = 0;
        int memory = 0;
        for (auto& b : m_->blocks) {
            b->set_cache_offset(cache);
            cache += b->cache_size();
            b->set_memory_offset(memory);
            memory += b->memory_size();
        }
        m_->cache_size = cache;
        m_->memory_size = memory;
        // Lua: compile and check the scripts and every function, once.
        if (lua_->used()) {
            lua_->prepare(m_->vars);
            m_->lua = lua_;
        }
        // A Lua action may end the run with flukt.stop.
        bool ends = !m_->stops.empty() || lua_actions_;
        for (const PhaseProgram& p : m_->phases) {
            for (const EndCondition& e : p.ends) {
                ends = ends || e.next < 0;
            }
        }
        m_->can_end = ends;
        m_->unavailable_reason.assign(static_cast<std::size_t>(m_->vars.count()), std::string{});
        for (const auto& [id, reason] : unavailable_) {
            m_->unavailable_reason[static_cast<std::size_t>(id)] = reason;
        }
        m_->resolved = cfg_.to_json();
        if (m_->frames.orientation) {
            json& r = m_->resolved["run"];
            const std::string mode(to_string(m_->frames.orientation->mode()));
            const std::string key = orientation_key_.substr(4); // without "run."
            if (!r.contains(key)) {
                r[key] = mode;
            } else if (r[key].is_object()) {
                r[key]["mode"] = mode;
            }
        }
        m_->provenance = detail::make_provenance(
            m_->resolved, recorder_->files(), cfg_.vehicle ? cfg_.vehicle->record : json());
        // The plugins whose types the flight uses.
        json plugins = json::array();
        std::set<std::string> seen;
        auto add_plugin = [&](const PluginInfo* p) {
            if (p != nullptr && seen.insert(p->name).second) {
                plugins.push_back({{"name", p->name},
                                   {"version", p->version},
                                   {"file", p->file},
                                   {"sha256", p->sha256}});
            }
        };
        for (const ModelInfo& mi : models_) {
            add_plugin(mi.type->plugin());
        }
        for (const ControllerInfo& ci : controllers_) {
            if (ci.type != nullptr) {
                add_plugin(ci.type->plugin());
            }
        }
        if (!plugins.empty()) {
            m_->provenance["plugins"] = std::move(plugins);
        }
        m_->resolved["provenance"] = m_->provenance;
        finish_vehicle();
    }

    /// The vehicle file's outputs must exist; its parameters are checked against their ranges
    /// whenever a run starts.
    void finish_vehicle() {
        if (!cfg_.vehicle) {
            return;
        }
        std::vector<std::string> names;
        for (int i = 0; i < m_->vars.count(); ++i) {
            names.push_back(m_->vars[i].name);
        }
        for (const auto& [name, description] : cfg_.vehicle->outputs) {
            if (!m_->vars.try_resolve(name)) {
                throw ConfigError("vehicle outputs",
                                  "the vehicle file lists the output '" + name +
                                      "', which is not a variable of this flight." +
                                      did_you_mean(name, names));
            }
        }
        for (const VehicleInterface::Parameter& p : cfg_.vehicle->parameters) {
            if (std::isinf(p.min) && std::isinf(p.max)) {
                continue;
            }
            const VarRef r = m_->vars.resolve(p.name, "vehicle parameters");
            m_->parameter_ranges.push_back({p.name, p.unit, r.offset, p.min, p.max});
        }
    }

    static bool ends_with_key(const std::string& key, std::string_view last) {
        return key == last || (key.size() > last.size() &&
                               key.compare(key.size() - last.size(), last.size(), last) == 0 &&
                               key[key.size() - last.size() - 1] == '.');
    }

    /// The shape of a vehicle property, or of a part's property ("parts.<name>.inertia").
    static Shape vehicle_shape(const std::string& key) {
        if (key.starts_with("rotors.")) {
            return ends_with_key(key, "axis") || ends_with_key(key, "position") ? Shape::vec3
                                                                                : Shape::scalar;
        }
        if (ends_with_key(key, "center_of_mass")) {
            return Shape::vec3;
        }
        if (ends_with_key(key, "inertia")) {
            return Shape::mat3;
        }
        return Shape::scalar;
    }

    static std::string join(const std::vector<std::string>& items) {
        std::string out;
        for (const auto& i : items) {
            out += (out.empty() ? "" : ", ") + i;
        }
        return out;
    }

    static void check_keys_list(const json& object, const std::vector<std::string_view>& allowed,
                                const std::string& where) {
        for (const auto& item : object.items()) {
            if (std::find(allowed.begin(), allowed.end(), item.key()) == allowed.end()) {
                std::vector<std::string> names(allowed.begin(), allowed.end());
                throw ConfigError(where, "unknown key '" + item.key() + "'." +
                                             did_you_mean(item.key(), names) +
                                             " Allowed keys: " + join(names) + ".");
            }
        }
    }

    const ResolvedConfig& cfg_;
    std::string base_dir_;
    std::shared_ptr<const ModelRegistry> registry_;
    std::shared_ptr<const FileProvider> files_;
    std::shared_ptr<detail::RecordingFileProvider> recorder_;
    std::shared_ptr<Model> m_;
    std::map<std::string, int> block_keys_;
    /// Model states: the state's name, its model and the name of its rate.
    std::map<std::string, std::pair<std::size_t, std::string>> model_state_rates_;
    std::shared_ptr<LuaSetup> lua_ = std::make_shared<LuaSetup>();
    std::shared_ptr<const Callbacks> callbacks_;
    std::vector<std::string> external_inputs_;
    std::optional<std::vector<std::string>> allowed_lua_libraries_;
    std::vector<ControllerInfo> controllers_;
    std::map<std::string, std::shared_ptr<const Controller>> controller_keys_;
    bool lua_actions_ = false;
    std::vector<ModelInfo> models_;
    std::vector<UserVariable> user_vars_;
    std::vector<json> recorder_config_;
    std::map<int, std::string> unavailable_;
    std::map<int, VariableNote> notes_;
    bool has_atmosphere_ = false;
    double seed_ = 1.0; ///< run.seed: the starting value of random.seed.
    bool has_wind_ = false;
    bool has_6dof_ = false;
    bool has_parts_ = false;
    std::vector<PartInfo> parts_;
    std::vector<RotorInfo> rotors_;
    /// Why a variable is not available in one phase: (phase, variable) to the reason.
    std::map<std::pair<std::size_t, int>, std::string> phase_unavailable_;
};

} // namespace

namespace {

/// Whether `where` points into the entry `name` of `section` (as "models.thrust.cd" or
/// "phase 'boost': models.thrust").
bool points_into(const std::string& where, const std::string& section, const std::string& name) {
    const std::string key = section + "." + name;
    for (std::size_t pos = where.find(key); pos != std::string::npos;
         pos = where.find(key, pos + 1)) {
        const bool starts = pos == 0 || where[pos - 1] == '.' || where[pos - 1] == ' ';
        const std::size_t end = pos + key.size();
        const bool ends = end == where.size() || where[end] == '.' || where[end] == '[';
        if (starts && ends) {
            return true;
        }
    }
    return false;
}

/// A problem found after the vehicle file was merged in, with where in the vehicle file the
/// setting it concerns comes from.
ConfigError located_in_vehicle(const ConfigError& e, const PreparedConfig& p) {
    const std::string& where = e.where();
    const std::string file = p.vehicle->record.at("file").get<std::string>();
    for (const char* section : {"variables", "models", "controllers", "events"}) {
        for (const std::string& name : p.vehicle_names) {
            if (points_into(where, section, name)) {
                return ConfigError(where, e.message() + " (set in the vehicle file '" + file +
                                              "', or changed by this configuration)");
            }
        }
    }
    if (where.starts_with("setup.vehicle") || where.find(": vehicle.") != std::string::npos) {
        return ConfigError(where, e.message() + " (the vehicle section comes from the vehicle "
                                                "file '" + file + "')");
    }
    if (!p.profile.empty() && (where.starts_with("phase '") || where.starts_with("phases["))) {
        return ConfigError(where, e.message() + " (the phase is from the profile '" + p.profile +
                                      "' of the vehicle file '" + file + "')");
    }
    return e;
}

} // namespace

std::span<const std::string_view> reserved_name_groups() noexcept {
    return reserved_prefixes;
}

std::shared_ptr<const Model> build_model(const json& config, const std::string& base_dir,
                                         const SetupOptions& options) {
    SetupOptions opt = options;
    if (!opt.registry) {
        opt.registry = ModelRegistry::with_builtins();
    }
    const DiskFileProvider disk;
    const FileProvider& files = opt.files ? *opt.files : disk;
    const PreparedConfig prepared = prepare_configuration(config, base_dir, files, *opt.registry);
    check_plugins(prepared.config.value("plugins", json()), *opt.registry, "plugins");
    try {
        ResolvedConfig resolved = resolve_config(prepared.config);
        resolved.files = prepared.files;
        resolved.vehicle = prepared.vehicle;
        Builder b(resolved, base_dir, opt);
        return b.build();
    } catch (const ConfigError& e) {
        if (!prepared.vehicle) {
            throw;
        }
        throw located_in_vehicle(e, prepared);
    }
}

} // namespace flukt

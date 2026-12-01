// The JavaScript interface of Flukt, for the browser and Node.js (Emscripten, embind).
//
//   import createFlukt from "./flukt.js";
//   const flukt = await createFlukt();
//   const model = flukt.Model.fromText(text, { files: { "data/cd.csv": csv } });
//   const sim = model.simulation();
//   sim.run();
//   const track = sim.results("trajectory");   // { columns, units, data: { name: Float64Array } }
//   sim.delete(); model.delete();               // objects from C++ must be deleted
//
// Errors in a configuration or a call become JavaScript Errors with Flukt's message.
//
// The build also writes TypeScript definitions of the module, flukt.d.ts (--emit-tsd). The
// values passed as `val` have types of their own below, so that the definitions say what they
// hold instead of `any`.

#include <flukt/flukt.hpp>
#include <flukt/sim/callbacks.hpp>

#include <algorithm>
#include <cmath>
#include <emscripten/bind.h>
#include <emscripten/val.h>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using emscripten::val;

namespace {

// JavaScript values with a TypeScript type, registered under it in EMSCRIPTEN_BINDINGS. They are
// plain `val`s at run time.
EMSCRIPTEN_DECLARE_VAL_TYPE(Options)
EMSCRIPTEN_DECLARE_VAL_TYPE(CheckOptions)
EMSCRIPTEN_DECLARE_VAL_TYPE(Configuration)
EMSCRIPTEN_DECLARE_VAL_TYPE(StartValues)
EMSCRIPTEN_DECLARE_VAL_TYPE(ValueIn)
EMSCRIPTEN_DECLARE_VAL_TYPE(ValueOut)
EMSCRIPTEN_DECLARE_VAL_TYPE(Values)
EMSCRIPTEN_DECLARE_VAL_TYPE(Names)
EMSCRIPTEN_DECLARE_VAL_TYPE(OptionalNames)
EMSCRIPTEN_DECLARE_VAL_TYPE(OptionalName)
EMSCRIPTEN_DECLARE_VAL_TYPE(OptionalBoolean)
EMSCRIPTEN_DECLARE_VAL_TYPE(Status)
EMSCRIPTEN_DECLARE_VAL_TYPE(Recording)
EMSCRIPTEN_DECLARE_VAL_TYPE(RecordingFile)
EMSCRIPTEN_DECLARE_VAL_TYPE(Events)
EMSCRIPTEN_DECLARE_VAL_TYPE(GroupEvents)
EMSCRIPTEN_DECLARE_VAL_TYPE(Statistics)
EMSCRIPTEN_DECLARE_VAL_TYPE(Copy)
EMSCRIPTEN_DECLARE_VAL_TYPE(VariableList)
EMSCRIPTEN_DECLARE_VAL_TYPE(Reference)
EMSCRIPTEN_DECLARE_VAL_TYPE(SchemaKind)
EMSCRIPTEN_DECLARE_VAL_TYPE(Schema)

[[noreturn]] void throw_js(const std::string& message) {
    val::global("Error").new_(message).throw_();
    // throw_ does not return.
    std::abort();
}

/// Throws a configuration error as a JavaScript Error with Flukt's message and its place as data,
/// in `error.place`: `where` as Flukt writes it; `line` and `column` for text that is not valid
/// JSON; and, with the configuration as written, `pointer` (a JSON pointer) and `exact`. They are
/// in an object of their own because some engines give errors properties of their own: in
/// Safari, every Error has a `line` and a `column` of the script that made it.
[[noreturn]] void throw_config_error(const flukt::ConfigError& e, const flukt::json* config) {
    val place = val::object();
    place.set("where", e.where());
    if (const auto* syntax = dynamic_cast<const flukt::JsonSyntaxError*>(&e)) {
        place.set("line", syntax->line());
        place.set("column", syntax->column());
    }
    if (config != nullptr) {
        const flukt::ConfigPlace found = flukt::place_in_configuration(e.where(), *config);
        place.set("pointer", found.pointer);
        place.set("exact", found.exact);
    }
    val error = val::global("Error").new_(std::string(e.what()));
    error.set("place", place);
    error.throw_();
    std::abort();
}

/// Runs `body`, turning C++ exceptions into JavaScript Errors; configuration errors are placed
/// in `config` if it is given.
template <class Body>
auto guarded(Body&& body, const flukt::json* config = nullptr) -> decltype(body()) {
    try {
        return body();
    } catch (const flukt::ConfigError& e) {
        throw_config_error(e, config);
    } catch (const std::exception& e) {
        throw_js(e.what());
    }
}

/// A value of Flukt's JSON as a JavaScript value.
val to_js(const flukt::json& j) {
    return val::global("JSON").call<val>("parse", j.dump());
}

val to_array(const std::vector<double>& v) {
    val out = val::array();
    for (double x : v) {
        out.call<void>("push", x);
    }
    return out;
}

val to_float64(const std::vector<double>& v) {
    // A copy, since a view into the module's memory moves when the memory grows.
    return val::global("Float64Array")
        .new_(emscripten::typed_memory_view(v.size(), v.data()))
        .call<val>("slice");
}

Names to_names(const std::vector<std::string>& names) {
    val out = val::array();
    for (const std::string& n : names) {
        out.call<void>("push", n);
    }
    return Names(out);
}

/// A recording's columns, units, number of rows and data, column by column; the rows from
/// `first` on.
Recording to_recording(const flukt::Recording& r, std::size_t first = 0) {
    first = std::min(first, r.rows());
    val columns = val::array();
    val units = val::array();
    val data = val::object();
    for (std::size_t c = 0; c < r.columns.size(); ++c) {
        columns.call<void>("push", r.columns[c]);
        units.call<void>("push", r.units[c]);
        const std::vector<double>& column = r.data[c];
        // A copy, since a view into the module's memory moves when the memory grows.
        data.set(r.columns[c], val::global("Float64Array")
                                   .new_(emscripten::typed_memory_view(column.size() - first,
                                                                       column.data() + first))
                                   .call<val>("slice"));
    }
    val out = val::object();
    out.set("columns", columns);
    out.set("units", units);
    out.set("data", data);
    out.set("rows", static_cast<double>(r.rows() - first));
    return Recording(out);
}

bool is_given(const val& v) {
    return !v.isUndefined() && !v.isNull();
}

/// What a controller written in JavaScript receives; valid only during the call.
class ControllerContext {
public:
    explicit ControllerContext(flukt::ActionContext* c) : c_(c) {}
    double time() const { return c_->time(); }
    std::string phase() const { return c_->phase(); }
    ValueOut get(const std::string& name) const {
        return guarded([&] {
            const std::vector<double> v = c_->get_values(name);
            return ValueOut(v.size() == 1 ? val(v[0]) : to_array(v));
        });
    }
    void set(const std::string& name, ValueIn value) {
        guarded([&] {
            if (value.isNumber()) {
                c_->set(name, value.as<double>());
            } else {
                c_->set_values(name, emscripten::vecFromJSArray<double>(value));
            }
        });
    }
    void log(const std::string& text) { c_->log(text); }
    void stop(const std::string& reason) { c_->stop(reason); }

private:
    flukt::ActionContext* c_;
};

flukt::SetupOptions setup_options(val options) {
    flukt::SetupOptions o;
    if (options.isUndefined() || options.isNull()) {
        return o;
    }
    const val object = val::global("Object");
    if (options.hasOwnProperty("files")) {
        auto files = std::make_shared<flukt::MemoryFileProvider>();
        // Each file is text, which embind passes as UTF-8, or bytes in a Uint8Array, passed as
        // they are: files that are not text, such as JPL's ephemerides, come as bytes.
        const val entries = object.call<val>("entries", options["files"]);
        const int n = entries["length"].as<int>();
        for (int i = 0; i < n; ++i) {
            files->add(entries[i][0].as<std::string>(), entries[i][1].as<std::string>());
        }
        o.files = files;
    }
    auto callbacks = std::make_shared<flukt::Callbacks>();
    if (options.hasOwnProperty("functions")) {
        const val entries = object.call<val>("entries", options["functions"]);
        const int n = entries["length"].as<int>();
        for (int i = 0; i < n; ++i) {
            const val fn = entries[i][1];
            callbacks->functions[entries[i][0].as<std::string>()] =
                [fn](std::span<const double> inputs) {
                val args = val::array();
                for (const double x : inputs) {
                    args.call<void>("push", x);
                }
                return fn(args).as<double>();
            };
        }
    }
    if (options.hasOwnProperty("controllers")) {
        const val entries = object.call<val>("entries", options["controllers"]);
        const int n = entries["length"].as<int>();
        for (int i = 0; i < n; ++i) {
            const val fn = entries[i][1];
            callbacks->controllers[entries[i][0].as<std::string>()] =
                [fn](flukt::ActionContext& context) {
                    ControllerContext c(&context);
                    const val next = fn(val(&c, emscripten::allow_raw_pointers()));
                    return next.isNumber() ? next.as<double>()
                                           : std::numeric_limits<double>::quiet_NaN();
                };
        }
    }
    if (!callbacks->functions.empty() || !callbacks->controllers.empty()) {
        o.callbacks = callbacks;
    }
    return o;
}

std::string base_dir(val options) {
    if (!options.isUndefined() && !options.isNull() && options.hasOwnProperty("baseDir")) {
        return options["baseDir"].as<std::string>();
    }
    return {};
}

class Simulation {
public:
    explicit Simulation(flukt::Simulation s) : s_(std::move(s)) {}

    Status run() {
        return guarded([&] { return status_of(s_.run()); });
    }
    Status advance_to(double t) {
        return guarded([&] { return status_of(s_.advance_to(t)); });
    }
    Status advance_by(double dt) {
        return guarded([&] { return status_of(s_.advance_by(dt)); });
    }
    Status step() {
        return guarded([&] { return status_of(s_.step()); });
    }
    void initialize() {
        guarded([&] { s_.initialize(); });
    }
    double time() const { return s_.time(); }
    std::string phase() const {
        return guarded([&] { return s_.phase(); });
    }
    Status status() const { return status_of(s_.status()); }
    std::string message() const { return s_.status().message; }

    double get(const std::string& name) const {
        return guarded([&] { return s_.get(name); });
    }
    Values get_values(const std::string& name) const {
        return guarded([&] { return Values(to_float64(s_.get_values(name))); });
    }
    void set(const std::string& name, ValueIn value) {
        guarded([&] {
            if (value.isNumber()) {
                s_.set(name, value.as<double>());
            } else {
                s_.set_values(name, emscripten::vecFromJSArray<double>(value));
            }
        });
    }
    Names variables() const { return to_names(s_.model().vars.names()); }
    VariableList variable_info() const {
        return VariableList(to_js(flukt::variable_list(s_.model().vars)));
    }

    Names recorder_names() const { return to_names(s_.recorder_names()); }
    Recording results(const std::string& recorder) const {
        return guarded([&] { return to_recording(s_.results(recorder)); });
    }
    /// The rows from `first` on, for following a recording as a run goes on.
    Recording results_from(const std::string& recorder, double first) const {
        return guarded([&] {
            if (!(first >= 0) || first != std::floor(first)) {
                throw flukt::Error("the first row is a whole number of at least 0, not " +
                                   std::to_string(first));
            }
            return to_recording(s_.results(recorder), static_cast<std::size_t>(first));
        });
    }
    std::string csv(const std::string& recorder) const {
        return guarded([&] { return s_.csv(recorder); });
    }
    /// The recording in a format: "json" or "csv" as a string, "parquet" or "mat" as a
    /// Uint8Array (for a download).
    RecordingFile recording(const std::string& recorder, const std::string& format) const {
        return guarded([&] {
            const flukt::FileFormat f = flukt::format_named(format);
            const std::string content = s_.recording(recorder, f);
            if (flukt::is_text(f)) {
                return RecordingFile(val(content));
            }
            return RecordingFile(
                val::global("Uint8Array")
                    .new_(emscripten::typed_memory_view(
                        content.size(), reinterpret_cast<const unsigned char*>(content.data())))
                    .call<val>("slice"));
        });
    }
    std::string releases() const { return s_.releases().dump(2); }
    Events events() const {
        val out = val::array();
        for (const flukt::LogEntry& e : s_.events()) {
            val entry = val::object();
            entry.set("time", e.time);
            entry.set("phase", e.phase);
            entry.set("text", e.text);
            out.call<void>("push", entry);
        }
        return Events(out);
    }
    Statistics statistics() const {
        const flukt::RunStatistics st = s_.statistics();
        val out = val::object();
        out.set("steps", static_cast<double>(st.steps));
        out.set("rejectedSteps", static_cast<double>(st.rejected_steps));
        out.set("evaluations", static_cast<double>(st.evaluations));
        return Statistics(out);
    }
    /// A copy that goes on by itself. It replaces embind's own clone (which only copies the
    /// handle) and is typed as `this`, as that one is, so that the definitions agree.
    Copy clone() const { return Copy(val(Simulation(s_.clone()))); }
    std::string save(OptionalBoolean recordings) const {
        return guarded([&] {
            const bool with = !is_given(recordings) || recordings.as<bool>();
            return s_.save(with).dump();
        });
    }
    std::string save_all() const { return save(OptionalBoolean(val::undefined())); }
    void startSensitivities(OptionalNames parameters) {
        guarded([&] {
            std::vector<std::string> names;
            if (is_given(parameters)) {
                const auto count = parameters["length"].as<unsigned>();
                for (unsigned i = 0; i < count; ++i) {
                    names.push_back(parameters[i].as<std::string>());
                }
            }
            s_.start_sensitivities(names);
        });
    }
    val sensitivities() const {
        return guarded([&] {
            return val::global("JSON").call<val>("parse", s_.sensitivities().to_json().dump());
        });
    }
    val linearize(val options) {
        return guarded([&] {
            const std::string text = options.isUndefined() || options.isNull()
                                         ? std::string("null")
                                         : val::global("JSON").call<std::string>("stringify", options);
            const flukt::LinearModel lm =
                s_.linearize(flukt::linearize_options(flukt::parse_json(text, "options")));
            return val::global("JSON").call<val>("parse", lm.to_json().dump());
        });
    }

private:
    static Status status_of(const flukt::RunStatus& s) {
        return Status(val(s.finished() ? "finished" : s.failed() ? "failed" : "running"));
    }
    flukt::Simulation s_;
};

/// Several simulations flown together (groups.md).
class Group {
public:
    explicit Group(flukt::Group g) : g_(std::move(g)) {}

    static Group from_text(const std::string& text, Options options) {
        return guarded([&] {
            return Group(flukt::Group::from_text(text, base_dir(options), setup_options(options)));
        });
    }
    static Group from_text_only(const std::string& text) {
        return from_text(text, Options(val::undefined()));
    }
    static Group from_object(Configuration config, Options options) {
        return from_text(val::global("JSON").call<std::string>("stringify", config), options);
    }
    static Group from_object_only(Configuration config) {
        return from_object(config, Options(val::undefined()));
    }
    /// A group that continues a saved one, from the same group file.
    static Group restore(const std::string& text, const std::string& snapshot, Options options) {
        return guarded([&] {
            return Group(flukt::Group::restore(flukt::parse_json(text, "group"), base_dir(options),
                                               flukt::parse_json(snapshot, "snapshot"),
                                               setup_options(options)));
        });
    }

    Status run() {
        return guarded([&] { return status_of(g_.run()); });
    }
    Status advance_to(double t) {
        return guarded([&] { return status_of(g_.advance_to(t)); });
    }
    double time() const { return g_.time(); }
    Status status() const { return status_of(g_.status()); }
    std::string message() const { return g_.status().message; }
    double get(const std::string& name) const {
        return guarded([&] { return g_.get(name); });
    }
    Values get_values(const std::string& name) const {
        return guarded([&] { return Values(to_float64(g_.get_values(name))); });
    }
    void set(const std::string& name, double value) {
        guarded([&] { g_.set(name, value); });
    }
    Names members() const { return to_names(g_.member_names()); }
    Names variables() const { return to_names(g_.variable_names()); }
    /// A group recorder's rows, or a member's recorder's with the member's name.
    Recording results(const std::string& recorder, OptionalName member) const {
        return guarded([&] {
            return to_recording(is_given(member)
                                    ? g_.member(member.as<std::string>()).results(recorder)
                                    : g_.results(recorder));
        });
    }
    Recording group_results(const std::string& recorder) const {
        return results(recorder, OptionalName(val::undefined()));
    }
    std::string recording(const std::string& recorder) const {
        return guarded([&] { return g_.recording(recorder, flukt::FileFormat::json); });
    }
    std::string save(OptionalBoolean recordings) const {
        return guarded([&] {
            const bool with = !is_given(recordings) || recordings.as<bool>();
            return g_.save(with).dump();
        });
    }
    std::string save_all() const { return save(OptionalBoolean(val::undefined())); }
    GroupEvents events() const {
        val out = val::array();
        for (const flukt::LogEntry& e : g_.events()) {
            val entry = val::object();
            entry.set("time", e.time);
            entry.set("text", e.text);
            out.call<void>("push", entry);
        }
        return GroupEvents(out);
    }

private:
    static Status status_of(const flukt::RunStatus& s) {
        return Status(val(s.running() ? "running" : (s.finished() ? "finished" : "failed")));
    }

    flukt::Group g_;
};

class Model {
public:
    /// Errors in setting the configuration up are placed in it (throw_config_error).
    static Model from_text(const std::string& text, Options options) {
        const auto config = std::make_shared<const flukt::json>(
            guarded([&] { return flukt::parse_json(text, "configuration"); }));
        return guarded(
            [&] {
                return Model(flukt::build_model(*config, base_dir(options), setup_options(options)),
                             config);
            },
            config.get());
    }
    static Model from_text_only(const std::string& text) {
        return from_text(text, Options(val::undefined()));
    }
    static Model from_object(Configuration config, Options options) {
        return from_text(val::global("JSON").call<std::string>("stringify", config), options);
    }
    static Model from_object_only(Configuration config) {
        return from_object(config, Options(val::undefined()));
    }

    Simulation simulation() const {
        return guarded([&] { return Simulation(flukt::Simulation(model_)); }, config_.get());
    }
    Simulation restore(const std::string& snapshot) const {
        return guarded([&] {
            return Simulation(flukt::Simulation::restore(model_, flukt::parse_json(snapshot, "snapshot")));
        });
    }
    Simulation simulation_from(StartValues start_values) const {
        return guarded([&] {
            std::vector<std::pair<std::string, double>> start;
            if (is_given(start_values)) {
                const val entries = val::global("Object").call<val>("entries", start_values);
                const int n = entries["length"].as<int>();
                for (int i = 0; i < n; ++i) {
                    start.emplace_back(entries[i][0].as<std::string>(), entries[i][1].as<double>());
                }
            }
            return Simulation(flukt::Simulation(model_, start));
        }, config_.get());
    }
    std::string resolved_config() const { return model_->resolved.dump(2); }
    std::string provenance() const { return model_->provenance.dump(2); }
    VariableList variable_info() const {
        return VariableList(to_js(flukt::variable_list(model_->vars)));
    }

private:
    Model(std::shared_ptr<const flukt::Model> m, std::shared_ptr<const flukt::json> config)
        : model_(std::move(m)), config_(std::move(config)) {}
    std::shared_ptr<const flukt::Model> model_;
    /// The configuration as written, for placing errors.
    std::shared_ptr<const flukt::json> config_;
};

/// The reference of built-in variables, and of the model and controller types and integration
/// methods (as `flukt reference` writes it in Markdown).
Reference reference() {
    flukt::json out = flukt::type_reference(*flukt::ModelRegistry::with_builtins());
    out["variables"] = flukt::variable_reference();
    return Reference(to_js(out));
}

/// The JSON Schema of configuration, vehicle or group files (as `flukt schema` writes it).
Schema schema(SchemaKind kind) {
    return guarded([&] {
        const std::string k = kind.isString() ? kind.as<std::string>() : std::string();
        const auto registry = flukt::ModelRegistry::with_builtins();
        if (k == "configuration") {
            return Schema(to_js(flukt::configuration_schema(*registry)));
        }
        if (k == "vehicle") {
            return Schema(to_js(flukt::vehicle_schema(*registry)));
        }
        if (k == "group") {
            return Schema(to_js(flukt::group_schema()));
        }
        throw flukt::Error("schema: the kinds are \"configuration\", \"vehicle\" and \"group\"");
    });
}

/// A vehicle file among the files of `options`, read and checked, as JSON text.
std::string read_vehicle(const std::string& path, Options options) {
    return guarded([&] {
        const flukt::SetupOptions o = setup_options(options);
        if (!o.files) {
            throw flukt::Error("give the vehicle file and the files it includes in "
                               "{ files: { path: text } }");
        }
        return flukt::read_vehicle(path, "", *o.files, *flukt::ModelRegistry::with_builtins())
            .dump(2);
    });
}

/// The check of a vehicle file among the files of `options` (with `run: true` to run its check
/// cases), as JSON text.
std::string check_vehicle(const std::string& path, CheckOptions options) {
    return guarded([&] {
        const flukt::SetupOptions o = setup_options(options);
        if (!o.files) {
            throw flukt::Error("give the vehicle file, its check cases and the files they read in "
                               "{ files: { path: text } }");
        }
        const bool run = is_given(options) && options.hasOwnProperty("run") &&
                         options["run"].as<bool>();
        return flukt::check_vehicle(path, run, "", o).dump(2);
    });
}

double convert_units(double value, const std::string& from, const std::string& to) {
    return guarded([&] { return flukt::convert(value, from, to); });
}

std::string version() {
    return std::string(flukt::version());
}

std::string git_revision() {
    return std::string(flukt::git_revision());
}

bool has_erfa() {
    return flukt::has_time_scales();
}

bool has_lua() {
#if FLUKT_WITH_LUA
    return true;
#else
    return false;
#endif
}

} // namespace

EMSCRIPTEN_BINDINGS(flukt) {
    using namespace emscripten;
    // The TypeScript types of the values declared at the top (flukt.d.ts).
    register_type<Options>(
        "{ files?: Record<string, string | Uint8Array>; baseDir?: string; "
        "functions?: Record<string, (inputs: number[]) => number>; "
        "controllers?: Record<string, (context: ControllerContext) => number | void> } "
        "| undefined");
    register_type<CheckOptions>(
        "{ files: Record<string, string | Uint8Array>; baseDir?: string; run?: boolean; "
        "functions?: Record<string, (inputs: number[]) => number>; "
        "controllers?: Record<string, (context: ControllerContext) => number | void> }");
    register_type<Configuration>("object");
    register_type<StartValues>("Record<string, number> | undefined");
    register_type<ValueIn>("number | ArrayLike<number>");
    register_type<ValueOut>("number | number[]");
    register_type<Values>("Float64Array");
    register_type<Names>("string[]");
    register_type<OptionalNames>("string[] | undefined");
    register_type<OptionalName>("string | undefined");
    register_type<OptionalBoolean>("boolean | undefined");
    register_type<Status>("\"running\" | \"finished\" | \"failed\"");
    register_type<Recording>(
        "{ columns: string[]; units: string[]; rows: number; data: Record<string, Float64Array> }");
    register_type<RecordingFile>("string | Uint8Array");
    register_type<Events>("{ time: number; phase: string; text: string }[]");
    register_type<GroupEvents>("{ time: number; text: string }[]");
    register_type<Statistics>("{ steps: number; rejectedSteps: number; evaluations: number }");
    register_type<Copy>("this");
    register_type<VariableList>(
        "{ name: string; shape: \"scalar\" | \"vector\" | \"quaternion\" | \"matrix\"; "
        "origin: \"computed\" | \"defined\" | \"stored\"; unit: string; description: string }[]");
    register_type<Reference>(
        "{ variables: { name: string; shape: \"scalar\" | \"vector\" | \"quaternion\" | "
        "\"matrix\"; origin: \"computed\" | \"defined\" | \"stored\"; unit: string; "
        "description: string }[]; models: Record<string, unknown>[]; "
        "controllers: Record<string, unknown>[]; methods: string[] }");
    register_type<SchemaKind>("\"configuration\" | \"vehicle\" | \"group\"");
    register_type<Schema>("Record<string, unknown>");

    function("version", &version);
    function("convert", &convert_units);
    function("gitRevision", &git_revision);
    function("hasErfa", &has_erfa);
    function("hasLua", &has_lua);
    function("readVehicle", &read_vehicle);
    function("checkVehicle", &check_vehicle);
    function("reference", &reference);
    function("schema", &schema);

    class_<ControllerContext>("ControllerContext")
        .property("time", &ControllerContext::time)
        .property("phase", &ControllerContext::phase)
        .function("get", &ControllerContext::get)
        .function("set", &ControllerContext::set)
        .function("log", &ControllerContext::log)
        .function("stop", &ControllerContext::stop);

    class_<Simulation>("Simulation")
        .function("run", &Simulation::run)
        .function("advanceTo", &Simulation::advance_to)
        .function("advanceBy", &Simulation::advance_by)
        .function("step", &Simulation::step)
        .function("initialize", &Simulation::initialize)
        .property("time", &Simulation::time)
        .property("phase", &Simulation::phase)
        .property("status", &Simulation::status)
        .property("message", &Simulation::message)
        .function("get", &Simulation::get)
        .function("getValues", &Simulation::get_values)
        .function("set", &Simulation::set)
        .function("variables", &Simulation::variables)
        .function("variableInfo", &Simulation::variable_info)
        .function("recorderNames", &Simulation::recorder_names)
        .function("results", &Simulation::results)
        .function("results", &Simulation::results_from)
        .function("csv", &Simulation::csv)
        .function("recording", &Simulation::recording)
        .function("releases", &Simulation::releases)
        .function("linearize", &Simulation::linearize)
        .function("startSensitivities", &Simulation::startSensitivities)
        .function("save", &Simulation::save)
        .function("save", &Simulation::save_all)
        .function("sensitivities", &Simulation::sensitivities)
        .function("events", &Simulation::events)
        .function("statistics", &Simulation::statistics)
        .function("clone", &Simulation::clone);

    class_<Group>("Group")
        .class_function("fromText", &Group::from_text)
        .class_function("fromText", &Group::from_text_only)
        .class_function("fromObject", &Group::from_object)
        .class_function("fromObject", &Group::from_object_only)
        .class_function("restore", &Group::restore)
        .function("run", &Group::run)
        .function("advanceTo", &Group::advance_to)
        .property("time", &Group::time)
        .property("status", &Group::status)
        .property("message", &Group::message)
        .function("get", &Group::get)
        .function("getValues", &Group::get_values)
        .function("set", &Group::set)
        .function("members", &Group::members)
        .function("variables", &Group::variables)
        .function("results", &Group::results)
        .function("results", &Group::group_results)
        .function("recording", &Group::recording)
        .function("save", &Group::save)
        .function("save", &Group::save_all)
        .function("events", &Group::events);

    class_<Model>("Model")
        .class_function("fromText", &Model::from_text)
        .class_function("fromText", &Model::from_text_only)
        .class_function("fromObject", &Model::from_object)
        .class_function("fromObject", &Model::from_object_only)
        .function("simulation", &Model::simulation)
        .function("simulation", &Model::simulation_from)
        .function("restore", &Model::restore)
        .function("resolvedConfig", &Model::resolved_config)
        .function("provenance", &Model::provenance)
        .function("variableInfo", &Model::variable_info);
}

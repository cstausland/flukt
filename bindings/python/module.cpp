// Python bindings.

#include <flukt/flukt.hpp>
#include <flukt/io/fmu.hpp>
#include <flukt/io/output.hpp>
#include <flukt/sim/config.hpp>

#include <pybind11/complex.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <fstream>
#include <filesystem>
#include <complex>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;
using namespace flukt;

namespace {

json to_json(py::handle h) {
    if (h.is_none()) {
        return nullptr;
    }
    if (py::isinstance<py::bool_>(h)) {
        return h.cast<bool>();
    }
    if (py::isinstance<py::int_>(h)) {
        return h.cast<long long>();
    }
    if (py::isinstance<py::float_>(h)) {
        return h.cast<double>();
    }
    if (py::isinstance<py::str>(h)) {
        return h.cast<std::string>();
    }
    if (py::isinstance<py::dict>(h)) {
        json out = json::object();
        for (const auto& item : h.cast<py::dict>()) {
            out[py::str(item.first).cast<std::string>()] = to_json(item.second);
        }
        return out;
    }
    if (py::isinstance<py::list>(h) || py::isinstance<py::tuple>(h)) {
        json out = json::array();
        for (const auto& item : h) {
            out.push_back(to_json(item));
        }
        return out;
    }
    if (py::hasattr(h, "tolist")) { // NumPy arrays and scalars
        return to_json(h.attr("tolist")());
    }
    throw py::type_error("cannot use a " + std::string(py::str(py::type::of(h).attr("__name__"))) +
                         " in a configuration");
}

py::object from_json(const json& j) {
    switch (j.type()) {
    case json::value_t::null:
        return py::none();
    case json::value_t::boolean:
        return py::bool_(j.get<bool>());
    case json::value_t::number_integer:
    case json::value_t::number_unsigned:
        return py::int_(j.get<long long>());
    case json::value_t::number_float:
        return py::float_(j.get<double>());
    case json::value_t::string:
        return py::str(j.get<std::string>());
    case json::value_t::array: {
        py::list out;
        for (const json& item : j) {
            out.append(from_json(item));
        }
        return out;
    }
    case json::value_t::object: {
        py::dict out;
        for (const auto& item : j.items()) {
            out[py::str(item.key())] = from_json(item.value());
        }
        return out;
    }
    default:
        return py::none();
    }
}

py::object values_to_python(const Simulation& sim, const std::string& name) {
    const VarRef r = sim.var(name);
    const std::vector<double> v = sim.get_values(name);
    if (v.size() == 1) {
        return py::float_(v[0]);
    }
    py::array_t<double> out(static_cast<py::ssize_t>(v.size()));
    std::copy(v.begin(), v.end(), out.mutable_data());
    if (r.size == 9) {
        out.resize({3, 3});
    }
    return out;
}

PyObject* simulation_error = nullptr;

/// Runs a C++ call without holding the GIL, then raises SimulationError if the run failed.
template <class F>
void run_released(Simulation& sim, F&& call) {
    {
        py::gil_scoped_release release;
        call();
    }
    if (sim.status().failed()) {
        PyErr_SetString(simulation_error, sim.status().message.c_str());
        throw py::error_already_set();
    }
}

std::string status_name(const RunStatus& s) {
    return s.running() ? "running" : (s.finished() ? "finished" : "failed");
}

py::array_t<double> to_array(const std::vector<double>& v) {
    py::array_t<double> out(static_cast<py::ssize_t>(v.size()));
    std::copy(v.begin(), v.end(), out.mutable_data());
    return out;
}

py::array_t<double> matrix_to_python(const Matrix& m) {
    py::array_t<double> out({static_cast<py::ssize_t>(m.rows()), static_cast<py::ssize_t>(m.cols())});
    auto v = out.mutable_unchecked<2>();
    for (std::size_t i = 0; i < m.rows(); ++i) {
        for (std::size_t j = 0; j < m.cols(); ++j) {
            v(static_cast<py::ssize_t>(i), static_cast<py::ssize_t>(j)) = m(i, j);
        }
    }
    return out;
}

py::dict linear_model_to_python(const LinearModel& lm) {
    py::dict d;
    d["time"] = lm.time;
    d["phase"] = lm.phase;
    d["states"] = lm.states;
    d["inputs"] = lm.inputs;
    d["outputs"] = lm.outputs;
    d["A"] = matrix_to_python(lm.a);
    d["B"] = matrix_to_python(lm.b);
    d["C"] = matrix_to_python(lm.c);
    d["D"] = matrix_to_python(lm.d);
    py::dict errors;
    errors["A"] = matrix_to_python(lm.a_error);
    errors["B"] = matrix_to_python(lm.b_error);
    errors["C"] = matrix_to_python(lm.c_error);
    errors["D"] = matrix_to_python(lm.d_error);
    d["errors"] = errors;
    py::array_t<std::complex<double>> e(static_cast<py::ssize_t>(lm.eigenvalues.size()));
    auto ev = e.mutable_unchecked<1>();
    for (std::size_t i = 0; i < lm.eigenvalues.size(); ++i) {
        ev(static_cast<py::ssize_t>(i)) = lm.eigenvalues[i];
    }
    d["eigenvalues"] = e;
    d["modes"] = from_json(describe_modes(lm.eigenvalues));
    return d;
}

py::dict sensitivities_to_python(const Sensitivities& s) {
    py::dict d;
    d["start_time"] = s.start_time;
    d["time"] = s.time;
    d["states"] = s.states;
    d["parameters"] = s.parameters;
    d["state_transition"] = matrix_to_python(s.state_transition);
    d["parameter_sensitivity"] = matrix_to_python(s.parameter_sensitivity);
    d["notes"] = s.notes;
    return d;
}

py::dict recording_to_python(const Recording& r) {
    py::dict out;
    for (std::size_t c = 0; c < r.columns.size(); ++c) {
        out[py::str(r.columns[c])] = to_array(r.data[c]);
    }
    return out;
}

/// The event log as (time, phase, text, values), where values maps the snapshot columns to
/// their values at that moment.
py::list events_to_python(const std::vector<LogEntry>& log,
                          const std::vector<std::string>& columns) {
    py::list out;
    for (const LogEntry& e : log) {
        py::dict values;
        for (std::size_t c = 0; c < columns.size() && c < e.values.size(); ++c) {
            values[py::str(columns[c])] = e.values[c];
        }
        out.append(py::make_tuple(e.time, e.phase, e.text, values));
    }
    return out;
}

std::vector<std::pair<std::string, double>> start_values_from(py::handle h) {
    std::vector<std::pair<std::string, double>> out;
    if (h.is_none()) {
        return out;
    }
    if (!py::isinstance<py::dict>(h)) {
        throw py::type_error("start values must be a dictionary of variable names and numbers");
    }
    for (const auto& item : h.cast<py::dict>()) {
        out.emplace_back(py::str(item.first).cast<std::string>(), item.second.cast<double>());
    }
    return out;
}

/// A built model with its configuration: shared by any number of simulations and batch runs.
struct PyModel {
    std::shared_ptr<const Batch> batch;
    json config;
    std::string base_dir;
};

/// A Python function kept by C++ code, which may let go of it on any thread: the reference is
/// released with the interpreter's lock held.
struct PyFunction {
    py::object f;
    explicit PyFunction(py::object fn) : f(std::move(fn)) {}
    PyFunction(const PyFunction&) = delete;
    PyFunction& operator=(const PyFunction&) = delete;
    ~PyFunction() {
        py::gil_scoped_acquire gil;
        f = py::object();
    }
};

/// What a Python controller receives: valid only while it runs.
struct PyControllerContext {
    ActionContext* context = nullptr;
    ActionContext& get() const {
        if (context == nullptr) {
            throw Error("this controller context is no longer valid; use it only while the "
                        "controller runs");
        }
        return *context;
    }
};

std::string python_message(py::error_already_set& e) {
    return e.what();
}

/// The callbacks of a dictionary of Python functions. Each can serve as a definition, called
/// with the values of its inputs, and as a controller, called with a ControllerContext.
std::shared_ptr<const Callbacks> make_callbacks(const py::object& callbacks) {
    if (callbacks.is_none()) {
        return nullptr;
    }
    if (!py::isinstance<py::dict>(callbacks)) {
        throw py::type_error("callbacks must be a dictionary of names and functions");
    }
    auto out = std::make_shared<Callbacks>();
    for (const auto& item : callbacks.cast<py::dict>()) {
        const std::string name = py::str(item.first).cast<std::string>();
        if (!PyCallable_Check(item.second.ptr())) {
            throw py::type_error("callback '" + name + "' is not a function");
        }
        auto function =
            std::make_shared<PyFunction>(py::reinterpret_borrow<py::object>(item.second));
        out->functions[name] = [function, name](std::span<const double> x) -> double {
            py::gil_scoped_acquire gil;
            try {
                py::tuple args(x.size());
                for (std::size_t i = 0; i < x.size(); ++i) {
                    args[i] = py::float_(x[i]);
                }
                return function->f(*args).cast<double>();
            } catch (py::error_already_set& e) {
                throw Error("callback '" + name + "' raised " + python_message(e));
            } catch (const py::cast_error&) {
                throw Error("callback '" + name + "' must return a number");
            }
        };
        out->controllers[name] = [function, name](ActionContext& context) -> double {
            py::gil_scoped_acquire gil;
            py::object wrapper = py::cast(PyControllerContext{&context});
            auto& handle = wrapper.cast<PyControllerContext&>();
            try {
                const py::object result = function->f(wrapper);
                handle.context = nullptr;
                if (result.is_none()) {
                    return std::numeric_limits<double>::quiet_NaN();
                }
                return result.cast<double>();
            } catch (py::error_already_set& e) {
                handle.context = nullptr;
                throw Error("callback '" + name + "' raised " + python_message(e));
            } catch (const py::cast_error&) {
                handle.context = nullptr;
                throw Error("controller '" + name +
                            "' must return the time until it runs next, or None");
            }
        };
    }
    return out;
}

SetupOptions setup_options(const py::object& callbacks) {
    SetupOptions options;
    options.callbacks = make_callbacks(callbacks);
    return options;
}

PyModel make_model(json config, const std::string& base_dir, const py::object& callbacks) {
    PyModel m;
    m.batch = std::make_shared<const Batch>(config, base_dir, setup_options(callbacks));
    m.config = std::move(config);
    m.base_dir = base_dir;
    return m;
}

std::string read_configuration_file(const std::string& path) {
    try {
        return DiskFileProvider().read(path, "");
    } catch (const ConfigError&) {
        throw;
    } catch (const Error& e) {
        throw ConfigError("", e.what());
    }
}

const char* callbacks_doc =
    "callbacks: a dictionary of Python functions named in the configuration with \"callback\". "
    "As a definition, a function is called with the values of its inputs and returns a number; "
    "as a controller, it is called with a ControllerContext and returns the time until it runs "
    "next, or None.";

/// The variants of a batch: start values as a list of dictionaries or as a dictionary of
/// sequences, and overlays as a list of dictionaries (or None).
std::vector<Variant> variants_from(py::handle start_values, py::handle overlays) {
    std::vector<Variant> out;
    if (py::isinstance<py::dict>(start_values)) {
        bool first = true;
        for (const auto& item : start_values.cast<py::dict>()) {
            const std::string name = py::str(item.first).cast<std::string>();
            const std::vector<double> column = item.second.cast<std::vector<double>>();
            if (first) {
                out.resize(column.size());
                first = false;
            } else if (column.size() != out.size()) {
                throw py::value_error("all start value sequences must have the same length; '" +
                                      name + "' has " + std::to_string(column.size()) + ", not " +
                                      std::to_string(out.size()));
            }
            for (std::size_t i = 0; i < column.size(); ++i) {
                out[i].start_values.emplace_back(name, column[i]);
            }
        }
    } else if (!start_values.is_none()) {
        for (const auto& item : start_values) {
            out.push_back({start_values_from(item), nullptr});
        }
    }
    if (!overlays.is_none()) {
        std::vector<json> list;
        for (const auto& item : overlays) {
            list.push_back(to_json(item));
        }
        if (start_values.is_none()) {
            out.resize(list.size());
        } else if (list.size() != out.size()) {
            throw py::value_error("there are " + std::to_string(list.size()) + " overlays for " +
                                  std::to_string(out.size()) + " start values");
        }
        for (std::size_t i = 0; i < list.size(); ++i) {
            out[i].overlay = std::move(list[i]);
        }
    } else if (start_values.is_none()) {
        throw py::value_error("give start_values, overlays or both");
    }
    return out;
}

py::dict plugin_to_python(const PluginInfo& p) {
    py::dict d;
    d["name"] = p.name;
    d["version"] = p.version;
    d["description"] = p.description;
    d["file"] = p.file;
    d["sha256"] = p.sha256;
    d["model_types"] = p.model_types;
    d["controller_types"] = p.controller_types;
    return d;
}

py::dict batch_to_python(const PyModel& m, const std::vector<BatchResult>& results,
                         const BatchOptions& options) {
    const std::vector<std::string> columns = m.batch->output_columns(options.outputs);
    const std::vector<std::string> event_columns = m.batch->output_columns(options.event_outputs);
    const std::size_t n = results.size();
    py::dict outputs;
    for (std::size_t c = 0; c < columns.size(); ++c) {
        py::array_t<double> a(static_cast<py::ssize_t>(n));
        double* d = a.mutable_data();
        for (std::size_t i = 0; i < n; ++i) {
            // A run that failed during setup has no outputs.
            d[i] = c < results[i].outputs.size() ? results[i].outputs[c]
                                                 : std::numeric_limits<double>::quiet_NaN();
        }
        outputs[py::str(columns[c])] = std::move(a);
    }
    py::array_t<double> end_time(static_cast<py::ssize_t>(n));
    py::list status, message, events, recordings;
    for (std::size_t i = 0; i < n; ++i) {
        end_time.mutable_data()[i] = results[i].end_time;
        status.append(status_name(results[i].status));
        message.append(results[i].status.message);
        events.append(events_to_python(results[i].events, event_columns));
        if (options.keep_recordings) {
            py::dict recs;
            for (const Recording& r : results[i].recordings) {
                recs[py::str(r.name)] = recording_to_python(r);
            }
            recordings.append(recs);
        }
    }
    py::dict out;
    out["outputs"] = outputs;
    out["end_time"] = end_time;
    out["status"] = status;
    out["message"] = message;
    out["events"] = events;
    if (options.keep_recordings) {
        out["recordings"] = recordings;
    }
    return out;
}

BatchOptions batch_options(std::vector<std::string> outputs, std::vector<std::string> event_outputs,
                           const py::object& end_time, int threads, bool keep_recordings) {
    BatchOptions o;
    o.outputs = std::move(outputs);
    o.event_outputs = std::move(event_outputs);
    if (!end_time.is_none()) {
        o.end_time = end_time.cast<double>();
    }
    o.threads = threads;
    o.keep_recordings = keep_recordings;
    return o;
}

} // namespace

PYBIND11_MODULE(_flukt, m) {
    m.doc() = "Flukt core module";
    m.attr("__version__") = std::string(version());
    m.attr("git_revision") = std::string(git_revision());
#ifdef FLUKT_WITH_LUA
    m.attr("has_lua") = true;
#else
    m.attr("has_lua") = false;
#endif
    // ERFA: time scales and the frozen and full Earth orientation.
    m.attr("has_erfa") = has_time_scales();

    // Translators registered later are tried first, so the base class goes first.
    py::register_exception<Error>(m, "Error", PyExc_RuntimeError);
    py::register_exception<ConfigError>(m, "ConfigError", m.attr("Error").ptr());

    m.def(
        "magnetic_field",
        [](const std::string& model, double year, double latitude, double longitude,
           double altitude) {
            GeomagModel g = GeomagModel::igrf14;
            if (model == "wmm") {
                g = GeomagModel::wmm2025;
            } else if (model != "igrf") {
                throw Error("magnetic_field: the model is \"igrf\" or \"wmm\", not \"" +
                            model + "\"");
            }
            const Vec3 fixed = geodetic_to_fixed({latitude, longitude, altitude}, wgs84);
            const Vec3 ned =
                transpose_times(c_fixed_ned(latitude, longitude), geomagnetic_field(g, year, fixed));
            return std::vector<double>{ned.x, ned.y, ned.z};
        },
        py::arg("model"), py::arg("year"), py::arg("latitude"), py::arg("longitude"),
        py::arg("altitude"),
        "The Earth's main magnetic field from IGRF-14 (\"igrf\") or WMM2025 (\"wmm\"): north, "
        "east and down components in tesla at a decimal year, a geodetic latitude and "
        "longitude (radians) and a height above the WGS-84 ellipsoid (m).");
    m.def(
        "convert",
        [](const py::object& value, const std::string& from, const std::string& to) -> py::object {
            const Conversion c = conversion(from, to);
            if (py::isinstance<py::float_>(value) || py::isinstance<py::int_>(value)) {
                return py::float_(c(value.cast<double>()));
            }
            py::array_t<double> a = py::array_t<double>::ensure(value);
            if (!a) {
                throw py::type_error("expected a number or an array of numbers");
            }
            py::array_t<double> out(a.request().shape);
            const double* in = a.data();
            double* o = out.mutable_data();
            for (py::ssize_t i = 0; i < a.size(); ++i) {
                o[i] = c(in[i]);
            }
            return out;
        },
        py::arg("value"), py::arg("from_unit"), py::arg("to_unit"),
        "A value (a number or an array) in one unit expressed in another, such as "
        "convert(35000, \"ft\", \"m\"). Raises flukt.Error if a unit is unknown or the two "
        "measure different things.");
    m.def(
        "load_plugin",
        [](const py::object& path) {
            const std::string p = py::str(py::module_::import("os").attr("fspath")(path));
            return plugin_to_python(load_plugin(p));
        },
        py::arg("path"),
        "Loads a plugin (a shared library with model and controller types, plugins.md) for the "
        "rest of the process: every model set up from then on can use its types. Returns what "
        "it is: name, version, description, file, sha256, model_types and controller_types. "
        "Loading the same file again returns it as loaded.");
    m.def(
        "_export_fmu",
        [](const std::string& configuration, const std::string& output, int fmi_version,
           const std::vector<std::string>& inputs, const std::vector<std::string>& parameters,
           const std::vector<std::string>& outputs, const std::string& binary,
           const std::string& model_name, double step, double stop_time) {
            FmuOptions o;
            o.configuration = configuration;
            o.output = output;
            o.fmi_version = fmi_version;
            o.inputs = inputs;
            o.parameters = parameters;
            o.outputs = outputs;
            o.binary = binary;
            o.model_name = model_name;
            o.step = step;
            o.stop_time = stop_time;
            const FmuReport r = export_fmu(o);
            py::dict d;
            d["file"] = r.file;
            d["model_identifier"] = r.model_identifier;
            d["platform"] = r.platform;
            d["variables"] = r.variables;
            d["files"] = r.files;
            d["bytes"] = r.bytes;
            return d;
        });
    m.def(
        "plugins",
        []() {
            py::list out;
            for (const auto& p : loaded_plugins()) {
                out.append(plugin_to_python(*p));
            }
            return out;
        },
        "The plugins loaded, in the order they were loaded.");
    m.def(
        "unit_symbols",
        []() {
            py::list out;
            for (const UnitSymbol& u : unit_symbols()) {
                py::dict d;
                d["symbol"] = u.symbol;
                d["name"] = u.name;
                d["prefixes"] = u.prefixes;
                out.append(d);
            }
            return out;
        },
        "The symbols that units are written with: symbol, name, and whether SI prefixes apply.");
    PyObject* failed =
        PyErr_NewException("flukt._flukt.SimulationError", m.attr("Error").ptr(), nullptr);
    m.attr("SimulationError") = py::reinterpret_steal<py::object>(failed);
    simulation_error = failed; // kept alive by the module

    m.def(
        "parse_jsonc",
        [](const std::string& text) { return from_json(parse_json(text, "the text")); },
        py::arg("text"),
        "Parses JSON text that may contain // and /* */ comments, into Python objects.");
    m.def(
        "load_jsonc",
        [](const std::string& path) {
            return from_json(parse_json(DiskFileProvider().read(path, ""), path));
        },
        py::arg("path"),
        "Reads a JSON file that may contain // and /* */ comments, into Python objects.");

    m.def(
        "read_vehicle",
        [](const std::string& path) { return from_json(read_vehicle(path)); },
        py::arg("path"),
        R"doc(Reads a vehicle file and checks it as far as it can be checked without a scenario.

Returns a dictionary of what a tool needs to offer the vehicle: its description ("name",
"version", "description", "authors", "license", "sources", "fidelity", "keywords"), its
"parameters" (with their values), "inputs", "outputs", "modes", "profiles" with the names of
their phases, "default_profile", "extensions", and the file's "sha256". Raises ConfigError if
the file is wrong.)doc");
    m.def(
        "check_vehicle",
        [](const std::string& path, bool run) {
            json report;
            {
                py::gil_scoped_release released;
                report = check_vehicle(path, run);
            }
            return from_json(report);
        },
        py::arg("path"), py::arg("run") = false,
        R"doc(Checks a vehicle file and sets up each of its check cases; with run=True, also runs them
and compares them with their reference results within their tolerances.

Returns {"vehicle": what read_vehicle returns, "checks": [{"name", "ran", "passed", "message"
(if it failed for another reason than a difference), "rows", "largest_differences"}],
"passed"}. Raises ConfigError if the vehicle file itself is wrong.)doc");

    py::class_<PyControllerContext>(
        m, "ControllerContext",
        "What a controller written in Python receives: the simulation at the moment it runs. Valid "
        "only during the call.")
        .def_property_readonly("time", [](const PyControllerContext& c) { return c.get().time(); })
        .def_property_readonly("phase",
                               [](const PyControllerContext& c) { return c.get().phase(); })
        .def(
            "get",
            [](const PyControllerContext& c, const std::string& name) -> py::object {
                const std::vector<double> v = c.get().get_values(name);
                if (v.size() == 1) {
                    return py::float_(v[0]);
                }
                return to_array(v);
            },
            py::arg("name"), "The value of a variable: a float, or a NumPy array for vectors.")
        .def(
            "set",
            [](const PyControllerContext& c, const std::string& name, const py::object& value) {
                if (py::isinstance<py::float_>(value) || py::isinstance<py::int_>(value)) {
                    c.get().set(name, value.cast<double>());
                } else {
                    c.get().set_values(name, value.cast<std::vector<double>>());
                }
            },
            py::arg("name"), py::arg("value"),
            "Assigns a stored variable: a number, or a sequence for a vector. It holds until "
            "something assigns it again.")
        .def(
            "log", [](const PyControllerContext& c, const std::string& text) { c.get().log(text); },
            py::arg("text"), "Adds an entry to the event log.")
        .def(
            "stop",
            [](const PyControllerContext& c, const std::string& reason) { c.get().stop(reason); },
            py::arg("reason") = "stopped by a controller",
            "Ends the run, as finished, once the controller returns.");

    py::class_<PyModel>(
        m, "Model",
        "A configuration set up once, shared by any number of simulations and batch runs.")
        .def_static(
            "from_file",
            [](const std::string& path, const py::object& callbacks) {
                return make_model(parse_json(read_configuration_file(path), path),
                                  parent_folder(path), callbacks);
            },
            py::arg("path"), py::kw_only(), py::arg("callbacks") = py::none(),
            (std::string("Sets up a model from a configuration file.\n\n") + callbacks_doc).c_str())
        .def_static(
            "from_text",
            [](const std::string& text, const std::string& base_dir, const py::object& callbacks) {
                return make_model(parse_json(text, "the configuration"), base_dir, callbacks);
            },
            py::arg("text"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "Sets up a model from configuration text. Relative file names refer to base_dir.")
        .def_static(
            "from_dict",
            [](const py::dict& config, const std::string& base_dir, const py::object& callbacks) {
                return make_model(to_json(config), base_dir, callbacks);
            },
            py::arg("config"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "Sets up a model from a configuration given as a dictionary.")
        .def(
            "simulation",
            [](const PyModel& self, const py::object& start_values) {
                return Simulation(self.batch->model(), start_values_from(start_values));
            },
            py::arg("start_values") = py::none(),
            "A new simulation, with stored variables starting from other values if given, "
            "for example {\"elevation\": 1.2}.")
        .def_property_readonly(
            "provenance",
            [](const PyModel& self) { return from_json(self.batch->model()->provenance); },
            "What results are traced to: the software, the SHA-256 of the configuration, and the "
            "data files read with their sizes and SHA-256.")
        .def(
            "variables", [](const PyModel& self) { return self.batch->model()->vars.names(); },
            "The names of all variables.")
        .def_property_readonly(
            "phases",
            [](const PyModel& self) {
                std::vector<std::string> out;
                for (const PhaseProgram& p : self.batch->model()->phases) {
                    out.push_back(p.name);
                }
                return out;
            },
            "The names of the phases, in order.")
        .def(
            "output_columns",
            [](const PyModel& self, const std::vector<std::string>& names) {
                return self.batch->output_columns(names);
            },
            py::arg("names"), "The column names of variables: one per component.")
        .def(
            "run_batch",
            [](const PyModel& self, const py::object& start_values, const py::object& overlays,
               std::vector<std::string> outputs, std::vector<std::string> event_outputs,
               const py::object& end_time, int threads, bool keep_recordings) {
                const std::vector<Variant> variants = variants_from(start_values, overlays);
                const BatchOptions o = batch_options(std::move(outputs), std::move(event_outputs),
                                                     end_time, threads, keep_recordings);
                std::vector<BatchResult> results;
                {
                    py::gil_scoped_release release;
                    results = self.batch->run(variants, o);
                }
                return batch_to_python(self, results, o);
            },
            py::arg("start_values") = py::none(), py::arg("overlays") = py::none(), py::kw_only(),
            py::arg("outputs") = std::vector<std::string>{},
            py::arg("event_outputs") = std::vector<std::string>{}, py::arg("end_time") = py::none(),
            py::arg("threads") = 0, py::arg("keep_recordings") = false,
            R"doc(Runs many variants of the model in parallel.

start_values: a list of dictionaries, one per run, or a dictionary of equally long
    sequences, of stored variables and their starting values. This is the fast path.
overlays: a list of configuration dictionaries (or None), one per run, merged over the
    configuration by the inheritance rules. Each one sets the model up again.
outputs: variables recorded at the end of each run.
event_outputs: variables recorded with each entry of the event log.
end_time: run until this time if the configuration does not end by itself.
threads: 0 uses all hardware threads. The results do not depend on it.

Returns a dictionary: "outputs" (a NumPy array per output column), "end_time", "status"
('finished' or 'failed' per run), "message", "events" (per run, a list of
(time, phase, text, values)) and, with keep_recordings, "recordings".)doc")
        .def(
            "monte_carlo",
            [](const PyModel& self, const py::object& spec, const py::object& runs,
               const py::object& seed, const py::object& threads) {
                json section = monte_carlo_section(self.config, self.base_dir);
                if (!spec.is_none()) {
                    section =
                        section.is_null() ? to_json(spec) : merge_settings(section, to_json(spec));
                }
                if (section.is_null()) {
                    throw ConfigError("monte_carlo",
                                      "the configuration has no \"monte_carlo\" section; "
                                      "give one as spec");
                }
                if (!runs.is_none()) {
                    section["runs"] = runs.cast<long long>();
                }
                if (!seed.is_none()) {
                    section["seed"] = seed.cast<long long>();
                }
                if (!threads.is_none()) {
                    section["threads"] = threads.cast<int>();
                }
                const MonteCarloSpec s = parse_monte_carlo(section);
                check_monte_carlo(s, *self.batch->model());
                const std::vector<Variant> variants = monte_carlo_variants(s);
                std::vector<BatchResult> results;
                {
                    py::gil_scoped_release release;
                    results = self.batch->run(variants, s.options);
                }
                py::dict out = batch_to_python(self, results, s.options);
                // The drawn values, and each run's seed for its random numbers.
                py::dict samples;
                const std::size_t columns =
                    variants.empty() ? 0 : variants.front().start_values.size();
                for (std::size_t k = 0; k < columns; ++k) {
                    py::array_t<double> a(static_cast<py::ssize_t>(variants.size()));
                    for (std::size_t i = 0; i < variants.size(); ++i) {
                        a.mutable_data()[i] = variants[i].start_values[k].second;
                    }
                    samples[py::str(variants.front().start_values[k].first)] = std::move(a);
                }
                out["samples"] = samples;
                out["seed"] = s.seed;
                return out;
            },
            py::arg("spec") = py::none(), py::kw_only(), py::arg("runs") = py::none(),
            py::arg("seed") = py::none(), py::arg("threads") = py::none(),
            R"doc(Runs the Monte Carlo study of the configuration's "monte_carlo" section.

spec: a dictionary merged over that section (or used instead when there is none).
runs, seed, threads: override the section.

Returns the dictionary of run_batch, plus "samples" (the drawn starting values, a NumPy
array per dispersed variable) and "seed". Run i depends only on the seed and i.)doc")
        .def("__repr__", [](const PyModel& self) {
            return "<flukt.Model with " + std::to_string(self.batch->model()->phases.size()) +
                   " phase(s)>";
        });

    py::class_<Simulation>(m, "Simulation", "One simulation run of a configuration.")
        .def(py::init([](const PyModel& model, const py::object& start_values) {
                 return Simulation(model.batch->model(), start_values_from(start_values));
             }),
             py::arg("model"), py::arg("start_values") = py::none(),
             "A new simulation of a model, with stored variables starting from other values if "
             "given.")
        .def_static(
            "from_file",
            [](const std::string& path, const py::object& callbacks) {
                return Simulation::from_file(path, setup_options(callbacks));
            },
            py::arg("path"), py::kw_only(), py::arg("callbacks") = py::none(),
            (std::string("Sets up a simulation from a configuration file.\n\n") + callbacks_doc)
                .c_str())
        .def_static(
            "from_text",
            [](const std::string& text, const std::string& base_dir, const py::object& callbacks) {
                return Simulation::from_text(text, base_dir, setup_options(callbacks));
            },
            py::arg("text"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "Sets up a simulation from configuration text. Relative file names refer to base_dir.")
        .def_static(
            "from_dict",
            [](const py::dict& config, const std::string& base_dir, const py::object& callbacks) {
                return Simulation::from_config(to_json(config), base_dir, setup_options(callbacks));
            },
            py::arg("config"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "Sets up a simulation from a configuration given as a dictionary.")
        .def(
            "run", [](Simulation& s) { run_released(s, [&] { s.run(); }); },
            "Runs until a stop condition or the end of the last phase.")
        .def(
            "advance_to",
            [](Simulation& s, double t) { run_released(s, [&] { s.advance_to(t); }); },
            py::arg("t"), "Runs until time t, landing on it exactly, unless the run ends first.")
        .def(
            "advance_by",
            [](Simulation& s, double dt) { run_released(s, [&] { s.advance_by(dt); }); },
            py::arg("dt"))
        .def(
            "step", [](Simulation& s) { run_released(s, [&] { s.step(); }); },
            "Takes one accepted integrator step.")
        .def("initialize", &Simulation::initialize,
             "Returns to the initial state, discarding recordings and the event log.")
        .def_property_readonly("time", &Simulation::time)
        .def_property_readonly("phase", &Simulation::phase)
        .def_property_readonly(
            "status", [](const Simulation& s) { return status_name(s.status()); },
            "'running', 'finished' or 'failed'")
        .def_property_readonly(
            "message", [](const Simulation& s) { return s.status().message; },
            "Why the run finished or failed.")
        .def_property_readonly("running", [](const Simulation& s) { return s.status().running(); })
        .def(
            "get",
            [](const Simulation& s, const std::string& name) { return values_to_python(s, name); },
            py::arg("name"),
            "The value of a variable: a float, or a NumPy array for vectors and matrices.")
        .def("__getitem__",
             [](const Simulation& s, const std::string& name) { return values_to_python(s, name); })
        .def(
            "set",
            [](Simulation& s, const std::string& name, py::object value) {
                if (py::isinstance<py::float_>(value) || py::isinstance<py::int_>(value)) {
                    s.set(name, value.cast<double>());
                } else {
                    s.set_values(name, value.cast<std::vector<double>>());
                }
            },
            py::arg("name"), py::arg("value"),
            "Assigns a stored variable between steps: a number, or a sequence for a vector.")
        .def(
            "variables", [](const Simulation& s) { return s.model().vars.names(); },
            "The names of all variables.")
        .def("recorder_names", &Simulation::recorder_names)
        .def(
            "results",
            [](const Simulation& s, const std::string& name) {
                return recording_to_python(s.results(name));
            },
            py::arg("recorder"),
            "The rows recorded so far: a dictionary of NumPy arrays, one per column.")
        .def(
            "units",
            [](const Simulation& s, const std::string& name) {
                const Recording& r = s.results(name);
                py::dict out;
                for (std::size_t c = 0; c < r.columns.size(); ++c) {
                    out[py::str(r.columns[c])] = r.units[c];
                }
                return out;
            },
            py::arg("recorder"), "The unit of each column of a recorder.")
        .def("csv", &Simulation::csv, py::arg("recorder"),
             "The recording as CSV text, with the software version in comment lines.")
        .def(
            "recording",
            [](const Simulation& s, const std::string& recorder,
               const std::string& format) -> py::object {
                const FileFormat f = format_named(format);
                const std::string content = s.recording(recorder, f);
                if (is_text(f)) {
                    return py::str(content);
                }
                return py::bytes(content);
            },
            py::arg("recorder"), py::arg("format") = "json",
            "The recording in a file format: \"json\" (the default) or \"csv\" as text, "
            "\"parquet\" or \"mat\" (MATLAB) as bytes; with the units, the software and the "
            "provenance.")
        .def("write_recording", &Simulation::write_recording, py::arg("recorder"),
             py::arg("path"),
             "Writes the recording into a file, in the format that its extension names: .json, "
             ".csv, .parquet or .mat.")
        .def(
            "events",
            [](const Simulation& s) { return events_to_python(s.events(), s.snapshot_columns()); },
            "The event log: a list of (time, phase, text, values), where values holds the "
            "snapshot variables (see set_snapshot_variables) at that moment.")
        .def(
            "set_snapshot_variables",
            [](Simulation& s, const std::vector<std::string>& names) {
                s.set_snapshot_variables(names);
            },
            py::arg("names"),
            "Variables whose values are stored with each later entry of the event log. Call "
            "initialize() afterwards to have them in the first entries too.")
        .def("state_names", &Simulation::state_names,
             "The names of the integrated state components, in the order of state() and "
             "derivative().")
        .def(
            "state", [](const Simulation& s) { return to_array(s.state()); },
            "The integrated state at the current time.")
        .def(
            "set_state", [](Simulation& s, const std::vector<double>& y) { s.set_state(y); },
            py::arg("y"), "Replaces the integrated state at the current time.")
        .def(
            "derivative",
            [](Simulation& s, const py::object& t, const py::object& y) {
                if (t.is_none() && y.is_none()) {
                    return to_array(s.derivative());
                }
                const double tt = t.is_none() ? s.time() : t.cast<double>();
                const std::vector<double> yy =
                    y.is_none() ? s.state() : y.cast<std::vector<double>>();
                return to_array(s.derivative(tt, yy));
            },
            py::arg("t") = py::none(), py::arg("y") = py::none(),
            "The time derivative of the state: at the current point, or at time t and state y "
            "in the current phase, without changing the simulation.")
        .def(
            "linearize",
            [](Simulation& s, const std::vector<std::string>& inputs,
               const std::vector<std::string>& outputs, const std::vector<std::string>& states,
               const std::map<std::string, double>& steps) {
                LinearizeOptions o;
                o.inputs = inputs;
                o.outputs = outputs;
                o.states = states;
                o.steps = steps;
                return linear_model_to_python(s.linearize(o));
            },
            py::arg("inputs") = std::vector<std::string>{},
            py::arg("outputs") = std::vector<std::string>{},
            py::arg("states") = std::vector<std::string>{},
            py::arg("steps") = std::map<std::string, double>{},
            "A linear model of the motion at the current point: dx/dt = A x + B u, y = C x + D u "
            "for small changes. inputs: stored variables; outputs: any variables; states: empty "
            "for the states integrated in this phase (the attitude as state.rotation.x, .y, .z), "
            "a subset of those, or as many variables as there are such states, for the model in "
            "those coordinates; steps: perturbation sizes by name. Returns a dict with 'A', 'B', "
            "'C', 'D' (NumPy arrays), their estimated 'errors', the names of 'states', 'inputs' "
            "and 'outputs', the 'eigenvalues' of A and its 'modes'. The run is not changed. See "
            "analysis.md.")
        .def(
            "save",
            [](const Simulation& s, const py::object& path, bool recordings) -> py::object {
                const std::string text = s.save(recordings).dump();
                if (path.is_none()) {
                    return py::str(text);
                }
                const std::string p = py::str(path);
                std::ofstream out(std::filesystem::path(std::u8string(p.begin(), p.end())),
                                  std::ios::binary);
                if (!out) {
                    throw Error("save: cannot write " + p);
                }
                out << text << "\n";
                return py::none();
            },
            py::arg("path") = py::none(), py::arg("recordings") = true,
            "Saves everything the run holds: returns it as JSON text, or writes it to `path`. "
            "Simulation.restore continues it exactly. recordings=False leaves out the rows "
            "recorded so far. Lua globals are not saved (the scripts start afresh). See "
            "analysis.md.")
        .def_static(
            "restore",
            [](const PyModel& model, const py::object& snapshot, const py::object& path) {
                std::string text;
                if (!path.is_none()) {
                    const std::string p = py::str(path);
                    text = DiskFileProvider().read(p, "");
                } else if (py::isinstance<py::str>(snapshot)) {
                    text = snapshot.cast<std::string>();
                } else if (!snapshot.is_none()) {
                    text = py::module_::import("json").attr("dumps")(snapshot).cast<std::string>();
                } else {
                    throw Error("restore: give the snapshot (text or a dict), or its path");
                }
                return Simulation::restore(model.batch->model(), parse_json(text, "snapshot"));
            },
            py::arg("model"), py::arg("snapshot") = py::none(), py::kw_only(),
            py::arg("path") = py::none(),
            "A simulation that continues a saved run, from its snapshot (the text of save(), or "
            "a dict) or a file. The model must come from the same configuration and data files.")
        .def(
            "start_sensitivities",
            [](Simulation& s, const std::vector<std::string>& parameters) {
                s.start_sensitivities(parameters);
            },
            py::arg("parameters") = std::vector<std::string>{},
            "Starts carrying the sensitivities along the run from now: the state transition "
            "matrix (the identity now) and the sensitivities to the stored variables named in "
            "parameters (zero now). See analysis.md.")
        .def(
            "sensitivities", [](const Simulation& s) { return sensitivities_to_python(s.sensitivities()); },
            "The sensitivities from their start to now: a dict with 'state_transition' (states x "
            "states) and 'parameter_sensitivity' (states x parameters) as NumPy arrays, the "
            "names of the 'states' (the attitude as state.rotation.x, .y, .z) and 'parameters', "
            "'start_time', 'time' and 'notes'.")
        .def("stop_sensitivities", &Simulation::stop_sensitivities,
             "Stops carrying the sensitivities.")
        .def_property_readonly("has_sensitivities", &Simulation::has_sensitivities,
                               "Whether the run carries sensitivities.")
        .def(
            "restart",
            [](Simulation& s, double t, const py::object& phase) {
                const std::string name = phase.is_none() ? s.phase() : phase.cast<std::string>();
                s.restart(t, name);
            },
            py::arg("t"), py::arg("phase") = py::none(),
            "Continues from time t in a phase (the current one by default) with the current "
            "stored values, for example after set_state. The phase's at_start assignments apply.")
        .def_property_readonly(
            "releases", [](const Simulation& s) { return from_json(s.releases()); },
            "The bodies released so far by the phases' \"releases\": a list of dictionaries with "
            "\"name\", \"phase\", \"time\", \"epoch\" (if the run has one), \"vehicle\", "
            "\"profile\", \"parameters\" and \"initial_state\", which can go straight into a "
            "configuration that flies the released body.")
        .def_property_readonly(
            "provenance", [](const Simulation& s) { return from_json(s.provenance()); },
            "What the results are traced to: the software, the SHA-256 of the configuration, and "
            "the data files read with their sizes and SHA-256.")
        .def(
            "resolved_config",
            [](const Simulation& s, const std::string& phase) {
                return from_json(s.resolved_config(phase));
            },
            py::arg("phase") = "", "The configuration with all inheritance resolved, or one phase.")
        .def(
            "write_outputs",
            [](const Simulation& s, const std::string& folder, bool all,
               const std::string& format) {
                return write_outputs(s, folder, "resolved_configuration.json", all,
                                     format_named(format));
            },
            py::arg("folder"), py::arg("all") = false, py::arg("format") = "json",
            "Writes recorder files and the resolved configuration into a folder. With all, "
            "recorders without a file are written too, as <recorder>.json or in the format "
            "named.")
        .def(
            "statistics",
            [](const Simulation& s) {
                const RunStatistics st = s.statistics();
                py::dict out;
                out["steps"] = st.steps;
                out["rejected_steps"] = st.rejected_steps;
                out["evaluations"] = st.evaluations;
                return out;
            },
            "Integrator statistics.")
        .def(
            "summary", [](const Simulation& s) { return from_json(run_summary(s)); },
            "What the run did, as `flukt run` prints it: a dictionary with \"status\", "
            "\"message\", \"start_time\", \"time\", \"phase\", \"events\", \"statistics\", "
            "\"end_values\" (geo.altitude, geo.speed and vehicle.mass), \"recorders\" (each "
            "column's first, last, smallest and largest value, with the times of the smallest "
            "and largest) and \"warnings\" (writing_configurations.md).")
        .def(
            "warnings", [](const Simulation& s) { return from_json(to_json(run_warnings(s))); },
            "What is allowed but probably not meant, in the configuration and, once the run has "
            "ended, in its course: a list of dictionaries with \"code\", \"where\" and "
            "\"message\" (writing_configurations.md).")
        .def("clone", &Simulation::clone, "An independent copy that can continue on its own.")
        .def("__copy__", &Simulation::clone)
        .def("__repr__", [](const Simulation& s) {
            return "<flukt.Simulation t=" + std::to_string(s.time()) + " s, phase '" + s.phase() +
                   "', " + status_name(s.status()) + ">";
        });

    auto group_run = [](Group& g, auto&& call) {
        {
            py::gil_scoped_release release;
            call();
        }
        if (g.status().failed()) {
            PyErr_SetString(simulation_error, g.status().message.c_str());
            throw py::error_already_set();
        }
    };
    py::class_<Group>(m, "Group",
                      "Several simulations, its members, flown together: stepped to common times, "
                      "told about each other through links, compared by their relative geometry, "
                      "and recorded together (groups.md).")
        .def_static(
            "from_file",
            [](const std::string& path, const py::object& callbacks) {
                return Group::from_file(path, setup_options(callbacks));
            },
            py::arg("path"), py::kw_only(), py::arg("callbacks") = py::none(),
            "Sets up a group from a group file, with its members. Callbacks serve all members.")
        .def_static(
            "from_text",
            [](const std::string& text, const std::string& base_dir, const py::object& callbacks) {
                return Group::from_text(text, base_dir, setup_options(callbacks));
            },
            py::arg("text"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "Sets up a group from the text of a group file. Relative file names refer to "
            "base_dir.")
        .def_static(
            "from_dict",
            [](const py::dict& config, const std::string& base_dir, const py::object& callbacks) {
                return Group::from_config(to_json(config), base_dir, setup_options(callbacks));
            },
            py::arg("config"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "Sets up a group from a dictionary. A member's \"configuration\" may be a "
            "dictionary too.")
        .def(
            "run", [group_run](Group& g) { group_run(g, [&] { g.run(); }); },
            "Runs until the group's stop condition, or until every member's run has ended.")
        .def(
            "advance_to",
            [group_run](Group& g, double t) { group_run(g, [&] { g.advance_to(t); }); },
            py::arg("t"), "Runs until group time t, landing every member on it.")
        .def_property_readonly("time", &Group::time)
        .def_property_readonly(
            "status", [](const Group& g) { return status_name(g.status()); },
            "'running', 'finished' or 'failed'")
        .def_property_readonly(
            "message", [](const Group& g) { return g.status().message; },
            "Why the group finished or failed.")
        .def_property_readonly("running", [](const Group& g) { return g.status().running(); })
        .def_property_readonly("members", &Group::member_names, "The members' names.")
        .def(
            "member", [](Group& g, const std::string& name) -> Simulation& { return g.member(name); },
            py::arg("name"), py::return_value_policy::reference_internal,
            "A member's simulation, to read. Run the group, not the member.")
        .def(
            "get",
            [](const Group& g, const std::string& name) -> py::object {
                const std::vector<double> v = g.get_values(name);
                if (v.size() == 1) {
                    return py::float_(v[0]);
                }
                py::array_t<double> out(static_cast<py::ssize_t>(v.size()));
                std::copy(v.begin(), v.end(), out.mutable_data());
                if (v.size() == 9) {
                    out.resize({3, 3});
                }
                return out;
            },
            py::arg("name"),
            "The value of a group variable (\"time\", \"member.variable\", \"pair.output\"): a "
            "float, or a NumPy array.")
        .def("__getitem__",
             [](const Group& g, const std::string& name) -> py::object {
                 const std::vector<double> v = g.get_values(name);
                 if (v.size() == 1) {
                     return py::float_(v[0]);
                 }
                 return to_array(v);
             })
        .def(
            "set",
            [](Group& g, const std::string& name, py::object value) {
                if (py::isinstance<py::float_>(value) || py::isinstance<py::int_>(value)) {
                    g.set(name, value.cast<double>());
                } else {
                    g.set_values(name, value.cast<std::vector<double>>());
                }
            },
            py::arg("name"), py::arg("value"),
            "Assigns a member's stored variable, named \"member.variable\", between steps.")
        .def("variables", &Group::variable_names, "The names of all group variables.")
        .def("recorder_names", &Group::recorder_names)
        .def(
            "results",
            [](const Group& g, const std::string& name) {
                return recording_to_python(g.results(name));
            },
            py::arg("recorder"),
            "The rows a group recorder has recorded: a dictionary of NumPy arrays, one per column.")
        .def(
            "recording",
            [](const Group& g, const std::string& recorder, const std::string& format) -> py::object {
                const FileFormat f = format_named(format);
                const std::string content = g.recording(recorder, f);
                if (is_text(f)) {
                    return py::str(content);
                }
                return py::bytes(content);
            },
            py::arg("recorder"), py::arg("format") = "json",
            "A group recording in a file format, as Simulation.recording.")
        .def("write_recording", &Group::write_recording, py::arg("recorder"), py::arg("path"),
             "Writes a group recording into a file, in the format its extension names.")
        .def(
            "write_outputs",
            [](const Group& g, const std::string& folder, bool all, const std::string& format) {
                return write_group_outputs(g, folder, "resolved_group.json", all,
                                           format_named(format));
            },
            py::arg("folder"), py::arg("all") = false, py::arg("format") = "json",
            "Writes the group's recorder files and its resolved group file into a folder, and "
            "each member's outputs into a folder of its own inside it.")
        .def(
            "events", [](const Group& g) { return events_to_python(g.events(), {}); },
            "The group's event log: a list of (time, \"group\", text, {}).")
        .def(
            "summary", [](const Group& g) { return from_json(group_summary(g)); },
            "What the group's run did, as `flukt run` prints it: a dictionary with \"status\", "
            "\"message\", \"time\", \"events\", \"members\" (each member's Simulation.summary()), "
            "\"recorders\" and \"warnings\".")
        .def_property_readonly(
            "provenance", [](const Group& g) { return from_json(g.provenance()); },
            "What the group's results are traced to: the group file's SHA-256 and each member's "
            "provenance.")
        .def(
            "resolved_config", [](const Group& g) { return from_json(g.resolved_config()); },
            "The group file as Flukt understood it, with the provenance.")
        .def(
            "set_snapshot_variables", &Group::set_snapshot_variables, py::arg("names"),
            "Group variables whose values are stored with each later entry of the group's log.")
        .def(
            "save",
            [](const Group& g, bool recordings) { return from_json(g.save(recordings)); },
            py::arg("recordings") = true,
            "Everything the group holds, as a dictionary, for Group.restore: it continues bit for "
            "bit as this group would. Without recordings, the rows recorded so far are left out.")
        .def_static(
            "restore",
            [](const py::object& group, const py::dict& snapshot, const std::string& base_dir,
               const py::object& callbacks) {
                json config;
                std::string dir = base_dir;
                if (py::isinstance<py::str>(group)) {
                    const std::string path = group.cast<std::string>();
                    config = parse_json(DiskFileProvider().read(path, ""), path);
                    if (dir.empty()) {
                        dir = parent_folder(path);
                    }
                } else {
                    config = to_json(group.cast<py::dict>());
                }
                return Group::restore(config, dir, to_json(snapshot), setup_options(callbacks));
            },
            py::arg("group"), py::arg("snapshot"), py::arg("base_dir") = "", py::kw_only(),
            py::arg("callbacks") = py::none(),
            "A group that continues a saved one: group is the same group file (a path) or "
            "dictionary, snapshot what Group.save returned.")
        .def(
            "monte_carlo",
            [](const Group& g, const py::object& spec, const py::object& runs,
               const py::object& seed, const py::object& threads) {
                json section = g.study_section();
                if (!spec.is_none()) {
                    section = section.is_null() ? to_json(spec) : merge_settings(section, to_json(spec));
                }
                if (section.is_null()) {
                    throw ConfigError("monte_carlo", "the group has no \"monte_carlo\" section; "
                                                     "give one as spec");
                }
                if (!runs.is_none()) {
                    section["runs"] = runs.cast<long long>();
                }
                if (!seed.is_none()) {
                    section["seed"] = seed.cast<long long>();
                }
                if (!threads.is_none()) {
                    section["threads"] = threads.cast<int>();
                }
                const MonteCarloSpec s = parse_monte_carlo(section);
                g.check_study(s);
                std::vector<BatchResult> results;
                {
                    py::gil_scoped_release release;
                    results = g.study(s);
                }
                const std::vector<std::string> columns = g.column_names(s.options.outputs);
                const std::vector<std::string> event_columns = g.column_names(s.options.event_outputs);
                py::dict outputs;
                for (std::size_t c = 0; c < columns.size(); ++c) {
                    py::array_t<double> a(static_cast<py::ssize_t>(results.size()));
                    for (std::size_t i = 0; i < results.size(); ++i) {
                        a.mutable_data()[i] = c < results[i].outputs.size()
                                                  ? results[i].outputs[c]
                                                  : std::numeric_limits<double>::quiet_NaN();
                    }
                    outputs[py::str(columns[c])] = std::move(a);
                }
                py::array_t<double> end_time(static_cast<py::ssize_t>(results.size()));
                py::list status, message, events;
                for (std::size_t i = 0; i < results.size(); ++i) {
                    end_time.mutable_data()[i] = results[i].end_time;
                    status.append(status_name(results[i].status));
                    message.append(results[i].status.message);
                    events.append(events_to_python(results[i].events, event_columns));
                }
                const std::vector<Variant> variants = monte_carlo_variants(s);
                py::dict samples;
                const std::size_t drawn = variants.empty() ? 0 : variants.front().start_values.size();
                for (std::size_t k = 0; k < drawn; ++k) {
                    py::array_t<double> a(static_cast<py::ssize_t>(variants.size()));
                    for (std::size_t i = 0; i < variants.size(); ++i) {
                        a.mutable_data()[i] = variants[i].start_values[k].second;
                    }
                    samples[py::str(variants.front().start_values[k].first)] = std::move(a);
                }
                py::dict out;
                out["outputs"] = outputs;
                out["end_time"] = end_time;
                out["status"] = status;
                out["message"] = message;
                out["events"] = events;
                out["samples"] = samples;
                out["seed"] = s.seed;
                return out;
            },
            py::arg("spec") = py::none(), py::kw_only(), py::arg("runs") = py::none(),
            py::arg("seed") = py::none(), py::arg("threads") = py::none(),
            "Runs the Monte Carlo study of the group file's \"monte_carlo\" section (or spec, "
            "merged over it): each run a fresh copy of the group, its members' stored variables "
            "(\"member.variable\") starting from the values drawn. Returns \"outputs\" (a NumPy "
            "array per column of the group variables named), \"end_time\", \"status\", "
            "\"message\", \"events\" (per run, the group's log with the event outputs), "
            "\"samples\" and \"seed\".")
        .def(
            "clone", [](const Group& g) { return Group(g); },
            "An independent copy of the group and its members, which can continue on its own.")
        .def("__copy__", [](const Group& g) { return Group(g); })
        .def("__repr__", [](const Group& g) {
            return "<flukt.Group of " + std::to_string(g.member_names().size()) + " members, t=" +
                   std::to_string(g.time()) + " s, " + status_name(g.status()) + ">";
        });
}

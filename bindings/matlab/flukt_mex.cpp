// The compiled part of the MATLAB toolbox (docs/design/matlab_toolbox.md): one MEX file that
// the toolbox's classes and functions call as flukt_mex(command, ...). It is private to the
// toolbox (+flukt/private) and may change with every version.
//
// It keeps Flukt's C++ objects (models, simulations, groups) in a table by number. The MATLAB
// classes hold the number and free the object when MATLAB deletes them; while any object is
// alive, the MEX file stays loaded (mexLock). What is JSON in C++ (provenance, summaries,
// vehicle files) comes back as JSON text, which the MATLAB side decodes. Configurations come
// in as text, a struct being encoded on the MATLAB side.
//
// Errors are MATLAB errors with an identifier: flukt:config (a configuration or file is wrong),
// flukt:simulation (a run failed), flukt:error (anything else from Flukt), flukt:usage (the
// toolbox called this file wrongly, or an object no longer exists).
//
// MATLAB functions as callbacks: C++ cannot call a MATLAB function handle, so the toolbox keeps
// the handles in callbackTable (+flukt/private), by number, and the MEX file calls that function
// by name with the number, the callback's name and its inputs. A controller's context is a
// number too, valid while the controller runs. MATLAB runs only on its own thread: studies of a
// model or group with callbacks run their flights one after the other, and a callback called on
// another thread fails the run with a message. When no simulation uses a set of callbacks any
// more, the MEX file tells callbackTable to let go of it, at the end of the call.

#include "mex.hpp"
#include "mexAdapter.hpp"

#include <flukt/flukt.hpp>
#include <flukt/io/fmu.hpp>
#include <flukt/io/output.hpp>
#include <flukt/sim/config.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace md = matlab::data;
using matlab::mex::ArgumentList;

namespace {

/// A configuration set up once, shared by its simulations and batch runs (as flukt.Model in
/// Python), and whether it was given MATLAB callbacks.
struct ModelObject {
    std::shared_ptr<const flukt::Batch> batch;
    flukt::json config;
    std::string base_dir;
    bool callbacks = false;
};

/// A simulation, and whether it is a group's member (which the group runs, not MATLAB).
struct SimulationObject {
    std::shared_ptr<flukt::Simulation> sim;
    bool member = false;
};

/// A group, and whether it was given MATLAB callbacks.
struct GroupObject {
    std::shared_ptr<flukt::Group> group;
    bool callbacks = false;
};

using Object = std::variant<std::shared_ptr<ModelObject>, SimulationObject, GroupObject>;

/// The numbers of the sets of callbacks that no simulation uses any more, for MATLAB to let go
/// of. A set may be let go of on any thread.
struct Released {
    std::mutex mutex;
    std::vector<double> keys;
};

/// A set of MATLAB callbacks, kept in callbackTable by number for as long as anything uses it.
struct CallbackSet {
    double key;
    std::shared_ptr<Released> released;

    CallbackSet(double k, std::shared_ptr<Released> r) : key(k), released(std::move(r)) {}
    CallbackSet(const CallbackSet&) = delete;
    CallbackSet& operator=(const CallbackSet&) = delete;
    ~CallbackSet() {
        const std::lock_guard<std::mutex> lock(released->mutex);
        released->keys.push_back(key);
    }
};

/// One callback: its set, its place in the set (from 1) and its name.
struct Callback {
    std::shared_ptr<CallbackSet> set;
    double index;
    std::string name;
};

std::string status_name(const flukt::RunStatus& s) {
    return s.running() ? "running" : (s.finished() ? "finished" : "failed");
}

std::u16string u16(const std::string& s) {
    return matlab::engine::convertUTF8StringToUTF16String(s);
}

std::string u8(const std::u16string& s) {
    return matlab::engine::convertUTF16StringToUTF8String(s);
}

const double not_a_number = std::numeric_limits<double>::quiet_NaN();

} // namespace

class MexFunction : public matlab::mex::Function {
public:
    MexFunction() {
        using M = MexFunction;
        commands_ = {
            {"version", &M::version},
            {"info", &M::info},
            {"count", &M::count},
            {"delete", &M::delete_object},
            {"convert", &M::convert},
            {"magnetic_field", &M::magnetic_field},
            {"load_plugin", &M::load_plugin},
            {"plugins", &M::plugins},
            {"unit_symbols", &M::unit_symbols},
            {"parse_jsonc", &M::parse_jsonc},
            {"read_text", &M::read_text},
            {"read_vehicle", &M::read_vehicle},
            {"check_vehicle", &M::check_vehicle},
            {"export_fmu", &M::export_fmu},
            {"data_files", &M::data_files},
            {"check_data_file", &M::check_data_file},

            {"model_from_file", &M::model_from_file},
            {"model_from_text", &M::model_from_text},
            {"model_simulation", &M::model_simulation},
            {"model_provenance", &M::model_provenance},
            {"model_variables", &M::model_variables},
            {"model_phases", &M::model_phases},
            {"model_output_columns", &M::model_output_columns},
            {"model_run_batch", &M::model_run_batch},
            {"model_monte_carlo", &M::model_monte_carlo},

            {"sim_from_file", &M::sim_from_file},
            {"sim_from_text", &M::sim_from_text},
            {"sim_run", &M::sim_run},
            {"sim_advance_to", &M::sim_advance_to},
            {"sim_advance_by", &M::sim_advance_by},
            {"sim_step", &M::sim_step},
            {"sim_initialize", &M::sim_initialize},
            {"sim_time", &M::sim_time},
            {"sim_phase", &M::sim_phase},
            {"sim_status", &M::sim_status},
            {"sim_get", &M::sim_get},
            {"sim_set", &M::sim_set},
            {"sim_variables", &M::sim_variables},
            {"sim_recorder_names", &M::sim_recorder_names},
            {"sim_results", &M::sim_results},
            {"sim_recording", &M::sim_recording},
            {"sim_write_recording", &M::sim_write_recording},
            {"sim_events", &M::sim_events},
            {"sim_set_snapshot_variables", &M::sim_set_snapshot_variables},
            {"sim_state_names", &M::sim_state_names},
            {"sim_state", &M::sim_state},
            {"sim_set_state", &M::sim_set_state},
            {"sim_derivative", &M::sim_derivative},
            {"sim_linearize", &M::sim_linearize},
            {"sim_save", &M::sim_save},
            {"sim_restore", &M::sim_restore},
            {"sim_start_sensitivities", &M::sim_start_sensitivities},
            {"sim_sensitivities", &M::sim_sensitivities},
            {"sim_stop_sensitivities", &M::sim_stop_sensitivities},
            {"sim_has_sensitivities", &M::sim_has_sensitivities},
            {"sim_restart", &M::sim_restart},
            {"sim_releases", &M::sim_releases},
            {"sim_provenance", &M::sim_provenance},
            {"sim_resolved_config", &M::sim_resolved_config},
            {"sim_write_outputs", &M::sim_write_outputs},
            {"sim_statistics", &M::sim_statistics},
            {"sim_summary", &M::sim_summary},
            {"sim_report", &M::sim_report},
            {"sim_warnings", &M::sim_warnings},
            {"sim_clone", &M::sim_clone},

            {"group_from_file", &M::group_from_file},
            {"group_from_text", &M::group_from_text},
            {"group_run", &M::group_run},
            {"group_advance_to", &M::group_advance_to},
            {"group_time", &M::group_time},
            {"group_status", &M::group_status},
            {"group_members", &M::group_members},
            {"group_member", &M::group_member},
            {"group_get", &M::group_get},
            {"group_set", &M::group_set},
            {"group_variables", &M::group_variables},
            {"group_recorder_names", &M::group_recorder_names},
            {"group_results", &M::group_results},
            {"group_recording", &M::group_recording},
            {"group_write_recording", &M::group_write_recording},
            {"group_write_outputs", &M::group_write_outputs},
            {"group_events", &M::group_events},
            {"group_set_snapshot_variables", &M::group_set_snapshot_variables},
            {"group_summary", &M::group_summary},
            {"group_report", &M::group_report},
            {"group_provenance", &M::group_provenance},
            {"group_resolved_config", &M::group_resolved_config},
            {"group_save", &M::group_save},
            {"group_restore", &M::group_restore},
            {"group_monte_carlo", &M::group_monte_carlo},
            {"group_clone", &M::group_clone},

            {"context_get", &M::context_get},
            {"context_set", &M::context_set},
            {"context_log", &M::context_log},
            {"context_stop", &M::context_stop},
        };
    }

    void operator()(ArgumentList outputs, ArgumentList inputs) override {
        if (inputs.empty()) {
            fail("flukt:usage", "flukt_mex needs a command");
        }
        const std::string command = text(inputs[0], "the command");
        const auto found = commands_.find(command);
        if (found == commands_.end()) {
            fail("flukt:usage", "flukt_mex has no command '" + command + "'");
        }
        Call call{outputs, inputs, command};
        std::string id;
        std::string message;
        {
            const Scope scope(*this, call);
            try {
                (this->*(found->second))(call);
            } catch (const flukt::ConfigError& e) {
                id = "flukt:config";
                message = e.what();
            } catch (const flukt::Error& e) {
                id = "flukt:error";
                message = e.what();
            } catch (const matlab::engine::MATLABException&) {
                release_callbacks();
                throw; // raised already, with its identifier
            } catch (const std::exception& e) {
                id = "flukt:error";
                message = e.what();
            }
        }
        release_callbacks();
        if (!id.empty()) {
            fail(id, message);
        }
    }

private:
    /// One call: its arguments after the command, its outputs, and the simulations and groups
    /// it uses, which callbacks it runs cannot use.
    struct Call {
        ArgumentList& outputs;
        ArgumentList& inputs;
        std::string command;
        std::vector<std::uint64_t> held{};

        std::size_t size() { return inputs.size() - 1; }
        md::Array operator[](std::size_t i) { return inputs[i + 1]; }
    };

    /// While a call runs: it is the current one, and the objects it uses are busy. A callback
    /// may call the MEX file again, which makes a call within the call.
    struct Scope {
        MexFunction& f;
        Call& call;
        Call* outer;
        Scope(MexFunction& mex, Call& c) : f(mex), call(c), outer(mex.current_) {
            f.current_ = &call;
        }
        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;
        ~Scope() {
            f.current_ = outer;
            for (const std::uint64_t id : call.held) {
                f.busy_.erase(id);
            }
        }
    };

    using Command = void (MexFunction::*)(Call&);
    std::map<std::string, Command> commands_;
    std::map<std::uint64_t, Object> objects_;
    std::uint64_t next_id_ = 1;
    md::ArrayFactory factory_;

    std::shared_ptr<Released> released_ = std::make_shared<Released>();
    std::map<std::uint64_t, flukt::ActionContext*> contexts_; ///< of the controllers running
    std::uint64_t next_context_ = 1;
    std::set<std::uint64_t> busy_; ///< simulations and groups in a call that runs a callback
    Call* current_ = nullptr;
    const std::thread::id matlab_thread_ = std::this_thread::get_id();

    // ---- Errors and arguments ------------------------------------------------------------

    /// Raises a MATLAB error with an identifier; does not return.
    [[noreturn]] void fail(const std::string& id, const std::string& message) {
        getEngine()->feval(
            u"error", 0,
            std::vector<md::Array>{char_array(id), char_array("%s"), char_array(message)});
        throw std::logic_error(message); // not reached: error() throws
    }

    void need(Call& c, std::size_t n) {
        if (c.size() != n) {
            fail("flukt:usage", "flukt_mex " + c.command + " takes " + std::to_string(n) +
                                    " arguments, not " + std::to_string(c.size()));
        }
    }

    /// From `least` to `most` arguments.
    void need(Call& c, std::size_t least, std::size_t most) {
        if (c.size() < least || c.size() > most) {
            fail("flukt:usage", "flukt_mex " + c.command + " takes " + std::to_string(least) +
                                    " to " + std::to_string(most) + " arguments, not " +
                                    std::to_string(c.size()));
        }
    }

    /// A char vector or a string scalar, in UTF-8.
    std::string text(const md::Array& a, const std::string& what) {
        if (a.getType() == md::ArrayType::CHAR) {
            const md::CharArray c(a);
            return u8(c.toUTF16());
        }
        if (a.getType() == md::ArrayType::MATLAB_STRING && a.getNumberOfElements() == 1) {
            const md::StringArray s(a);
            const md::MATLABString m = s[0];
            if (m.has_value()) {
                return u8(*m);
            }
        }
        fail("flukt:usage", what + " must be text");
    }

    /// Texts: a string array, a cell array of texts, one text, or nothing ([] or "").
    std::vector<std::string> texts(const md::Array& a, const std::string& what) {
        std::vector<std::string> out;
        if (a.getNumberOfElements() == 0) {
            return out;
        }
        if (a.getType() == md::ArrayType::CELL) {
            const md::CellArray c(a);
            for (const md::Array& item : c) {
                out.push_back(text(item, what));
            }
        } else if (a.getType() == md::ArrayType::MATLAB_STRING) {
            const md::StringArray s(a);
            for (const md::MATLABString& m : s) {
                if (!m.has_value()) {
                    fail("flukt:usage", what + " has a missing string");
                }
                out.push_back(u8(*m));
            }
        } else {
            const std::string one = text(a, what);
            if (!one.empty()) {
                out.push_back(one);
            }
        }
        return out;
    }

    /// The numbers of a double array, in MATLAB's (column) order.
    std::vector<double> numbers(const md::Array& a, const std::string& what) {
        if (a.getType() != md::ArrayType::DOUBLE) {
            fail("flukt:usage", what + " must be double");
        }
        const md::TypedArray<double> t(a);
        return {t.begin(), t.end()};
    }

    double number(const md::Array& a, const std::string& what) {
        const std::vector<double> v = numbers(a, what);
        if (v.size() != 1) {
            fail("flukt:usage", what + " must be one number");
        }
        return v[0];
    }

    bool logical(const md::Array& a, const std::string& what) {
        if (a.getType() == md::ArrayType::LOGICAL && a.getNumberOfElements() == 1) {
            const md::TypedArray<bool> t(a);
            return t[0];
        }
        return number(a, what) != 0.0;
    }

    // ---- MATLAB values -------------------------------------------------------------------

    md::CharArray char_array(const std::string& s) { return factory_.createCharArray(u16(s)); }

    md::StringArray strings(const std::vector<std::string>& v) {
        md::StringArray out = factory_.createArray<md::MATLABString>({v.size(), 1});
        for (std::size_t i = 0; i < v.size(); ++i) {
            out[i] = u16(v[i]);
        }
        return out;
    }

    md::TypedArray<double> column(const std::vector<double>& v) {
        return factory_.createArray<double>({v.size(), 1}, v.data(), v.data() + v.size());
    }

    md::TypedArray<double> scalar(double v) { return factory_.createScalar(v); }

    /// A rows x cols matrix, element (i, j) from at(i, j).
    md::TypedArray<double> matrix(std::size_t rows, std::size_t cols,
                                  const std::function<double(std::size_t, std::size_t)>& at) {
        auto buffer = factory_.createBuffer<double>(rows * cols);
        double* p = buffer.get();
        for (std::size_t j = 0; j < cols; ++j) {
            for (std::size_t i = 0; i < rows; ++i) {
                p[j * rows + i] = at(i, j);
            }
        }
        return factory_.createArrayFromBuffer<double>({rows, cols}, std::move(buffer));
    }

    md::TypedArray<double> matrix(const flukt::Matrix& m) {
        return matrix(m.rows(), m.cols(), [&](std::size_t i, std::size_t j) { return m(i, j); });
    }

    /// A variable's value: a number, a column of three, or a 3 x 3 matrix (stored by rows).
    md::TypedArray<double> value(const std::vector<double>& v) {
        if (v.size() == 9) {
            return matrix(3, 3, [&](std::size_t i, std::size_t j) { return v[3 * i + j]; });
        }
        return column(v);
    }

    md::CharArray json_text(const flukt::json& j) { return char_array(j.dump()); }

    md::StructArray structure(const std::vector<std::pair<std::string, md::Array>>& fields) {
        std::vector<std::string> names;
        for (const auto& f : fields) {
            names.push_back(f.first);
        }
        md::StructArray s = factory_.createStructArray({1, 1}, names);
        for (const auto& f : fields) {
            s[0][f.first] = f.second;
        }
        return s;
    }

    /// A recording: its column names, units and a rows x columns matrix.
    md::StructArray recording(const flukt::Recording& r) {
        return structure(
            {{"name", char_array(r.name)},
             {"columns", strings(r.columns)},
             {"units", strings(r.units)},
             {"data", matrix(r.rows(), r.columns.size(),
                             [&](std::size_t i, std::size_t j) { return r.data[j][i]; })}});
    }

    /// An event log: times, phases and texts, and the snapshot values (a column each).
    md::StructArray events(const std::vector<flukt::LogEntry>& log,
                           const std::vector<std::string>& columns) {
        std::vector<double> times;
        std::vector<std::string> phases;
        std::vector<std::string> lines;
        for (const flukt::LogEntry& e : log) {
            times.push_back(e.time);
            phases.push_back(e.phase);
            lines.push_back(e.text);
        }
        return structure(
            {{"time", column(times)},
             {"phase", strings(phases)},
             {"text", strings(lines)},
             {"columns", strings(columns)},
             {"values", matrix(log.size(), columns.size(), [&](std::size_t i, std::size_t j) {
                  return j < log[i].values.size() ? log[i].values[j] : not_a_number;
              })}});
    }

    /// The results of many runs: outputs, end times, status, messages, event logs and,
    /// if kept, recordings.
    md::StructArray batch_results(const std::vector<flukt::BatchResult>& results,
                                  const std::vector<std::string>& columns,
                                  const std::vector<std::string>& event_columns,
                                  bool keep_recordings) {
        const std::size_t n = results.size();
        std::vector<double> end_time;
        std::vector<std::string> status;
        std::vector<std::string> message;
        md::CellArray logs = factory_.createCellArray({n, 1});
        md::CellArray recordings = factory_.createCellArray({keep_recordings ? n : 0, 1});
        for (std::size_t i = 0; i < n; ++i) {
            end_time.push_back(results[i].end_time);
            status.push_back(status_name(results[i].status));
            message.push_back(results[i].status.message);
            logs[i] = events(results[i].events, event_columns);
            if (keep_recordings) {
                md::CellArray recs = factory_.createCellArray({results[i].recordings.size(), 1});
                for (std::size_t k = 0; k < results[i].recordings.size(); ++k) {
                    recs[k] = recording(results[i].recordings[k]);
                }
                recordings[i] = recs;
            }
        }
        return structure({{"columns", strings(columns)},
                          {"outputs", matrix(n, columns.size(),
                                             [&](std::size_t i, std::size_t j) {
                                                 // A run that failed in its setup has no outputs.
                                                 return j < results[i].outputs.size()
                                                            ? results[i].outputs[j]
                                                            : not_a_number;
                                             })},
                          {"end_time", column(end_time)},
                          {"status", strings(status)},
                          {"message", strings(message)},
                          {"events", logs},
                          {"recordings", recordings}});
    }

    /// The values drawn for a study: the names, and a runs x names matrix.
    md::StructArray samples(const std::vector<flukt::Variant>& variants) {
        std::vector<std::string> names;
        if (!variants.empty()) {
            for (const auto& start : variants.front().start_values) {
                names.push_back(start.first);
            }
        }
        return structure(
            {{"columns", strings(names)},
             {"values", matrix(variants.size(), names.size(), [&](std::size_t i, std::size_t j) {
                  return variants[i].start_values[j].second;
              })}});
    }

    // ---- Objects ---------------------------------------------------------------------------

    double add(Object object) {
        if (objects_.empty()) {
            mexLock(); // stay loaded while MATLAB holds objects
        }
        const std::uint64_t id = next_id_++;
        objects_.emplace(id, std::move(object));
        return static_cast<double>(id);
    }

    std::pair<std::uint64_t, Object*> object(const md::Array& a) {
        const double id = number(a, "an object's number");
        const auto found = objects_.find(static_cast<std::uint64_t>(id));
        if (id <= 0 || found == objects_.end()) {
            fail("flukt:usage", "this Flukt object no longer exists: it was deleted, cleared "
                                "with 'clear mex', or loaded from a MAT file");
        }
        return {found->first, &found->second};
    }

    /// Marks a simulation or group as used by the current call. One that a call further out
    /// uses (a callback's own simulation, while it runs) cannot be used.
    void hold(std::uint64_t id) {
        if (current_ == nullptr ||
            std::find(current_->held.begin(), current_->held.end(), id) != current_->held.end()) {
            return;
        }
        if (busy_.contains(id)) {
            fail("flukt:usage",
                 "this simulation is running the MATLAB callback that is using it, and cannot be "
                 "used from it: a controller reads and assigns variables through the context it "
                 "is given (c.get, c.set)");
        }
        busy_.insert(id);
        current_->held.push_back(id);
    }

    /// A model, shared: a callback may delete the MATLAB object while the model runs.
    std::shared_ptr<ModelObject> model(const md::Array& a) {
        const auto [id, o] = object(a);
        if (auto* m = std::get_if<std::shared_ptr<ModelObject>>(o)) {
            return *m;
        }
        fail("flukt:usage", "not a model");
    }

    std::shared_ptr<flukt::Simulation> simulation(const md::Array& a, bool to_change = false) {
        const auto [id, o] = object(a);
        if (auto* s = std::get_if<SimulationObject>(o)) {
            if (to_change && s->member) {
                fail("flukt:usage", "this simulation is a member of a group: run the group, "
                                    "and set the member's variables through the group");
            }
            hold(id);
            return s->sim;
        }
        fail("flukt:usage", "not a simulation");
    }

    GroupObject group_object(const md::Array& a) {
        const auto [id, o] = object(a);
        if (auto* g = std::get_if<GroupObject>(o)) {
            hold(id);
            return *g;
        }
        fail("flukt:usage", "not a group");
    }

    std::shared_ptr<flukt::Group> group(const md::Array& a) { return group_object(a).group; }

    /// Raises flukt:simulation if a run failed.
    void check_run(const flukt::RunStatus& status) {
        if (status.failed()) {
            fail("flukt:simulation", status.message);
        }
    }

    // ---- Callbacks -------------------------------------------------------------------------

    /// The setup options with the MATLAB callbacks kept in callbackTable as number `key` (0:
    /// none), named `names`. Each serves as a definition and as a controller, as the
    /// configuration uses it.
    flukt::SetupOptions setup_options(const md::Array& key, const md::Array& names) {
        flukt::SetupOptions options;
        const double k = number(key, "the callbacks' number");
        if (k == 0) {
            return options;
        }
        // First, so that MATLAB lets go of them whatever happens next.
        const auto set = std::make_shared<CallbackSet>(k, released_);
        auto callbacks = std::make_shared<flukt::Callbacks>();
        const std::vector<std::string> all = texts(names, "the callbacks' names");
        for (std::size_t i = 0; i < all.size(); ++i) {
            const Callback callback{set, static_cast<double>(i + 1), all[i]};
            callbacks->functions[all[i]] = [this, callback](std::span<const double> inputs) {
                return call_function(callback, inputs);
            };
            callbacks->controllers[all[i]] = [this, callback](flukt::ActionContext& context) {
                return call_controller(callback, context);
            };
        }
        options.callbacks = std::move(callbacks);
        return options;
    }

    void on_matlab_thread(const std::string& name) const {
        if (std::this_thread::get_id() != matlab_thread_) {
            throw flukt::Error("the MATLAB callback '" + name +
                               "' was called on another thread than MATLAB's, where MATLAB "
                               "cannot run: a group given MATLAB callbacks must step its members "
                               "on one thread (\"threads\": 1)");
        }
    }

    /// Calls callbackTable; an error in it, or in the callback, fails the run with its message.
    md::Array call_matlab(const std::string& name, const std::vector<md::Array>& args) {
        try {
            return getEngine()->feval(u"callbackTable", args);
        } catch (const matlab::engine::MATLABException& e) {
            const std::string text = u8(e.getMessageText());
            if (e.getMessageID() == "flukt:callback") {
                throw flukt::Error(text);
            }
            throw flukt::Error("callback '" + name + "' raised an error: " + text);
        } catch (const matlab::engine::Exception& e) {
            throw flukt::Error("callback '" + name + "' raised an error: " + e.what());
        }
    }

    double call_function(const Callback& f, std::span<const double> inputs) {
        on_matlab_thread(f.name);
        const md::Array result =
            call_matlab(f.name, {char_array("function"), scalar(f.set->key), scalar(f.index),
                                 column(std::vector<double>(inputs.begin(), inputs.end()))});
        if (result.getType() != md::ArrayType::DOUBLE || result.getNumberOfElements() != 1) {
            throw flukt::Error("callback '" + f.name + "' must return one real number");
        }
        return md::TypedArray<double>(result)[0];
    }

    double call_controller(const Callback& f, flukt::ActionContext& context) {
        on_matlab_thread(f.name);
        const std::uint64_t id = next_context_++;
        contexts_.emplace(id, &context);
        struct Close {
            std::map<std::uint64_t, flukt::ActionContext*>& contexts;
            std::uint64_t id;
            Close(std::map<std::uint64_t, flukt::ActionContext*>& c, std::uint64_t i)
                : contexts(c), id(i) {}
            Close(const Close&) = delete;
            Close& operator=(const Close&) = delete;
            ~Close() { contexts.erase(id); }
        } close(contexts_, id);
        const md::Array result =
            call_matlab(f.name, {char_array("controller"), scalar(f.set->key), scalar(f.index),
                                 scalar(static_cast<double>(id)), scalar(context.time()),
                                 char_array(context.phase())});
        if (result.getNumberOfElements() == 0) {
            return not_a_number;
        }
        if (result.getType() != md::ArrayType::DOUBLE || result.getNumberOfElements() != 1) {
            throw flukt::Error("controller '" + f.name +
                               "' must return the time until it runs next (s), or nothing");
        }
        return md::TypedArray<double>(result)[0];
    }

    /// Tells callbackTable which sets of callbacks no simulation uses any more.
    void release_callbacks() {
        std::vector<double> keys;
        {
            const std::lock_guard<std::mutex> lock(released_->mutex);
            keys.swap(released_->keys);
        }
        if (keys.empty()) {
            return;
        }
        try {
            getEngine()->feval(u"callbackTable", 0,
                               std::vector<md::Array>{char_array("remove"), column(keys)});
        } catch (const matlab::engine::Exception&) {
            // MATLAB then keeps the function handles until it closes; nothing else depends on it.
        }
    }

    flukt::ActionContext& context(const md::Array& a) {
        const auto found =
            contexts_.find(static_cast<std::uint64_t>(number(a, "the context's number")));
        if (found == contexts_.end()) {
            fail("flukt:usage", "this controller context is no longer valid: use it only while "
                                "the controller runs");
        }
        return *found->second;
    }

    // ---- Commands: the library -------------------------------------------------------------

    void version(Call& c) {
        need(c, 0);
        c.outputs[0] = char_array(std::string(flukt::version()));
        if (c.outputs.size() > 1) {
            c.outputs[1] = char_array(std::string(flukt::git_revision()));
        }
    }

    void info(Call& c) {
        need(c, 0);
#ifdef FLUKT_WITH_LUA
        const bool lua = true;
#else
        const bool lua = false;
#endif
        c.outputs[0] = json_text({{"version", std::string(flukt::version())},
                                  {"revision", std::string(flukt::git_revision())},
                                  {"has_lua", lua},
                                  {"has_erfa", flukt::has_time_scales()}});
    }

    void count(Call& c) {
        need(c, 0);
        c.outputs[0] = scalar(static_cast<double>(objects_.size()));
    }

    void delete_object(Call& c) {
        need(c, 1);
        const auto found = objects_.find(static_cast<std::uint64_t>(number(c[0], "the number")));
        if (found != objects_.end()) {
            objects_.erase(found);
            if (objects_.empty()) {
                mexUnlock();
            }
        }
    }

    void convert(Call& c) {
        need(c, 3);
        if (c[0].getType() != md::ArrayType::DOUBLE) {
            fail("flukt:usage", "the value must be double");
        }
        const flukt::Conversion conv =
            flukt::conversion(text(c[1], "the unit"), text(c[2], "the unit"));
        md::TypedArray<double> out(c[0]);
        for (auto& x : out) {
            x = conv(x);
        }
        c.outputs[0] = out;
    }

    void magnetic_field(Call& c) {
        need(c, 5);
        const std::string name = text(c[0], "the model");
        flukt::GeomagModel g = flukt::GeomagModel::igrf14;
        if (name == "wmm") {
            g = flukt::GeomagModel::wmm2025;
        } else if (name != "igrf") {
            throw flukt::Error("magneticField: the model is \"igrf\" or \"wmm\", not \"" + name +
                               "\"");
        }
        const double year = number(c[1], "the year");
        const double lat = number(c[2], "the latitude");
        const double lon = number(c[3], "the longitude");
        const double alt = number(c[4], "the altitude");
        const flukt::Vec3 fixed = flukt::geodetic_to_fixed({lat, lon, alt}, flukt::wgs84);
        const flukt::Vec3 ned = flukt::transpose_times(flukt::c_fixed_ned(lat, lon),
                                                       flukt::geomagnetic_field(g, year, fixed));
        c.outputs[0] = column({ned.x, ned.y, ned.z});
    }

    static flukt::json plugin_json(const flukt::PluginInfo& p) {
        return {{"name", p.name},
                {"version", p.version},
                {"description", p.description},
                {"file", p.file},
                {"sha256", p.sha256},
                {"model_types", p.model_types},
                {"controller_types", p.controller_types}};
    }

    void load_plugin(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(plugin_json(flukt::load_plugin(text(c[0], "the path"))));
    }

    void plugins(Call& c) {
        need(c, 0);
        flukt::json out = flukt::json::array();
        for (const auto& p : flukt::loaded_plugins()) {
            out.push_back(plugin_json(*p));
        }
        c.outputs[0] = json_text(out);
    }

    void unit_symbols(Call& c) {
        need(c, 0);
        flukt::json out = flukt::json::array();
        for (const flukt::UnitSymbol& u : flukt::unit_symbols()) {
            out.push_back({{"symbol", u.symbol}, {"name", u.name}, {"prefixes", u.prefixes}});
        }
        c.outputs[0] = json_text(out);
    }

    void parse_jsonc(Call& c) {
        need(c, 2);
        c.outputs[0] = json_text(flukt::parse_json(text(c[0], "the text"), text(c[1], "the name")));
    }

    /// A text file as Flukt reads it (UTF-8).
    void read_text(Call& c) {
        need(c, 1);
        c.outputs[0] = char_array(read_file(text(c[0], "the path")));
    }

    void read_vehicle(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(flukt::read_vehicle(text(c[0], "the path")));
    }

    void check_vehicle(Call& c) {
        need(c, 2);
        c.outputs[0] =
            json_text(flukt::check_vehicle(text(c[0], "the path"), logical(c[1], "run")));
    }

    /// The data files that Flukt does not ship (flukt.download): name, file, url, description
    /// and kind of each.
    void data_files(Call& c) {
        need(c, 0);
        flukt::json list = flukt::json::array();
        for (const flukt::DataFile& f : flukt::data_files()) {
            list.push_back({{"name", f.name},
                            {"file", f.file},
                            {"url", f.url},
                            {"description", f.description},
                            {"kind", f.kind}});
        }
        c.outputs[0] = json_text(list);
    }

    /// Checks a file fetched for a data file (its name, and the path of what was fetched).
    void check_data_file(Call& c) {
        need(c, 2);
        const std::string name = text(c[0], "the name");
        const flukt::DataFile* file = flukt::find_data_file(name);
        if (file == nullptr) {
            fail("flukt:usage", "Flukt knows no data file '" + name + "'");
        }
        flukt::check_data_file(*file, flukt::DiskFileProvider().read(text(c[1], "the path"), ""));
    }

    void export_fmu(Call& c) {
        need(c, 10);
        flukt::FmuOptions o;
        o.configuration = text(c[0], "the configuration");
        o.output = text(c[1], "the output");
        o.fmi_version = static_cast<int>(number(c[2], "the FMI version"));
        o.inputs = texts(c[3], "the inputs");
        o.parameters = texts(c[4], "the parameters");
        o.outputs = texts(c[5], "the outputs");
        o.binary = text(c[6], "the FMU library");
        o.model_name = text(c[7], "the model name");
        o.step = number(c[8], "the step");
        o.stop_time = number(c[9], "the stop time");
        const flukt::FmuReport r = flukt::export_fmu(o);
        c.outputs[0] = json_text({{"file", r.file},
                                  {"model_identifier", r.model_identifier},
                                  {"platform", r.platform},
                                  {"variables", r.variables},
                                  {"files", r.files},
                                  {"bytes", r.bytes}});
    }

    // ---- Commands: models ------------------------------------------------------------------

    static std::string read_file(const std::string& path) {
        try {
            return flukt::DiskFileProvider().read(path, "");
        } catch (const flukt::ConfigError&) {
            throw;
        } catch (const flukt::Error& e) {
            throw flukt::ConfigError("", e.what());
        }
    }

    double make_model(flukt::json config, const std::string& base_dir,
                      const flukt::SetupOptions& options) {
        auto m = std::make_shared<ModelObject>();
        m->batch = std::make_shared<const flukt::Batch>(config, base_dir, options);
        m->config = std::move(config);
        m->base_dir = base_dir;
        m->callbacks = options.callbacks != nullptr;
        return add(std::move(m));
    }

    /// model_from_file(path, callbacks' number, their names)
    void model_from_file(Call& c) {
        need(c, 3);
        const flukt::SetupOptions options = setup_options(c[1], c[2]);
        const std::string path = text(c[0], "the path");
        c.outputs[0] = scalar(make_model(flukt::parse_json(read_file(path), path),
                                         flukt::parent_folder(path), options));
    }

    /// model_from_text(text, folder, callbacks' number, their names)
    void model_from_text(Call& c) {
        need(c, 4);
        const flukt::SetupOptions options = setup_options(c[2], c[3]);
        c.outputs[0] = scalar(
            make_model(flukt::parse_json(text(c[0], "the configuration"), "the configuration"),
                       text(c[1], "the folder"), options));
    }

    /// Names, and one number each.
    std::vector<std::pair<std::string, double>> named_values(const md::Array& names,
                                                             const md::Array& values) {
        const std::vector<std::string> n = texts(names, "the names");
        const std::vector<double> v = numbers(values, "the values");
        if (n.size() != v.size()) {
            fail("flukt:usage", "as many values as names are needed");
        }
        std::vector<std::pair<std::string, double>> out;
        for (std::size_t i = 0; i < n.size(); ++i) {
            out.emplace_back(n[i], v[i]);
        }
        return out;
    }

    void model_simulation(Call& c) {
        need(c, 3);
        const auto m = model(c[0]);
        auto sim = std::make_shared<flukt::Simulation>(m->batch->model(), named_values(c[1], c[2]));
        c.outputs[0] = scalar(add(SimulationObject{std::move(sim)}));
    }

    void model_provenance(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(model(c[0])->batch->model()->provenance);
    }

    void model_variables(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(model(c[0])->batch->model()->vars.names());
    }

    void model_phases(Call& c) {
        need(c, 1);
        std::vector<std::string> out;
        for (const flukt::PhaseProgram& p : model(c[0])->batch->model()->phases) {
            out.push_back(p.name);
        }
        c.outputs[0] = strings(out);
    }

    void model_output_columns(Call& c) {
        need(c, 2);
        c.outputs[0] = strings(model(c[0])->batch->output_columns(texts(c[1], "the names")));
    }

    /// model_run_batch(model, names, values (runs x names), overlays (JSON list or ""),
    ///                 outputs, event_outputs, end_time (NaN: none), threads, keep_recordings)
    void model_run_batch(Call& c) {
        need(c, 9);
        const auto m = model(c[0]);
        const std::vector<std::string> names = texts(c[1], "the names");
        const md::Array values_array = c[2];
        const std::vector<double> values = numbers(values_array, "the start values");
        const std::string overlays = text(c[3], "the overlays");
        std::vector<flukt::Variant> variants;
        if (!names.empty()) {
            const std::size_t runs = values_array.getDimensions()[0];
            if (values.size() != runs * names.size()) {
                fail("flukt:usage", "the start values must be a matrix with a column per name");
            }
            variants.resize(runs);
            for (std::size_t i = 0; i < runs; ++i) {
                for (std::size_t j = 0; j < names.size(); ++j) {
                    variants[i].start_values.emplace_back(names[j], values[j * runs + i]);
                }
            }
        }
        if (!overlays.empty()) {
            const flukt::json list = flukt::parse_json(overlays, "the overlays");
            if (names.empty()) {
                variants.resize(list.size());
            } else if (list.size() != variants.size()) {
                fail("flukt:usage", "there are " + std::to_string(list.size()) + " overlays for " +
                                        std::to_string(variants.size()) + " runs of start values");
            }
            for (std::size_t i = 0; i < list.size(); ++i) {
                variants[i].overlay = list[i];
            }
        }
        if (names.empty() && overlays.empty()) {
            fail("flukt:usage", "give start values, overlays or both");
        }
        flukt::BatchOptions o;
        o.outputs = texts(c[4], "the outputs");
        o.event_outputs = texts(c[5], "the event outputs");
        const double end_time = number(c[6], "the end time");
        if (!std::isnan(end_time)) {
            o.end_time = end_time;
        }
        o.threads = static_cast<int>(number(c[7], "the threads"));
        if (m->callbacks) {
            o.threads = 1; // MATLAB runs only on its own thread
        }
        o.keep_recordings = logical(c[8], "keep recordings");
        const std::vector<flukt::BatchResult> results = m->batch->run(variants, o);
        c.outputs[0] = batch_results(results, m->batch->output_columns(o.outputs),
                                     m->batch->output_columns(o.event_outputs), o.keep_recordings);
    }

    /// The Monte Carlo section of a study: the configuration's (or the group's), with spec
    /// (JSON or "") merged over it, and runs, seed and threads (NaN: as given) over that.
    flukt::MonteCarloSpec study_spec(flukt::json section, Call& c, std::size_t first,
                                     const std::string& owner) {
        const std::string spec = text(c[first], "the spec");
        if (!spec.empty()) {
            const flukt::json s = flukt::parse_json(spec, "Spec");
            section = section.is_null() ? s : flukt::merge_settings(section, s);
        }
        if (section.is_null()) {
            throw flukt::ConfigError("monte_carlo", "the " + owner +
                                                        " has no \"monte_carlo\" section; give "
                                                        "one as Spec");
        }
        const double runs = number(c[first + 1], "the runs");
        const double seed = number(c[first + 2], "the seed");
        const double threads = number(c[first + 3], "the threads");
        if (!std::isnan(runs)) {
            section["runs"] = static_cast<long long>(runs);
        }
        if (!std::isnan(seed)) {
            section["seed"] = static_cast<long long>(seed);
        }
        if (!std::isnan(threads)) {
            section["threads"] = static_cast<int>(threads);
        }
        return flukt::parse_monte_carlo(section);
    }

    /// model_monte_carlo(model, spec, runs, seed, threads)
    void model_monte_carlo(Call& c) {
        need(c, 5);
        const auto m = model(c[0]);
        flukt::MonteCarloSpec s =
            study_spec(flukt::monte_carlo_section(m->config, m->base_dir), c, 1, "configuration");
        if (m->callbacks) {
            s.options.threads = 1; // MATLAB runs only on its own thread
        }
        flukt::check_monte_carlo(s, *m->batch->model());
        const std::vector<flukt::Variant> variants = flukt::monte_carlo_variants(s);
        const std::vector<flukt::BatchResult> results = m->batch->run(variants, s.options);
        c.outputs[0] = batch_results(results, m->batch->output_columns(s.options.outputs),
                                     m->batch->output_columns(s.options.event_outputs),
                                     s.options.keep_recordings);
        c.outputs[1] = samples(variants);
        c.outputs[2] = scalar(static_cast<double>(s.seed));
    }

    // ---- Commands: simulations -------------------------------------------------------------

    /// sim_from_file(path, callbacks' number, their names)
    void sim_from_file(Call& c) {
        need(c, 3);
        const flukt::SetupOptions options = setup_options(c[1], c[2]);
        auto sim = std::make_shared<flukt::Simulation>(
            flukt::Simulation::from_file(text(c[0], "the path"), options));
        c.outputs[0] = scalar(add(SimulationObject{std::move(sim)}));
    }

    /// sim_from_text(text, folder, callbacks' number, their names)
    void sim_from_text(Call& c) {
        need(c, 4);
        const flukt::SetupOptions options = setup_options(c[2], c[3]);
        auto sim = std::make_shared<flukt::Simulation>(flukt::Simulation::from_text(
            text(c[0], "the configuration"), text(c[1], "the folder"), options));
        c.outputs[0] = scalar(add(SimulationObject{std::move(sim)}));
    }

    void sim_run(Call& c) {
        need(c, 1);
        auto s = simulation(c[0], true);
        s->run();
        check_run(s->status());
    }

    void sim_advance_to(Call& c) {
        need(c, 2);
        auto s = simulation(c[0], true);
        s->advance_to(number(c[1], "the time"));
        check_run(s->status());
    }

    void sim_advance_by(Call& c) {
        need(c, 2);
        auto s = simulation(c[0], true);
        s->advance_by(number(c[1], "the time"));
        check_run(s->status());
    }

    void sim_step(Call& c) {
        need(c, 1);
        auto s = simulation(c[0], true);
        s->step();
        check_run(s->status());
    }

    void sim_initialize(Call& c) {
        need(c, 1);
        simulation(c[0], true)->initialize();
    }

    void sim_time(Call& c) {
        need(c, 1);
        c.outputs[0] = scalar(simulation(c[0])->time());
    }

    void sim_phase(Call& c) {
        need(c, 1);
        c.outputs[0] = char_array(simulation(c[0])->phase());
    }

    void sim_status(Call& c) {
        need(c, 1);
        const flukt::RunStatus& s = simulation(c[0])->status();
        c.outputs[0] = char_array(status_name(s));
        if (c.outputs.size() > 1) {
            c.outputs[1] = char_array(s.message);
        }
    }

    void sim_get(Call& c) {
        need(c, 2);
        c.outputs[0] = value(simulation(c[0])->get_values(text(c[1], "the name")));
    }

    void sim_set(Call& c) {
        need(c, 3);
        auto s = simulation(c[0], true);
        const std::string name = text(c[1], "the name");
        const std::vector<double> v = numbers(c[2], "the value");
        if (v.size() == 1) {
            s->set(name, v[0]);
        } else {
            s->set_values(name, v);
        }
    }

    void sim_variables(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(simulation(c[0])->model().vars.names());
    }

    void sim_recorder_names(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(simulation(c[0])->recorder_names());
    }

    void sim_results(Call& c) {
        need(c, 2);
        c.outputs[0] = recording(simulation(c[0])->results(text(c[1], "the recorder")));
    }

    /// A recording in a file format: text as char, the binary formats as uint8.
    md::Array encoded(const std::string& content, flukt::FileFormat f) {
        if (flukt::is_text(f)) {
            return char_array(content);
        }
        const auto* bytes = reinterpret_cast<const std::uint8_t*>(content.data());
        return factory_.createArray<std::uint8_t>({content.size(), 1}, bytes,
                                                  bytes + content.size());
    }

    void sim_recording(Call& c) {
        need(c, 3);
        const flukt::FileFormat f = flukt::format_named(text(c[2], "the format"));
        c.outputs[0] = encoded(simulation(c[0])->recording(text(c[1], "the recorder"), f), f);
    }

    void sim_write_recording(Call& c) {
        need(c, 3);
        simulation(c[0])->write_recording(text(c[1], "the recorder"), text(c[2], "the path"));
    }

    void sim_events(Call& c) {
        need(c, 1);
        auto s = simulation(c[0]);
        c.outputs[0] = events(s->events(), s->snapshot_columns());
    }

    void sim_set_snapshot_variables(Call& c) {
        need(c, 2);
        simulation(c[0], true)->set_snapshot_variables(texts(c[1], "the names"));
    }

    void sim_state_names(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(simulation(c[0])->state_names());
    }

    void sim_state(Call& c) {
        need(c, 1);
        c.outputs[0] = column(simulation(c[0])->state());
    }

    void sim_set_state(Call& c) {
        need(c, 2);
        simulation(c[0], true)->set_state(numbers(c[1], "the state"));
    }

    /// sim_derivative(sim, t (NaN: now), y ([]: now))
    void sim_derivative(Call& c) {
        need(c, 3);
        auto s = simulation(c[0]);
        const double t = number(c[1], "the time");
        const std::vector<double> y = numbers(c[2], "the state");
        if (std::isnan(t) && y.empty()) {
            c.outputs[0] = column(s->derivative());
            return;
        }
        c.outputs[0] =
            column(s->derivative(std::isnan(t) ? s->time() : t, y.empty() ? s->state() : y));
    }

    /// sim_linearize(sim, inputs, outputs, states, step names, step sizes)
    void sim_linearize(Call& c) {
        need(c, 6);
        auto s = simulation(c[0]);
        flukt::LinearizeOptions o;
        o.inputs = texts(c[1], "the inputs");
        o.outputs = texts(c[2], "the outputs");
        o.states = texts(c[3], "the states");
        for (const auto& step : named_values(c[4], c[5])) {
            o.steps[step.first] = step.second;
        }
        const flukt::LinearModel lm = s->linearize(o);
        md::TypedArray<std::complex<double>> eig =
            factory_.createArray<std::complex<double>>({lm.eigenvalues.size(), 1});
        for (std::size_t i = 0; i < lm.eigenvalues.size(); ++i) {
            eig[i] = lm.eigenvalues[i];
        }
        c.outputs[0] = structure({{"time", scalar(lm.time)},
                                  {"phase", char_array(lm.phase)},
                                  {"states", strings(lm.states)},
                                  {"inputs", strings(lm.inputs)},
                                  {"outputs", strings(lm.outputs)},
                                  {"A", matrix(lm.a)},
                                  {"B", matrix(lm.b)},
                                  {"C", matrix(lm.c)},
                                  {"D", matrix(lm.d)},
                                  {"errors", structure({{"A", matrix(lm.a_error)},
                                                        {"B", matrix(lm.b_error)},
                                                        {"C", matrix(lm.c_error)},
                                                        {"D", matrix(lm.d_error)}})},
                                  {"eigenvalues", eig},
                                  {"modes", json_text(flukt::describe_modes(lm.eigenvalues))}});
    }

    void sim_save(Call& c) {
        need(c, 2);
        c.outputs[0] = json_text(simulation(c[0])->save(logical(c[1], "recordings")));
    }

    void sim_restore(Call& c) {
        need(c, 2);
        const auto m = model(c[0]);
        auto sim = std::make_shared<flukt::Simulation>(flukt::Simulation::restore(
            m->batch->model(), flukt::parse_json(text(c[1], "the snapshot"), "snapshot")));
        c.outputs[0] = scalar(add(SimulationObject{std::move(sim)}));
    }

    void sim_start_sensitivities(Call& c) {
        need(c, 2);
        simulation(c[0], true)->start_sensitivities(texts(c[1], "the parameters"));
    }

    void sim_sensitivities(Call& c) {
        need(c, 1);
        const flukt::Sensitivities& s = simulation(c[0])->sensitivities();
        c.outputs[0] = structure({{"start_time", scalar(s.start_time)},
                                  {"time", scalar(s.time)},
                                  {"states", strings(s.states)},
                                  {"parameters", strings(s.parameters)},
                                  {"state_transition", matrix(s.state_transition)},
                                  {"parameter_sensitivity", matrix(s.parameter_sensitivity)},
                                  {"notes", strings(s.notes)}});
    }

    void sim_stop_sensitivities(Call& c) {
        need(c, 1);
        simulation(c[0], true)->stop_sensitivities();
    }

    void sim_has_sensitivities(Call& c) {
        need(c, 1);
        c.outputs[0] = factory_.createScalar(simulation(c[0])->has_sensitivities());
    }

    void sim_restart(Call& c) {
        need(c, 3);
        auto s = simulation(c[0], true);
        const std::string phase = text(c[2], "the phase");
        s->restart(number(c[1], "the time"), phase.empty() ? s->phase() : phase);
    }

    void sim_releases(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(simulation(c[0])->releases());
    }

    void sim_provenance(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(simulation(c[0])->provenance());
    }

    void sim_resolved_config(Call& c) {
        need(c, 2);
        c.outputs[0] = json_text(simulation(c[0])->resolved_config(text(c[1], "the phase")));
    }

    /// The folder, all, the format, and optionally the name of the resolved configuration's
    /// file (flukt.run gives flukt run's, <name>.resolved.json).
    void sim_write_outputs(Call& c) {
        need(c, 4, 5);
        const std::string resolved =
            c.size() > 4 ? text(c[4], "the name") : std::string("resolved_configuration.json");
        c.outputs[0] = strings(flukt::write_outputs(
            *simulation(c[0]), text(c[1], "the folder"), resolved, logical(c[2], "all"),
            flukt::format_named(text(c[3], "the format"))));
    }

    void sim_statistics(Call& c) {
        need(c, 1);
        const flukt::RunStatistics st = simulation(c[0])->statistics();
        c.outputs[0] =
            structure({{"steps", scalar(static_cast<double>(st.steps))},
                       {"rejected_steps", scalar(static_cast<double>(st.rejected_steps))},
                       {"evaluations", scalar(static_cast<double>(st.evaluations))}});
    }

    void sim_summary(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(flukt::run_summary(*simulation(c[0])));
    }

    /// What flukt run prints after the run, with the files written (flukt.run).
    void sim_report(Call& c) {
        need(c, 2);
        auto s = simulation(c[0]);
        c.outputs[0] =
            char_array(flukt::run_report(flukt::run_summary(*s), texts(c[1], "the files")));
    }

    void sim_warnings(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(flukt::to_json(flukt::run_warnings(*simulation(c[0]))));
    }

    void sim_clone(Call& c) {
        need(c, 1);
        auto copy = std::make_shared<flukt::Simulation>(simulation(c[0])->clone());
        c.outputs[0] = scalar(add(SimulationObject{std::move(copy)}));
    }

    // ---- Commands: groups ------------------------------------------------------------------

    double add_group(flukt::Group group, const flukt::SetupOptions& options) {
        return add(GroupObject{std::make_shared<flukt::Group>(std::move(group)),
                               options.callbacks != nullptr});
    }

    /// group_from_file(path, callbacks' number, their names)
    void group_from_file(Call& c) {
        need(c, 3);
        const flukt::SetupOptions options = setup_options(c[1], c[2]);
        c.outputs[0] =
            scalar(add_group(flukt::Group::from_file(text(c[0], "the path"), options), options));
    }

    /// group_from_text(text, folder, callbacks' number, their names)
    void group_from_text(Call& c) {
        need(c, 4);
        const flukt::SetupOptions options = setup_options(c[2], c[3]);
        c.outputs[0] = scalar(add_group(
            flukt::Group::from_text(text(c[0], "the group"), text(c[1], "the folder"), options),
            options));
    }

    void group_run(Call& c) {
        need(c, 1);
        auto g = group(c[0]);
        g->run();
        check_run(g->status());
    }

    void group_advance_to(Call& c) {
        need(c, 2);
        auto g = group(c[0]);
        g->advance_to(number(c[1], "the time"));
        check_run(g->status());
    }

    void group_time(Call& c) {
        need(c, 1);
        c.outputs[0] = scalar(group(c[0])->time());
    }

    void group_status(Call& c) {
        need(c, 1);
        auto g = group(c[0]);
        c.outputs[0] = char_array(status_name(g->status()));
        if (c.outputs.size() > 1) {
            c.outputs[1] = char_array(g->status().message);
        }
    }

    void group_members(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(group(c[0])->member_names());
    }

    /// A member's simulation, to read: it keeps the group alive.
    void group_member(Call& c) {
        need(c, 2);
        auto g = group(c[0]);
        flukt::Simulation& member = g->member(text(c[1], "the member"));
        c.outputs[0] =
            scalar(add(SimulationObject{std::shared_ptr<flukt::Simulation>(g, &member), true}));
    }

    void group_get(Call& c) {
        need(c, 2);
        c.outputs[0] = value(group(c[0])->get_values(text(c[1], "the name")));
    }

    void group_set(Call& c) {
        need(c, 3);
        auto g = group(c[0]);
        const std::string name = text(c[1], "the name");
        const std::vector<double> v = numbers(c[2], "the value");
        if (v.size() == 1) {
            g->set(name, v[0]);
        } else {
            g->set_values(name, v);
        }
    }

    void group_variables(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(group(c[0])->variable_names());
    }

    void group_recorder_names(Call& c) {
        need(c, 1);
        c.outputs[0] = strings(group(c[0])->recorder_names());
    }

    void group_results(Call& c) {
        need(c, 2);
        c.outputs[0] = recording(group(c[0])->results(text(c[1], "the recorder")));
    }

    void group_recording(Call& c) {
        need(c, 3);
        const flukt::FileFormat f = flukt::format_named(text(c[2], "the format"));
        c.outputs[0] = encoded(group(c[0])->recording(text(c[1], "the recorder"), f), f);
    }

    void group_write_recording(Call& c) {
        need(c, 3);
        group(c[0])->write_recording(text(c[1], "the recorder"), text(c[2], "the path"));
    }

    void group_write_outputs(Call& c) {
        need(c, 4, 5);
        const std::string resolved =
            c.size() > 4 ? text(c[4], "the name") : std::string("resolved_group.json");
        c.outputs[0] = strings(flukt::write_group_outputs(
            *group(c[0]), text(c[1], "the folder"), resolved, logical(c[2], "all"),
            flukt::format_named(text(c[3], "the format"))));
    }

    void group_events(Call& c) {
        need(c, 1);
        c.outputs[0] = events(group(c[0])->events(), {});
    }

    void group_set_snapshot_variables(Call& c) {
        need(c, 2);
        group(c[0])->set_snapshot_variables(texts(c[1], "the names"));
    }

    void group_summary(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(flukt::group_summary(*group(c[0])));
    }

    void group_report(Call& c) {
        need(c, 2);
        auto g = group(c[0]);
        c.outputs[0] = char_array(
            flukt::group_report(*g, flukt::group_summary(*g), texts(c[1], "the files")));
    }

    void group_provenance(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(group(c[0])->provenance());
    }

    void group_resolved_config(Call& c) {
        need(c, 1);
        c.outputs[0] = json_text(group(c[0])->resolved_config());
    }

    void group_save(Call& c) {
        need(c, 2);
        c.outputs[0] = json_text(group(c[0])->save(logical(c[1], "recordings")));
    }

    /// group_restore(group text, folder, snapshot text, callbacks' number, their names)
    void group_restore(Call& c) {
        need(c, 5);
        const flukt::SetupOptions options = setup_options(c[3], c[4]);
        const flukt::json config = flukt::parse_json(text(c[0], "the group"), "the group");
        const flukt::json snapshot = flukt::parse_json(text(c[2], "the snapshot"), "snapshot");
        c.outputs[0] = scalar(add_group(
            flukt::Group::restore(config, text(c[1], "the folder"), snapshot, options), options));
    }

    /// group_monte_carlo(group, spec, runs, seed, threads)
    void group_monte_carlo(Call& c) {
        need(c, 5);
        const GroupObject o = group_object(c[0]);
        const std::shared_ptr<flukt::Group>& g = o.group;
        flukt::MonteCarloSpec s = study_spec(g->study_section(), c, 1, "group");
        if (o.callbacks) {
            s.options.threads = 1; // MATLAB runs only on its own thread
        }
        g->check_study(s);
        const std::vector<flukt::BatchResult> results = g->study(s);
        c.outputs[0] = batch_results(results, g->column_names(s.options.outputs),
                                     g->column_names(s.options.event_outputs), false);
        c.outputs[1] = samples(flukt::monte_carlo_variants(s));
        c.outputs[2] = scalar(static_cast<double>(s.seed));
    }

    void group_clone(Call& c) {
        need(c, 1);
        const GroupObject o = group_object(c[0]);
        c.outputs[0] =
            scalar(add(GroupObject{std::make_shared<flukt::Group>(*o.group), o.callbacks}));
    }

    // ---- Commands: the context of a controller written in MATLAB ---------------------------

    void context_get(Call& c) {
        need(c, 2);
        c.outputs[0] = value(context(c[0]).get_values(text(c[1], "the name")));
    }

    void context_set(Call& c) {
        need(c, 3);
        flukt::ActionContext& x = context(c[0]);
        const std::string name = text(c[1], "the name");
        const std::vector<double> v = numbers(c[2], "the value");
        if (v.size() == 1) {
            x.set(name, v[0]);
        } else {
            x.set_values(name, v);
        }
    }

    void context_log(Call& c) {
        need(c, 2);
        context(c[0]).log(text(c[1], "the text"));
    }

    void context_stop(Call& c) {
        need(c, 2);
        context(c[0]).stop(text(c[1], "the reason"));
    }
};

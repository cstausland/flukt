// The plain C interface (include/flukt/flukt.h) on top of the C++ API.

#include <flukt/flukt.h>
#include <flukt/flukt.hpp>
#include <flukt/io/output.hpp>
#include <flukt/sim/callbacks.hpp>

#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <utility>
#include <vector>

struct flukt_files {
    std::shared_ptr<flukt::MemoryFileProvider> provider =
        std::make_shared<flukt::MemoryFileProvider>();
};

struct flukt_callbacks {
    std::shared_ptr<flukt::Callbacks> callbacks = std::make_shared<flukt::Callbacks>();
};

struct flukt_context {
    flukt::ActionContext* context;
};

struct flukt_model {
    std::shared_ptr<const flukt::Model> model;
    std::string resolved;
    std::string provenance;
};

struct flukt_group {
    flukt::Group group;
    std::string text; ///< For the calls that return text.
};

struct flukt_simulation {
    flukt::Simulation simulation;
    mutable std::vector<std::string> recorders; ///< For flukt_recorder_name.
    std::string csv; ///< For flukt_recording_csv and flukt_recording_json.
    std::string releases;                       ///< For flukt_releases.
    std::string linear_model;                   ///< For flukt_linearize.
    std::string sensitivities;                  ///< For flukt_sensitivities.
    std::string snapshot;                       ///< For flukt_save.
};

namespace {

thread_local std::string last_error;

/// Runs `body`, turning exceptions into `fallback` and a message for flukt_last_error().
template <class Body, class Result>
Result guarded(Body&& body, Result fallback) noexcept {
    try {
        return body();
    } catch (const std::bad_alloc&) {
        last_error = "out of memory";
    } catch (const std::exception& e) {
        last_error = e.what();
    } catch (...) {
        last_error = "unknown error";
    }
    return fallback;
}

/// The same for calls that only report success.
template <class Body>
int guarded_ok(Body&& body) noexcept {
    return guarded(
        [&] {
            body();
            return FLUKT_OK;
        },
        FLUKT_ERROR);
}

int code(const flukt::RunStatus& s) noexcept {
    return s.finished() ? FLUKT_FINISHED : s.failed() ? FLUKT_FAILED : FLUKT_RUNNING;
}

void require(const void* p, const char* what) {
    if (p == nullptr) {
        throw flukt::Error(std::string(what) + " is NULL");
    }
}

flukt::SetupOptions options(const flukt_files* files, const flukt_callbacks* callbacks) {
    flukt::SetupOptions o;
    if (files != nullptr) {
        o.files = files->provider;
    }
    if (callbacks != nullptr) {
        o.callbacks = callbacks->callbacks;
    }
    return o;
}

flukt_model* make_model(const std::string& text, const std::string& source,
                        const std::string& base_dir, const flukt_files* files,
                        const flukt_callbacks* callbacks) {
    auto m = std::make_unique<flukt_model>();
    m->model =
        flukt::build_model(flukt::parse_json(text, source), base_dir, options(files, callbacks));
    return m.release();
}

const flukt::Recording& recording(const flukt_simulation* s, const char* recorder) {
    require(s, "the simulation");
    require(recorder, "the recorder's name");
    return s->simulation.results(recorder);
}

} // namespace

extern "C" {

const char* flukt_version(void) {
    static const std::string v(flukt::version());
    return v.c_str();
}

const char* flukt_git_revision(void) {
    static const std::string r(flukt::git_revision());
    return r.c_str();
}

const char* flukt_last_error(void) {
    return last_error.c_str();
}

int flukt_load_plugin(const char* path) {
    return guarded_ok([&] {
        require(path, "the plugin's path");
        (void)flukt::load_plugin(path);
    });
}

int flukt_convert(double value, const char* from_unit, const char* to_unit, double* result) {
    return guarded_ok([&] {
        require(from_unit, "the unit converted from");
        require(to_unit, "the unit converted to");
        require(result, "where the result goes");
        *result = flukt::convert(value, from_unit, to_unit);
    });
}

// ---- Files ------------------------------------------------------------------------------------

flukt_files* flukt_files_new(void) {
    return guarded([] { return new flukt_files; }, static_cast<flukt_files*>(nullptr));
}

int flukt_files_add(flukt_files* files, const char* path, const char* content, size_t size) {
    return guarded_ok([&] {
        require(files, "the files");
        require(path, "the path");
        require(content, "the content");
        files->provider->add(path, std::string(content, size));
    });
}

void flukt_files_free(flukt_files* files) {
    delete files;
}

// ---- Callbacks --------------------------------------------------------------------------------

flukt_callbacks* flukt_callbacks_new(void) {
    return guarded([] { return new flukt_callbacks; }, static_cast<flukt_callbacks*>(nullptr));
}

int flukt_callbacks_add_function(flukt_callbacks* callbacks, const char* name,
                                 flukt_function function, void* user_data) {
    return guarded_ok([&] {
        require(callbacks, "the callbacks");
        require(name, "the name");
        require(reinterpret_cast<const void*>(function), "the function");
        const std::string n = name;
        callbacks->callbacks->functions[n] = [function, user_data,
                                              n](std::span<const double> inputs) {
            double result = std::numeric_limits<double>::quiet_NaN();
            if (function(user_data, inputs.data(), inputs.size(), &result) != 0) {
                throw flukt::Error("the host function '" + n + "' reported a failure");
            }
            return result;
        };
    });
}

int flukt_callbacks_add_controller(flukt_callbacks* callbacks, const char* name,
                                   flukt_controller controller, void* user_data) {
    return guarded_ok([&] {
        require(callbacks, "the callbacks");
        require(name, "the name");
        require(reinterpret_cast<const void*>(controller), "the controller");
        const std::string n = name;
        callbacks->callbacks->controllers[n] = [controller, user_data,
                                                n](flukt::ActionContext& context) {
            flukt_context c{&context};
            double next = std::numeric_limits<double>::quiet_NaN();
            if (controller(user_data, &c, &next) != 0) {
                throw flukt::Error("the host controller '" + n + "' reported a failure" +
                                   (last_error.empty() ? std::string() : ": " + last_error));
            }
            return next;
        };
    });
}

void flukt_callbacks_free(flukt_callbacks* callbacks) {
    delete callbacks;
}

double flukt_context_time(const flukt_context* context) {
    return context != nullptr ? context->context->time() : std::numeric_limits<double>::quiet_NaN();
}

const char* flukt_context_phase(const flukt_context* context) {
    return context != nullptr ? context->context->phase().c_str() : "";
}

int flukt_context_get(const flukt_context* context, const char* name, double* value) {
    return guarded_ok([&] {
        require(context, "the context");
        require(name, "the name");
        require(value, "the value");
        *value = context->context->get(name);
    });
}

int flukt_context_set(flukt_context* context, const char* name, double value) {
    return guarded_ok([&] {
        require(context, "the context");
        require(name, "the name");
        context->context->set(name, value);
    });
}

int flukt_context_log(flukt_context* context, const char* text) {
    return guarded_ok([&] {
        require(context, "the context");
        require(text, "the text");
        context->context->log(text);
    });
}

int flukt_context_stop(flukt_context* context, const char* reason) {
    return guarded_ok([&] {
        require(context, "the context");
        context->context->stop(reason != nullptr ? reason : "stopped by the host");
    });
}

// ---- Models -----------------------------------------------------------------------------------

flukt_model* flukt_model_from_file(const char* path, const flukt_files* files,
                                   const flukt_callbacks* callbacks) {
    return guarded(
        [&] {
            require(path, "the path");
            const std::string text = files != nullptr ? files->provider->read(path, "")
                                                      : flukt::DiskFileProvider().read(path, "");
            return make_model(text, path, flukt::parent_folder(path), files, callbacks);
        },
        static_cast<flukt_model*>(nullptr));
}

flukt_model* flukt_model_from_text(const char* text, const char* base_dir, const flukt_files* files,
                                   const flukt_callbacks* callbacks) {
    return guarded(
        [&] {
            require(text, "the text");
            return make_model(text, "configuration", base_dir != nullptr ? base_dir : "", files,
                              callbacks);
        },
        static_cast<flukt_model*>(nullptr));
}

void flukt_model_free(flukt_model* model) {
    delete model;
}

const char* flukt_model_resolved_config(flukt_model* model) {
    return guarded(
        [&] {
            require(model, "the model");
            model->resolved = model->model->resolved.dump(2);
            return model->resolved.c_str();
        },
        static_cast<const char*>(nullptr));
}

const char* flukt_model_provenance(flukt_model* model) {
    return guarded(
        [&] {
            require(model, "the model");
            model->provenance = model->model->provenance.dump(2);
            return model->provenance.c_str();
        },
        static_cast<const char*>(nullptr));
}

// ---- Vehicle files ----------------------------------------------------------------------------

const char* flukt_read_vehicle(const char* path, const flukt_files* files) {
    thread_local std::string text;
    return guarded(
        [&] {
            require(path, "the path");
            const flukt::json v =
                files != nullptr
                    ? flukt::read_vehicle(path, "", *files->provider,
                                          *flukt::ModelRegistry::with_builtins())
                    : flukt::read_vehicle(path);
            text = v.dump(2);
            return text.c_str();
        },
        static_cast<const char*>(nullptr));
}

const char* flukt_check_vehicle(const char* path, const flukt_files* files, int run) {
    thread_local std::string text;
    return guarded(
        [&] {
            require(path, "the path");
            text = flukt::check_vehicle(path, run != 0, "", options(files, nullptr)).dump(2);
            return text.c_str();
        },
        static_cast<const char*>(nullptr));
}

// ---- Simulations ------------------------------------------------------------------------------

flukt_simulation* flukt_simulation_new(const flukt_model* model, const char* const* names,
                                       const double* values, size_t count) {
    return guarded(
        [&] {
            require(model, "the model");
            std::vector<std::pair<std::string, double>> start;
            if (count > 0) {
                require(names, "the names");
                require(values, "the values");
                for (std::size_t i = 0; i < count; ++i) {
                    require(names[i], "a name");
                    start.emplace_back(names[i], values[i]);
                }
            }
            return new flukt_simulation{flukt::Simulation(model->model, start), {}, {}, {}, {}, {}, {}};
        },
        static_cast<flukt_simulation*>(nullptr));
}

flukt_simulation* flukt_simulation_clone(const flukt_simulation* simulation) {
    return guarded(
        [&] {
            require(simulation, "the simulation");
            return new flukt_simulation{simulation->simulation.clone(), {}, {}, {}, {}, {}, {}};
        },
        static_cast<flukt_simulation*>(nullptr));
}

void flukt_simulation_free(flukt_simulation* simulation) {
    delete simulation;
}

int flukt_run(flukt_simulation* simulation) {
    return guarded(
        [&] {
            require(simulation, "the simulation");
            return code(simulation->simulation.run());
        },
        FLUKT_ERROR);
}

int flukt_advance_to(flukt_simulation* simulation, double time) {
    return guarded(
        [&] {
            require(simulation, "the simulation");
            return code(simulation->simulation.advance_to(time));
        },
        FLUKT_ERROR);
}

int flukt_advance_by(flukt_simulation* simulation, double span) {
    return guarded(
        [&] {
            require(simulation, "the simulation");
            return code(simulation->simulation.advance_by(span));
        },
        FLUKT_ERROR);
}

int flukt_step(flukt_simulation* simulation) {
    return guarded(
        [&] {
            require(simulation, "the simulation");
            return code(simulation->simulation.step());
        },
        FLUKT_ERROR);
}

int flukt_status(const flukt_simulation* simulation) {
    return simulation != nullptr ? code(simulation->simulation.status()) : FLUKT_ERROR;
}

const char* flukt_status_message(const flukt_simulation* simulation) {
    return simulation != nullptr ? simulation->simulation.status().message.c_str() : "";
}

double flukt_time(const flukt_simulation* simulation) {
    return simulation != nullptr ? simulation->simulation.time()
                                 : std::numeric_limits<double>::quiet_NaN();
}

const char* flukt_phase(const flukt_simulation* simulation) {
    return guarded(
        [&] {
            require(simulation, "the simulation");
            return simulation->simulation.phase().c_str();
        },
        "");
}

int flukt_get(const flukt_simulation* simulation, const char* name, double* value) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        require(name, "the name");
        require(value, "the value");
        *value = simulation->simulation.get(name);
    });
}

int flukt_get_values(const flukt_simulation* simulation, const char* name, double* values,
                     size_t capacity, size_t* count) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        require(name, "the name");
        const std::vector<double> v = simulation->simulation.get_values(name);
        for (std::size_t i = 0; i < v.size() && i < capacity; ++i) {
            values[i] = v[i];
        }
        if (count != nullptr) {
            *count = v.size();
        }
    });
}

int flukt_set(flukt_simulation* simulation, const char* name, double value) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        require(name, "the name");
        simulation->simulation.set(name, value);
    });
}

// ---- Recordings and events ----------------------------------------------------------------------

size_t flukt_recorder_count(const flukt_simulation* simulation) {
    return simulation != nullptr ? simulation->simulation.recorder_names().size() : 0;
}

const char* flukt_recorder_name(const flukt_simulation* simulation, size_t index) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            simulation->recorders = simulation->simulation.recorder_names();
            if (index >= simulation->recorders.size()) {
                throw flukt::Error("there are only " +
                                   std::to_string(simulation->recorders.size()) + " recorders");
            }
            return simulation->recorders[index].c_str();
        },
        static_cast<const char*>(nullptr));
}

int flukt_recording_size(const flukt_simulation* simulation, const char* recorder, size_t* rows,
                         size_t* columns) {
    return guarded_ok([&] {
        const flukt::Recording& r = recording(simulation, recorder);
        if (rows != nullptr) {
            *rows = r.rows();
        }
        if (columns != nullptr) {
            *columns = r.columns.size();
        }
    });
}

const char* flukt_recording_column_name(const flukt_simulation* simulation, const char* recorder,
                                        size_t column) {
    return guarded(
        [&]() -> const char* {
            const flukt::Recording& r = recording(simulation, recorder);
            if (column >= r.columns.size()) {
                throw flukt::Error("recorder '" + std::string(recorder) + "' has " +
                                   std::to_string(r.columns.size()) + " columns");
            }
            return r.columns[column].c_str();
        },
        static_cast<const char*>(nullptr));
}

const char* flukt_recording_column_unit(const flukt_simulation* simulation, const char* recorder,
                                        size_t column) {
    return guarded(
        [&]() -> const char* {
            const flukt::Recording& r = recording(simulation, recorder);
            if (column >= r.units.size()) {
                throw flukt::Error("recorder '" + std::string(recorder) + "' has " +
                                   std::to_string(r.units.size()) + " columns");
            }
            return r.units[column].c_str();
        },
        static_cast<const char*>(nullptr));
}

const double* flukt_recording_column(const flukt_simulation* simulation, const char* recorder,
                                     size_t column) {
    return guarded(
        [&]() -> const double* {
            const flukt::Recording& r = recording(simulation, recorder);
            if (column >= r.data.size()) {
                throw flukt::Error("recorder '" + std::string(recorder) + "' has " +
                                   std::to_string(r.data.size()) + " columns");
            }
            return r.data[column].data();
        },
        static_cast<const double*>(nullptr));
}

const char* flukt_recording_csv(flukt_simulation* simulation, const char* recorder) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            require(recorder, "the recorder's name");
            simulation->csv = simulation->simulation.csv(recorder);
            return simulation->csv.c_str();
        },
        static_cast<const char*>(nullptr));
}

const char* flukt_recording_json(flukt_simulation* simulation, const char* recorder) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            require(recorder, "the recorder's name");
            simulation->csv = simulation->simulation.recording(recorder, flukt::FileFormat::json);
            return simulation->csv.c_str();
        },
        static_cast<const char*>(nullptr));
}

int flukt_write_recording(const flukt_simulation* simulation, const char* recorder,
                          const char* path) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        require(recorder, "the recorder's name");
        require(path, "the file's path");
        simulation->simulation.write_recording(recorder, path);
    });
}

const char* flukt_releases(flukt_simulation* simulation) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            simulation->releases = simulation->simulation.releases().dump(2);
            return simulation->releases.c_str();
        },
        static_cast<const char*>(nullptr));
}

const char* flukt_linearize(flukt_simulation* simulation, const char* options) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            const flukt::json o = options != nullptr && *options != '\0'
                                      ? flukt::parse_json(options, "options")
                                      : flukt::json(nullptr);
            simulation->linear_model =
                simulation->simulation.linearize(flukt::linearize_options(o)).to_json().dump(2);
            return simulation->linear_model.c_str();
        },
        static_cast<const char*>(nullptr));
}

int flukt_start_sensitivities(flukt_simulation* simulation, const char* const* parameters,
                              size_t count) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        std::vector<std::string> names;
        if (count > 0) {
            require(parameters, "the parameters");
            for (size_t i = 0; i < count; ++i) {
                require(parameters[i], "a parameter");
                names.emplace_back(parameters[i]);
            }
        }
        simulation->simulation.start_sensitivities(names);
    });
}

const char* flukt_sensitivities(flukt_simulation* simulation) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            simulation->sensitivities = simulation->simulation.sensitivities().to_json().dump(2);
            return simulation->sensitivities.c_str();
        },
        static_cast<const char*>(nullptr));
}

const char* flukt_save(flukt_simulation* simulation, int recordings) {
    return guarded(
        [&]() -> const char* {
            require(simulation, "the simulation");
            simulation->snapshot = simulation->simulation.save(recordings != 0).dump();
            return simulation->snapshot.c_str();
        },
        static_cast<const char*>(nullptr));
}

flukt_simulation* flukt_simulation_restore(const flukt_model* model, const char* snapshot) {
    return guarded(
        [&] {
            require(model, "the model");
            require(snapshot, "the snapshot");
            return new flukt_simulation{
                flukt::Simulation::restore(model->model, flukt::parse_json(snapshot, "snapshot")),
                {}, {}, {}, {}, {}, {}};
        },
        static_cast<flukt_simulation*>(nullptr));
}

size_t flukt_event_count(const flukt_simulation* simulation) {
    return simulation != nullptr ? simulation->simulation.events().size() : 0;
}

int flukt_event(const flukt_simulation* simulation, size_t index, double* time, const char** phase,
                const char** text) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        const auto& events = simulation->simulation.events();
        if (index >= events.size()) {
            throw flukt::Error("there are only " + std::to_string(events.size()) + " events");
        }
        const flukt::LogEntry& e = events[index];
        if (time != nullptr) {
            *time = e.time;
        }
        if (phase != nullptr) {
            *phase = e.phase.c_str();
        }
        if (text != nullptr) {
            *text = e.text.c_str();
        }
    });
}

int flukt_statistics(const flukt_simulation* simulation, long long* steps,
                     long long* rejected_steps, long long* evaluations) {
    return guarded_ok([&] {
        require(simulation, "the simulation");
        const flukt::RunStatistics s = simulation->simulation.statistics();
        if (steps != nullptr) {
            *steps = s.steps;
        }
        if (rejected_steps != nullptr) {
            *rejected_steps = s.rejected_steps;
        }
        if (evaluations != nullptr) {
            *evaluations = s.evaluations;
        }
    });
}

} // extern "C"

// ---------------------------------------------------------------------------------------------
// Groups

flukt_group* flukt_group_from_file(const char* path, const flukt_files* files,
                                   const flukt_callbacks* callbacks) {
    return guarded(
        [&] {
            require(path, "the path");
            return new flukt_group{flukt::Group::from_file(path, options(files, callbacks)), {}};
        },
        static_cast<flukt_group*>(nullptr));
}

flukt_group* flukt_group_from_text(const char* text, const char* base_dir, const flukt_files* files,
                                   const flukt_callbacks* callbacks) {
    return guarded(
        [&] {
            require(text, "the text");
            return new flukt_group{flukt::Group::from_text(text, base_dir ? base_dir : "",
                                                           options(files, callbacks)),
                                   {}};
        },
        static_cast<flukt_group*>(nullptr));
}

void flukt_group_free(flukt_group* group) {
    delete group;
}

int flukt_group_run(flukt_group* group) {
    return guarded(
        [&] {
            require(group, "the group");
            return code(group->group.run());
        },
        FLUKT_ERROR);
}

int flukt_group_advance_to(flukt_group* group, double time) {
    return guarded(
        [&] {
            require(group, "the group");
            return code(group->group.advance_to(time));
        },
        FLUKT_ERROR);
}

int flukt_group_status(const flukt_group* group) {
    return guarded(
        [&] {
            require(group, "the group");
            return code(group->group.status());
        },
        FLUKT_ERROR);
}

const char* flukt_group_status_message(const flukt_group* group) {
    return group ? group->group.status().message.c_str() : "";
}

double flukt_group_time(const flukt_group* group) {
    return group ? group->group.time() : std::numeric_limits<double>::quiet_NaN();
}

int flukt_group_get(const flukt_group* group, const char* name, double* value) {
    return guarded_ok([&] {
        require(group, "the group");
        require(name, "the name");
        require(value, "the value");
        *value = group->group.get(name);
    });
}

int flukt_group_get_values(const flukt_group* group, const char* name, double* values,
                           size_t capacity, size_t* count) {
    return guarded_ok([&] {
        require(group, "the group");
        require(name, "the name");
        const std::vector<double> v = group->group.get_values(name);
        if (count != nullptr) {
            *count = v.size();
        }
        for (std::size_t i = 0; i < v.size() && i < capacity && values != nullptr; ++i) {
            values[i] = v[i];
        }
    });
}

int flukt_group_set(flukt_group* group, const char* name, double value) {
    return guarded_ok([&] {
        require(group, "the group");
        require(name, "the name");
        group->group.set(name, value);
    });
}

const char* flukt_group_recording_json(flukt_group* group, const char* member,
                                       const char* recorder) {
    return guarded(
        [&]() -> const char* {
            require(group, "the group");
            require(recorder, "the recorder's name");
            group->text = member == nullptr
                              ? group->group.recording(recorder, flukt::FileFormat::json)
                              : group->group.member(member).recording(recorder,
                                                                      flukt::FileFormat::json);
            return group->text.c_str();
        },
        static_cast<const char*>(nullptr));
}

int flukt_group_write_outputs(const flukt_group* group, const char* folder) {
    return guarded_ok([&] {
        require(group, "the group");
        require(folder, "the folder");
        (void)flukt::write_group_outputs(group->group, folder, "resolved_group.json");
    });
}

const char* flukt_group_save(flukt_group* group, int recordings) {
    return guarded(
        [&]() -> const char* {
            require(group, "the group");
            group->text = group->group.save(recordings != 0).dump();
            return group->text.c_str();
        },
        static_cast<const char*>(nullptr));
}

flukt_group* flukt_group_restore(const char* text, const char* base_dir, const char* snapshot,
                                 const flukt_files* files, const flukt_callbacks* callbacks) {
    return guarded(
        [&] {
            require(text, "the group file's text");
            require(snapshot, "the snapshot");
            return new flukt_group{
                flukt::Group::restore(flukt::parse_json(text, "the group"), base_dir ? base_dir : "",
                                      flukt::parse_json(snapshot, "the snapshot"),
                                      options(files, callbacks)),
                {}};
        },
        static_cast<flukt_group*>(nullptr));
}

size_t flukt_group_event_count(const flukt_group* group) {
    return group ? group->group.events().size() : 0;
}

int flukt_group_event(const flukt_group* group, size_t index, double* time, const char** text) {
    return guarded_ok([&] {
        require(group, "the group");
        const flukt::LogEntry& e = group->group.events().at(index);
        if (time != nullptr) {
            *time = e.time;
        }
        if (text != nullptr) {
            *text = e.text.c_str();
        }
    });
}

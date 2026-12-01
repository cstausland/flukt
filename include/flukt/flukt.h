/* The plain C interface of Flukt, for programs in C and for other languages (C#, Fortran,
 * Julia, Rust, Python's ctypes and so on). It covers setting up simulations from a
 * configuration, running them, reading their variables, recordings and events, files held in
 * memory, and functions and controllers of the host program.
 *
 * Conventions:
 * - Objects are opaque handles, created by flukt_*_new or flukt_*_from_* and released with the
 *   matching flukt_*_free. Freeing NULL does nothing.
 * - Functions that can fail return NULL or FLUKT_ERROR (-1); flukt_last_error() then gives the
 *   message, for the calling thread.
 * - Strings are UTF-8 and zero-terminated. Strings and arrays returned to the caller belong to
 *   the object they come from; they stay valid until that object changes (it runs, or the same
 *   function is called again on it) or is freed.
 * - A model is set up once and can be shared by simulations on any number of threads; a
 *   simulation belongs to one thread at a time.
 *
 * Link with the shared library flukt_c. */

#ifndef FLUKT_FLUKT_H
#define FLUKT_FLUKT_H

#include <stddef.h>

#if defined(_WIN32)
#if defined(FLUKT_C_BUILD)
#define FLUKT_C_API __declspec(dllexport)
#else
#define FLUKT_C_API __declspec(dllimport)
#endif
#elif defined(__GNUC__)
#define FLUKT_C_API __attribute__((visibility("default")))
#else
#define FLUKT_C_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Return values. */
#define FLUKT_ERROR (-1)   /* the call failed: see flukt_last_error() */
#define FLUKT_RUNNING 0    /* the simulation can continue */
#define FLUKT_FINISHED 1   /* it ended normally (a stop condition, or the last phase ended) */
#define FLUKT_FAILED 2     /* it failed during the run: see flukt_status_message() */
#define FLUKT_OK 0         /* for calls that do not run a simulation */

typedef struct flukt_files flukt_files;
typedef struct flukt_callbacks flukt_callbacks;
typedef struct flukt_context flukt_context;
typedef struct flukt_model flukt_model;
typedef struct flukt_simulation flukt_simulation;
typedef struct flukt_group flukt_group;

/* The version, such as "0.1.0", and the Git revision it was built from. */
FLUKT_C_API const char* flukt_version(void);
FLUKT_C_API const char* flukt_git_revision(void);

/* The message of the last call on this thread that failed. */
FLUKT_C_API const char* flukt_last_error(void);

/* Loads a plugin (a shared library with model and controller types, plugins.md) for the rest
 * of the process: models set up from then on can use its types. Returns FLUKT_OK, or
 * FLUKT_ERROR with the reason in flukt_last_error(). Loading the same file again does nothing. */
FLUKT_C_API int flukt_load_plugin(const char* path);

/* A value in one unit expressed in another, such as 35000 "ft" in "m" (units.md). Returns
 * FLUKT_OK, or FLUKT_ERROR if a unit is unknown or the two measure different things. */
FLUKT_C_API int flukt_convert(double value, const char* from_unit, const char* to_unit,
                              double* result);

/* ---- Files held in memory ------------------------------------------------------------------
 * Tables and included files that a configuration names, for a host without a file system or
 * one that keeps its data in memory. A path is relative to the folder of the configuration
 * that names it, as on a disk. */
FLUKT_C_API flukt_files* flukt_files_new(void);
FLUKT_C_API int flukt_files_add(flukt_files* files, const char* path, const char* content,
                                size_t size);
FLUKT_C_API void flukt_files_free(flukt_files* files);

/* ---- Functions and controllers of the host program -----------------------------------------
 * A function serves definitions {"callback": name, "inputs": [...]}: it receives the values of
 * the inputs (all components, in order) and writes its value to *result. It must be a pure
 * function of its inputs. Returning nonzero makes the run fail.
 *
 * A controller serves {"callback": name, "rate": ...} under "controllers": it reads and
 * assigns variables through the context, which is valid only during the call, and writes to
 * *next the time until it runs next, or leaves the NaN it receives to keep its schedule.
 * Returning nonzero makes the run fail.
 *
 * user_data is passed back unchanged. The callbacks object must outlive the models set up
 * with it. */
typedef int (*flukt_function)(void* user_data, const double* inputs, size_t count,
                              double* result);
typedef int (*flukt_controller)(void* user_data, flukt_context* context, double* next);

FLUKT_C_API flukt_callbacks* flukt_callbacks_new(void);
FLUKT_C_API int flukt_callbacks_add_function(flukt_callbacks* callbacks, const char* name,
                                             flukt_function function, void* user_data);
FLUKT_C_API int flukt_callbacks_add_controller(flukt_callbacks* callbacks, const char* name,
                                               flukt_controller controller, void* user_data);
FLUKT_C_API void flukt_callbacks_free(flukt_callbacks* callbacks);

/* What a controller sees: the time, the phase, and the variables. */
FLUKT_C_API double flukt_context_time(const flukt_context* context);
FLUKT_C_API const char* flukt_context_phase(const flukt_context* context);
FLUKT_C_API int flukt_context_get(const flukt_context* context, const char* name, double* value);
FLUKT_C_API int flukt_context_set(flukt_context* context, const char* name, double value);
FLUKT_C_API int flukt_context_log(flukt_context* context, const char* text);
FLUKT_C_API int flukt_context_stop(flukt_context* context, const char* reason);

/* ---- Models ----------------------------------------------------------------------------------
 * A configuration, set up: from a file (JSON with comments), or from text with base_dir the
 * folder that its relative file names refer to. files and callbacks may be NULL: files then
 * come from the disk. Returns NULL with a message that names the place in the configuration
 * if it is wrong. */
FLUKT_C_API flukt_model* flukt_model_from_file(const char* path, const flukt_files* files,
                                               const flukt_callbacks* callbacks);
FLUKT_C_API flukt_model* flukt_model_from_text(const char* text, const char* base_dir,
                                               const flukt_files* files,
                                               const flukt_callbacks* callbacks);
FLUKT_C_API void flukt_model_free(flukt_model* model);
/* The resolved configuration, as JSON text: every phase's complete settings. */
FLUKT_C_API const char* flukt_model_resolved_config(flukt_model* model);
/* What results are traced to, as JSON text: the software, the SHA-256 of the configuration, and
   the data files read with their sizes and SHA-256. */
FLUKT_C_API const char* flukt_model_provenance(flukt_model* model);

/* ---- Vehicle files ---------------------------------------------------------------------------
 * A vehicle file read and checked as far as it can be without a scenario, as JSON text: its
 * description, parameters (with their values), inputs, outputs, modes, profiles with the names
 * of their phases, extensions, and the file's SHA-256. files may be NULL: the file and those it
 * includes then come from the disk. The text stays valid until the next call of this function
 * on the same thread. Returns NULL with a message if the file is wrong. */
FLUKT_C_API const char* flukt_read_vehicle(const char* path, const flukt_files* files);
/* Checks a vehicle file and sets up its check cases; with run nonzero, also runs them and
 * compares them with their reference results. JSON text: {"vehicle", "checks": [{"name", "ran",
 * "passed", "message", "rows", "largest_differences"}], "passed"}, valid until the next call of
 * this function on the same thread. Returns NULL with a message if the vehicle file is wrong. */
FLUKT_C_API const char* flukt_check_vehicle(const char* path, const flukt_files* files, int run);

/* ---- Simulations -----------------------------------------------------------------------------
 * A run of a model. Stored variables can start from other values than the configuration's
 * (names[i] = values[i], count of them; names and values may be NULL when count is 0); the
 * initial state follows from them. */
FLUKT_C_API flukt_simulation* flukt_simulation_new(const flukt_model* model,
                                                   const char* const* names,
                                                   const double* values, size_t count);
/* An independent copy of a simulation, in the state it is in. */
FLUKT_C_API flukt_simulation* flukt_simulation_clone(const flukt_simulation* simulation);
FLUKT_C_API void flukt_simulation_free(flukt_simulation* simulation);

/* Run until the end, to a time, by a time span, or by one integrator step. They return
 * FLUKT_RUNNING, FLUKT_FINISHED or FLUKT_FAILED, or FLUKT_ERROR if the call itself is wrong
 * (run() when nothing ends the run). */
FLUKT_C_API int flukt_run(flukt_simulation* simulation);
FLUKT_C_API int flukt_advance_to(flukt_simulation* simulation, double time);
FLUKT_C_API int flukt_advance_by(flukt_simulation* simulation, double span);
FLUKT_C_API int flukt_step(flukt_simulation* simulation);

FLUKT_C_API int flukt_status(const flukt_simulation* simulation);
/* Why it finished or failed; empty while running. */
FLUKT_C_API const char* flukt_status_message(const flukt_simulation* simulation);
FLUKT_C_API double flukt_time(const flukt_simulation* simulation);
FLUKT_C_API const char* flukt_phase(const flukt_simulation* simulation);

/* Variables: a scalar or one component ("state.velocity.z"), or all values of a vector or
 * matrix. flukt_get_values writes at most capacity values and sets *count to the number the
 * variable has. flukt_set assigns a stored variable. */
FLUKT_C_API int flukt_get(const flukt_simulation* simulation, const char* name, double* value);
FLUKT_C_API int flukt_get_values(const flukt_simulation* simulation, const char* name,
                                 double* values, size_t capacity, size_t* count);
FLUKT_C_API int flukt_set(flukt_simulation* simulation, const char* name, double value);

/* Recordings: the recorders of the configuration, their columns (one per component) and
 * values. A column's values stay valid until the simulation runs again. */
FLUKT_C_API size_t flukt_recorder_count(const flukt_simulation* simulation);
FLUKT_C_API const char* flukt_recorder_name(const flukt_simulation* simulation, size_t index);
FLUKT_C_API int flukt_recording_size(const flukt_simulation* simulation, const char* recorder,
                                     size_t* rows, size_t* columns);
FLUKT_C_API const char* flukt_recording_column_name(const flukt_simulation* simulation,
                                                    const char* recorder, size_t column);
FLUKT_C_API const char* flukt_recording_column_unit(const flukt_simulation* simulation,
                                                    const char* recorder, size_t column);
FLUKT_C_API const double* flukt_recording_column(const flukt_simulation* simulation,
                                                 const char* recorder, size_t column);
/* The recording as CSV text, with the header lines that the command-line program writes. */
FLUKT_C_API const char* flukt_recording_csv(flukt_simulation* simulation, const char* recorder);
/* The recording as JSON text (results.md): the columns, their units and their values, with the
 * software and the provenance. Valid until the next call for the simulation's text. */
FLUKT_C_API const char* flukt_recording_json(flukt_simulation* simulation, const char* recorder);
/* Writes the recording into a file, in the format that its extension names: .json, .csv,
 * .parquet or .mat (MATLAB). Returns 0, or -1 with the error in flukt_last_error. */
FLUKT_C_API int flukt_write_recording(const flukt_simulation* simulation, const char* recorder,
                                      const char* path);

/* The bodies released so far by the phases' "releases", as JSON text: a list of {"name",
 * "phase", "time", "epoch", "vehicle", "profile", "parameters", "initial_state"}. Valid until
 * the simulation runs again or is freed. */
FLUKT_C_API const char* flukt_releases(flukt_simulation* simulation);

/* A linear model of the motion at the current point (analysis.md). `options` is JSON text,
 * {"inputs": [...], "outputs": [...], "states": [...], "steps": {name: size}}, each optional
 * (NULL for none). Returns JSON text: {"time", "phase", "states", "inputs", "outputs", "A", "B",
 * "C", "D" (lists of rows), "errors", "eigenvalues" ([real, imaginary] pairs), "modes"}. Valid
 * until the next call of this function on the simulation, or until it is freed; NULL on an
 * error. The run is not changed. */
FLUKT_C_API const char* flukt_linearize(flukt_simulation* simulation, const char* options);

/* Starts carrying the sensitivities along the run from now (analysis.md): the state transition
 * matrix, and the sensitivities to the `count` stored variables named in `parameters`. */
FLUKT_C_API int flukt_start_sensitivities(flukt_simulation* simulation,
                                          const char* const* parameters, size_t count);

/* The sensitivities from their start to now, as JSON text: {"start_time", "time", "states",
 * "parameters", "state_transition", "parameter_sensitivity" (lists of rows), "notes"}. Valid
 * until the next call of this function on the simulation, or until it is freed; NULL on an
 * error, such as sensitivities that were not started. */
FLUKT_C_API const char* flukt_sensitivities(flukt_simulation* simulation);

/* Everything the run holds, as JSON text, for flukt_simulation_restore (analysis.md). With
 * `recordings` 0, the rows recorded so far are left out. Valid until the next call of this
 * function on the simulation, or until it is freed; NULL on an error. */
FLUKT_C_API const char* flukt_save(flukt_simulation* simulation, int recordings);

/* A simulation that continues a saved run exactly. The model must come from the same
 * configuration and data files, built by the same version of Flukt. Free it with
 * flukt_simulation_free; NULL on an error. */
FLUKT_C_API flukt_simulation* flukt_simulation_restore(const flukt_model* model,
                                                       const char* snapshot);

/* The event log: phase changes, events, trim and messages, with their times and phases. */
FLUKT_C_API size_t flukt_event_count(const flukt_simulation* simulation);
FLUKT_C_API int flukt_event(const flukt_simulation* simulation, size_t index, double* time,
                            const char** phase, const char** text);

/* Accepted and rejected integrator steps, and evaluations of the model, so far. */
FLUKT_C_API int flukt_statistics(const flukt_simulation* simulation, long long* steps,
                                 long long* rejected_steps, long long* evaluations);

/* ---- Groups ----------------------------------------------------------------------------------
 * Several simulations flown together (groups.md): a group file, from a file or from text with
 * base_dir the folder its relative file names refer to; files and callbacks may be NULL. The
 * callbacks serve the members and the group's controllers. Returns NULL with the reason in
 * flukt_last_error if the group file or a member's configuration is wrong. */
FLUKT_C_API flukt_group* flukt_group_from_file(const char* path, const flukt_files* files,
                                               const flukt_callbacks* callbacks);
FLUKT_C_API flukt_group* flukt_group_from_text(const char* text, const char* base_dir,
                                               const flukt_files* files,
                                               const flukt_callbacks* callbacks);
FLUKT_C_API void flukt_group_free(flukt_group* group);
/* Run the group: as for a simulation, they return FLUKT_RUNNING, FLUKT_FINISHED, FLUKT_FAILED
 * (see flukt_group_status_message) or FLUKT_ERROR. */
FLUKT_C_API int flukt_group_run(flukt_group* group);
FLUKT_C_API int flukt_group_advance_to(flukt_group* group, double time);
FLUKT_C_API int flukt_group_status(const flukt_group* group);
FLUKT_C_API const char* flukt_group_status_message(const flukt_group* group);
FLUKT_C_API double flukt_group_time(const flukt_group* group);
/* Group variables: "time", "member.variable", "pair.output". */
FLUKT_C_API int flukt_group_get(const flukt_group* group, const char* name, double* value);
FLUKT_C_API int flukt_group_get_values(const flukt_group* group, const char* name, double* values,
                                       size_t capacity, size_t* count);
/* Assigns a member's stored variable, "member.variable", between steps. */
FLUKT_C_API int flukt_group_set(flukt_group* group, const char* name, double value);
/* A group recorder's rows as JSON text (results.md), or a member's recorder's with
 * member set to its name (NULL for the group's). Valid until the next call for the group's
 * text. */
FLUKT_C_API const char* flukt_group_recording_json(flukt_group* group, const char* member,
                                                   const char* recorder);
/* Writes the group's recorder files and resolved group file into a folder, and each member's
 * outputs into a folder of its own inside it. */
FLUKT_C_API int flukt_group_write_outputs(const flukt_group* group, const char* folder);
/* Everything the group holds, as JSON text, and a group that continues it from the same group
 * file (as text, with its base_dir). */
FLUKT_C_API const char* flukt_group_save(flukt_group* group, int recordings);
FLUKT_C_API flukt_group* flukt_group_restore(const char* text, const char* base_dir,
                                             const char* snapshot, const flukt_files* files,
                                             const flukt_callbacks* callbacks);
/* The group's event log. */
FLUKT_C_API size_t flukt_group_event_count(const flukt_group* group);
FLUKT_C_API int flukt_group_event(const flukt_group* group, size_t index, double* time,
                                  const char** text);

#ifdef __cplusplus
}
#endif

#endif /* FLUKT_FLUKT_H */

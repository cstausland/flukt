/* Plugins: shared libraries that add model types and controller types to Flukt (plugins.md).
 *
 * A plugin includes only this header and does not link with Flukt: the program that loads it
 * hands it a table of functions. It is written in C, or in C++ with these C types, and works
 * with any build of Flukt whose plugin interface version is at least the one it was built with,
 * whatever the compiler.
 *
 * A plugin exports two functions (FLUKT_PLUGIN_ENTRY declares them):
 *
 *     FLUKT_PLUGIN_ENTRY(host) {
 *         host->set_info(host->data, "my_plugin", "1.0.0", "What it adds");
 *         host->add_model_type(host->data, &my_model_type);
 *         return 0;
 *     }
 *
 * Model types: each model in a configuration that names the type gets an instance for each
 * phase, made by `create` from the model's options (JSON text). `evaluate` computes the outputs
 * from the time, the parameters, the inputs (variables of the simulation, by name) and the
 * states (which Flukt integrates: their rates are outputs). Instances are shared by the runs of
 * a model, also on several threads at once: `evaluate` must not change anything but its outputs.
 *
 * Controller types: a controller runs at chosen times, reads variables and assigns stored
 * variables through the functions of `flukt_plugin_controller_call`.
 *
 * Strings are UTF-8 and zero-terminated. The type descriptions are copied when they are added,
 * so they may live on the stack. Functions that fail write a message into `error` (at most
 * `error_size` bytes with its terminating zero) and return NULL or a non-zero value. */

#ifndef FLUKT_FLUKT_PLUGIN_H
#define FLUKT_FLUKT_PLUGIN_H

#include <stddef.h>

/* The version of this interface. A program loads plugins built with its own version or an
 * earlier one. */
#define FLUKT_PLUGIN_API_VERSION 1

#if defined(_WIN32)
#define FLUKT_PLUGIN_EXPORT __declspec(dllexport)
#elif defined(__GNUC__)
#define FLUKT_PLUGIN_EXPORT __attribute__((visibility("default")))
#else
#define FLUKT_PLUGIN_EXPORT
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* What a model does in the simulation (as in reference.md). */
enum flukt_plugin_role {
    FLUKT_ROLE_FORCE = 0,        /* outputs "force" (N, integration frame) and optionally
                                    "moment" (N m, body frame, about the centre of mass) */
    FLUKT_ROLE_GRAVITY = 1,      /* outputs "acceleration"; the model must be named "gravity" */
    FLUKT_ROLE_ATMOSPHERE = 2,   /* outputs "density", "pressure", "temperature",
                                    "speed_of_sound"; named "atmosphere" */
    FLUKT_ROLE_WIND = 3,         /* outputs "velocity" (integration frame); named "wind" */
    FLUKT_ROLE_OTHER = 4,        /* outputs that other parts of the configuration use */
    FLUKT_ROLE_PERTURBATION = 5, /* outputs "acceleration", added to gravity */
    FLUKT_ROLE_GUST = 6          /* outputs "velocity" and "angular_velocity" of the air */
};

/* A variable of a model or controller type: a parameter, an input, an output, a state or a
 * memory value. */
typedef struct flukt_plugin_variable {
    const char* name;           /* without the model's name: "cd_area"; an input's full name:
                                   "aero.dynamic_pressure" */
    int size;                   /* 1 for a scalar, 3 for a vector */
    const char* unit;           /* such as "m^2", or "" */
    const char* description;
    const char* default_value;  /* parameters: a number or an expression as JSON text, such as
                                   "0.5" or "[0, 0, 0]"; NULL if it must be set. States and
                                   memory values: their starting value as JSON text, or NULL
                                   for 0. Inputs and outputs: NULL. */
    const char* rate;           /* states: the name of the output that is its rate of change */
} flukt_plugin_variable;

/* An option: a fixed setting of a model or controller, as JSON. */
typedef struct flukt_plugin_option {
    const char* name;
    const char* default_value; /* JSON text, or NULL if it must be given */
    const char* description;
} flukt_plugin_option;

typedef struct flukt_plugin_model_type {
    const char* type;        /* the name a configuration uses, such as "drag_area" */
    const char* description;
    int role;                /* a flukt_plugin_role */
    const flukt_plugin_variable* parameters;
    size_t parameter_count;
    const flukt_plugin_variable* inputs;
    size_t input_count;
    const flukt_plugin_variable* outputs;
    size_t output_count;
    const flukt_plugin_variable* states;
    size_t state_count;
    const flukt_plugin_option* options;
    size_t option_count;
    void* type_data; /* passed to create */

    /* Makes the instance of one model in one phase, from its name and options (a JSON object
     * with every option, given or default). Returns NULL on failure. */
    void* (*create)(void* type_data, const char* model_name, const char* options_json,
                    char* error, size_t error_size);
    /* Computes the outputs, each output's values one after the other in the order of
     * `outputs`; the parameters, inputs and states likewise. Returns 0, or non-zero on failure
     * (the run then fails with the message). */
    int (*evaluate)(const void* instance, double time, const double* parameters,
                    const double* inputs, const double* states, double* outputs, char* error,
                    size_t error_size);
    void (*destroy)(void* instance);
} flukt_plugin_model_type;

/* What a controller sees when it runs. */
typedef struct flukt_plugin_controller_call {
    void* context;
    double time;
    const char* phase;
    /* Reads a variable (any, by its name; "my_pid.gain" for a parameter of controller
     * "my_pid"): writes its `count` values. Returns 0, or non-zero if there is no such
     * variable or it has another size. */
    int (*get)(void* context, const char* name, double* values, size_t count);
    /* Assigns a stored variable (its memory values, or variables named in its options). */
    int (*set)(void* context, const char* name, const double* values, size_t count);
    void (*log)(void* context, const char* text);
    /* Ends the run after this controller, as a stop condition would. */
    void (*stop)(void* context, const char* reason);
} flukt_plugin_controller_call;

typedef struct flukt_plugin_controller_type {
    const char* type;
    const char* description;
    const flukt_plugin_variable* parameters;
    size_t parameter_count;
    const flukt_plugin_variable* memory; /* values kept between runs: <controller>.<name> */
    size_t memory_count;
    const flukt_plugin_option* options;
    size_t option_count;
    void* type_data;

    void* (*create)(void* type_data, const char* controller_name, const char* options_json,
                    char* error, size_t error_size);
    /* Runs the controller. Returns 0, or non-zero on failure. `next` may be set to the time
     * until it runs next; it holds NaN, which keeps its schedule. */
    int (*run)(const void* instance, const flukt_plugin_controller_call* call, double* next,
               char* error, size_t error_size);
    void (*destroy)(void* instance);
} flukt_plugin_controller_type;

/* The program's side, handed to the plugin's entry point. */
typedef struct flukt_plugin_host {
    int api_version; /* the program's FLUKT_PLUGIN_API_VERSION */
    void* data;      /* pass it to the functions below */
    /* The plugin's name (which configurations name in "plugins"), version and description. */
    void (*set_info)(void* data, const char* name, const char* version, const char* description);
    /* Add a type. Return 0, or non-zero with the reason in the error the entry point returns. */
    int (*add_model_type)(void* data, const flukt_plugin_model_type* type);
    int (*add_controller_type)(void* data, const flukt_plugin_controller_type* type);
    /* Reports why the plugin cannot be loaded; the entry point then returns non-zero. */
    void (*fail)(void* data, const char* message);
} flukt_plugin_host;

#ifndef FLUKT_PLUGIN_HOST
/* The two functions a plugin exports. */
FLUKT_PLUGIN_EXPORT int flukt_plugin_api_version(void);
FLUKT_PLUGIN_EXPORT int flukt_plugin_init(const flukt_plugin_host* host);
#endif

#ifdef __cplusplus
}
#define FLUKT_PLUGIN_EXTERN_C extern "C"
#else
#define FLUKT_PLUGIN_EXTERN_C
#endif

/* Defines the plugin's two exported functions; the block that follows is the entry point,
 * which returns 0 when the plugin is ready. */
#define FLUKT_PLUGIN_ENTRY(host)                                                   \
    FLUKT_PLUGIN_EXTERN_C FLUKT_PLUGIN_EXPORT int flukt_plugin_api_version(void) { \
        return FLUKT_PLUGIN_API_VERSION;                                           \
    }                                                                              \
    FLUKT_PLUGIN_EXTERN_C FLUKT_PLUGIN_EXPORT int flukt_plugin_init(               \
        const flukt_plugin_host* host)

#endif /* FLUKT_FLUKT_PLUGIN_H */

/* An example plugin for Flukt (plugins.md): a drag model given by its drag area, a first-order
 * lag, and a controller that opens an airbrake above a set altitude. It is written in C and
 * includes only flukt_plugin.h, so it works with any build of Flukt, whatever its compiler.
 *
 * Build it with CMake (CMakeLists.txt next to this file):
 *     cmake -S . -B build -DFLUKT_INCLUDE_DIR=<Flukt's include folder>
 *     cmake --build build
 * and load it with:  flukt run airbrake_rocket.jsonc --plugin build/airbrake_plugin.so
 * (build/Release/airbrake_plugin.dll on Windows). */

#include <flukt/flukt_plugin.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- drag_area: force = -q * cd_area * v / |v| ------------------------------------------- */

static const flukt_plugin_variable drag_parameters[] = {
    {"cd_area", 1, "m^2", "Drag coefficient times reference area", NULL, NULL},
};
static const flukt_plugin_variable drag_inputs[] = {
    {"aero.dynamic_pressure", 1, "Pa", "Dynamic pressure", NULL, NULL},
    {"aero.velocity", 3, "m/s", "Air-relative velocity, integration frame", NULL, NULL},
};
static const flukt_plugin_variable drag_outputs[] = {
    {"force", 3, "N", "Drag force, integration frame", NULL, NULL},
};

/* Stateless: every model of this type shares one instance. */
static int drag_instance;

static void* drag_create(void* type_data, const char* name, const char* options, char* error,
                         size_t error_size) {
    (void)type_data;
    (void)name;
    (void)options;
    (void)error;
    (void)error_size;
    return &drag_instance;
}

static int drag_evaluate(const void* instance, double time, const double* parameters,
                         const double* inputs, const double* states, double* outputs,
                         char* error, size_t error_size) {
    const double q = inputs[0];
    const double* v = inputs + 1;
    const double speed = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    int k;
    (void)instance;
    (void)time;
    (void)states;
    if (parameters[0] < 0.0) {
        snprintf(error, error_size, "the drag area is negative (%g m^2)", parameters[0]);
        return 1;
    }
    for (k = 0; k < 3; ++k) {
        outputs[k] = speed > 0.0 ? -q * parameters[0] * v[k] / speed : 0.0;
    }
    return 0;
}

/* ---- lag: d(value)/dt = (command - value) / time_constant ---------------------------------- */

static const flukt_plugin_variable lag_parameters[] = {
    {"command", 1, "", "The value followed: an expression of any variables", NULL, NULL},
    {"time_constant", 1, "s", "Time constant", "1.0", NULL},
};
static const flukt_plugin_variable lag_outputs[] = {
    {"rate", 1, "1/s", "Rate of change of the value", NULL, NULL},
};
static const flukt_plugin_variable lag_states[] = {
    {"value", 1, "", "The lagged value", "0", "rate"},
};

static int lag_instance;

static void* lag_create(void* type_data, const char* name, const char* options, char* error,
                        size_t error_size) {
    (void)type_data;
    (void)name;
    (void)options;
    (void)error;
    (void)error_size;
    return &lag_instance;
}

static int lag_evaluate(const void* instance, double time, const double* parameters,
                        const double* inputs, const double* states, double* outputs,
                        char* error, size_t error_size) {
    (void)instance;
    (void)time;
    (void)inputs;
    if (!(parameters[1] > 0.0)) {
        snprintf(error, error_size, "the time constant must be positive");
        return 1;
    }
    outputs[0] = (parameters[0] - states[0]) / parameters[1];
    return 0;
}

/* ---- airbrake: a controller that opens above an altitude ----------------------------------- */

static const flukt_plugin_variable brake_parameters[] = {
    {"open_above", 1, "m", "Open above this altitude", NULL, NULL},
};
static const flukt_plugin_variable brake_memory[] = {
    {"openings", 1, "", "How often the brake has opened", "0", NULL},
};
static const flukt_plugin_option brake_options[] = {
    {"output", NULL, "The stored variable the controller sets: 1 open, 0 closed"},
};

/* The names it reads and writes, made from the controller's name and options. */
typedef struct brake {
    char open_above[128];
    char openings[128];
    char output[128];
} brake;

static void* brake_create(void* type_data, const char* name, const char* options, char* error,
                          size_t error_size) {
    /* The options are a JSON object, {"output": "<name>"}; a real plugin would use a JSON
       library. */
    const char* key = strstr(options, "\"output\"");
    const char* start = key != NULL ? strchr(key + 8, '"') : NULL;
    const char* end = start != NULL ? strchr(start + 1, '"') : NULL;
    brake* b;
    (void)type_data;
    if (end == NULL || (size_t)(end - start - 1) >= sizeof b->output) {
        snprintf(error, error_size, "give \"output\": the variable to set");
        return NULL;
    }
    b = (brake*)calloc(1, sizeof *b);
    if (b == NULL) {
        snprintf(error, error_size, "out of memory");
        return NULL;
    }
    snprintf(b->open_above, sizeof b->open_above, "%s.open_above", name);
    snprintf(b->openings, sizeof b->openings, "%s.openings", name);
    memcpy(b->output, start + 1, (size_t)(end - start - 1));
    return b;
}

static int brake_run(const void* instance, const flukt_plugin_controller_call* call,
                     double* next, char* error, size_t error_size) {
    const brake* b = (const brake*)instance;
    double altitude = 0.0;
    double threshold = 0.0;
    double open = 0.0;
    double openings = 0.0;
    double wanted;
    char text[96];
    (void)next;
    if (call->get(call->context, "geo.altitude", &altitude, 1) != 0 ||
        call->get(call->context, b->open_above, &threshold, 1) != 0 ||
        call->get(call->context, b->output, &open, 1) != 0 ||
        call->get(call->context, b->openings, &openings, 1) != 0) {
        snprintf(error, error_size, "cannot read its variables");
        return 1;
    }
    wanted = altitude > threshold ? 1.0 : 0.0;
    if (wanted != open) {
        if (call->set(call->context, b->output, &wanted, 1) != 0) {
            snprintf(error, error_size, "cannot set '%s'", b->output);
            return 1;
        }
        if (wanted == 1.0) {
            openings += 1.0;
            call->set(call->context, b->openings, &openings, 1);
        }
        snprintf(text, sizeof text, "airbrake %s at %.0f m", wanted == 1.0 ? "open" : "closed",
                 altitude);
        call->log(call->context, text);
    }
    return 0;
}

static void brake_destroy(void* instance) {
    free(instance);
}

/* ---- The entry point ------------------------------------------------------------------------ */

FLUKT_PLUGIN_ENTRY(host) {
    flukt_plugin_model_type drag;
    flukt_plugin_model_type lag;
    flukt_plugin_controller_type airbrake;

    memset(&drag, 0, sizeof drag);
    drag.type = "drag_area";
    drag.description = "Drag from the drag area: -q CdA along the air-relative velocity";
    drag.role = FLUKT_ROLE_FORCE;
    drag.parameters = drag_parameters;
    drag.parameter_count = 1;
    drag.inputs = drag_inputs;
    drag.input_count = 2;
    drag.outputs = drag_outputs;
    drag.output_count = 1;
    drag.create = drag_create;
    drag.evaluate = drag_evaluate;

    memset(&lag, 0, sizeof lag);
    lag.type = "first_order_lag";
    lag.description = "A value that follows a command with a first-order lag";
    lag.role = FLUKT_ROLE_OTHER;
    lag.parameters = lag_parameters;
    lag.parameter_count = 2;
    lag.outputs = lag_outputs;
    lag.output_count = 1;
    lag.states = lag_states;
    lag.state_count = 1;
    lag.create = lag_create;
    lag.evaluate = lag_evaluate;

    memset(&airbrake, 0, sizeof airbrake);
    airbrake.type = "airbrake";
    airbrake.description = "Opens an airbrake above an altitude, closes it below";
    airbrake.parameters = brake_parameters;
    airbrake.parameter_count = 1;
    airbrake.memory = brake_memory;
    airbrake.memory_count = 1;
    airbrake.options = brake_options;
    airbrake.option_count = 1;
    airbrake.create = brake_create;
    airbrake.run = brake_run;
    airbrake.destroy = brake_destroy;

    host->set_info(host->data, "example_airbrake", "1.0.0",
                   "Example plugin: drag area, a first-order lag and an airbrake controller");
    if (host->add_model_type(host->data, &drag) != 0 ||
        host->add_model_type(host->data, &lag) != 0 ||
        host->add_controller_type(host->data, &airbrake) != 0) {
        return 1;
    }
    return 0;
}

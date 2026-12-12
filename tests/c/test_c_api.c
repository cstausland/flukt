/* Milestone 12: the plain C interface (include/flukt/flukt.h), used from a program in C. */

/* fopen is standard C; Microsoft's library would have its own. */
#ifdef _MSC_VER
#define _CRT_SECURE_NO_WARNINGS
#endif

#include <flukt/flukt.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;
static int checks = 0;

#define CHECK(condition)                                                                    \
    do {                                                                                    \
        ++checks;                                                                           \
        if (!(condition)) {                                                                 \
            ++failures;                                                                     \
            printf("%s:%d: CHECK(%s) failed; last error: %s\n", __FILE__, __LINE__,        \
                   #condition, flukt_last_error());                                         \
        }                                                                                   \
    } while (0)

/* A ball thrown over a flat Earth, with drag from a table in a file held in memory, a drag
 * coefficient scaled by a host function, and a host controller that counts its runs. */
static const char* configuration =
    "{ \"format_version\": 1,\n"
    "  \"run\": { \"central_body\": \"flat_earth\" },\n"
    "  \"setup\": {\n"
    "    \"variables\": { \"scale\": { \"callback\": \"half\", \"inputs\": [\"time\"] },\n"
    "                   \"runs\": { \"initial\": 0 } },\n"
    "    \"initial_state\": { \"velocity\": { \"launch\": { \"speed\": 50, \"azimuth\": 0,\n"
    "                                                   \"elevation\": 0.8 } } },\n"
    "    \"vehicle\": { \"mass\": 2, \"reference_area\": 0.01 },\n"
    "    \"models\": { \"gravity\": { \"type\": \"constant\" },\n"
    "                \"atmosphere\": { \"type\": \"us1976\" },\n"
    "                \"drag\": { \"type\": \"drag_only\",\n"
    "                          \"cd\": \"scale * cd_table\" } },\n"
    "    \"controllers\": { \"counter\": { \"callback\": \"count\", \"rate\": 10 } },\n"
    "    \"record\": { \"track\": { \"variables\": [\"time\", \"geo.altitude\", \"state.velocity\"],\n"
    "                            \"every\": 0.5 } },\n"
    "    \"stop\": \"geo.altitude < 0\"\n"
    "  },\n"
    "  \"include\": [\"tables.json\"]\n"
    "}\n";

static const char* tables =
    "{ \"format_version\": 1, \"setup\": { \"variables\": {\n"
    "    \"cd_table\": { \"table\": \"data/cd.csv\", \"inputs\": [\"aero.mach\"],\n"
    "                  \"out_of_range\": \"clamp\" } } } }\n";

static const char* cd_csv = "mach,cd\n0.0,0.47\n1.0,0.47\n";

static int half(void* user_data, const double* inputs, size_t count, double* result) {
    int* calls = (int*)user_data;
    ++*calls;
    (void)inputs;
    if (count != 1) {
        return 1;
    }
    *result = 0.5;
    return 0;
}

static int count(void* user_data, flukt_context* context, double* next) {
    double runs = 0.0;
    (void)user_data;
    (void)next;
    if (flukt_context_get(context, "runs", &runs) != FLUKT_OK) {
        return 1;
    }
    if (flukt_context_set(context, "runs", runs + 1.0) != FLUKT_OK) {
        return 1;
    }
    if (runs == 0.0) {
        flukt_context_log(context, "first run of the counter");
    }
    return 0;
}

int main(void) {
    int calls = 0;
    flukt_files* files = flukt_files_new();
    flukt_callbacks* callbacks = flukt_callbacks_new();
    flukt_model* model;
    flukt_simulation* sim;
    flukt_simulation* copy;
    flukt_simulation* restored;
    double value = 0.0, t = 0.0, velocity[3];
    size_t n = 0, rows = 0, columns = 0, i;
    long long steps = 0;
    const char *phase = NULL, *text = NULL, *linear = NULL;
    const char* parameter_names[] = {"runs"};
    const char* bad_parameter[] = {"geo.altitude"};
    int found = 0;

    CHECK(strlen(flukt_version()) >= 5);
    CHECK(flukt_files_add(files, "tables.json", tables, strlen(tables)) == FLUKT_OK);
    CHECK(flukt_files_add(files, "data/cd.csv", cd_csv, strlen(cd_csv)) == FLUKT_OK);
    CHECK(flukt_callbacks_add_function(callbacks, "half", half, &calls) == FLUKT_OK);
    CHECK(flukt_callbacks_add_controller(callbacks, "count", count, NULL) == FLUKT_OK);

    model = flukt_model_from_text(configuration, "", files, callbacks);
    CHECK(model != NULL);
    if (model == NULL) {
        return 1;
    }
    CHECK(strstr(flukt_model_resolved_config(model), "\"counter\"") != NULL);
    CHECK(strstr(flukt_model_provenance(model), "\"configuration_sha256\"") != NULL);

    sim = flukt_simulation_new(model, NULL, NULL, 0);
    CHECK(sim != NULL);
    CHECK(flukt_status(sim) == FLUKT_RUNNING);
    CHECK(flukt_advance_to(sim, 1.0) == FLUKT_RUNNING);
    CHECK(fabs(flukt_time(sim) - 1.0) < 1e-12);
    CHECK(strcmp(flukt_phase(sim), "main") == 0);

    /* A linear model at this point, as JSON text; and an input that cannot be one. */
    linear = flukt_linearize(sim, "{\"inputs\": [\"runs\"], \"outputs\": [\"geo.altitude\"]}");
    CHECK(linear != NULL);
    CHECK(linear != NULL && strstr(linear, "\"A\"") != NULL);
    CHECK(linear != NULL && strstr(linear, "\"eigenvalues\"") != NULL);
    CHECK(flukt_linearize(sim, "{\"inputs\": [\"geo.altitude\"]}") == NULL);
    CHECK(strstr(flukt_last_error(), "stored variables") != NULL);
    CHECK(fabs(flukt_time(sim) - 1.0) < 1e-12);

    /* Sensitivities from here on, to a stored variable. */
    CHECK(flukt_sensitivities(sim) == NULL);
    CHECK(strstr(flukt_last_error(), "were not started") != NULL);
    CHECK(flukt_start_sensitivities(sim, parameter_names, 1) == FLUKT_OK);
    CHECK(flukt_start_sensitivities(sim, bad_parameter, 1) != FLUKT_OK);
    CHECK(flukt_start_sensitivities(sim, parameter_names, 1) == FLUKT_OK);
    linear = flukt_sensitivities(sim);
    CHECK(linear != NULL && strstr(linear, "\"state_transition\"") != NULL);

    /* A saved run, restored: it goes on as the original. */
    linear = flukt_save(sim, 1);
    CHECK(linear != NULL && strstr(linear, "\"flukt_snapshot\"") != NULL);
    restored = flukt_simulation_restore(model, linear);
    CHECK(restored != NULL);
    CHECK(fabs(flukt_time(restored) - 1.0) < 1e-12);
    CHECK(flukt_simulation_restore(model, "{}") == NULL);
    CHECK(strstr(flukt_last_error(), "not a saved simulation") != NULL);
    copy = flukt_simulation_clone(sim);

    CHECK(flukt_run(sim) == FLUKT_FINISHED);
    CHECK(strstr(flukt_status_message(sim), "geo.altitude < 0") != NULL);
    CHECK(flukt_run(restored) == FLUKT_FINISHED);
    CHECK(flukt_time(restored) == flukt_time(sim));
    flukt_simulation_free(restored);
    CHECK(flukt_get(sim, "geo.altitude", &value) == FLUKT_OK && fabs(value) < 1e-6);
    CHECK(flukt_get_values(sim, "state.velocity", velocity, 3, &n) == FLUKT_OK && n == 3);
    CHECK(velocity[2] > 10.0); /* falling: positive down */
    CHECK(calls > 0);
    /* The controller ran ten times a second. */
    CHECK(flukt_get(sim, "runs", &value) == FLUKT_OK);
    CHECK(fabs(value - (floor(flukt_time(sim) * 10.0) + 1.0)) <= 1.0);

    /* The copy continues on its own and lands at the same place. */
    CHECK(flukt_run(copy) == FLUKT_FINISHED);
    CHECK(fabs(flukt_time(copy) - flukt_time(sim)) < 1e-9);

    /* Recordings and events. */
    CHECK(flukt_recorder_count(sim) == 1);
    CHECK(strcmp(flukt_recorder_name(sim, 0), "track") == 0);
    CHECK(flukt_recording_size(sim, "track", &rows, &columns) == FLUKT_OK);
    CHECK(columns == 5 && rows > 5);
    CHECK(strcmp(flukt_recording_column_name(sim, "track", 2), "state.velocity.x") == 0);
    CHECK(strcmp(flukt_recording_column_unit(sim, "track", 1), "m") == 0);
    CHECK(flukt_recording_column(sim, "track", 0)[1] == 0.5);
    CHECK(strstr(flukt_recording_csv(sim, "track"), "time,geo.altitude") != NULL);
    {
        double metres = 0.0;
        CHECK(flukt_convert(35000.0, "ft", "m", &metres) == FLUKT_OK && metres == 35000.0 * 0.3048);
        CHECK(flukt_convert(1.0, "ft", "s", &metres) == FLUKT_ERROR);
        CHECK(strstr(flukt_last_error(), "a length and 's' a time") != NULL);
    }
    CHECK(strstr(flukt_recording_json(sim, "track"), "\"columns\": [\"time\", \"geo.altitude\"") !=
          NULL);
    {
        /* A recording written into a file, in the format its name ends in. */
        char header[5] = {0};
        FILE* in = NULL;
        CHECK(flukt_write_recording(sim, "track", "flukt_c_test_track.parquet") == FLUKT_OK);
        in = fopen("flukt_c_test_track.parquet", "rb");
        CHECK(in != NULL);
        if (in != NULL) {
            CHECK(fread(header, 1, 4, in) == 4 && strcmp(header, "PAR1") == 0);
            fclose(in);
        }
        remove("flukt_c_test_track.parquet");
        CHECK(flukt_write_recording(sim, "track", "track.txt") == FLUKT_ERROR);
        CHECK(strstr(flukt_last_error(), ".json, .csv, .parquet or .mat") != NULL);
    }
    for (i = 0; i < flukt_event_count(sim); ++i) {
        CHECK(flukt_event(sim, i, &t, &phase, &text) == FLUKT_OK);
        found = found || strcmp(text, "first run of the counter") == 0;
    }
    CHECK(found);
    CHECK(flukt_statistics(sim, &steps, NULL, NULL) == FLUKT_OK && steps > 10);

    /* Start values, and assigning a stored variable. */
    {
        const char* names[] = {"runs"};
        const double values[] = {100.0};
        flukt_simulation* other = flukt_simulation_new(model, names, values, 1);
        /* The counter runs once as the run starts. */
        CHECK(flukt_get(other, "runs", &value) == FLUKT_OK && value == 101.0);
        CHECK(flukt_set(other, "runs", 7.0) == FLUKT_OK);
        CHECK(flukt_get(other, "runs", &value) == FLUKT_OK && value == 7.0);
        flukt_simulation_free(other);
    }

    /* Errors: located messages, NULL handles, unknown names. */
    CHECK(flukt_get(sim, "geo.altitud", &value) == FLUKT_ERROR);
    CHECK(strstr(flukt_last_error(), "geo.altitude") != NULL);
    CHECK(flukt_set(sim, "geo.altitude", 1.0) == FLUKT_ERROR);
    CHECK(flukt_run(NULL) == FLUKT_ERROR);
    CHECK(flukt_model_from_text("{\"format_version\": 1, \"setup\": {\"vehicle\": {\"mas\": 1}}}",
                                "", NULL, NULL) == NULL);
    CHECK(strstr(flukt_last_error(), "mass") != NULL);
    CHECK(flukt_model_from_text(configuration, "", NULL, callbacks) == NULL); /* no files */
    CHECK(strstr(flukt_last_error(), "tables.json") != NULL);
#ifdef FLUKT_EXAMPLE_PLUGIN
    {
        /* A plugin's types, from C: the example rocket with an airbrake. */
        flukt_model* braked = NULL;
        flukt_simulation* flight = NULL;
        CHECK(flukt_model_from_file(FLUKT_SOURCE_DIR "/examples/plugins/airbrake/airbrake_rocket.jsonc",
                                    NULL, NULL) == NULL);
        CHECK(strstr(flukt_last_error(), "needs the plugin 'example_airbrake'") != NULL);
        CHECK(flukt_load_plugin("no_such_plugin.dll") == FLUKT_ERROR);
        CHECK(flukt_load_plugin(FLUKT_EXAMPLE_PLUGIN) == FLUKT_OK);
        braked = flukt_model_from_file(
            FLUKT_SOURCE_DIR "/examples/plugins/airbrake/airbrake_rocket.jsonc", NULL, NULL);
        flight = flukt_simulation_new(braked, NULL, NULL, 0);
        CHECK(braked != NULL && flight != NULL);
        CHECK(flukt_run(flight) == FLUKT_FINISHED);
        CHECK(flukt_get(flight, "airbrake.openings", &value) == FLUKT_OK && value == 1.0);
        flukt_simulation_free(flight);
        flukt_model_free(braked);
    }
#endif
    {
        /* A configuration file and its tables, from the disk. */
        flukt_model* rocket =
            flukt_model_from_file(FLUKT_SOURCE_DIR "/examples/flat_earth_rocket.jsonc", NULL, NULL);
        flukt_simulation* flight = flukt_simulation_new(rocket, NULL, NULL, 0);
        CHECK(rocket != NULL && flight != NULL);
        CHECK(flukt_run(flight) == FLUKT_FINISHED);
        flukt_simulation_free(flight);
        flukt_model_free(rocket);
    }
    {
        /* A configuration that flies a vehicle file, and the vehicle file read on its own. */
        const char* vehicle =
            flukt_read_vehicle(FLUKT_SOURCE_DIR "/examples/vehicles/example_launcher/vehicle.jsonc",
                               NULL);
        flukt_model* launcher =
            flukt_model_from_file(FLUKT_SOURCE_DIR "/examples/launch_to_orbit.jsonc", NULL, NULL);
        CHECK(vehicle != NULL && strstr(vehicle, "\"payload_mass\"") != NULL);
        CHECK(launcher != NULL);
        CHECK(launcher != NULL &&
              strstr(flukt_model_provenance(launcher), "\"Example two-stage launcher\"") != NULL);
        flukt_model_free(launcher);
        CHECK(flukt_read_vehicle(FLUKT_SOURCE_DIR "/examples/launch_to_orbit.jsonc", NULL) == NULL);
        CHECK(strstr(flukt_last_error(), "kind") != NULL);
        {
            /* The launcher releases its first stage; the vehicle's check case passes. */
            flukt_model* orbit =
                flukt_model_from_file(FLUKT_SOURCE_DIR "/examples/launch_to_orbit.jsonc", NULL, NULL);
            flukt_simulation* flight = flukt_simulation_new(orbit, NULL, NULL, 0);
            const char* checked;
            CHECK(flukt_run(flight) == FLUKT_FINISHED);
            CHECK(strstr(flukt_releases(flight), "\"first_stage\"") != NULL);
            checked = flukt_check_vehicle(
                FLUKT_SOURCE_DIR "/examples/vehicles/example_launcher/vehicle.jsonc", NULL, 1);
            CHECK(checked != NULL && strstr(checked, "\"passed\": true") != NULL);
            flukt_simulation_free(flight);
            flukt_model_free(orbit);
        }
    }

    flukt_simulation_free(copy);
    flukt_simulation_free(sim);
    flukt_model_free(model);

    /* A group: two bodies drifting past each other, the stop where they are 80 m apart. */
    {
        static const char* group_text =
            "{ \"format_version\": 1, \"kind\": \"group\","
            "  \"members\": {"
            "    \"a\": { \"configuration\": { \"format_version\": 1,"
            "      \"run\": { \"central_body\": \"flat_earth\" },"
            "      \"setup\": { \"vehicle\": { \"mass\": 1 },"
            "        \"initial_state\": { \"position\": { \"local\": { \"altitude\": 1000 } },"
            "                             \"velocity\": { \"ned\": [10, 0, 0] } } } } },"
            "    \"b\": { \"configuration\": { \"format_version\": 1,"
            "      \"run\": { \"central_body\": \"flat_earth\" },"
            "      \"setup\": { \"vehicle\": { \"mass\": 1 },"
            "        \"initial_state\": { \"position\": { \"local\": { \"north\": 500,"
            "                             \"east\": -600, \"altitude\": 1000 } },"
            "                             \"velocity\": { \"ned\": [0, 10, 0] } } } } } },"
            "  \"exchange\": { \"every\": 3 },"
            "  \"relative\": { \"gap\": { \"from\": \"a\", \"to\": \"b\" } },"
            "  \"sites\": { \"tower\": { \"north\": 0, \"east\": 0, \"altitude\": 0 } },"
            "  \"sensors\": { \"radar\": { \"on\": \"tower\", \"observes\": \"b\","
            "                             \"rate\": 1, \"range_noise\": 1 } },"
            "  \"stop\": \"gap.range < 80\","
            "  \"record\": { \"r\": { \"variables\": [\"time\", \"gap.range\"] } } }";
        flukt_group* group = flukt_group_from_text(group_text, "", NULL, NULL);
        flukt_group* again;
        const char* saved;
        double where[3];
        CHECK(group != NULL);
        CHECK(flukt_group_status(group) == FLUKT_RUNNING);
        CHECK(flukt_group_advance_to(group, 30.0) == FLUKT_RUNNING);
        saved = flukt_group_save(group, 1);
        CHECK(saved != NULL && strstr(saved, "\"group snapshot\"") != NULL);
        again = flukt_group_restore(group_text, "", saved, NULL, NULL);
        CHECK(again != NULL);
        CHECK(flukt_group_run(group) == FLUKT_FINISHED);
        CHECK(flukt_group_run(again) == FLUKT_FINISHED);
        CHECK(fabs(flukt_group_time(group) - (1100.0 - sqrt(2800.0)) / 20.0) < 1e-9);
        CHECK(flukt_group_time(again) == flukt_group_time(group));
        CHECK(flukt_group_get(group, "gap.range", &value) == FLUKT_OK && fabs(value - 80.0) < 1e-6);
        CHECK(flukt_group_get_values(group, "b.state.position", where, 3, &n) == FLUKT_OK && n == 3);
        {
            /* The radar on the tower, and its noise again after the restore. */
            double range = 0.0, truth = 0.0, other = 0.0;
            CHECK(flukt_group_get(group, "radar.valid", &value) == FLUKT_OK && value == 1.0);
            CHECK(flukt_group_get(group, "radar.range", &range) == FLUKT_OK);
            CHECK(flukt_group_get(group, "radar.true_range", &truth) == FLUKT_OK);
            CHECK(fabs(range - truth) < 6.0 && range != truth);
            CHECK(flukt_group_get(again, "radar.range", &other) == FLUKT_OK && other == range);
        }
        CHECK(flukt_group_get(group, "no.such", &value) == FLUKT_ERROR);
        CHECK(strstr(flukt_last_error(), "no group variable") != NULL);
        text = flukt_group_recording_json(group, NULL, "r");
        CHECK(text != NULL && strstr(text, "\"gap.range\"") != NULL);
        CHECK(flukt_group_event_count(group) >= 2);
        CHECK(flukt_group_event(group, 0, &t, &text) == FLUKT_OK && strcmp(text, "start") == 0);
        CHECK(strstr(flukt_group_status_message(group), "gap.range < 80") != NULL);
        flukt_group_free(again);
        flukt_group_free(group);
        CHECK(flukt_group_from_text("{\"format_version\": 1, \"kind\": \"group\"}", "", NULL,
                                    NULL) == NULL);
        CHECK(strstr(flukt_last_error(), "members") != NULL);
    }

    flukt_callbacks_free(callbacks);
    flukt_files_free(files);
    flukt_simulation_free(NULL);

    printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

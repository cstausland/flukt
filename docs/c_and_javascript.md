# C and JavaScript

Besides C++ and Python, Flukt can be used from C, from any language that calls C functions, and from JavaScript in the browser or in Node.js. Both interfaces cover setting up a configuration, running it, reading variables, recordings and events, files held in memory, and functions and controllers written in the host language.

## The C interface

`include/flukt/flukt.h` is a plain C99 header for the shared library `flukt_c` (`flukt_c.dll`, `libflukt_c.so` or `libflukt_c.dylib`, built with the option `FLUKT_BUILD_C_API`, on by default). Languages with a C foreign-function interface use it directly: C#, Fortran, Julia, Rust, Go, Python's `ctypes`.

```c
#include <flukt/flukt.h>
#include <stdio.h>

int main(void) {
    flukt_model* model = flukt_model_from_file("examples/flat_earth_rocket.jsonc", NULL, NULL);
    if (model == NULL) {
        printf("%s\n", flukt_last_error());    /* names the place in the configuration */
        return 1;
    }
    flukt_simulation* sim = flukt_simulation_new(model, NULL, NULL, 0);
    if (flukt_run(sim) == FLUKT_FINISHED) {
        double landing_time;
        flukt_get(sim, "time", &landing_time);
        printf("landed at %.2f s\n", landing_time);
    }
    flukt_simulation_free(sim);
    flukt_model_free(model);
    return 0;
}
```

**Rules.** Objects are opaque handles, released with the matching `flukt_*_free`. Calls that fail return `NULL` or `FLUKT_ERROR`, and `flukt_last_error()` gives the message for the calling thread. Running returns `FLUKT_RUNNING`, `FLUKT_FINISHED` or `FLUKT_FAILED`. Strings and arrays returned belong to the object they come from and stay valid until it runs again or is freed. A model can be shared by simulations on any number of threads; a simulation belongs to one thread at a time.

| Group | Functions |
|---|---|
| Models | `flukt_model_from_file`, `flukt_model_from_text`, `flukt_model_resolved_config`, `flukt_model_provenance`, `flukt_model_free` |
| Simulations | `flukt_simulation_new` (with start values for stored variables), `flukt_simulation_clone`, `flukt_simulation_free` |
| Running | `flukt_run`, `flukt_advance_to`, `flukt_advance_by`, `flukt_step`, `flukt_status`, `flukt_status_message`, `flukt_time`, `flukt_phase` |
| Variables | `flukt_get`, `flukt_get_values`, `flukt_set` |
| Results | `flukt_recorder_count`, `flukt_recorder_name`, `flukt_recording_size`, `flukt_recording_column_name`, `flukt_recording_column_unit`, `flukt_recording_column`, `flukt_recording_json`, `flukt_recording_csv`, `flukt_write_recording` (a file in the format its extension names: `.json`, `.csv`, `.parquet` or `.mat`, `results.md`), `flukt_event_count`, `flukt_event`, `flukt_statistics` |
| Files in memory | `flukt_files_new`, `flukt_files_add`, `flukt_files_free` |
| Units | `flukt_convert(value, from_unit, to_unit, &result)` (`units.md`) |
| Plugins | `flukt_load_plugin(path)` (`plugins.md`; not in the browser) |
| Vehicle files | `flukt_read_vehicle` (JSON text of what a vehicle file offers), `flukt_check_vehicle` (the check of a vehicle file and its check cases); both valid until the next call on the same thread (`vehicles.md`) |
| Released bodies | `flukt_releases` (JSON text of the bodies the phases released, with their states) |
| Analysis | `flukt_linearize` (options and the linear model as JSON text), `flukt_start_sensitivities`, `flukt_sensitivities` (JSON text), `flukt_save`, `flukt_simulation_restore` (`analysis.md`) |
| Host functions | `flukt_callbacks_new`, `flukt_callbacks_add_function`, `flukt_callbacks_add_controller`, `flukt_callbacks_free`, and for controllers `flukt_context_time`, `flukt_context_phase`, `flukt_context_get`, `flukt_context_set`, `flukt_context_log`, `flukt_context_stop` |

A host function serves definitions `{"callback": name, "inputs": [...]}`: it receives the inputs' values and writes its result. A host controller serves `{"callback": name, "rate": ...}` under `controllers`: it reads and assigns variables through its context, as the controllers of `guidance_and_control.md` do. Either returns nonzero to make the run fail.

**Groups** (`groups.md`): `flukt_group_from_file` and `flukt_group_from_text` set a group up (the callbacks serve the members and the group's controllers), `flukt_group_run`, `flukt_group_advance_to`, `flukt_group_status`, `flukt_group_status_message` and `flukt_group_time` run it, `flukt_group_get`, `flukt_group_get_values` and `flukt_group_set` read group variables and assign members' stored variables, `flukt_group_recording_json` gives a group recorder's rows (or a member's, with its name), `flukt_group_write_outputs` writes the files, `flukt_group_save` and `flukt_group_restore` save and continue it, `flukt_group_event_count` and `flukt_group_event` read its log, and `flukt_group_free` frees it.

`tests/c/test_c_api.c` uses every group, from a program in C.

## JavaScript

`bindings/wasm` compiles Flukt with Emscripten into a module for the browser and Node.js. With the Emscripten SDK installed and activated:

```
cmake --preset emscripten
cmake --build --preset emscripten
```

writes to `build/emscripten/web`:

| File | What it is |
|---|---|
| `flukt.js` and `flukt.wasm` | An ES module: `import createFlukt from "./flukt.js"`. 0.1 and 2.9 MB. |
| `flukt.d.ts` | The module's TypeScript definitions, for editors and for programs in TypeScript (below) |
| `flukt-single.js` | A classic script with the WebAssembly inside (4.0 MB), which defines the global `createFlukt`. For pages opened from the disk, where browsers do not let a script load a separate `.wasm` file. It uses no `eval`, so pages with a strict content security policy can run it (they must still allow WebAssembly, `'wasm-unsafe-eval'`). |
| `flukt-demo.html` | The browser demonstration (below), in one file |

The automated builds keep these files with every full run (the `flukt-web` artifact).

```js
import createFlukt from "./flukt.js";

const flukt = await createFlukt();
const model = flukt.Model.fromText(configurationText, {
  files: { "data/small_motor.csv": motorCsv, "data/small_rocket_cd.csv": cdCsv },
});
const sim = model.simulation();          // or model.simulation({ stored_variable: value })
sim.run();                               // "finished", "failed" or "running"
console.log(sim.time, sim.message, sim.get("geo.altitude"));
const track = sim.results("trajectory"); // { columns, units, rows, data: { name: Float64Array } }
sim.delete();                            // objects made in C++ must be deleted
model.delete();
```

| | Members |
|---|---|
| `flukt` | `version()`, `gitRevision()`, `hasErfa()`, `hasLua()`, `readVehicle(path, options)` (JSON text of what a vehicle file among `options.files` offers), `checkVehicle(path, options)` (its check, with `run: true` running its check cases; `vehicles.md`), `reference()` (the built-in variables, and the model types, controller types and integration methods, as `flukt reference` describes them in `reference.md`), `schema(kind)` (the JSON Schema of `"configuration"`, `"vehicle"` or `"group"` files, as `flukt schema` writes it), `Model` |
| `Model` | `Model.fromText(text, options)`, `Model.fromObject(object, options)`, `simulation(startValues)`, `resolvedConfig()`, `provenance()`, `variableInfo()` (every variable of the model, with its shape, origin, unit and description, as `reference()` gives the built-in ones), `delete()` |
| options | `files` (path: text, or a `Uint8Array` of bytes for files that are not text), `baseDir`, `functions` (name: function of an array of inputs, returning a number), `controllers` (name: function of a context, returning the time to the next run or nothing) |
| `Simulation` | `run()`, `advanceTo(t)`, `advanceBy(dt)`, `step()`, `initialize()`, `time`, `phase`, `status`, `message`, `get(name)`, `getValues(name)`, `set(name, value)`, `variables()`, `variableInfo()`, `recorderNames()`, `results(name)`, `results(name, firstRow)` (the rows from `firstRow` on, for following a recording during a run), `recording(name, format)` (`"json"` or `"csv"` as a string, `"parquet"` or `"mat"` as a `Uint8Array`, `results.md`), `csv(name)`, `releases()` (JSON text), `linearize(options)` (an object with the matrices as arrays of rows, `analysis.md`), `startSensitivities(parameters)`, `sensitivities()`, `save(recordings)` (JSON text; `model.restore(text)` continues it), `events()`, `statistics()`, `clone()`, `delete()` |
| controller context | `time`, `phase`, `get(name)`, `set(name, value)`, `log(text)`, `stop(reason)` |

Errors in a configuration or a call are JavaScript `Error`s with Flukt's message, which names the place in the configuration. A JavaScript function or controller that throws ends the call it is in; discard that simulation.

An error in a configuration also carries its place as data, for an editor to mark it, in `error.place`. (An object of its own, since browsers give errors properties of their own: in Safari, every `Error` has a `line` and a `column` of the script that made it.)

| `error.place.` | What it is |
|---|---|
| `where` | The place as the message names it, such as `setup.models.drag.cd` or `phase 'coast': models.drag` |
| `pointer` | From `Model.fromText`, `Model.fromObject` and `simulation()`: the place as a JSON pointer into the configuration as written, such as `/phases/1/models/drag`. A setting that a phase inherits is found in `setup`, and a configuration without phases flies `setup` as its phase `main`. When the configuration does not hold the whole place, because it comes from an included file or a vehicle file, the pointer goes as far as it does. |
| `exact` | Whether the configuration holds the whole place |
| `line`, `column` | For text that is not JSON: where reading stopped, as the message gives them |

Errors that are not about a configuration, such as a name that `get` does not know, have no `place`.

**TypeScript.** `flukt.d.ts`, beside `flukt.js`, describes everything above: the options, the status (`"running"`, `"finished"` or `"failed"`), recordings, events, statistics, the reference and the variables, each with its type. `import createFlukt from "./flukt.js"` finds it by itself. Only the linear model and the sensitivities are `any`; `analysis.md` describes their objects. Emscripten writes the file from the bindings while it builds the module, so it always matches them.

Without a file system, the files a configuration names (tables, included configurations, Lua scripts, gravity fields, data files) come in `files`, under the paths the configuration uses. In Node.js too: the module does not read the disk. Text files are given as strings; files that are not text, such as JPL's ephemerides (`.bsp`, `.bpc`), as a `Uint8Array` of their bytes. A file given as a string is passed as UTF-8, which would change such bytes.

**Speed.** The same flights take 1.5 to 2.5 times as long as the native build in our measurements (Node.js 24): a day of the satellite example 48 ms, three minutes of NASA's F-16 on its navigating autopilot 250 ms. There are no threads in this build, so batch runs and Monte Carlo studies are not offered in JavaScript yet.

**Groups** (`groups.md`): `flukt.Group.fromObject(config, options)` and `fromText` set a group up, with members' configurations given as objects or as files in `options.files`; `run()`, `advanceTo(t)`, `time`, `status`, `message`, `get`, `getValues`, `set`, `members()`, `variables()`, `results(recorder, member)`, `recording(recorder)`, `events()`, `save()` and `flukt.Group.restore(text, snapshot, options)` work as for a simulation. Members step one after the other, as the build has no threads.

`tests/wasm/test_flukt.mjs` checks the module under Node.js, the automated builds included.

## The browser demonstration

`build/emscripten/web/flukt-demo.html` is one self-contained page: the simulator, ten of the examples (rockets, orbits, NASA's F-16 on its autopilots) and their data. Open it from the disk in any current browser; nothing leaves the computer. Pick an example, change its configuration and run it again; the page shows the run's status and timing, a chart of any two recorded columns (angles in degrees, long distances in kilometres) and the event log, and copies a recording as CSV.

The page is assembled from `bindings/wasm/demo/demo.html` by `cmake/MakeDemo.cmake` as part of the build.

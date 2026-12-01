# Plugins

A plugin is a shared library that adds model types and controller types to Flukt: an aerodynamic model, a flight computer, an atmosphere of another planet, written in C or C++ and compiled. Once loaded, its types are used in configurations like Flukt's own:

```jsonc
{
  "format_version": 1,
  "plugins": ["example_airbrake"],          // the plugins this file needs
  "setup": {
    "models": { "drag": { "type": "drag_area", "cd_area": "0.008 + 0.02 * brake.value" } },
    "controllers": { "airbrake": { "type": "airbrake", "rate": 20, "open_above": 600, "output": "brake_command" } }
  }
}
```

`examples/plugins/airbrake` is a complete plugin with three types, and the small rocket that flies them.

## Loading a plugin

Flukt loads a plugin only when the program asks it to, never because a configuration names it:

| From | |
|---|---|
| The command line | `flukt run airbrake_rocket.jsonc --plugin airbrake_plugin.dll`; every command takes `--plugin`, as often as needed |
| Python | `flukt.load_plugin("airbrake_plugin.so")`, and `flukt.plugins()` lists those loaded |
| C | `flukt_load_plugin("airbrake_plugin.so")` |
| C++ | `flukt::load_plugin(path)` and `flukt::loaded_plugins()` (`include/flukt/models/plugins.hpp`) |

A plugin stays loaded until the program ends, and every model set up after it is loaded can use its types. Loading the same file again does nothing. A configuration or vehicle file lists the plugins it needs under `"plugins"`; if one is not loaded, Flukt says so and how to load it, instead of reporting unknown types. The provenance of the results names each plugin a flight used, with its version, its file and the SHA-256 of the file, as it does for data files. `flukt reference --plugin <file>` documents the plugin's types, and `flukt schema --plugin <file>` makes a schema that knows them.

Plugins cannot be loaded in the browser (WebAssembly).

## Writing a plugin

A plugin includes one header, `include/flukt/flukt_plugin.h`, and does not link with Flukt: the program that loads it hands it a table of functions. The interface is plain C, so a plugin works with any build of Flukt whose plugin interface is at least the version it was built with, whatever compiler built either; `FLUKT_PLUGIN_API_VERSION` is 1. From Python, `flukt.plugin_include_dir()` is the folder to give the compiler.

Its entry point names the plugin and adds its types:

```c
#include <flukt/flukt_plugin.h>

FLUKT_PLUGIN_ENTRY(host) {
    host->set_info(host->data, "example_airbrake", "1.0.0", "Drag area, a lag and an airbrake");
    return host->add_model_type(host->data, &drag_area_type);
}
```

**Model types.** A model type declares its parameters, inputs, outputs, states and options, and gives three functions:

- `create` makes an instance for each model of the type in each phase, from the model's name and its options as JSON text (each option given, or its default). It may refuse with a message, which Flukt reports where the model is configured.
- `evaluate` computes the outputs from the time, the parameters, the inputs and the states, each passed as one array of numbers in the order declared (a vector takes three). It returns non-zero, with a message, to make the run fail.
- `destroy` releases an instance (optional).

Parameters become variables of the model, as for Flukt's own types: a number, an expression of any variables, a table or a value with a unit (`units.md`), changed from phase to phase. Inputs are any variables of the flight by their full names, such as `aero.dynamic_pressure`. States are integrated by Flukt with the motion; the rate of each is one of the outputs. The role says what the outputs mean to the flight: a force model outputs `force` (integration frame) and may output `moment` (body frame), an atmosphere `density`, `pressure`, `temperature` and `speed_of_sound`, and so on, as `reference.md` says for each role; Flukt checks the outputs a role needs when the plugin is loaded.

Instances are shared by every run of a model, also on several threads at once in batches and Monte Carlo studies: `evaluate` must compute its outputs from its arguments only, without changing the instance or anything else.

**Controller types.** A controller type declares its parameters, memory values (kept between runs as stored variables, `<controller>.<name>`) and options, and gives `create`, `run` and `destroy`. `run` reads any variable and assigns stored ones through the functions it is handed (`get`, `set`), writes to the event log (`log`) and can end the run (`stop`), as controllers written in Lua, Python or C++ can (`guidance_and_control.md`). It may ask to run next after a given time.

**Building.** Any compiler that makes a shared library will do. With CMake, `flukt_add_plugin(<name> <sources>)` from the installed package (`cpp.md`) builds one with the right settings; `examples/plugins/airbrake/CMakeLists.txt` builds the example on its own with only the header. Strings are UTF-8, and type descriptions are copied when they are added, so they may live on the stack.

## Limits

- A model type reads at most 256 values of each kind (parameters, inputs, states) and writes at most 256 outputs; they are gathered on the stack for each evaluation.
- A plugin's states are scalars, as those of Flukt's own model types.
- A plugin's model cannot yet tell Flukt where its outputs have kinks (such as the corners of its own tables), so that the integrator stops exactly there; a table or an expression in its parameters does tell it. It has no memory of its own between evaluations, which Flukt's own models use only to avoid repeating work.
- A controller reads and assigns variables by name, which costs a lookup each time: fine for controllers, which run at discrete times.

Flukt's own model and controller types use the C++ interface in `include/flukt/models/registry.hpp`. A C++ program that builds Flukt in can register types of its own there (`cpp.md`); that interface may still change before version 1.0, while the plugin interface keeps its version.

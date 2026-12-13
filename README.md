<h1>
<picture>
<source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/cstausland/flukt/main/brand/logo/flukt-logo-horizontal-color-on-dark.svg">
<img alt="Flukt" src="https://raw.githubusercontent.com/cstausland/flukt/main/brand/logo/flukt-logo-horizontal-color.svg" height="72">
</picture>
</h1>

Flukt (Norwegian for "flight") is a C++ library for simulating a single rigid body in flight: aircraft, missiles, rockets inside and outside the atmosphere, and satellites. It is a framework rather than a fixed simulator: the forces, models, integrator, integration frame, flight phases, guidance code and outputs are chosen at runtime, mostly through a JSON configuration file.

It is meant to be used from C++, Python, MATLAB and the browser (WebAssembly), and as the engine inside other tools. Several bodies flown together (a spacecraft and a station, an aircraft and a chase drone) are a group of single-body simulations, which can see each other directly or through sensors such as radars.

**Status:** version 0.x, in early development. The configuration format and the interfaces may still change before 1.0; [CHANGELOG.md](CHANGELOG.md) notes every change. Questions, problems and comparisons with other tools are welcome as issues ([CONTRIBUTING.md](CONTRIBUTING.md)).

**Start here:** [docs/user_guide.md](docs/user_guide.md) takes you from installing to flights of your own, and [docs/writing_configurations.md](docs/writing_configurations.md) (`flukt guide`) is the short way to a configuration of your own, for people and for AI agents working for them. [docs/validation.md](docs/validation.md) shows how Flukt compares with NASA's check cases, Orekit, RocketPy and other references, [docs/comparison.md](docs/comparison.md) what it models beside JSBSim, RocketPy, GMAT, Orekit and Basilisk, and what it leaves out, and [docs/reference.md](docs/reference.md) lists every variable and model type.

**Try it in the browser:** [WebFlukt](https://cstausland.github.io/webflukt/) runs Flukt's JavaScript module in your browser, with its examples: edit a configuration, run it and plot the results, with nothing to install and nothing sent anywhere. Its source is at [cstausland/webflukt](https://github.com/cstausland/webflukt).

## Installing

With Python 3.10 or newer:

```sh
pip install flukt
flukt examples --copy my_examples        # copies the examples, with their data
flukt run my_examples/flat_earth_rocket.jsonc --out results
flukt guide                              # how to write a configuration of your own
```

This installs the Python package and the command-line program `flukt`, from ready-built wheels for Windows, Linux and macOS. `pip install .` in the folder of the source code builds them from the source instead (with a C++20 compiler). See the [user guide](docs/user_guide.md#1-installing) for details, and "Building" below for C++.

### For AI agents

`pip install "flukt[mcp]"` adds `flukt-mcp`, an MCP server that gives an agent Flukt's guide, documentation, examples and reference, and lets it write, check and run configurations inside one folder. This repository is also a Claude Code plugin marketplace with the skill and the server: `/plugin marketplace add cstausland/flukt`, then `/plugin install flukt@flukt`. See [docs/agents.md](docs/agents.md).

### In MATLAB

The MATLAB toolbox runs Flukt's C++ library in MATLAB R2022b or later, without Python: simulations, results as tables with units, batch runs and Monte Carlo studies, linear models, groups, MATLAB functions as controllers, and FMUs for Simulink. It is one file for Windows, Linux and macOS, `flukt-<version>.mltbx`, attached to the [GitHub Releases](https://github.com/cstausland/flukt/releases) from 0.5.0 on; open it in MATLAB to install it. See [docs/matlab.md](docs/matlab.md).

```matlab
sim = flukt.Simulation.fromFile(flukt.example("flat_earth_rocket.jsonc"));
sim.run();
r = sim.results("trajectory");
plot(r.time, r.("geo.altitude"))
```

## A first flight

```jsonc
// examples/flat_earth_rocket.jsonc (shortened)
{
  "format_version": 1,
  "run": { "central_body": "flat_earth" },
  "setup": {
    "initial_state": { "velocity": { "launch": { "speed": 30, "azimuth": 0, "elevation": 1.4 } } },
    "vehicle": { "mass": { "initial": 25, "rate": "-thrust.mass_flow" }, "reference_area": 0.0177 },
    "models": {
      "gravity": { "type": "constant" },
      "atmosphere": { "type": "us1976" },
      "thrust": { "type": "thrust", "specific_impulse": 230,
                  "reference_force": { "table": "data/small_motor.csv", "inputs": ["phase.time"], "out_of_range": "clamp" } },
      "drag": { "type": "drag_only",
                "cd": { "table": "data/small_rocket_cd.csv", "inputs": ["aero.mach"], "out_of_range": "clamp" } }
    },
    "record": { "trajectory": { "variables": ["time", "geo.altitude", "aero.mach"], "every": 0.1, "file": "flight.json" } },
    "stop": "geo.altitude < 0"
  }
}
```

From the command line:

```sh
flukt run examples/flat_earth_rocket.jsonc --out results
flukt check examples/round_earth_rocket.jsonc            # set up only, report problems
flukt resolve examples/round_earth_rocket.jsonc --phase flight
flukt monte-carlo examples/monte_carlo_rocket.jsonc --runs 5000 --out results
flukt check examples/vehicles/f16/vehicle.jsonc --run       # a vehicle file and its check cases
flukt reference                                           # every variable and model type
flukt reference drag_only                                 # one model type, variable or group
flukt docs                                                # the documentation of this version
flukt run examples/flat_earth_rocket.jsonc --json         # for programs: one JSON document
```

`flukt run` prints the events, the values at the end, each recorded value's first, last, smallest and largest value, and warnings of what is allowed but probably not meant, such as an angle that looks like degrees where radians are expected or a run that ends as it begins. With `--json`, every command writes one JSON document instead, errors included, so that programs and AI agents can check and run configurations and read what happened ([docs/writing_configurations.md](docs/writing_configurations.md)).

From Python:

```python
import flukt
sim = flukt.Simulation.from_file("examples/flat_earth_rocket.jsonc")
sim.run()
r = sim.results("trajectory")          # dict of NumPy arrays
print(sim.time, r["geo.altitude"].max())
```

`examples/plot_trajectory.py` plots the flight with Matplotlib.

For many runs of one configuration, set it up once as a model. Runs then start from other values of its stored variables, and batches run in parallel:

```python
model = flukt.Model.from_file("examples/flat_earth_rocket.jsonc")
sweep = model.run_batch({"launch_elevation": np.linspace(0.5, 1.5, 101)}, outputs=["state.position.x"])
study = flukt.Model.from_file("examples/monte_carlo_rocket.jsonc").monte_carlo(runs=5000)
```

Where an expression is not enough, Lua can define values and act during the flight: `examples/lua_recovery.jsonc` opens two parachutes from a Lua script. See [docs/lua.md](docs/lua.md).

Controllers run at chosen times and command actuators, as a flight computer does: `examples/controlled_rocket.jsonc` follows a pitch program with a PID autopilot and fins. Bodies that interact are separate simulations that the host program steps together: in `examples/camera_drone.py` a drone films the parachute descent of the rocket. See [docs/guidance_and_control.md](docs/guidance_and_control.md).

With an epoch, the Earth turns as the IAU 2006/2000A model of precession, nutation and polar motion says, and the inertial frame is the GCRS; dates are available in UTC, TAI, TT, TDB and UT1, with leap seconds. Three modes trade accuracy for cost, and measured Earth orientation data can be given. See [docs/frames_and_time.md](docs/frames_and_time.md).

`examples/optimize_launch_to_orbit.py` optimises the pitch program of a made-up two-stage launcher into a 200 km orbit with SciPy. See [docs/batch_runs_and_optimisation.md](docs/batch_runs_and_optimisation.md) for batches, Monte Carlo studies and the interface for optimisers.

## Building

You need CMake 3.25 or newer, a C++20 compiler (GCC 11, Clang 14, Visual Studio 2022 or Xcode 16, or newer), and Ninja for the Ninja-based presets. To use Flukt from a C++ program, see [docs/cpp.md](docs/cpp.md).

```sh
cmake --preset clang        # or gcc, or msvc on Windows
cmake --build --preset clang
ctest --preset clang
```

The presets are defined in `CMakePresets.json`. Build output goes to `build/<preset>/`; the command-line program is `build/<preset>/apps/flukt`.

The Python module is built with `-DFLUKT_BUILD_PYTHON=ON` (pybind11 is downloaded during configuration). Point CMake at the Python you will use, for example a virtual environment with NumPy and pytest (and SciPy for the optimisation example and its tests):

```sh
cmake --preset msvc -DFLUKT_BUILD_PYTHON=ON -DPython_EXECUTABLE=.venv/Scripts/python.exe
cmake --build --preset msvc
```

The package is then in `build/<preset>/python`; add that folder to `PYTHONPATH`.

The C interface is the shared library `flukt_c` in `build/<preset>/bin`, with the header `include/flukt/flukt.h`. The JavaScript module and the browser demonstration are built with the Emscripten SDK (activate it first):

```sh
cmake --preset emscripten
cmake --build --preset emscripten     # writes build/emscripten/web, with flukt-demo.html
```

See [docs/c_and_javascript.md](docs/c_and_javascript.md).

Build options:

| Option | Default | Meaning |
|---|---|---|
| `FLUKT_BUILD_TESTS` | `ON` when built on its own | Build the tests |
| `FLUKT_BUILD_BENCHMARKS` | `ON` when built on its own | Build `flukt_benchmark`, which compares the framework with a hand-written simulator |
| `FLUKT_BUILD_CLI` | `ON` when built on its own | Build the `flukt` command-line program |
| `FLUKT_BUILD_PYTHON` | `OFF` | Build the Python module |
| `FLUKT_BUILD_C_API` | `ON` when built on its own (not with Emscripten) | Build the C interface, the shared library `flukt_c` |
| `FLUKT_WITH_LUA` | `ON` | Lua scripting (Lua 5.5, bundled) |
| `FLUKT_WITH_ERFA` | `ON` | Precise Earth orientation, time scales, and the positions of the Sun, the Moon and the planets; without it only the `simple` Earth orientation is available, and no third bodies or radiation pressure |
| `FLUKT_WARNINGS_AS_ERRORS` | `OFF` | Treat compiler warnings as errors, as the automated builds do |
| `FLUKT_SANITIZE` | `OFF` | Address and undefined-behaviour sanitizers (GCC and Clang), with the index checks below |
| `FLUKT_BOUNDS_CHECKS` | `OFF` | The standard library's checks of every index into spans, vectors and strings (libstdc++, libc++, Microsoft's) |

## Repository layout

| Folder | Content |
|---|---|
| `include/flukt/` | Public headers |
| `src/` | Library source |
| `apps/` | The command-line program |
| `bindings/python/` | The Python module |
| `bindings/c/` | The C interface |
| `bindings/wasm/` | The JavaScript module (WebAssembly) and the browser demonstration |
| `plugins/flukt/` | The Claude Code plugin: the skill for AI agents (`skills/flukt/SKILL.md`) and the MCP server; `.claude-plugin/` holds the marketplace that lists it |
| `examples/` | Example configurations (listed in `examples/README.md`) with made-up data (rockets, a satellite in low orbit, a probe around the Moon) and NASA's public F-16 on its autopilots, Lua scripts, a plotting script, a trajectory optimisation, and groups: a rendezvous, a chase drone, a launcher and its first stage, and radars on the ground and on a station |
| `tests/` | Unit and validation tests (C++), and Python tests; reference data from NASA, Orekit, RocketPy, Astropy and others in `tests/data` |
| `bench/` | The speed benchmark, and the throughput of batches |
| `docs/` | The user guide (`user_guide.md`), the short guide to writing a configuration, for people and AI agents (`writing_configurations.md`), AI agents: the MCP server, the skill and the plugin (`agents.md`), the reference of variables and model types (`reference.md`, generated), every comparison with other tools (`validation.md`), Flukt beside JSBSim, RocketPy, GMAT, Orekit and Basilisk, and what it leaves out (`comparison.md`), conventions for frames, rotations and angles (`conventions.md`), every simplification in the models (`simplifications.md`), batches, Monte Carlo and optimisation (`batch_runs_and_optimisation.md`), Lua scripting (`lua.md`), controllers, actuators and callbacks (`guidance_and_control.md`), frames, Earth orientation and time scales (`frames_and_time.md`), orbits, central bodies, gravity fields, third bodies and sunlight (`orbits.md`), aircraft: aerodynamic coefficients, air data, trim and DAVE-ML models (`aircraft.md`), forces that depend on the accelerations, added mass, rotors, propellers, parachutes, buoyancy, the terrain, landing gear and days off the standard atmosphere (`vehicle_physics.md`), the Earth's magnetic field, magnetic torque, reaction wheels, flat plates in sunlight, the Earth's albedo and infrared and thin air, SGP4 for TLEs, the atmosphere of Mars and the heating of an entry (`spacecraft.md`), vehicle files (`vehicles.md`), several vehicles flown together in groups (`groups.md`), sites, radars and links with latency between them (`sensing.md`), turbulence and gusts (`turbulence.md`), sensors (`sensors.md`), linear models, their modes, sensitivities, and saving and restoring runs (`analysis.md`), results in JSON, CSV, Parquet and MAT (`results.md`), numbers in other units (`units.md`), plugins with model and controller types of your own (`plugins.md`), FMUs for Simulink and other tools (`fmu.md`), the MATLAB toolbox (`matlab.md`), Flukt from C++ (`cpp.md`), and the C and JavaScript interfaces (`c_and_javascript.md`) |
| `schema/` | The JSON schemas of configuration files, vehicle files and group files (generated), for editors |
| `tools/` | Scripts for users: `daveml_to_flukt.py` translates DAVE-ML models (`docs/aircraft.md`) |
| `third_party/` | Bundled libraries, see `third_party/README.md` |
| `cmake/` | Build helpers |
| `brand/` | The logo, the mark and the app icons, with which file to use where (`brand/README.md`) |

## Contributing

Questions, problems and comparisons with other tools are welcome as issues; see [CONTRIBUTING.md](CONTRIBUTING.md) for what helps, and for pull requests. Vulnerabilities are reported privately ([SECURITY.md](SECURITY.md)). [CHANGELOG.md](CHANGELOG.md) lists the changes of each version.

## License

MIT, see [LICENSE](LICENSE). The bundled libraries have their own permissive licenses, listed in `third_party/README.md`. The MIT license does not cover Flukt's name and logo: they may be used unaltered to refer to Flukt, but not for another project, a fork included ([brand/README.md](brand/README.md)).

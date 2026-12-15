# MATLAB

Flukt's MATLAB toolbox runs Flukt's C++ library in MATLAB, without Python. It offers what the Python package offers, in MATLAB's terms: simulations run whole or step by step, results as tables with units, batch runs and Monte Carlo studies on all cores, linear models, sensitivities, groups of simulations, saving and restoring, MATLAB functions as controllers, and FMUs for Simulink.

```matlab
sim = flukt.Simulation.fromFile(flukt.example("flat_earth_rocket.jsonc"));
sim.run();
r = sim.results("trajectory");           % a table, units in r.Properties.VariableUnits
plot(r.time, r.("geo.altitude"))
```

## Installing

The GitHub Releases of Flukt from 0.5.0 on carry the toolbox, `flukt-<version>.mltbx`: one file for every platform. Open it in MATLAB (double-click it in the Current Folder browser), or:

```matlab
matlab.addons.install("flukt-<version>.mltbx");
flukt.info()      % its version, its folder, and the FMU library it carries
```

It needs MATLAB R2022b or later on Windows (x86-64) and Linux (x86-64, glibc 2.26 or later), and R2023b or later on macOS 13.3 or later (Apple silicon). No other toolbox: with the Control System Toolbox, a linear model becomes an `ss` object; with Simulink, Flukt's FMUs run in its FMU block. The toolbox carries the FMU library too, so nothing else needs installing; it does not need the `flukt` program (from 0.6.0 it does not carry it). A new version installs over the old one; the Add-On Manager uninstalls it. Restart MATLAB before updating or uninstalling if Flukt has been used since it started: on Windows, MATLAB holds the toolbox's MEX file until it exits, so the old files cannot be removed and stay behind.

In MATLAB Online, download and install it in one go:

```matlab
file = websave("flukt-<version>.mltbx", ...
    "https://github.com/cstausland/flukt/releases/download/v<version>/flukt-<version>.mltbx");
matlab.addons.install(file);
```

Everything in the toolbox works in MATLAB Online from 0.6.0 on. Before, `flukt.run`, `flukt.program` and `flukt.download` ran the `flukt` program, which MATLAB Online stops: it stops programs that do not come with it once they do more than start.

To build it from the source, configure with `-DFLUKT_BUILD_MATLAB=ON` (CMake finds MATLAB; `Matlab_ROOT_DIR` chooses one), build, and `addpath("<build>/matlab/toolbox")`.

`help flukt` lists what the toolbox has; `help flukt.Simulation` and the like describe each part. The examples come with it: `flukt.example("six_dof_rocket.jsonc")` is the path of one, and `examples/matlab` holds MATLAB functions (`examples/README.md`), most of them versions of the Python scripts, which `addpath(flukt.example("matlab"))` makes callable.

## Simulations

A configuration (`user_guide.md`) comes from a file, from text or from a struct:

```matlab
sim = flukt.Simulation.fromFile("rocket.jsonc");
sim = flukt.Simulation.fromText(text, "folder");       % relative file names refer to the folder
sim = flukt.Simulation.fromStruct(config, "folder");   % encoded with jsonencode
```

A struct cannot have field names with dots, such as `"chute.deploy_time"`; a `containers.Map` can, and serves anywhere a struct does. `flukt.readJsonc("rocket.jsonc")` reads a file, comments and all, into a struct.

`run` runs to a stop condition or the end of the last phase; `advanceTo(t)`, `advanceBy(dt)` and `step` run part of the way. Between them, `get("geo.altitude")` reads any variable (a number, a 3 x 1 vector or a 3 x 3 matrix) and `set("chute_open", 1)` assigns a stored variable, which holds until something assigns it again. `Time`, `Phase`, `Status` (`"running"`, `"finished"` or `"failed"`), `Message` and `Running` say where the run is.

```matlab
sim = flukt.Simulation.fromFile(flukt.example("lua_recovery.jsonc"));
while sim.Phase ~= "main"
    sim.step();
end
fprintf("main parachute at %.1f s, %.0f m up\n", sim.Time, sim.get("geo.altitude"));
```

**Results.** `results("trajectory")` is a recorder's recording as a table: a column for each variable, named as Flukt names it (`r.("geo.altitude")`; vectors by component, `r.("state.velocity.x")`), with its unit in `r.Properties.VariableUnits` (`units.md`: a recorder may record in other units). `events` is the event log as a table, with any variables named in `setSnapshotVariables`. `recording(recorder, format)` gives a recording as a file would hold it (JSON, CSV, Parquet or MAT; `results.md`), `writeRecording(recorder, path)` writes one, and `writeOutputs(folder)` writes the recorders' files and the resolved configuration, as `flukt run` does. `summary` says what the run did, as `flukt run --json` does; `warnings`, `statistics`, `Provenance` and `resolvedConfig` say more.

**The state.** `stateNames`, `state`, `setState(y)` and `derivative(t, y)` reach the integrator's state.

## Many runs: flukt.Model

Setting a configuration up reads its files and builds its models. `flukt.Model` does that once, for any number of runs:

```matlab
model = flukt.Model.fromFile(flukt.example("flat_earth_rocket.jsonc"));
sim = model.simulation(struct("launch_elevation", 1.3));   % stored variables from other values

elevations = linspace(0.5, 1.5, 101)';
batch = model.runBatch(StartValues=table(elevations, 'VariableNames', {'launch_elevation'}), ...
                       Outputs=["state.position.x", "time"]);
plot(elevations, batch.Outputs.("state.position.x"))
```

`runBatch` runs a row of `StartValues` each (the fast path), or a configuration part from `Overlays` each, merged over the configuration as by inheritance (each one sets the model up again), on all processor cores. It records the `Outputs` at each run's end and the `EventOutputs` at each entry of its event log; `EndTime` ends runs that would not end themselves, `Threads` sets the number of threads (the results do not depend on it), and `KeepRecordings=true` keeps each run's recordings. The result is a struct: `Outputs`, a table with a row per run, and `EndTime`, `Status`, `Message` and `Events` per run.

`monteCarlo` runs the configuration's `"monte_carlo"` section (`batch_runs_and_optimisation.md`), with `Runs`, `Seed`, `Threads` or a whole `Spec` (a struct or JSON text) over it. Its result adds `Samples`, the values drawn, a row per run, and the `Seed`; run i depends only on the seed and i.

```matlab
study = flukt.Model.fromFile(flukt.example("monte_carlo_rocket.jsonc")).monteCarlo(Runs=500, Seed=7);
histogram(study.Outputs.("launch.slant_range"))
```

`examples/matlab/optimize_launch_to_orbit.m` optimises a launcher's pitch program, a generation of candidates as one batch.

## Linear models, sensitivities, saving and restoring

`linearize` linearises the motion where the run is (`analysis.md`):

```matlab
sim = flukt.Simulation.fromFile(flukt.example("f16.jsonc"));
sim.advanceTo(1);
lin = sim.linearize(Inputs="f16_control.throttleTrim", Outputs=["aero.alpha", "body.pitch"]);
lin.Modes        % a table: the kind of each mode, its frequency, damping and time constant
sys = ss(lin);   % with the Control System Toolbox: an ss object with the names
```

`lin` is a `flukt.LinearModel`, with `A`, `B`, `C` and `D`, their estimated `Errors`, the names of the `States`, `Inputs` and `Outputs`, the `Eigenvalues` and the `Modes`.

`startSensitivities(parameters)` carries the state transition matrix and the sensitivities to stored variables along the run from then on; `sensitivities` gives them, `stopSensitivities` stops.

`save` gives the run as JSON text (or writes it, `Path=`), and `flukt.Simulation.restore(model, text)` continues it exactly, bit for bit, from a model of the same configuration and data files. `clone` copies a simulation as it is now. A MAT file cannot hold a simulation (MATLAB's `save` keeps only a number that refers to it); save and restore it instead.

## Groups

A group file (`groups.md`) flies several simulations together:

```matlab
group = flukt.Group.fromFile(flukt.example("rendezvous/rendezvous.jsonc"));
group.run();
r = group.results("approach");           % the group's recorders: a table with units
chaser = group.member("chaser");         % a member's simulation, to read
```

A group has `run`, `advanceTo`, `get`, `set`, `results`, `events`, `save`, `monteCarlo` and the others as a simulation has; `Members` names its members, and `flukt.Group.restore` continues a saved group.

## MATLAB functions as callbacks

A configuration can name functions that the program running it supplies, with `"callback"` (`guidance_and_control.md`): a definition of a variable, `{"callback": "drag_coefficient", "inputs": ["aero.mach"]}`, or a controller, `{"callback": "guidance", "rate": 10}`. In MATLAB, these are MATLAB functions, given to the simulation, model or group as `Callbacks=`, a struct (or a `containers.Map`) of names and function handles. Each serves in whichever role the configuration uses it.

```matlab
function guidance(c)                     % in guidance.m: c is a flukt.ControllerContext
    error = c.get("target_altitude") - c.get("geo.altitude");
    c.set("climb_command", 0.1 * error);
end
```

```matlab
sim = flukt.Simulation.fromFile("climb.jsonc", Callbacks=struct("guidance", @guidance));
```

**As a controller,** the function is given a `flukt.ControllerContext`: `Time` and `Phase`, `get(name)` to read any variable, `set(name, value)` to assign a stored variable, `log(text)` to write to the event log and `stop(reason)` to end the run. What it sets takes effect when it returns, as one jump. It may return the time until it runs next (s); returning nothing keeps its rate. The context is valid only during the call. A controller that keeps something between its runs, such as an integral, keeps it in a nested function's variables, or in a handle object; `examples/matlab/pitch_autopilot.m` replaces the PID controller of `controlled_rocket.jsonc` with one in MATLAB whose gains follow the dynamic pressure.

**As a definition,** the function is called with the values of the inputs, one argument per component (a vector input gives three), and returns a number. It is called at every stage of the integrator where the value is needed, so it must depend only on its inputs.

**What they cost.** Each call goes from C++ to MATLAB, which takes a few tenths of a millisecond: a controller at 100 Hz adds a few tenths of a second to every 10 s of flight. A definition is called far more often, at every stage of every step; an expression or a table is much faster where one serves.

**MATLAB's thread.** MATLAB runs on one thread. Batch runs and Monte Carlo studies of a model or group given callbacks run their flights one after the other, whatever `Threads` says. A group whose file asks for `"threads"` above 1 steps its members on threads of their own, where MATLAB cannot be called: such a run fails with a message saying so.

**Errors.** An error in a callback, or a result that is not a number, ends the run with its message (`flukt:simulation`). A callback may run other simulations, but not use its own while it runs: a controller reads and assigns variables through its context.

## Errors

Flukt's errors are MATLAB errors with an identifier, and the message says where in the file and what to do:

| Identifier | What went wrong |
|---|---|
| `flukt:config` | A configuration, group or vehicle file is wrong, or a file it names cannot be read |
| `flukt:simulation` | A run failed: the run's message says why (also in `Status` and `Message`) |
| `flukt:usage` | A call is wrong, or an object no longer exists |
| `flukt:error` | Anything else that Flukt reports |

```matlab
try
    sim = flukt.Simulation.fromFile("rocket.jsonc");
catch e
    if e.identifier == "flukt:config"
        disp(e.message)   % where in the file, what is wrong, and what to do
    end
end
```

## As the program does, FMUs and Simulink

Two functions do inside MATLAB what the `flukt` program does on the command line (`user_guide.md`):

- `flukt.run("rocket.jsonc", Out="results")` runs a configuration or group file as `flukt run` does: it writes the recorders' files and the resolved configuration (`rocket.resolved.json`) into the folder, and returns what the run did, a struct with `ok`, `kind`, the run's summary and `files`. Without an output it shows what `flukt run` shows: the event log, the integrator's statistics, the end, each recorded column's range, the files and any warnings. `All=true` and `Format=` write every recorder, as `--all` and `--format` do, and `Callbacks=` gives the MATLAB functions that the configuration names. A run that fails writes its files, then raises `flukt:simulation`.
- `flukt.download("de440s")` fetches data files that Flukt does not ship, such as JPL's ephemerides, into the data folder `FLUKT_DATA` (or `To=`), and checks each before putting it in place; `flukt.download()` lists them.

The program's other commands have their counterparts in the classes: setting up a simulation (`flukt.Simulation.fromFile`) finds what is wrong in a configuration, as `flukt check` does, and `warnings` lists what is allowed but probably not meant; `resolvedConfig` resolves it, `flukt.Model` runs Monte Carlo studies, and `linearize` makes linear models. The guide to writing configurations and the rest of the documentation are on GitHub (`user_guide.md`).

`flukt.exportFmu` packs a configuration into an FMU for co-simulation (`fmu.md`), which Simulink's FMU block (Simulink Extras, FMU Import) runs:

```matlab
flukt.exportFmu(flukt.example("f16.jsonc"), "f16.fmu", FmiVersion=2, ...
                Inputs="f16_control.altCmd", Outputs=["geo.altitude", "aero.airspeed"]);
```

The block takes the name of an FMU on MATLAB's path. `examples/matlab/simulink_fmu.m` builds a model around the F-16's FMU, with a Step block that tells its autopilot to climb, and runs it. Simulink in R2022b runs FMUs of FMI 1.0 and 2.0 only: use `FmiVersion=2` there. It does load an FMU of FMI 3.0, with a warning that it cannot read the version, but a run whose input changes goes wrong. The newest release runs both versions. An FMU cannot call MATLAB functions: a configuration with callbacks cannot become one.

## Other functions

| Function | What it does |
|---|---|
| `flukt.readVehicle(path)` | What a vehicle file offers (`vehicles.md`): its parameters, inputs, outputs and profiles |
| `flukt.checkVehicle(path, Run=true)` | Checks a vehicle file and runs its check cases |
| `flukt.convert(value, from, to)` | A value in one unit expressed in another: `flukt.convert(1, "ft", "m")` |
| `flukt.unitSymbols()` | The units Flukt knows |
| `flukt.magneticField(model, year, lat, lon, alt)` | The Earth's magnetic field from IGRF-14 or WMM2025, north, east and down (T) |
| `flukt.loadPlugin(path)`, `flukt.plugins()` | Plugins with model and controller types of your own (`plugins.md`) |
| `flukt.version()`, `flukt.info()` | Flukt's version and revision; what the toolbox has and where it is |

## How it works

The toolbox is a thin layer over one compiled MEX file per platform, built from Flukt's C++ library as the Python module is: the same code gives the same results, and `flukt.run` writes and shows what the `flukt` program writes and shows for the same file. `flukt.Simulation`, `flukt.Model` and `flukt.Group` are handle classes holding a C++ object, which goes when MATLAB deletes the last copy of the handle. The design and its decisions are in `design/matlab_toolbox.md`.

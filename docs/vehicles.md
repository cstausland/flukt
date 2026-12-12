# Vehicle files

A vehicle file describes one flying object: everything Flukt needs to fly it that does not depend on where, when or why it flies. A configuration, the **scenario**, names the vehicle file and adds the rest: the world, the start, the environment, what to record. One vehicle file serves many scenarios, and tools built on Flukt can read the same files.

Plain configurations keep working: a vehicle file is an optional way to organise the same settings. `docs/design/vehicle_files.md` gives the reasons behind the design.

The examples have five vehicles, each in a folder of its own:

- `examples/vehicles/example_rocket/`: a made-up small rocket with a parachute, flown by `six_dof_rocket.jsonc`, `controlled_rocket.jsonc` and the Monte Carlo study `monte_carlo_rocket.jsonc`.
- `examples/vehicles/example_launcher/`: a made-up two-stage launcher, flown into orbit by `launch_to_orbit.jsonc`. It releases its first stage, `examples/vehicles/example_first_stage/`, which `first_stage_impact.py` flies to the ground.
- `examples/vehicles/example_satellite/`: a made-up satellite, flown by `satellite_orbit.jsonc`.
- `examples/vehicles/f16/`: NASA's F-16 with two control systems, flown by `f16.jsonc` and `f16_circle.jsonc`.

## What goes where

| The vehicle file | The scenario |
|---|---|
| Mass properties and parts | `run`: central body, frames, epoch, Lua libraries |
| Vehicle models: aerodynamics, thrust, forces and moments, actuators, radiation pressure | Models of the world: gravity, atmosphere, wind, third bodies, tides |
| Controllers, autopilots, guidance, its own Lua scripts | The initial state and trim |
| Its events (burnout, parachutes), and the bodies it releases | Stop conditions, integrator settings, recorders |
| Parameters, inputs, outputs, uncertainties | Parameter values, input definitions, Monte Carlo studies |
| Modes and profiles | The choice of profile, and changes to its phases |
| Its description, envelope and check cases | |

Model types are sorted by their role: types of the roles `gravity`, `atmosphere`, `wind` and `perturbation` (third bodies, tides) describe the world and are an error in a vehicle file. All other types may be used in both. `gravity_gradient` usually belongs in the scenario.

## A vehicle file

The launcher, shortened:

```jsonc
{
  "$schema": "../../../schema/flukt-vehicle.schema.json",
  "format_version": 1,
  "kind": "vehicle",

  "name": "Example two-stage launcher",
  "version": "1.0.0",
  "license": "MIT",
  "sources": ["Made up: numbers chosen to reach a 200 km orbit"],

  "parameters": {
    "payload_mass": { "value": 200, "unit": "kg", "range": [0, 400],
                      "description": "Mass carried on top of the second stage" }
  },
  "inputs": {
    "pitch_command": { "unit": "rad", "description": "Elevation of the body x axis above the local horizon" }
  },
  "outputs": { "vehicle.second_propellant.mass": "Propellant left in the second stage" },

  "setup": {
    "vehicle": { "reference_area": 1.13, "parts": { ... } },
    "models": {
      "first_engine": { "type": "thrust", "reference_force": 220000, "specific_impulse": 310 },
      "second_engine": { "type": "thrust", "active": false, ... },
      "drag": { "type": "drag_only",
                "cd": { "table": "data/drag_coefficient.csv", "inputs": ["aero.mach"], "out_of_range": "clamp" } }
    },
    "motion": { "type": "3dof", "attitude": "command", "pitch": "pitch_command", "yaw": "heading_command" }
  },

  "profiles": {
    "ascent": {
      "description": "First stage to burnout, separation, second stage to burnout",
      "phases": [
        { "name": "first_stage", "until": "vehicle.first_propellant.mass <= 0" },
        { "name": "separation", "vehicle": { "parts": { "first_stage": null, "first_propellant": null } },
          "models": { "first_engine": { "active": false } }, "until": "phase.time >= 4" },
        { "name": "second_stage", "models": { "second_engine": { "active": true } },
          "until": "vehicle.second_propellant.mass <= 0" }
      ]
    }
  }
}
```

| Key | Meaning |
|---|---|
| `format_version`, `kind` | Required: `1` and `"vehicle"` |
| `name` | Required: the vehicle's name |
| `version`, `description`, `license`, `fidelity` | Text, optional: the vehicle's own version, what it is, its licence, and how good it is (`"point mass; drag from one table of Mach number"`) |
| `authors`, `sources`, `keywords` | Lists of text, optional: who made it, where its data come from, words to find it by |
| `include` | Files of settings merged in first, such as the files `tools/daveml_to_flukt.py` writes |
| `parameters`, `inputs`, `outputs` | What the vehicle offers a scenario (below) |
| `setup` | Its settings: `variables`, `vehicle`, `models`, `motion`, `events`, `controllers` and `lua_after_step` |
| `modes`, `profiles`, `default_profile` | Named states of the vehicle, and ready-made lists of phases (below) |
| `envelope` | Where its data are valid (below) |
| `checks` | Its check cases: scenarios with reference results (below) |
| `lua` | `{"scripts": {...}}`: its Lua scripts, which join the scenario's |
| `extensions` | Data for other tools (below) |

A vehicle file may not hold `integrator`, `record`, `stop`, `initial_state` or `trim`: they belong to the scenario. File names in a vehicle file (tables, data files, Lua scripts, included files) are relative to the vehicle file. Shared vehicles should give all of the description; for your own files only the name is needed.

### Parameters

Parameters are values a scenario may set: masses, fuel loads, factors, gains, an autopilot's targets. Each is a stored variable, so everything that starts runs from other values works on it: Monte Carlo dispersions, `Model.simulation({"payload_mass": 250})` from Python, optimisers, and assignments in events and `at_start`.

| Key | Meaning |
|---|---|
| `value` | The default, a number. Without it, the scenario must give the value |
| `unit` | Its unit, as Flukt writes units (`kg`, `m/s`, `rad`, `1`); recorders show it |
| `range` | `[min, max]` where the vehicle is valid, with `null` for a side without a limit. A value outside it is an error when the configuration is set up, and when a run starts from another value |
| `description` | For people and for tools that show the parameter |
| `uncertainty` | How far the real value may differ from `value`, as a deviation: `{"normal": {"sd": 0.01}}`, `{"truncated_normal": {"sd": 0.01, "min": -0.03, "max": 0.03}}` or `{"uniform": {"min": -0.5, "max": 0.5}}`. A Monte Carlo study draws from it when it asks to (below) |

A parameter may also name a stored variable that the vehicle's settings already define (`{"initial": 25.0}`), as the DAVE-ML models define their inputs. Its starting value is then the default; give it in one place only.

### Inputs

Inputs are signals the scenario defines: guidance commands, a pilot's stick, a throttle schedule. The scenario gives each the definition of a variable: a number, an expression, a table, a Lua function or a callback (`user_guide.md`, section 4). An input may have a `default` definition, or name a variable that the vehicle's settings define; otherwise the scenario must define it.

### Outputs

`outputs` lists the variables the vehicle offers, with a description each. Every variable can be read anyway; the list documents the important ones, and Flukt checks that each exists.

### Modes and profiles

A **mode** is a named set of settings, a state of the vehicle: flaps 20 with the gear down, a parachute out, the engine off. A phase applies modes with `"modes": ["chute"]` (or one name as text): their settings are merged in order, then the phase's own. A mode can remove what earlier phases gave, with `null`, as phases can.

A **profile** is a ready-made list of phases, with the events that belong to the vehicle: burnout, separation, parachutes. The F-16 has two profiles, one for each of its control systems; a sounding rocket might offer `nominal`, `drogue_only` and `no_parachutes`, built from the same modes. `default_profile` names the one flown when a scenario does not choose; it is needed when there is more than one. A vehicle without profiles flies the scenario's phases, or one phase.

### Envelope

`envelope` gives the ranges of variables where the vehicle's data are valid, such as the range of a table beyond which it is clamped:

```jsonc
"envelope": {
  "f16_aero.alpha": { "min": -10, "max": 45 },   // the F-16's tables, in degrees
  "f16_aero.beta": { "min": -30, "max": 30 }
}
```

Each time the flight leaves the envelope, the log says so, at the moment it happens: `outside the vehicle's envelope: f16_aero.alpha above 45`. A flight that starts outside is logged at the start. `flukt run` warns at the end if the flight left the envelope. A scenario that would rather stop there gives `"vehicle": {"outside_envelope": "stop"}`; the run then ends with that message. The variables can be built-in ones or the vehicle's own, and must have a value in every phase.

### Check cases

A check case is a scenario that comes with the vehicle, with reference results to compare against: from Flukt itself, to notice when a change alters the results, or from elsewhere (published data, another tool, flight data). Every shared vehicle should carry at least one, since a vehicle file alone cannot be set up without a world to fly in.

```jsonc
"checks": [
  { "name": "ballistic", "description": "The ballistic profile in a crosswind",
    "scenario": "checks/ballistic.jsonc", "recorder": "check",
    "reference": "checks/ballistic_reference.csv",
    "tolerances": { "default": { "rtol": 1e-6, "atol": 1e-6 }, "geo.altitude": { "atol": 0.01 } } }
]
```

The scenario flies the vehicle (`"vehicle": "../vehicle.jsonc"`) and records the recorder named. The reference is a JSON or CSV file as Flukt writes recorders (`results.md`), whose first column is `time`. Every row of the reference is compared with the recorded row at the same time, and every column within its tolerance: `atol + rtol * |reference|`, from the column's own entry or `default`. Times match within the tolerance of `time` (or `default`), and always within 1e-9 of the time: times that the integrator locates, such as events, the ends of phases and the rows counted from a phase's start, move a little when its steps change. A reference made by Flukt is the recorder's file: `flukt run checks/ballistic.jsonc --all --out folder` writes it as `check.json` (or `check.csv` with `--format csv`).

`flukt check vehicle.jsonc` sets each check case up; `flukt check vehicle.jsonc --run` also runs them and prints the largest difference in each column (and in time), and ends with a failure if any value is outside its tolerance. From Python, `flukt.check_vehicle(path, run=True)` returns the same as a dictionary.

A check case gives the same results in every build and on every platform if its scenario avoids what differs between them:

- With an epoch, give `"earth_orientation": "simple"`, which builds without ERFA also have.
- Integrate tightly (`"integrator": { "rtol": 1e-12, "atol": 1e-10 }`), so that the results do not depend on the integrator's steps. Platforms round some functions differently in the last digit, which can change the integrator's choice of steps; at the default tolerances that moved the example rocket's results by up to 80 times a tolerance of 1e-6, and at these by under 1 % of it.

### Extensions

Flukt rejects keys it does not know, which catches misspelt settings. Data for other tools, such as a 3D model for a viewer, has one place of its own: `"extensions"`, at the top level of a vehicle file or a configuration. It holds objects named `"owner.name"`:

```jsonc
"extensions": { "example.viewer": { "version": 1, "model": "graphics/launcher.glb" } }
```

Flukt checks only that each extension is an object with such a name, and never reads inside. Names beginning with `flukt.` are reserved for extensions that Flukt documents. So far there is one: `flukt.rigg`, for Rigg, a separate tool (not yet published) that sets up vehicle files and scenarios from templates (a fin-stabilised rocket, say) and keeps the template it used there. Rigg only writes ordinary Flukt files, so Flukt runs them without it. Extensions are not part of the resolved configuration, so they do not change its SHA-256; the vehicle file's own SHA-256 does change with them.

## Flying a vehicle

A scenario names its vehicle file under `"vehicle"`:

```jsonc
{
  "format_version": 1,
  "vehicle": {
    "file": "vehicles/example_launcher/vehicle.jsonc",
    "profile": "ascent",                          // the vehicle's default profile if left out
    "parameters": { "payload_mass": 120 },
    "inputs": { "pitch_command": "pitch_program", "heading_command": 1.5707963267948966 }
  },
  "run": { "central_body": "earth", "integration_frame": "earth_inertial", "epoch": "2027-06-01T12:00:00Z" },
  "setup": {
    "initial_state": { "position": { "geodetic": { "latitude": 0.5, "longitude": -1.4, "altitude": 0 } } },
    "variables": { "pitch_program": { "table": "pitch.csv", "inputs": ["time"], "out_of_range": "clamp" } },
    "models": { "gravity": { "type": "j2" }, "atmosphere": { "type": "us1976" } },
    "stop": "geo.altitude < 0"
  },
  // Changes to the profile's phases, by name.
  "phases": {
    "second_stage": { "until": [ { "when": "orbit.periapsis_altitude >= 200000", "next": "end" },
                                 { "when": "vehicle.second_propellant.mass <= 0", "next": "end" } ] }
  }
}
```

`"vehicle": "file.jsonc"` alone is enough when the vehicle needs nothing else. A parameter may be given in another unit than the vehicle file declares, `"payload_mass": {"value": 265, "unit": "lb"}`, and is converted (`units.md`). Input definitions are the scenario's, so they may use the scenario's own variables, as `pitch_program` here. `"outside_envelope": "stop"` ends the run where the flight leaves the vehicle's envelope.

**Phases.** With `"phases"` as an object, the scenario changes the profile's phases by name: settings merge into the phase as phases merge today, assignments in `at_start` merge, and `until` and the other keys are replaced. With `"phases"` as a list, the scenario replaces the profile with phases of its own (and leaves out `"profile"`); they may apply the vehicle's modes. As always, each phase starts from the one before, so a change to one phase also holds in the phases after it unless they change it again.

**Including.** A scenario can include another and change only the vehicle's profile, parameters or inputs: `f16_circle.jsonc` includes `f16.jsonc` and gives `"vehicle": {"profile": "navigation"}`. A scenario that includes one naming a profile, and gives its own list of phases, removes the profile with `"vehicle": {"profile": null}`, as `controlled_rocket.jsonc` does. A vehicle file itself cannot be included; Flukt says to use `"vehicle"` instead.

**Monte Carlo studies.** A study draws the vehicle's uncertainties when it asks to: `"vehicle_uncertainties": true` in `monte_carlo` for all of them, or a list of parameter names. Each becomes a dispersion of the parameter around its value in this scenario; the study's own dispersion of a parameter replaces the vehicle's. A draw outside the parameter's range makes that run fail, with the reason. `monte_carlo_rocket.jsonc` draws the rocket's motor and drag this way, and the launch angle and the wind itself. Studies do not draw them otherwise, so that a new version of a vehicle cannot change a study's results unnoticed.

## Releases: more bodies from one run

Flukt flies one body. A phase can record that something leaves it, so that a tool can fly that body in a run of its own:

```jsonc
{ "name": "separation",
  "vehicle": { "parts": { "first_stage": null, "first_propellant": null } },
  "releases": [ { "name": "first_stage", "vehicle": "../example_first_stage/vehicle.jsonc",
                  "profile": "falling", "position": [-14.0, 0, 0],
                  "parameters": { "residual_propellant": "max(0, vehicle.first_propellant.mass)" } } ] }
```

| Key | Meaning |
|---|---|
| `name` | Required: what the body is called in the record |
| `vehicle`, `profile` | Its vehicle file and profile, for the run that flies it; Flukt does not read the file |
| `position` | Its centre of mass, body frame, from the vehicle's reference point; without it, the vehicle's centre of mass |
| `parameters` | Values for its vehicle's parameters: numbers or expressions |

As the phase begins, with the values the flight had just before it (before the phase drops parts or makes its `at_start` assignments), Flukt records each released body: its name, the phase, the time, the epoch (if the run has one), its vehicle file (relative to the configuration's folder) and profile, its parameters evaluated, and its starting state as an `initial_state` that a configuration can use as it is:

```json
{ "position": { "geodetic": { "latitude": 0.4999, "longitude": -1.3846, "altitude": 64279.6 } },
  "velocity": { "ned": [-15.76, 2367.47, -1235.61] },
  "attitude": { "quaternion": [0.6882, -0.1626, 0.1626, 0.6882] },
  "angular_velocity": { "earth": [0, 0, 0] },
  "launch": { "position": { "geodetic": { "latitude": 0.5, "longitude": -1.4, "altitude": 0.0 } },
              "azimuth": 1.5708 } }
```

The state is given relative to the central body (`local` instead of `geodetic` over a flat Earth), so it means the same in a run that starts at the release's epoch, whatever the inertial frame of that run. The velocity is that of the body's point on the vehicle, including the vehicle's rotation. The attitude is the vehicle's, as a quaternion [w, x, y, z] relative to north-east-down; this form can be used in any configuration (`user_guide.md`, section 7). `launch` is the vehicle's launch point and azimuth, so that the released body's `launch.ground_range`, `launch.downrange` and the other distances are measured from where the vehicle's flight began, not from where the body left it.

The records are in `sim.releases` (Python), `flukt_releases` (C) and `sim.releases()` (JavaScript), and `flukt run --out` writes them to `<name>.releases.json`, under `"releases"`, with `format_version`, `software` and `provenance` as results files have them (`results.md`). `examples/first_stage_impact.py` flies the launcher, then the stage from its record, to the ground.

A released body leaves with the velocity of its point on the vehicle: separation springs and other pushes, for either body, are left out (`simplifications.md`). Bodies that push on each other after they part (contact, docking, tethers) are outside Flukt; a tool can model a separation push by changing the released body's velocity.


## The rules

**Names.** Flukt flies one body, so the vehicle's names are used as written: the names in the results are the names in the file. A scenario can read any of them: record them, use them in events, stop conditions and trim, assign them in `at_start`. Give the vehicle's own variables a prefix, as the F-16's `f16_aero.` does, so that they cannot meet a scenario's.

**How a scenario changes a vehicle.** In four ways, so that a scenario shows at a glance how it differs from the vehicle as published:

1. `vehicle.parameters`: values of the declared parameters.
2. `vehicle.inputs`: definitions of the declared inputs.
3. `vehicle.changes`: any other change to the vehicle's settings, merged into them as phases merge: `"changes": {"models": {"drag": {"cd": 0.6}}}`.
4. `phases` as an object: changes to the profile's phases.

A scenario's `setup` that defines a variable, model, controller or event the vehicle defines, sets `motion` or `lua_after_step` when the vehicle does, or has a `vehicle` section, is an error that says which of the four ways to use.

**What a vehicle refers to.** Built-in variables, its own names, its parameters and its inputs. A reference to a variable, model or controller that only the scenario defines is an error: a vehicle file must work in any scenario that defines its inputs. Flukt reads the names in the vehicle's expressions, conditions, table inputs and assignments; it cannot see names used inside Lua functions and callbacks.

**Where problems are reported.** A problem in the vehicle file itself names the file and the place in it (`vehicles/example_launcher/vehicle.jsonc: setup.models.drag.cd: ...`). A problem found later, when the merged configuration is set up, names the setting as usual, and adds where it comes from: `(set in the vehicle file 'vehicles/example_launcher/vehicle.jsonc', or changed by this configuration)`, or for a phase of the profile `(the phase is from the profile 'ascent' of the vehicle file ...)`.

## Checking a vehicle, and the record of results

`flukt check examples/vehicles/f16/vehicle.jsonc` checks a vehicle file as far as it can be checked on its own, lists its parameters, inputs, outputs, modes and profiles, and sets up its check cases; with `--run` it runs them. A vehicle is set up in full only by a scenario that flies it: `flukt check examples/f16.jsonc`.

The record of every result names the vehicle: its name, version, profile, the SHA-256 of its file, and the values of its parameters. In the CSV header lines:

```
# vehicle Example two-stage launcher 1.0.0, profile ascent, file vehicles/example_launcher/vehicle.jsonc, sha256 6c340bc6...
# vehicle parameters payload_mass 200.0, thrust_factor 1.0
```

and under `vehicle` in `sim.provenance` (Python), `flukt_model_provenance` (C) and `model.provenance()` (JavaScript). The data files the vehicle reads are among the files listed, as for any configuration.

**For tools.** `flukt.read_vehicle(path)` in Python returns a vehicle file checked and without comments: its description, parameters (with their values), inputs, outputs, modes, profiles with the names of their phases, the default profile, envelope, check cases, extensions and the file's SHA-256. In C it is `flukt_read_vehicle(path, files)`, in JavaScript `flukt.readVehicle(path, { files })`. A tool can build its forms and menus from it. `flukt.check_vehicle(path, run)` (`flukt_check_vehicle`, `flukt.checkVehicle(path, { files, run })`) checks the vehicle and its check cases.

**Editors.** `schema/flukt-vehicle.schema.json` is the JSON schema of vehicle files (`flukt schema --vehicle` writes it); point a vehicle file at it with `"$schema"`, as `user_guide.md` describes for configurations.

## What vehicle files do not do

- A run flies one vehicle. Several bodies are several runs, which a tool can start one after another from the releases.
- Parameters are numbers; a vector is three parameters.

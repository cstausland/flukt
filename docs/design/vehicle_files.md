# Vehicle files: design

Status: agreed on 17 November 2026 (milestone 19), and built in two parts; `docs/vehicles.md` is the user's documentation. Sections 15 and 16 record what was decided while building.

A **vehicle file** describes one flying object: everything Flukt needs to fly it that does not depend on where, when or why it flies. A configuration (here called the **scenario**) names a vehicle file and adds the rest: the world, the start, the environment, what to record. The same vehicle file serves Flukt, the tools built on Flukt, and later a library of vehicles.

Plain configurations keep working unchanged, and so does `include`. A vehicle file is a new, optional way to organise the same settings.

## 1. The split

| The vehicle file | The scenario |
|---|---|
| Mass properties and parts | `run`: central body, frames, epoch, Lua libraries |
| Vehicle models: aerodynamics, thrust, forces and moments, actuators, radiation pressure | Environment models: gravity, atmosphere, wind, third bodies, tides |
| Controllers, autopilots, guidance, its Lua scripts | The initial state and trim |
| Its events (burnout, parachute deployment) | Stop conditions, integrator settings, recording |
| Parameters, inputs, outputs, uncertainties | Parameter values, input definitions, Monte Carlo |
| Modes and profiles | The choice of profile and changes to its phases |
| Description, envelope, check cases | |
| Extensions | Extensions |

Models are sorted by their role, which every model type already has: types whose role is gravity, atmosphere, wind or perturbation (third bodies, tides) describe the world and are an error in a vehicle file. Force and other types (aerodynamics, thrust, `force`, `moment`, `actuator`, `drag_only`, `radiation_pressure`) describe the vehicle. `gravity_gradient` is allowed in both; it usually belongs in the scenario.

A vehicle file may hold these settings: `variables`, `vehicle`, `models`, `motion`, `events`, `controllers` and `lua_after_step`. It may not hold `integrator`, `record`, `stop`, `initial_state` or `trim`: those belong to the scenario.

## 2. A vehicle file

An abridged example, a made-up two-stage launcher (a folder `vehicles/example_launcher/`):

```jsonc
{
  "$schema": "../../schema/flukt-vehicle.schema.json",
  "format_version": 1,
  "kind": "vehicle",

  // Description: for people, for the record of every result, and later for a library.
  "name": "Example two-stage launcher",
  "version": "1.0.0",
  "description": "A made-up small launcher for performance studies with three degrees of freedom",
  "authors": ["Flukt examples"],
  "license": "MIT",
  "sources": ["Made up: numbers chosen to reach a 200 km orbit"],
  "fidelity": "Point mass; drag from one table of Mach number",
  "envelope": { "aero.mach": { "max": 25 } },

  // What the scenario may set.
  "parameters": {
    "payload_mass": { "value": 150, "unit": "kg", "range": [0, 300],
                      "description": "Mass carried above the second stage" },
    "thrust_factor": { "value": 1.0, "unit": "1", "range": [0.9, 1.1],
                       "description": "Factor on the thrust of both stages",
                       "uncertainty": { "truncated_normal": { "sd": 0.01, "min": -0.03, "max": 0.03 } } }
  },
  "inputs": {
    "pitch_command": { "unit": "rad", "description": "Elevation of the body x axis above the horizon" },
    "heading_command": { "unit": "rad", "description": "Azimuth of the body x axis, clockwise from north" }
  },
  "outputs": {
    "first_engine.force": "Thrust of the first stage",
    "second_engine.force": "Thrust of the second stage"
  },

  "setup": {
    "vehicle": {
      "reference_area": 1.13,
      // Point masses, with their centres of mass in the body frame from the nose tip.
      "parts": {
        "first_stage": { "mass": 900, "center_of_mass": [-14.0, 0, 0] },
        "first_propellant": { "mass": { "initial": 9100, "rate": "-first_engine.mass_flow" },
                              "center_of_mass": [-12.5, 0, 0] },
        "second_stage": { "mass": 400, "center_of_mass": [-5.0, 0, 0] },
        "second_propellant": { "mass": { "initial": 3150, "rate": "-second_engine.mass_flow" },
                               "center_of_mass": [-4.5, 0, 0] },
        "payload": { "mass": "payload_mass", "center_of_mass": [-1.5, 0, 0] }
      }
    },
    "models": {
      "first_engine": { "type": "thrust", "reference_force": "220000 * thrust_factor", "specific_impulse": 310 },
      "second_engine": { "type": "thrust", "reference_force": "30000 * thrust_factor", "specific_impulse": 345,
                         "active": false },
      "drag": { "type": "drag_only",
                "cd": { "table": "data/cd.csv", "inputs": ["aero.mach"], "out_of_range": "clamp" } }
    },
    "motion": { "type": "3dof", "attitude": "command", "pitch": "pitch_command", "yaw": "heading_command" }
  },

  "profiles": {
    "ascent": {
      "description": "First stage to depletion, separation and 4 s of coasting, second stage to depletion",
      "phases": [
        { "name": "first_burn", "until": "vehicle.first_propellant.mass <= 0" },
        { "name": "separation",
          "vehicle": { "parts": { "first_stage": null, "first_propellant": null } },
          "models": { "first_engine": { "active": false } },
          "releases": [ { "name": "first_stage", "vehicle": "../example_first_stage/vehicle.jsonc",
                          "position": [-14.0, 0, 0] } ],
          "until": "phase.time >= 4" },
        { "name": "second_burn",
          "models": { "second_engine": { "active": true } },
          "until": "vehicle.second_propellant.mass <= 0" }
      ]
    }
  },
  "default_profile": "ascent",

  // Run by `flukt check vehicle.jsonc --run`.
  "checks": [
    { "name": "ascent", "scenario": "checks/ascent.jsonc", "recorder": "trajectory",
      "reference": "checks/ascent_reference.csv",
      "tolerances": { "geo.altitude": { "atol": 1.0 }, "orbit.inertial_speed": { "rtol": 1e-6 } } }
  ],

  // Flukt skips this; other tools read it.
  "extensions": {
    "example.viewer": { "version": 1, "model": "graphics/launcher.glb" }
  }
}
```

Only `format_version`, `kind` and `name` are required. The rest of the description (`version`, `description`, `authors`, `license`, `sources`, `fidelity`, `keywords`) is optional for your own files and expected of anything shared. A vehicle file can `include` fragments of settings, such as the files that `tools/daveml_to_flukt.py` writes.

## 3. A scenario that uses it

```jsonc
{
  "format_version": 1,
  "description": "The example launcher to a 200 km orbit",

  "vehicle": {
    "file": "vehicles/example_launcher/vehicle.jsonc",
    "profile": "ascent",                         // the vehicle's default_profile if left out
    "parameters": { "payload_mass": 120 },
    "inputs": {
      "pitch_command": { "table": { "axes": [[0, 8, 20, 50, 90, 140, 220, 320, 420]],
                                    "values": [90, 90, 82, 62, 42, 26, 14, 6, 0] },
                         "inputs": ["time"], "value_scale": 0.017453292519943295, "out_of_range": "clamp" },
      "heading_command": 1.5707963267948966
    }
  },

  "run": { "central_body": "earth", "integration_frame": "earth_inertial", "epoch": "2027-06-01T12:00:00Z" },

  "setup": {
    "initial_state": { "position": { "geodetic": { "latitude": 0.5, "longitude": -1.4, "altitude": 0.0 } } },
    "models": { "gravity": { "type": "j2" }, "atmosphere": { "type": "us1976" } },
    "record": { "trajectory": { "variables": ["time", "geo.altitude", "orbit.inertial_speed"], "every": 2.0 } },
    "stop": "geo.altitude < 0"
  },

  // Changes to the profile's phases, by name. The target orbit is the mission's, not the vehicle's.
  "phases": {
    "second_burn": { "until": [ { "when": "orbit.periapsis_altitude >= 200000", "next": "end" },
                                { "when": "vehicle.second_propellant.mass <= 0", "next": "end" } ] }
  }
}
```

## 4. The rules

**Names.** Flukt flies one body, so the vehicle's names are used as written: no prefix is added, and the names in the results are the names in the file. The scenario can read any of them (record them, use them in events and stop conditions, trim with them). Authors are advised to give their own variables a prefix, as the F-16's `f16_aero.` does.

**How a scenario changes a vehicle.** Only in four ways, so that a scenario shows at a glance how it differs from the vehicle as published:

1. `vehicle.parameters`: values of the declared parameters.
2. `vehicle.inputs`: definitions of the declared inputs.
3. `vehicle.changes`: any other change to the vehicle's settings, merged into them as phases merge today.
4. `phases` as an object: changes to the profile's phases, by name.

A scenario setting that would silently redefine something the vehicle defines (a variable, model, controller, event or part of the same name, or a key of the `vehicle` section) is an error that points to `vehicle.changes`.

**What a vehicle may refer to.** Built-in variables, its own names, its parameters and its inputs. A reference to a variable that only the scenario defines is an error: a vehicle file must work in any scenario that gives it its inputs.

**Phases.** The vehicle's settings and the scenario's `setup` together make the setup; the profile's phases follow, with the scenario's changes merged into each named phase first. Inheritance then works as today: each phase starts from the one before and passes its settings on, so a change to `coast` also holds in the phases after it unless they change it again. A `phases` list in the scenario instead replaces the profile entirely (with `profile` left out); its phases may use the vehicle's modes.

**Files.** Paths in a vehicle file (tables, data files, Lua scripts, check cases, released vehicles) are relative to the vehicle file. A vehicle file and the scenario must have the same `format_version`. A vehicle file cannot be included with `include`; Flukt says to use `"vehicle"` instead.

## 5. Parameters, inputs and outputs

**Parameters** are values the scenario may set: masses, fuel loads, factors, gains, targets for an autopilot. Each becomes a stored variable, so everything that varies runs today works on them: Monte Carlo dispersions, `Model.simulation({"payload_mass": 140})` from Python, optimisers, and assignments in events and `at_start`.

| Key | Meaning |
|---|---|
| `value` | The default. Without it the parameter is required |
| `unit` | Its unit, as Flukt writes units (`kg`, `m/s`, `rad`, `1`). Recorded with results now; when units in configurations come, a value given with another unit is converted |
| `range` | `[min, max]` where the vehicle is valid. A value outside it is an error when the run starts, whether it comes from the file, Python or a Monte Carlo draw |
| `description` | For people and for tools that show the parameter |
| `uncertainty` | How far the real value may differ from `value` (see below) |

**Inputs** are signals the scenario defines: guidance commands, a pilot's stick, a throttle schedule. The scenario gives each the definition of a variable (a number, an expression, a table, a Lua function or a callback). An input may have a `default` definition; without one it is required.

**Outputs** list the variables the vehicle offers for use, with a description. Every variable can be read anyway; the list documents the important ones, Flukt checks that they exist, and tools show them.

**Uncertainties** are written as deviations from the parameter's value, with the distributions of `monte_carlo`: `{"normal": {"sd": 0.01}}`, `{"truncated_normal": {"sd": 0.01, "min": -0.03, "max": 0.03}}`, `{"uniform": {"min": -0.5, "max": 0.5}}`. Written this way, they stay right when the scenario changes the value. A Monte Carlo study uses them only when it asks to: `"vehicle_uncertainties": true` (all) or a list of names. Its own dispersion of a parameter replaces the vehicle's.

## 6. Modes and profiles

A **mode** is a named set of settings, a state of the vehicle: flaps 20 with the gear down, the drogue parachute out, the engine off. A phase applies modes with `"modes": ["drogue"]`: their settings are merged in order, then the phase's own.

A **profile** is a ready-made list of phases with the events that belong to the vehicle: burnout, separation, parachutes. A sounding rocket might offer `nominal` (rail, boost, coast, drogue, main), `drogue_only` and `no_parachutes`, all built from the same modes. `default_profile` names the one flown when the scenario does not choose; it is required when there is more than one. A vehicle without profiles flies the scenario's phases, or one phase.

## 7. Releases: more bodies from one run

Flukt flies one body. A phase can record that something leaves it, so that a tool can fly that body in a run of its own:

```jsonc
"releases": [ { "name": "first_stage", "vehicle": "../example_first_stage/vehicle.jsonc",
                "profile": "spent", "position": [-14.0, 0, 0],
                "parameters": { "propellant_mass": "vehicle.first_propellant.mass" } } ]
```

As the phase begins, with the values the flight had just before it (so before parts are dropped and before `at_start`), Flukt records for each release its name, the time (and the epoch, where the run has one), the vehicle file and profile named, the parameters evaluated at that moment, and a complete initial state for the released body: its position from `position` (its centre of mass in this vehicle's body frame), and its velocity including the rotation, its attitude and its angular velocity. The initial state is in a form that can go straight into a configuration's `initial_state`. Flukt does not read the released vehicle's file.

The record is in `sim.releases` (Python), the C and JavaScript interfaces, and a `releases.json` that `flukt run --out` writes. Bodies that push on each other after they part (separation springs, contact, docking) remain outside Flukt; a tool can model a separation push by changing the released body's velocity.

## 8. Envelope and check cases

**The envelope** gives the ranges of variables where the vehicle's data is valid: `{"aero.mach": {"max": 3.5}, "aero.alpha": {"min": -0.2, "max": 0.35}}`. Each time the flight leaves the envelope, Flukt logs an event (`envelope: aero.mach above 3.5`), and `flukt run` warns at the end. With `"vehicle": {"outside_envelope": "stop"}` the scenario ends the run there instead.

**Check cases** are scenarios that come with the vehicle, each with reference results: from Flukt itself (to notice when a change alters results) or from elsewhere (published data, another tool, flight data). `flukt check vehicle.jsonc` checks the file and sets up each check scenario; `--run` also runs them and compares each column with the reference within its tolerances. Every vehicle should carry at least one, since a vehicle file alone cannot be set up without an environment.

## 9. Description, record and tools

**The record of results.** The resolved configuration and the CSV header lines name the vehicle, its version, the SHA-256 of its file, the profile and the parameter values:

```
# vehicle Example two-stage launcher 1.0.0, profile ascent, file vehicles/example_launcher/vehicle.jsonc, sha256 4be1...
```

**For tools.** `flukt.read_vehicle(path)` in Python (and the same in C and JavaScript) returns a vehicle file checked and without comments: its description, parameters, inputs, outputs, modes, profiles with their phase names, check cases and extensions. A tool can build its forms and menus from it without parsing JSON with comments itself.

## 10. Extensions

Flukt rejects keys it does not know, which catches misspelt settings. Data for other tools therefore has one reserved place: `"extensions"`, at the top level of vehicle files and scenarios.

- It is an object of extensions, each an object named `owner.name` (at least one dot), such as `example.viewer`.
- Names beginning with `flukt.` are reserved for extensions that Flukt documents itself later, such as a 3D model.
- Flukt checks only this structure and never reads inside. Extensions are not part of the resolved configuration, so they do not change its SHA-256; the vehicle file's own SHA-256 does change with them.
- Graphics never feed the physics. If the physics needs geometry (ground contact points, panels for drag and radiation pressure), it gets a section of its own.

A later graphics extension would most likely point to a glTF file (`.glb`) and say how its axes and origin sit in the body frame, and which of its parts move with which variables.

## 11. Layout of a vehicle folder

```
vehicles/example_launcher/
  vehicle.jsonc
  data/cd.csv
  checks/ascent.jsonc
  checks/ascent_reference.csv
  graphics/...            (for other tools; Flukt does not read it)
```

## 12. The examples

These examples become a vehicle file and one or more scenarios:

- **The NASA F-16**: one vehicle with the profiles `control` (`f16.jsonc`, NASA's simple control system) and `navigation` (`f16_circle.jsonc`), and NASA's check cases as its check cases.
- **The two-stage launcher** (`launch_to_orbit.jsonc`), with its first stage released, and a short Python example that flies the released stage to impact from the release record.
- **The six-DOF rocket** with modes, profiles and uncertainties, used by the Monte Carlo example.
- **A satellite** with drag and radiation pressure (`satellite_orbit.jsonc`).

The other examples stay plain configurations, to show both ways.

## 13. Building it

**Part 1:** the format and its JSON Schema, loading, the rules of section 4, parameters, inputs and outputs, modes and profiles, phase changes, the record of results, extensions and `read_vehicle`; the F-16 and the launcher as vehicle files.

**Part 2:** envelope, uncertainties in Monte Carlo, releases, check cases and `flukt check`, the remaining examples, and the documentation (a new `docs/vehicles.md`, the user guide and the reference).

## 14. Decisions for review

| Question | Proposed |
|---|---|
| How a scenario changes a vehicle | Only through parameters, inputs, `vehicle.changes` and phase changes; a silent redefinition is an error |
| What a vehicle may refer to | Built-in variables and its own names, checked |
| Uncertainties in Monte Carlo | Only when the study asks (`vehicle_uncertainties`), so that a new version of a vehicle cannot change a study's results unnoticed |
| Leaving the envelope | Logged and warned by default; the scenario can make it stop the run |
| A parameter outside its range | An error when the run starts |
| Names | As written in the vehicle file, no prefix added |
| Released bodies | Recorded with a ready initial state; flown by tools, not by Flukt |

## 15. Decided while building part 1

- **Parameters and inputs may name variables the vehicle's settings already define.** The DAVE-ML models define their inputs as stored variables; a parameter can name one, and its starting value is then the default. Giving the value in both places is an error.
- **A scenario's `setup` may not have a `vehicle` section** when it flies a vehicle file, nor set `motion` or `lua_after_step` when the vehicle does. Changes go under `vehicle.changes`, or into a phase.
- **What a vehicle refers to is checked by reading the names in its expressions**, conditions, table inputs and assignments. Names used inside Lua functions and callbacks cannot be seen.
- **Problems found after the merge say where the setting comes from**: "(set in the vehicle file '...', or changed by this configuration)", or for a phase of the profile "(the phase is from the profile '...' of the vehicle file '...')".
- **An included configuration's `"vehicle": "file"` becomes `{"file": ...}`**, so that the including configuration can change the profile, parameters or inputs without naming the file again (`f16_circle.jsonc` does).
- **Parameters are numbers.** A vector is three parameters.
- **The F-16's data moved** from `examples/data/f16` to `examples/vehicles/f16/data`, so that each vehicle is one folder.
- **Converting the examples changed no results.** `f16.jsonc` and `f16_circle.jsonc` give the same numbers to the last digit. The launcher, now with a part per stage and an engine model per stage, agrees with the old file to 8 ns in cutoff time and 4 mm in apoapsis at tight tolerances; at the example's own tolerances the integrator's steps differ slightly (3 m in apoapsis), as the error control now sees two propellant masses instead of one.

## 16. Decided while building part 2

- **The envelope is a set of events**, located to the moment the flight leaves it, logged each time, and also when the flight starts outside it. With `"outside_envelope": "stop"` the run ends there with the same message. Its variables must have a value in every phase.
- **A release's state is given relative to the central body**: a geodetic (or, over a flat Earth, local) position, a north-east-down velocity, the attitude as a quaternion relative to north-east-down (a new form of the initial attitude, for any configuration) and body rates relative to the Earth. It then means the same in a run that starts at the release's epoch, whatever that run's inertial frame. The epoch is written in TT (in UTC without ERFA) to the nanosecond. A test flies a body over the rotating Earth, releases a piece, and starts a new run from the record: position, velocity, attitude and rates agree to 1e-9 or better.
- **Vehicle files named in releases** are relative to the file that names them, and recorded relative to the configuration's folder. Flukt does not read them. The records are also written to `<name>.releases.json`.
- **Uncertainties become dispersions centred on the parameter's value in the scenario.** A draw outside the parameter's range makes that run fail, with the reason.
- **Check cases compare row by row** at the reference's times (to within a nanosecond per second), each column within `atol + rtol * |reference|`, with a `default` for the columns not named. The examples' references are their own results; NASA's comparisons for the F-16 stay in `tests/validation`, since they are ranges of three tools rather than one result. Check scenarios with an epoch give `"earth_orientation": "simple"`, so that their references hold in builds without ERFA too, whose default orientation differs.
- **Examples.** The six-DOF rocket, the controlled rocket and the satellite became vehicle files with the same results to the last digit. The rocket's envelope is its drag table's Mach range only: on the rail in a crosswind its angle of attack is large at low speed, so a limit on it would warn in every run. The satellite's vehicle has drag, which `satellite_orbit.jsonc` switches off as that study has no atmosphere. `controlled_rocket.jsonc` includes `six_dof_rocket.jsonc` and gives its own phases, so it removes the included profile with `"profile": null`. The launcher's release clamps the stage's remaining propellant at zero with `max(0, ...)`, as the end of the burn is located to within about 1e-8 kg either side.

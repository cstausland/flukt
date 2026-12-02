# Writing a configuration

This page is the short way to a configuration of your own. It gives the steps that lead to one that runs and does what you meant, the parts every configuration has, the mistakes that are easy to make, and how Flukt warns of them. It is written for people and for AI agents setting up flights for them; the program prints it with `flukt guide`. The user guide (`flukt docs user_guide`) explains everything in full.

## The steps

1. **Start from the closest example.** `flukt examples` lists the examples that come with Flukt, with a line on what each shows. `flukt examples --copy my_flights` copies them, with their data files, into a folder. Changing a configuration that works is quicker and safer than starting from nothing.
2. **Change it, and look things up as you go.** `flukt reference drag_only` shows a model type with its parameters, defaults, units and outputs; `flukt reference geo.altitude` a variable; `flukt reference aero` a group of variables; any other word, such as `flukt reference parachute`, finds the types and variables that mention it. `flukt docs` lists the pages of the documentation, and `flukt docs <topic>` prints one.
3. **Check it.** `flukt check flight.jsonc` sets the configuration up without running it. An error names the place in the file and what is wrong, and suggests a close name for a misspelling. Fix it and check again until the answer is OK, and read the warnings that come with it. `flukt check flight.jsonc --variables` lists every variable the configuration has, with its unit, for recorders and expressions.
4. **Run it.** `flukt run flight.jsonc --out results` flies it and prints the events (phases, events, the end), the values at the end, and each recorded value's first, last, smallest and largest value, with the times of the smallest and largest. Then it lists the files it wrote, and warnings.
5. **Judge the result.** A run that finishes is not therefore right. Compare the summary with what the vehicle should do: the highest point, the range, the speeds, the duration, the mass used. A rough estimate by hand (the rocket equation, a ballistic arc, the period of an orbit) catches most mistakes of a factor of ten, and most mix-ups of units.
6. **Change it, and check and run it again.**

Every command also takes `--json` and then writes one JSON document instead of text, for programs (see "For programs" below).

## A complete configuration

```jsonc
{
  "format_version": 1,
  "description": "A small rocket over a flat Earth",
  "run": { "central_body": "flat_earth" },
  "setup": {
    "initial_state": {
      "position": { "local": { "altitude": 2 } },
      // 30 m/s as it leaves its launch rail, 80 degrees above the horizon, towards the north
      "velocity": { "launch": { "speed": 30, "azimuth": 0,
                                "elevation": { "value": 80, "unit": "deg" } } }
    },
    "vehicle": {
      "mass": { "initial": 25, "rate": "-thrust.mass_flow" },  // kg, less what the motor burns
      "reference_area": 0.0177                                 // m^2, for the drag coefficient
    },
    "models": {
      "gravity": { "type": "constant" },
      "atmosphere": { "type": "us1976" },
      "thrust": {
        "type": "thrust",
        "specific_impulse": 230,
        // 600 N for 2.9 s, then nothing: a table of the time since the phase began
        "reference_force": { "table": { "axes": [[0, 2.9, 3]], "values": [600, 600, 0] },
                             "inputs": ["phase.time"], "out_of_range": "clamp" }
      },
      "drag": { "type": "drag_only", "cd": 0.45 }
    },
    "record": {
      "flight": { "variables": ["time", "geo.altitude", "geo.speed", "aero.mach", "vehicle.mass"],
                  "every": 0.1, "file": "flight.json" }
    },
    "stop": "geo.altitude < 0"
  }
}
```

| Part | What it says | Read more |
|---|---|---|
| `format_version` | The version of the format: 1 | |
| `run` | The world: the `central_body`, and an `epoch` (a date such as `"2027-06-01T12:00:00Z"`) when the Sun, the Moon or the precise orientation of the Earth matter | `flukt docs orbits`, `flukt docs frames_and_time` |
| `setup.initial_state` | Where the flight starts and how it moves then: `position`, `velocity`, `attitude`, `angular_velocity`. Over the round Earth the position is required; the others default to rest relative to the ground, level and pointing north | User guide, section 7 |
| `setup.vehicle` | The mass; the reference area and length of the aerodynamic coefficients; for 6-DOF the centre of mass and the inertia. Or the vehicle as parts that are added up | User guide, section 5 |
| `setup.models` | Gravity, the atmosphere, the wind, and every force and moment: thrust, aerodynamics, parachutes, landing gear. Each has a name you choose and a `type` | `flukt reference <type>` |
| `setup.motion` | `"3dof"` (the default: the body points by a rule, along its velocity unless told otherwise), `"6dof"` (it turns under the moments), `"rail"` or `"held"` | User guide, section 9 |
| `setup.record` | Recorders: the variables, how often, the file | `flukt docs results` |
| `setup.stop` | What ends the run; in a list, the first that becomes true | |
| `phases` | Optional: the parts of the flight (rail, burn, coast, descent), each changing only what it names | User guide, section 8 |

A larger flight adds `events` (moments to notice and act on), `controllers` (an autopilot, sensors), `trim`, a vehicle file that describes the vehicle apart from the flight (`flukt docs vehicles`), or a `monte_carlo` study.

## Choosing

- **The central body.** `"flat_earth"` for short flights near one place, where the Earth's curve and rotation do not matter: a small rocket, a drone, a landing. `"earth"` (WGS-84, turning) for anything that flies far, high or long, and for orbits; `"moon"`, `"mars"` and others for flights there (`flukt docs orbits`).
- **3-DOF or 6-DOF.** 3-DOF when only the path matters and the vehicle can be taken to point where it should: performance, range, quick studies. A 3-DOF body points along its velocity relative to the air (or by another rule), and while it is at rest along the launch direction: that of the launch velocity or attitude, straight up if neither is given. 6-DOF when the attitude matters: weathercocking, oscillations, control; it needs the centre of mass, the inertia and aerodynamic moments, and takes more steps.
- **Gravity.** `constant` over the flat Earth; `j2` over the round Earth in the atmosphere; `harmonics` with a gravity field, and the Sun and the Moon as `third_body`, for orbits that must be precise.
- **The atmosphere.** `us1976` (the US Standard Atmosphere, to 1000 km, also for days warmer or colder than standard) for most flights; `nrlmsise00` for drag in low orbits.
- **Aerodynamics.** `drag_only` for a drag coefficient; `axisymmetric` for rockets and other bodies of revolution in 6-DOF; `coefficients` for aircraft (`flukt docs aircraft`).
- **The integrator.** The defaults suit flight in the atmosphere. For orbits, `"integrator": {"method": "dop853", "rtol": 1e-10}`, with absolute tolerances on positions (user guide, section 10).

## Numbers, units, expressions and tables

- **Units.** Inside Flukt everything is in SI units and angles are in radians. A number may carry its unit, and Flukt converts it: `{"value": 80, "unit": "deg"}`, `{"value": 35000, "unit": "ft"}`, `{"value": 250, "unit": "kt"}`. Write the unit whenever the number is not in SI units and radians; `flukt reference units` lists the symbols.
- **Expressions.** Wherever a number goes, a text is an expression of variables: `"0.3 + 0.1 * aero.mach^2"`, `"if(phase.time < 3, 600, 0)"`. An `if`, `min` or `max` has a corner that the integrator does not see; a table of `time` or `phase.time` has corners that it stops at.
- **Tables.** A CSV file (one input: two columns; two inputs: a grid), a JSON file, or inline as in the example above, with the variables they depend on as `"inputs"`. Outside its range a table is an error unless `"out_of_range"` says `"clamp"` (hold the last value) or `"linear"`.
- **Files.** File names are relative to the folder of the configuration file. Keep a configuration and its data files together.
- **Values to vary.** A stored variable (`"variables": {"launch_elevation": {"initial": 1.4}}`) can start from other values in a Monte Carlo study, a batch from Python or an optimiser, without changing the file.

## Easy mistakes, and what Flukt says

| Mistake | What you see | What to do |
|---|---|---|
| An angle in degrees written as a plain number: `"elevation": 80` | Warning `angle_in_degrees` if it is more than a full turn. A smaller one, such as `"azimuth": 5`, cannot be told from radians | Write the unit: `{"value": 80, "unit": "deg"}` |
| A start where the stop condition already holds, such as on the ground with `"geo.altitude < 0"` and nothing to lift the vehicle | Warning `ended_at_start` | Check the initial position and speed, and the sign of the condition |
| Aerodynamics without an atmosphere | Error: the aero.* variables need an atmosphere model | Add `"atmosphere": {"type": "us1976"}` |
| A table's input beyond its range | The run fails: outside the table | Extend the table, or `"out_of_range": "clamp"` where holding the last value is right, such as a motor after burnout |
| Nothing ends the run | `flukt check`: a note; `flukt run`: an error | Add `"stop"`, or `"until"` to the last phase |
| A thrust that never acts, a mass that never falls, a model switched off | Warning `unchanged_values` for recorded values that should have changed | Check the model and the inputs of its tables |
| Nothing recorded | Warning `nothing_recorded`; the summary has only the values at the end | Add a recorder |
| A direction in the wrong frame | A plausible flight, but the wrong one | Body axes: x forward, y right, z down. North-east-down: `geo.velocity_ned.z` is positive while descending. Positions on the vehicle are measured from a point you choose, often the nose tip, so most are negative. `flukt docs conventions` |
| A gravity, atmosphere, wind or magnetic model named otherwise | Error | Name them `gravity`, `atmosphere`, `wind` and `magnetic` |
| Made-up numbers presented as data | Nothing: Flukt cannot know | Say which numbers are assumed, and where the others come from |

## Warnings

A warning stops nothing: it marks something that is allowed but rarely meant. `flukt check` reports those it can see in the configuration; `flukt run` also those that the flight shows.

| Code | What it means |
|---|---|
| `angle_in_degrees` | An angle given as a plain number (or an expression of numbers) is more than a full turn, so it was almost certainly meant in degrees |
| `ended_at_start` | The run ended as it began: its stop condition, or a phase's `until`, already held at the start |
| `unchanged_values` | Recorded values that should change in a flight never did: integrated values such as the mass, and values the simulation computes, unless they stay at zero (a force that never acts, such as a tail skid's on a good landing). Values the configuration sets, such as a trimmed control, are not counted |
| `nothing_recorded` | The configuration has no recorder, so nothing of the flight is kept. A configuration made for a Monte Carlo study, whose table is its record, is not warned of by `flukt check` |
| `outside_envelope` | The flight left the envelope of its vehicle file, where the vehicle's data may not hold (`flukt docs vehicles`) |

## For programs

With `--json`, a command writes one JSON document to the standard output and nothing else:

- `flukt check --json`: `"ok"`, `"kind"` (`"configuration"`, `"group"` or `"vehicle"`), the phases, the numbers of variables and integrated values, `"can_end"`, the vehicle and the Monte Carlo study if there are any, and `"warnings"`; with `--variables`, `"variable_list"`.
- `flukt run --json`: `"ok"`, `"status"` (`"finished"` or `"failed"`), `"message"` (why it ended), `"start_time"`, `"time"`, `"phase"`, `"events"`, `"statistics"`, `"end_values"`, `"recorders"` (for each recorder its `"rows"`, its column `"names"` in order, and for each column `"unit"`, `"first"`, `"last"`, `"min"`, `"max"`, `"min_time"`, `"max_time"` and `"nan_count"`), `"warnings"` and the `"files"` written. A group has its `"members"`, each with the same.
- `flukt monte-carlo --json`: the numbers of runs, finished and failed, the first failures, and for each column of the table its `"mean"`, `"sd"`, `"min"`, `"p5"`, `"p50"`, `"p95"` and `"max"`.
- `flukt reference <name> --json`, `flukt docs [<topic>] --json` and `flukt examples [<name>] --json` give the same as their text, as data.
- Every warning is `{"code", "where", "message"}`.
- A problem is `{"ok": false, "error": {"kind", "message", ...}}`. A configuration error has the `"where"` and, for a misspelling, the `"suggestion"`: `{"kind": "configuration", "where": "phase 'main': models.gravity.type", "message": "unknown model type 'constnt'. Did you mean 'constant'? ...", "suggestion": "constant"}`.

The exit code is 0 when all went well, 1 for an error in the configuration (or a name the reference does not know), 2 when the run failed, and 64 for a mistake in the command line.

From Python, `sim.summary()` gives the summary that `flukt run --json` writes, `sim.warnings()` the warnings, and a configuration error raises `flukt.ConfigError`.

For a configuration that someone else wrote, `--confine <folder>` keeps every file it reads or writes inside the folder, and Lua away from files and programs. The MCP server `flukt-mcp` gives an agent these commands as tools, confined to one folder (`flukt docs agents`).

### Working for someone else

An AI agent, or anyone setting up a flight for another person, should:

- ask for the numbers that decide the result (masses, thrust, drag, where and when), and say which numbers it had to assume;
- start from an example and keep the configuration and its data files in one folder;
- not call a configuration done until `flukt check` says OK without warnings it cannot explain, and the run's summary agrees with a rough estimate;
- report the files, the assumptions, the main results from the summary, and any warning left with the reason it can stay.

## Where to read more

`flukt docs` lists every page. The ones to read next: `user_guide` (everything, in order), `reference` (every variable, model type and controller type; `flukt reference <name>` looks one up), `conventions` (frames, rotations, signs), `units`, `vehicles` (vehicle files), `results` (the files of results) and `simplifications` (what the models leave out).

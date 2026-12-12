# The format before 1.0: a review

Design note, December 2026. **Status: A1 to A6 and B1 to B5 done for Flukt 0.4.0, at the user's decision; D is the promise proposed for 1.0.** Version 1.0 will promise that what works in 1.0 keeps working in every 1.x. This note goes through everything that promise would cover, looking for what would be awkward to keep for all of 1.x, and proposes what to change first. Changes that break files are cheap now and expensive after 1.0; additions can come at any time.

## What was reviewed

- Configuration files: every key of `schema/flukt.schema.json` (about 1,400 paths), with `setup`, the phases, the initial state, the integrator, events, recorders, tables, variables and the Monte Carlo study.
- Vehicle files and group files, with sites, sensors and links (`schema/flukt-vehicle.schema.json`, `schema/flukt-group.schema.json`).
- Every model and controller type: the names of its parameters, options and outputs (`reference.md`).
- The built-in variables and the names a configuration may use.
- The files Flukt writes: results, the resolved configuration, release records, sensitivities, linear models and snapshots.
- The command line.

Each was compared with the others for the same idea written the same way, names that say what they mean, and room for what 1.x may add.

## Summary

The format holds together well. The same words mean the same things almost everywhere. Positions are `position`, forces in the integration frame `force` and in the body frame `force_body`, and standard deviations of white noise `noise`. Tables, expressions, units and the `{"initial", "rate"}` form work the same in every place that takes a number. `format_version` is in every file a person writes and in the results. Unknown keys are errors.

The review found six things worth changing before 1.0 (A), five additions that break nothing (B), and a list of oddities considered and kept (C). Section D lists what 1.0 would then promise.

## A. Changes that break files, proposed before 1.0

**A1. Three of the files Flukt writes have no version.** Results files carry `format_version`, `software` and `provenance`, and the resolved configuration carries `format_version` and `provenance`. Three files carry neither:
- `<name>.releases.json` is a bare list of records;
- `<name>.sensitivities.json` and `<name>.linear.json` are objects without them.

A reader cannot tell which version wrote them, or from what. Proposed: give each `format_version`, `software` and `provenance`, with the releases under `"releases"`. `sim.releases` in Python, `flukt_releases` in C and `sim.releases()` in JavaScript keep returning the list. Only programs that read the files directly change.

**A2. Two names for the direction a wind blows from.** The `horizontal` wind model calls it `from_direction`; the `turbulence` model calls the direction of its mean wind `wind_from`. They mean the same, clockwise from north. Proposed: `from_direction` in both.

**A3. The radar's noise is named as the other sensors' biases are.** A group's radar takes `range_sd`, `azimuth_sd`, `elevation_sd` and `range_rate_sd` for the standard deviations of its white noise. A configuration's sensors call white noise `noise` (`noise`, `position_noise`, `velocity_noise`). There, `_sd` is the spread of a bias drawn once per run (`bias_sd`, `accel_bias_sd`) or of a correlated error (`position_error_sd`). Proposed: `range_noise`, `azimuth_noise`, `elevation_noise` and `range_rate_noise`.

**A4. Assignments go by three names.** An event assigns stored variables with `set` and a phase with `at_start`; a group member that joins on a condition starts its stored variables from `values`. `at_start` says when it acts, which `set` leaves to the event; `values` does what `set` does, at the moment a condition becomes true. Proposed: `set` in `joins`.

**A5. `buoyancy.center`.** It is the only point on a vehicle called `center`. The others are:
- `position`: thrust, parachutes, landing gear, parts, rotors and sensors;
- `reference_point`: aerodynamics and added mass;
- `pivot`: plates.

`center` beside `center_of_mass` reads as if it were the same kind of thing. Proposed: `center_of_buoyancy`.

**A6. Room for new built-in names.** Built-in variables, and the outputs of the world's models, are in 16 reserved groups: `time`, `phase`, `state`, `motion`, `geo`, `frame`, `aero`, `body`, `launch`, `vehicle`, `gravity`, `atmosphere`, `wind`, `orbit`, `inertial` and `random`. A configuration cannot define a variable in them, nor give a model or controller one of these names. Any other name is free: a configuration may define `range.max` or `sun.x` today.

So in 1.x Flukt can add built-in variables to these groups safely. A new group, such as `terrain.` or `sun.`, could clash with a variable or model of someone's configuration. The `magnetic` field model must be named `magnetic` but is not reserved.

Proposed:
- reserve `magnetic`;
- reserve one prefix for groups to come, `flukt.`;
- state the rule in `reference.md`: 1.x adds built-in variables only to the reserved groups.

The alternative is to reserve likely names now (`terrain`, `sun`, `moon`, `earth`, `group`). That guesses at the future and takes names from users today.

## B. Additions that break nothing

These can come at any time. They are listed because 1.0 is when people will start to rely on the format, and the first four fill gaps a user meets early.

**B1. Attitudes as inertial quaternions.** The initial attitude takes a quaternion only relative to north-east-down. A spacecraft's attitude usually comes as a quaternion relative to the inertial frame, from a star tracker or an attitude file. Euler angles relative to the inertial and orbit frames have their own forms (`inertial`, `lvlh`, with `sequence`), but `euler` (north-east-down) has no `sequence`. Proposed: `{"quaternion": [...], "frame": "inertial"}` (also `lvlh`; `ned` the default), and `sequence` for `euler`.

**B2. Rates relative to the orbit frame.** `angular_velocity` takes `earth`, `ned` and `inertial`; a spacecraft holding its attitude in the orbit frame needs `lvlh`. Proposed: an `lvlh` form.

**B3. Events that stop the run.** A group's events have `"stop": true` and a `message`. A configuration's events can only set variables or call Lua, and a stop needs a separate `stop` condition. Proposed: `stop` and `message` for a configuration's events too.

**B4. A kind for configurations.** Vehicle and group files say `"kind": "vehicle"` or `"group"`; a configuration is recognised by having neither. Tools that open any of the three, such as Rigg and WebFlukt, must guess. Proposed: accept `"kind": "configuration"`, optional.

**B5. Help for each command.** `flukt --help` lists the commands. But `flukt run --help` (and `check`, `resolve`, `monte-carlo`, `linearize`, `fmu`) reads `--help` as a file name, and `flukt examples --help` calls it an unknown option. Proposed: `--help` and `-h` on every command, printing that command's part of the usage. This is a fix more than an addition. `flukt schema --help` was fixed in milestone 27.

## C. Considered and kept

- **`launch` twice in the initial state.** In `velocity` and `attitude`, a form given as for a launch (azimuth and elevation). On its own, the launch point and azimuth of the `launch.*` variables. Both are about the launch, and the second sets the variables of that name.
- **`vehicle` twice in a configuration.** At the top, the vehicle file; under `setup`, the mass properties, whose variables are `vehicle.mass` and the others. Renaming either would touch every configuration for little gain.
- **`earth_orientation` beside `orientation`.** For the Earth both work. The Earth's takes its own data (the IERS's), and the name is the familiar one.
- **`phases` as a list or as an object.** A list is the flight's phases; with a vehicle file, an object of changes to the profile's phases by name. The two cannot be confused, and each reads naturally.
- **American spelling in keys** (`center_of_mass`, `license`), British in the prose. Keys follow the code and the usage of other tools.
- **Two ways to scale a table.** `input_scale` and `value_scale` beside `input_units` and `unit`: scales serve factors that are not units, as DAVE-ML models have.
- **`wind_speed_20ft`** in the turbulence model: the quantity MIL-F-8785C defines (the wind at 20 ft), in m/s like every speed.
- **Pure numbers** are written `""` or `"1"`. Results write `""`; `vehicles.md` says `1` in an example, which the text should match.
- **Coefficients in lower case** (`ca`, `cn`, `cmq`, `clp`), as written in aerodynamics.

## D. What 1.0 would promise

With A done, the promise could read:

1. **Files.** `format_version` stays 1. Every 1.x accepts every file that 1.0 accepts and reads it the same way. A file that uses a key added in 1.y needs 1.y or later, since Flukt rejects keys it does not know.
2. **Names.** Built-in variables, model and controller types, and their parameters, options and outputs keep their names and meanings. New ones may come, in the reserved groups (A6).
3. **Defaults** stay as they are. The integrator's method and tolerances, the starting attitude (straight up), the 3-DOF attitude rule (along the air velocity), the Earth's orientation (`frozen` with an epoch, `simple` without), `out_of_range` (`error`), and every parameter's default in `reference.md`.
4. **Files Flukt writes** keep their keys and meanings. New keys may appear, so readers should ignore keys they do not know.
5. **Results** may change when a model is corrected or made more accurate. Each such change is in `CHANGELOG.md` with its size.
6. **Not covered:**
   - snapshots, which only the version that wrote them restores;
   - the program's text output (`--json` is covered);
   - the wording of messages and warnings;
   - the C++ interface, which `cpp.md` says may change between minor versions (to be decided separately).

A change that would break this waits for 2.0 and `format_version` 2. Flukt 2.0 would then read format 1 or convert it.

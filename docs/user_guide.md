# User guide

This guide takes you from installing Flukt to setting up flights of your own. It explains how a configuration is built, how phases, motion types and integrators work, and how to choose between them. The other pages go deeper into single subjects; they are listed at the end.

Flukt simulates one rigid body in flight: a rocket, an aircraft, a satellite or a probe. You describe the vehicle, the forces on it and the course of the flight in a configuration file (JSON, with comments allowed); Flukt integrates the equations of motion and records what you ask for. Everything is in SI units, and angles are in radians. Several vehicles flown together, such as a supply craft and a station, are a group of such simulations, described in a group file (`groups.md`), and may observe each other through sensors (`sensing.md`).

## 1. Installing

### The Python package and the command-line program

With Python 3.10 or newer, best in a virtual environment of your own:

```sh
python -m venv .venv
.venv\Scripts\activate           # Windows; on Linux and macOS: source .venv/bin/activate
pip install flukt
```

This installs the Python package `flukt` and the command-line program `flukt`, from ready-built wheels for Windows, Linux and macOS (Apple silicon, macOS 13.3 or newer). Check both:

```sh
flukt version
python -c "import flukt; print(flukt.__version__, flukt.has_erfa, flukt.has_lua)"
```

The last line should print the version and `True True`: ERFA (precise Earth orientation, the Sun, the Moon and the planets) and Lua are built in.

### The MATLAB toolbox

For MATLAB R2022b or later (R2023b on macOS), the GitHub Releases from 0.5.0 on carry the toolbox `flukt-<version>.mltbx`, one file for Windows, Linux and macOS. Open it in MATLAB, or `matlab.addons.install("flukt-<version>.mltbx")`, and check it with `flukt.info()`. It needs no Python and works in MATLAB Online too; `flukt.run("rocket.jsonc")` there does what `flukt run rocket.jsonc` does here. `matlab.md` describes it.

### From the source code

Where no wheel fits your platform, or for the newest code, pip builds Flukt from its source. You need a C++20 compiler: Visual Studio 2022 on Windows (the "Desktop development with C++" workload), GCC 11 or Clang 14 or newer on Linux, the command-line tools of Xcode 16 or newer on macOS. CMake 3.25 or newer is needed too; pip fetches it if it is missing. In the folder of the source code (`git clone https://github.com/cstausland/flukt.git`):

```sh
pip install .
```

The build takes a few minutes.

### Building the C++ library

To use Flukt from C++, or to work on it, build it with CMake; see "Building" in the README. The command-line program is then `build/<preset>/apps/flukt`, and the Python package can be built along with it.

### In the browser

`build/emscripten/web/flukt-demo.html` (made by the Emscripten build, see `c_and_javascript.md`) is a single page that runs Flukt in the browser, with ten of the examples. Nothing needs to be installed to use it.

## 2. A first flight

Copy the examples, with their data, into a folder of your own:

```sh
flukt examples --copy my_examples
cd my_examples
```

Run the simplest one, a small rocket over a flat Earth:

```sh
flukt run flat_earth_rocket.jsonc --out results
```

Flukt prints what happened (the phases, events and the end of the run) and writes two files into `results`: `flat_earth_rocket.json`, the recorded flight, one row every 0.1 s, and `flat_earth_rocket.resolved.json`, the configuration as Flukt understood it. The results file holds the columns with their units, the software version and what the results were computed from (Tracing results, below). A recorder can write CSV, Parquet or MATLAB's MAT format instead (`results.md`).

The same from Python, with the results as NumPy arrays:

```python
import flukt
sim = flukt.Simulation.from_file("flat_earth_rocket.jsonc")
sim.run()
r = sim.results("trajectory")
print(f"apogee {r['geo.altitude'].max():.0f} m, landed after {sim.time:.1f} s")
```

`plot_trajectory.py` in the examples plots this flight (it needs Matplotlib: `pip install matplotlib`). `examples/README.md` lists all the examples and what each one shows.

Now open `flat_earth_rocket.jsonc` in an editor. It is short, and the next sections explain each part.

## 3. How a configuration is built

```jsonc
{
  "format_version": 1,                       // required
  "kind": "configuration",                   // optional; vehicle and group files say theirs
  "description": "Small rocket over a flat Earth",
  "include": ["common/settings.jsonc"],      // other files merged in first (optional)
  "vehicle": "vehicles/rocket/vehicle.jsonc", // a vehicle file to fly (optional, vehicles.md)
  "run": { ... },                            // the world: central body, frame, epoch
  "setup": { ... },                          // the flight's settings at the start
  "phases": [ ... ],                         // the course of the flight (optional)
  "monte_carlo": { ... },                    // a study over many runs (optional)
  "extensions": { ... }                      // data for other tools, which Flukt skips (optional)
}
```

- **`run`** sets what stays the same through the flight: the central body (`"flat_earth"`, `"earth"`, `"moon"` and others, see `orbits.md`), the integration frame (`"earth_inertial"` or `"earth_fixed"`; `"moon_inertial"` and so on for other bodies), the `epoch` (a date such as `"2027-06-01T12:00:00Z"`, needed for the Sun, the Moon and precise Earth orientation; see `frames_and_time.md`), the `seed` of the random numbers (turbulence and sensors; `turbulence.md`, `sensors.md`), `sensitivities` to carry along each run (`analysis.md`) and Lua scripts (`lua.md`).
- **`setup`** holds everything a phase can change: `variables`, `vehicle`, `models`, `initial_state`, `motion`, `integrator`, `events`, `controllers`, `record`, `stop` and `trim`.
- **`phases`** is a list of phases, each with the settings it changes. Without phases, the flight is one phase with the settings of `setup`.
- **`vehicle`** names a vehicle file: one flying object described apart from the scenarios that fly it, with its parameters, inputs and ready-made profiles of phases. A configuration can hold everything itself instead; `vehicles.md` explains vehicle files.

Flukt checks every name: a misspelt key, an unknown variable or a missing parameter is an error that names the place in the file and, where it can, suggests what you meant. `flukt check file.jsonc` sets a configuration up and reports any problem without running it.

`flukt resolve file.jsonc --phase flight` prints the settings a phase ends up with, after inheritance and includes; this is the quickest way to see what a phase really does.

## 4. Variables and expressions

Everything Flukt computes is a variable with a name: `time`, `geo.altitude`, `aero.mach`, `vehicle.mass`, `thrust.force`. Models add their outputs under their own name (a model named `thrust` writes `thrust.force`, `thrust.mass_flow`, and so on). `reference.md` lists all built-in variables and the outputs of each model type; `flukt reference` prints the same list.

Wherever a configuration expects a number, it also accepts an expression of variables:

```jsonc
"cd": "0.3 + 0.1 * aero.mach^2",
"reference_force": "if(time < 3.5, 2000, 0)",
"elevation": "80 * pi / 180"
```

Numbers are in SI units and radians, the units of the variables they set, unless they say otherwise: `"elevation": {"value": 80, "unit": "deg"}`, `"altitude": {"value": 10013, "unit": "ft"}`. Flukt converts them, and refuses a unit that measures something else. A recorder can record in other units too. `units.md` says where units may be given and how they are written.

Expressions have `+ - * / ^`, comparisons (`< <= > >= == !=`), `&&` (or `and`), `||` (or `or`), `!`, the constant `pi`, and the functions `sin cos tan asin acos atan atan2 sinh cosh tanh exp log log10 sqrt abs floor ceil sign min max hypot pow mod clamp` and `if(condition, a, b)`. A component of a vector is written with `.x`, `.y` or `.z`: `aero.velocity_body.x`.

You add variables of your own under `variables`, in any of these forms:

| Form | Example | What it is |
|---|---|---|
| A number | `"dry_mass": 18.5` | A constant |
| An expression | `"propellant": "vehicle.mass - dry_mass"` | Defined: always computed from the expression |
| A table | `{"table": "cd.csv", "inputs": ["aero.mach"], "out_of_range": "clamp"}` | Defined: interpolated linearly in each input |
| Stored | `{"initial": 0.0}` | Keeps its value until something assigns a new one (an event, a phase start, a controller, Python) |
| Integrated | `{"initial": 0.0, "rate": "aero.dynamic_pressure"}` | A state: integrated with the motion |
| Lua or a callback | `{"lua": "drag_coefficient"}` | Computed by a Lua function (`lua.md`) or by your C++ or Python code (`guidance_and_control.md`) |

A variable's name may have dots (`range.max`), but not begin with the name of a model or controller, or with one of the reserved groups of the built-in variables: `time`, `geo`, `aero`, `magnetic` and the others that `reference.md` lists, and `flukt`, kept for groups to come. Every 1.x version of Flukt adds built-in variables only to these groups, so a name outside them stays yours.

Tables are CSV files (one input: two columns; two inputs: a grid), JSON files, or inline `{"axes": [[...]], "values": [...]}`. `"out_of_range"` says what happens outside the table: `"error"` (the default), `"clamp"` or `"linear"`. When a table's input is `time` or `phase.time`, the integrator stops exactly at its corners.

Stored variables are the way to vary a run without changing the file: a Monte Carlo study, a batch from Python (`Model.simulation({"launch_elevation": 1.3})`) or an optimiser starts each run from other values of them. The initial state may use numbers, expressions of constants and stored variables, but not defined variables, which are not known before the flight starts.

## 5. The vehicle

```jsonc
"vehicle": {
  "mass": { "initial": 25.0, "rate": "-thrust.mass_flow" },  // or a number, or an expression
  "reference_area": 0.0177,                 // for aerodynamic coefficients, m^2
  "reference_length": 0.15,                 // m
  "center_of_mass": ["-1.0 - 0.02 * (vehicle.mass - 25.0)", 0, 0],
  "inertia": [0.06, 6.0, 6.0]               // roll, pitch, yaw; or nine elements
}
```

Positions on the vehicle (the centre of mass, the centres of pressure, where a thrust acts) are in the body frame: x forward along the vehicle, y to the right, z down, measured from a reference point of your choice, often the nose tip. The inertia is about the centre of mass; give the three principal moments, or the nine elements of the tensor row by row. Any of these may change during the flight as an expression, usually of `vehicle.mass`. `conventions.md` gives all the frames and angles.

### Parts

Instead of the mass, the centre of mass and the inertia, the vehicle can be given as parts. Flukt then adds them up, with the parallel-axis terms, as the propellant is used:

```jsonc
"vehicle": {
  "reference_area": 0.0177,
  "reference_length": 0.15,
  "parts": {
    // A part of fixed mass: its centre of mass, and its inertia about it.
    "structure": { "mass": 21.9, "center_of_mass": [-0.93, 0, 0], "inertia": [0.05, 5.6, 5.6] },
    // A propellant grain that burns from its bore outwards.
    "grain": { "shape": "hollow_cylinder", "radius": 0.05, "length": 0.5, "density": 1750,
               "position": [-1.5, 0, 0], "mass": { "initial": 3.1, "rate": "-thrust.mass_flow" } }
  }
}
```

Every part has a `mass`: a number, an expression, or `{"initial", "rate"}` for propellant that is used up. A part without a `shape` gives its `center_of_mass` and its `inertia` about it (zero for a point mass), as numbers or expressions. A part with a shape computes them from its mass:

| Shape | Settings | As its mass falls |
|---|---|---|
| `cylinder` | `radius`, `length`, `position` (its centre) | The density falls; the size stays |
| `hollow_cylinder` | outer `radius`, `length`, `density`, `position` (its centre) | The bore widens: a grain burning from the inside, with its ends inhibited |
| `tank` | `radius`, `density`, `position` (the centre of the end the liquid settles at) | The liquid level falls towards that end |

Shapes lie along the body x axis, or along `"axis"` (for the tank: from the end its liquid settles at towards the other end). Each part's mass, centre of mass and inertia are variables (`vehicle.grain.mass`, `vehicle.grain.inertia`), and so is the rate of its mass (`vehicle.grain.mass_rate`). With parts, `vehicle.mass`, `vehicle.center_of_mass` and `vehicle.inertia` are computed and cannot be given or assigned.

A phase drops a part by removing it: `"vehicle": { "parts": { "booster": null } }` separates a stage, and the mass, the centre of mass and the inertia change at once.

### Rotors

Parts that spin relative to the vehicle, such as propellers, turbines and reaction wheels, are listed under `"rotors"` with their spin axis, their moment of inertia about it and their speed. Their angular momentum enters the rotational equations of motion (`vehicle_physics.md`):

```jsonc
"rotors": { "propeller": { "axis": [1, 0, 0], "inertia": 1.6, "speed": 250 } }
```

## 6. Models

Models produce forces, moments and other quantities. Each has a name you choose and a `type`:

```jsonc
"models": {
  "gravity":    { "type": "j2" },
  "atmosphere": { "type": "us1976" },
  "wind":       { "type": "horizontal", "speed": 5.0, "from_direction": 0.0 },
  "thrust":     { "type": "thrust", "reference_force": { "table": "motor.csv", "inputs": ["time"],
                  "out_of_range": "clamp" }, "specific_impulse": 230.0 },
  "aerodynamics": { "type": "axisymmetric", "ca": 0.4, "cn": "12 * sin(aero.alpha_total)",
                    "reference_point": [-1.4, 0, 0], "cmq": -150 }
}
```

The types cover gravity (constant, point mass, J2, spherical harmonics, third bodies), atmospheres (US 1976 up to 1000 km, also for days warmer or colder than the standard; NRLMSISE-00 for orbits; exponential; custom tables), wind, turbulence (Dryden and von Kármán, MIL-F-8785C) and discrete gusts (`turbulence.md`), thrust, aerodynamics (drag only, axisymmetric bodies, coefficient sets for any shape), forces and moments given by expressions, radiation pressure, the tides of the Earth (solid, ocean and pole tides), gravity-gradient torque, actuators, buoyancy, the added mass of the fluid a body sets moving, landing gear that touches the ground, propellers and parachutes that open in stages (`vehicle_physics.md`), and for spacecraft the Earth's magnetic field (IGRF-14, WMM2025) with the torque on magnetorquers, reaction wheels, sunlight, flat plates pushed by sunlight, the Earth's albedo and infrared and the thin air, objects from TLEs propagated by SGP4, the atmosphere of Mars and the heating of an entering vehicle's nose (`spacecraft.md`). The `axisymmetric` model includes the Magnus force and moment of a spinning body (`cyp`, `cnp`). The height of the ground, `run.terrain`, is a table or a constant that every model can use (`vehicle_physics.md`). `reference.md` lists every type with its parameters, defaults and outputs. Every parameter can be a number, an expression or a table, so a model's inputs can depend on anything in the flight.

The `force` and `moment` types take components in a frame you choose, written as expressions: with them you can add any force the built-in types lack. The RocketPy comparison (`tests/data/rocketpy/rocketpy_rocket.jsonc`) builds a rocket's aerodynamics surface by surface this way.

A model can be switched off with `"active": false`, and on again in a later phase.

A force may depend on the accelerations, through the rates of the air data (`aero.alpha_rate` and the others) or the accelerations themselves: Flukt then solves the forces and the accelerations together (`vehicle_physics.md`).

## 7. The initial state

```jsonc
"initial_state": {
  "position": { "geodetic": { "latitude": 1.07, "longitude": 0.27, "altitude": 10.0 } },
  "velocity": { "launch": { "speed": 30.0, "azimuth": 0.0, "elevation": 1.4 } },
  "attitude": { "launch": { "azimuth": 0.0, "elevation": 1.4 } },
  "angular_velocity": { "earth": [0, 0, 0] }
}
```

| Item | Forms |
|---|---|
| `position` | `geodetic` (latitude, longitude, altitude above the ellipsoid); `local` (north, east, altitude, on the flat Earth); `cartesian` with `"frame"`: `"integration"` (the default), `"inertial"` or `"j2000"` |
| `velocity` | `launch` (speed, azimuth clockwise from north, elevation above the horizon); `ned` (north, east and down, relative to the ground); `cartesian` with `"frame"` as above |
| `attitude` | `launch` (azimuth and elevation of the body x axis); `euler` (yaw, pitch, roll relative to north-east-down); `lvlh` or `inertial` (Euler angles relative to the local orbit frame or the inertial frame); each Euler form with `"sequence"`: `"321"` (the default) or `"123"`; `quaternion` ([w, x, y, z] relative to north-east-down, the quaternion of the Euler angles), with `"frame": "inertial"` or `"lvlh"` relative to another frame |
| `angular_velocity` | `earth` (body rates relative to the central body, the default zero), `ned` (relative to the local north-east-down frame, which turns as the vehicle moves), `lvlh` (relative to the local orbit frame, which turns with the orbit) or `inertial` |
| `launch` | The launch point (`position`, in the forms above) and the direction downrange (`azimuth`, clockwise from north) that the `launch.*` variables are measured from; by default the starting position and the azimuth of the starting attitude |

Over the round Earth the position is required; over the flat Earth it defaults to the origin. The other items default to rest relative to the ground, pointing straight up, without rotation relative to the ground. Orbits are given as inertial positions and velocities (`examples/satellite_orbit.jsonc`).

**Distances from the launch point.** `launch.slant_range` is the straight distance from the launch point to the vehicle. `launch.ground_range` is the distance along the ground: from the launch point to the point under the vehicle, along the shortest path on the central body's ellipsoid (a geodesic, computed with GeographicLib to the rounding of the numbers). `launch.downrange` and `launch.crossrange` split it along and across the line that leaves the launch point at `launch.azimuth`, also a geodesic: downrange to the point of the line nearest the vehicle, negative behind the launch point, and crossrange from the line, positive to its right. Over a flat Earth they are distances in the horizontal plane. The usual plot of a flight path is `geo.altitude` against `launch.downrange`.

The azimuth is that of the starting attitude: the launch azimuth of a rocket (also of a vertical launch) or the heading of an aircraft, as given in the `launch` and `euler` forms (with the default sequence); for the other forms, the horizontal direction of the body's x axis. A body that starts pointing straight up, as a balloon does when no attitude is given, measures from north: downrange is then the distance north and crossrange the distance east. `"launch": {"azimuth": ...}` in the initial state measures along another direction, such as a runway's or the wind's, and `"launch": {"position": ...}` from another point; `at_start` can also set `launch.azimuth`. A body released from a vehicle keeps the vehicle's launch point and azimuth (`vehicles.md`), so a stage's impact is measured from the pad. For an orbit these distances mean little beyond its first part, as the Earth turns under the orbit and the ground range shrinks again beyond half the globe; `geo.latitude` and `geo.longitude` give the ground track.

## 8. Phases

A flight usually has parts that work differently: a rocket on its rail, under thrust, coasting, under a parachute. Each is a phase:

```jsonc
"phases": [
  { "name": "rail", "motion": "rail", "until": "launch.slant_range >= 5" },
  { "name": "boost", "motion": "6dof", "until": "time >= 3.6" },
  { "name": "coast",
    "models": { "thrust": { "active": false }, "drag": { "cd": "cd_power_off" } },
    "until": "geo.velocity_ned.z > 0" },
  { "name": "descent",
    "at_start": { "vehicle.mass": "vehicle.mass - 3" },
    "motion": "3dof" }
]
```

**Inheritance.** The first phase starts from `setup`; each later phase starts from the phase before it and changes only what it names. `"based_on": "setup"` (or the name of another phase) starts from somewhere else instead. Changes merge into what is inherited: `"drag": { "cd": "cd_power_off" }` changes only the drag coefficient. To remove something in a phase, set it to `null`: `"models": { "parachute": null }`. To replace a model with one of another type, remove it and add the new one under another name.

**What a phase can change:** `variables` (a new definition of a defined variable), `vehicle`, `models`, `motion`, `integrator`, `events`, `controllers`, `record` and `lua_after_step`. The initial state belongs to the start of the flight; a phase changes the state through `at_start`.

**`at_start`** assigns values once as the phase begins: `"at_start": { "vehicle.mass": "vehicle.mass - 3", "burn_start": "time" }`. The right-hand sides are evaluated before any assignment. Stored variables and the state (`vehicle.mass`, `state.velocity` and others) can be assigned.

**`until`** ends the phase when its condition becomes true, located to the moment it happens, not at the end of a step. The next phase follows. A list of conditions ends the phase at the first that becomes true, and each can name its successor:

```jsonc
"until": [
  { "when": "orbit.periapsis_altitude >= 200000", "next": "end" },
  { "when": "vehicle.mass <= 400", "next": "end" }
]
```

`"next": "end"` ends the run. A phase without `until` lasts until a stop condition ends the run. `phase.time` is the time since the current phase began.

**`releases`** records bodies that leave the vehicle as the phase begins, such as a spent stage, with their state, so that a run of their own can fly them (`vehicles.md`).

**`stop`** (in `setup`, or changed by a phase) ends the whole run: `"stop": ["geo.altitude < 0", "time >= 600"]`. A stop condition or a phase's `until` that already holds when a phase begins takes effect at once.

When should something be a phase, and when an event? A phase suits a change in how the simulation works: which models run, the motion type, a mass drop, other integrator settings. An event suits something that only needs to be noticed or flagged, such as the apogee or entering the Earth's shadow.

## 9. Motion types

`"motion"` says how the body moves. It can differ from phase to phase:

| Motion | The body | Typical use |
|---|---|---|
| `"6dof"` | Translates and rotates under all forces and moments | Rockets and aircraft whose attitude matters: weathercocking, oscillations, control |
| `"3dof"` | Translates; its attitude follows a rule, without rotational dynamics | Trajectories where the vehicle is assumed to point where it should: performance, range, quick studies |
| `"rail"` | Slides along the launch direction, fixed to the ground | A launch rail or tower |
| `"held"` | Stays where it is, fixed to the ground | On the pad before release, a captive test |

A 3-DOF phase points the body by a rule: `{ "type": "3dof", "attitude": "air_velocity" }` (along the velocity relative to the air, the default), `"earth_velocity"`, `"inertial_velocity"`, `"launch"` (holds the launch attitude) or `"command"` with `"pitch"` and `"yaw"` expressions (a pitch program; the angle of attack is then real and reaches the aerodynamics). A 3-DOF body has no bank angle.

**The changing mass.** When a vehicle loses mass through a nozzle, its rotation changes in ways a rigid body of constant mass does not show: the exhaust carries away angular momentum and damps pitch and yaw (jet damping), the shrinking inertia speeds the rotation up, and the gas flowing aft inside the vehicle feels a Coriolis force as the vehicle turns. In 6-DOF phases Flukt adds these terms for every thrust model that gives the `position` of its nozzle (and a mass flow), using the rates of change of the vehicle's centre of mass and inertia. With parts these rates come from the shapes; with expressions Flukt differentiates them, which works for expressions and tables of time and of stored or integrated variables such as `vehicle.mass`. `"motion": {"type": "6dof", "variable_mass": false}` switches the terms off. Thrust is taken as a test stand measures it; `simplifications.md` lists what that leaves out, and `validation.md` checks the terms against an exact solution and against RocketPy. The terms are recorded as `motion.variable_mass_force` and `motion.variable_mass_moment`.

**Switching.** Phases may switch between 6-DOF and 3-DOF in either direction. A 3-DOF phase keeps the rotational states as they were; a 6-DOF phase after a 3-DOF one starts from the attitude the rule gave, without rotation relative to the ground. A rail phase ends with the body's velocity along the rail, and a 6-DOF phase after it starts without rotation relative to the ground.

A common pattern: 6-DOF while the rocket is in the dense air and under thrust, where its attitude matters, and 3-DOF after burnout, where it only flies a ballistic arc. The timings in the next section show what this saves.

## 10. Integrators and accuracy

```jsonc
"integrator": { "method": "dopri5", "rtol": 1e-8, "atol": 1e-6, "max_step": 1.0 }
```

| Setting | Default | Meaning |
|---|---|---|
| `method` | `dopri5` | `dopri5` (Dormand-Prince 5(4), adaptive), `dop853` (8th order, adaptive), `bs32` (Bogacki-Shampine 3(2), adaptive), `rk4`, `midpoint`, `euler` (fixed steps) |
| `rtol`, `atol` | 1e-8, 1e-6 | Relative and absolute error allowed per step, for every state |
| `tolerances` | | Tolerances of their own for some states: `{"state.position": {"rtol": 0, "atol": 1e-4}}` |
| `max_step` | none | The longest step |
| `initial_step` | automatic | The first step of an adaptive method |
| `step` | | The step of a fixed-step method (required for them) |

Each phase can have its own settings, so a coast phase can use looser tolerances than the burn before it.

**Choosing.** The defaults suit flight in the atmosphere. For orbits, use `dop853` with a tight `rtol` (1e-10 to 1e-12): it takes long steps and stays accurate over days. In an Earth-centred frame positions are about 6,400 km, so a relative tolerance of 1e-8 allows centimetres per step; an absolute tolerance on positions (`tolerances`) fixes that. Fixed steps (`rk4` with `step`) give a predictable cost per second of flight, which suits real-time use; their accuracy is yours to check.

**What the integrator does for you.** It ends steps exactly at phase ends, stop conditions and events (located where their condition becomes true), at corners of tables of `time` and `phase.time`, at the edges of the Earth's shadow, and at the times controllers run. What it cannot see is a condition that becomes true and false again within one step, or a corner inside an expression (`min`, `max`, `if`); set `max_step` where that matters. `simplifications.md` lists these limits.

**How long a flight takes.** Measured on one core of a laptop processor (Intel Core 5 120U), Windows build, with the examples' own settings:

| Flight | Simulated | Steps | Time |
|---|---|---|---|
| Small rocket over the flat Earth, 3-DOF (`flat_earth_rocket`) | 50 s | 49 | 0.13 ms |
| The same over the round, rotating Earth (`round_earth_rocket`) | 50 s | 44 | 0.26 ms |
| The same in 6-DOF, with a rail, crosswind, parts and jet damping (`six_dof_rocket`) | 47 s | 491 | 3.3 ms |
| Two-stage launcher into orbit, 3-DOF (`launch_to_orbit`) | 408 s | 62 | 0.34 ms |
| 6-DOF rocket with fins and an autopilot at 100 Hz (`controlled_rocket`) | 47 s | 2,030 | 22 ms |
| Satellite with an 8x8 field, Sun, Moon and sunlight (`satellite_orbit`) | 1 day | 617 | 26 ms |
| Probe around the Moon (`lunar_orbit`) | 2 days | 541 | 24 ms |
| NASA's F-16, trimmed (`f16`) | 3 min | 249 | 3.4 ms |
| NASA's F-16 on its navigating autopilot (`f16_circle`) | 3 min | 12,073 | 130 ms |

And a made-up sounding rocket to 194 km at 80 degrees, flown for 440 s to impact:

| Set up as | Time |
|---|---|
| 3-DOF throughout | 0.37 ms |
| 6-DOF throughout, default tolerances | 5.7 ms |
| 6-DOF throughout, `rtol` 1e-12 | 148 ms |
| 6-DOF through the burn, 3-DOF after, `rtol` 1e-12 | 51 ms |
| 6-DOF throughout, `rtol` 1e-12, `dop853` | 33 ms |

What costs time is the number of steps: fast dynamics (a stiff control loop, a short oscillation period), tight tolerances, and frequent stops (controllers, table corners). A 6-DOF flight resolves the rotational oscillations, so it takes many more steps than a 3-DOF one. Recording output costs little. The WebAssembly build takes 1.5 to 2.5 times as long. For a study of many runs, `Model.run_batch` and `flukt monte-carlo` use all cores (`batch_runs_and_optimisation.md`).

## 11. Events

An event notices a moment in the flight, logs it, and can act:

```jsonc
"events": {
  "apogee": { "when": "geo.velocity_ned.z > 0 && geo.speed > 1" },
  "deploy": { "when": "geo.altitude < 450 && geo.velocity_ned.z > 0",
              "set": { "chute_open": 1 } }
}
```

An event fires each time its condition becomes true (from false), located to the moment it happens; a condition that already holds when a phase begins does not fire. `set` assigns stored variables or states, like `at_start`; `"lua"` calls a Lua function (`lua.md`); `"stop": true` ends the run there, after them. The log says `"message"`, if given, instead of the event's name and condition, and so does the end of a run that the event stops. Events are inherited by later phases like other settings; `null` or `"active": false` removes one. Each event appears in the event log, with the values of any variables you ask for (`Simulation.set_snapshot_variables` in Python).

## 12. Recording results

```jsonc
"record": {
  "trajectory": { "variables": ["time", "geo.altitude", "aero.mach", "state.position"],
                  "every": 0.1, "file": "flight.json" }
}
```

Each recorder samples its variables every `every` seconds of flight time (exactly at those times, by interpolation within steps), at the start, at each event and phase change, and at the end. Vectors become three columns (`state.position.x`, `.y`, `.z`). Without `every`, a recorder samples at every step. `flukt run --out folder` writes the recorders that have a `file`, and with `--all` the others too (as `<recorder>.json`). The file's extension chooses the format: `.json` (the default), `.csv`, `.parquet` or `.mat` (MATLAB); `results.md` describes each and how to read it. In Python, `sim.results("trajectory")` returns a dictionary of NumPy arrays, `sim.recording("trajectory")` the JSON text and `sim.write_recording("trajectory", "flight.parquet")` writes a file. A phase can add, change or switch off recorders.

### Tracing results

Every result can be traced to what made it. Each results file gives the software's version and revision, the SHA-256 of the configuration as Flukt resolved it, and every data file read (tables, gravity fields, ephemerides, Earth orientation data, space weather, ocean tides) with its size and SHA-256: under `software` and `provenance` in JSON, in the metadata of Parquet, in `<recorder>_info` in MAT, and as comment lines in CSV:

```
# recorder: orbit
# software version 0.1.0, revision 0d7924c28652
# configuration sha256 b31fce15b6602564e5ab98f4f299fc9cbe10d89ee53633bcb481a9874ad39e48
# file data/gem_t1_8x8.gfc: 2781 bytes, sha256 fd0d8dd9ce7def833f204ed52babdca5b5e1ce2601d50446613fbb5e5b887cec
```

The resolved configuration that `flukt run` writes next to the results holds the same under `provenance`, with the versions of ERFA and Lua. Files whose later rows are predictions, such as the IERS's Earth orientation data and CelesTrak's space weather, are marked with the date the predictions start (`predictions from 2026-11-13`): a result that depends on them may change when the file is fetched again. From Python the record is `sim.provenance` (or `model.provenance`), from C `flukt_model_provenance`, from JavaScript `model.provenance()`.

To reproduce a result, run the same configuration with the same software and files: the digests say whether they are the same.

## 13. Controllers, actuators and trim

A controller runs at fixed times, like a flight computer, reads variables and writes stored variables: a `pid` controller, a Lua function or your own code (C++ or Python). Sensors are controllers too: an IMU, a GNSS receiver, a barometric altimeter and a star tracker measure the flight with their errors, for a flight computer to read (`sensors.md`). An `actuator` model makes a command into a position through a first- or second-order lag with limits. `setup.trim` adjusts stored variables before the flight so that chosen quantities are zero, for example to trim an aircraft for level flight. See `guidance_and_control.md` and `aircraft.md`. A trimmed flight, or any point of a run, can be linearized into the matrices of a linear model with its modes, and a run can carry its state transition matrix and its sensitivities to parameters, or be saved and restored to continue exactly (`analysis.md`).

## 14. Reusing and varying configurations

**Vehicle files.** A vehicle described once, in a file of its own, can be flown by many configurations: `"vehicle": "vehicles/f16/vehicle.jsonc"`. The vehicle file holds the mass, the models, the control system, the values a configuration may set (parameters, with units and valid ranges) and the signals it must give (inputs), and ready-made lists of phases (profiles). `vehicles.md` describes them; `examples/launch_to_orbit.jsonc` and `examples/f16.jsonc` fly the two example vehicles.

**Includes.** `"include": ["settings.jsonc", "engine.jsonc"]` merges other files in first; the including file's own settings come last and win. File names in an included file are relative to that file. Included files may include others. `examples/vehicles/f16/vehicle.jsonc` includes the F-16's translated models, and `f16_circle.jsonc` includes `f16.jsonc` and changes the start, the trim and the vehicle's profile.

**Batches and Monte Carlo.** A `monte_carlo` section draws stored variables from distributions and records outputs at the end of each run and with each event:

```sh
flukt monte-carlo monte_carlo_rocket.jsonc --runs 5000 --out results
```

From Python, `Model.run_batch` runs a list of start values in parallel, and `Model.monte_carlo` a study. `batch_runs_and_optimisation.md` explains both, and the interface for optimisers.

## 15. The command line

| Command | What it does |
|---|---|
| `flukt run <file> [--out <folder>] [--all] [--format <format>] [--save-at <time>] [--save <file>] [--restore <file>]` | Runs the flight; writes the recorders with a `file` (with `--all`, every recorder, as JSON or in the `--format`: `csv`, `parquet`, `mat`) and the resolved configuration. Saves the run on the way, or continues a saved one (`analysis.md`). A group file runs its members together, each member's files in a folder of its own (`groups.md`) |
| `flukt check <file> [--variables] [--run]` | Sets up the configuration and reports any problem and any warning, without running it; with `--variables` lists every variable with its unit; for a vehicle file, checks it, lists what it offers and sets up its check cases, and with `--run` runs them against their references; for a group file, sets up the group and its members |
| `flukt resolve <file> [--phase <name>]` | Prints the configuration with inheritance and includes resolved, or one phase's settings |
| `flukt monte-carlo <file> [--runs <n>] [--seed <n>] [--threads <n>] [--out <folder>] [--format <format>]` | Runs the Monte Carlo study of the file (of a configuration or a group); writes its tables as JSON, or in the `--format` |
| `flukt fmu <file> [--fmi 2\|3] [--inputs <names>] [--parameters <names>] [--outputs <names>] [--out <file>]` | Packs the configuration into an FMU for co-simulation, for Simulink and other tools (`fmu.md`) |
| `--plugin <file>`, with any command | Loads a plugin with more model and controller types first (`plugins.md`) |
| `flukt linearize <file> [--at <time>] [--inputs <names>] [--outputs <names>] [--states <names>] [--out <file>]` | Linearizes the motion at the start or at a time, prints its modes and writes the matrices as JSON (`analysis.md`) |
| `flukt reference [<name>] [--out <file>]` | Prints the reference of variables, model types and controller types (`reference.md`), or writes it into a file; with a name, only what it says about a model or controller type (`drag_only`), a variable (`geo.altitude`), a group of variables (`aero`), `units` or `methods`, or else the types and variables that mention the name |
| `flukt docs [<topic>]` | Lists the pages of the documentation of the installed version, or prints one (`flukt docs units`) |
| `flukt guide` | Prints `writing_configurations.md`, the short guide to writing a configuration |
| `flukt examples [<name>] [--copy <folder>]` | Lists the examples, prints one, or copies them all, with their data, into a folder |
| `--json`, with any command | Writes one JSON document instead of text, errors included, for programs and AI agents (`writing_configurations.md`) |
| `flukt schema [--vehicle \| --group] [<file>]` | Writes the JSON schema of configuration files, with `--vehicle` of vehicle files, or with `--group` of group files |
| `flukt download [<name>...] [--to <folder>]` | Fetches data files that Flukt does not ship (see below); without names, lists them |
| `flukt version` | The version and the revision it was built from |
| `flukt <command> --help` | That command's usage (also `-h`, or `flukt help <command>`); `flukt --help` lists every command |
| `python -m flukt examples [<folder>]` | Copies the examples into a folder (default `flukt_examples`) |

### Data files

Some models use data that is too large to ship with Flukt, or that changes too often: JPL's ephemerides of the Sun, the Moon and the planets, JPL's orientation of the Moon, the ocean tides of FES2004, and CelesTrak's space weather (the activity of the Sun and of the Earth's magnetic field, which NRLMSISE-00 needs). `flukt download` fetches them from their publishers (it needs the program `curl`, which Windows, macOS and Linux have), checks that they can be read, and saves them:

```sh
flukt download                  # lists what it can fetch, and from where
flukt download de440s moon      # DE440 for 1849 to 2150 (32 MB) and the Moon's orientation (13 MB)
flukt download eop              # the IERS's Earth orientation data, with a year of predictions (4 MB)
flukt download fes2004          # the ocean tides of FES2004 (4 MB)
flukt download space_weather    # SW-All.csv (3 MB); fetch it again for the latest values
```

The files go into the data folder that the environment variable `FLUKT_DATA` names, or into the current folder, or where `--to` says. A configuration names a file by its name, as any other file: `"run": { "ephemerides": "de440s.bsp" }`, or `"space_weather": "SW-All.csv"` in an `nrlmsise00` atmosphere. A file that is not next to the configuration is looked for in the data folder, so one copy serves every project. `orbits.md` explains the ephemerides, the Moon's orientation, the tides and the upper atmosphere.

## 16. Python

```python
import flukt

sim = flukt.Simulation.from_file("six_dof_rocket.jsonc")
sim.advance_to(5.0)                       # run to an exact time
print(sim.phase, sim.get("geo.altitude"), sim.get("aero.velocity_body"))
sim.set("vehicle.mass", sim.get("vehicle.mass") - 1.0)   # assign a stored variable or state
sim.run()                                 # on to the end
r = sim.results("trajectory")             # NumPy arrays
for t, phase, text, values in sim.events():
    print(f"{t:8.3f} {phase:10s} {text}")

model = flukt.Model.from_file("flat_earth_rocket.jsonc")   # set up once
runs = model.run_batch({"launch_elevation": [1.2, 1.3, 1.4]}, outputs=["state.position.x"])
```

A simulation can also be built from a dictionary (`Simulation.from_dict`, with `flukt.load_jsonc` to read a file into one), given Python callbacks as variables or controllers, and cloned. Several simulations fly together as a `flukt.Group` (`groups.md`), or stepped by hand (`examples/camera_drone.py`). `flukt.read_vehicle(path)` reads a vehicle file and returns what it offers: parameters, inputs, profiles. `help(flukt.Simulation)` lists everything; `batch_runs_and_optimisation.md` and `guidance_and_control.md` show the larger uses.

## 17. Editor support

`schema/flukt.schema.json` is a JSON schema of configuration files. An editor that knows it completes keys and model types as you type, shows their descriptions, and marks mistakes. Point a file at it with `"$schema"`:

```jsonc
{
  "$schema": "../schema/flukt.schema.json",
  "format_version": 1,
  ...
}
```

or, in Visual Studio Code, for all configuration files at once in `settings.json`:

```json
"json.schemas": [{ "fileMatch": ["*.jsonc"], "url": "./schema/flukt.schema.json" }]
```

Vehicle files have a schema of their own, `schema/flukt-vehicle.schema.json`, and group files too, `schema/flukt-group.schema.json`; a file points at its schema the same way (`examples/vehicles/f16/vehicle.jsonc` does).

`flukt schema my_schema.json` writes the schema of the installed version, `flukt schema --vehicle my_vehicle_schema.json` that of vehicle files and `flukt schema --group my_group_schema.json` that of group files.

## 18. When something goes wrong

- **An error when setting up.** The message names the place in the file (`setup.models.drag.cd`) and what is wrong, and suggests close names for misspellings. `flukt check` finds these without running.
- **"the initial state can use numbers and stored variables".** The initial state is computed before the flight, when defined variables have no values yet. Use a number, an expression of constants and stored variables, or make the variable stored (`{"initial": ...}`).
- **"outside the table".** A table's input left its range; extend the table or choose `"out_of_range": "clamp"` or `"linear"`.
- **The run failed.** The log says why: a value became infinite or not a number (often a division by a zero speed), a table was looked up outside its range, the step size became too small, or the run took more than `run.max_steps` steps. `sim.status` and `sim.message` hold the same in Python.
- **The run finished, but not as meant.** `flukt run` warns of runs that end as they begin, of recorded values that never change, and of angles that look like degrees where radians are expected (`writing_configurations.md` lists the warnings). Compare its summary of the recorded values with a rough estimate of what the vehicle should do.
- **An event or a phase change came late or not at all.** A condition that becomes true and false within one step is not seen; set `integrator.max_step`. Conditions on noisy or discontinuous expressions may need a margin.
- **The run is slow.** See the timings above: look at the number of steps (`sim.statistics()`, or the line after a `flukt run`). Fast oscillations in 6-DOF, controllers running often and tight tolerances cost steps; 3-DOF after the dynamic part, or looser tolerances in a phase, save them.
- **Results differ from another tool.** Check the modelling choices first: `simplifications.md` lists Flukt's, and `validation.md` shows how Flukt compares with other tools and how their choices differ.

## Further reading

| Page | Subject |
|---|---|
| `writing_configurations.md` | Writing a configuration from scratch, step by step: the parts, the easy mistakes, Flukt's warnings, and its output for programs and AI agents (`flukt guide` prints it) |
| `reference.md` | Every built-in variable, model type and controller type |
| `conventions.md` | Frames, rotations, angles and units |
| `simplifications.md` | Every simplification in the models, with its size |
| `validation.md` | Every comparison with other tools and published data |
| `comparison.md` | Flukt beside JSBSim, RocketPy, GMAT, Orekit and Basilisk: what each models, and what Flukt leaves out |
| `frames_and_time.md` | Earth orientation, time scales, epochs |
| `orbits.md` | Central bodies, gravity fields, third bodies, sunlight |
| `vehicles.md` | Vehicle files: one vehicle described apart from the scenarios that fly it |
| `turbulence.md` | Turbulence and discrete gusts, and the seeds of random numbers |
| `sensors.md` | IMU, GNSS, barometric altimeter and star tracker, with their errors |
| `analysis.md` | Linear models of the motion and their modes; state transition matrices and sensitivities; saving and restoring runs |
| `units.md` | Numbers given in other units, and recordings in them |
| `results.md` | The formats of results: JSON, CSV, Parquet and MAT |
| `plugins.md` | Plugins: model and controller types in shared libraries, written in C or C++ |
| `fmu.md` | FMUs (FMI 2.0 and 3.0, co-simulation): Flukt in Simulink and other tools |
| `matlab.md` | The MATLAB toolbox: simulations, studies, groups, MATLAB functions as callbacks, FMUs in Simulink |
| `cpp.md` | Flukt from a C++ program |
| `aircraft.md` | Aerodynamic coefficients, air data, trim, DAVE-ML models |
| `vehicle_physics.md` | Forces that depend on the accelerations (alpha-dot terms), added mass, rotors, propellers, parachutes, buoyancy, the terrain, landing gear, days off the standard atmosphere |
| `spacecraft.md` | The Earth's magnetic field (IGRF-14, WMM2025), magnetic torque, reaction wheels, sunlight, flat plates (radiation pressure, albedo and infrared, drag), SGP4, the atmosphere of Mars, heating at the nose |
| `guidance_and_control.md` | Controllers, actuators, callbacks |
| `groups.md` | Several vehicles flown together: members, links, their relative geometry |
| `sensing.md` | Sensing between a group's members: sites, radars with noise and a horizon, links with latency, dropouts and messages |
| `lua.md` | Lua scripting |
| `batch_runs_and_optimisation.md` | Batches, Monte Carlo studies, optimisation |
| `c_and_javascript.md` | The C interface, JavaScript and the browser page |
| `agents.md` | AI agents: the MCP server `flukt-mcp`, the skill and the Claude Code plugin; configurations confined to one folder (`--confine`) |

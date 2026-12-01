# Aircraft

Flukt flies aircraft with the same machinery as rockets: models for the forces and moments, defined variables for everything else, and an integrator. For aircraft it adds aerodynamics from coefficients in any axes, the air data that flight control laws use, trim to a steady start, and a translator for aerodynamic and control models written in DAVE-ML, the AIAA standard for exchanging them.

Two examples fly the F-16 that NASA published for its check cases of flight simulators:

- `examples/f16.jsonc`: the F-16 trimmed for level flight at 10,000 ft and Mach 0.53, flying three minutes with its autopilot off (NASA's case 11).
- `examples/f16_circle.jsonc`: the same aircraft on NASA's navigating autopilot, which flies to a circle of 3 nautical miles around the North Pole and follows it (case 15).

Both fly the vehicle file `examples/vehicles/f16/vehicle.jsonc`, which holds the aircraft itself (`vehicles.md`). `examples/f16_landing.jsonc` lands the same aircraft on landing gear made up for it, and `examples/light_aircraft.jsonc` flies a made-up propeller aircraft from takeoff to a stop after landing (`vehicle_physics.md` describes the propeller, the landing gear and the terrain). Ground effect, flaps and stall are a matter of the coefficients: they can depend on `geo.height_above_terrain` and on any control.

## Aerodynamic coefficients

The model type `coefficients` gives the aerodynamic force and moment from coefficients:

```jsonc
"aerodynamics": {
  "type": "coefficients",
  "force_axes": "wind",                                   // or "body" (default), "stability"
  "force_coefficients": ["cd", "cy", "cl"],               // drag, side force, lift
  "moment_coefficients": ["c_roll", "c_pitch", "c_yaw"],
  "reference_span": 10.0, "reference_chord": 1.5,
  "reference_point": [-1.2, 0, 0]
}
```

Each coefficient is a parameter: a number, an expression, a table or any other definition, usually of `aero.alpha`, `aero.beta`, `aero.mach`, the body rates and the control surfaces' positions.

| Key | Meaning |
|---|---|
| `force_axes` | `body`: the coefficients are along the body x, y and z axes (forward, right, down). `stability` or `wind`: they are drag (positive backwards along the airflow), side force (positive to the right) and lift (positive up, perpendicular to the airflow in the plane of symmetry). |
| `force_coefficients` | The three force coefficients in those axes |
| `moment_coefficients` | Rolling, pitching and yawing moment coefficients about the reference point, positive right wing down, nose up and nose right |
| `moment_axes` | `body` (default) or `stability`: the rolling and yawing moments about the stability axes, turned through the angle of attack |
| `reference_area` | Default `vehicle.reference_area` |
| `reference_span` | Length of the rolling and yawing moments; default `vehicle.reference_length` |
| `reference_chord` | Length of the pitching moment; default `vehicle.reference_length` |
| `reference_point` | The moment reference point, in body coordinates from the vehicle's reference point; the moment is transferred to the centre of mass |

The force is `q S C` and the moments `q S b C_l`, `q S c C_m` and `q S b C_n`, with `q` the dynamic pressure. The stability axes are the body axes turned about y through the angle of attack; the wind axes are turned further, about z, through the sideslip, so that x points along the airflow (see `conventions.md`). The outputs are `force` (integration frame), `force_body` and `moment` (body frame, about the centre of mass).

The terms of damping are written with the body rates, for example the pitch damping as `cmq * body.angular_velocity_earth.y * c / (2 * aero.airspeed)`. Terms in the rates of the angle of attack and the sideslip are written the same way, as `cm_alpha_dot * aero.alpha_rate * c / (2 * aero.airspeed)`. These rates follow from the accelerations, which follow from the forces, so Flukt solves the forces and the accelerations together, exactly (`vehicle_physics.md`).

## Air data

| Variable | Meaning |
|---|---|
| `aero.airspeed`, `aero.mach`, `aero.dynamic_pressure` | True airspeed, Mach number and dynamic pressure |
| `aero.alpha`, `aero.beta` | Angle of attack and sideslip (`conventions.md`) |
| `aero.equivalent_airspeed` | `V sqrt(rho / rho0)`, with the sea-level density of the standard atmosphere: the airspeed that gives the same dynamic pressure at sea level |
| `aero.calibrated_airspeed` | The airspeed at which a pitot tube at sea level measures the same impact pressure: isentropic below Mach 1, behind a normal shock above |
| `aero.airspeed_rate`, `aero.alpha_rate`, `aero.beta_rate` | Their rates of change, from the accelerations and the body's rotation; in six-degree-of-freedom phases |
| `aero.velocity_body_rate`, `aero.angular_acceleration` | The rates of the body-frame components of the air-relative velocity and of the rotation relative to the air |

The rates serve trim, control laws and recording, and forces may depend on them: the alpha-dot terms of an aircraft, the added mass of an airship (`vehicle_physics.md`). They take the wind as fixed relative to the ground.

## Control surfaces

A control surface is a variable that coefficients depend on: its deflection. It can be:

- an actuator model (`guidance_and_control.md`), whose position follows a command with a first- or second-order lag and limits on rate and position;
- a stored variable that a controller (a PID controller, a Lua function or a callback) sets at its rate;
- a defined variable, such as a control law written as expressions, evaluated continuously. NASA's F-16 control laws are of this kind.

Its effect enters through the coefficients, often as tables of the angle of attack and the deflection, with limits as `clamp` in expressions or as the table's `out_of_range`.

## Trim

`setup.trim` adjusts stored variables at the start of each run until chosen values are zero there:

```jsonc
"variables": { "elevator": { "initial": 0.0 }, "throttle": { "initial": 0.5 }, "pitch0": { "initial": 0.05 } },
"initial_state": {
  "attitude": { "euler": { "yaw": 0, "pitch": "pitch0", "roll": 0 } },
  "angular_velocity": { "ned": [0, 0, 0] }
},
"trim": {
  "adjust": ["elevator", "throttle", "pitch0"],
  "zero": ["aero.airspeed_rate", "aero.alpha_rate", "motion.angular_acceleration.y"]
}
```

| Key | Meaning |
|---|---|
| `adjust` | Stored variables (or components) to adjust, such as control settings, and starting values the initial state is written with. Their starting values are the first guess. |
| `zero` | Variables (or components; a vector counts as three) to make zero at the start. As many as are adjusted. |
| `tolerance` | The largest value accepted for each, in its own unit (default 1e-10) |
| `max_iterations` | Default 50 |

Trim uses Newton's method with central differences, halving a step until the values shrink. The run logs the result (`trim: elevator = ...`); if trim fails, the run fails and says why: which values remain, or which variable has no effect of its own. Each run trims for its own starting values, so the runs of a batch or a Monte Carlo study are each trimmed.

For level flight, `"angular_velocity": {"ned": [0, 0, 0]}` starts the body turning with the local horizon: over the curved, rotating Earth an aircraft in steady level flight pitches down slowly (at about V / R) and turns with the Earth. Starting from zero rotation relative to the Earth instead (the default) starts a slow oscillation.

## DAVE-ML models

DAVE-ML (ANSI/AIAA S-119) describes aerodynamic, propulsion, mass and control models in XML: variables, tables and equations in MathML, with check cases for verifying an implementation. `tools/daveml_to_flukt.py` translates one into a Flukt file to include:

```
python tools/daveml_to_flukt.py F16_aero.dml f16_aero data/f16_aero.jsonc [checks.json]
```

Every variable becomes a Flukt variable `prefix.varID`: a number, an expression or a table. The model's inputs become stored variables; the configuration or vehicle file that includes the file binds them by giving them definitions:

```jsonc
"f16_aero.alpha": "aero.alpha * 180 / pi",          // the model wants degrees
"f16_aero.vt": "aero.airspeed / 0.3048",            // and feet per second
```

The model keeps its own units; the header of the translated file lists the inputs and outputs with their units. In a vehicle file, inputs that a scenario should set can be declared as the vehicle's parameters (switches, commands, the position of the centre of mass) or inputs (a pilot's controls), which keep the model's starting values as their defaults. Limits on variables (`minValue`, `maxValue`) are kept: a computed variable is clamped, and the model reads a limited input through a clamped copy. The optional `checks.json` receives the model's check cases, for a test to compare against.

The translator covers the parts of DAVE-ML that models commonly use: calculations in content MathML (arithmetic, powers and roots, exponentials and logarithms, trigonometric functions, `abs`, `floor`, `ceiling`, `min`, `max`, `quotient`, `rem`, comparisons, logical operators, `piecewise` and the `atan2` function), gridded tables of any dimension and the simple one-dimensional form, linear interpolation, and each input's extrapolation and limits. It stops with a message at anything else: ungridded tables, other interpolation, and dynamic models with states. `tests/python/test_daveml.py` checks each of these features.

## The F-16

NASA's F-16 package (NASA/TM-2015-218675, `tests/data/f16`) has five DAVE-ML models: subsonic aerodynamics (Garza and Morelli's tables from NASA TP-1538), an engine from Stevens and Lewis, mass properties, a control law with stability augmentation and an autopilot for altitude, speed, heading and track, and a navigating autopilot that circles a point. Their translations are in `examples/vehicles/f16/data`; the vehicle file `examples/vehicles/f16/vehicle.jsonc` binds them:

- the aerodynamic model's coefficients go to a `coefficients` model in body axes, with the model's reference point as the vehicle's reference point and the centre of mass at 25 % of the chord, ahead of it;
- the engine's thrust goes to a `force` model along the body x axis;
- the control law reads the air data, attitude and rates, and its outputs drive the surfaces and the power lever: the simple control system in the profile `control`, the navigating autopilot in the profile `navigation` (through the mode of the same name);
- the autopilots' switches and commands and the centre of mass are the vehicle's parameters, and the pilot's controls and the distance to a track its inputs;
- the scenarios trim the aircraft with its autopilot off, by the pilot's trimmed stick and throttle and the pitch attitude.

The control laws have high gains: with the autopilot on, the fastest closed-loop motion takes the integrator's steps down to about 15 ms, so three minutes on the navigating autopilot take 12,000 steps and 0.12 s. With the autopilot off, three minutes take 250 steps and 12 ms.

## How it is checked

**The models' own check cases.** `tests/validation/test_f16_models.cpp` evaluates the translated aerodynamic and engine models at the 25 check cases in their DAVE-ML files: all 1,037 values (outputs and listed intermediate values) agree within the tolerances given there.

**NASA's F-16 check cases.** `tests/validation/test_nesc_f16.cpp` flies the eight F-16 cases of NASA/TM-2015-218675 that three tools completed, and compares Flukt with the range of their results every half second (`tests/data/nesc/atmos_11.csv` and following):

| Case | Flight | Largest distance outside the tools' range |
|---|---|---|
| 11 | Trimmed level flight at Mach 0.53, 3 min, autopilot off | 0.00003 ft/s, 0.00001 degrees per second, 0.002 lbf: in effect inside |
| 12 | Trimmed level flight at Mach 2 (the subsonic model, for the air data), 3 min | 0.0007 ft of altitude, 0.00002 degrees per second, 0.01 lbf |
| 13.1 | Autopilot: climb of 100 ft | 0.32 ft of altitude, 0.01 degrees of pitch, 0.06 ft/s of vertical speed, 23 lbf |
| 13.2 | Autopilot: 10 knots slower | 0.22 ft, 0.02 degrees per second, 1.4 m east-west |
| 13.3 | Autopilot: turn to a heading 15 degrees to the right | 0.29 ft, 0.07 degrees per second of roll rate, 0.01 degrees of heading |
| 13.4 | Autopilot: to a track 2,000 ft to the right | 0.32 ft, 0.13 degrees of heading, 0.05 degrees per second, 0.8 ft/s of ground speed |
| 15 | Navigating autopilot: circle the North Pole, 3 min | 0.001 degrees per second, 0.004 knots, 0.6 ft lbf |
| 16 | Navigating autopilot: circle the equator at the date line, 3 min | 0.0007 degrees per second, 0.004 knots, 3.7 ft lbf |

The margins added to the tools' range are a fixed minimum or 5 % of the range, whichever is larger: 0.5 ft of altitude, 0.05 degrees of pitch and roll, 0.2 of heading, 0.1 degrees per second of rates, 1 ft/s of horizontal and 0.1 ft/s of vertical speed. They allow for the tools' different trims (the three started at pitch angles from 2.6387 to 2.6433 degrees; Flukt's trim, 2.6408, lies between), which the autopilots, regulating towards fixed trim values, turn into small offsets. The tools themselves disagree by far more during the manoeuvres: 1 ft of altitude, 4 degrees of heading and 16 degrees of roll in case 13. The aerodynamic forces jump with the surfaces, which the autopilots drive from limit to limit in tenths of a second, so they are compared with the tools' range over the neighbouring half-seconds, and not at the start of the cases where an autopilot engages there (the tools give the trimmed forces at that instant). Of the moments only the rolling moment is compared: the tools give the pitching and yawing moments about different points.

Reproducing the cases needed these readings of the case definitions, which the data confirm: the autopilots hold the altitude and equivalent airspeed they find when they engage (the control law's own constant of 287.8 knots differs from the trimmed speed by 0.8 knots); in case 13.4 the lateral deviation is zero until the step and then measured from a track 2,000 ft to the right of the position at the step; case 16 starts on the circle, at 179.95 degrees west; and the aircraft starts turning with the local horizon, as two of the three tools did.

**Unit tests.** `tests/unit/test_aircraft.cpp` checks the force and moment axes, the moment transfer, the airspeeds (against their definitions, below and above Mach 1), the rates of the air data against finite differences in every kind of integration frame, and trim, including its error messages.

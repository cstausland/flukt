# Analysis tools

Tools for studying a flight rather than only running it:

- **Linearization**: the linear model of the motion near a point of a run, such as trimmed flight, with its modes.
- **Sensitivities**: how the state at a later time depends on the state at an earlier one (the state transition matrix) and on parameters, carried along a run.
- **Save and restore**: a run's complete state in a file, from which it continues exactly as it would have.

## Linearization

Near a point of a run, small changes of the state x, of inputs u and of outputs y follow a linear model:

```
dx/dt = A x + B u
y     = C x + D u
```

`linearize` computes A, B, C and D at the simulation's current point, often its start after a trim, and the eigenvalues of A with the modes they describe. The run itself is not changed: it can go on, and be linearized again later.

```python
sim = flukt.Simulation.from_file("examples/f16.jsonc")   # trimmed for level flight at its start
lm = sim.linearize(inputs=["f16_control.longStkTrim", "f16_control.throttleTrim"],
                   outputs=["aero.alpha", "aero.airspeed"])
lm["A"], lm["B"], lm["C"], lm["D"]          # NumPy arrays
lm["states"], lm["inputs"], lm["outputs"]   # the names of their rows and columns
lm["eigenvalues"], lm["modes"]
```

From the command line, `flukt linearize` linearizes at the start, or at a time with `--at`, prints the modes and writes the matrices as JSON, with the keys above and `format_version`, `software` and `provenance` as results files have them (`results.md`):

```
flukt linearize examples/f16.jsonc --inputs f16_control.longStkTrim,f16_control.throttleTrim --outputs aero.alpha
```

```
Linear model at 0 s in phase 'flight': 12 states, 2 inputs, 1 outputs.

Modes, from the slowest:
  oscillation      9.5e-06 +- 6.219e-05 i frequency 6.291e-05 rad/s, damping ratio -0.151, period 1.01e+05 s
  oscillation   -0.0008132 +- 0.000224  i frequency 0.0008435 rad/s, damping ratio 0.964, period 2.805e+04 s
  decay           -0.01009                 time constant 99.09 s
  oscillation    -0.006255 +- 0.07983   i frequency 0.08008 rad/s, damping ratio 0.0781, period 78.71 s
  oscillation       -1.131 +- 2.233     i frequency 2.503 rad/s, damping ratio 0.452, period 2.813 s
  decay             -2.957                 time constant 0.3381 s
  oscillation      -0.3884 +- 3.294     i frequency 3.317 rad/s, damping ratio 0.117, period 1.907 s
```

These are the F-16's modes at 10,000 ft and Mach 0.53: the short period (2.5 rad/s, damping 0.45), the Dutch roll (3.3 rad/s, damping 0.12), the roll (0.34 s), the phugoid (79 s), the spiral (99 s), and two very slow modes of the position over the round Earth (below). In C it is `flukt_linearize(sim, options)`, with the options and the result as JSON text; in JavaScript `sim.linearize({inputs, outputs, states, steps})` (`c_and_javascript.md`).

### Inputs and outputs

- **Inputs** are stored variables (`{"initial": ...}`): controls, commands, parameters. The inputs of a vehicle file become stored variables when the scenario gives them so: `"vehicle": {"inputs": {"f16_control.longStk": {"initial": 0}}}`.
- **Outputs** are any variables, including the state coordinates below. A vector's name stands for its components.

### The states

By default the states are those the current phase integrates, in their smallest form:

| States | Coordinates |
|---|---|
| Position and velocity | Their components in the integration frame |
| Attitude | Three small rotations of the body about its own axes, `state.rotation.x`, `.y`, `.z` |
| Angular velocity | Its components, body frame, relative to inertial space |
| Others | Masses of parts, actuators, the states of models, variables with a `rate` |

The four components of the attitude quaternion are not independent, so the attitude enters as three angles instead. They are measured from the attitude at the point as it turns with the body's own rotation there, so that dθ/dt = −ω₀ × θ + δω: a spinning body's model describes its wobble, not its spin. A held vehicle's position and velocity are prescribed, not free, and are left out; a three-degree-of-freedom phase has no rotation states.

`states` changes this in two ways:

- **A subset**, by name (`["state.velocity", "state.rotation", "state.angular_velocity"]`): the other states stay fixed.
- **Other coordinates**: as many variables as there are states, which together determine them. For an aircraft, the coordinates of flight mechanics:

  ```python
  lm = sim.linearize(states=["aero.airspeed", "aero.alpha", "aero.beta",
                             "body.angular_velocity_earth.x", "body.angular_velocity_earth.y",
                             "body.angular_velocity_earth.z", "body.roll", "body.pitch", "body.yaw",
                             "geo.latitude", "geo.longitude", "geo.altitude"])
  ```

  The model is then exactly the same motion in those coordinates z: with z = T x near the point, A becomes (T A + dT/dt) T⁻¹, B becomes T B and C becomes C T⁻¹, where dT/dt is how T changes along the motion (from the rotation of the Earth and of the local horizon, for example). Its rows and columns are named after the coordinates, so parts can be taken out: the longitudinal motion is airspeed, angle of attack, pitch rate and pitch. In the F-16's level flight the elements that couple it to the lateral motion are below 1e-4. Coordinates must depend on the state alone, not on the inputs, and must determine all the states; Flukt says which state they leave undetermined.

**Position over the round Earth.** In an inertial integration frame, a change of position also changes the direction of gravity and the air's motion, so position takes part in the dynamics. The F-16 shows it as two very slow modes, with periods of 8 and 28 hours. They are real for the model; to study only the flight's own modes, leave the position out (a subset), or take the faster modes only.

### Accuracy

Each column comes from central differences with two perturbation sizes, h and 2h, combined by Richardson's extrapolation; their difference estimates the error, returned for every element (`lm["errors"]`). The default h is 1e-6 times the value, or 1e-6 for values below 1; `steps` sets it by name (`steps={"state.position": 0.1}`). For smooth models the elements are accurate to about 1e-9 of their size or better (3e-10 against the exact gravity gradient).

- Tables are interpolated linearly. Where a perturbation crosses one of their breakpoints, the slope is a mix of those on both sides, and the error estimate shows it.
- Controllers are discrete: they are not part of the model, and their outputs keep their values (the loop is open at the controllers). Control laws written as definitions are part of it, as is anything that changes continuously.
- Away from an equilibrium the model describes the motion at that instant only; A changes along the flight.

### Modes

Each real eigenvalue and each complex pair is a mode (`lm["modes"]`, from the slowest):

| Kind | Eigenvalue | Given as |
|---|---|---|
| `oscillation` | σ ± iω | natural frequency √(σ² + ω²), damping ratio −σ / √(σ² + ω²), period 2π / ω |
| `decay` | σ < 0 | time constant −1 / σ |
| `growth` | σ > 0 | time to double ln 2 / σ |
| `neutral` | 0 | |

The eigenvalues come from Flukt's own QR algorithm, which agrees with NumPy's to rounding (`validation.md`).

## Sensitivities

How a small change of the state at one time, or of parameters, changes the state later:

```
dx(t) = Φ(t, t0) dx(t0) + S(t) dp
```

Φ is the state transition matrix, S the sensitivities to the parameters dp, which are stored variables (a drag coefficient, a thrust factor, a gravitational parameter). They serve to propagate uncertainty (a covariance P0 becomes Φ P0 Φᵀ), to target (how to change a burn to reach an orbit), to estimate (orbit determination), and to see how far a landing point moves per unit of a parameter.

A configuration asks for them under `run`, and every run then carries them from its start; `flukt run` writes them to `<name>.sensitivities.json`, with the keys below and `format_version`, `software` and `provenance` as results files have them (`results.md`):

```jsonc
"run": { "sensitivities": { "parameters": ["drag_coefficient"] } }
```

From Python they can start at any time, with Φ the identity and S zero then:

```python
sim.advance_to(600.0)
sim.start_sensitivities(parameters=["drag_coefficient"])
sim.advance_to(6 * 3600.0)
s = sim.sensitivities()
s["state_transition"], s["parameter_sensitivity"]   # NumPy arrays
s["states"], s["parameters"], s["start_time"], s["time"], s["notes"]
P = s["state_transition"] @ P0 @ s["state_transition"].T
```

In C they are `flukt_start_sensitivities` and `flukt_sensitivities` (JSON text), in JavaScript `sim.startSensitivities(parameters)` and `sim.sensitivities()`. A copy of a simulation carries them on.

The states are the whole state in the smallest form of the linearization above, with the attitude as three small rotations, including the states that the current phase does not integrate (they keep their changes).

### How they are carried

- **Between switches**, Φ and S follow dΦ/dt = A Φ and dS/dt = A S + B, with A and B the Jacobians of the state's rate by the state and by the parameters. They are integrated across every step of the run by the run's own Runge-Kutta method, with the Jacobians at each stage (from differences, as in the linearization) and the state there from the step's dense output. The run's own steps do not change: a run gives the same results, bit for bit, with or without its sensitivities.
- **At an event or the end of a phase**, the state can jump (an `at_start` assignment, the velocity put along a rail, the attitude taken over when six degrees of freedom begin), and its rate can change. If the time of the switch depends on the state (a condition on the altitude, the speed or anything else), a perturbed run switches a little earlier or later, which changes its state after the switch by the change of the rate (the saltation matrix). For a single comparison, Flukt takes this from the condition's gradient; for other conditions (several comparisons, a Lua function), it locates the switch for nearby states. A switch at a fixed time contributes only its jump.
- **A parameter** that something assigns during the run (an event, a phase's `at_start`, a controller) has its new value taken as given: from then on, changes of its starting value no longer act.
- **Notes** (`s["notes"]`) name switches whose timing could not be differentiated, such as a condition met tangentially, and leave them out.

### Accuracy and cost

The Jacobians are accurate to about 1e-9 of their size or better. The integration is as accurate as the run's steps resolve what the sensitivities depend on; the steps are chosen for the state, not for them. An effect much smaller than the forces that set the steps is resolved less well: over six hours of low orbit, the sensitivity to the drag coefficient (drag is a millionth of gravity there) is within 3e-5 of Orekit's on the run's own steps, and within 2e-6 with steps of at most 10 s (`"max_step": 10`). Check by halving `max_step`.

They cost: each stage of each step evaluates the derivatives about 8 (n + p) times more, for n states and p parameters (each Jacobian column with two perturbation sizes, four evaluations each). Thirty days of an orbit around a point mass with one parameter take 1.7 s instead of 0.05 s; the 6-DOF rocket of the examples (13 states), whose run is short, 0.3 s instead of 0.05 s. Start them where they are needed, and stop them (`stop_sensitivities`) when they are not.

## Save and restore

`save` writes everything a run holds: the state, the stored variables, the integrator with its next step, the controllers' schedules, the recordings so far, the event log, the releases and the sensitivities. `restore` makes a simulation that continues from there exactly as the saved run would have, bit for bit: the same steps, values, events and recorded rows. A long run can be kept in checkpoints and resumed after a crash, a run can be continued in another process or on another computer, and a flight can be studied from one moment on many times without flying up to it again.

```python
model = flukt.Model.from_file("examples/six_dof_rocket.jsonc")
sim = flukt.Simulation(model)
sim.advance_to(10.0)
sim.save("rocket.snapshot.json")       # or text = sim.save()
later = flukt.Simulation.restore(model, path="rocket.snapshot.json")
later.run()
```

From the command line, `flukt run` saves on the way and restores instead of starting:

```
flukt run examples/six_dof_rocket.jsonc --save-at 10 --out results
flukt run examples/six_dof_rocket.jsonc --restore results/six_dof_rocket.snapshot.json --out more
```

`--save-at` saves at the end of the first step at or after the time, so that saving does not change the run: the three runs, plain, saving and restored, write the same files. From Python, `advance_to` stops exactly at the time, which ends a step there; `step()` does not. In C the functions are `flukt_save` and `flukt_simulation_restore`, in JavaScript `sim.save()` and `model.restore(text)`.

- **The snapshot is JSON text**, with the numbers exact (JSON cannot hold NaN and infinities, which are written as strings). It names the configuration's SHA-256 and the data files' (as `sim.provenance` gives them), and the version of Flukt.
- **It restores only into the same model**: a model built from the same configuration and data files, by the same version of Flukt. Anything else is refused with the reason. To continue a flight in a changed configuration, start the new one from the old one's state instead (`releases`, `set_state`, or an `initial_state` taken from its values).
- **Lua globals are not saved.** As in a copy of a simulation, the scripts run afresh on restoring (`lua.md`): what a script must keep belongs in stored variables, which are saved. The same holds for the state of host functions (Python or C callbacks).
- **Recordings** can be left out (`save(recordings=False)`, `flukt_save(sim, 0)`): the restored run then records on from the moment it was saved.

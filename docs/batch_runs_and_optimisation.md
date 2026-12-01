# Batch runs, Monte Carlo and optimisation

Many studies run one configuration many times with small changes: a Monte Carlo study of dispersions, a sweep over a launch angle, or an optimiser that tries one candidate after another. Flukt sets the configuration up once and lets each run start from other values, so that a run costs only its flight.

## Parameters are stored variables

A value that changes from run to run is a stored variable:

```jsonc
"variables": {
  "launch_elevation": { "initial": 1.4 },
  "thrust_scale": { "initial": 1.0 }
}
```

The rest of the configuration uses it by name:

- **In expressions**, anywhere: `"reference_force": "thrust_scale * nominal_thrust"`.
- **In the initial state**: any number there may be an expression of stored variables, such as `"elevation": "launch_elevation"`. The initial state is computed when each run starts.
- **As table values**: a value in an inline table may name a stored variable. For example, a pitch program whose nodes an optimiser chooses:

  ```jsonc
  "pitch_program": {
    "table": { "axes": [[0, 8, 20, 50]], "values": [90, 90, "pitch_20", "pitch_50"] },
    "inputs": ["time"], "value_scale": 0.017453292519943295
  }
  ```

A run then starts from other values. In C++ this is `Simulation(model, {{"launch_elevation", 1.3}})`; in Python it is `model.simulation({"launch_elevation": 1.3})`. Only stored variables can start from other values. The state itself (`state.*`) comes from `setup.initial_state`; give that expressions of stored variables to vary it.

## Batches

A batch runs many variants of one model in parallel and collects chosen values from each run.

```python
import flukt, numpy as np
model = flukt.Model.from_file("examples/flat_earth_rocket.jsonc")
r = model.run_batch({"launch_elevation": np.linspace(0.5, 1.5, 101)},
                    outputs=["state.position.x", "time"], event_outputs=["geo.altitude"])
r["outputs"]["state.position.x"]   # one value per run, as a NumPy array
r["status"], r["message"]          # 'finished' or 'failed' per run, and why
r["events"][0]                     # run 0's event log: (time, phase, text, {"geo.altitude": ...})
```

- **Start values** (a dictionary of sequences, or a list of dictionaries) share the model and are the fast path.
- **Overlays** are configuration fragments merged over the configuration by the inheritance rules, one per run. They can change anything, such as a model type, but each one sets the model up again. In the benchmark that costs about as much as a short flight.
- **Outputs** are taken when a run ends. **Event outputs** are taken with every entry of the event log: the start, each phase change, each event and the end. Vectors give one column per component.
- A run that fails, or whose overlay is invalid, is marked as failed with its reason. It does not stop the other runs.
- **Threads**: `threads=0` uses all hardware threads. The results do not depend on the number of threads, and the Python lock is released while the batch runs.

In C++ the same is `Batch(config).run(variants, options)` (`flukt/sim/batch.hpp`).

## Monte Carlo

A `monte_carlo` section in the configuration describes a study:

```jsonc
"monte_carlo": {
  "runs": 1000,
  "seed": 2026,
  "dispersions": {
    "launch_elevation": { "normal": { "mean": 1.4, "sd": 0.01 } },
    "thrust_scale": { "truncated_normal": { "mean": 1.0, "sd": 0.02, "min": 0.94, "max": 1.06 } },
    "wind_speed": { "uniform": { "min": 0.0, "max": 8.0 } }
  },
  "outputs": ["time", "state.position.x", "state.position.y"],
  "event_outputs": ["geo.altitude"],
  "end_time": 600,   // each run ends here at the latest; needed if nothing else ends it
  "threads": 0
}
```

Each dispersed variable must be a stored variable. Its drawn value replaces the variable's `"initial"` for that run.

Every run also gets a seed of its own for its random numbers, such as those of turbulence and sensors (`random.seed`, derived from the study's seed and the run's number). The results list it with the drawn values, so that a run can be repeated on its own.

A configuration that flies a vehicle file can also draw the vehicle's own uncertainties: `"vehicle_uncertainties": true` (or a list of the vehicle's parameters) adds a dispersion around each parameter's value, unless the study disperses that parameter itself (`vehicles.md`). `examples/monte_carlo_rocket.jsonc` draws the rocket's thrust and drag this way.

Run the study from the command line or from Python:

```sh
flukt monte-carlo examples/monte_carlo_rocket.jsonc --runs 5000 --seed 7 --out results
```

```python
study = flukt.Model.from_file("examples/monte_carlo_rocket.jsonc").monte_carlo(runs=5000, seed=7)
study["samples"]["thrust_factor"]   # the drawn values, per run
study["outputs"]["launch.slant_range"]
```

The command writes `<name>.monte_carlo.json` (one row per run: its index, status, end time, the drawn values, the outputs and the status message), `<name>.monte_carlo_events.json` (one row per event log entry of every run) and the resolved configuration. With `--format csv`, `parquet` or `mat` the tables are written in that format instead (`results.md`); Parquet suits large studies. The tables carry the units of the outputs, the software version, the provenance, and the number of runs and the seed in their notes.

**Reproducibility.** The random numbers come from xoshiro256**, seeded through splitmix64 from the seed and the run's index. The normal distribution uses the polar method, and the truncated normal uses rejection. Every step is specified exactly, so run *i* draws the same values on every platform, with every compiler and any number of threads. A single run can be repeated on its own with `sample_run(dispersions, seed, i)` in C++, or by starting a simulation from that run's samples.

## Optimisation

Flukt does not optimise; it is the simulation inside an optimiser. The optimiser can drive it in three ways.

**Single shooting.** The parameters are stored variables (initial conditions, pitch program nodes, burn times), and each candidate is one complete run. The objective and the constraints are read from the outputs. Population-based methods can run a whole generation as one batch. `examples/optimize_launch_to_orbit.py` does this. It optimises the pitch program of a made-up two-stage launcher into a 200 km orbit with SciPy's differential evolution, using one batch per generation, and polishes the result with Nelder–Mead. About 6600 flights take about a second.

**Multiple shooting.** The trajectory is split into segments whose starting states are optimisation variables, and the optimiser makes the segments meet. For each segment, call `set_state(y)` and `restart(t, phase)`, then `advance_to(t_end)` and read `state()`. The defects are the differences from the next segment's starting state.

**Collocation.** The optimiser chooses the states at the collocation points itself and needs only the equations of motion. `derivative(t, y)` gives the time derivative of the state at any time and state in the current phase, without changing the simulation. `state_names()` names the components.

Practical points:

- An adaptive integrator makes the objective slightly noisy, at the level of its tolerance. For finite-difference gradients, tighten the tolerance (`"integrator": {"rtol": ..., "atol": ...}`) and choose difference steps well above it.
- End conditions and events are located where their condition becomes true, not at the end of an integration step. An objective read at a cutoff, such as the remaining mass when the orbit is reached, is therefore smooth in the parameters.
- A cost that is continuous at the constraint boundary helps every optimiser. The launch example uses minus the remaining propellant when the orbit is reached, and the shortfall in periapsis altitude when it is not; both are zero at the boundary.

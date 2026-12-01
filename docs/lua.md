# Lua scripting

Expressions are the right tool for formulas. Lua is for what expressions cannot do well: logic with several branches, loops, and actions that react to what happens during a flight. Flukt bundles Lua 5.5 and compiles it in by default (build option `FLUKT_WITH_LUA`).

`examples/lua_recovery.jsonc` and `examples/lua/recovery.lua` show every part of this page in one flight.

## Scripts

Scripts are named under `run.lua.scripts`. Each one is a file, or code written in the configuration:

```jsonc
"run": {
  "lua": {
    "scripts": {
      "recovery": "lua/recovery.lua",                       // relative to this file
      "helpers": { "code": ["function twice(x) return 2 * x end"] }
    },
    "libraries": ["os"]                                     // only if needed, see below
  }
}
```

- The scripts run in the order of their names, once when a run starts. They should mostly define functions; code at the top level runs again for every run.
- Scripts are named rather than listed so that included files can each bring their own: the named scripts of all files are merged. A file name in an included file is relative to that file.
- `code` can be one string or a list of lines.

## Definitions

Any variable or model parameter can be defined by a Lua function, like a number, an expression or a table:

```jsonc
"drag": { "type": "drag_only", "cd": { "lua": "body_cd", "inputs": ["aero.mach"] } }
```

- `lua` is the name of a function defined by the scripts (`"body_cd"`, or `"aero.cd"` for a function in a table), or a function written in place: `"function(mach) return 0.3 + 0.1 * mach end"`.
- The function receives the values of `inputs` as arguments, in order. A vector gives three arguments.
- It returns a number. `true` and `false` count as 1 and 0.
- It must be a pure function of its inputs. It is called at every stage of the integrator, including trial points that are thrown away. When its inputs do not change during a phase, it is called only once, when the phase starts. It cannot read other variables or assign anything: list what it needs under `inputs`.

A phase can end, or an event fire, when a Lua value crosses a threshold. Define a variable with Lua and use it in the condition:

```jsonc
"variables": { "ready": { "lua": "main_chute_ready", "inputs": ["geo.altitude", "state.velocity.z"] } },
"phases": [ { "name": "drogue", "until": "ready > 0.5" } ]
```

The moment is located as precisely as for any other condition, also for a function that returns true or false.

## Actions

Actions are functions without arguments that run at particular moments and may read and assign variables:

| Where | Key | When it runs |
|---|---|---|
| An event | `"lua": "on_apogee"` | When the event fires, after its `set` assignments |
| A phase | `"lua_at_start": "open_drogue"` | When the phase begins, after its `at_start` assignments |
| A phase | `"lua_at_end": "log_burnout"` | When the phase ends by its own `until` condition (not when a stop condition ends the run) |
| `setup` or a phase | `"lua_after_step": "track_max_q"` | At the end of every integration step |

`lua_after_step` is a setting, inherited by later phases like other settings; `null` turns it off. It runs after any event or phase change that the step caused, with the setting of the phase the simulation is then in, and not after the step that ends the run. How often it runs depends on the step size; set `"integrator": {"max_step": ...}` if it must look at the flight often enough.

## The flukt table

Scripts use these functions to work with the simulation:

| Function | What it does | Where |
|---|---|---|
| `flukt.variable(name)` | A handle to a variable. Look handles up once, at the top level of a script, and use them in actions: faster than names. | Anywhere |
| `flukt.get(v)` | The values of a variable, given by handle or name: one number, or three for a vector. | Actions |
| `flukt.set(v, ...)` | Assigns a stored variable (`{"initial": ...}`): one number, or three for a vector. | Actions |
| `flukt.time()`, `flukt.phase()` | The time, and the name of the current phase. | Actions |
| `flukt.log(text)` | Adds an entry to the event log. | Actions |
| `flukt.stop(reason)` | Ends the run, as finished, when the action returns. | Actions |
| `flukt.version` | The version of Flukt. | Anywhere |

Assignments take effect for the simulation when the action returns, as one jump, like one-time assignments: the integration restarts from the new values. Within the action, a variable just assigned reads back its new value, but values computed from it still show what they were before.

A configuration whose only end is a `flukt.stop` in an action is accepted by `run()`. If the action never stops it, the run ends at the step limit (`run.max_steps`) with an error.

## The sandbox and the libraries

The libraries `base`, `math`, `string` and `table` are always open. `utf8`, `coroutine`, `io`, `os`, `package` and `debug` are opened only when listed under `run.lua.libraries`. Each library costs time when a run starts, so only list what the scripts use.

Without `io`, `dofile` and `loadfile` are removed, so scripts cannot read files. Without `debug`, `load` accepts only text, not compiled chunks, which could crash the program if malformed.

## Errors

Mistakes are reported where they are made:

- At setup, as configuration errors: syntax errors (with the script's line), errors while a script loads, functions that do not exist, unknown variable names and unknown libraries.
- During a run, an error in a Lua function ends the run as failed, with Lua's message and its line. This includes a function that returns something other than a number, and calling `flukt.get` or `flukt.set` in a definition. In Python, this raises `flukt.SimulationError`.

## Every run starts afresh, and repeats exactly

Each run has its own Lua state, so batches and Monte Carlo studies can run Lua on several threads. A new run, `initialize()`, a copy of a simulation (`clone()` in Python) and a restored one (`analysis.md`) all start a new state and run the scripts again. Values kept in Lua globals therefore do not carry over to a copy. Anything a copy must keep belongs in a stored variable.

Runs repeat exactly. Lua's string hashing uses a fixed seed, and `math.random` starts from the same seed in every run. Random inputs that should differ between Monte Carlo runs can start from the run's own seed, which each run of a study has (`random.seed`, from `run.seed`): `math.randomseed(flukt.get("random.seed"))` in an action. Turbulence and sensors draw from it too (`turbulence.md`, `sensors.md`).

## Cost

Measured with the benchmark (`flukt_benchmark`, Clang, on the development machine):

| | |
|---|---|
| One call of a Lua function in a definition | 35 to 40 ns |
| Starting a run's Lua state (only when the configuration uses Lua) | 15 to 20 µs |

For comparison, the flat-Earth benchmark flight takes about 55 µs with about 500 evaluations. A Lua definition that is needed at every stage therefore adds about 20 µs to that flight, and starting the Lua state about as much again. Realistic flights are longer, and the cost is proportionally smaller.

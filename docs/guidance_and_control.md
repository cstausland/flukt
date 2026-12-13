# Guidance and control

A flight computer does not act continuously. It samples, computes, and holds its commands until it runs again. Flukt models it that way. A **controller** runs at chosen times, reads any variable, and assigns stored variables (its commands). The commands then hold until it runs again. **Actuators** turn those commands into the positions of fins, nozzles or valves, with their own dynamics. Several vehicles, or a vehicle and the outside world, interact through the **host program**, which steps their simulations together.

Two examples show it all:

- `examples/controlled_rocket.jsonc`: a rocket whose pitch autopilot (a PID controller) moves its fins through an actuator to follow a pitch program.
- `examples/camera_drone.py`: a drone that films the parachute descent of `examples/lua_recovery.jsonc`. Two simulations are stepped together, and the drone's controller keeps it beside the rocket.

## Controllers

Controllers are settings under `controllers`, in `setup` or a phase:

```jsonc
"controllers": {
  "autopilot": {
    "type": "pid", "rate": 100,
    "measurement": "body.pitch", "setpoint": "pitch_program",
    "kp": 1.0, "ki": 3.0, "kd": 0.1, "min": -0.25, "max": 0.25,
    "output": "fin_command"
  }
}
```

Sensors (an IMU, a GNSS receiver, a barometric altimeter, a star tracker) are controller types too: they measure the flight with their errors for the others to read (`sensors.md`).

Each controller is one of three kinds:

| Key | The controller is |
|---|---|
| `"type"` | A controller type registered in C++, such as the built-in `pid`, with its parameters |
| `"lua"` | A Lua function: a name from the scripts, or a function written in place (see `lua.md`) |
| `"callback"` | A function of the host program, in C++, Python or MATLAB (see below) |

**When it runs.** `"rate"` (runs per second) or `"period"` (seconds between runs) sets the schedule; one of them is required.
- A controller runs as soon as it becomes active: at the start of the run, or when a phase begins in which it is active and was not active before. It then runs at its schedule.
- A Lua function or callback may return the time until it should run next, which replaces the schedule from then on. Returning nothing keeps the schedule.
- The integrator stops exactly at every run.

**What it sees and does.**
- A controller reads any variable and assigns stored variables (`{"initial": ...}`). Its assignments take effect together, as one jump, when it returns. They hold until something assigns them again, and the integration restarts from there.
- Controllers due at the same time run in name order. Each sees what those before it assigned, but values computed from those assignments are updated only after all have run.
- A recorder row at the time a controller runs shows the values from before it ran; its assignments appear from the next row on.
- A controller can end the run (`flukt.stop` in Lua, `stop` in C++ and Python).

**Phases.** Controllers are settings, so later phases inherit them. Switch one off in a phase with `"active": false`; the schedule of a controller that stays active carries on across phase changes. When the run ends, controllers due at that moment do not run.

## The PID controller

The built-in `pid` controller runs, each time, with `e = setpoint - measurement` and `dt` the time since its previous run:

```
integral += ki * e * dt
output = feedforward + kp * e + integral - kd * (measurement - previous measurement) / dt
```

- `output` is limited to `[min, max]` when given. While it is limited, the integral does not grow further in that direction (anti-windup).
- The derivative acts on the measurement, so a step in the setpoint gives no kick.
- On its first run `dt` is zero: no integral and no derivative.
- Until its measurement is first a number, it waits: its runs change nothing. A sensor's outputs are not a number before its first sample, and a controller reads definitions such as its measurement as they were computed before the controllers due at that moment ran, so one that starts together with its sensor sees the first sample on its second run.

| Parameter | Default | Meaning |
|---|---|---|
| `measurement` | required | The value to control |
| `setpoint` | 0 | The value it should have |
| `kp`, `ki`, `kd` | 0 | Gains |
| `feedforward` | 0 | Added to the output |
| `min`, `max` | none | Output limits |
| `output` | required | The stored variable that receives the output |

The parameters are definitions like any other: a gain can be an expression or a table, for example of `aero.dynamic_pressure`, to schedule it. The controller keeps its memory in stored variables (`<name>.integral`, `<name>.previous_measurement`, `<name>.previous_time`). Copies of a simulation, and its recordings, therefore include them.

## Actuators

An actuator is a model of type `actuator`. Its position follows its `command`:

| `order` | Dynamics | Parameters |
|---|---|---|
| 1 (default) | A first-order lag: d(position)/dt = (command − position) / `time_constant` | `time_constant` |
| 2 | A damped second-order system: d(velocity)/dt = `natural_frequency`² (command − position) − 2 `damping` `natural_frequency` velocity | `natural_frequency`, `damping` |

- **Limits.** `rate_limit`, `min` and `max` are optional.
  - The command is first limited to `[min, max]`.
  - A first-order actuator moves no faster than `rate_limit` and never leaves `[min, max]`.
  - A second-order actuator's velocity stops growing once it reaches `rate_limit`, but only its command is limited to `[min, max]`. With damping below 1 its position can overshoot a limit; see `simplifications.md`.
- **States.** The position (and, for order 2, the velocity) are integrated states of the model: `<name>.position` and `<name>.velocity`. `<name>.rate` is the rate of the position. The starting position is the option `initial` (default 0).
- **Switched off.** While the actuator is off (`"active": false`) its states hold.

## Callbacks: functions of the host program

The program that sets a configuration up can supply functions, named in the configuration with `"callback"`:

- as a definition, `{"callback": "drag_coefficient", "inputs": ["aero.mach"]}`: called with the inputs' values, returns a number;
- as a controller, `{"callback": "guidance", "rate": 10}`: called with a context to read and assign variables, returns the time until it runs next, or nothing.

In Python, pass a dictionary of functions; each serves in whichever role the configuration uses it:

```python
def guidance(c):                       # c is a flukt.ControllerContext
    error = c.get("target_altitude") - c.get("geo.altitude")
    c.set("climb_command", 0.1 * error)

sim = flukt.Simulation.from_file("config.jsonc", callbacks={"guidance": guidance})
```

The context offers `time`, `phase`, `get(name)`, `set(name, value)`, `log(text)` and `stop(reason)`, and is valid only during the call. In C++, fill a `flukt::Callbacks` and pass it in `SetupOptions::callbacks`. A C++ controller type can also be registered with `ModelRegistry::add`, as the built-in `pid` is.

Python functions run with Python's global lock, which runs release otherwise. Batches with Python callbacks therefore work on several threads, but the Python parts run one at a time. An exception in a callback ends the run with its message (`flukt.SimulationError` in Python).

In MATLAB, pass a struct of function handles, `flukt.Simulation.fromFile("config.jsonc", Callbacks=struct("guidance", @guidance))`; the context is a `flukt.ControllerContext` with `Time`, `Phase` and the same methods. MATLAB runs on one thread, so batches with MATLAB callbacks run their flights one after the other, and a group that steps its members on threads cannot call them (`matlab.md`).

## Several vehicles: stepping simulations together

Flukt simulates one rigid body per simulation. Bodies that interact are separate simulations. A group (`groups.md`) steps them together, passes values between them and computes their relative geometry, from a group file. A host program can also do it by hand:

```python
rocket = flukt.Simulation.from_file("examples/lua_recovery.jsonc")
drone = flukt.Simulation.from_file("examples/camera_drone.jsonc")
t = 0.0
while rocket.running:
    drone.set("target_position", rocket.get("state.position"))   # what the drone is told
    t += 0.1
    rocket.advance_to(t)
    drone.advance_to(t)
```

`set` assigns a stored variable between steps; the value holds until it is set again, exactly like a controller's output. `examples/camera_drone.py` is the complete program. How often values are exchanged is the host's choice. Each exchange restarts the integration of the receiving simulation, so very frequent exchanges cost time.

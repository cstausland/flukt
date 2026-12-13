# FMUs: Flukt in Simulink and other tools

A Functional Mock-up Unit (FMU) is the standard way to hand a simulation model to another tool: Simulink (its FMU block), Dymola, OpenModelica, Simcenter Amesim, FMPy and the many others that import FMUs. `flukt fmu` packs a configuration into one, for co-simulation, in FMI version 2.0 or 3.0:

```sh
flukt fmu f16.jsonc --fmi 3 --inputs f16_control.altCmd --outputs geo.altitude,aero.airspeed,body.pitch
```

```python
flukt.export_fmu("f16.jsonc", "f16.fmu", fmi_version=3, inputs=["f16_control.altCmd"],
                 outputs=["geo.altitude", "aero.airspeed", "body.pitch"])
```

In C++, `flukt::export_fmu` (`include/flukt/io/fmu.hpp`) does the same, and in MATLAB `flukt.exportFmu` (`matlab.md`); `examples/matlab/simulink_fmu.m` builds a Simulink model around the F-16's FMU and runs it.

The FMU holds the configuration, every file it reads (tables, vehicle files, Lua scripts, gravity fields, ephemerides) and the plugins its types come from (`plugins.md`), and Flukt itself, compiled for the platform the FMU was made on. It needs nothing else: not Flukt, not Python, not the files on the disk.

## Its variables

| Kind | What it is | In the FMU |
|---|---|---|
| `--inputs` | Stored variables, or components of them, that the importing tool sets between steps: a command, a disturbance, a value from another model | `input`, continuous; its start value is the configuration's |
| `--parameters` | Stored variables the tool may set before the run starts, such as a launch angle; the initial state may use them | `parameter`, fixed |
| `--outputs` | Any variables the tool reads; vectors become their components (`state.velocity.x`, `.y`, `.z`). Without `--outputs`, those of the configuration's first recorder | `output`, continuous |

Each variable has its unit (`units.md`) and description, and the units are defined with their SI base units, so that a tool can check and convert them. Names are Flukt's (`geo.altitude`). FMI 3.0 has the time as its independent variable.

## How it runs

Each instance of the FMU is one run of the configuration. The tool calls a step from time t to t + h; the FMU runs the simulation to t + h exactly, with Flukt's own integrator and tolerances, stopping at events and phase changes inside the step as Flukt always does. An input holds the value the tool set until the next step: set it again for every step to follow a signal. When the run ends (a stop condition, or the end of the last phase) inside a step, the FMU says so: in FMI 2.0 the step returns `fmi2Discard` and `fmi2Terminated` is true, with the time it ended; in FMI 3.0 `terminateSimulation` is true, and the step returns early at that time if the tool allows early returns. A run that fails returns an error, with Flukt's message in the tool's log.

The FMU's time is the tool's: with a start time other than zero, the configuration's time 0 is at the tool's start time. The tool's tolerance is not used; the configuration sets the integrator's (`integrator`, `user_guide.md`). `--step` and `--stop-time` suggest a step size and an end time to the tool (its default experiment).

## Limits

- Co-simulation only. Model exchange, where the importing tool integrates the equations, would leave Flukt's event handling, phases and controllers to it.
- The FMU's binary is for the platform it was made on (win64, linux64, darwin64; x86_64-windows and the like in FMI 3.0): make the FMU on each platform it is to run on.
- Variables are real numbers. The FMU's state cannot be saved and restored by the tool, and it gives no derivatives of its outputs.
- An FMU is made by the command-line program, Python or MATLAB, which find the FMU library `flukt_fmu` next to the program (`--binary` or `FLUKT_FMU_BINARY` name another), not in the browser.

## How the FMUs are checked

`tests/python/test_fmu.py` makes FMUs of FMI 2.0 and 3.0 and runs them with FMPy, which shares no code with Flukt: their model descriptions follow FMI's schemas, FMPy's checks find no problem, and the outputs at every step are those of the same run in Flukt, bit for bit, to the landing, which the FMU reports as the end of the run. An input changed at every step and a parameter set before the start give, at every step, what Flukt gives with the same values set at the same times. An FMU of the airbrake example carries its plugin and runs it; an FMU made from the command line flies the F-16 level. In Simulink's FMU block (`tests/matlab/simulink_fmu_check.m`, run in CI with MATLAB R2022b and the newest release on Linux and Windows), FMUs hold the F-16's altitude for 10 s, and climb 100 ft when the input tells the autopilot to (`examples/matlab/simulink_fmu.m`): of FMI 2.0 in both releases, of FMI 3.0 in the newest. Simulink in R2022b runs FMUs of FMI 1.0 and 2.0 only.

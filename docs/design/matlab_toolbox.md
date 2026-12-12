# A MATLAB toolbox

Design note, December 2026, for review: Flukt as a MATLAB toolbox, installed with a double-click, without Python.

## Why

MATLAB and Simulink are where much of guidance, navigation and control work is done. Flukt can already be reached from them:
- **MAT files.** Results in MAT files load with `load`.
- **Parquet files.** `parquetread` reads them.
- **FMUs.** They bring a configuration into Simulink.
- **Python.** MATLAB can call Flukt's Python package through `py.`.

The last is the only way to drive Flukt from MATLAB code, and it is where people give up. MATLAB supports only some Python versions, each release its own, and the environment must be set up before `py.flukt` works. A toolbox removes that step: one `.mltbx` file, opened in MATLAB, and `flukt.Simulation` works.

## Where it lives

The toolbox is a way into Flukt, as the Python package, the C interface and the JavaScript module are. It lives with them in this repository, in `bindings/matlab`, and not in a repository of its own:

- **It changes with Flukt's interfaces.** When an interface changes, the MATLAB side changes in the same commit.
- **CI tests it on every change**, as it tests the others.
- **It is released with Flukt**, with the same version: each GitHub Release gets `flukt-<version>.mltbx` next to the wheels on PyPI.

The build makes it optional (`FLUKT_BUILD_MATLAB`, off by default), so that building Flukt needs MATLAB only for those who ask for the toolbox.

WebFlukt and Rigg are separate repositories because they are applications that use Flukt, with releases of their own. The toolbox is not.

## What it offers

The same as the Python package, in MATLAB's terms:

```matlab
model = flukt.Model.fromFile("examples/six_dof_rocket.jsonc");
sim = model.simulation();                  % or flukt.Simulation.fromFile(...)
sim.run();
r = sim.results("trajectory");             % a table, with units in r.Properties.VariableUnits
plot(r.("launch.downrange"), r.("geo.altitude"))

sim = model.simulation(struct("launch_elevation", 1.3));   % stored variables of this run
sim.advanceTo(10); sim.get("geo.altitude"); sim.set("chute_open", 1);

study = model.monteCarlo(Runs=1000, Seed=7);   % samples and outputs as tables
lin = sim.linearize(Inputs=[...], Outputs=[...]);   % matrices and modes; an ss object if
                                                    % the Control System Toolbox is installed
```

- **Classes.** `flukt.Model`, `flukt.Simulation` and `flukt.Group`, as handle classes. The functions `flukt.readVehicle`, `flukt.checkVehicle`, `flukt.convert`, `flukt.version` and `flukt.download`.
- **Names follow MATLAB's conventions:** `fromFile`, `advanceTo`, `monteCarlo`, with options as name-value arguments.
- **Results are tables.** Each column is named as the variable is (`r.("geo.altitude")`) and carries its unit. Studies give a table of samples and one of outputs.
- **Errors.** Flukt's errors become MATLAB errors. The identifier says the kind (`flukt:config`), and the message says where in the file and what to do, as everywhere else.
- **The program and FMUs.** The toolbox carries the `flukt` program and the FMU libraries, as the Python package does. `flukt.run("file.jsonc")` runs the program, and `flukt.exportFmu` packs a configuration into an FMU for Simulink.
- **MATLAB functions as callbacks.** A controller or a variable can be a MATLAB function, as it can be a Python function. A configuration names it (`{"callback": "schedule"}`), and the simulation is given the function handles. They run on MATLAB's own thread. A study that uses them runs its flights one after the other, since MATLAB cannot be called from Flukt's worker threads. Studies without callbacks use all cores.
- **Documentation.** `help flukt.Simulation` works, and `docs/matlab.md` is the guide. MATLAB versions of the examples' Python scripts go in `examples/matlab`.

**Simulink.** The FMUs already cover it, through Simulink's FMU block. A Simulink block of Flukt's own (an S-function) would come later, only if the FMU block falls short.

## How it is built

**One compiled extension (a MEX file) per platform.** It is written in C++ against MATLAB's C++ interface for MEX files (the MATLAB Data API). It links Flukt's C++ library in, as the Python module does: the Python module is the pattern, and much of its code carries over.

It is not built on Flukt's C interface: that interface has no batches or Monte Carlo studies. The MATLAB classes are thin. They hold the handle of a C++ object in the MEX file and call it, and the MEX file frees the object when MATLAB deletes it.

**Platforms:**
- Windows (`mexw64`), built with MSVC;
- Linux on x86-64 (`mexa64`);
- macOS on Apple silicon (`mexmaca64`).

These are MATLAB's platforms today, since R2026a no longer runs on Intel Macs. They are also the platforms of Flukt's wheels, less Linux on ARM, where MATLAB does not run.

**MATLAB releases.** A MEX file built with one release runs in later ones. Building with the oldest release supported sets the floor. Proposed: **R2023b**, the first that runs natively on Apple silicon. That is three years of releases.

**Linux.** MATLAB on Linux loads its own copy of the C++ runtime library, often older than the compilers that build C++20. A MEX file built with a newer GCC can then fail to load. The MEX file links the C++ runtime in (`-static-libstdc++`) and hides its symbols. Flukt's other libraries (Lua, ERFA, GeographicLib and the rest) are linked in with hidden symbols already.

**Packaging.** MATLAB's `matlab.addons.toolbox.packageToolbox` with `ToolboxOptions` writes the `.mltbx`. It records:
- a fixed identifier;
- the version, Flukt's;
- the platforms;
- the oldest MATLAB release it works with.

One toolbox holds the MEX files of all three platforms, so the same file installs everywhere.

## Testing and CI

MathWorks provides MATLAB for GitHub's hosted runners (`matlab-actions/setup-matlab`, R2021a and later, on Linux, Windows and macOS). For public repositories, its actions that run MATLAB license all products, except those that turn MATLAB code into other code (MATLAB Coder and Compiler), which the toolbox does not need.

One sentence in MathWorks' terms needs checking first: "Public project and MATLAB batch licensing do not support external language interfaces, including MATLAB Engine APIs for Python, Java, .NET, COM, C, C++, and Fortran". Its examples are the interfaces that call MATLAB from other languages. MEX files call the other way, and the sentence does not say whether they are included.

The first step is therefore a small trial. A workflow installs MATLAB on all three runners, compiles a MEX file of a few lines, calls it from MATLAB, and packages a toolbox.

- **If MEX files run under the public-project licence:** CI builds the toolbox and runs its tests on every push, as the other interfaces are tested.
- **If they don't:** the build still works, since compiling a MEX file needs MATLAB's headers and libraries, not a licence. The tests then run on a computer with a MATLAB licence, before each release.

The tests (`tests/matlab`, MATLAB's unit test framework) check that:
- the examples run and give the same results as the Python package, bit for bit, since both run the same C++ code;
- results, studies, linear models, groups, errors and callbacks come through as described;
- a toolbox built in CI installs and runs.

## Releasing

The release workflow builds the toolbox after the wheels and attaches it to the GitHub Release. Two optional steps would make it easier to find:

- **MATLAB File Exchange.** File Exchange can follow a GitHub repository's releases, so each release appears there, and in MATLAB's Add-On Explorer, without uploads by hand. It needs a MathWorks account to link the repository once.
- **MATLAB Online.** The toolbox can declare that it works there too, if its MEX file for Linux runs in MATLAB Online. The trial should check this.

## The plan

One milestone (30) in three parts, each tested and pushed:

1. **The trial** above, and the decision on testing in CI.
2. **The toolbox.** The MEX file and the classes, results as tables, studies, linear models, groups, errors, the program and FMU export, and the tests.
3. **Callbacks in MATLAB, and the release.** MATLAB functions as controllers and variables. The packaging, the release workflow, `docs/matlab.md`, the MATLAB examples, and the README.

## Questions

1. **Your MATLAB.** Do you have MATLAB on your computer, and which release? It would let the toolbox be tried on Windows before CI is set up, and run the tests if CI cannot.
2. **The oldest MATLAB release: R2023b?** An older floor reaches more companies that update slowly. It needs a build on an older release, and on macOS it is not possible before R2023b.
3. **File Exchange:** link the repository's releases to File Exchange from your MathWorks account, after the first release with a toolbox?
4. **What goes in the first release:** everything above (recommended), or the toolbox without MATLAB callbacks first, with callbacks in a later release?

# A MATLAB toolbox

Design note, December 2026: Flukt as a MATLAB toolbox, installed with a double-click, without Python. Reviewed: the decisions are under "Decisions" at the end, and the trial's results under "The trial".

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

- **Classes.** `flukt.Model`, `flukt.Simulation` and `flukt.Group`, as handle classes, and `flukt.LinearModel`. The functions `flukt.run`, `flukt.exportFmu`, `flukt.readVehicle`, `flukt.checkVehicle`, `flukt.convert`, `flukt.magneticField`, `flukt.readJsonc`, `flukt.example`, `flukt.version` and `flukt.download`.
- **Names follow MATLAB's conventions:** `fromFile`, `advanceTo`, `monteCarlo`, with options as name-value arguments.
- **Results are tables.** Each column is named as the variable is (`r.("geo.altitude")`) and carries its unit. Studies give a table of samples and one of outputs.
- **Errors.** Flukt's errors become MATLAB errors. The identifier says the kind (`flukt:config`), and the message says where in the file and what to do, as everywhere else.
- **What the program does, and FMUs.** `flukt.run("file.jsonc")` runs a configuration or group file as `flukt run` does, and `flukt.download` fetches data files as `flukt download` does, both inside MATLAB through the MEX file. The toolbox carries the FMU libraries, and `flukt.exportFmu` packs a configuration into an FMU for Simulink. It does not carry the `flukt` program (0.5.x did; see "No program" below).
- **MATLAB functions as callbacks.** A controller or a variable can be a MATLAB function, as it can be a Python function. A configuration names it (`{"callback": "schedule"}`), and the simulation is given the function handles. They run on MATLAB's own thread. A study that uses them runs its flights one after the other, since MATLAB cannot be called from Flukt's worker threads. Studies without callbacks use all cores.
- **Documentation.** `help flukt.Simulation` works, and `docs/matlab.md` is the guide. MATLAB versions of the examples' Python scripts go in `examples/matlab`.

**Simulink.** The FMUs already cover it, through Simulink's FMU block (Simulink Extras, FMU Import), which the trial checked: it runs Flukt's FMUs in R2022b and R2026b, on Linux and Windows. R2022b's block runs FMI 1.0 and 2.0 only: it loads an FMU of FMI 3.0 with a warning and holds the F-16 level, but when the input changes the run goes wrong (in `examples/matlab/simulink_fmu.m` the F-16 sinks to 8141 ft instead of climbing to 10113 ft). The newest release runs both versions. A Simulink block of Flukt's own (an S-function) would come later, only if the FMU block falls short.

## How it is built

**One compiled extension (a MEX file) per platform.** It is written in C++ against MATLAB's C++ interface for MEX files (the MATLAB Data API). It links Flukt's C++ library in, as the Python module does: the Python module is the pattern, and much of its code carries over.

It is not built on Flukt's C interface: that interface has no batches or Monte Carlo studies. The MATLAB classes are thin. They hold the handle of a C++ object in the MEX file and call it, and the MEX file frees the object when MATLAB deletes it.

**Callbacks.** The MATLAB Data API hands a function handle to C++ as an object that C++ cannot call (`HANDLE_OBJECT_REF`). So the MEX file calls a MATLAB function of the toolbox by name instead (`feval`), and that function calls the handle that the simulation was given:
- `fromFile` and the other constructors give the handles to the private function `callbackTable`, which keeps them in a table and returns a number for them and their names. The MEX file sets the configuration up with a C++ function for each name, which calls `callbackTable` with that number, the callback's place among the names, and its inputs (a definition) or a context (a controller).
- The models and simulations that use the handles share one C++ object that holds the number. When the last of them goes, the number is queued, and at the end of every call to the MEX file `callbackTable` forgets the handles. While it holds any, it is locked in memory (`mlock`), so that `clear functions` cannot lose them.
- A controller is given a `flukt.ControllerContext`, with `Time`, `Phase` and the number of a C++ context that exists only during the call; its methods call the MEX file with that number. A controller that returns nothing keeps its rate. The MEX file checks what comes back: a definition must give one real number, a controller a number or nothing.
- MATLAB can only be called on its own thread. Batch runs and Monte Carlo studies of a model or group given callbacks run on one thread, and a callback called on another thread (a group stepping its members on threads) fails with a message that says to use one.
- A callback may call the MEX file again, to run another simulation, but not use an object that the call it is inside is using: that object is busy until the call returns. A model is held by shared ownership, so that deleting it from a callback does not pull it from under the run.
- A call from C++ to MATLAB and back takes about 0.13 ms (R2022b, Windows): a definition costs about 0.14 ms per evaluation, a controller about 0.25 ms per run, against 3 µs for the built-in PID.

**Platforms:**
- Windows (`mexw64`), built with MSVC;
- Linux on x86-64 (`mexa64`);
- macOS on Apple silicon (`mexmaca64`).

These are MATLAB's platforms today, since R2026a no longer runs on Intel Macs. They are also the platforms of Flukt's wheels, less Linux on ARM, where MATLAB does not run.

**MATLAB releases.** A MEX file built with one release runs in later ones. Building with the oldest release supported sets the floor: **R2022b** on Windows and Linux, and **R2023b**, the first that runs natively on Apple silicon, on macOS.

**Linux.** MATLAB on Linux loads its own copy of the C++ runtime library, often older than the compilers that build C++20. A MEX file built with a newer GCC can then fail to load. The MEX file links the C++ runtime in (`-static-libstdc++`), and MATLAB's export map hides every symbol but MATLAB's five entry points. It is built in the image of the Linux wheels (manylinux_2_28), so it needs glibc 2.26 or later and no other libraries than MATLAB's (`libMatlabDataArray`, `libmex`) and the C library.

**Windows.** MATLAB loads its own `msvcp140.dll`, the C++ runtime, older than the one current Visual Studio builds against (R2022b's is 14.29). Visual Studio 2022 17.10 and later construct `std::mutex` in a way that crashes in an older runtime, the first time a mutex is locked. Every Windows build of Flukt defines `_DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR`, which keeps the constructor that works with every runtime: FMUs and the Python module are loaded into other programs too.

**macOS.** The MEX file needs macOS 13.3 or later, as the wheels do. It links only MATLAB's two libraries and the system's: `matlab_add_mex` also links MATLAB's engine library, which a MEX file does not use and which MATLAB R2026b does not have where R2023b had it, so the linker leaves out the libraries not used (`-dead_strip_dylibs`). No MEX file carries a search path to the MATLAB it was built with.

**Packaging.** MATLAB's `matlab.addons.toolbox.packageToolbox` with `ToolboxOptions` writes the `.mltbx`. `ToolboxOptions` came in R2023a, so the newest MATLAB packs the toolbox, and the toolbox declares R2022b as the oldest release it works with. It records:
- a fixed identifier;
- the version, Flukt's;
- the platforms (in R2026b: `Win64`, `Glnxa64`, `Mac` and `MatlabOnline`);
- the oldest MATLAB release it works with.

One toolbox holds the MEX files of all three platforms, so the same file installs everywhere. `bindings/matlab/package_toolbox.m` packs the folders that the three builds make (`<build>/matlab/toolbox`) into `flukt-<version>.mltbx`, and declares the platforms whose MEX files are there. The toolbox carries Flukt's licence and those of the libraries built into it, as the wheels do.

**No program.** Up to 0.5.3 the toolbox also carried the `flukt` program, for `flukt.run`, `flukt.program` and `flukt.download`. It needed care of its own: a toolbox file does not keep the permission to run a program on Linux and macOS, and on Linux the program had to run without MATLAB's library path, which leads to MATLAB's older C++ runtime. And MATLAB Online does not let it run (below). From 0.6.0 the MEX file does what those functions need, with the library's code that the program uses, so `flukt.run` writes and shows what `flukt run` writes and shows; the toolbox is a third smaller (the three programs were 8.1 of its 21.6 MB). `flukt.program` is gone: the program's other commands have counterparts in the classes, and the guide and documentation are on GitHub. The Python package keeps the program, which is Flukt's main interface there and which the MCP server runs.

## Testing and CI

MathWorks provides MATLAB for GitHub's hosted runners (`matlab-actions/setup-matlab`, R2021a and later, on Linux, Windows and macOS). For public repositories, its actions that run MATLAB license all products, except those that turn MATLAB code into other code (MATLAB Coder and Compiler), which the toolbox does not need.

One sentence in MathWorks' terms needed checking first: "Public project and MATLAB batch licensing do not support external language interfaces, including MATLAB Engine APIs for Python, Java, .NET, COM, C, C++, and Fortran". Its examples are the interfaces that call MATLAB from other languages. MEX files call the other way, and the sentence does not say whether they are included.

The trial (below) answered it: **MEX files run under the public-project licence**, on all three runners, with R2022b, R2023b and R2026b. So CI builds the toolbox and runs its tests on every push, as the other interfaces are tested.

The tests (`tests/matlab/unit`, MATLAB's unit test framework; `tests/matlab/run_tests.m` runs them) check that:
- `flukt.run` writes the recordings that a simulation computes, bit for bit, and the files and report of `flukt run`, for configurations and groups, also for runs that fail and with callbacks; `flukt.download` knows the data files (`RunTest`);
- results, studies, linear models, sensitivities, groups, saving and restoring, and errors come through as described, with the answers that `tests/python` checks where it has them;
- MATLAB functions as definitions give what the same expression gives, bit for bit, and as controllers set, log and stop as described; errors and wrong results in them fail the run; studies with them run on one thread, and a group on threads says why it cannot; a callback cannot use its own simulation but can run another; saved runs continue with their callbacks; and nothing is kept once the simulations go (`CallbacksTest`);
- the MATLAB examples run, with their answers (`ExamplesTest`);
- a toolbox built in CI installs and runs.

`.github/workflows/matlab.yml` runs them on every push. It builds the toolbox on the three platforms with the oldest releases and tests it there, packs it with the newest release, installs the package on the three with the oldest and the newest release and tests it again, and flies the FMUs that `flukt.exportFmu` makes in Simulink (R2022b and the newest release, on Linux and Windows): level, and climbing as `examples/matlab/simulink_fmu.m` tells them to; FMI 3.0 only in the newest release. Started by hand with `pypi_fmus`, it also flies the FMUs of the newest Flukt on PyPI, to check a release.

## The trial

December 2026: a first MEX file and the script `tests/matlab/trial.m`, run by the workflow `matlab-trial.yml` and on a Windows computer with R2022b (both replaced by the toolbox and its tests in part 2). A MEX file on Flukt's C++ library runs a configuration, calls a MATLAB function as a callback, runs 20 flights on Flukt's worker threads, and turns a configuration error into a MATLAB error with the identifier `flukt:config`.

| Step | MATLAB | Result |
|---|---|---|
| Build on Linux (manylinux_2_28), Windows (MSVC), macOS (Apple Clang) | R2022b; R2023b on macOS | Built |
| Run the trial with the MATLAB it was built with | R2022b; R2023b on macOS | Passes on all three |
| Pack the three MEX files into one toolbox | R2026b, on Linux | 6.6 MB `.mltbx` |
| Install the toolbox (`matlab.addons.install`) and run the trial | R2026b | Passes on all three |
| Fly FMUs of the F-16 (FMI 2.0 and 3.0) in Simulink's FMU block | R2022b and R2026b, Linux and Windows | The altitude holds, as in FMPy |
| The same, with FMUs made by Flukt 0.3.0 from PyPI | R2022b and R2026b, Windows | R2022b crashes (the Windows runtime, above); R2026b runs them |

Three things had to change on the way, all described above: the Windows runtime (`_DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR`, for all of Flukt), MATLAB's engine library on macOS, and the platform names of `ToolboxOptions`.

**MATLAB Online**, which CI cannot run, was tried by hand with 0.5.0 to 0.5.2 (December 2026, with a free account): the toolbox installs, and its Linux MEX file runs simulations, callbacks and FMU export. The `flukt` program does not run there. With 0.5.0 the installed program was empty after the install (the only one of 124 files); 0.5.1 and 0.5.2 carried a compressed copy to unpack into `/tmp` and run instead, but tests with 0.5.2 showed what happens: MATLAB Online kills (SIGKILL, status 137) programs that do not come with it once they do more than start. The installed program arrived whole (the same checksum as in the `.mltbx`); `flukt --help` and `flukt version` finish before they are stopped, while `check`, `run`, `docs` and `schema` never do, from `/MATLAB Add-Ons` and from `/tmp` alike, and a copy of MATLAB Online's own `ls` with one byte appended was killed while it listed `/usr/lib`. It is not memory: `dd` took 1 GB in the same shell. So 0.5.3 carried the program as before, without a compressed copy, and `flukt.run`, `flukt.program` and `flukt.download` said when the program was stopped from outside (status 137, which the program never ends with itself). From 0.6.0 the toolbox runs no program (above), and everything in it works in MATLAB Online; there `flukt.download` fetches with MATLAB's `websave`, which works there too.

## Releasing

The release workflow (`release.yml`) runs `matlab.yml` as one of its jobs: it builds, tests, packs, installs and tests the toolbox again, and keeps `flukt-<version>.mltbx` as the artifact `matlab-toolbox`. The GitHub Release is made with that file attached, next to the wheels on PyPI. Two optional steps would make it easier to find:

- **MATLAB File Exchange.** File Exchange can follow a GitHub repository's releases, so each release appears there, and in MATLAB's Add-On Explorer, without uploads by hand. The maintainer links the repository once, from a MathWorks account: the Community profile, "Publish", link a GitHub repository, with the option "GitHub Releases" (MathWorks' recommendation; "Default branch" would hand out unreleased code). MathWorks' rules ("About File Exchange"):
  - the toolbox's version must be the release's, as major.minor.patch; labels such as `2-beta` are not recognised;
  - the `.mltbx` must be attached when the release is made: a release that File Exchange has taken without one is offered as the source zip;
  - licences other than BSD (here MIT) are allowed for submissions linked to GitHub.
- **MATLAB Online.** The toolbox declares that it works there, as tried (above); File Exchange gives every entry a button that opens it in MATLAB Online.

## The plan

One milestone (30) in three parts, each tested and pushed:

1. **The trial** above, and the decision on testing in CI. Done: CI tests the toolbox on every push.
2. **The toolbox.** The MEX file and the classes, results as tables, studies, linear models, groups, errors, the program and FMU export, and the tests. Done: CI builds, packs, installs and tests it.
3. **Callbacks in MATLAB, and the release.** MATLAB functions as controllers and variables. The packaging, the release workflow, `docs/matlab.md`, the MATLAB examples, and the README. Done: the next release carries the toolbox.

## Decisions

Made in review, December 2026:

1. **The oldest MATLAB release:** R2022b on Windows and Linux, R2023b on macOS (Apple silicon only).
2. **MATLAB callbacks are in the first release.** Guidance written in MATLAB, by people who know MATLAB, is much of the reason for the toolbox.
3. **File Exchange:** yes. The repository's releases are linked to File Exchange from the maintainer's MathWorks account, after the first release with a toolbox.
4. **Simulink:** through the FMU block, checked in the trial, with an example. A block of Flukt's own comes later, if the FMU block falls short.
5. **Order:** the format review first, released as Flukt 0.4.0; the toolbox after it.
6. **No program in the toolbox** (December 2026, after 0.5.3): `flukt.run` and `flukt.download` work through the MEX file, and `flukt.program` goes, so that everything works in MATLAB Online and the toolbox is smaller. Released as 0.6.0, before the toolbox was put on File Exchange.

A MATLAB R2022b on the maintainer's Windows computer runs the trial and the tests locally, besides CI.

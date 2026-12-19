# Changelog

Every change that a user of Flukt may notice: in the configuration format, the command-line program, the Python, MATLAB, C, C++ and JavaScript interfaces, and the results. Versions before 1.0 may change the format and the interfaces; each such change is listed here, with what to do about it.

## 0.6.2 (2026-12-19)

For C++ programs only: nothing changed for the command-line program, Python, MATLAB, C, JavaScript, the format or the results.

- **C++: Flukt's units are a library of their own, `flukt::units`,** which needs only the standard library, so that other programs can use Flukt's units without the rest of Flukt (`docs/cpp.md`). `flukt::flukt` links it, so nothing changes for a program that uses `flukt::flukt`. `flukt::Error` is now declared in `flukt/core/error_base.hpp`, which `flukt/core/error.hpp` includes.
- C++: `has_unit`, `without_unit` and `number_in`, which read values with units from configurations, moved from `flukt/core/units.hpp` to `flukt/core/units_json.hpp`, and `units.hpp` no longer includes the JSON header. A program that includes `<flukt/flukt.hpp>` notices nothing; one that includes `units.hpp` for these functions includes `units_json.hpp` instead.

## 0.6.1 (2026-12-15)

- The MATLAB toolbox's image is the square mark (`brand/mark`), which MATLAB File Exchange and the Add-On Explorer show in a square; it was the stacked logo, which is taller than wide. Nothing else changed.

## 0.6.0 (2026-12-15)

The MATLAB toolbox runs no program any more, so all of it works in MATLAB Online. Nothing changed for Python, C++, the format or the results.

- **Changed: in MATLAB, `flukt.run` and `flukt.download` work inside MATLAB**, through the toolbox's MEX file, instead of running the `flukt` program. `flukt.run` writes the same files and shows the same report as `flukt run`, and takes `Callbacks=` now, as the classes do; its result has `ok`, `kind`, the run's summary and `files` (a string array). A run that fails writes its files, then raises `flukt:simulation`. `flukt.download` fetches with MATLAB's `websave` (no curl needed) and checks each file before putting it in place; `flukt.download()` with an output returns the files it knows as a table.
- **Removed: `flukt.program`**, and the `flukt` program from the toolbox, which is a third smaller. The program's other commands have counterparts in the classes (`docs/matlab.md`), and the guide and documentation are on GitHub. `flukt.info()` no longer has `Program`, and the `flukt:program` error is gone.
- `run_report`, `group_report` and `warnings_report` (`flukt/sim/summary.hpp`) give the text that `flukt run` prints, and `find_data_file` and `check_data_file` (`flukt/io/downloads.hpp`) what `flukt download` checks, for C++ programs and the toolbox.

## 0.5.3 (2026-12-14)

- **MATLAB Online: the toolbox's `flukt` program does not run there, and the toolbox now says so.** Tests with 0.5.2 showed that MATLAB Online stops programs that do not come with it once they do more than start; 0.5.1 and 0.5.2 had blamed the install. Where the program is stopped from outside, `flukt.run`, `flukt.program` and `flukt.download` raise an error that says so (`flukt:program`). Simulations, callbacks and FMU export work in MATLAB Online. The compressed copy of the Linux program that 0.5.1 added is gone again, and the toolbox no longer tries the program once per session.

## 0.5.2 (2026-12-14)

- **Fixed: the MATLAB toolbox's `flukt` program works in MATLAB Online right after the install.** With 0.5.1 it was killed as it started (`flukt.run` then failed with a `jsondecode` error) until some minutes after the install. The toolbox now tries the installed program once per session and runs the packed copy where it does not run.
- `flukt.run` in MATLAB says that the program ended without its report, with its status (`flukt:program`), where it used to fail in `jsondecode`.

## 0.5.1 (2026-12-13)

- **Fixed: the MATLAB toolbox's `flukt` program works in MATLAB Online.** MATLAB Online empties the Linux program when it installs a toolbox, so `flukt.run`, `flukt.program` and `flukt.download` did nothing there (simulations, callbacks and FMU export worked). The toolbox now also carries the program compressed and unpacks it into a temporary folder when the installed one is empty.
- The MATLAB guide (`docs/matlab.md`) says how to install the toolbox in MATLAB Online, and to restart MATLAB before updating or uninstalling it.

## 0.5.0 (2026-12-13)

- **The MATLAB toolbox** (`docs/matlab.md`): `flukt-<version>.mltbx`, attached to each GitHub Release from this version on, one file for Windows, Linux and macOS that carries the program and the FMU library too. It runs Flukt's C++ library in MATLAB R2022b and later (R2023b on macOS), without Python: `flukt.Simulation`, `flukt.Model` and `flukt.Group` as in Python, with results and event logs as tables with units, batch runs and Monte Carlo studies on all cores, linear models, sensitivities, saving and restoring, MATLAB errors with identifiers (`flukt:config`, `flukt:simulation`), and the `flukt` program and FMU export (`flukt.run`, `flukt.exportFmu`). MATLAB functions serve as callbacks, as Python functions do: as definitions of variables and as controllers, given to `fromFile` and the other constructors as `Callbacks=struct("guidance", @guidance)`; a controller is given a `flukt.ControllerContext`. They run on MATLAB's thread, so studies of a model or group given them run their flights one after the other. `examples/matlab` holds MATLAB versions of four of the Python scripts, among them a launcher's pitch program optimised and a first stage's impact point, and two more: a pitch autopilot in MATLAB whose gains follow the dynamic pressure, and the F-16's FMU climbing in Simulink. From the source: `-DFLUKT_BUILD_MATLAB=ON` builds it into `<build>/matlab/toolbox` (`docs/design/matlab_toolbox.md`).
- The examples include MATLAB files (`.m`): `flukt examples` lists them and `--copy` copies them.
- Fixed: `flukt examples` ended the description of an example that needs nothing more with ` |`.

## 0.4.1 (2026-12-12)

- **Fixed: on Windows, Flukt's libraries work inside programs that have loaded an older C++ runtime** (`msvcp140.dll`) than the one they were built against, such as MATLAB R2022b, whose runtime is 14.29. Built with Visual Studio 2022 17.10 or later, the library crashed there the first time it locked a `std::mutex`: an FMU made by Flukt 0.3.0 crashes MATLAB R2022b when Simulink runs it (R2026b runs it), and 0.4.0 is built the same way. This also concerns other programs that import FMUs, and the Python module next to packages that bring an older runtime.

## 0.4.0 (2026-12-12)

The format reviewed before 1.0 (`docs/design/format_review.md`): what would be awkward to keep for all of 1.x is changed now. A file that uses an old name is told the new one.

- **Changed: three files Flukt writes carry `format_version`, `software` and `provenance`**, as results files do: `<name>.releases.json` (the records now under `"releases"`), `<name>.sensitivities.json` and the linear model of `flukt linearize`. `sim.releases`, `flukt_releases` and `sim.releases()` still give the list; only programs that read the files change. In C++: `output_document`.
- **Changed: the turbulence model's `wind_from` is `from_direction`**, as in the `horizontal` wind model.
- **Changed: a group's radar names its noise `range_noise`, `azimuth_noise`, `elevation_noise` and `range_rate_noise`** (were `range_sd` and so on), as the sensors of a configuration name white noise; `_sd` is the spread of a bias.
- **Changed: a member that joins a group on a condition takes its start values from `set`** (was `values`), as events do.
- **Changed: the buoyancy model's `center` is `center_of_buoyancy`.**
- **Changed: `magnetic` and `flukt` are reserved groups of names**: a configuration cannot define `magnetic.x` or `flukt.x`, nor name a model or controller so. `reference.md` lists the reserved groups and states the rule: every 1.x version adds built-in variables only to them. In C++: `reserved_name_groups`.
- **Attitudes as quaternions relative to the inertial or the local orbit frame**: `"attitude": {"quaternion": [w, x, y, z], "frame": "inertial"}` (or `"lvlh"`; `"ned"`, the default, as before). `euler` takes `"sequence"` (`"321"` or `"123"`), as `inertial` and `lvlh` do.
- **Rates relative to the local orbit frame**: `"angular_velocity": {"lvlh": [p, q, r]}`, so that zero holds an attitude in that frame. The frame's rotation is taken as h / r² (`simplifications.md`).
- **Events that stop the run**: `"stop": true` ends the run where the event happens, after its `set` and `lua`, and `"message"` is what the log says, as for a group's events.
- **`"kind": "configuration"`**, optional, says that a file is a configuration, as vehicle and group files say theirs.
- **`--help` on every command**: `flukt run --help` (or `-h`, or `flukt help run`) prints that command's usage. Before, most commands read `--help` as a file name.

## 0.3.0 (2026-12-12)

- **Distances along the ground from the launch point**: `launch.ground_range`, along the shortest path on the central body's ellipsoid, and `launch.downrange` and `launch.crossrange`, along and across the line that leaves the launch point at the new stored variable `launch.azimuth`. Over a flat Earth they are distances in the plane. They come from GeographicLib's geodesics, now in `third_party/geographiclib` (MIT). `launch.azimuth` is the azimuth of the starting attitude (the launch azimuth, the Euler yaw, or north for a body that starts pointing straight up). In C++: `flukt::Geodesic` (`flukt/frames/geodesic.hpp`).
- **`initial_state.launch`** gives another launch point (`position`) or direction downrange (`azimuth`) for the `launch.*` variables.
- **Changed: a released body's `launch.*` variables are measured from the launch point of the vehicle it left**, not from where it left it, so that a stage's impact is measured from the pad. A release record's `initial_state` now holds `launch`, the vehicle's launch point and azimuth; remove it to measure from the release point as before. This also changes the released body's `launch.slant_range`.
- The software named in a run's provenance includes GeographicLib's version.
- The user guide said that a body without an attitude starts level and pointing north; it starts pointing straight up, as the code has always done.

## 0.2.0 (2026-12-02)

- **The MCP server `flukt-mcp`** for AI agents, with the extra `pip install "flukt[mcp]"`: Flukt's guide, documentation, examples and reference as tools, and writing, checking and running configurations, all inside one working folder (`docs/agents.md`).
- **The skill** for AI agents (`SKILL.md`): `python -m flukt skill` prints it, `--zip` writes it for upload. This repository is a **Claude Code plugin marketplace** with the plugin `flukt`, which holds the skill and the server.
- **`--confine <folder>`** for every command of the program, for configurations that someone else wrote: every file read or written inside the folder (or read from the data folder), and Lua's `io`, `os`, `package` and `debug` libraries refused unless `--allow-lua <names>` allows them. In C++: `ConfinedFileProvider`, `is_inside` and `SetupOptions::allowed_lua_libraries`.

## 0.1.0 (2026-12-02)

The first public release.

- **Flight of one rigid body**: rockets, aircraft, balloons and airships, satellites and probes; 3-DOF and 6-DOF motion, rails and holds; phases, events, controllers and actuators; trim; the changing mass of a vehicle that burns propellant (`docs/user_guide.md`).
- **The world**: a flat Earth, the round and rotating Earth (WGS-84, IAU 2006/2000A orientation, time scales with leap seconds), the Moon, Mars and other bodies; gravity fields, third bodies, tides; the US 1976 and NRLMSISE-00 atmospheres, wind, turbulence and gusts; the Earth's magnetic field; sunlight; terrain (`docs/orbits.md`, `docs/frames_and_time.md`, `docs/spacecraft.md`, `docs/vehicle_physics.md`).
- **Configurations in JSON**, with units where wanted, expressions, tables and Lua; vehicle files apart from the scenarios that fly them; groups of vehicles flown together, which can sense each other (`docs/vehicles.md`, `docs/groups.md`, `docs/sensing.md`).
- **Studies**: batches and Monte Carlo studies on all cores, linear models and sensitivities, saving and restoring runs; results in JSON, CSV, Parquet and MAT (`docs/batch_runs_and_optimisation.md`, `docs/analysis.md`, `docs/results.md`).
- **Interfaces**: the command-line program `flukt`, Python, C, C++, JavaScript (WebAssembly), plugins in C or C++, and FMUs for Simulink and other tools.
- **For people and AI agents writing configurations**: `flukt guide`, the documentation and examples in the program (`flukt docs`, `flukt examples`), `flukt reference <name>`, `--json` on every command, a summary of every run, and warnings of what is allowed but probably not meant (`docs/writing_configurations.md`).
- **Checked** against NASA's check cases, Orekit, RocketPy, Astropy, JPL's ephemerides and published data (`docs/validation.md`); every simplification is listed in `docs/simplifications.md`.

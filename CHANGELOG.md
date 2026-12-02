# Changelog

Every change that a user of Flukt may notice: in the configuration format, the command-line program, the Python, C, C++ and JavaScript interfaces, and the results. Versions before 1.0 may change the format and the interfaces; each such change is listed here, with what to do about it.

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

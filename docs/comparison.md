# Flukt and other tools

How does Flukt compare with the tools people use for the same flights? This page sets it beside JSBSim for aircraft, RocketPy for rockets, and GMAT, Orekit and Basilisk for spacecraft, one kind of vehicle at a time: what each tool models, what it is made for, and what Flukt leaves out. It is meant to help you choose, and to say plainly where another tool goes further.

The other tools are described from their documentation and their source code, at the versions in the first table (December 2026). They change; if this page is wrong about one of them, please open an issue. Where Flukt has been compared with another tool's results, `validation.md` gives the numbers.

## The tools

| Tool | Version | Made for | Written in; used from | Licence |
|---|---|---|---|---|
| Flukt | 0.3.0 | Flights of one rigid body of any kind, in the air and in space, and the analyses around them | C++; Python, C, JavaScript (WebAssembly), the command line, FMUs | MIT |
| [JSBSim](https://github.com/JSBSim-Team/jsbsim) | 1.3.3 | The flight dynamics of aircraft (and rockets), as the physics inside flight simulators and tests of autopilot software | C++; Python, MATLAB and Simulink, FlightGear, Unreal Engine | LGPL 2.1 |
| [RocketPy](https://github.com/RocketPy-Team/RocketPy) | 1.14.0 | Rocket trajectories from the rail to the landing, with dispersion analysis | Python | MIT |
| [GMAT](https://sourceforge.net/projects/gmat/) | R2026a | Space mission design, manoeuvre optimisation and orbit determination | C++; its own script language and graphical interface, MATLAB, Python | Apache 2.0 |
| [Orekit](https://www.orekit.org/) | 14.0 | A library of space flight dynamics: propagation, orbit determination, events, frames, standard formats | Java; Python through wrappers | Apache 2.0 |
| [Basilisk](https://github.com/AVSLab/basilisk) | 2.12.2 | Spacecraft simulations with their flight software in the loop, and spacecraft with moving parts | C, C++ and Rust modules, used from Python | ISC |

One difference runs through all the tables below. Flukt flies one rigid body, and its configuration describes the vehicle by numbers, expressions, tables and Lua. It does not estimate a vehicle's properties from its shape, model the inside of its engines, plan missions or determine orbits. Each of the others goes deeper in its own field: JSBSim in aircraft and their systems, RocketPy in rocket motors, shapes and weather, GMAT and Orekit in mission design and orbit determination, Basilisk in spacecraft with moving parts and their flight software. Flukt's own ground is breadth with precision. Every kind of vehicle flies with the same models and the same format, over the same model of the Earth and the solar system, with the same analyses for all of them: batches, Monte Carlo studies, linear models, sensitivities, saving and restoring runs, and groups of vehicles that sense each other.

## Rockets: Flukt, RocketPy and JSBSim

| | Flukt | RocketPy | JSBSim |
|---|---|---|---|
| Motion | 6-DOF or 3-DOF, chosen phase by phase | 6-DOF; a 3-DOF mode for a point mass | 6-DOF |
| The Earth | A flat Earth, or the round, rotating WGS-84 Earth with J2 or a full gravity field; also the Moon, Mars and other bodies | A local frame with the Coriolis acceleration; gravity of WGS-84 by height (Somigliana), or given; latitude and longitude over a sphere | The round, rotating WGS-84 Earth with J2 |
| On the pad | A rail of any length and direction; held until a condition | A rail, with its buttons, length, inclination and heading | Contact points on the ground; a hold-down |
| Motors | Thrust as numbers, expressions or tables (a thrust curve is a table of time), corrected for the ambient pressure; the propellant flow from the specific impulse, or given | Solid motors from a thrust curve and the grains' geometry; hybrid and liquid motors with tanks emptied by flow, mass, ullage or level; clusters; thrust curves from files or the ThrustCurve database | Rocket engines from their specific impulse, with tanks |
| Mass and inertia | Parts that add up: grains burning from the bore, tanks draining towards one end, parts dropped at separation | From the motor's grains and tanks and the rocket's dry mass | Point masses (with shapes) and tanks |
| Terms of the changing mass (jet damping and the others) | Yes, from the nozzle's position | Yes | Not described |
| Aerodynamics | Coefficients as numbers, expressions or tables: axial and normal force, pitching moment, damping, Magnus; not computed from the shape | From the shape by Barrowman's method (nose cones, fins, tails); drag curves given, with and without thrust; surfaces with given coefficients | Coefficients built up from tables and functions; not computed from the shape |
| Parachutes | A drag area opening in reefed stages, with its filling time and the air it carries along; opened by any event | A drag area with a trigger (apogee, height, or a function of the measured state), a lag and noise | As external forces |
| Stages | A phase drops parts; released bodies fly on from release records, or together in a group | Multi-stage rockets | Not described |
| Atmosphere | US 1976 to 1000 km, days warmer or colder than the standard, NRLMSISE-00, tables | US 1976, given profiles, soundings, weather forecasts, reanalyses and ensembles | US 1976, MSIS, Mars |
| Wind | Speed and direction, or components, as numbers, expressions or tables of height (or of anything else) | Profiles from the weather data | Wind components, which scripts and functions can change |
| Turbulence and gusts | Dryden and von Kármán (MIL-F-8785C), discrete gusts | Not described | Dryden (two forms) and simpler models; one-minus-cosine gusts |
| Control | PID controllers, expressions, Lua, actuators with lag and limits, functions of the host program | Controllers, discrete or continuous, such as air brakes | Its flight-control components (see Aircraft) |
| Sensors | IMU, GNSS receiver, barometric altimeter and others, with seeded noise | Accelerometer, gyroscope, barometer, GNSS receiver | Accelerometer, gyroscope, magnetometer, sensors with noise, lag and bias |
| Dispersion | Monte Carlo studies on all cores, with a seed per run and the vehicle's own uncertainties | Monte Carlo, sensitivity analysis | Not built in |
| Distance from the pad | `launch.ground_range`, `launch.downrange` and `launch.crossrange`, along the ellipsoid | Distances in the local frame | The distance from the starting point |

**Choosing.** RocketPy suits amateur and student rockets whose shape and motor are known but whose aerodynamic coefficients are not: it computes them from the shape, models the motor from its grains and tanks, and reads the weather of the launch day. Flukt suits rockets whose coefficients are known (from wind tunnels, CFD or DATCOM), flights beyond the lower atmosphere and into orbit, released stages, and studies that need linear models or sensitivities. With the same physics the two agree to 0.13 mm on a hobby rocket's flight (`validation.md`).

## Aircraft: Flukt and JSBSim

| | Flukt | JSBSim |
|---|---|---|
| Aerodynamics | Coefficient sets with tables of any number of inputs; DAVE-ML models through `tools/daveml_to_flukt.py`; alpha-dot and beta-dot terms solved exactly, as forces that depend on the accelerations | Coefficients built up from tables and functions, in XML |
| Engines | Power or torque given by expressions, tables or Lua, turning a propeller model (thrust and power coefficients over the advance ratio), with the rotors' angular momentum; jet thrust from tables. No engine models | Piston, turbine, turboprop, electric and brushless motors, rockets; propellers, rotors and nozzles; fuel tanks |
| Flight controls | PID controllers, expressions, Lua, actuators with lag, rate and position limits | A library of components: PID controllers, filters (lags, lead-lags, washouts, integrators), gains and scheduled gains, summers, switches, dead bands, actuators with rate limits and hysteresis, kinematic actuators, sensors, waypoints |
| Ground | Landing gear with wheels and skids, brakes, steering, tyre cornering and relaxation, friction without creep; the terrain's height from a table | Landing gear and contact points with brakes and steering; the ground at a set height, or that of the program around it |
| Atmosphere, wind and turbulence | US 1976 and days off the standard, wind as tables, Dryden and von Kármán turbulence, discrete gusts | US 1976, MSIS, Mars, Dryden turbulence (two forms) and simpler models, one-minus-cosine gusts |
| Lighter than air | Buoyancy of the displaced air, with the added mass of the air the hull sets moving | Gas cells and ballonets, with the gas's temperature and pressure |
| Trim and linear models | Trim for any unknowns and targets; linear models in any coordinates, with their modes | Trim in several modes; linearization |
| Running | As fast as it can: batches and Monte Carlo studies on all cores; FMUs for Simulink and other tools; fixed steps for a predictable cost per step | In real time or in batch; the physics of FlightGear, and of tests of autopilot software; Simulink, Unreal Engine |
| Aircraft at hand | Examples: NASA's F-16, an invented light aircraft, an airship, a balloon | Many aircraft, from textbooks and public data |

**Choosing.** JSBSim is the choice for piloted and real-time simulation and for testing autopilot software: it runs in real time, connects to FlightGear and to autopilot test setups, models engines and systems in depth, and comes with many aircraft. Flukt suits off-line analysis of an aircraft whose data you have: batches and Monte Carlo studies on all cores, linear models in any coordinates, sensitivities, and the same tool for vehicles that leave the atmosphere. Flukt flies NASA's F-16 check cases within or close to the range of the tools in NASA's study (`validation.md`).

## Spacecraft: Flukt, GMAT, Orekit and Basilisk

| | Flukt | GMAT | Orekit | Basilisk |
|---|---|---|---|---|
| Propagation | Numerical integration (Dormand-Prince of orders 5 and 8, and others), with tolerances per state; SGP4 for TLEs | Numerical integrators; ephemeris files | Numerical; Keplerian, Eckstein-Hechler and Brouwer-Lyddane; semi-analytical DSST; SGP4; GNSS propagators; ephemerides | Numerical integration of the spacecraft's dynamics |
| Gravity | Spherical harmonics from ICGEM files; the Sun, the Moon and the planets from JPL's DE440 or ERFA; solid Earth, ocean and pole tides | Spherical harmonics; third bodies from JPL's ephemerides; relativistic correction | Spherical harmonics; third bodies; tides; relativistic terms | Spherical harmonics and polyhedra (for small bodies); third bodies from SPICE |
| Drag | NRLMSISE-00 with space-weather files; exponential; Mars; drag on flat plates | Exponential, Jacchia-Roberts, MSISE | Harris-Priester, DTM2000, Jacchia-Bowman 2006 and 2008, NRLMSISE-00, exponential | Exponential, MSIS, tables; drag on facets |
| Radiation | Sunlight with the shadow's penumbra, on a sphere or on flat plates; the Earth's albedo and infrared | Sunlight on a sphere or from a model of the spacecraft's shape | Sunlight on a sphere or a box with wings, and other models; albedo and infrared | Sunlight on a sphere or on facets; albedo; the Earth's radiation |
| Attitude | Rigid-body dynamics under torques: gravity gradient, magnetic dipoles, reaction wheels, radiation and drag on plates | Attitude by rule or from files, without dynamics | Attitude by rule or from files, without dynamics | Rigid-body dynamics with moving parts: reaction wheels and control moment gyroscopes, thrusters, hinged panels, spinning parts, fuel slosh, magnetic torque bars |
| Manoeuvres | Thrust models in phases, started and stopped by events | Impulsive and finite burns, with thrusters and tanks | Impulsive and constant-thrust manoeuvres, triggered by events | Thrusters, with their pulses |
| Mission design | None built in: Flukt is the simulation inside an optimiser (single and multiple shooting, collocation) | Targeting with a differential corrector; optimisers | Building blocks: events, partial derivatives | Guidance modules in its flight software (such as Lambert's problem) |
| Orbit determination | None; state transition matrices and sensitivities for an estimator of your own | Batch least squares and an extended Kalman filter, with simulated measurements | Batch least squares and Kalman filters, with many kinds of measurements | Attitude and relative navigation filters in its flight software |
| Events | Any condition, located exactly; shadow; visibility from sites on the ground | Eclipses and contacts; transits and occultations | Many detectors: eclipses, elevation, nodes, apsides, dates and others | Eclipses; access from ground locations |
| Frames and time | IAU 2006/2000A with IERS data; UTC, TAI, TT, TDB and GPS time; the IAU's models of other bodies; the Moon's orientation from JPL | Many coordinate systems and time scales | The IERS Conventions; many frames and time scales | Frames from SPICE |
| Files | Reads TLEs, gravity fields, JPL ephemerides and orientations, IERS data, space weather; writes results in JSON, CSV, Parquet and MAT. No ephemeris files | Reads and writes ephemerides (CCSDS OEM, SPK and others) | Reads and writes CCSDS messages (orbits, attitudes, conjunctions and more), SP3, RINEX and others | Data for its viewer, Vizard |
| Spacecraft software | Sensors (star tracker, sun sensor, magnetometer, IMU, GNSS), controllers, actuators | | | Many modules: attitude guidance and control, estimators, momentum management |
| Monte Carlo | Yes, on all cores | | | Yes, repeatable bit for bit |
| Viewing | None (WebFlukt draws charts) | Ground tracks and 3D views | None | Vizard, an interactive 3D viewer |

An empty cell means the tool's documentation does not describe the feature.

**Choosing.** GMAT and Orekit are the tools for mission analysis and operations: designing and optimising manoeuvres, determining orbits from measurements, and exchanging orbits in standard formats. Basilisk is the tool for spacecraft with moving parts and for testing their flight software. Flukt flies a spacecraft as one rigid body with its attitude dynamics. Its models of the Earth and the solar system agree with Orekit's to a millimetre over days (`validation.md`), and the same tool flies the launcher that brought the spacecraft there and the capsule that comes back.

## Balloons, airships and entries

JSBSim models the lifting gas itself: its temperature and pressure in gas cells, and ballonets. Flukt models the buoyancy of a given volume with the added mass of the surrounding air, which suits a weather balloon or an airship whose envelope's volume is known. For entries, Flukt has the atmosphere of Mars, the heating at the nose (Sutton-Graves), parachutes that open in stages, and the same rigid-body flight from orbit to the ground; the space tools above stop at the drag on an orbit, and RocketPy at the Earth's lower atmosphere.

## What Flukt leaves out

What the comparison shows that Flukt does not do, and whether that is by design:

| Left out | Found in | In Flukt |
|---|---|---|
| Aerodynamic coefficients from the vehicle's shape | RocketPy (Barrowman) | Not planned; coefficients from DATCOM, CFD or wind tunnels go into tables |
| Motors from their grains' and tanks' geometry and internal flow | RocketPy | Parts' shapes give the mass and inertia; thrust and flow are given |
| Weather data: soundings, forecasts, reanalyses | RocketPy | Profiles go into tables; no readers |
| Engine models: piston, turbine, turboprop, electric | JSBSim | Not planned; power and thrust are given |
| A library of flight-control components | JSBSim | PID controllers, expressions, Lua and plugins |
| Real time, and connections to visual simulators and autopilot software | JSBSim | Not planned; FMUs and fixed steps for other tools to run |
| The lifting gas's temperature and pressure | JSBSim | Not planned |
| Orbit determination and simulated measurements | GMAT, Orekit | Not planned; Flukt gives the sensitivities an estimator needs |
| Targeting and optimisation inside the tool | GMAT | By design: Flukt runs inside an optimiser |
| Analytical and semi-analytical propagators other than SGP4 | Orekit | Not planned |
| Ephemeris and attitude files in standard formats (CCSDS, SPK) | GMAT, Orekit | Not yet scheduled |
| Relativistic terms in orbits | GMAT, Orekit | Not yet scheduled (`simplifications.md`) |
| The Jacchia-Bowman and DTM atmospheres | Orekit | JB2008 deferred: it needs indices with their own terms of use |
| Moving parts: hinged panels, fuel slosh, flexible bodies | Basilisk | By design: one rigid body, with rotors and reaction wheels |
| Flight-software modules for spacecraft | Basilisk | Controllers, Lua and plugins |
| A 3D viewer | GMAT, Basilisk | Not in Flukt; meant for tools built on it |

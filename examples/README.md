# Examples

Each configuration runs with `flukt run <file> --out results`; the Python scripts with `python <file>`; the MATLAB functions in `matlab/` with Flukt's MATLAB toolbox (`docs/matlab.md`), after `addpath(flukt.example("matlab"))`. `flukt examples --copy my_examples` (or `python -m flukt examples my_examples`) copies this folder, with its data, wherever you like; `flukt examples` lists the examples as this page does. All vehicles are made up, except NASA's public F-16.

Start with `flat_earth_rocket.jsonc`; `docs/user_guide.md` explains it part by part.

## Rockets

| File | What it shows |
|---|---|
| `flat_earth_rocket.jsonc` | The simplest complete flight: a small rocket over a flat Earth, 3-DOF, thrust and drag from tables, one recorder. A stored variable (`launch_elevation`) that runs can start from other values of. |
| `round_earth_rocket.jsonc` | The same rocket over the round, rotating Earth (WGS-84, J2), launched from rest: two phases, holding the launch attitude and then pointing along the airflow. Thrust with a correction for ambient pressure. |
| `six_dof_rocket.jsonc` | Six degrees of freedom, flying the vehicle file `vehicles/example_rocket` on its ballistic profile: a launch rail, weathercocking into a crosswind, aerodynamics of an axisymmetric body with damping, the vehicle as parts (a structure and a grain burning from its bore), jet damping and the other terms of the changing mass, an apogee event. |
| `five_phase_rocket.jsonc` | Five phases: rail, first burn, coast, second burn after dropping the spent motor, descent. Models switched off and on, `at_start` assignments, power-on and power-off drag. |
| `controlled_rocket.jsonc` | A pitch autopilot: a PID controller running at 100 Hz commands fins through an actuator so that the rocket follows a pitch program. |
| `rocket_sensors.jsonc` | The 6-DOF rocket with the sensors of a flight computer: an IMU at 200 Hz with the errors of a MEMS unit, a barometric altimeter and a GNSS receiver, recorded next to the truth. Their errors follow from `run.seed`. |
| `lua_recovery.jsonc` | Two parachutes opened by a Lua script (`lua/recovery.lua`), and a drag coefficient computed in Lua. |
| `monte_carlo_rocket.jsonc` | A Monte Carlo study of `vehicles/example_rocket` with its parachute: where it lands and how high it flies when its launch angle, motor, drag and the wind vary. The motor's and the drag's uncertainties come from the vehicle file. Run it with `flukt monte-carlo monte_carlo_rocket.jsonc --out results`. |
| `launch_to_orbit.jsonc` | A two-stage launcher into a 200 km orbit, flying the vehicle file `vehicles/example_launcher`: the vehicle's inputs from a pitch program (a table of stored values), stage separation in the vehicle's profile, which releases the first stage, cutoff on the orbit's periapsis as a change to the profile. |

## Orbits

| File | What it shows |
|---|---|
| `satellite_orbit.jsonc` | The satellite of `vehicles/example_satellite` in low orbit for a day: the GEM-T1 gravity field to degree and order 8 (`data/gem_t1_8x8.gfc`), the Sun and the Moon, sunlight with the Earth's shadow, and the gravity-gradient torque; the vehicle's drag switched off, as the study has no atmosphere. Tolerances per state. |
| `satellite_decay.jsonc` | A small satellite sinking from 300 km for ten days, with drag in NRLMSISE-00 (the Sun's activity given as numbers; the comment shows how to use CelesTrak's daily values instead). |
| `earth_orientation.jsonc` | Three hours in low orbit with the full IAU 2006/2000A Earth orientation and measured Earth orientation data; the inertial frame is the GCRS. |
| `lunar_orbit.jsonc` | A probe around the Moon for two days, pulled also by the Earth and the Sun, integrated in a Moon-centred frame. |
| `cubesat_detumble.jsonc` | A made-up 3U CubeSat, started from orbital elements and tumbling at 10 degrees per second, slowed to a tenth of a degree per second in three hours by its magnetorquers: the B-dot law as three PID controllers on a magnetometer's samples, IGRF-14, the residual dipole and the gravity-gradient torque. |
| `mars_entry.jsonc` | A made-up probe enters the atmosphere of Mars at 5.8 km/s: NASA Glenn's Martian atmosphere, the heat flux at its nose (Sutton and Graves) and the heat load, and a parachute that fills in a second at Mach 1.8. |

## Aircraft

| File | What it shows |
|---|---|
| `f16.jsonc` | NASA's F-16 (NASA/TM-2015-218675), flying the vehicle file `vehicles/f16`: trimmed for level flight at 10,000 ft and Mach 0.53 and flown for three minutes. Trim, models in their own units. |
| `f16_turbulence.jsonc` | The F-16 on its autopilot in moderate turbulence (MIL-F-8785C, von Kármán), with the rotation of the air; each run's turbulence follows from `run.seed`. |
| `f16_circle.jsonc` | The same aircraft on NASA's navigating autopilot, circling the North Pole (NASA's check case 15); it includes `f16.jsonc` and changes the start, the trim and the vehicle's profile. |
| `f16_landing.jsonc` | The F-16 lands: a 3-degree approach at 150 knots, the flare, touchdown on the main wheels and a braked rollout, on landing gear made up for it (struts, tyres, brakes, nose wheel steering, a tail skid). A "pilot" of PID controllers moves NASA's stick, pedal and throttle inputs. |
| `light_aircraft.jsonc` | A made-up light aircraft flies a takeoff, a climb to 300 m, a cruise, an approach and a landing with a braked rollout. A propeller on a rotor that the engine's torque drives (thrust and power from tables of the advance ratio, the propeller's gyroscopic coupling), tricycle landing gear, alpha-dot terms, and PID controllers as the pilot. |
| `camera_drone.jsonc` | A camera drone that keeps station next to a target moved by its host program, with a Lua controller (`lua/drone.lua`). Used by `camera_drone.py`. |

## Lighter than air

| File | What it shows |
|---|---|
| `weather_balloon.jsonc` | A weather balloon climbs at 5 to 10 m/s as its helium expands, bursts at some 30 km and comes down on a parachute, drifting with the wind. Buoyancy, a volume from the gas law, added mass, a parachute, the terrain. |
| `airship.jsonc` | A made-up blimp cruising at 15 m/s and turning on its rudder: buoyancy at a centre of buoyancy above the centre of mass, Lamb's added mass and Munk's moment, two counter-rotating propellers, trim with the forces that depend on the accelerations. |

## Groups: several vehicles together

| File | What it shows |
|---|---|
| `rendezvous/rendezvous.jsonc` | A group (`groups.md`): a made-up supply craft (`rendezvous/chaser.jsonc`) approaches a made-up station (`rendezvous/station.jsonc`) from 2 km behind and 500 m below to a hold point 100 m behind it. Its guidance (`rendezvous/approach.lua`) is told once a second where it is in the station's local orbit frame, from the group's relative geometry. |
| `rendezvous/radar_approach.jsonc` | A group with sensing (`sensing.md`): the same approach, but a radar on the station measures the supply craft, with noise that grows with range, and radios each measurement with its time, half a second late and one in ten lost. The craft's guidance (`rendezvous/tracked.lua`) keeps an estimate with an alpha-beta filter and steers by it. |
| `chase/chase.jsonc` | A group: a made-up fast camera drone (`chase/drone.jsonc`, `chase/chase.lua`) keeps station 40 m west of and 15 m above `light_aircraft.jsonc` through its takeoff, circuit and landing. It is told the aircraft's position and velocity at every moment (continuous links); the group records where it is in the aircraft's body axes. |
| `stages/stages.jsonc` | A group: the launcher of `launch_to_orbit.jsonc` flies to orbit, and its first stage (`stages/first_stage.jsonc`) joins the group when the launcher releases it at separation and falls to the ground; what `first_stage_impact.py` does in two runs. |
| `camera_drone_group.jsonc` | A group: the camera drone of `camera_drone.jsonc` joins when the main parachute of `lua_recovery.jsonc` opens, from where the rocket is then, and is told ten times a second where it is; what `camera_drone.py` does by hand. |
| `airport_radar.jsonc` | A group with sensing (`sensing.md`): a made-up surveillance radar on a hill 70 km from the field of `light_aircraft.jsonc` follows its flight. The Earth's curve hides the aircraft on the ground: the radar picks it up in the climb and loses it behind its horizon on the approach. Noise and a probability of detection that depend on the range; events when the aircraft rises above and sinks below the horizon. |

## Python scripts

| File | What it shows | Needs |
|---|---|---|
| `plot_trajectory.py` | Runs `flat_earth_rocket.jsonc` and plots the flight | Matplotlib |
| `camera_drone.py` | Two simulations stepped together: the drone films the parachute descent of `lua_recovery.jsonc` | |
| `optimize_launch_to_orbit.py` | Optimises the pitch program of `launch_to_orbit.jsonc` for the most mass left in orbit | SciPy |
| `first_stage_impact.py` | Flies `launch_to_orbit.jsonc`, then the first stage it releases, in a run of its own, to the ground | |
| `compare_with_astropy.py` | Runs `earth_orientation.jsonc` and checks its frames and dates against Astropy | Astropy |

## MATLAB functions

| File | What it shows | Needs |
|---|---|---|
| `matlab/plot_trajectory.m` | Runs `flat_earth_rocket.jsonc` and plots the flight, as `plot_trajectory.py` does | |
| `matlab/camera_drone.m` | Two simulations stepped together: the drone films the parachute descent of `lua_recovery.jsonc`, as `camera_drone.py` does | |
| `matlab/optimize_launch_to_orbit.m` | Optimises the pitch program of `launch_to_orbit.jsonc` for the most mass left in orbit: a differential evolution whose generations each run as one batch on all cores, then `fminsearch` | |
| `matlab/first_stage_impact.m` | Flies `launch_to_orbit.jsonc`, then the first stage it releases, in a run of its own, to the ground, as `first_stage_impact.py` does | |
| `matlab/pitch_autopilot.m` | The pitch autopilot of `controlled_rocket.jsonc` written in MATLAB, as a callback: a PID controller whose gains follow the dynamic pressure, compared with the configuration's | |
| `matlab/simulink_fmu.m` | NASA's F-16 of `f16.jsonc` as an FMU in Simulink's FMU block, its autopilot told by a Step block to climb 100 ft (NASA's check case 13.1) | Simulink |

## Data

| File | What it is |
|---|---|
| `data/small_motor.csv` | Thrust curve of the small rocket's motor (made up) |
| `data/small_rocket_cd.csv` | Drag coefficient of the small rocket against Mach number (made up) |
| `data/gem_t1_8x8.gfc` | The GEM-T1 gravity field to degree and order 8, in ICGEM format |
| `vehicles/example_rocket/` | The vehicle file of the made-up small rocket, with its motor and drag tables and a check case |
| `vehicles/example_launcher/` | The vehicle file of the made-up two-stage launcher, with its drag table and a check case |
| `vehicles/example_first_stage/` | The vehicle file of the launcher's spent first stage |
| `vehicles/example_satellite/` | The vehicle file of the made-up satellite |
| `vehicles/f16/` | The vehicle file of NASA's F-16, with NASA's models in `data/`, translated from DAVE-ML by `tools/daveml_to_flukt.py`, and a check case |
| `lua/` | The Lua scripts of `lua_recovery.jsonc` and `camera_drone.jsonc` |
| `plugins/airbrake/` | An example plugin in C (`plugins.md`): a drag model given by its drag area, a first-order lag and an airbrake controller, with `airbrake_rocket.jsonc`, the small rocket that flies them, and the CMake file that builds it |

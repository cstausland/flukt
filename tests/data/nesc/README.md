# NASA NESC atmospheric check-case data

Reference trajectories from the NASA Engineering and Safety Center's six-degree-of-freedom check cases, described in NASA/TM-2015-218675, "Check-Cases for Verification of 6-Degree-of-Freedom Flight Vehicle Simulations". The data was published by NASA at https://nescacademy.nasa.gov/flightsim/2015 and is a work of the US Government.

Each file holds one case, once per second from 0 to 30 s (the F-16 cases 11 to 16: every half second, over their own duration). For every quantity it gives the smallest and the largest value computed by the participating simulation tools (the files `Atmos_NN_sim_MM.csv` in NASA's archives). Angles were first brought to a common branch, so that a jump between +180 and -180 degrees does not widen the range. Units are those of the original data: feet, degrees, seconds.

| File | Case |
|---|---|
| `atmos_01.csv` | 1: dropped sphere without drag, WGS-84 Earth with J2 |
| `atmos_02.csv` | 2: tumbling brick, no damping, no drag |
| `atmos_03.csv` | 3: tumbling brick with aerodynamic damping |
| `atmos_06.csv` | 6: dropped sphere with constant drag coefficient |
| `atmos_07.csv` | 7: as 6, with a steady eastward wind |
| `atmos_08.csv` | 8: as 6, with a wind that changes linearly with altitude |
| `atmos_09.csv` | 9: sphere fired eastward along the equator |
| `atmos_04.csv` | 4: as 6, spinning at 10, 20 and 30 deg/s, over a non-rotating spherical Earth with inverse-square gravity |
| `atmos_05.csv` | 5: as 4, over a rotating spherical Earth |
| `atmos_10.csv` | 10: sphere fired northward along the prime meridian |
| `atmos_11.csv` | 11: F-16 in trimmed level flight at Mach 0.53, autopilot off, 180 s |
| `atmos_12.csv` | 12: as 11 at Mach 2 and 30,013 ft, 180 s |
| `atmos_13p1.csv` | 13.1: F-16 on its autopilot, climbing 100 ft from 5 s, 20 s |
| `atmos_13p2.csv` | 13.2: as 13.1, 10 knots slower from 5 s |
| `atmos_13p3.csv` | 13.3: as 13.1, turning to a heading 15 degrees to the right from 15 s, 30 s |
| `atmos_13p4.csv` | 13.4: as 13.1, to a track 2,000 ft to the right from 20 s, 60 s |
| `atmos_15.csv` | 15: F-16 on its navigating autopilot, circling the North Pole, 180 s |
| `atmos_16.csv` | 16: as 15, circling the point where the equator meets the date line |

The vehicle data and initial conditions used in `tests/validation/test_nesc.cpp` follow the report and NASA's open-source simupy-flight implementation of the cases (https://github.com/nasa/simupy-flight, `nesc_test_cases/`).

The files were made with a short script that reads the original CSV files and writes these envelopes; nothing else was changed. `make_envelopes.py` is that script as used for cases 4, 5 and 10 (milestone 10), `make_f16_envelopes.py` its version for the F-16 cases 11 to 16 (milestone 11), whose three tools write different sets of columns.

The F-16 cases use NASA's F-16 models (`tests/data/f16`). Three tools completed them (sims 02, 04 and 05); case 14 was not completed. The tools differ in a few ways that the comparison in `tests/validation/test_nesc_f16.cpp` allows for: their trims differ slightly; at the start of a case with an autopilot they report the trimmed forces, before the control law first acts; and they give the pitching and yawing moments about different points (sim 02 about the aerodynamic model's reference point, sims 04 and 05 about the centre of mass). See `docs/aircraft.md`.

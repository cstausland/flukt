# Orbits from Orekit

Reference orbits computed with Orekit, the open-source flight dynamics library (https://www.orekit.org, Apache License 2.0), for `tests/validation/test_orekit.cpp`. They were made by `make_reference.py`, which records the versions it used, with Orekit's data archive (https://gitlab.orekit.org/orekit/orekit-data).

| File | What it is |
|---|---|
| `orekit_reference.json` | Eleven cases: for each, the initial state, the forces and constants, and the positions and velocities Orekit computed every 30 minutes (every 2 hours in geostationary orbit, every day around the Sun). Also the epoch and the Earth orientation data around it (from the IERS file `finals2000A` in Orekit's archive), which Flukt is given too. |
| `eigen6s_20x20.gfc` | The EIGEN-6S gravity field (Förste et al., GFZ Potsdam and GRGS Toulouse, 2011) to degree and order 20, as Orekit evaluates it at the epoch: its static and time-variable terms added together, written as a static ICGEM file so that Flukt uses the same field. |
| `fes2004_20x20.dat` | The coefficients of the ocean tide model FES2004 to degree and order 20, the lines of the IERS file `fes2004_Cnm-Snm.dat` (in Orekit's archive, identical to the IERS's) up to degree 20, for the ocean tide cases. |
| `make_reference.py` | The script. It needs orekit-jpype and a Java runtime (jdk4py). |
| `orekit_stm.json` | State transition matrices (Cartesian, GCRF) after six hours for two of the cases, low orbit in EIGEN-6S to degree and order 20 and low orbit with drag, the latter with the sensitivity to the drag coefficient: Orekit's variational equations with its own partial derivatives of the forces. |
| `make_stm.py` | The script that made them, with the same set-up as `make_reference.py`. |
| `orekit_plates.json` | The push of sunlight on four flat plates (Orekit's `FixedPanel`) in the attitude of the GCRF, and the Earth's albedo and infrared (Orekit's `KnockeRediffusedForceModel`) as the flux an isotropic body receives, at four points on the sunlit side; and Knocke's albedo and emissivity at some latitudes and dates. |
| `make_plates.py` | The script that made it. |

Orekit uses JPL's DE440 for the Sun, the Moon and the planets, so the cases that depend on them also measure ERFA's ephemerides, which Flukt uses. Orekit was run with Dormand-Prince 8(5,3) at a position tolerance of 1e-5 m, with steps of at most 300 s. In the low orbit through the Earth's shadow, Orekit's orbit still depended on that limit (by 1.9 m after a day), so that case uses steps of at most 3 s and a tolerance of 1e-9 m. Steps of at most 10 s and 3 s give orbits within about a millimetre of each other after a day.

# SGP4 verification cases

The test cases of Vallado, Crawford, Hujsak and Kelso, "Revisiting Spacetrack Report #3" (AIAA 2006-6753), for `tests/unit/test_sgp4.cpp`.

| File | What it is |
|---|---|
| `SGP4-VER.TLE` | 33 two-line element sets chosen to exercise every branch of SGP4 and SDP4 (near-Earth and deep-space orbits, low perigees, resonances, high eccentricities, the Lyddane modification, orbits that decay), each followed on its second line by the start, end and step of the times to propagate to, in minutes since the epoch. |
| `tcppver.out` | The positions (km) and velocities (km/s) in TEME that Vallado's C++ code gives for them, as published with the paper. |

Both files are as python-sgp4 2.27 (Brandon Rhodes, https://github.com/brandon-rhodes/python-sgp4, MIT license) ships them for its own tests, unchanged but for their line endings; they come from the code Vallado distributes with the paper through CelesTrak (https://celestrak.org/publications/AIAA/2006-6753/).

The test propagates each case as python-sgp4's does, and expects the same positions and velocities to 2e-7 km and 2e-7 km/s, and the same errors where SGP4 gives up on an orbit.

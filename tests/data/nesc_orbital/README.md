# NASA NESC orbital check-case data

Reference results from the NASA Engineering and Safety Center's orbital six-degree-of-freedom check cases, described in NASA/TM-2015-218675, "Check-Cases for Verification of 6-Degree-of-Freedom Flight Vehicle Simulations", Volume II, section C.2. The data was published by NASA at https://nescacademy.nasa.gov/flightsim/2015 and is a work of the US Government.

| File | What it is |
|---|---|
| `orbit_NN.csv` | For each case, every 1200 s from 0 to 28800 s, the smallest and the largest value of the participating tools (Sim A to D): position and velocity in the J2000 frame, position in the Earth-fixed frame, body rates relative to inertial space, and Euler angles relative to the local orbit frame (LVLH). Made by `make_envelopes.py` from the files `Orbit_NN_sim_X.csv`. |
| `gem_t1_8x8.gfc` | The GEM-T1 coefficients to degree and order 8 that the cases use (Volume II, Table 74, with the constants of Table 73), written in the ICGEM format. |
| `harmonics_reference.json` | Gravity of that field at a few points, from `make_harmonics_reference.py`: an independent 40-digit computation with mpmath. |

Cases used (21 of 26): 2, 3A, 3B, 4, 5A, 5B, 5C, 6C, 6D, 7A, 7B, 8A, 8B, 9A to 9D, 10A to 10D. Left out:

- 6A: the constant density it requires is not given in the report or on the website.
- 6B, 7C, 7D and FULL: their drag uses NASA's Marshall Engineering Thermosphere (MET), which is not public (and the tools used three versions of it). Flukt's thermosphere is NRLMSISE-00, a different model, so these cases cannot be compared.

Results left out of the ranges: Sim A of case 5B (it diverges from the start, by thousands of kilometres), and Sim C's Euler angles in cases 10A to 10D (another convention; its rates agree with the others).

Inputs as `tests/validation/test_nesc_orbital.cpp` uses them: the constants of Table 73 (gravitational parameter 3.98600436e14 m^3/s^2, flattening 1/298.3, DUT1 -0.469 s, Sun 1.3271244e20 and Moon 4.90266e12 m^3/s^2), the orbits of Tables 45 and 46 (J2000), the vehicles of Tables 3, 6 and 19, and the scenarios of Tables 47 to 71. The initial body rates are those of the tools' data at t = 0: the tables and the website disagree on them (see the errata on the website), and the data show what the tools used. Cases 10A to 10D give their attitude relative to LVLH as a 1-2-3 sequence (roll 0, pitch 85, yaw 1 degrees), as the website says and the rates in the data confirm.

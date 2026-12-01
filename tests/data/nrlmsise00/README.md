# NRLMSISE-00 at random inputs

Reference values for `tests/unit/test_nrlmsise00.cpp`, which also checks the 17 test cases NRL publishes with its code (`third_party/nrlmsise00/nrlmsise00_output.txt`).

| File | What it is |
|---|---|
| `reference.json` | NRLMSISE-00 at 300 random dates, places, heights (from the ground to 1000 km, and the heights where the model changes form) and levels of solar and geomagnetic activity; a third with the 3-hour history of Ap. Computed by pymsis (https://github.com/SWxTREC/pymsis, MIT license), which runs NRL's Fortran. Densities in 1/m^3 and kg/m^3, the mass density being the one for drag, with anomalous oxygen. |
| `make_reference.py` | The script that made it: `python tests/data/nrlmsise00/make_reference.py`, with pymsis installed. |

pymsis computes in single precision and rounds its inputs to single precision; the inputs here are multiples of powers of two, so that rounding changes nothing. It takes the local solar time as UT + longitude / 15, without wrapping it into 0 to 24 hours, and the test gives Flukt the same. It reports densities that are zero (O, H and N below 72.5 km) as NaN; the file has 0 there.

# JPL's DE440, in extracts

Small extracts of JPL's DE440 files for `tests/unit/test_jpl.cpp` and `tests/validation/test_orekit.cpp`, with reference values from SPICE, NAIF's toolkit (through SpiceyPy). JPL's ephemerides are works of the US Government (NASA/JPL).

| File | What it is |
|---|---|
| `de440s_extract.bsp` | The records of `de440s.bsp` (positions of the Sun, the Moon and the planets) that cover four windows: 18 to 23 November 2007, 13 to 18 March 2020, 29 August to 5 October 2024 (the Orekit cases) and 28 May to 8 June 2027 (the examples' epoch). 38 KB instead of 32 MB. |
| `moon_pa_de440_extract.bpc` | The same windows of `moon_pa_de440_200625.bpc`, JPL's orientation of the Moon's principal axes. |
| `jpl_reference.json` | SPICE's states of the Sun, the Moon and the planets, and the orientation of the Moon's principal-axis and mean-Earth frames (with `moon_de440_250416.tf`), at 28 times in the windows. |
| `make_extracts.py` | The script that made them. |

The extracts keep the Chebyshev records unchanged, in NAIF's binary DAF format, so anything that reads the full files reads them; the script checks with SPICE that they give exactly what the full files give.

**As NAIF's rules ask** (https://naif.jpl.nasa.gov/naif/rules.html). NAIF allows copies of the kernels it distributes only unmodified; a kernel that has been modified must carry the name and institution of whoever modified it last instead of the original producer's, be annotated, be renamed and be validated. The extracts are therefore named apart from NAIF's files; their internal file name says "Extract by cstausland, the Flukt project"; their comment area (which SPICE's `commnt` and `dafec` show) says what they are taken from, who made them, which windows they hold and how they were checked; and the script validates them against SPICE.

To make them again: `flukt download de440s moon --to <folder>`, fetch `moon_de440_250416.tf` from https://naif.jpl.nasa.gov/pub/naif/generic_kernels/fk/satellites/ into the same folder, and run `python tests/data/jpl/make_extracts.py <folder>`.

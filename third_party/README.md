# Third-party code

Each library is kept exactly as published, apart from leaving out files Flukt does not build. Its license is in its folder.

| Folder | Library | Version | Source | License | Left out |
|---|---|---|---|---|---|
| `json` | nlohmann/json | 3.12.0 | https://github.com/nlohmann/json/releases/tag/v3.12.0 (single-header `json.hpp`) | MIT | Everything except the single header |
| `doctest` | doctest | 2.5.3 | https://github.com/doctest/doctest/releases/tag/v2.5.3 (`doctest/doctest.h`) | MIT | Everything except the single header |
| `lua` | Lua | 5.5.1 | https://www.lua.org/ftp/lua-5.5.1.tar.gz (SHA-256 1c4b4068d67061f2a2231ad2b5422e77acea1487ea9890f6320af614f4373dce) | MIT | The stand-alone programs `lua.c` and `luac.c`, the makefile and the documentation. The license text was copied from the end of `lua.h`. |
| `erfa` | ERFA | 2.0.1 (SOFA 2023-10-11) | https://github.com/liberfa/erfa/releases/tag/v2.0.1 | BSD 3-clause | The build scripts and the test programs `t_erfa_c.c` and `t_erfa_c_extra.c` |
| `nrlmsise00` | NRLMSISE-00 (Picone, Hedin and Drob, Naval Research Laboratory) | MSISE-00 01-FEB-02 | https://spdf.gsfc.nasa.gov/pub/models/old_nonpublic/old_models_from_nssdc/atmospheric/msis/nrlmsise00/ (`nrlmsise00_sub.for`, `nrlmsise00_driver.for`, `nrlmsise00_output.txt`) | Public domain (a work of the US Government) | Nothing. Flukt does not compile the Fortran: `src/models/nrlmsise00.cpp` is a translation of it, and `make_coefficients.py` generates `src/models/nrlmsise00_data.cpp` from its coefficients. The driver's output is the reference of a unit test. |
| `fmi` | The C headers of the Functional Mock-up Interface (Modelica Association Project "FMI"): FMI 2.0 (`fmi2Functions.h`, `fmi2FunctionTypes.h`, `fmi2TypesPlatform.h`) and FMI 3.0 (`fmi3Functions.h`, `fmi3FunctionTypes.h`, `fmi3PlatformTypes.h`) | 2.0 and 3.0, as distributed with FMPy 0.3.32 (`fmpy/c-code`) | https://github.com/modelica/fmi-standard | BSD 2-clause (the license text was copied from `fmi3Functions.h`) | Everything except the headers |
| `geomag` | The coefficients of IGRF-14 (`igrf14coeffs.txt`, IAGA Working Group V-MOD) and of WMM2025 (`WMM2025.COF`, NOAA NCEI and the British Geological Survey for NGA and the UK Defence Geographic Centre) | IGRF-14 (2024); WMM2025 (released 2024-12-17) | https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt; https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip | IGRF: free to use, with a citation of Alken et al. (2021) and of the IGRF-14 release; WMM: public domain (a work of the US Government) | The WMM's test values, which are in `tests/data/geomag`, and its PDF. `make_coefficients.py` generates `src/models/geomag_data.cpp` from the two files. |
| `geographiclib` | GeographicLib's geodesics in C (Charles Karney): `geodesic.c` and `geodesic.h` | 2.2 | https://github.com/geographiclib/geographiclib-c/archive/refs/tags/v2.2.tar.gz (SHA-256 801cab95f6e326bbfe4afab0fc3d4b84ee6dcc4997e483ee125c27aa0864e506) | MIT | Everything except `src/geodesic.c`, `src/geodesic.h` and `LICENSE.txt`: the build scripts, the tests, the documentation and the examples |
| `naif` | NAIF planetary constants kernels `pck00011.tpc` (2022-12-27) and `gm_de440.tpc` | as published | https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/ | Public domain (NASA/JPL) | Nothing. `make_body_data.py` generates `src/frames/body_data.cpp` from them. |

pybind11 is not stored here. It is downloaded by CMake when the Python module is built (see `bindings/python`).

Lua is compiled as C++, so that Lua errors are C++ exceptions rather than `longjmp`. This is supported by Lua and is safer when Lua calls back into C++ code. Because Lua then has C++ linkage, Flukt includes `lua.h`, `lauxlib.h` and `lualib.h` directly, never `lua.hpp`, which declares them `extern "C"`.

To update a library, replace its files with the new release, update this table, and run the full test suite.

## Considered and left out

Code that would have served Flukt but whose license does not allow it in a project under the MIT license:

| Library | Why it is left out | Instead |
|---|---|---|
| NRLMSIS 2.0 and 2.1, the Naval Research Laboratory's empirical models of the atmosphere (Fortran, with a file of coefficients) | Their "MSIS® Software Open Source Academic Research License Agreement" (NRL-SOF-014-1) allows use only for research, academic and non-profit purposes and prohibits commercial use; a translation into another language is a derivative work that must be delivered to NRL and keep those terms. Decided on 2026-11-24. | NRLMSISE-00 (`nrlmsise00` above), in the public domain. `docs/orbits.md` says how users who accept NRL's terms can still use NRLMSIS 2.x with Flukt. |

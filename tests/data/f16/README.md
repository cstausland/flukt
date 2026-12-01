# NASA F-16 models

The F-16 models of NASA's check cases for six-degree-of-freedom flight simulators (NASA/TM-2015-218675), in DAVE-ML (ANSI/AIAA S-119), from the `F16_package` of https://nescacademy.nasa.gov/flightsim/2015 (All_models.zip). They are a work of the US Government. The package's README describes them; in short:

| File | Model |
|---|---|
| `F16_aero.dml` | Subsonic aerodynamics: Garza and Morelli's implementation (NASA TM-2003-212145) of the data of NASA TP-1538 |
| `F16_prop.dml` | Engine thrust as a function of Mach number, altitude and power lever angle, from Stevens and Lewis |
| `F16_inertia.dml` | Mass and inertia, with the centre of mass as an input (25 % of the chord in the cases) |
| `F16_control.dml` | Stability augmentation and an autopilot for altitude, speed, heading and track |
| `F16_gnc.dml` | A navigating autopilot that circles the North Pole or the point where the equator meets the date line |

`tools/daveml_to_flukt.py` translates them into `examples/vehicles/f16/data`, and writes the check cases inside the aerodynamic and engine models into `f16_aero_checks.json` and `f16_prop_checks.json`, which `tests/validation/test_f16_models.cpp` uses:

```
python tools/daveml_to_flukt.py tests/data/f16/F16_aero.dml f16_aero examples/vehicles/f16/data/f16_aero.jsonc tests/data/f16/f16_aero_checks.json
```

and likewise for the others (`f16_prop`, `f16_inertia`, `f16_control`, `f16_gnc`; check files only for the first two).

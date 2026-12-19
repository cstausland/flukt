# Units

Inside Flukt every value is in SI units and radians (`reference.md` gives the unit of each variable and parameter). A configuration may give its numbers in other units, and a recorder may record in them:

```jsonc
"initial_state": {
  "position": { "geodetic": { "latitude": { "value": 36.019167, "unit": "deg" },
                              "longitude": { "value": -75.674444, "unit": "deg" },
                              "altitude": { "value": 10013, "unit": "ft" } } },
  "velocity": { "ned": { "value": [400, 400, 0], "unit": "ft/s" } }
},
"vehicle": { "mass": { "value": 2200, "unit": "lb" }, "reference_area": { "value": 300, "unit": "ft^2" } },
"record": {
  "flight": { "variables": ["time", "geo.altitude", "aero.airspeed"], "every": { "value": 500, "unit": "ms" },
              "units": { "geo.altitude": "ft", "aero.airspeed": "kt" } }
}
```

A value with a unit is an object `{"value": ..., "unit": "..."}`, whose value is a number, or a list of numbers for a vector. Flukt converts it to the unit of what it sets when the configuration is set up, and refuses it, saying where and why, if the unit is not one it knows or measures something else: `'m' is a length, but 'vehicle.mass' is a mass (in kg)`. Angles are kept apart from pure numbers, so degrees cannot become a gain or a coefficient by mistake. `examples/f16.jsonc` gives NASA's starting point in NASA's units.

## Where values may have units

Wherever Flukt knows the unit a number must have:

- **Definitions** of variables and model parameters (`setup.vehicle`, `models`, `variables`, a phase's settings), in the unit of the variable or parameter: `"reference_force": {"value": 600, "unit": "lbf"}`. A vector takes a list: `{"value": [0, 0, 1.2], "unit": "ft"}`, or one value with a unit per component.
- **Stored variables**: `{"initial": {"value": 35000, "unit": "ft"}}`. A variable may declare its unit, `{"initial": ..., "unit": "km"}`; without one, a variable given with a unit is in the SI unit of that unit's dimension (metres here). The parameters of a vehicle file have the units the file declares, and a configuration may give them in others (`"parameters": {"dry_mass": {"value": 55, "unit": "lb"}}`).
- **The initial state**: positions, velocities, angles and angular rates.
- **One-time assignments** (`at_start`, an event's `set`), in the unit of the stored variable assigned: `"set": {"rudder": {"value": 6, "unit": "deg"}}`; and the position of a released body, in metres.
- **Tables**: `"unit"` gives the unit of a table's values and `"input_units"` those of its breakpoints, one per input; both are converted to the units of the variables. A drag table in Mach against altitude in feet: `{"table": "cd.csv", "inputs": ["aero.mach", "geo.altitude"], "input_units": ["", "ft"]}`.
- **Times and rates in settings**: a recorder's `every`, a controller's `period` and `rate`, the integrator's `step`, `max_step` and `initial_step`, the interval of Earth orientation, and the radius, length, density and position of a part with a shape; a central body's `mu`, radii and `rotation_rate`.
- **Monte Carlo dispersions**: `{"normal": {"mean": {"value": 83, "unit": "deg"}, "sd": {"value": 30, "unit": "arcmin"}}}`, every number of a distribution with a unit or none. A standard deviation converts without the offset of a temperature scale.

Other numbers, such as tolerances, counts and the coefficients of a model's options, take plain numbers in the unit the reference gives; a value with a unit there is refused with that message. Expressions have no units: `"geo.altitude < 1000 * 0.3048"` stays as it is.

## Recording in other units

A recorder's `"units"` names the unit of variables (all components of a vector) or of single columns (`"state.velocity.z"`). The recording, its files and `sim.results` hold the values in those units, and the units of the columns say so. Everything else, such as `sim.get`, expressions and events, stays in SI units.

## Writing units

Units are written with symbols (the list is in `reference.md`), SI prefixes on the symbols that take them (`km`, `ms`, `kN`, `hPa`, `uT` or `µT`), powers (`m^2`, `s^-1`, `m²`, `s^1.5`), square roots (`sqrt(Hz)`), products (`N m`, `kg*m^2`) and quotients (`m/s`, `kg m^2/s`). Everything after a `/` up to the next `/` divides: `kg/m s` is kg/(m·s), and `m/s^2 / sqrt(Hz)` is a noise density. `""` and `"1"` are pure numbers, and `%` is a hundredth.

Some symbols to note: `nm` is a nanometre and `nmi` or `NM` a nautical mile; `kt` (or `kn`) is a knot; `lb` is a pound of mass and `lbf` a pound of force; `g` is a gram and `g0` standard gravity; `t` is a tonne and `T` a tesla; `d` is a day; `deg` (or `°`) is a degree and `rev` a revolution. Temperatures on scales with another zero, `degC` and `degF`, convert with their offset when they stand alone, and as differences in products and quotients (`degC/s`).

## Converting in programs

```python
flukt.convert(35000, "ft", "m")                    # 10668.0; NumPy arrays too
flukt.unit_symbols()                               # the symbols, as in the reference
```

In C, `flukt_convert(value, "ft", "m", &result)`; in JavaScript, `flukt.convert(value, "ft", "m")`; in C++, `flukt::convert` and `flukt::conversion` (`include/flukt/core/units.hpp`, also a library of its own, `flukt::units`, that needs only the standard library: [cpp.md](cpp.md)).

## How the units are checked

Every unit's factor is compared with pint, a library of units that shares no code with Flukt, to 1e-14: every symbol, SI prefixes, powers, products, quotients, square roots and temperature scales (`tests/python/test_units.py`). A configuration given with units flies exactly as the same configuration given in SI units (`tests/unit/test_units.cpp`). The unit of every variable of every model in the examples is one Flukt reads.

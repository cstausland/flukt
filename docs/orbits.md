# Orbits

Flukt flies orbits with the same machinery as atmospheric flights: one rigid body, models for the forces and moments, and an integrator. For orbits it adds an eighth-order integrator with tolerances per state, central bodies other than the Earth, gravity fields from spherical harmonics, the pull of the Sun, the Moon and the planets, the push of sunlight with the central body's shadow, the gravity-gradient torque, and attitudes relative to the local orbit frame.

Two examples show most of it:

- `examples/satellite_orbit.jsonc`: a small satellite in low orbit for a day, with the Earth's gravity field to degree and order 8, the Sun and the Moon, sunlight, and the gravity-gradient torque that keeps it pointing at the Earth. It runs in about 35 ms, including writing its file.
- `examples/lunar_orbit.jsonc`: a probe in an eccentric orbit around the Moon for two days, pulled also by the Earth and the Sun.

## The integrator

`"method": "dop853"` is the explicit Runge-Kutta method of order 8 by Dormand and Prince, as Hairer and Wanner give it (DOP853): an error estimate that combines its embedded fifth- and third-order solutions, and a dense output of order 7 for recording and event location between steps. It needs 12 evaluations per step and suits long, smooth flights such as orbits; for flights through the atmosphere, with tables and frequent events, `dopri5` (the default) is usually cheaper.

| Method | Order | Evaluations per step | Step size |
|---|---|---|---|
| `euler`, `midpoint`, `rk4` | 1, 2, 4 | 1, 2, 4 | Fixed (`step`) |
| `bs32` | 3 | 3 (4, one reused) | Adaptive |
| `dopri5` (default) | 5 | 6 (7, one reused) | Adaptive |
| `dop853` | 8 | 12 | Adaptive |

**Tolerances per state.** The relative tolerance `rtol` scales with each state's size. In orbit, a position of 7000 km and `rtol` 1e-10 still allow 0.7 mm per step, while a quaternion needs far less. States can therefore have tolerances of their own:

```jsonc
"integrator": {
  "method": "dop853", "rtol": 1e-12, "atol": 1e-9,
  // Positions held to 0.1 mm per step, whatever their size.
  "tolerances": { "state.position": { "rtol": 0, "atol": 1e-4 } }
}
```

The keys are state variables (`state.position`, `state.velocity`, `state.attitude`, `state.angular_velocity`, `state.mass` and the states of models); each gives `rtol`, `atol` or both, and the rest come from the integrator's own.

**Kinks.** Where a force has a corner in time, an integrator that steps across it loses accuracy, whatever its order: the error of the step no longer shrinks with the step size as it should. The integrator therefore stops exactly at such corners. It already did for tables of time; models can also mark quantities whose change of sign is a corner, as radiation pressure does at the edges of the shadow (below). When a step crosses one, the corner is located to within 1e-12 of the simulation time, and the step is taken back and taken again to end just before it (by 1e-9 of the time), so that all its stages see the force on one side; a step of a few billionths of the time crosses the corner, where even a jump in the force does no harm, and the integration goes on from just past it.

## Central bodies

`run.central_body` names the body the flight is about:

| Name | Data |
|---|---|
| `earth` (default) | WGS84: ellipsoid and gravitational parameter 3.986004418e14 m^3/s^2; J2 1.08262982e-3 (from EGM2008's C20); rotation and orientation as in `frames_and_time.md` |
| `sun`, `mercury`, `venus`, `moon`, `mars`, `jupiter`, `saturn`, `uranus`, `neptune` | Gravitational parameter of DE440 (`gm_de440.tpc`, for planets with their satellites); radii and rotation model of the IAU Working Group on Cartographic Coordinates and Rotational Elements, 2015 (NASA NAIF's `pck00011.tpc`); no J2 |
| `flat_earth` | The flat Earth of atmospheric test cases |

The data are compiled into Flukt (`src/frames/body_data.cpp`, written by `third_party/naif/make_body_data.py`). An object instead of a name changes some of them:

```jsonc
"central_body": { "name": "mars", "mu": 4.282837e13, "equatorial_radius": 3396190, "polar_radius": 3376200, "j2": 1.96045e-3 }
```

Its keys are `name`, `mu`, `equatorial_radius`, `flattening` or `polar_radius`, `rotation_rate` and `j2`.

**Frames.** The integration frame is `<body>_inertial` (default) or `<body>_fixed`, such as `moon_inertial`; `inertial` and `fixed` also work for any body. The inertial frame is centred on the body. In the `frozen` and `full` modes it has the axes of the ICRF, like the GCRS for the Earth.

**Orientation.** `run.orientation` (for the Earth also `run.earth_orientation`) chooses how the body turns, with the same three modes as for the Earth:

| Mode | Other bodies |
|---|---|
| `simple` | A spin about the body's pole at its rotation rate. The inertial frame has its z axis along the pole at the epoch. Without an epoch the body starts at rotation angle zero. |
| `frozen` (default with an epoch) | The pole at the epoch, from the IAU model, with the prime meridian turning at the rate of the model at the epoch |
| `full` | The IAU model all along: the pole and prime meridian with their periodic terms (for the Moon, its librations), computed exactly every `interval` seconds and interpolated in between |

The IAU models agree with NAIF's SPICE toolkit to 1.3e-11 rad (tested for the Sun, Venus, the Moon, Mars and Jupiter). They are approximations: the IAU Moon differs from the Moon of JPL's DE440 ephemerides (the mean-Earth frame) by up to 8.7e-5 rad, 150 m at the surface, between 2000 and 2050. Orientation data such as UT1 apply only to the Earth.

**The Moon from JPL.** For the Moon, JPL's orientation file replaces the IAU model: the Moon's librations as DE440 integrated them, as Chebyshev polynomials of three Euler angles.

```jsonc
"run": { "central_body": "moon", "epoch": "2027-06-01T12:00:00Z",
         "orientation": { "mode": "full", "file": "moon_pa_de440_200625.bpc", "frame": "mean_earth" } }
```

`frame` chooses the Moon-fixed frame: `mean_earth` (the default), whose axes point on average towards the Earth and along the mean rotation axis, the frame of lunar maps and coordinates; or `principal_axes`, the Moon's principal axes of inertia, the frame of lunar gravity fields such as GRAIL's. They differ by a constant rotation of about 100 arcseconds, which Flukt takes from NAIF's `moon_de440_250416.tf`. The file is fetched with `flukt download moon` (13 MB, 1550 to 2650). Flukt's Moon then agrees with SPICE to 2e-12 rad in orientation (4 mm at the surface; the rotation angle has grown to some 2000 rad since 2000, and the polynomials are summed in another order) and to 1.5e-14 rad/s in angular velocity in the `full` mode; the `frozen` mode keeps the pole of the epoch, which lacks the pole's own motion of 2.5e-9 rad/s.

## Gravity fields

`harmonics` computes gravity from a spherical-harmonic field: fully normalized coefficients, evaluated with the Cunningham recursion that has no singularity at the poles.

```jsonc
"gravity": { "type": "harmonics", "coefficients": "data/gem_t1_8x8.gfc", "degree": 8, "order": 8 }
```

| Key | Meaning |
|---|---|
| `coefficients` | An ICGEM file (`.gfc`, as the International Centre for Global Earth Models distributes EGM2008, EIGEN-6C4, GGM05C and others), relative to the configuration file; or a list of `[n, m, C, S]` |
| `degree`, `order` | The highest degree and order used (default: all of the file) |
| `mu` | Gravitational parameter (default: the file's `earth_gravity_constant`, else the central body's) |
| `radius` | Reference radius of the coefficients (default: the file's, else the central body's equatorial radius) |

The field is fixed to the body (its Earth-fixed frame for the Earth). A list of coefficients is the quickest way to a few terms:

```jsonc
"coefficients": [[2, 0, -4.84165e-4, 0], [2, 2, 2.43914e-6, -1.40017e-6], [3, 0, 9.57161e-7, 0]]
```

Files with time-variable terms (`gfct`, `trnd`, `asin`, `acos` lines, such as EIGEN-6S) are refused: their static part alone would be a different field. Evaluate them at the epoch first, as `tests/data/orekit/make_reference.py` does with Orekit.

The cost grows with the square of the degree: about 0.23 microseconds per evaluation at degree 8 and 1.1 at degree 20 (Clang, on the development machine). Against an independent computation with 40 digits (`tests/data/nesc_orbital/make_harmonics_reference.py`), the accelerations agree to 1e-13 of their size.

## Tides

The Sun and the Moon deform the solid Earth and move its oceans, and the wobble of the Earth's axis does both too (the pole tides). Each changes the gravity field a little. Two model types add these changes as the IERS Conventions (2010) give them (chapter 6, in its version of 2018):

```jsonc
"gravity": { "type": "harmonics", "coefficients": "EGM2008.gfc", "degree": 70 },
"solid":   { "type": "solid_tides", "tide_system": "tide_free" },
"ocean":   { "type": "ocean_tides" }     // FES2004: "flukt download fes2004"
```

**Solid Earth tides** (`solid_tides`), in the three steps of the conventions: the changes of the coefficients of degrees 2 and 3 (and of degree 4 through degree 2) from the positions of the Sun and the Moon, with nominal Love numbers of an anelastic Earth; corrections for how the Love numbers depend on the frequency of each tide (71 terms, Tables 6.5a to c); and, for a field whose `tide_system` is `zero_tide`, the permanent part of the tide left out, since such a field already holds it. `tide_system` has no default: it must match the gravity field, as the header of its ICGEM file says (EGM2008 is tide free). The positions of the Sun and the Moon come from the run's ephemerides. In a low orbit the solid tides move a satellite by about 31 m in a day.

**Ocean tides** (`ocean_tides`), from FES2004 (Lyard and others, 2006), the ocean model of the conventions: the coefficients of 18 main waves up to degree and order 100, which `flukt download fes2004` fetches from the IERS (`fes2004_Cnm-Snm.dat`, 4 MB). `degree` (default 30) and `order` choose how far the sum goes; in the low orbit of the comparisons below, degree 30 ends 1.3 cm from degree 100 after a day. The smaller waves between the main ones are added by interpolating their admittance between two main waves (Table 6.7 of the conventions, `secondary_waves`, on by default); they move that orbit by 6 cm in a day. The tides are computed exactly every `interval` seconds (default 600) and interpolated between, which is within 1e-7 of computing them at every evaluation and ten times faster. Ocean tides move a low orbit by about 2 m in a day.

**Pole tides** (`pole_tide`, on by default in both). The wobble of the Earth's rotation axis about its long-term mean deforms the solid Earth and moves the oceans. The pole tides need Earth orientation data with polar motion (`run.earth_orientation`); without them they are left out. The conventions count the wobble from the secular pole of their update of 2018, as Flukt does by default; `"mean_pole": "2010"` takes the mean pole of the conventions as first published, which Orekit uses. In 2024 the two poles are 0.1 arcseconds apart, which moves a low orbit by 33 cm in a day; the pole tides themselves move it by 26 cm with the secular pole.

Both types need the date, the Earth as the central body and ERFA. Their `mu` and `radius` are those of the gravity field the coefficients belong to (by default the central body's). A day of a low orbit takes about 0.02 s more with the solid tides, and 0.05 s more with the ocean tides to degree 30 (0.45 s to degree 100).

## The Sun, the Moon and the planets

`third_body` adds the gravity of another body as a point mass: its pull on the vehicle, less its pull on the central body (which accelerates the frame).

```jsonc
"sun":  { "type": "third_body", "body": "sun" },
"moon": { "type": "third_body", "body": "moon" }
```

`body` is `sun`, `moon`, `earth` (for flights around another body) or a planet; `mu` replaces its gravitational parameter. A third body needs an epoch. Its position is in the output `position` (relative to the central body, in the inertial frame).

**Ephemerides.** `run.ephemerides` chooses where the positions come from:

```jsonc
"run": { "epoch": "2027-06-01T12:00:00Z", "ephemerides": "de440s.bsp" }
```

- A JPL ephemeris file, such as `de440s.bsp` (DE440 from 1849 to 2150, 32 MB) or `de440.bsp` (1550 to 2650, 114 MB): the ephemerides that Orekit, SPICE and most precise tools use. `flukt download de440s` fetches it. Flukt reads NAIF's binary SPK files with segments of types 2 and 3 (Chebyshev polynomials of position, or of position and velocity), in either byte order, and agrees with SPICE to 1e-15 of the distances. DE440 has Mars and the planets beyond it only as the barycentres of their systems, which Flukt then uses. A flight that goes beyond the file's dates fails with a message that says so.
- `"erfa"` (the default): ERFA's analytic ephemerides, which need no file: the Earth and the Sun from `eraEpv00`, the Moon from `eraMoon98`, the planets from `eraPlan94`.

Either way the positions are computed exactly every `interval` seconds of the model (default 3600), at their TDB dates, and interpolated in between with cubic Hermite polynomials, which adds at most 1.5 cm for the Moon and less for the others. ERFA's ephemerides are approximations. Against JPL's DE440 at three dates in the test, their errors were:

| Position | Error |
|---|---|
| The Sun from the Earth | 2 to 5 km |
| The Moon from the Earth | 4 to 5 km |
| Venus from the Sun | 80 to 1600 km |
| Mars from the Sun | 3200 to 19000 km |
| Jupiter from the Sun | 33000 to 93000 km |

That is enough for the Sun and the Moon around the Earth (a satellite in geostationary orbit moves by under a metre in three days for it, below), but not for flights near the planets: use a JPL file for those.

## Sunlight

`radiation_pressure` is the push of sunlight on a vehicle with a constant cross-section facing the Sun (a "cannonball"):

```
F = cr * area * pressure * (1 au / d)^2 * illumination, away from the Sun
```

| Key | Meaning |
|---|---|
| `area` | Cross-section, m^2 |
| `cr` | Reflectivity coefficient: 1 for a body that absorbs all light, 2 for one that reflects it all straight back (default 1) |
| `pressure` | Pressure of sunlight at 1 au on an absorbing surface (default 4.56e-6 N/m^2) |
| `shadow` | `conical` (default): the central body's umbra and penumbra, from the overlap of the disks of the Sun and of the body as the vehicle sees them; `cylindrical`: a sharp shadow as wide as the body; `none` |

The outputs are `force` (integration frame), `illumination` (the visible fraction of the Sun's disk, from 0 in the umbra to 1 in full sunlight), and `shadow_edge` and `umbra_edge` (angles to the edges of the penumbra and the umbra, positive outside them; distances in metres for the cylindrical shadow).

**An ellipsoidal body's shadow.** The shadow is that of the body's ellipsoid, not of a sphere: positions are stretched along the body's axis by the ratio of its radii, which turns the ellipsoid into a sphere and keeps lines of sight that touch it touching it. For the Earth, entry into the shadow then agrees with Orekit's ellipsoid to the second; a sphere of the equatorial radius would be off by up to several seconds.

**Kinks.** The force falls from full to zero across the penumbra in about 8 s in low orbit, and has corners at both edges. The integrator stops at them (see Kinks above). Without the stops, the low orbit through the shadow in the Orekit comparison below ended 1.8 m from Orekit's after a day; with them, 1.0 mm. In the unit test, steps of up to 600 s and of up to 20 s end 4 mm apart after three hours without the stops, and 0.002 mm apart with them, for the conical and the cylindrical shadow alike (the cylindrical shadow switches the force on and off abruptly).

## Drag and the upper atmosphere

Drag in orbit is `drag_only` (or any aerodynamic model) together with an atmosphere that reaches that high. Two do for the Earth (and `mars` for Mars, `spacecraft.md`):

- `us1976`, the US Standard Atmosphere 1976 up to 1000 km. Above 86 km it is the standard's model of six gases (N2, O, O2, Ar, He, H) that separate by diffusion. It is one fixed atmosphere, for moderate solar activity: good for an estimate, not for predicting where a real satellite will be, because the real density at 400 km changes by a factor of about ten with the Sun.
- `nrlmsise00`, NRLMSISE-00 (Picone, Hedin and Drob, Journal of Geophysical Research 107(A12), 2002), the Naval Research Laboratory's empirical model of the air from the ground to the exosphere, one of the models most used for satellite drag. From the date, the place, the local time and the activity of the Sun and of the Earth's magnetic field, it gives the density of eight gases and the temperature. Its density is uncertain by about 15 % in the thermosphere, usually the largest error in a low orbit's prediction.

```jsonc
"atmosphere": { "type": "nrlmsise00", "space_weather": "SW-All.csv" },
"drag": { "type": "drag_only", "cd": 2.2 }
```

**Solar and geomagnetic activity.** NRLMSISE-00 takes the solar flux F10.7 of the day before, its 81-day mean centred on the day (both observed, not adjusted to 1 au), and the daily geomagnetic index Ap. They are given as numbers or expressions in the parameters `f107`, `f107a` and `ap`, or read day by day from CelesTrak's space weather file, which `flukt download space_weather` fetches: `SW-All.csv`, updated daily, with observations since 1957, daily predictions for about 45 days ahead and monthly ones for some 15 years. A parameter that is set replaces the file's value, so a run can take the file's flux with an Ap of its own, for example beyond the daily predictions, where the monthly ones have no Ap. The outputs `solar_flux`, `mean_solar_flux` and `geomagnetic_index` show the values used. Without either, or for a day the file does not have, the run stops with a message that says which value is missing.

**3-hour Ap.** With `"geomagnetic": "3_hour"`, the model takes the 3-hour values of ap over the last 57 hours instead of the daily Ap (the model's switch 9 set to -1), which follows a geomagnetic storm more closely. With `ap` set, all seven values are that number.

**Local time.** The model's input is the local apparent solar time. Flukt computes it from the Sun's direction in the Earth-fixed frame, taken from the run's ephemerides; with `"local_time": "mean"` it is UT + longitude / 15 instead, as in NRL's own examples. The two differ by the equation of time, up to 16 minutes, which changes the density by up to about 2 %. The output `local_time` shows the value used.

**Anomalous oxygen.** Above about 500 km, hot oxygen atoms and oxygen ions add to the drag. The model's authors include them in the density for drag (their routine GTD7D), and so does Flukt; `"anomalous_oxygen": false` gives the density of the other gases alone (GTD7). The number densities of all eight are outputs (`n_he`, `n_o`, `n_n2`, `n_o2`, `n_ar`, `n_h`, `n_n`, `n_anomalous_o`, per cubic metre), with `temperature` and `exospheric_temperature`. Pressure and the speed of sound are those of the gases at the local temperature, without anomalous oxygen; the ratio of specific heats is that of their mix of molecules (N2, O2) and atoms.

**Steps in the inputs.** The day of the year, the flux and the daily Ap change at each UTC midnight, and the 3-hour ap every three hours, so the density jumps there. The integrator stops exactly at these times (for ten years from the epoch), as at the breakpoints of a table.

**The code.** Flukt's NRLMSISE-00 is a translation into C++ of NRL's Fortran (`third_party/nrlmsise00`), which computes in double precision and keeps nothing from one call to the next, so runs can share it. It needs the date (`run.epoch`) and the Earth as the central body. Three days of a low orbit with drag in NRLMSISE-00 take about 0.1 s. `examples/satellite_decay.jsonc` flies a small satellite for ten days.

**Why not NRLMSIS 2.0 or 2.1.** NRL's newer models of the same family are left out of Flukt on purpose, because of their license, not their physics. Their code and coefficients come with NRL's "MSIS® Software Open Source Academic Research License Agreement" (NRL-SOF-014-1), which allows use "solely for research, academic, and non-profit purposes", prohibits commercial use, and counts a translation into another programming language as a derivative work, which must be delivered to NRL and carry the agreement's terms. Flukt is under the MIT license, which allows any use, so it cannot contain a translation of them (decided on 2026-11-24, after reading the agreement of NRLMSIS 2.1). NRLMSISE-00 is a work of the US Government in the public domain and stays Flukt's model of the thermosphere. Whoever has accepted NRL's agreement can still fly with NRLMSIS 2.x: compute its densities with NRL's own code and give them to a `custom` atmosphere, as tables or through a callback (`guidance_and_control.md`), or wrap NRL's code in a plugin of their own (`plugins.md`) that is not part of Flukt.

## The gravity-gradient torque

`gravity_gradient` is the torque of a point-mass central body on the vehicle's mass distribution:

```
M = 3 mu / r^3 * (u x I u)
```

with `u` the unit vector from the body's centre to the vehicle in body axes and `I` the inertia tensor. `mu` defaults to the central body's. It needs `"motion": "6dof"` to have any effect.

## Attitude in orbit

The local orbit frame (LVLH, local vertical, local horizontal) has z towards the centre of the central body, y against the orbit's angular momentum, and x completing the triad, along the velocity for a circular orbit. It is computed from the inertial position and velocity.

An initial attitude can be given relative to it, or to the inertial frame, by yaw, pitch and roll:

```jsonc
"attitude": { "lvlh": { "yaw": 0, "pitch": 0, "roll": 0 } }
"attitude": { "inertial": { "yaw": 0.1, "pitch": 1.2, "roll": 0, "sequence": "123" } }
```

`sequence` is `321` (default: yaw, then pitch, then roll, as everywhere in Flukt) or `123` (roll, then pitch, then yaw, as some orbital tools use); `euler`, relative to north-east-down, takes it too. The outputs `body.lvlh_yaw`, `body.lvlh_pitch`, `body.lvlh_roll` and `body.inertial_yaw`, `body.inertial_pitch`, `body.inertial_roll` give the attitude back as 3-2-1 angles.

An attitude from a star tracker or an attitude file is usually a quaternion relative to the inertial frame. `frame` says which frame a quaternion [w, x, y, z] is relative to: `ned` (the default), `inertial` or `lvlh`. It maps body components to that frame's, as the quaternion of the Euler angles does:

```jsonc
"attitude": { "quaternion": [0.9239, 0, 0.3827, 0], "frame": "inertial" }
```

A spacecraft that holds its attitude in the local orbit frame turns with it, at the orbit's rate. Its rates can be given relative to that frame, so that zero means holding the attitude:

```jsonc
"angular_velocity": { "lvlh": [0, 0, 0] }
```

The frame turns about the orbit's angular momentum at h / r² (for a circular orbit, the mean motion). Its slow turn about the radius, which accelerations across the orbit's plane cause (J2 makes it about a thousandth of the orbit's rate in low orbit), is left out.

## Initial states

A Cartesian position or velocity is in the integration frame unless `frame` says otherwise:

```jsonc
"position": { "cartesian": [6878137, 0, 0], "frame": "inertial" },
"velocity": { "cartesian": [0, 4728.6, 5965.9], "frame": "j2000" }
```

| `frame` | Meaning |
|---|---|
| `integration` (default) | The integration frame |
| `inertial` | The inertial frame: the GCRS for the Earth with an epoch, or the body's ICRF-aligned frame |
| `j2000` | The mean equator and equinox of J2000 (EME2000), which differs from the ICRF by the frame bias of about 23 milliarcseconds; many orbit catalogues and older tools use it |

A velocity in the inertial or J2000 frame is an inertial velocity, also when the integration frame turns with the body.

### Orbital elements

`orbit` gives the position and the velocity together, as the osculating Keplerian elements of an orbit about the central body:

```jsonc
"initial_state": {
  "orbit": { "semi_major_axis": 6878137, "eccentricity": 0.001,
             "inclination": { "value": 51.6, "unit": "deg" },
             "right_ascension": { "value": 30, "unit": "deg" },
             "argument_of_periapsis": 0, "true_anomaly": { "value": 45, "unit": "deg" } },
  "attitude": { "lvlh": { "yaw": 0, "pitch": 0, "roll": 0 } }
}
```

| Key | Meaning |
|---|---|
| `semi_major_axis` | m; negative for a hyperbola |
| `eccentricity` | 0 for a circle (default), below 1 for an ellipse, above 1 for a hyperbola; not 1 |
| `inclination` | To the xy plane of the frame |
| `right_ascension` | Of the ascending node, from the frame's x axis |
| `argument_of_periapsis` | From the ascending node |
| `true_anomaly` or `mean_anomaly` | Where on the orbit; one of them. The mean anomaly is turned into the true one by Kepler's equation (`M = E - e sin E`, or `M = e sinh H - H` for a hyperbola). |
| `mu` | The gravitational parameter of the elements; the central body's by default |
| `frame` | `inertial` (default) or `j2000`, as for Cartesian states above |

The angles are in radians unless given with a unit; inclination, node and argument of periapsis default to 0. In the inertial frame of the `simple` mode, whose z axis is the Earth's axis at the epoch, the inclination is to the equator of the epoch, as `orbit.inclination` reports it; in the GCRS (`frozen` and `full`) the frame's xy plane is the mean equator of J2000, which the Earth's equator has left by some 0.15 degrees.

### Two-line element sets

`tle` starts the vehicle where a two-line element set puts its object at the run's epoch, as SGP4 propagates it (below and `spacecraft.md`). Here Vanguard 1 in June 2000, a TLE of Vallado's test set:

```jsonc
"run": { "central_body": "earth", "epoch": "2000-06-28T12:00:00Z", "earth_orientation": "full" },
"setup": {
  "initial_state": {
    "tle": ["1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753",
            "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667"],
    "attitude": { "lvlh": { "yaw": 0, "pitch": 0, "roll": 0 } }
  }
}
```

A third line first, the object's name, may be given too. SGP4 gives the object's position and velocity in TEME, the "true equator, mean equinox" frame of TLEs. Flukt turns them into the Earth-fixed frame by the sidereal time of 1982 at UT1 and by polar motion, as the run's Earth orientation has them, and from there into the integration frame; the velocity, relative to the Earth on the way, is made inertial with the Earth's rotation. This is the conversion of Vallado, Crawford, Hujsak and Kelso (2006), which makes the state independent of how TEME's equinox is defined. UT1 and polar motion therefore matter as for any Earth-fixed position: without Earth orientation data, UT1 - UTC is taken as zero, which moves the state by up to 400 m.

**What a TLE is.** A TLE holds mean elements that the US Space Force fits to tracking, for SGP4 and nothing else: they are not osculating elements, and only SGP4 turns them into a position. Even so, the position is good to about a kilometre near the TLE's epoch, and the error grows by one to a few kilometres a day, more in low orbits as the atmosphere changes. A flight that starts from a TLE starts with that error; the vehicle then follows Flukt's own models, not SGP4's. The `sgp4` model (`spacecraft.md`) gives the object as SGP4 propagates it, alongside.

**Time since the epoch.** SGP4 takes the time since the TLE's epoch, which Flukt counts in elapsed seconds (TAI). Across a leap second this is one second more than the difference of the two UTC dates, which python-sgp4 and Skyfield take; there have been none since 2017.

## How it is checked

**Against Orekit.** `tests/validation/test_orekit.cpp` flies eleven cases that Orekit 13 (the open-source flight dynamics library of CS Group) also flew, with the same gravity field, Earth orientation data and gravitational parameters (`tests/data/orekit`), through orekit-jpype 13.1. Orekit uses DE440 for the Sun, the Moon and the planets; Flukt flies each case twice, with ERFA's ephemerides and with DE440 (extracts in `tests/data/jpl`). The largest distances between the two over each run:

| Case | Duration | With ERFA's ephemerides | With DE440 |
|---|---|---|---|
| Low orbit, EIGEN-6S to degree and order 20 | 1 day | 0.9 mm | 0.9 mm |
| Low orbit, Sun and Moon | 1 day | 0.9 mm | 0.3 mm |
| Low orbit, sunlight without shadow | 1 day | 0.3 mm | 0.3 mm |
| Low orbit, Sun, Moon, sunlight and the Earth's shadow | 1 day | 1.0 mm | 0.3 mm |
| Low orbit, drag in NRLMSISE-00 (drag moves it by 7.9 km) | 1 day | 7.1 mm | 7.1 mm |
| Low orbit, solid Earth tides (they move it by 31 m) | 1 day | 0.3 mm | 0.3 mm |
| Low orbit, ocean tides to degree 20 (1.8 m) | 1 day | 0.3 mm | 0.3 mm |
| Low orbit, both tides and both pole tides, zero-tide field | 1 day | 0.3 mm | 0.3 mm |
| Geostationary orbit, Sun, Moon, sunlight and shadow | 3 days | 0.65 m | 0.2 mm |
| Around the Moon, with the Earth and the Sun | 1 day | 6.4 cm | 1.7 cm |
| Around the Sun near the Earth's orbit, with Venus, the Earth, Mars and Jupiter | 30 days | 15 m | 1.8 mm |

With the same ephemerides, the two agree to about a millimetre, also over 30 days in solar orbit, and to 7 mm with drag in NRLMSISE-00, where Orekit too takes the local apparent solar time and includes anomalous oxygen (with the mean solar time Flukt would be 0.9 m away). Around the Moon 1.7 cm remain, which points of the ephemeris every 5 minutes instead of every hour do not change; they have not been traced yet.

The low orbit through the shadow showed something worth knowing: with its usual settings (steps of up to 300 s), Orekit's own orbit was 1.9 m from its orbit with short steps after a day, although Orekit also stops at the edges of the shadow. The reference for that case therefore uses steps of at most 3 s.

**Against NASA's check cases.** `tests/validation/test_nesc_orbital.cpp` flies 21 of the 26 orbital cases of NASA/TM-2015-218675: circular and elliptical orbits with point-mass gravity or the GEM-T1 field to degree and order 4 or 8, the Sun and the Moon, the gravity-gradient torque, applied forces and torques, and tumbling and spinning vehicles, over 8 hours each. Flukt stays within the range of the participating tools or close to it: inertial positions at most 4.6 cm outside it (in the cases with the 8x8 field), velocities 6e-5 m/s, Euler angles relative to the local orbit frame 7e-9 rad and rates 6e-14 rad/s. Earth-fixed positions lie 0.3 to 1 m outside the range from the start: the tools used an older model of the Earth's orientation, about 10 milliarcseconds from IAU 2006/2000A. The other five cases need data that is not public (see `tests/data/nesc_orbital/README.md`).

**Tides.** In the Orekit cases above, Orekit computes the tides as Flukt does, from the same tables, and exactly at every step; the case with the pole tides uses Orekit's mean pole of 2010. `tests/unit/test_tides.cpp` checks the solid tides against the closed formula of the degree-2 tide of an elastic Earth (Montenbruck and Gill), which they match to 0.9 %, the spread of the Love numbers; the permanent tide of a zero-tide field; the interpolated ocean tides against the exact ones (within 8e-8); and that the pole tides need polar motion.

**NRLMSISE-00.** `tests/unit/test_nrlmsise00.cpp` checks the model against NRL's 17 published test cases and against NRL's code (through pymsis) at 300 random points from the ground to 1000 km; `validation.md` gives the results.

**Unit tests.** `tests/unit/test_orbits.cpp` and `tests/unit/test_integrators.cpp` check DOP853 against exact solutions and its convergence order, tolerances per state, Kepler orbits around other bodies in both integration frames, changed constants, the ephemerides against DE440, the harmonics against the independent computation and the J2 model, and the shadow crossings. `tests/unit/test_frames_time.cpp` checks the IAU rotation models against SPICE, and `tests/unit/test_jpl.cpp` the positions read from DE440 and the Moon's orientation from JPL's file against SPICE (`tests/data/jpl`).

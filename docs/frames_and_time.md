# Frames and time

A flight over the rotating Earth involves two frames: an inertial frame, in which Newton's laws hold, and the Earth-fixed frame, in which launch sites, the ground and the atmosphere stay put. How the Earth turns between them depends on the date. Flukt models that turning at three levels of accuracy, from a plain spin to the full IAU 2006/2000A model of precession, nutation and polar motion. It uses ERFA, the open-source edition of the IAU's SOFA library, for the full model and for time scales.

This page is about the Earth. Other central bodies, which turn as the IAU's models say, are in `orbits.md`.

## The epoch and time scales

Simulation time (`time`) is in seconds from the epoch. The epoch is set in `run`:

```jsonc
"run": { "central_body": "earth", "epoch": "2027-06-01T12:00:00Z" }
```

The epoch is a date and time in ISO 8601 form, followed by its time scale:

| Written | Time scale |
|---|---|
| `2027-06-01T12:00:00Z` or `... UTC` | Coordinated Universal Time |
| `2027-06-01T12:00:00 TAI` | International Atomic Time |
| `2027-06-01T12:00:00 TT` | Terrestrial Time, TAI + 32.184 s |
| `2027-06-01T12:00:00 TDB` | Barycentric Dynamical Time, at the geocentre |
| `2027-06-01T12:00:00 GPS` | GPS time, TAI - 19 s |

The seconds may have a fraction (`12:00:00.25Z`). A space may replace the `T`. A second of 60 is accepted only at the end of a UTC day that has a leap second.

**How time runs.** Simulation time runs in SI seconds, at the rate of TAI and TT. UTC follows it except at leap seconds, which ERFA knows up to its release (the last leap second so far was at the end of 2016). UTC is defined from 1960 on, so epochs must be in 1960 or later.

**Dates during a run.** With an epoch, these variables give the date of the current moment as a modified Julian date (MJD = JD - 2400000.5), to about a microsecond:

| Variable | Time scale |
|---|---|
| `time.mjd_utc` | UTC. On a day that ends with a leap second, the fraction of the day counts 86401 seconds, as in ERFA and Astropy. |
| `time.mjd_tai` | TAI |
| `time.mjd_tt` | TT |
| `time.mjd_tdb` | TDB at the geocentre |
| `time.mjd_ut1` | UT1, as the Earth orientation uses it (see below) |

The calendar date and the time of day, in UTC, are variables too, for expressions and tables (a table of an atmosphere by season, a force that depends on the time of day):

| Variable | Meaning |
|---|---|
| `time.year`, `time.month`, `time.day` | The date |
| `time.day_of_year` | 1 at the start of 1 January, with the fraction of the day that has passed: 1.5 at noon on 1 January, 366.25 at 06:00 on 31 December of a leap year |
| `time.seconds_of_day` | Seconds since midnight; a day that ends with a leap second has 86401 |

They change abruptly at midnight (and `time.day_of_year` at the new year). When the flight depends on them, the integrator stops exactly at each UTC midnight, for ten years from the epoch. In a build without ERFA, which knows no leap seconds, they count the run's seconds as UTC seconds.

Without an epoch there is no date: the Earth rotation angle is zero at time zero, and the `time.mjd_*` and calendar variables are not available.

## Earth orientation

`run.earth_orientation` chooses how the Earth turns:

| Mode | What it does | The inertial frame | Cost per evaluation |
|---|---|---|---|
| `simple` | A spin about the Earth's z axis at a constant rate | z along the Earth's rotation axis; x along the Earth-fixed x axis at Earth rotation angle zero | 15 ns |
| `frozen` (default with an epoch) | The full orientation at the epoch: precession, nutation and polar motion. After that only the Earth rotation angle advances, linearly in time. | The GCRS | 15 ns, after 32 us at setup |
| `full` | The full orientation all along. It is computed exactly every `interval` seconds of simulated time and interpolated in between. | The GCRS | 95 ns, plus 32 us per interval of simulated time |

The costs were measured with Clang on the development machine (`bench/rocket_benchmark.cpp`). For scale: a day of a low orbit with J2 gravity, the cheapest model there is, ran in 0.8 ms with `simple`, 1.4 ms with `frozen` (J2 then needs the Earth's axis in the GCRS) and 4.0 ms with `full`. With aerodynamics, thrust and more, the difference shrinks in proportion.

`examples/earth_orientation.jsonc` flies a satellite for three hours with `full` and measured data; `examples/compare_with_astropy.py` runs it and compares its positions and dates with Astropy.

Without an epoch only `simple` is possible, and it is the default. A build without ERFA also has only `simple`; there it is the default with an epoch too. The mode used is written into the resolved configuration of every output, so that results always say which one they came from.

**The GCRS.** In the `frozen` and `full` modes the inertial frame is the Geocentric Celestial Reference System: centred on the Earth, with the axes of the International Celestial Reference System (close to the mean equator and equinox of J2000). Orbits and positions in this frame can be compared directly with other tools and catalogues. In the `simple` mode the inertial frame is aligned with the Earth's rotation axis of the epoch instead. That axis has moved away from the GCRS pole by precession and nutation since 2000: by 0.15 degrees in 2027.

**Accuracy.** Relative to the full IAU 2006/2000A model, as tested:

- `full`: with the default interval of 3600 s, the interpolated orientation is within 1e-13 rad of the exact one: below a micrometre at the Earth's surface. A shorter interval only costs time.
- `frozen`: the orientation drifts away from the full one as precession and nutation go on. After one day the difference was 0.08 arcseconds in the test (2.4 m at the surface); it grows to a few tenths of an arcsecond over days. Flights of minutes or hours hardly notice.
- `simple`: motion relative to the ground is nearly the same as with the other modes, because the rotation rate is the same. Inertial positions differ from the GCRS as described above, and polar motion is left out (about 0.3 arcseconds, some 10 m at the surface).

The IAU 2006/2000A model itself is accurate to about 0.3 milliarcseconds, a centimetre at the surface. Measured celestial pole offsets (`dx` and `dy` below) correct most of that.

```jsonc
"earth_orientation": "full"                                    // or "simple", "frozen"
"earth_orientation": { "mode": "full", "interval": 600 }       // seconds, at most 86400
```

### Earth orientation data

The Earth's rotation is not entirely predictable. The IERS measures it and publishes, for each day, the difference UT1 - UTC, the polar motion and the celestial pole offsets. Flukt takes them as optional data. Without data they are zero, which puts the Earth's rotation off by up to 0.9 s (400 m at the equator in inertial terms) and its pole off by about 10 m.

| Key | Quantity | Unit |
|---|---|---|
| `ut1_minus_utc` | UT1 - UTC | s |
| `lod` | Excess length of day: how much longer than 86400 s a day of the Earth's rotation lasts. It sets how fast UT1 - UTC changes. | s |
| `x`, `y` | Polar motion | arcseconds |
| `dx`, `dy` | Celestial pole offsets from IAU 2006/2000A | arcseconds |

The simplest way is a file of the IERS, which `flukt download eop` fetches:

```jsonc
"earth_orientation": { "mode": "full", "data": "finals2000A.all" }
```

Two files are read:

| File | `flukt download` | What it holds |
|---|---|---|
| `finals2000A.all` | `eop` | Final values since 1973 (Bulletin B, from the C04 series) and, after them, the daily rapid values and a year of predictions (Bulletin A). Updated daily. |
| `EOP_20_C04_one_file_1962-now.txt` | `eop_c04` | The final values since 1962 (EOP 20 C04), some weeks behind the present. |

Flukt recognises the format by its content, and takes from `finals2000A` the final values where it has them and the rapid values and predictions after them. The predictions lack the length of day, and beyond a few months the pole offsets; each quantity is then interpolated over the days that have it, and UT1's rate comes from its neighbouring values. Results record whether the file holds predictions and from which date (see Tracing results in `user_guide.md`). The older file `finals.all`, with the nutation of IAU 1980 instead of pole offsets, has the same layout but is not meant for IAU 2006/2000A: use `finals2000A`.

The values can also be constants:

```jsonc
"earth_orientation": {
  "mode": "full",
  "data": { "ut1_minus_utc": -0.1053, "lod": 0.0007, "x": 0.1234, "y": 0.3815 }
}
```

or a table along UTC dates, one value per date for each quantity given:

```jsonc
"data": {
  "mjd":           [61556, 61557, 61558],
  "ut1_minus_utc": [0.0421, 0.0414, 0.0408],
  "x":             [0.1342, 0.1351, 0.1360],
  "y":             [0.3871, 0.3866, 0.3861]
}
```

- **Values typed in.** IERS Bulletin A gives `dx` and `dy` in milliarcseconds: divide them by 1000.
- **Interpolation.** Between the rows of a table, each quantity is interpolated smoothly (piecewise cubic, with a continuous rate). UT1 - UTC is interpolated as UT1 - TAI, which has no jumps at leap seconds. If `lod` is given, it sets the rate of UT1 at each row. Beyond the table, each quantity continues with its value and rate at the nearest end.
- **Constants with `lod`.** UT1 - UTC changes at the rate the length of day gives, from its value at the epoch.
- **The epoch must lie within a table.**
- **Which mode uses what.** `full` follows the data through the run. `frozen` uses the values at the epoch, and the rate of UT1 there. `simple` uses only UT1: its value and rate at the epoch.

## Variables

| Variable | Meaning |
|---|---|
| `frame.c_int_fixed` | Maps Earth-fixed components to the integration frame |
| `frame.c_inertial_fixed` | Maps Earth-fixed components to the inertial frame (the GCRS with `frozen` and `full`) |
| `frame.angular_velocity` | The Earth's angular velocity relative to inertial space, in integration-frame components. With `full` it includes the slow turning of precession, nutation and polar motion. |
| `frame.angular_acceleration` | Its rate of change; zero except with `full` |
| `frame.rotation_angle` | The Earth rotation angle, in [0, 2 pi) |
| `inertial.position`, `inertial.velocity` | Position and velocity in the inertial frame, whatever the integration frame |
| `geo.position_fixed`, `geo.velocity_fixed` | Position and velocity relative to the Earth, in Earth-fixed components (the ITRS) |

**Integrating in the Earth-fixed frame.** With `"integration_frame": "earth_fixed"`, the equations of motion include the Coriolis, centrifugal and, with `full`, Euler terms of the Earth's complete angular velocity. A flight integrated in either frame therefore gives the same result: in the tests, a six-hour orbit agreed to 0.02 mm in every mode.

**Starting on the ground.** A starting position given as `geodetic` coordinates goes to the integration frame, and the simulation computes the altitude back from there. Rounding in that round trip is about a nanometre either way. If it put the start below the given altitude, a flight that starts on the ground would already be below it, and `"stop": "geo.altitude < 0"` would end it at once. So the start is placed a few nanometres above the given altitude: never below it.

**Gravity.** The J2 term, and a field of spherical harmonics (`orbits.md`), act in the Earth-fixed frame, also when its z axis is not the z axis of the inertial frame.

**Orbits.** `orbit.inclination` is measured from the Earth's equator of the moment (perpendicular to its rotation axis), in every mode and frame.

## How it is checked

`tests/unit/test_frames_time.cpp` checks:

- time scales and leap seconds against the values in ERFA's own test program, and against Astropy for dates from 1965 to 2027, including during a leap second;
- the conversion between Earth-fixed and GCRS positions and velocities against Astropy, for a point on the ground, a low orbit and a geostationary point at four dates, with the Earth orientation data that Astropy used (positions within a micrometre, velocities within 1e-5 m/s);
- the celestial-to-terrestrial matrix, with polar motion and celestial pole offsets, against ERFA;
- a table of Earth orientation data against Astropy between its rows (a few millimetres, because Astropy interpolates linearly);
- the `full` mode against the exact orientation, and its angular velocity and acceleration against the derivatives of its orientation;
- flights integrated in the inertial and in the Earth-fixed frame against each other.

The Astropy values are in `tests/data/frames/reference.json`, written by `tests/data/frames/make_reference.py`, which records the versions it used.

## From C++ and Python

In C++, `flukt/time/time.hpp` has `Epoch::parse`, `parse_date`, `to_tai`, `from_tai`, `tai_minus_utc` and `format_date`, and `flukt/frames/orientation.hpp` has `EarthOrientation`, which gives the orientation, angular velocity and its rate at any time. In Python, `flukt.has_erfa` tells whether the module has ERFA.

# Spacecraft

The physics of a spacecraft's attitude and orbit beyond gravity and drag: the Earth's magnetic field and the torque it exerts on magnetorquers and on the vehicle's residual dipole, reaction wheels, sunlight, the vehicle's surfaces as flat plates that sunlight, the Earth's albedo and infrared, and the thin air push on, and other objects in orbit from their TLEs; and for entering an atmosphere, the air of Mars and the heating of the vehicle's nose. `orbits.md` describes orbits, central bodies, gravity fields, third bodies and sunlight; `sensors.md` the sensors, the magnetometer among them; `reference.md` every model type with its parameters.

## The Earth's magnetic field

A model with the role `magnetic`, named `magnetic`, gives the field at the vehicle:

```jsonc
"run": { "central_body": "earth", "epoch": "2026-03-01T06:00:00Z" },
"setup": { "models": { "magnetic": { "type": "igrf" } } }
```

| Type | Model | Years |
|---|---|---|
| `igrf` | IGRF-14, the International Geomagnetic Reference Field of IAGA: spherical harmonics to degree 13 | 1900 to 2030 |
| `wmm` | WMM2025, the World Magnetic Model of NOAA and NGA: spherical harmonics to degree 12, the standard of navigation | 2025 to 2030 |
| `dipole` | A dipole at the centre of the central body, fixed in it, with the moment `dipole` (A m^2, fixed frame): for other bodies, rough estimates, or tests | any |

Both spherical-harmonic models give the main field, the part that comes from the Earth's core, and how it changes over the years. Their coefficients are part of Flukt (`third_party/geomag`). Between IGRF's five-yearly epochs the coefficients are interpolated linearly in the decimal year, and after the last epoch they follow its secular variation, as both models define. The date is the run's UTC date (`run.epoch` plus the time), as a decimal year. Outside a model's years the run stops with a message, as for a table out of range.

The outputs are `magnetic.field` (integration frame), `magnetic.field_ned` (north, east, down), `magnetic.field_body` (body frame), all in tesla, and `magnetic.intensity`, `magnetic.declination` (east of true north) and `magnetic.inclination` (below the horizontal). At 500 km the field is 20 to 50 microtesla; at the ground 25 to 65.

From Python, `flukt.magnetic_field("igrf", 2026.2, latitude, longitude, altitude)` gives the field's north, east and down components at a point, without a simulation.

## Magnetic torque

A magnetic dipole `m` in the vehicle feels the torque `m x B` in the field `B`. The model type `magnetic_dipole` adds it:

```jsonc
"torquers": { "type": "magnetic_dipole", "dipole": ["torquer_x", "torquer_y", "torquer_z"] },
"residual": { "type": "magnetic_dipole", "dipole": [0.02, -0.01, 0.05] }
```

The dipole (A m^2, body frame) is a parameter: magnetorquers take it from a controller, which commands the dipole and keeps it within the torquers' saturation; the residual dipole of the vehicle's electronics is a constant. The output is the `moment` about the centre of mass.

Detumbling with the B-dot law, for example, commands `m = -k dB/dt` from the magnetometer's samples (`sensors.md`): a Lua or Python controller differences two samples, or a `pid` controller with only `kd` on each axis does it for one axis at a time.

## Reaction wheels

A reaction wheel is a rotor of the vehicle (`vehicle_physics.md`) that a motor turns. The model type `reaction_wheel` is the motor and the wheel's speed; the rotor carries the angular momentum:

```jsonc
"vehicle": { "rotors": { "wheel_x": { "axis": [1, 0, 0], "inertia": 0.002, "speed": "rw_x.speed" } } },
"models": {
  "rw_x": { "type": "reaction_wheel", "rotor": "wheel_x", "torque": "command_x",
            "max_torque": 0.01, "max_speed": 630, "viscous_friction": 1e-7 }
}
```

The motor's `torque` (a controller's command) is held to `max_torque` and cut where the wheel is at `max_speed`; the bearing's friction is viscous and Coulomb (`coulomb_friction`, fading in below 0.1 rad/s). The wheel's speed is the model's state, `rw_x.speed`, which the rotor's `speed` names. The torque that turns the wheel turns the vehicle the other way, through the rotor's angular momentum, as it does in a real spacecraft. A momentum wheel is the same with a speed held away from zero (`"initial_speed"`). The outputs are `motor_torque`, `acceleration` and `momentum`.

## Sunlight

The model type `sunlight` gives, at the vehicle, the direction to the Sun (`direction`, integration frame; `direction_body`), its `distance`, the fraction of its disk the central body leaves visible (`illumination`, with the conical or cylindrical shadow of `radiation_pressure`), and the `flux` of its light there, 1361 W/m^2 at 1 au by default (`solar_flux`). It needs an epoch. The plates and the sun sensor (`sensors.md`) take the Sun from it. The integrator stops at the edges of the shadow.

## Flat plates

The model type `plates` describes the vehicle's surfaces as flat plates, each pushed by light and air on its own:

```jsonc
"surfaces": {
  "type": "plates", "sunlight": "sunlight", "earth_radiation": true,
  "plates": [
    { "area": 0.5, "normal": [1, 0, 0], "position": [0.25, 0, 0], "specular": 0.2, "diffuse": 0.3, "drag_coefficient": 2.2 },
    { "area": 0.5, "normal": [-1, 0, 0], "position": [-0.25, 0, 0], "specular": 0.2, "diffuse": 0.3, "drag_coefficient": 2.2 }
  ]
},
"array": {
  "type": "plates", "sunlight": "sunlight", "axis": [0, 1, 0], "angle": "array_angle",
  "plates": [ { "area": 2.0, "normal": [0, 0, -1], "position": [0, 1.5, 0], "specular": 0.05, "diffuse": 0.1 } ]
}
```

Each plate has an `area`, an outward `normal` and a `position` (where its forces act; body frame), the fractions of light it reflects like a mirror (`specular`) and diffusely (`diffuse`; the rest it absorbs), and a `drag_coefficient`. A plate is one-sided: light or air on its back does nothing, so a solar array is two plates, back to back.

- **Sunlight**, with a `sunlight` model: light of pressure `p` (the flux over the speed of light) from the direction `e` pushes a plate facing it (`cos(t) = n . e > 0`) with `-p A cos(t) [(1 - s) e + (2 s cos(t) + 2 d / 3) n]`.
- **The Earth's albedo and infrared** (`"earth_radiation": true`): the light the Earth reflects and the heat it radiates, after Knocke, Ries and Tapley (1988). The visible Earth, a sphere of the equatorial radius, is cut into rings around the point below the vehicle and sectors around it (`earth_resolution`, 5 degrees by default). Each piece sends Lambertian light: its albedo times the sunlight falling on it, if it is lit, and its infrared, a quarter of the sunlight times its emissivity, at all times. Albedo and emissivity follow Knocke's zonal model of latitude and season. Each plate takes each piece's light as it faces it. At 500 km this is some 0.1 to 0.4 of the push of direct sunlight on a plate facing the Earth.
- **Drag** in free-molecular flow, with the atmosphere: a plate moving into the air (`cos(a) = n . v > 0`, with `v` the direction of motion through it) feels `-q Cd A cos(a)` along that motion.

The plates may turn together about an `axis` through a `pivot` by the parameter `angle`, as a solar array that follows the Sun. The model writes `force`, `force_body`, `moment` (about the centre of mass), the parts `radiation_force_body`, `earth_radiation_force_body` and `drag_force_body`, and `earth_flux`, the Earth's albedo and infrared added up as a pressure vector.

## Objects from TLEs: SGP4

The model type `sgp4` is another object in orbit, as a two-line element set describes it: a station to meet, a satellite to point at, or the published orbit of the vehicle itself to compare the simulation with.

```jsonc
"vanguard": { "type": "sgp4",
              "tle": ["1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753",
                      "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667"] }
```

It propagates the TLE with SGP4 and, for periods of 225 minutes or more, its deep-space part SDP4: the analytic theory that TLEs are made for, in the revision of Vallado, Crawford, Hujsak and Kelso (AIAA 2006-6753, "improved" mode, WGS-72 constants), which Flukt implements anew from its equations. Its states are turned from TEME into the integration frame as for the `tle` initial state (`orbits.md`). The outputs are its `position` and `velocity` (integration frame; the velocity as the vehicle's `state.velocity`), from the vehicle to it `relative_position`, `relative_velocity` and `direction_body` (a unit vector in body axes), the `range` and `range_rate`, and `time_since_epoch`. It needs the Earth as the central body and an epoch. Where SGP4 gives up on an orbit (one that has decayed, or whose eccentricity has left its range), the run stops with SGP4's reason.

The object follows SGP4, not Flukt's models: its accuracy is the TLE's, about a kilometre near the epoch and some kilometres a day after (`orbits.md`).

## The atmosphere of Mars

The atmosphere type `mars` is NASA Glenn Research Center's engineering fit to the air of Mars, for a central body `mars`:

```
p = 0.699 kPa exp(-0.00009 h)
T = -31 C - 0.000998 h      below 7000 m
T = -23.4 C - 0.00222 h     above
rho = p / (0.1921 (T + 273.1))      p in kPa, T in C
```

with `h` the altitude in metres (`geo.altitude`, above the IAU ellipsoid of Mars). The fit's temperature falls through absolute zero at 112 km; it is held at `minimum_temperature` (130 K by default, the order of the temperatures that entry probes measured from 50 to 100 km), which the fit reaches at 53 km. The speed of sound takes `gamma` 1.29, the ratio of specific heats of carbon dioxide, and the gas constant 192.1 J/(kg K) of the fit. The fit's two layers meet with a step of 1 K at 7 km, and the floor makes a corner in the temperature; the integrator stops at both. At the surface the density is 0.015 kg/m^3, at 40 km 6e-4 and at 100 km 3.5e-6.

It is one mean atmosphere, without the seasons, the time of day, latitude or dust storms, which change the density of the real one by tens of per cent. For a measured or modelled profile, such as one from the Mars Climate Database, use the `custom` atmosphere with tables of `geo.altitude`.

## Heating at the nose

The model type `stagnation_heating` gives the convective heat flux at the stagnation point of a blunt nose of radius `nose_radius`, by Sutton and Graves's formula (NASA TR R-376, 1971):

```
q = k sqrt(rho / R_n) V^3
```

with `rho` the atmosphere's density and `V` the airspeed. `k` (`coefficient`) depends on the gases: 1.7415e-4 kg^0.5/m for the Earth's air and 1.9027e-4 for the carbon dioxide and nitrogen of Mars, the defaults for those central bodies; for others it must be given. The outputs are `heat_flux` (W/m^2) and the state `heat_load` (J/m^2), its integral since the start. The flux is the one into a cold wall in continuum flow; the heat the hot gas behind the shock radiates, which matters above some 10 km/s at the Earth and 7 km/s at Mars, is left out (`simplifications.md`).

`examples/mars_entry.jsonc` flies a probe from 125 km at 5.8 km/s to its parachute: a peak of 34 W/cm^2 at 54 km, 1740 J/cm^2 in all.

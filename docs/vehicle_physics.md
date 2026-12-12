# Vehicle physics

The physics that aircraft, airships, balloons and landers need beyond forces and moments that depend only on the state: forces that depend on the accelerations, the added mass of the air or water a body sets moving, the angular momentum of parts that spin inside the vehicle, propellers, parachutes, buoyancy, the ground and its height, landing gear, and days warmer or colder than the standard atmosphere. `user_guide.md` describes the vehicle and its models; `aircraft.md` the aerodynamics of aircraft; `reference.md` lists every model type with its parameters.

## Forces that depend on the accelerations

Some forces depend on how the vehicle accelerates. An aircraft's tail meets the downwash the wing shed a moment earlier, which gives the lift and pitching moment terms in the rate of the angle of attack (`CL_alpha_dot`, `Cm_alpha_dot`); a body moving through air or water drags some of it along (the added mass, below). The equations of motion compute the accelerations from the forces, so such forces and the accelerations have to be found together.

Flukt does this by itself. A force or moment may read `aero.alpha_rate`, `aero.beta_rate`, `aero.airspeed_rate`, `aero.velocity_body_rate`, `aero.angular_acceleration`, or the accelerations themselves (`motion.acceleration`, `motion.specific_force`, `motion.angular_acceleration`). When it does, the models that depend on the accelerations and the equations of motion become one set of equations for the accelerations, which Flukt solves at every evaluation:

```jsonc
"aerodynamics": {
  "type": "coefficients", "force_axes": "stability",
  "force_coefficients": ["cd", 0, "cl_0 + cl_alpha * aero.alpha + cl_alpha_dot * aero.alpha_rate * 1.5 / (2 * aero.airspeed)"],
  "moment_coefficients": [0, "cm_0 + cm_alpha * aero.alpha + cm_q * q_hat + cm_alpha_dot * aero.alpha_rate * 1.5 / (2 * aero.airspeed)", 0]
}
```

The solution is exact, not an approximation through a filter or the previous step's rates. Flukt evaluates the models with trial accelerations, one more time per unknown, and takes the step of Newton's method. When the forces are linear in the accelerations, as alpha-dot terms and added mass are, that step lands on the solution and one more evaluation confirms it. Otherwise the steps go on, with a new Jacobian where they slow down, until they are within 1e-12 of the values. A flight with alpha-dot terms costs about five times the models' evaluations per step, where only the linear acceleration is unknown; only the models that the accelerations feed back to are evaluated again. Forces that leave no acceleration that fits end the run with a message. An example is a force that cancels the vehicle's whole mass.

The rates of the air data take the wind as fixed relative to the ground and leave out how fast the turbulence's rotation changes (`simplifications.md`).

`validation.md` checks the alpha-dot terms against an independent integration of the same aircraft.

The examples use all of this: `light_aircraft.jsonc` (alpha-dot terms, a propeller on a rotor, landing gear), `f16_landing.jsonc` (landing gear on NASA's F-16), `weather_balloon.jsonc` (buoyancy, added mass, a parachute) and `airship.jsonc` (buoyancy, Lamb's added mass and Munk's moment, propellers).

## Added mass

A body that moves through a fluid sets some of it moving, and the fluid's momentum has to come from the body. For a heavy aircraft in air this is negligible. For an airship or a balloon, which weigh about as much as the air they displace, or for a parachute, it is a large part of the inertia: a sphere drags along half the mass of the fluid it displaces. The model type `added_mass` adds the force and moment of that fluid:

```jsonc
"added": {
  "type": "added_mass",
  "mass": [1200, 9800, 9800],        // kg, along the body x, y and z axes
  "inertia": [0, 52000, 52000],      // kg m^2, about them; zero when not given
  "reference_point": [-21, 0, 0]     // usually the centre of the displaced volume
}
```

`mass`, `inertia` and `coupling` are the three blocks of the 6 x 6 added mass matrix. `coupling` is the block that couples the fluid's momentum to the body's rotation. Each block is given as three numbers (a diagonal matrix) or as all nine, row by row, about the `reference_point` (the centre of mass when not given). They can be expressions, for a balloon whose volume grows. With `u` and `w` the velocity of the reference point and the rotation relative to the air, in body axes, the fluid's momentum and angular momentum are

    P = A11 u + A12 w,    L = A12^T u + A22 w

and the force and the moment about the reference point are Kirchhoff's and Lamb's

    F = -(dP/dt + w x P),    M = -(dL/dt + w x L + u x P)

with `d/dt` the rate of the body-frame components. The term `-u x P` is Munk's moment, which turns a long body broadside to the flow. The model writes `force`, `force_body` and `moment` (about the centre of mass). It needs six degrees of freedom, where the rates of the velocity and the rotation exist. The added mass of a sphere is half the displaced fluid's mass along every axis; for a prolate ellipsoid it follows from Lamb's coefficients, which tables give against the ratio of its length to its diameter.

## Rotors

A rotor is a part of the vehicle that spins relative to it: a propeller, a turbine's spool, a reaction wheel. Its spin adds angular momentum, which makes the vehicle precess when it turns (gyroscopic coupling). Spinning a rotor up turns the vehicle the other way.

```jsonc
"vehicle": {
  "mass": 1100, "inertia": [1300, 1800, 2700],
  "rotors": {
    "propeller": { "axis": [1, 0, 0], "inertia": 1.6, "speed": "engine.speed" },
    "wheel":     { "axis": [0, 0, 1], "inertia": 0.02,
                   "speed": { "initial": 0, "rate": "motor.torque / 0.02" } }
  }
}
```

| Key | Meaning |
|---|---|
| `axis` | The spin axis in the body frame. Any length; it is normalised. |
| `inertia` | The rotor's moment of inertia about its axis, kg m^2 |
| `speed` | Its rotation relative to the body, rad/s, positive by the right-hand rule about the axis |
| `diameter`, `position` | For a propeller: its diameter, and its hub in the body frame. With a diameter Flukt computes the rotor's advance ratio, `vehicle.<name>.advance_ratio`. |

The vehicle's own mass, centre of mass and inertia include the rotors, as if they were locked. In six-degree-of-freedom phases the rotational equations of motion become

    I dw/dt = M - w x (I w + h) - dh/dt,     h = sum of inertia * speed * axis

with `dh/dt` the rate of the body-frame components of `h`. The rates of each rotor's speed, axis and inertia come from their definitions: numbers, expressions, tables, stored variables that are integrated (as the wheel's speed above) or the states of models. A speed that a model computes without a rate gives a message. The axis may turn, as a tilt-rotor's nacelle does. The variables `vehicle.rotor_angular_momentum` and `vehicle.rotor_angular_momentum_rate` hold `h` and its rate, and each rotor's `vehicle.<name>.speed_rate`.

What the motor does to the rotor is the user's model: the torque that spins the rotor up acts back on the vehicle through `dh/dt`. A model's moment should therefore be the moment that comes from outside the vehicle, such as the air's torque on a propeller. The motor's torque is internal and must not be added as a moment as well.

A phase without a rotor's entry has no such rotor: a released rotor takes its angular momentum with it, and the vehicle's rotation does not change at the release. Rotors are taken as balanced and symmetric about their axes (`simplifications.md`).

## Propellers

The model type `propeller` turns on a rotor with a `diameter` and a `position`, which give its axis, speed, size and hub:

```jsonc
"vehicle": { "rotors": { "propeller": { "axis": [1, 0, 0], "inertia": 1.6, "diameter": 1.9,
                                        "position": [2.1, 0, 0], "speed": "engine.speed" } } },
"models": {
  "prop": { "type": "propeller", "rotor": "propeller",
            "thrust_coefficient": { "table": "ct.csv", "inputs": ["vehicle.propeller.advance_ratio"] },
            "power_coefficient": { "table": "cp.csv", "inputs": ["vehicle.propeller.advance_ratio"] } }
}
```

With `n` the turns per second, `D` the diameter, `rho` the air's density and `J = V / (n D)` the advance ratio (`V` the air's speed along the axis at the hub), the propeller pulls along its axis with `T = C_T rho n^2 D^4`, takes the power `P = C_P rho n^3 D^5` from its shaft, and the air turns it back with the torque `P / (2 pi n)`. The coefficients are parameters: tables of the advance ratio, as propeller makers and wind tunnels give them, and of the blade pitch for a variable-pitch propeller. The outputs are the `force` and `moment` (the thrust at the hub, and the air's torque), `thrust`, `torque`, `power` and `efficiency` (`J C_T / C_P`).

The engine is the user's model, usually through the rotor's speed. A constant-speed propeller holds its speed, and the engine gives whatever torque that takes. Otherwise the speed is integrated from the engine's torque less the propeller's: `"speed": {"initial": 250, "rate": "(engine_torque - prop.torque) / 1.6"}`, with 1.6 the inertia of propeller and engine. The air's torque on the propeller acts on the vehicle (in `prop.moment`). The engine's torque acts through the rotor's spin (`dh/dt`, above), so the airframe rolls against the engine as a real one does.

## Parachutes

The model type `parachute` is a canopy that opens when the model becomes active, usually in a phase that an event starts. Its drag area grows as it fills, through reefed stages if it has them:

```jsonc
"main": { "type": "parachute", "drag_area": 30, "fill_time": 2.5, "inflation_exponent": 2,
          "reefing": [{ "drag_area": 6, "until": 4, "fill_time": 1 }],
          "position": [0.4, 0, 0], "added_mass_coefficient": 0.4, "active": false }
```

Within each stage the drag area rises from the stage before's to its own as `(t / t_fill)^n`, the filling curve of Knacke's method. `t` is the time since that stage began: deployment for the first, the end of the stage before for the next. A reefed stage holds until its `until`, counted from deployment, then the canopy fills to the next stage. The last stage is `drag_area`, filling over `fill_time`. The drag acts at the attachment point, against the air's velocity there.

With `added_mass_coefficient` `k`, the canopy carries the air `m = k rho CdS^(3/2)` with it. That air pushes back as the vehicle decelerates and as the canopy grows, with `-(m du/dt + dm/dt u)`: the growing mass of air can be a large part of the opening shock. This needs six degrees of freedom, where the accelerations are solved with the forces. The state `time_open` counts the time since deployment; the integrator stops exactly where a stage begins and where it has filled (`stage_change`), where the drag jumps or bends. `effective_drag_area` is the drag area at each moment.

The canopy and what hangs from it are one rigid body here: their swinging against each other is out of Flukt's scope (`simplifications.md`).

## Buoyancy

The model type `buoyancy` adds the weight of the air or water the vehicle displaces, upwards, at the centre of buoyancy:

```jsonc
"lift": { "type": "buoyancy", "volume": "gas.volume", "center_of_buoyancy": [-20, 0, -2] }
```

| Parameter | Meaning |
|---|---|
| `volume` | The volume displaced, m^3: a balloon's or an airship's envelope with its gas, or a body's own volume. An expression, for a balloon that grows as it climbs. |
| `center_of_buoyancy` | The centre of buoyancy, the centroid of that volume, in the body frame. Without it the force acts at the centre of mass and gives no moment. |
| `density` | The density of the fluid, by default `atmosphere.density` (a `custom` atmosphere can be water) |

The fluid is at rest relative to the central body, so its pressure holds it against gravity less the acceleration the body's rotation gives it. The buoyancy is therefore `-rho V (g - W x (W x r))`, with `W` the body's rotation: over the rotating Earth a balloon as heavy as the air it displaces stays where it is, in either integration frame. The model writes `force`, `force_body`, `moment` and `displaced_mass` (`rho V`). The last suits an added mass: a sphere carries half of it, so `"mass": ["0.5 * lift.displaced_mass", ...]`.

The gas inside an envelope is part of the vehicle's mass: give it as a part (`user_guide.md`), for example with a mass that falls as a valve vents it. Its volume often follows from the gas law, as in a balloon that expands as the pressure falls: `volume = m_gas R_gas T_gas / p`.

## The ground

`run.terrain` gives the height of the ground, a general model that every part of a simulation can ask at any point. It is a constant height, or a table over latitude and longitude, interpolated linearly between its points:

```jsonc
"run": {
  "central_body": "earth",
  "terrain": { "table": "terrain.csv", "inputs": ["geo.latitude", "geo.longitude"],
               "input_units": ["deg", "deg"] }
}
```

On a flat Earth the table is over `geo.north` and `geo.east`, the distances from the origin; a constant is a number or a value with a unit, such as `{"value": 1200, "unit": "ft"}`. Heights are above the ellipsoid (or the flat Earth's plane). Digital elevation models usually give heights above a geoid, such as EGM96 or EGM2008, which lies up to 100 m above or below the ellipsoid, so add the geoid's height to theirs. A longitude off the table by a whole turn, such as -10 degrees on a table from 0 to 360, is taken a turn round. Outside the table, its `out_of_range` setting applies: by default an error, where something needs the terrain.

`geo.terrain_height` is the ground's height under the vehicle and `geo.height_above_terrain` the vehicle's height above it, along the vertical: the height above ground level. A stop condition such as `"geo.height_above_terrain < 0"` ends a flight at the ground. Without `run.terrain` the ground is the reference surface itself, at height zero. Models that touch the ground, the landing gear, find the ground's height and slope under each of their points.

A table from a digital elevation model: read the model's heights at a regular grid of latitudes and longitudes (with GDAL, rasterio or the model's own tools), add the geoid's height, and write a CSV table with the latitudes down its first column and the longitudes across its first row, as for any table of two inputs (`user_guide.md`).

## Landing gear

The model type `landing_gear` is one point that touches the ground: a wheel on its strut, or a skid (a tail bumper, a lander's foot, a fuselage's belly). A vehicle has one model per point:

```jsonc
"nose":  { "type": "landing_gear", "position": [1.9, 0, 1.25], "stiffness": 40000,
           "damping": 3000, "steering": "controls.rudder * 0.3" },
"left":  { "type": "landing_gear", "position": [-0.3, -1.2, 1.3], "stiffness": 80000,
           "damping": 6000, "brake": "controls.brake_left" },
"right": { "type": "landing_gear", "position": [-0.3, 1.2, 1.3], "stiffness": 80000,
           "damping": 6000, "brake": "controls.brake_right" },
"tail":  { "type": "landing_gear", "kind": "skid", "position": [-5.5, 0, 0.4],
           "stiffness": 200000, "damping": 5000, "friction": 0.4 }
```

| Parameter | Meaning |
|---|---|
| `position` | The point that touches first, with the strut fully extended (the bottom of the tyre), body frame |
| `stiffness`, `damping` | The strut's spring (N/m) and damper (N s/m); `damping_rebound` while it extends, if different |
| `friction` | The friction coefficient of sliding: a skid's in every direction, a tyre's sideways and with the brakes full on |
| `presliding` | How far the contact gives before friction is fully developed (default 1 cm) |
| `rolling_friction` | A wheel's rolling friction coefficient (default 0.02) |
| `brake` | A wheel's brake, 0 to 1: the friction coefficient along the heading goes from the rolling friction to `friction` |
| `steering` | A wheel's heading from the body x axis, about the body z axis |
| `cornering`, `relaxation_length` | A tyre's side force per radian of slip angle per newton of load (default 8), and how far it rolls before that force builds up (default 0.5 m) |

**The strut.** The ground (`run.terrain`, its height and slope under each point) pushes along its normal with `N = k d + c d'` while the point is `d` below it, and never pulls. Touchdown and lift-off are found exactly: the integrator stops where the output `contact` crosses zero.

**Friction** acts in the ground's plane through bristles: a deflection that the ground holds while the point sticks and that saturates when it slides (Dahl's model, the core of the LuGre model). Below its limit, friction holds a parked vehicle still on a slope, with no creep. Sliding gives `mu N` against the slip. Each point carries its deflection along and across its heading as states (`deflection_x`, `deflection_y`). A wheel's deflection along its heading saturates at the rolling friction, or at the brakes' when they are on. Across, it is a tyre: the side force builds up over the relaxation length as the wheel rolls, rises with the slip angle at the cornering stiffness, and saturates at `mu N` as the tyre skids. A skid has the same friction in every direction. The bristles are damped while the slip is slow, which settles a vehicle at rest. The damping fades at the speeds of sliding, so that friction is exactly `mu N` there. Fast slips saturate the bristles in 10 ms rather than over their length, which keeps a wheel rolling at speed from making the equations stiff (`simplifications.md`).

The outputs are `force`, `force_body` and `moment` (about the centre of mass), the `compression` and its rate, the `normal_force`, and the point's `rolling_speed` and `side_speed` over the ground. Brakes, steering and the strut's settings are parameters, so they can come from controllers, actuators or expressions. The gear can be released or retracted by switching the model off in a phase. Landing gear works in every motion type; outside six degrees of freedom its moments are left out with the rotation.

## Days off the standard

Aircraft performance is worked out for days warmer or colder than the standard atmosphere, and for other pressures at sea level. The `us1976` atmosphere takes both:

```jsonc
"atmosphere": { "type": "us1976", "temperature_offset": 15, "sea_level_pressure": 100500 }
```

`temperature_offset` makes every pressure level warmer (or colder) than the standard by that many kelvin: "ISA + 15" in the sense of ICAO and ESDU 77022, which is how performance charts state the temperature. The pressure at each pressure altitude is the standard's, and the geometric height of each pressure level follows from the hydrostatic equation with the warmer air: on a warm day the pressure levels stand higher, and the air at a given height is less dense. `sea_level_pressure` is the pressure at altitude zero (QNH); it moves all the pressure levels up or down together. The offset applies in full up to a pressure altitude of 71 km and fades out linearly by 86 km. Above, the standard's upper atmosphere is shifted up or down by the height the offset and the sea-level pressure added to the column below, so that temperature, pressure and density are continuous. Both are parameters, so an offset can change with time, though the same offset holds at every height at once. A profile of temperature with height, such as a measured sounding or MIL-HDBK-310's hot and cold days, needs the `custom` atmosphere with tables.

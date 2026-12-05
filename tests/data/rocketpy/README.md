# A rocket flight from RocketPy

A reference flight computed with RocketPy 1.14.0, the open-source rocket trajectory simulator (https://github.com/RocketPy-Team/RocketPy, MIT License), for `tests/validation/test_rocketpy.cpp`.

| File | What it is |
|---|---|
| `make_rocketpy_reference.py` | The script. It builds the rocket and the flight in RocketPy, checks that the formulas the Flukt configuration uses give RocketPy's own masses, inertias, lift slopes and drag, and writes the two files below. |
| `rocketpy_flight.csv` | RocketPy's flight from ignition to apogee: position, velocity, attitude quaternion and angular velocity at every fifth integration step (384 rows), with the rail exit, the burnout and the apogee. |
| `rocketpy_values.jsonc` | The rocket's numbers as RocketPy computes them, for Flukt: masses, inertias, the positions of the centres of pressure, lift slopes, the thrust and drag curves, and RocketPy's atmosphere as tables. |
| `rocketpy_rocket.jsonc` | The same flight in Flukt, written by hand. It includes `rocketpy_values.jsonc`. |

## The flight

A made-up 5-inch hobby rocket of 17.5 kg (15.6 kg empty) with a von Kármán nose cone, four trapezoidal fins and a boat tail, and a motor of 3.6 kN s burning for 3.3 s. It leaves a 5.2 m rail at 85 degrees towards north at 25.5 m/s, turns into a 6 m/s wind from the west, and reaches 1535 m after 18.4 s, 319 m west and 295 m north of the rail. Its speed peaks at 179 m/s (Mach 0.53) at burnout.

## How the two programs are made to solve the same equations

RocketPy and Flukt make different modelling choices. To compare the programs rather than the choices, the flight is set up so that they coincide:

- **Earth.** RocketPy's frame is the launch site's east-north-up frame, with the Coriolis acceleration of the Earth's rotation and gravity along the vertical. Its Earth rotation is switched off and its gravity is constant (9.80665 m/s^2), which is Flukt's flat Earth.
- **Centre of mass.** RocketPy writes its equations for the centre of dry mass. The motor's propellant is centred on that point, so the centre of mass does not move and RocketPy's equations become those for the centre of mass. (The motor is therefore an unusual one: its propellant sits 1.2 m ahead of its nozzle.)
- **Changing mass.** RocketPy's equations (`Flight.u_dot_generalized`) include terms for the changing mass: a force 2 mdot (omega x r_noz) + mddot r_noz, and a moment (mdot S_noz - dI/dt) omega, with the vector r_noz from the centre of dry mass to the nozzle, the nozzle's gyration tensor S_noz and the propellant's changing inertia. The configuration adds RocketPy's, copied as written, as a force and a moment in expressions, and leaves Flukt's own terms off (its thrust model gives no nozzle position). RocketPy's rail equations (`Flight.udot_rail1`) have none, so they start at the rail exit.
- **Aerodynamics.** RocketPy computes each surface's normal force from the air flowing past that surface, including the surface's own motion as the rocket turns; that is where its pitch damping comes from. The configuration writes the same forces in expressions, with RocketPy's lift slopes (Barrowman's method). RocketPy joins the points of a drag curve with a cubic spline unless told otherwise; the script gives it linear curves, as Flukt's tables are.
- **Atmosphere.** RocketPy's standard atmosphere approximates the standard: its speed of sound is linear in height through the troposphere (0.13 % below the standard at 2 km), and its density is 0.007 % off below 2 km. The configuration is given RocketPy's density and speed of sound as tables.
- **Mass and inertia.** RocketPy samples the propellant's inertia at the points of the thrust curve and joins them with a spline, so the thrust curve is given with points every 0.01 s along its five straight pieces. RocketPy's propellant mass is a spline through 100 points, which overshoots the ignition ramp by up to 0.7 g in the first 0.05 s (on the rail); after 0.1 s it is exact. Flukt integrates the mass from the thrust.

RocketPy was run with DOP853 at a relative tolerance of 1e-11 and steps of at most 0.01 s; Flukt with DOP853 at 1e-12.

## Results

| Comparison | Largest position difference | Apogee |
|---|---|---|
| Flukt with RocketPy's physics | 0.13 mm (velocity 1.2e-5 m/s, axis 1.3e-5 degrees, rotation 2e-7 rad/s) | 0.13 mm lower, 0.6 microseconds earlier |
| ... with Flukt's US Standard Atmosphere 1976 | 1.9 mm | 1.6 mm lower, 2.5 mm away |
| ... with Flukt's own terms for the changing mass | 0.55 m (axis 0.06 degrees) | 0.54 m higher, 0.56 m away |
| ... without any terms for the changing mass | 4.56 m (axis 0.33 degrees) | 0.31 m lower, 4.5 m away |

The remaining 0.13 mm comes from RocketPy's propellant mass at ignition (1.2e-5 m/s on the rail).

Flukt's terms for the changing mass differ from RocketPy's in two ways. Changing RocketPy's terms in the configuration in these two ways gives Flukt's own terms to 4e-12 m (a test checks it), so there is no other difference:

| RocketPy's term | Changed to | Moves the apogee by |
|---|---|---|
| A force for the changing flow inside the motor, mddot (r_noz - r_CM) | None: a thrust measured on a test stand already contains it, and Flukt takes thrust as measured on a stand (`docs/simplifications.md`) | 0.56 m |
| The nozzle's gyration tensor over the exit's area, `S_noz_11 = r_n^2/4 + L^2` (`Rocket.evaluate_nozzle_gyration_tensor`) | The nozzle as a point on the axis, `L^2` | 0.5 mm |

RocketPy 1.13.0 differed in two more ways, which 1.14.0 corrects ([#1188](https://github.com/RocketPy-Team/RocketPy/pull/1188), [#1196](https://github.com/RocketPy-Team/RocketPy/pull/1196)): its jet damping had a quarter of the squared distance from the centre of mass to the nozzle, where the standard equations of jet damping have all of it (W. T. Thomson and G. S. Reiter, "Jet damping of a solid rocket: theory and flight results", AIAA Journal 3, 1965), which moved the apogee by 3.9 m; and its Coriolis force of the flow had the vector from the nozzle to the centre of dry mass, which reversed it, 1.4 m. With 1.13.0, Flukt's own terms put the apogee 2.6 m from RocketPy's.

To make the files again: `pip install rocketpy==1.14.0`, then `python tests/data/rocketpy/make_rocketpy_reference.py`.

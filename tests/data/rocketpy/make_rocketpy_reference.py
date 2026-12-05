"""Makes the RocketPy reference flight that tests/validation/test_rocketpy.cpp compares Flukt with.

Needs RocketPy 1.14.0 (pip install rocketpy==1.14.0). Run it from anywhere:

    python tests/data/rocketpy/make_rocketpy_reference.py

It writes, next to itself:

    rocketpy_values.jsonc   the rocket's numbers as RocketPy computes them (masses, inertias,
                            positions, lift slopes, tables), included by rocketpy_rocket.jsonc,
                            the Flukt configuration of the same flight
    rocketpy_flight.csv     RocketPy's flight from ignition to apogee: every fifth integration
                            step, with the rail exit, the burnout and the apogee

The rocket is made up: a 5-inch hobby rocket of 17.5 kg with a nose cone, four fins and a boat
tail, and a motor of 3.6 kN s. It leaves a 5.2 m rail at 85 degrees towards north, with 6 m/s of
wind from the west, and reaches about 1.5 km.

Choices that make both programs solve the same equations (see README.md):
- RocketPy's Earth rotation is switched off and its gravity is constant (9.80665 m/s^2), as on
  Flukt's flat Earth.
- The motor's propellant is centred on the rocket's centre of dry mass, so the centre of mass
  does not move. RocketPy's equations are written for the centre of dry mass; with the two
  points the same, they become the usual equations for the centre of mass, plus RocketPy's
  terms for the changing mass, which the Flukt configuration adds as expressions.
- The thrust curve is given with points every 0.01 s along its five straight pieces, because
  RocketPy samples the propellant's inertia at the points of the thrust curve and joins them
  with a spline.
- RocketPy's standard atmosphere is an approximation of the standard: its speed of sound is
  linear in height through the troposphere (0.13 % low at 2 km) and its pressure is a spline
  through points 808 m apart. The Flukt configuration is given RocketPy's density and speed of
  sound as tables; the test also flies Flukt's own US Standard Atmosphere 1976 to show the
  difference this makes.
"""

import json
import pathlib
from importlib.metadata import version

import numpy as np
from rocketpy import Environment, Flight, Function, GenericMotor, Rocket

ROCKETPY = "1.14.0"
assert version("rocketpy") == ROCKETPY, f"this script needs RocketPy {ROCKETPY} (pip install rocketpy=={ROCKETPY})"

HERE = pathlib.Path(__file__).resolve().parent
G0 = 9.80665

# --- The flight -------------------------------------------------------------------------------

HEADING_DEG = 0.0
INCLINATION_DEG = 85.0
RAIL_LENGTH = 5.2
WIND_EAST = 6.0  # m/s, towards the east (from the west)

env = Environment(gravity=G0, latitude=0.0, longitude=0.0, elevation=0.0)
env.set_atmospheric_model(type="custom_atmosphere", wind_u=WIND_EAST, wind_v=0.0)
env.earth_rotation_vector = [0.0, 0.0, 0.0]

# --- The motor --------------------------------------------------------------------------------

THRUST_CORNERS = [[0.0, 0.0], [0.05, 1300.0], [0.3, 1250.0], [2.0, 1150.0], [3.0, 1000.0],
                  [3.3, 0.0]]
BURN_TIME = THRUST_CORNERS[-1][0]
corner_t = np.array([p[0] for p in THRUST_CORNERS])
corner_f = np.array([p[1] for p in THRUST_CORNERS])
dense_t = np.union1d(np.round(np.arange(0.0, BURN_TIME + 1e-9, 0.01), 10), corner_t)
dense_thrust = [[float(t), float(np.interp(t, corner_t, corner_f))] for t in dense_t]

CHAMBER_RADIUS = 0.033
CHAMBER_HEIGHT = 0.6
PROPELLANT_MASS = 1.9
NOZZLE_RADIUS = 0.024
MOTOR_DRY_MASS = 1.6
# The propellant and the motor's dry mass are centred 1.2 m ahead of the nozzle; the motor is
# placed so that this point is the rocket's centre of mass without the motor (its origin).
MOTOR_CENTRE = 1.2

motor = GenericMotor(
    thrust_source=dense_thrust, burn_time=BURN_TIME, chamber_radius=CHAMBER_RADIUS,
    chamber_height=CHAMBER_HEIGHT, chamber_position=MOTOR_CENTRE,
    propellant_initial_mass=PROPELLANT_MASS, nozzle_radius=NOZZLE_RADIUS,
    dry_mass=MOTOR_DRY_MASS, center_of_dry_mass_position=MOTOR_CENTRE,
    dry_inertia=(0.13, 0.13, 0.002), nozzle_position=0.0,
    coordinate_system_orientation="nozzle_to_combustion_chamber")

# --- The rocket -------------------------------------------------------------------------------

RADIUS = 0.0635
CD_POWER_OFF = [[0.0, 0.45], [0.3, 0.42], [0.6, 0.44], [0.8, 0.50], [1.0, 0.65]]
CD_POWER_ON = [[0.0, 0.40], [0.3, 0.37], [0.6, 0.39], [0.8, 0.45], [1.0, 0.60]]

# RocketPy joins the points of a drag curve given as a list with a cubic spline; as Functions
# with linear interpolation they are the same piecewise-linear curves as Flukt's tables.
rocket = Rocket(radius=RADIUS, mass=14.0, inertia=(6.3, 6.3, 0.034),
                power_off_drag=Function(CD_POWER_OFF, interpolation="linear",
                                        extrapolation="constant"),
                power_on_drag=Function(CD_POWER_ON, interpolation="linear",
                                       extrapolation="constant"),
                center_of_mass_without_motor=0.0,
                coordinate_system_orientation="tail_to_nose")
rocket.add_motor(motor, position=-MOTOR_CENTRE)
nose = rocket.add_nose(length=0.55, kind="von karman", position=1.28)
fins = rocket.add_trapezoidal_fins(n=4, root_chord=0.12, tip_chord=0.06, span=0.11,
                                   position=-1.05)
tail = rocket.add_tail(top_radius=RADIUS, bottom_radius=0.0435, length=0.06, position=-1.19)

# --- Checks of what the Flukt configuration assumes ------------------------------------------

problems = []


def check(what, value, expected, tolerance):
    if not abs(value - expected) <= tolerance:
        problems.append(f"{what}: {value!r}, expected {expected!r}")


dry_mass = rocket.dry_mass
exhaust_velocity = motor.total_impulse / PROPELLANT_MASS
area = rocket.area
check("reference area", area, np.pi * RADIUS**2, 1e-15)
check("centre of dry mass", rocket.center_of_dry_mass_position, 0.0, 1e-12)
for name, surface in [("nose", nose), ("fins", fins), ("tail", tail)]:
    check(f"{name} reference area", surface.reference_area, area, 1e-15)
    cp = rocket.surfaces_cp_to_cdm[surface]
    check(f"{name} centre of pressure off the axis", abs(cp[0]) + abs(cp[1]), 0.0, 1e-15)

# The fins' lift slope: Barrowman with Diederich's planform correlation and the Prandtl-Glauert
# factor, which RocketPy uses below Mach 0.8, reduces to C / (2 + sqrt(4 + K^2 (1 - M^2))).
fins_c = (fins.fin_num_correction(fins.n) * fins.lift_interference_factor * 2 * np.pi * fins.AR
          * fins.Af / fins.reference_area)
fins_k = fins.AR / np.cos(fins.gamma_c)
for mach in np.linspace(0.0, 0.79, 80):
    check(f"fin lift slope at Mach {mach:.2f}",
          fins_c / (2 + np.sqrt(4 + fins_k**2 * (1 - mach**2))), fins.clalpha(mach), 1e-12)
for mach in np.linspace(0.0, 1.0, 101):
    check(f"power-off drag at Mach {mach:.2f}", rocket.power_off_drag_7d(0, 0, mach, 0, 0, 0, 0),
          np.interp(mach, *zip(*CD_POWER_OFF)), 1e-15)
    check(f"power-on drag at Mach {mach:.2f}", rocket.power_on_drag_7d(0, 0, mach, 0, 0, 0, 0),
          np.interp(mach, *zip(*CD_POWER_ON)), 1e-15)
for name, surface in [("nose", nose), ("tail", tail)]:
    for mach in (0.0, 0.5, 0.79):
        check(f"{name} lift slope at Mach {mach}", surface.clalpha(mach), surface.clalpha(0.0),
              1e-15)

# The mass and the inertia: the dry rocket's, plus a solid cylinder of propellant at the centre
# of dry mass. The propellant mass is the thrust's integral over the exhaust velocity.
prop_k_axial = CHAMBER_RADIUS**2 / 2
prop_k_transverse = (3 * CHAMBER_RADIUS**2 + CHAMBER_HEIGHT**2) / 12
fine_t = np.union1d(np.linspace(0.0, BURN_TIME + 0.5, 3801), corner_t)
fine_f = np.interp(fine_t, corner_t, corner_f)
impulse = np.concatenate([[0.0], np.cumsum(np.diff(fine_t) * (fine_f[1:] + fine_f[:-1]) / 2)])
check("total impulse", motor.total_impulse, impulse[-1], 1e-9)
worst = {"mass": 0.0, "I axial": 0.0, "I transverse": 0.0, "dI transverse": 0.0, "r_CM": 0.0}
for t, j in zip(fine_t, impulse):
    m_p = PROPELLANT_MASS - j / exhaust_velocity
    tensor = rocket.get_inertia_tensor_at_time(t)
    worst["mass"] = max(worst["mass"], abs(rocket.total_mass(t) - (dry_mass + m_p)))
    worst["I axial"] = max(worst["I axial"],
                           abs(tensor[2][2] - (rocket.dry_I_33 + m_p * prop_k_axial)))
    worst["I transverse"] = max(worst["I transverse"],
                                abs(tensor[0][0] - (rocket.dry_I_11 + m_p * prop_k_transverse)))
    worst["r_CM"] = max(worst["r_CM"], abs(rocket.com_to_cdm_function(t)))
    if 0.0 < t < BURN_TIME and np.min(np.abs(corner_t - t)) > 0.02:
        mdot = -np.interp(t, corner_t, corner_f) / exhaust_velocity
        check(f"mass flow at {t:.3f} s", rocket.total_mass_flow_rate(t), mdot, 1e-12)
        d = rocket.get_inertia_tensor_derivative_at_time(t)
        worst["dI transverse"] = max(worst["dI transverse"], abs(d[0][0] - mdot * prop_k_transverse))
# RocketPy's propellant mass is a spline through 100 points, which overshoots the ignition
# ramp by up to 0.7 g in the first 0.05 s (on the rail); it is exact to 1e-15 kg after 0.1 s.
check("mass (kg)", worst["mass"], 0.0, 1e-3)
check("axial inertia (kg m^2)", worst["I axial"], 0.0, 1e-6)
check("transverse inertia (kg m^2)", worst["I transverse"], 0.0, 3e-5)
check("rate of the transverse inertia (kg m^2/s)", worst["dI transverse"], 0.0, 2e-3)
check("centre of mass from the centre of dry mass (m)", worst["r_CM"], 0.0, 1e-15)

# RocketPy's standard atmosphere, against the US Standard Atmosphere 1976 that Flukt uses.
R0, RSTAR, M0 = 6356766.0, 8314.32, 28.9644
worst_density = worst_sound = 0.0
for h in np.linspace(0.0, 2000.0, 201):
    hp = R0 * h / (R0 + h)
    temperature = 288.15 - 0.0065 * hp
    pressure = 101325.0 * (288.15 / temperature) ** (G0 * M0 / (RSTAR * -0.0065))
    density = pressure * M0 / (RSTAR * temperature)
    sound = np.sqrt(1.4 * RSTAR / M0 * temperature)
    worst_density = max(worst_density, abs(env.density(h) / density - 1))
    worst_sound = max(worst_sound, abs(env.speed_of_sound(h) / sound - 1))
print(f"RocketPy's atmosphere against US 1976 below 2 km: density {worst_density:.1e}, "
      f"speed of sound {worst_sound:.1e} (relative)")
print("RocketPy's mass properties against the formulas: " +
      ", ".join(f"{k} {v:.1e}" for k, v in worst.items()))

if problems:
    raise SystemExit("The Flukt configuration's assumptions do not hold:\n  " +
                     "\n  ".join(problems))

# --- The flight -------------------------------------------------------------------------------

flight = Flight(rocket=rocket, environment=env, rail_length=RAIL_LENGTH,
                inclination=INCLINATION_DEG, heading=HEADING_DEG, terminate_on_apogee=True,
                max_time_step=0.01, rtol=1e-11, atol=[1e-9] * 6 + [1e-13] * 4 + [1e-12] * 3,
                ode_solver="DOP853")
check("effective rail length", flight.effective_1rl, RAIL_LENGTH, 0.0)

solution = np.array(flight.solution)
keep = set(range(0, len(solution), 5)) | {len(solution) - 1}
for t in (flight.out_of_rail_time, BURN_TIME):
    keep |= {int(np.argmin(np.abs(solution[:, 0] - t)))}
rows = solution[sorted(keep)]
header = "time,x,y,z,vx,vy,vz,e0,e1,e2,e3,w1,w2,w3"
lines = [
    f"# RocketPy {ROCKETPY}, made by make_rocketpy_reference.py. x east, y north, z up (m); the",
    "# quaternion e0..e3 and the angular velocity w1..w3 (rad/s) as RocketPy keeps them, with",
    "# the third body axis along the rocket towards the nose.",
    header,
]
lines += [",".join(f"{v:.12g}" for v in row) for row in rows]
(HERE / "rocketpy_flight.csv").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


# --- The values for the Flukt configuration --------------------------------------------------

def table(points, input_name):
    return {"table": {"axes": [[p[0] for p in points]], "values": [p[1] for p in points]},
            "inputs": [input_name], "out_of_range": "clamp"}


# RocketPy's equations have the second derivative of the mass, the slope of the thrust curve
# over the exhaust velocity. Flukt tables are continuous, so each step of the slope is a ramp
# over 2 microseconds.
EPS = 1e-6
slope_points = []
for i in range(len(THRUST_CORNERS) - 1):
    (t0, f0), (t1, f1) = THRUST_CORNERS[i], THRUST_CORNERS[i + 1]
    s = (f1 - f0) / (t1 - t0)
    slope_points += [[t0 + (EPS if i else 0.0), s], [t1 - EPS, s]]
slope_points.append([BURN_TIME + EPS, 0.0])

surfaces = rocket.surfaces_cp_to_cdm
values = {
    "rp.rail_length": RAIL_LENGTH,
    "rp.wind_east": WIND_EAST,
    "rp.area": area,
    "rp.diameter": 2 * RADIUS,
    "rp.dry_mass": dry_mass,
    "rp.dry_inertia_axial": rocket.dry_I_33,
    "rp.dry_inertia_transverse": rocket.dry_I_11,
    "rp.propellant_inertia_axial_per_kg": prop_k_axial,
    "rp.propellant_inertia_transverse_per_kg": prop_k_transverse,
    "rp.exhaust_velocity": exhaust_velocity,
    "rp.burn_out_time": BURN_TIME,
    "rp.nozzle_to_cdm": rocket.nozzle_to_cdm,
    "rp.nozzle_gyration_axial": rocket.nozzle_gyration_tensor[2][2],
    "rp.nozzle_gyration_transverse": rocket.nozzle_gyration_tensor[0][0],
    "rp.nose_x": surfaces[nose][2],
    "rp.nose_lift_slope": nose.clalpha(0.0),
    "rp.fins_x": surfaces[fins][2],
    "rp.fins_lift_c": fins_c,
    "rp.fins_lift_k": fins_k,
    "rp.tail_x": surfaces[tail][2],
    "rp.tail_lift_slope": tail.clalpha(0.0),
}
variables = {k: float(v) for k, v in values.items()}
variables["rp.thrust"] = table(THRUST_CORNERS, "time")
variables["rp.thrust_slope"] = table(slope_points, "time")
variables["rp.cd_power_on"] = table(CD_POWER_ON, "mach")
variables["rp.cd_power_off"] = table(CD_POWER_OFF, "mach")
# RocketPy's atmosphere, every 10 m (its density is smooth within the troposphere; linear
# interpolation between these points is good to 2e-7) and its speed of sound, which is linear.
heights = np.linspace(0.0, 2500.0, 251)
variables["rp.density"] = table([[h, float(env.density(h))] for h in heights], "geo.altitude")
variables["rp.pressure"] = table([[h, float(env.pressure(h))] for h in heights], "geo.altitude")
tropopause = float(env.temperature.source[2][0])
variables["rp.temperature"] = table(
    [[0.0, float(env.temperature(0.0))], [tropopause, float(env.temperature(tropopause))]],
    "geo.altitude")
variables["rp.speed_of_sound"] = table(
    [[0.0, float(env.speed_of_sound(0.0))], [tropopause, float(env.speed_of_sound(tropopause))]],
    "geo.altitude")
variables["rp.gas_constant"] = float(env.air_gas_constant)
for h in heights:
    check(f"speed of sound at {h} m", np.interp(h, [0.0, tropopause],
          [env.speed_of_sound(0.0), env.speed_of_sound(tropopause)]), env.speed_of_sound(h), 1e-9)
if problems:
    raise SystemExit("\n".join(problems))
config = {
    "format_version": 1,
    "setup": {
        "initial_state": {"attitude": {"launch": {"azimuth": float(np.radians(HEADING_DEG)),
                                                  "elevation": float(np.radians(INCLINATION_DEG))}}},
        "vehicle": {"mass": {"initial": float(rocket.total_mass(0.0)), "rate": "-thrust.mass_flow"}},
        "variables": variables,
    },
}
text = (f"// The rocket of the RocketPy comparison, as RocketPy {ROCKETPY} computes it.\n"
        "// Made by make_rocketpy_reference.py; do not edit. Lengths in m, angles in rad.\n"
        + json.dumps(config, indent=2) + "\n")
(HERE / "rocketpy_values.jsonc").write_text(text, encoding="utf-8", newline="\n")

print(f"rail exit {flight.out_of_rail_time:.6f} s at {flight.out_of_rail_velocity:.6f} m/s; "
      f"apogee {flight.apogee:.4f} m at {flight.apogee_time:.6f} s, "
      f"x {flight.apogee_x:.4f} m, y {flight.apogee_y:.4f} m; "
      f"{len(solution)} steps, {len(rows)} kept")

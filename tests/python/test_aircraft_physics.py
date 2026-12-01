"""Aircraft and landing physics (milestone 24), checked against independent integrations."""

import math

import numpy as np
import pytest

import flukt

integrate = pytest.importorskip("scipy.integrate")

# A made-up aircraft in the vertical plane: lift and pitching moment with alpha-dot terms.
MASS, IYY, AREA, CHORD = 1200.0, 2500.0, 16.0, 1.5
RHO, G, THRUST = 1.2, 9.81, 1500.0


def coefficients(alpha, q_hat, alpha_dot_hat):
    cl = 0.25 + 5.0 * alpha + 6.0 * q_hat + 2.0 * alpha_dot_hat
    cd = 0.03 + 0.05 * alpha**2
    cm = 0.02 - 0.8 * alpha - 12.0 * q_hat - 5.0 * alpha_dot_hat
    return cl, cd, cm


def planar(_t, y):
    """The longitudinal equations in body axes over a flat Earth (z down). Lift and moment
    depend on alpha-dot, which depends on the accelerations: the forces are linear in it, so
    alpha-dot follows from one linear equation."""
    _x, _z, u, w, q, theta = y
    speed2 = u * u + w * w
    speed = math.sqrt(speed2)
    alpha = math.atan2(w, u)
    qs = 0.5 * RHO * speed2 * AREA
    c2v = CHORD / (2.0 * speed)

    def accelerations(alpha_dot):
        cl, cd, cm = coefficients(alpha, q * c2v, alpha_dot * c2v)
        fx = (-cd * math.cos(alpha) + cl * math.sin(alpha)) * qs + THRUST
        fz = (-cd * math.sin(alpha) - cl * math.cos(alpha)) * qs
        u_dot = fx / MASS - G * math.sin(theta) - q * w
        w_dot = fz / MASS + G * math.cos(theta) + q * u
        return u_dot, w_dot, qs * CHORD * cm / IYY

    # alpha_dot = (u w' - w u') / V^2 is affine in itself: solve r(a) = 0 from two points.
    def residual(alpha_dot):
        u_dot, w_dot, _ = accelerations(alpha_dot)
        return (u * w_dot - w * u_dot) / speed2 - alpha_dot

    r0, r1 = residual(0.0), residual(1.0)
    alpha_dot = -r0 / (r1 - r0)
    u_dot, w_dot, q_dot = accelerations(alpha_dot)
    x_dot = u * math.cos(theta) + w * math.sin(theta)
    z_dot = -u * math.sin(theta) + w * math.cos(theta)
    return [x_dot, z_dot, u_dot, w_dot, q_dot, q]


def configuration(alpha0, q0):
    c2v = f"{CHORD} / (2 * aero.airspeed)"
    q_hat = f"state.angular_velocity.y * {c2v}"
    a_hat = f"aero.alpha_rate * {c2v}"
    return {
        "format_version": 1,
        "run": {"central_body": "flat_earth"},
        "setup": {
            "motion": "6dof",
            "vehicle": {"mass": MASS, "inertia": [1000, IYY, 3000], "reference_area": AREA,
                        "reference_length": CHORD},
            "initial_state": {
                "position": {"local": {"altitude": 1000}},
                "velocity": {"ned": [50 * math.cos(alpha0), 0, 50 * math.sin(alpha0)]},
                "attitude": {"euler": {"yaw": 0, "pitch": 0, "roll": 0}},
                "angular_velocity": {"inertial": [0, q0, 0]},
            },
            "models": {
                "gravity": {"type": "constant", "g": G},
                "atmosphere": {"type": "custom", "density": RHO, "pressure": 101325,
                               "temperature": 288.15},
                "aerodynamics": {
                    "type": "coefficients", "force_axes": "stability",
                    "force_coefficients": [f"0.03 + 0.05 * aero.alpha^2", 0,
                                           f"0.25 + 5 * aero.alpha + 6 * {q_hat} + 2 * {a_hat}"],
                    "moment_coefficients": [0, f"0.02 - 0.8 * aero.alpha - 12 * {q_hat} - 5 * {a_hat}", 0],
                },
                "engine": {"type": "force", "frame": "body", "components": [THRUST, 0, 0]},
            },
            "integrator": {"rtol": 1e-12, "atol": 1e-12},
            "record": {"flight": {"variables": ["time", "state.position", "aero.velocity_body",
                                                "state.angular_velocity", "body.pitch"],
                                  "every": 0.5}},
            "stop": "time >= 20",
        },
    }


def test_alpha_dot_terms_match_an_independent_integration():
    alpha0, q0 = 0.08, 0.05
    sim = flukt.Simulation.from_dict(configuration(alpha0, q0))
    sim.run()
    rec = sim.results("flight")
    t = np.array(rec["time"])
    y0 = [0.0, -1000.0, 50 * math.cos(alpha0), 50 * math.sin(alpha0), q0, 0.0]
    ref = integrate.solve_ivp(planar, (0.0, t[-1]), y0, t_eval=t, method="DOP853",
                              rtol=1e-12, atol=1e-12)
    assert ref.success
    x, z, u, w, q, theta = ref.y
    assert np.max(np.abs(np.array(rec["state.position.x"]) - x)) < 1e-9
    assert np.max(np.abs(np.array(rec["state.position.z"]) - z)) < 1e-9
    assert np.max(np.abs(np.array(rec["aero.velocity_body.x"]) - u)) < 1e-9
    assert np.max(np.abs(np.array(rec["aero.velocity_body.z"]) - w)) < 1e-9
    assert np.max(np.abs(np.array(rec["state.angular_velocity.y"]) - q)) < 1e-10
    assert np.max(np.abs(np.array(rec["body.pitch"]) - theta)) < 1e-10
    # The alpha-dot terms matter: without them the flight differs.
    no_dot = configuration(alpha0, q0)
    aero = no_dot["setup"]["models"]["aerodynamics"]
    aero["force_coefficients"][2] = aero["force_coefficients"][2].replace("2 * aero.alpha_rate", "0 * aero.alpha_rate")
    aero["moment_coefficients"][1] = aero["moment_coefficients"][1].replace("5 * aero.alpha_rate", "0 * aero.alpha_rate")
    other = flukt.Simulation.from_dict(no_dot)
    other.run()
    assert np.max(np.abs(np.array(other.results("flight")["body.pitch"]) - theta)) > 1e-3

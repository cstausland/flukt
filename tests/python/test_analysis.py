"""Tests of the analysis tools through the Python module (milestone 21)."""

import json
import os
import pathlib

import numpy as np
import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"


def plant():
    """Two first-order states driven by a stored input: x' = u - x, z' = 2 x - 3 z."""
    return {
        "format_version": 1,
        "run": {"central_body": "flat_earth"},
        "setup": {
            "motion": "held",
            "vehicle": {"mass": 1},
            "variables": {
                "u": {"initial": 0.5},
                "x": {"initial": 0.0, "rate": "u - x"},
                "z": {"initial": 1.0, "rate": "2 * x - 3 * z"},
                "y": "x + z * z",
            },
            "integrator": {"method": "dop853", "rtol": 1e-12, "atol": 1e-12},
            "stop": "time >= 10",
        },
    }


def test_a_linear_plant_gives_its_own_matrices():
    sim = flukt.Simulation.from_dict(plant())
    sim.advance_to(1.0)
    lm = sim.linearize(inputs=["u"], outputs=["y"])
    assert lm["states"] == ["x", "z"]
    assert lm["inputs"] == ["u"]
    np.testing.assert_allclose(lm["A"], [[-1.0, 0.0], [2.0, -3.0]], atol=1e-10)
    np.testing.assert_allclose(lm["B"], [[1.0], [0.0]], atol=1e-10)
    z = sim.get("z")
    np.testing.assert_allclose(lm["C"], [[1.0, 2.0 * z]], atol=1e-9)
    np.testing.assert_allclose(lm["D"], [[0.0]], atol=1e-12)
    assert np.max(lm["errors"]["A"]) < 1e-9
    assert sorted(lm["eigenvalues"].real) == pytest.approx([-3.0, -1.0])
    assert [m["kind"] for m in lm["modes"]] == ["decay", "decay"]
    assert lm["modes"][0]["time_constant"] == pytest.approx(1.0)
    # A subset of the states keeps the others fixed.
    only_x = sim.linearize(states=["x"])
    np.testing.assert_allclose(only_x["A"], [[-1.0]], atol=1e-10)


def test_the_f16_eigenvalues_agree_with_numpy():
    sim = flukt.Simulation.from_file(str(EXAMPLES / "f16.jsonc"))
    lm = sim.linearize(inputs=["f16_control.longStkTrim", "f16_control.throttleTrim"],
                       outputs=["aero.alpha", "aero.airspeed"])
    assert lm["A"].shape == (12, 12)
    assert lm["B"].shape == (12, 2)
    assert lm["C"].shape == (2, 12)
    assert lm["D"].shape == (2, 2)
    ours = np.sort_complex(lm["eigenvalues"])
    theirs = np.sort_complex(np.linalg.eigvals(lm["A"]))
    # Within rounding of the size of A; the slowest modes are sensitive to it.
    np.testing.assert_allclose(ours, theirs, rtol=1e-9, atol=1e-12 * np.abs(lm["A"]).sum())
    # The short period (longitudinal) and the Dutch roll (lateral), which the longitudinal and
    # lateral parts of the model in flight-mechanics coordinates tell apart.
    oscillations = [(m["natural_frequency"], m["damping_ratio"]) for m in lm["modes"]
                    if m["kind"] == "oscillation"]
    assert any(2.3 < w < 2.7 and 0.40 < z < 0.50 for w, z in oscillations)  # short period
    assert any(3.1 < w < 3.5 and 0.08 < z < 0.16 for w, z in oscillations)  # Dutch roll
    z = ["aero.airspeed", "aero.alpha", "aero.beta", "body.angular_velocity_earth.x",
         "body.angular_velocity_earth.y", "body.angular_velocity_earth.z", "body.roll",
         "body.pitch", "body.yaw", "geo.latitude", "geo.longitude", "geo.altitude"]
    lz = sim.linearize(states=z)
    longitudinal = [z.index(n) for n in ("aero.airspeed", "aero.alpha",
                                         "body.angular_velocity_earth.y", "body.pitch")]
    lateral = [z.index(n) for n in ("aero.beta", "body.angular_velocity_earth.x",
                                    "body.angular_velocity_earth.z", "body.roll")]
    short = np.linalg.eigvals(lz["A"][np.ix_(longitudinal, longitudinal)])
    dutch = np.linalg.eigvals(lz["A"][np.ix_(lateral, lateral)])
    assert any(abs(abs(e) - 2.50) < 0.05 for e in short if e.imag > 0)
    assert any(abs(abs(e) - 3.32) < 0.05 for e in dutch if e.imag > 0)
    # Symmetric level flight: the two motions hardly couple.
    assert np.abs(lz["A"][np.ix_(longitudinal, lateral)]).max() < 1e-3
    assert np.abs(lz["A"][np.ix_(lateral, longitudinal)]).max() < 1e-3
    # The run is unchanged.
    assert sim.time == 0.0


def test_linearize_reports_its_problems():
    sim = flukt.Simulation.from_dict(plant())
    with pytest.raises(flukt.Error, match="inputs must be stored variables"):
        sim.linearize(inputs=["y"])
    with pytest.raises(flukt.Error, match="1 coordinates for 2 states"):
        sim.linearize(states=["y"])
    with pytest.raises(flukt.Error, match="steps: 'w'"):
        sim.linearize(steps={"w": 0.1})


def test_sensitivities_of_a_linear_plant():
    """x' = u - x from x(1) = x1: x(t) = u + (x1 - u) e^-(t-1), so dx/dx1 = e^-(t-1) and
    dx/du = 1 - e^-(t-1); z' = 2 x - 3 z follows from them."""
    sim = flukt.Simulation.from_dict(plant())
    assert not sim.has_sensitivities
    sim.advance_to(1.0)
    sim.start_sensitivities(parameters=["u"])
    sim.advance_to(3.0)
    s = sim.sensitivities()
    # The whole state: the held vehicle's position and velocity too.
    x, z = s["states"].index("x"), s["states"].index("z")
    assert s["parameters"] == ["u"]
    assert s["start_time"] == 1.0 and s["time"] == 3.0
    phi, sens = s["state_transition"], s["parameter_sensitivity"]
    e = np.exp(-2.0)
    assert phi[x, x] == pytest.approx(e, rel=1e-9)
    assert phi[x, z] == pytest.approx(0.0, abs=1e-12)
    assert sens[x, 0] == pytest.approx(1.0 - e, rel=1e-9)
    # dz/dx1: z' = 2 x - 3 z with x = e^-(t-1) dx1 gives e^-(t-1) - e^-3(t-1).
    assert phi[z, x] == pytest.approx(e - np.exp(-6.0), rel=1e-8)
    assert phi[z, z] == pytest.approx(np.exp(-6.0), rel=1e-8)
    assert s["notes"] == []
    sim.stop_sensitivities()
    with pytest.raises(flukt.Error, match="were not started"):
        sim.sensitivities()


def test_run_sensitivities_from_the_configuration():
    config = plant()
    config["run"]["sensitivities"] = {"parameters": ["u"]}
    sim = flukt.Simulation.from_dict(config)
    assert sim.has_sensitivities
    sim.run()
    s = sim.sensitivities()
    assert s["start_time"] == 0.0
    x = s["states"].index("x")
    assert s["parameter_sensitivity"][x, 0] == pytest.approx(1.0 - np.exp(-10.0), rel=1e-9)


def test_save_and_restore(tmp_path):
    model = flukt.Model.from_file(str(EXAMPLES / "six_dof_rocket.jsonc"))
    sim = flukt.Simulation(model)
    sim.advance_to(5.0)
    text = sim.save()
    path = tmp_path / "rocket.snapshot.json"
    sim.save(str(path))
    other = flukt.Simulation.restore(model, text)
    from_dict = flukt.Simulation.restore(model, json.loads(text))
    from_file = flukt.Simulation.restore(model, path=str(path))
    for s in (sim, other, from_dict, from_file):
        s.run()
    for s in (other, from_dict, from_file):
        assert np.array_equal(s.state(), sim.state())
        assert s.csv("trajectory") == sim.csv("trajectory")
    lean = flukt.Simulation.restore(model, sim.save(recordings=False))
    assert lean.results("trajectory")["time"].size == 0
    other_model = flukt.Model.from_file(str(EXAMPLES / "flat_earth_rocket.jsonc"))
    with pytest.raises(flukt.Error, match="another configuration"):
        flukt.Simulation.restore(other_model, text)

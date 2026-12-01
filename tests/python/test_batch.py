"""Tests of models, batches, Monte Carlo and the interface for optimisers (milestone 6)."""

import math
import os
import pathlib
import sys

import numpy as np
import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"
G0 = 9.80665


def ballistic():
    """A flight without air whose launch speed and elevation are stored variables."""
    return {
        "format_version": 1,
        "run": {"central_body": "flat_earth"},
        "setup": {
            "variables": {"speed": {"initial": 100.0}, "elevation": {"initial": 0.7}},
            "initial_state": {"velocity": {"launch": {"speed": "speed", "azimuth": 0.0, "elevation": "elevation"}}},
            "models": {"gravity": {"type": "constant"}},
            "events": {"apogee": {"when": "state.velocity.z >= 0"}},
            "stop": "geo.altitude < 0",
        },
    }


def flat_range(speed, elevation):
    return speed**2 * np.sin(2 * np.asarray(elevation)) / G0


def test_a_model_is_set_up_once_and_runs_from_other_values():
    model = flukt.Model.from_dict(ballistic())
    assert model.phases == ["main"]
    a = model.simulation()
    b = flukt.Simulation(model, {"elevation": 0.4, "speed": 80.0})
    a.run()
    b.run()
    assert a.get("state.position.x") == pytest.approx(flat_range(100, 0.7), rel=1e-9)
    assert b.get("state.position.x") == pytest.approx(flat_range(80, 0.4), rel=1e-9)
    with pytest.raises(flukt.Error, match="setup.initial_state"):
        model.simulation({"state.position.x": 1.0})


def test_batches_return_numpy_columns_and_do_not_depend_on_threads():
    model = flukt.Model.from_dict(ballistic())
    elevations = np.linspace(0.2, 1.2, 25)
    one = model.run_batch({"elevation": elevations}, outputs=["state.position", "time"], threads=1)
    many = model.run_batch([{"elevation": e} for e in elevations], outputs=["state.position", "time"], threads=4)
    assert set(one["outputs"]) == {"state.position.x", "state.position.y", "state.position.z", "time"}
    assert one["status"] == ["finished"] * 25
    for name, column in one["outputs"].items():
        assert isinstance(column, np.ndarray)
        assert np.array_equal(column, many["outputs"][name])
    assert np.allclose(one["outputs"]["state.position.x"], flat_range(100, elevations), rtol=1e-9)
    assert np.array_equal(one["end_time"], one["outputs"]["time"])
    assert model.output_columns(["state.velocity"]) == ["state.velocity.x", "state.velocity.y", "state.velocity.z"]


def test_overlays_and_failures_stay_with_their_run():
    model = flukt.Model.from_dict(ballistic())
    r = model.run_batch(
        overlays=[
            {"setup": {"models": {"gravity": {"g": 3.7}}}},
            {"setup": {"models": {"gravity": {"type": "wrong"}}}},
            None,
        ],
        outputs=["state.position.x"],
    )
    x = r["outputs"]["state.position.x"]
    assert x[0] == pytest.approx(100**2 * math.sin(1.4) / 3.7, rel=1e-9)
    assert r["status"][1] == "failed" and "unknown model type" in r["message"][1]
    assert math.isnan(x[1])
    assert x[2] == pytest.approx(flat_range(100, 0.7), rel=1e-9)
    with pytest.raises(ValueError, match="same length"):
        model.run_batch({"elevation": [0.1, 0.2], "speed": [1.0]})


def test_events_carry_snapshot_values():
    model = flukt.Model.from_dict(ballistic())
    sim = model.simulation({"elevation": 0.5})
    sim.set_snapshot_variables(["geo.altitude", "state.velocity"])
    sim.initialize()
    sim.run()
    events = sim.events()
    assert events[0][2] == "start" and events[0][3]["geo.altitude"] == 0.0
    apogee = next(e for e in events if "apogee" in e[2])
    vz = 100 * math.sin(0.5)
    assert apogee[3]["geo.altitude"] == pytest.approx(vz**2 / (2 * G0), rel=1e-9)
    assert apogee[3]["state.velocity.z"] == pytest.approx(0.0, abs=1e-9)


def test_monte_carlo_study_repeats_exactly():
    model = flukt.Model.from_file(str(EXAMPLES / "monte_carlo_rocket.jsonc"))
    a = model.monte_carlo(runs=40, seed=11)
    b = model.monte_carlo(runs=40, seed=11, threads=1)
    c = model.monte_carlo(runs=40, seed=12)
    assert a["seed"] == 11
    # The launch angle and the wind are the study's; the motor and the drag the vehicle's.
    # And each run's seed for its random numbers.
    assert set(a["samples"]) == {"launch_elevation", "thrust_factor", "drag_factor", "wind_speed", "wind_from",
                                 "random.seed"}
    assert len(set(a["samples"]["random.seed"])) == 40
    assert all(s == "finished" for s in a["status"])
    for name, column in a["outputs"].items():
        assert np.array_equal(column, b["outputs"][name])
    assert not np.array_equal(a["samples"]["drag_factor"], c["samples"]["drag_factor"])
    # Each run's starting values are the drawn ones, and the truncated normal stays in range.
    assert np.all((a["samples"]["thrust_factor"] >= 0.94) & (a["samples"]["thrust_factor"] <= 1.06))
    sim = model.simulation({k: v[7] for k, v in a["samples"].items()})
    sim.run()
    assert sim.get("launch.slant_range") == a["outputs"]["launch.slant_range"][7]
    # The apogee of every run, from the event outputs.
    apogees = [next(e[3]["geo.altitude"] for e in run if "apogee" in e[2]) for run in a["events"]]
    assert 1500 < min(apogees) < max(apogees) < 3500
    # The section can be changed from Python.
    small = model.monte_carlo({"dispersions": {"wind_speed": {"uniform": {"min": 0, "max": 0}}}}, runs=3)
    assert np.all(small["samples"]["wind_speed"] == 0.0)


def test_state_derivative_and_restart():
    model = flukt.Model.from_dict(ballistic())
    sim = model.simulation()
    assert sim.state_names()[0] == "state.position.x"
    sim.advance_to(2.0)
    y = sim.state()
    d = sim.derivative()
    assert np.array_equal(d[:3], y[3:])
    assert d[5] == pytest.approx(G0)
    other = sim.derivative(5.0, [0, 0, -10, 1, 2, 3])
    assert list(other[:3]) == [1, 2, 3]
    assert np.array_equal(sim.state(), y)
    sim.set_state([0, 0, -500, 10, 0, 0])
    sim.restart(50.0)
    sim.advance_to(51.0)
    assert sim.get("state.position.x") == pytest.approx(10.0)
    assert sim.time == 51.0


def test_scipy_finds_the_elevation_for_the_longest_flight():
    optimize = pytest.importorskip("scipy.optimize")
    # Without air, 45 degrees.
    model = flukt.Model.from_dict(ballistic())

    def minus_range(elevation):
        sim = model.simulation({"elevation": elevation})
        sim.run()
        return -sim.get("state.position.x")

    best = optimize.minimize_scalar(minus_range, bounds=(0.3, 1.3), method="bounded", options={"xatol": 1e-8})
    assert best.x == pytest.approx(math.pi / 4, abs=1e-5)

    # The small rocket of the flat-Earth example, with thrust and drag. Its thrust along the
    # velocity bends a low flight down during the burn, so the best elevation is not 45 degrees.
    rocket = flukt.Model.from_file(str(EXAMPLES / "flat_earth_rocket.jsonc"))

    def rocket_range(elevation):
        r = rocket.run_batch({"launch_elevation": np.atleast_1d(elevation)}, outputs=["state.position.x"])
        return r["outputs"]["state.position.x"]

    best = optimize.minimize_scalar(lambda e: -rocket_range(e)[0], bounds=(0.3, 1.5), method="bounded")
    # A batch over a fine grid agrees.
    grid = np.linspace(0.3, 1.5, 241)
    ranges = rocket_range(grid)
    assert best.x == pytest.approx(grid[np.argmax(ranges)], abs=0.01)
    assert -best.fun >= ranges.max() - 1e-6 * ranges.max()


def test_launch_to_orbit_example_improves_on_the_nominal_program():
    pytest.importorskip("scipy.optimize")
    sys.path.insert(0, str(EXAMPLES))
    try:
        import optimize_launch_to_orbit as example
    finally:
        sys.path.pop(0)
    model = example.load_model()
    start = example.nominal(model)
    nominal_cost = example.cost(model, start)[0]
    assert nominal_cost < 0  # the nominal program reaches the orbit, with propellant left
    best, flights = example.optimize(model, generations=8, polish_evaluations=150)
    out = example.evaluate(model, best)
    assert example.cost(model, best)[0] < nominal_cost - 50  # at least 50 kg more propellant left
    assert out["orbit.periapsis_altitude"][0] == pytest.approx(200e3, abs=1.0)
    assert flights > 500

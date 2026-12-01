"""Tests of controllers, actuators and callbacks through the Python module (milestone 8)."""

import math
import os
import pathlib
import sys

import numpy as np
import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"


def plant():
    """A first-order plant x' = u - x, whose input u a controller sets."""
    return {
        "format_version": 1,
        "run": {"central_body": "flat_earth"},
        "setup": {
            "variables": {
                "u": {"initial": 0.0},
                "x": {"initial": 0.0, "rate": "u - x"},
                "x_squared": {"callback": "square", "inputs": ["x"]},
            },
            "controllers": {"python": {"callback": "control", "rate": 20}},
            "stop": "time >= 10",
        },
    }


def test_a_python_controller_and_a_python_definition():
    seen = []

    def control(c):
        seen.append(c.time)
        # A proportional-integral controller with its memory in a Python closure.
        error = 1.0 - c.get("x")
        control.integral += error * 0.05
        c.set("u", 2.0 * error + 1.5 * control.integral)
        assert c.phase == "main"

    control.integral = 0.0
    sim = flukt.Simulation.from_dict(plant(), callbacks={"control": control, "square": lambda x: x * x})
    sim.run()
    assert sim.get("x") == pytest.approx(1.0, abs=1e-3)
    assert sim.get("x_squared") == pytest.approx(sim.get("x") ** 2, rel=1e-14)
    assert seen[:3] == pytest.approx([0.0, 0.05, 0.1])
    assert len(seen) == 200  # 0, 0.05, ..., 9.95: the run ends at 10 s before the controller runs


def test_a_controller_can_change_its_schedule_log_and_stop():
    def control(c):
        c.set("u", c.time)
        if c.time >= 1.0:
            c.log("enough at %.2f" % c.time)
            c.stop("controller is done")
        return 0.25  # run again after a quarter of a second

    sim = flukt.Simulation.from_dict(plant(), callbacks={"control": control, "square": abs})
    sim.run()
    assert sim.message == "controller is done"
    assert sim.time == pytest.approx(1.0)
    assert any(e[2] == "enough at 1.00" for e in sim.events())


def test_python_errors_end_the_run_with_their_message():
    def control(c):
        if c.time > 0.5:
            raise ValueError("this went wrong")

    sim = flukt.Simulation.from_dict(plant(), callbacks={"control": control, "square": abs})
    with pytest.raises(flukt.SimulationError, match="controller 'python' failed: callback 'control' raised ValueError: this went wrong"):
        sim.run()

    kept = []
    sim = flukt.Simulation.from_dict(plant(), callbacks={"control": kept.append, "square": abs})
    sim.advance_to(0.1)
    with pytest.raises(flukt.Error, match="no longer valid"):
        kept[0].get("x")

    with pytest.raises(flukt.ConfigError, match="no callback controller named 'control'"):
        flukt.Simulation.from_dict(plant(), callbacks={"square": abs})


def test_batches_call_python_callbacks_from_their_threads():
    def control(c):
        c.set("u", 2.0 * (c.get("target") - c.get("x")) + c.get("target"))

    config = plant()
    config["setup"]["variables"]["target"] = {"initial": 1.0}
    model = flukt.Model.from_dict(config, callbacks={"control": control, "square": lambda x: x * x})
    targets = np.linspace(0.5, 2.0, 16)
    one = model.run_batch({"target": targets}, outputs=["x"], threads=1)
    many = model.run_batch({"target": targets}, outputs=["x"], threads=4)
    assert np.array_equal(one["outputs"]["x"], many["outputs"]["x"])
    assert np.allclose(one["outputs"]["x"], targets, rtol=1e-3)


def test_an_actuator_follows_its_command():
    config = {
        "format_version": 1,
        "run": {"central_body": "flat_earth"},
        "setup": {"models": {"fin": {"type": "actuator", "command": 0.2, "time_constant": 0.1}}},
    }
    sim = flukt.Simulation.from_dict(config)
    sim.advance_to(0.3)
    assert sim.get("fin.position") == pytest.approx(0.2 * (1 - math.exp(-3)), rel=1e-5)


def test_the_controlled_rocket_follows_its_pitch_program():
    sim = flukt.Simulation.from_file(str(EXAMPLES / "controlled_rocket.jsonc"))
    sim.run()
    r = sim.results("trajectory")
    during = (r["time"] >= 1.0) & (r["time"] <= 12.0)
    error = np.degrees(np.abs(r["body.pitch"][during] - r["pitch_program"][during]))
    assert error.max() < 2.0


@pytest.mark.skipif(not flukt.has_lua, reason="the drone's controller is written in Lua")
def test_two_simulations_stepped_together():
    sys.path.insert(0, str(EXAMPLES))
    try:
        import camera_drone
    finally:
        sys.path.pop(0)
    times, distances, rocket, drone = camera_drone.fly()
    assert rocket.status == "finished"
    assert distances[0] > 15.0
    assert distances[times >= 5.0].max() < 3.0

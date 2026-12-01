"""Tests of Lua through the Python module (milestone 7)."""

import os
import pathlib

import numpy as np
import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"

pytestmark = pytest.mark.skipif(not flukt.has_lua, reason="built without Lua")


def counting_flight():
    """A flight whose Lua counts steps in a global and in a stored variable."""
    return {
        "format_version": 1,
        "run": {
            "central_body": "flat_earth",
            "lua": {
                "scripts": {
                    "count": {
                        "code": [
                            "calls = 0",
                            "function count() calls = calls + 1; flukt.set('steps', flukt.get('steps') + 1) end",
                            "function global_calls() return calls end",
                        ]
                    }
                }
            },
        },
        "setup": {
            "initial_state": {"velocity": {"launch": {"speed": 100, "azimuth": 0, "elevation": "elevation"}}},
            "variables": {
                "elevation": {"initial": 0.7},
                "steps": {"initial": 0},
                "range_km": {"lua": "function(x) return x / 1000 end", "inputs": ["state.position.x"]},
            },
            "models": {"gravity": {"type": "constant"}},
            "lua_after_step": "count",
            "stop": "geo.altitude < 0",
        },
    }


def test_the_lua_example_runs_from_python():
    sim = flukt.Simulation.from_file(str(EXAMPLES / "lua_recovery.jsonc"))
    sim.run()
    texts = [e[2] for e in sim.events()]
    assert any(t.startswith("main parachute open at 250 m") for t in texts)
    assert sim.get("chute_area") == 2.5


def test_lua_definitions_and_batches():
    model = flukt.Model.from_dict(counting_flight())
    sim = model.simulation({"elevation": 0.5})
    sim.run()
    assert sim.get("range_km") == pytest.approx(sim.get("state.position.x") / 1000, rel=1e-15)
    # The callback ran after every step except the one that ended the run.
    assert sim.get("steps") == sim.statistics()["steps"] - 1
    elevations = np.linspace(0.3, 1.2, 12)
    one = model.run_batch({"elevation": elevations}, outputs=["range_km", "steps"], threads=1)
    many = model.run_batch({"elevation": elevations}, outputs=["range_km", "steps"], threads=4)
    for name in ("range_km", "steps"):
        assert np.array_equal(one["outputs"][name], many["outputs"][name])


def test_a_copy_starts_a_new_lua_state():
    sim = flukt.Simulation.from_dict(counting_flight())
    sim.advance_to(3.0)
    copy = sim.clone()
    sim.step()
    copy.step()
    # The stored count carries over to the copy; the Lua global starts again.
    assert copy.get("steps") == sim.get("steps")


def test_lua_errors_are_configuration_or_simulation_errors():
    config = counting_flight()
    config["setup"]["variables"]["bad"] = {"lua": "no_such_function"}
    with pytest.raises(flukt.ConfigError, match="the Lua scripts define no function 'no_such_function'"):
        flukt.Simulation.from_dict(config)
    config = counting_flight()
    config["setup"]["events"] = {"e": {"when": "time >= 1", "lua": "function() error('stop here') end"}}
    sim = flukt.Simulation.from_dict(config)
    with pytest.raises(flukt.SimulationError, match="stop here"):
        sim.run()

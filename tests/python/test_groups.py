"""Groups of simulations (milestone 26) from Python."""

import json
import math
import pathlib

import numpy as np
import pytest

import flukt

EXAMPLES = pathlib.Path(__file__).resolve().parents[2] / "examples"
MU = 3.986004418e14


def satellite(radius, offset=(0.0, 0.0, 0.0)):
    v = math.sqrt(MU / radius)
    return {
        "format_version": 1,
        "run": {"central_body": "earth"},
        "setup": {
            "vehicle": {"mass": 100},
            "initial_state": {
                "position": {"cartesian": [radius + offset[0], offset[1], offset[2]], "frame": "inertial"},
                "velocity": {"cartesian": [0.0, v, 0.0], "frame": "inertial"},
            },
            "models": {"gravity": {"type": "point_mass"}},
            "integrator": {"method": "dop853", "rtol": 1e-12, "atol": 1e-9},
        },
    }


def test_held_links_give_what_a_python_loop_gives():
    """The group passes a's position to b at every exchange, as a program would by hand (and as
    examples/camera_drone.py does): the results are the same, bit for bit."""
    a = satellite(7000e3)
    b = satellite(7000e3, (0.0, -500.0, 0.0))
    b["setup"]["variables"] = {"target": {"initial": [0, 0, 0]}}
    b["setup"]["models"]["push"] = {
        "type": "force", "frame": "integration",
        "components": [f"2e-3 * (target.{c} - state.position.{c})" for c in "xyz"],
    }
    group = flukt.Group.from_dict({
        "format_version": 1, "kind": "group",
        "members": {"a": {"configuration": a}, "b": {"configuration": b}},
        "exchange": {"every": 2.0},
        "links": {"b.target": {"from": "a.state.position"}},
        "relative": {"gap": {"from": "a", "to": "b", "frame": "lvlh"}},
        "stop": "time >= 200",
        "record": {"track": {"variables": ["time", "gap.range", "b.target"], "every": 10}},
    })
    group.run()
    assert group.status == "finished" and group.time == 200.0
    sa, sb = flukt.Simulation.from_dict(a), flukt.Simulation.from_dict(b)
    sb.set("target", sa.get("state.position"))
    t = 0.0
    while t < 200.0:
        t += 2.0
        sa.advance_to(t)
        sb.advance_to(t)
        sb.set("target", sa.get("state.position"))
    assert np.array_equal(group.member("b").get("state.position"), sb.get("state.position"))
    assert np.array_equal(group.get("b.state.position"), sb.get("state.position"))
    rec = group.results("track")
    assert list(rec) == ["time", "gap.range", "b.target.x", "b.target.y", "b.target.z"]
    assert np.array_equal(rec["time"], np.arange(0.0, 201.0, 10.0))
    assert rec["gap.range"][0] == pytest.approx(500.0, rel=1e-12)
    # The link made a difference: alone, b flies elsewhere.
    alone = flukt.Simulation.from_dict(b)
    alone.advance_to(200.0)
    assert np.linalg.norm(alone.get("state.position") - sb.get("state.position")) > 10.0
    assert group.members == ["a", "b"]
    assert "gap.position" in group.variables()
    copy = group.clone()
    assert copy.time == group.time


@pytest.mark.skipif(not flukt.has_lua, reason="built without Lua")
def test_rendezvous_example_reaches_its_hold_point(tmp_path):
    group = flukt.Group.from_file(str(EXAMPLES / "rendezvous" / "rendezvous.jsonc"))
    group.run()
    rec = group.results("approach")
    # 100 m behind the station, at rest relative to it.
    final = np.array([rec[f"approach.position.{c}"][-1] for c in "xyz"])
    assert np.linalg.norm(final - [-100.0, 0.0, 0.0]) < 0.5
    assert abs(rec["approach.range_rate"][-1]) < 1e-3
    # It started 2 km behind and 500 m below, drifting forward as a lower orbit does.
    assert rec["approach.position.x"][0] == pytest.approx(-2000.0, abs=5.0)
    assert rec["approach.position.z"][0] == pytest.approx(500.0, abs=5.0)
    written = group.write_outputs(str(tmp_path))
    names = {pathlib.Path(p).relative_to(tmp_path).as_posix() for p in written}
    assert {"rendezvous.json", "resolved_group.json", "chaser/chaser.resolved.json",
            "station/station.resolved.json"} <= names
    saved = json.loads((tmp_path / "rendezvous.json").read_text())
    assert saved["provenance"]["members"]["chaser"]["configuration_sha256"]
    assert saved["columns"][0] == "time"


def test_a_group_says_what_is_wrong_with_it():
    with pytest.raises(flukt.ConfigError, match="central body"):
        moon = satellite(2000e3)
        moon["run"]["central_body"] = "moon"
        flukt.Group.from_dict({"format_version": 1, "kind": "group",
                               "members": {"a": {"configuration": satellite(7000e3)},
                                           "b": {"configuration": moon}},
                               "exchange": {"every": 1}})


def test_a_group_controller_in_python_and_a_continuous_link():
    """A controller of the group, written in Python, sees every member and assigns their stored
    variables; b reads a's position continuously, so it is set up after a."""
    a = satellite(7000e3)
    b = satellite(7000e3, (0.0, -500.0, 0.0))
    b["setup"]["variables"] = {"boost": {"initial": 0.0}, "target": {"initial": [0, 0, 0]}}
    b["setup"]["models"]["push"] = {"type": "force", "frame": "integration",
                                    "components": ["0", "boost", "0"]}
    seen = []

    def watch(c):
        seen.append(c.time)
        if c.get("gap.range") > 400.0:
            c.set("b.boost", 1.0)

    group = flukt.Group.from_dict({
        "format_version": 1, "kind": "group",
        "members": {"b": {"configuration": b}, "a": {"configuration": a}},
        "exchange": {"every": 1.0},
        "links": {"b.target": {"from": "a.state.position", "coupling": "continuous"}},
        "relative": {"gap": {"from": "a", "to": "b"}},
        "controllers": {"watch": {"callback": "watch", "period": 5}},
        "stop": "time >= 20",
    }, callbacks={"watch": watch})
    group.run()
    assert seen == [0.0, 5.0, 10.0, 15.0]
    assert group.get("b.boost") == 1.0
    assert group.members == ["a", "b"]
    # The target is a's position at every moment: at the end, exactly a's.
    assert np.array_equal(group.get("b.target"), group.get("a.state.position"))


def test_a_saved_group_continues_and_a_study_repeats(tmp_path):
    """Saved and restored through a file, a group continues as the original; a Monte Carlo
    study of it gives the same results on one thread and on four."""
    a = satellite(7000e3)
    b = satellite(7000e3, (0.0, -500.0, 0.0))
    b["setup"]["variables"] = {"push": {"initial": 0.01}}
    b["setup"]["models"]["engine"] = {"type": "force", "frame": "integration",
                                      "components": ["0", "push", "0"]}
    config = {
        "format_version": 1, "kind": "group",
        "members": {"a": {"configuration": a}, "b": {"configuration": b}},
        "exchange": {"every": 1.0},
        "relative": {"gap": {"from": "a", "to": "b"}},
        "events": {"near": {"when": "gap.range < 450"}},
        "stop": "time >= 300",
        "monte_carlo": {"runs": 6, "seed": 2,
                        "dispersions": {"b.push": {"uniform": {"min": 0.005, "max": 0.02}}},
                        "outputs": ["gap.range"], "event_outputs": ["gap.range"]},
    }
    group = flukt.Group.from_dict(config)
    group.advance_to(100.0)
    path = tmp_path / "group.snapshot.json"
    path.write_text(json.dumps(group.save()))
    restored = flukt.Group.restore(config, json.loads(path.read_text()))
    group.run()
    restored.run()
    assert np.array_equal(restored.get("b.state.position"), group.get("b.state.position"))
    one = group.monte_carlo(threads=1)
    four = group.monte_carlo(threads=4)
    assert list(one["outputs"]) == ["gap.range"]
    assert np.array_equal(one["outputs"]["gap.range"], four["outputs"]["gap.range"])
    assert len(set(one["outputs"]["gap.range"])) == 6
    assert np.array_equal(one["samples"]["b.push"], four["samples"]["b.push"])
    assert all(s == "finished" for s in one["status"])


def test_a_sensor_is_read_from_python_and_its_noise_differs_between_runs():
    """A radar on one satellite observing another: its outputs are group variables, a link
    passes its measurement on as a message with its time, and in a study each run draws
    other noise, the same on one thread and on four."""
    a = satellite(7000e3)
    b = satellite(7000e3, (0.0, -500.0, 0.0))
    a["setup"]["variables"] = {"seen": {"initial": [0.0, 0.0, 0.0]}, "seen_at": {"initial": -1.0}}
    config = {
        "format_version": 1, "kind": "group",
        "members": {"a": {"configuration": a}, "b": {"configuration": b}},
        "exchange": {"every": 1.0},
        "sensors": {"radar": {"on": "a", "observes": "b", "rate": 2, "frame": "lvlh",
                              "range_noise": "0.1 + 0.001 * radar.true_range", "azimuth_noise": 0.001}},
        "links": {"a.seen": {"from": "radar.position", "message": "radio", "latency": 0.2},
                  "a.seen_at": {"from": "radar.measured_at", "message": "radio", "latency": 0.2}},
        "seed": 5,
        "stop": "time >= 20",
        "monte_carlo": {"runs": 5, "seed": 3, "dispersions": {}, "outputs": ["radar.range"]},
    }
    group = flukt.Group.from_dict(config)
    assert "radar.true_range" in group.variables()
    group.run()
    assert group.get("radar.valid") == 1.0
    assert group.get("radar.true_range") == pytest.approx(500.0, rel=1e-3)
    assert abs(group.get("radar.range") - group.get("radar.true_range")) < 5 * 0.6
    # The last message to arrive was measured at 19.5 s (the one of 20 s is on its way).
    assert group.get("a.seen_at") == 19.5
    one = group.monte_carlo(threads=1)
    four = group.monte_carlo(threads=4)
    ranges = one["outputs"]["radar.range"]
    assert np.array_equal(ranges, four["outputs"]["radar.range"])
    assert len(set(ranges)) == 5

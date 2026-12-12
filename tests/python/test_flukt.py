"""Tests of the Python module. Run with: python -m pytest tests/python (with the module built)."""

import json
import math
import os
import pathlib

import numpy as np
import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"
G0 = 9.80665


def ballistic(speed=100.0, elevation=0.7):
    return {
        "format_version": 1,
        "run": {"central_body": "flat_earth"},
        "setup": {
            "initial_state": {"velocity": {"launch": {"speed": speed, "azimuth": 0.0, "elevation": elevation}}},
            "models": {"gravity": {"type": "constant"}},
            "record": {"track": {"variables": ["time", "geo.altitude", "state.position"], "every": 0.5}},
            "stop": "geo.altitude < 0",
        },
    }


def test_version():
    assert flukt.__version__.count(".") == 2
    assert flukt.git_revision


def test_ballistic_flight_from_a_dictionary():
    sim = flukt.Simulation.from_dict(ballistic())
    sim.run()
    assert sim.status == "finished"
    assert sim.time == pytest.approx(2 * 100 * math.sin(0.7) / G0, rel=1e-10)
    assert sim.get("state.position.x") == pytest.approx(100**2 * math.sin(1.4) / G0, rel=1e-9)
    position = sim["state.position"]
    assert isinstance(position, np.ndarray) and position.shape == (3,)
    assert sim["frame.c_int_ned"].shape == (3, 3)


def test_results_are_numpy_columns():
    sim = flukt.Simulation.from_dict(ballistic())
    sim.run()
    r = sim.results("track")
    assert set(r) == {"time", "geo.altitude", "state.position.x", "state.position.y", "state.position.z"}
    t = r["time"]
    assert isinstance(t, np.ndarray)
    assert t[0] == 0.0 and np.all(np.diff(t) >= 0)
    assert np.allclose(t[1:5], [0.5, 1.0, 1.5, 2.0])
    assert sim.units("track")["geo.altitude"] == "m"
    assert sim.csv("track").startswith("# recorder: track")


def test_example_file_runs():
    sim = flukt.Simulation.from_file(str(EXAMPLES / "flat_earth_rocket.jsonc"))
    sim.run()
    assert sim.running is False and sim.status == "finished"
    altitude = sim.results("trajectory")["geo.altitude"]
    assert altitude.max() > 2000
    assert [e[2] for e in sim.events()][-1].startswith("end:")


def test_stepping_setting_and_cloning():
    config = ballistic()
    config["setup"]["variables"] = {"push": {"initial": 0.0}}
    config["setup"]["vehicle"] = {"mass": 1.0}
    config["setup"]["models"]["lift"] = {"type": "force", "frame": "ned", "components": [0, 0, "-push"]}
    sim = flukt.Simulation.from_dict(config)
    sim.advance_to(1.0)
    copy = sim.clone()
    copy.set("push", G0)
    copy.advance_to(2.0)
    sim.advance_to(2.0)
    assert copy.get("state.velocity.z") == pytest.approx(sim.get("state.velocity.z") - G0, rel=1e-12)
    with pytest.raises(flukt.Error, match="cannot be assigned"):
        sim.set("lift.components.x", 1.0)
    steps = sim.statistics()["steps"]
    sim.step()
    assert sim.statistics()["steps"] == steps + 1


def test_configuration_errors_raise_config_error():
    config = ballistic()
    config["setup"]["models"]["gravity"]["type"] = "constnat"
    with pytest.raises(flukt.ConfigError, match="Did you mean 'constant'"):
        flukt.Simulation.from_dict(config)
    assert issubclass(flukt.ConfigError, flukt.Error)


def test_a_failing_run_raises_simulation_error():
    config = ballistic()
    config["setup"]["vehicle"] = {"mass": 1.0}
    config["setup"]["models"]["push"] = {
        "type": "force",
        "frame": "ned",
        "components": [0, 0, {"table": {"axes": [[0, 1]], "values": [0, 1]}, "inputs": ["time"]}],
    }
    sim = flukt.Simulation.from_dict(config)
    with pytest.raises(flukt.SimulationError, match="outside"):
        sim.run()
    assert sim.status == "failed"


def test_vehicle_files():
    path = EXAMPLES / "vehicles" / "example_launcher" / "vehicle.jsonc"
    info = flukt.read_vehicle(str(path))
    assert info["name"] == "Example two-stage launcher"
    assert info["parameters"]["payload_mass"]["value"] == 200
    assert info["parameters"]["payload_mass"]["unit"] == "kg"
    assert info["profiles"]["ascent"]["phases"] == ["first_stage", "separation", "second_stage"]
    assert info["default_profile"] == "ascent"
    assert set(info["inputs"]) == {"pitch_command", "heading_command"}
    with pytest.raises(flukt.ConfigError, match="kind"):
        flukt.read_vehicle(str(EXAMPLES / "launch_to_orbit.jsonc"))

    model = flukt.Model.from_file(str(EXAMPLES / "launch_to_orbit.jsonc"))
    assert model.provenance["vehicle"]["profile"] == "ascent"
    assert model.provenance["vehicle"]["sha256"] == info["sha256"]
    # A heavier payload, as a run's starting value; and one outside the vehicle's range.
    sim = model.simulation({"payload_mass": 250.0})
    assert sim.get("vehicle.mass") == pytest.approx(13750.0)
    with pytest.raises(flukt.Error, match="outside its range"):
        model.simulation({"payload_mass": 500.0})
    config = flukt.load_jsonc(str(EXAMPLES / "launch_to_orbit.jsonc"))
    config["vehicle"]["parameters"] = {"payload": 100.0}
    with pytest.raises(flukt.ConfigError, match="no parameter 'payload'"):
        flukt.Model.from_dict(config, str(EXAMPLES))


def test_releases_and_check_cases(tmp_path):
    # The launcher releases its first stage; a run of its own flies it to the ground.
    import importlib.util
    spec = importlib.util.spec_from_file_location("first_stage_impact", EXAMPLES / "first_stage_impact.py")
    example = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(example)
    launcher = example.fly_launcher()
    (release,) = launcher.releases
    assert release["name"] == "first_stage" and release["phase"] == "separation"
    assert release["vehicle"] == "vehicles/example_first_stage/vehicle.jsonc"
    stage = flukt.Simulation.from_dict(example.stage_configuration(release), str(EXAMPLES))
    assert stage.provenance["vehicle"]["name"] == "Example launcher's spent first stage"
    assert stage.get("geo.altitude") == pytest.approx(
        release["initial_state"]["position"]["geodetic"]["altitude"], abs=1e-6)
    # The stage measures its distances from the launcher's pad.
    pad = flukt.load_jsonc(str(EXAMPLES / "launch_to_orbit.jsonc"))["setup"]["initial_state"]["position"]["geodetic"]
    launch = release["initial_state"]["launch"]["position"]["geodetic"]
    assert launch["latitude"] == pytest.approx(pad["latitude"], abs=1e-12)
    assert launch["longitude"] == pytest.approx(pad["longitude"], abs=1e-12)
    assert stage.get("launch.azimuth") == pytest.approx(launcher.get("launch.azimuth"))
    stage.run()
    assert stage.status == "finished" and abs(stage.get("geo.altitude")) < 1e-6
    assert stage.get("launch.ground_range") > stage.get("launch.slant_range") - 1.0
    assert stage.get("launch.downrange") > 0
    # The releases are written with the results.
    written = launcher.write_outputs(str(tmp_path))
    (releases_file,) = [p for p in written if p.endswith("releases.json")]
    with open(releases_file, encoding="utf-8") as f:
        document = json.load(f)
    assert document["format_version"] == 1
    assert document["software"]["version"] == flukt.__version__
    assert "configuration_sha256" in document["provenance"]
    assert document["releases"] == launcher.releases

    report = flukt.check_vehicle(str(EXAMPLES / "vehicles" / "example_rocket" / "vehicle.jsonc"), run=True)
    assert report["passed"] and report["checks"][0]["name"] == "ballistic"
    assert report["checks"][0]["rows"] > 10
    assert flukt.check_vehicle(str(EXAMPLES / "vehicles" / "f16" / "vehicle.jsonc"))["checks"][0]["ran"] is False


def test_jsonc_reading_and_resolved_configuration(tmp_path):
    data = flukt.load_jsonc(str(EXAMPLES / "round_earth_rocket.jsonc"))
    assert data["run"]["central_body"] == "earth"
    assert flukt.parse_jsonc('{"a": 1 /* comment */}') == {"a": 1}
    sim = flukt.Simulation.from_dict(data, str(EXAMPLES))
    flight = sim.resolved_config("flight")
    assert flight["settings"]["models"]["gravity"]["type"] == "j2"
    sim.run()
    written = sim.write_outputs(str(tmp_path))
    names = sorted(pathlib.Path(p).name for p in written)
    assert names == ["resolved_configuration.json", "round_earth_rocket.json"]
    # What the results are traced to: the software, the configuration and the files read.
    assert sim.provenance["software"]["name"] == "Flukt"
    assert len(sim.provenance["configuration_sha256"]) == 64
    assert all(len(f["sha256"]) == 64 for f in sim.provenance["files"])
    written = json.loads((tmp_path / "round_earth_rocket.json").read_text())
    assert written["provenance"]["configuration_sha256"] == sim.provenance["configuration_sha256"]
    assert "# configuration sha256 " + sim.provenance["configuration_sha256"] in sim.csv("trajectory")


def test_the_examples_come_with_the_package(tmp_path):
    import subprocess
    import sys

    path = flukt.example("flat_earth_rocket.jsonc")
    sim = flukt.Simulation.from_file(path)
    sim.run()
    assert sim.status == "finished"
    with pytest.raises(FileNotFoundError, match="no example"):
        flukt.example("no_such_example.jsonc")
    out = subprocess.run([sys.executable, "-m", "flukt", "examples", str(tmp_path / "copy")],
                         capture_output=True, text=True, check=True)
    assert "copied the examples" in out.stdout
    assert (tmp_path / "copy" / "f16.jsonc").exists()
    assert (tmp_path / "copy" / "vehicles" / "f16" / "data" / "f16_aero.jsonc").exists()

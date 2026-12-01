"""Functional Mock-up Units (milestone 23): configurations packed into FMUs for co-simulation
(FMI 2.0 and 3.0), validated and run by FMPy, an importer that shares no code with Flukt.
Run with: python -m pytest tests/python."""

import json
import os
import pathlib
import shutil
import subprocess
import zipfile

import numpy as np
import pytest

import flukt

fmpy = pytest.importorskip("fmpy")
from fmpy.validation import validate_fmu  # noqa: E402

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"


def binary():
    try:
        return flukt._fmu_binary()
    except FileNotFoundError:
        return None


pytestmark = pytest.mark.skipif(binary() is None, reason="Flukt's FMU library is not built")


def check(fmu):
    """The FMU is a valid archive whose model description follows FMI's schema."""
    with zipfile.ZipFile(fmu) as z:
        assert z.testzip() is None
    assert validate_fmu(str(fmu)) == []
    return fmpy.read_model_description(str(fmu), validate=True)


@pytest.mark.parametrize("version", [2, 3])
def test_the_fmu_flies_as_flukt_does(tmp_path, version):
    fmu = tmp_path / f"rocket{version}.fmu"
    report = flukt.export_fmu(EXAMPLES / "six_dof_rocket.jsonc", fmu, fmi_version=version,
                              outputs=["geo.altitude", "geo.speed", "body.pitch",
                                       "state.velocity"], step=0.5, stop_time=60)
    assert report["file"] == str(fmu)
    assert sorted(report["files"]) == ["vehicles/example_rocket/data/drag_coefficient.csv",
                                       "vehicles/example_rocket/data/motor.csv",
                                       "vehicles/example_rocket/vehicle.jsonc"]
    md = check(fmu)
    assert md.fmiVersion == f"{version}.0"
    names = [v.name for v in md.modelVariables]
    assert names[-3:] == ["state.velocity.x", "state.velocity.y", "state.velocity.z"]
    units = {v.name: v.unit for v in md.modelVariables}
    assert units["geo.speed"] == "m/s"
    assert md.defaultExperiment.stepSize == "0.5"

    result = fmpy.simulate_fmu(str(fmu), stop_time=60, output_interval=0.5, step_size=0.5)
    sim = flukt.Simulation.from_file(str(EXAMPLES / "six_dof_rocket.jsonc"))
    for row in result[:-1]:
        if row["time"] > sim.time:
            sim.advance_to(row["time"])
        for name in ["geo.altitude", "geo.speed", "body.pitch", "state.velocity.z"]:
            assert row[name] == sim.get(name), (row["time"], name)
    # The run ends at the landing, where the FMU says so.
    assert result["geo.altitude"][-1] == pytest.approx(0.0, abs=1e-6)
    assert result["time"][-1] < 60


def test_inputs_between_steps_and_parameters_before_the_start(tmp_path):
    config = {
        "format_version": 1,
        "description": "A ball with a drag that changes",
        "run": {"central_body": "flat_earth"},
        "setup": {
            "variables": {"elevation": {"initial": 1.2}, "brake": {"initial": 1.0}},
            "initial_state": {"velocity": {"launch": {"speed": 60, "azimuth": 0,
                                                      "elevation": "elevation"}}},
            "vehicle": {"mass": 5, "reference_area": 0.01},
            "models": {"gravity": {"type": "constant"}, "atmosphere": {"type": "us1976"},
                       "drag": {"type": "drag_only", "cd": "0.5 * brake"}},
            "record": {"flight": {"variables": ["time", "geo.altitude", "geo.speed"]}},
            "stop": "geo.altitude < 0",
        },
    }
    path = tmp_path / "ball.json"
    path.write_text(json.dumps(config))
    fmu = tmp_path / "ball.fmu"
    flukt.export_fmu(path, fmu, inputs=["brake"], parameters=["elevation"])
    md = check(fmu)
    by_name = {v.name: v for v in md.modelVariables}
    assert by_name["brake"].causality == "input" and by_name["brake"].start == "1"
    assert by_name["elevation"].causality == "parameter"
    assert by_name["elevation"].variability == "fixed"
    assert by_name["geo.altitude"].causality == "output"

    # The brake grows over the flight; the FMU holds each value over a step.
    signal = np.array([(0.0, 1.0), (20.0, 3.0)], dtype=[("time", np.float64), ("brake", np.float64)])
    result = fmpy.simulate_fmu(str(fmu), stop_time=20, step_size=0.25, output_interval=0.25,
                               start_values={"elevation": 1.0}, input=signal)
    sim = flukt.Model.from_file(str(path)).simulation({"elevation": 1.0})
    for k, row in enumerate(result[:-1]):
        assert row["geo.altitude"] == pytest.approx(sim.get("geo.altitude"), rel=1e-12, abs=1e-9)
        sim.set("brake", float(np.interp(row["time"], signal["time"], signal["brake"])))
        sim.advance_to(result["time"][k + 1])
    assert result["time"][-1] < 20  # it landed, and the FMU said so


def test_an_fmu_carries_the_plugins_its_types_come_from(tmp_path):
    plugin = os.environ.get("FLUKT_EXAMPLE_PLUGIN")
    if not plugin:
        pytest.skip("the example plugin is not built")
    flukt.load_plugin(plugin)
    fmu = tmp_path / "airbrake.fmu"
    flukt.export_fmu(EXAMPLES / "plugins" / "airbrake" / "airbrake_rocket.jsonc", fmu, fmi_version=3,
                     outputs=["geo.altitude", "brake.value", "airbrake.openings"])
    check(fmu)
    with zipfile.ZipFile(fmu) as z:
        assert any(n.startswith("resources/plugins/example_airbrake") for n in z.namelist())
        assert "resources/files/1_small_motor.csv" in z.namelist()
    result = fmpy.simulate_fmu(str(fmu), stop_time=60, step_size=0.1, output_interval=0.1)
    assert result["brake.value"].max() > 0.99
    assert result["airbrake.openings"][-1] == 1.0


def program():
    return os.environ.get("FLUKT_PROGRAM") or shutil.which("flukt")


@pytest.mark.skipif(program() is None, reason="the command-line program is not available")
def test_the_command_line_makes_fmus(tmp_path):
    fmu = tmp_path / "f16.fmu"
    out = subprocess.run([program(), "fmu", str(EXAMPLES / "f16.jsonc"), "--fmi", "3", "--out",
                          str(fmu), "--outputs", "geo.altitude,aero.airspeed,body.pitch"],
                         capture_output=True, text=True, check=True)
    assert "FMI 3.0 co-simulation" in out.stdout
    md = check(fmu)
    assert md.description == "NASA F-16 in trimmed level flight"
    result = fmpy.simulate_fmu(str(fmu), stop_time=10, step_size=0.5, output_interval=0.5)
    # Trimmed level flight: the altitude holds.
    assert np.ptp(result["geo.altitude"]) < 1.0


def test_mistakes_are_reported(tmp_path):
    with pytest.raises(flukt.Error, match="'geo.altitude' cannot be an input of the FMU"):
        flukt.export_fmu(EXAMPLES / "six_dof_rocket.jsonc", tmp_path / "x.fmu",
                         inputs=["geo.altitude"])
    with pytest.raises(flukt.Error, match="geo.altitud"):
        flukt.export_fmu(EXAMPLES / "six_dof_rocket.jsonc", tmp_path / "x.fmu",
                         outputs=["geo.altitud"])
    with pytest.raises(flukt.Error, match="FMI version 2 or 3"):
        flukt.export_fmu(EXAMPLES / "six_dof_rocket.jsonc", tmp_path / "x.fmu", fmi_version=4)

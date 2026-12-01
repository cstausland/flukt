"""Plugins from Python and the command line (milestone 23): the example plugin
(examples/plugins/airbrake), built with the tests. Run with: python -m pytest tests/python."""

import json
import os
import pathlib
import shutil
import subprocess

import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLE = SOURCE / "examples" / "plugins" / "airbrake" / "airbrake_rocket.jsonc"
PLUGIN = os.environ.get("FLUKT_EXAMPLE_PLUGIN")

needs_plugin = pytest.mark.skipif(not PLUGIN, reason="the example plugin is not built")


def test_the_package_holds_the_plugin_header():
    header = pathlib.Path(flukt.plugin_include_dir()) / "flukt" / "flukt_plugin.h"
    assert header.exists()
    assert "FLUKT_PLUGIN_API_VERSION" in header.read_text()


@needs_plugin
def test_a_configuration_names_the_plugins_it_needs():
    loaded = [p["name"] for p in flukt.plugins()]
    if "example_airbrake" not in loaded:
        with pytest.raises(flukt.ConfigError, match="needs the plugin 'example_airbrake'"):
            flukt.Simulation.from_file(str(EXAMPLE))
    info = flukt.load_plugin(pathlib.Path(PLUGIN))
    assert info["name"] == "example_airbrake"
    assert info["model_types"] == ["drag_area", "first_order_lag"]
    assert info["controller_types"] == ["airbrake"]
    assert len(info["sha256"]) == 64
    assert flukt.load_plugin(PLUGIN) == info
    assert info in flukt.plugins()

    sim = flukt.Simulation.from_file(str(EXAMPLE))
    sim.run()
    assert sim.status == "finished"
    assert sim.get("airbrake.openings") == 1.0
    assert any(text.startswith("airbrake open at") for _, _, text, _ in sim.events())
    assert sim.provenance["plugins"][0]["name"] == "example_airbrake"
    assert sim.provenance["plugins"][0]["sha256"] == info["sha256"]
    track = sim.results("trajectory")
    assert track["brake.value"].max() > 0.99


@needs_plugin
def test_mistakes_with_plugins_are_reported(tmp_path):
    with pytest.raises(flukt.Error, match="there is no plugin file"):
        flukt.load_plugin(str(tmp_path / "missing.dll"))
    not_a_plugin = tmp_path / "not_a_plugin.dll"
    not_a_plugin.write_text("not a library")
    with pytest.raises(flukt.Error, match="cannot load the plugin"):
        flukt.load_plugin(str(not_a_plugin))


def program():
    return os.environ.get("FLUKT_PROGRAM") or shutil.which("flukt")


@needs_plugin
@pytest.mark.skipif(program() is None, reason="the command-line program is not available")
def test_the_command_line_loads_a_plugin_only_when_told(tmp_path):
    without = subprocess.run([program(), "run", str(EXAMPLE), "--out", str(tmp_path)],
                             capture_output=True, text=True)
    assert without.returncode != 0
    assert "needs the plugin 'example_airbrake'" in without.stderr + without.stdout
    run = subprocess.run([program(), "run", str(EXAMPLE), "--plugin", PLUGIN, "--out",
                          str(tmp_path)], capture_output=True, text=True, check=True)
    assert "loaded the plugin example_airbrake 1.0.0" in run.stderr
    assert "airbrake open at" in run.stdout
    results = json.loads((tmp_path / "airbrake_rocket.json").read_text())
    assert results["provenance"]["plugins"][0]["name"] == "example_airbrake"
    reference = subprocess.run([program(), "reference", "--plugin", PLUGIN], capture_output=True,
                               text=True, check=True)
    assert "#### `drag_area`" in reference.stdout
    # The schema made with the plugin knows its types, and the example follows it.
    jsonschema = pytest.importorskip("jsonschema")
    schema = subprocess.run([program(), "schema", "--plugin", PLUGIN], capture_output=True,
                            text=True, check=True)
    validator = jsonschema.Draft202012Validator(json.loads(schema.stdout))
    errors = list(validator.iter_errors(flukt.load_jsonc(str(EXAMPLE))))
    assert not errors, [e.message for e in errors[:3]]
    misspelt = flukt.load_jsonc(str(EXAMPLE))
    misspelt["setup"]["models"]["drag"]["cd_aera"] = 0.01
    assert list(validator.iter_errors(misspelt))

"""The command-line program for people and for programs such as AI agents: --json, the summary
of a run, warnings (milestone 28). Run with: python -m pytest tests/python."""

import json
import os
import pathlib
import shutil
import subprocess

import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"


def program():
    """The command-line program: the one CTest names, or the one installed with the package."""
    return os.environ.get("FLUKT_PROGRAM") or shutil.which("flukt")


pytestmark = pytest.mark.skipif(program() is None,
                                reason="the command-line program is not available")


def flukt_json(*args, code=0):
    """Runs the program with --json; checks its exit code and that it wrote one JSON document."""
    done = subprocess.run([program(), *args, "--json"], capture_output=True, text=True,
                          encoding="utf-8")
    assert done.returncode == code, done.stdout + done.stderr
    return json.loads(done.stdout)


def flukt_text(*args, code=0):
    done = subprocess.run([program(), *args], capture_output=True, text=True, encoding="utf-8")
    assert done.returncode == code, done.stdout + done.stderr
    return done.stdout, done.stderr


ROCKET = {
    "format_version": 1,
    "run": {"central_body": "flat_earth"},
    "setup": {
        "initial_state": {"position": {"local": {"altitude": 2}},
                          "velocity": {"launch": {"speed": 30, "azimuth": 0, "elevation": 1.4}}},
        "vehicle": {"mass": {"initial": 25, "rate": "-thrust.mass_flow"},
                    "reference_area": 0.0177},
        "models": {
            "gravity": {"type": "constant"},
            "atmosphere": {"type": "us1976"},
            "thrust": {"type": "thrust", "specific_impulse": 230,
                       "reference_force": {"table": {"axes": [[0, 2.9, 3]],
                                                     "values": [600, 600, 0]},
                                           "inputs": ["phase.time"], "out_of_range": "clamp"}},
            "drag": {"type": "drag_only", "cd": 0.45},
        },
        "record": {"flight": {"variables": ["time", "geo.altitude", "vehicle.mass"],
                              "every": 0.5, "file": "flight.json"}},
        "stop": "geo.altitude < 0",
    },
}


def write(tmp_path, config, name="rocket.jsonc"):
    path = tmp_path / name
    path.write_text(json.dumps(config))
    return str(path)


def test_run_reports_what_the_flight_did(tmp_path):
    out = flukt_json("run", write(tmp_path, ROCKET), "--out", str(tmp_path / "results"))
    assert out["ok"] is True
    assert out["kind"] == "configuration"
    assert out["status"] == "finished"
    assert out["message"] == 'stop condition "geo.altitude < 0"'
    assert out["warnings"] == []
    altitude = out["recorders"]["flight"]["columns"]["geo.altitude"]
    assert altitude["unit"] == "m"
    assert altitude["first"] == 2
    assert 300 < altitude["max"] < 500
    assert 5 < altitude["max_time"] < 15
    assert out["recorders"]["flight"]["names"] == ["time", "geo.altitude", "vehicle.mass"]
    assert out["end_values"]["vehicle.mass"]["unit"] == "kg"
    assert [pathlib.Path(f).name for f in out["files"]] == ["flight.json",
                                                            "rocket.resolved.json"]
    assert out["events"][-1]["text"].startswith("end:")

    # The same from Python.
    sim = flukt.Simulation.from_file(write(tmp_path, ROCKET))
    sim.run()
    summary = sim.summary()
    assert summary["recorders"]["flight"]["columns"]["geo.altitude"]["max"] == altitude["max"]
    assert sim.warnings() == []

    # And as text, for people.
    text, _ = flukt_text("run", write(tmp_path, ROCKET), "--out", str(tmp_path / "results"))
    assert "Recorder 'flight': " in text
    assert "  geo.altitude [m]: 2 to " in text
    assert "Warning" not in text


def test_errors_say_where_and_suggest(tmp_path):
    config = json.loads(json.dumps(ROCKET))
    config["setup"]["models"]["gravity"]["type"] = "constnt"
    out = flukt_json("check", write(tmp_path, config), code=1)
    assert out["ok"] is False
    assert out["error"]["kind"] == "configuration"
    assert out["error"]["where"] == "phase 'main': models.gravity.type"
    assert out["error"]["message"].startswith("unknown model type 'constnt'")
    assert out["error"]["suggestion"] == "constant"

    missing = flukt_json("check", str(tmp_path / "nothing.jsonc"), code=1)
    assert missing["error"]["kind"] == "configuration"
    assert "cannot open" in missing["error"]["message"]

    usage = flukt_json("run", code=64)
    assert usage == {"ok": False, "error": {"kind": "usage",
                                            "message": "flukt run needs a configuration or "
                                                       "group file"}}
    _, err = flukt_text("rnu", "x", code=64)
    assert "Did you mean 'run'?" in err


def test_degrees_where_radians_are_expected_are_warned_of(tmp_path):
    config = json.loads(json.dumps(ROCKET))
    config["setup"]["initial_state"]["velocity"]["launch"]["elevation"] = 80
    out = flukt_json("check", write(tmp_path, config))
    assert out["ok"] is True
    [warning] = out["warnings"]
    assert warning["code"] == "angle_in_degrees"
    assert warning["where"] == "setup.initial_state.velocity.launch.elevation"
    assert '{"value": 80, "unit": "deg"}' in warning["message"]
    text, _ = flukt_text("check", write(tmp_path, config))
    assert "Warning (angle_in_degrees): setup.initial_state.velocity.launch.elevation: " in text

    config["setup"]["initial_state"]["velocity"]["launch"]["elevation"] = {"value": 80,
                                                                          "unit": "deg"}
    assert flukt_json("check", write(tmp_path, config))["warnings"] == []


def test_a_run_that_ends_at_its_start_is_warned_of(tmp_path):
    config = json.loads(json.dumps(ROCKET))
    del config["setup"]["initial_state"]
    config["setup"]["models"]["thrust"]["reference_force"] = 0
    out = flukt_json("run", write(tmp_path, config), "--out", str(tmp_path))
    assert out["ok"] is True  # it ran; but not as meant
    assert [w["code"] for w in out["warnings"]] == ["ended_at_start"]


def test_check_lists_the_variables(tmp_path):
    out = flukt_json("check", write(tmp_path, ROCKET), "--variables")
    names = {v["name"]: v for v in out["variable_list"]}
    assert names["geo.altitude"]["unit"] == "m"
    assert names["thrust.mass_flow"]["unit"] == "kg/s"
    assert out["phases"] == ["main"]
    assert out["can_end"] is True


def test_monte_carlo_reports_statistics(tmp_path):
    out = flukt_json("monte-carlo", str(EXAMPLES / "monte_carlo_rocket.jsonc"), "--runs", "40",
                     "--out", str(tmp_path))
    assert out["ok"] is True
    assert out["runs"] == 40 and out["finished"] == 40 and out["failed"] == 0
    speed = out["columns"]["geo.speed"]
    assert speed["unit"] == "m/s"
    assert speed["count"] == 40
    assert speed["min"] <= speed["p5"] <= speed["p50"] <= speed["p95"] <= speed["max"]
    assert "random.seed" not in out["columns"]
    assert len(out["files"]) == 3
    # A study's table is its record: checking it does not warn that nothing is recorded.
    assert flukt_json("check", str(EXAMPLES / "monte_carlo_rocket.jsonc"))["warnings"] == []


def test_groups_and_vehicle_files(tmp_path):
    out = flukt_json("check", str(EXAMPLES / "rendezvous" / "rendezvous.jsonc"))
    assert out["kind"] == "group"
    assert set(out["members"]) == {"chaser", "station"}
    vehicle = flukt_json("check", str(EXAMPLES / "vehicles" / "example_rocket" / "vehicle.jsonc"))
    assert vehicle["kind"] == "vehicle"
    assert vehicle["ok"] is True


def test_version():
    out = flukt_json("version")
    assert out["version"] == flukt.__version__
    assert isinstance(out["lua"], bool) and isinstance(out["erfa"], bool)


def test_every_command_has_help():
    commands = ["guide", "docs", "examples", "run", "check", "resolve", "monte-carlo", "fmu",
                "linearize", "reference", "schema", "download", "version"]
    for command in commands:
        for args in ([command, "--help"], [command, "-h"], ["help", command]):
            out, _ = flukt_text(*args)
            assert out.startswith("Usage:\n  flukt " + command), (args, out)
            assert "--plugin" in out  # what every command takes
            # Only this command's part.
            others = [c for c in commands if c != command and not command.startswith(c)]
            assert not any("\n  flukt " + c + " " in out or "\n  flukt " + c + "\n" in out
                           for c in others), (args, out)
    # A file named in front of --help is not read.
    out, _ = flukt_text("run", "no_such_file.jsonc", "--help")
    assert out.startswith("Usage:\n  flukt run")
    assert flukt_json("check", "--help")["usage"].startswith("Usage:\n  flukt check")
    _, err = flukt_text("help", "rnu", code=64)
    assert "Did you mean 'run'?" in err
    # Without a command, the whole usage.
    out, _ = flukt_text("--help")
    assert all("\n  flukt " + c in out for c in commands)


def test_linear_models_are_written_with_their_provenance(tmp_path):
    out = tmp_path / "f16.linear.json"
    flukt_json("linearize", str(EXAMPLES / "f16.jsonc"), "--inputs", "f16_control.throttleTrim",
               "--outputs", "aero.alpha", "--out", str(out))
    document = json.loads(out.read_text(encoding="utf-8"))
    assert document["format_version"] == 1
    assert document["software"]["version"] == flukt.__version__
    assert "configuration_sha256" in document["provenance"]
    assert "software" not in document["provenance"]
    assert document["inputs"] == ["f16_control.throttleTrim"] and len(document["A"]) == 12


DOCS = SOURCE / "docs"


def lf(path):
    """A file's text with LF line ends, as the program carries it."""
    return path.read_bytes().decode("utf-8").replace("\r\n", "\n")


def test_the_documentation_comes_with_the_program():
    topics = flukt_json("docs")["topics"]
    names = [t["name"] for t in topics]
    assert names[:3] == ["writing_configurations", "user_guide", "reference"]
    assert set(names) == {p.stem for p in DOCS.glob("*.md")}
    assert all(t["description"] for t in topics)
    assert flukt_json("docs", "units")["text"] == lf(DOCS / "units.md")
    assert flukt_json("docs", "units.md")["text"] == lf(DOCS / "units.md")
    # The reference is generated by the program itself.
    assert flukt_json("docs", "reference")["text"] == lf(DOCS / "reference.md")
    guide, _ = flukt_text("guide")
    assert guide == lf(DOCS / "writing_configurations.md")
    _, err = flukt_text("docs", "unitz", code=64)
    assert "Did you mean 'units'?" in err


def test_the_examples_come_with_the_program(tmp_path):
    listed = flukt_json("examples")["examples"]
    first = listed[0]
    assert first["file"] == "flat_earth_rocket.jsonc"
    assert first["section"] == "Rockets"
    assert first["description"].startswith("The simplest complete flight")
    files = {e["file"] for e in listed}
    assert "rendezvous/rendezvous.jsonc" in files and "data/small_motor.csv" in files
    drone = next(e for e in listed if e["file"] == "matlab/camera_drone.m")
    assert drone["section"] == "MATLAB functions"
    assert drone["description"].endswith("as `camera_drone.py` does")   # its "Needs" is empty

    text, _ = flukt_text("examples", "flat_earth_rocket")
    assert text == lf(EXAMPLES / "flat_earth_rocket.jsonc")
    one = flukt_json("examples", "rendezvous.jsonc")
    assert one["file"] == "rendezvous/rendezvous.jsonc"
    assert one["text"] == lf(EXAMPLES / "rendezvous" / "rendezvous.jsonc")
    folder = flukt_json("examples", "rendezvous")["files"]
    assert "rendezvous/approach.lua" in folder
    _, err = flukt_text("examples", "flat_earth_rockett", code=64)
    assert "Did you mean" in err

    copied = flukt_json("examples", "--copy", str(tmp_path / "mine"))
    assert copied["ok"] is True
    source = {p.relative_to(EXAMPLES).as_posix() for p in EXAMPLES.rglob("*")
              if p.is_file() and "__pycache__" not in p.parts}
    written = {p.relative_to(tmp_path / "mine").as_posix()
               for p in (tmp_path / "mine").rglob("*") if p.is_file()}
    assert written == source
    for name in written:
        assert (tmp_path / "mine" / name).read_bytes().decode("utf-8") == lf(EXAMPLES / name), name
    # The copy runs where it is.
    out = flukt_json("run", str(tmp_path / "mine" / "flat_earth_rocket.jsonc"), "--out",
                     str(tmp_path / "results"))
    assert out["ok"] is True and out["warnings"] == []


def test_the_reference_looks_up_names(tmp_path):
    drag = flukt_json("reference", "drag_only")
    assert drag["match"] == "model_type"
    assert drag["model_types"][0]["type"] == "drag_only"
    text, _ = flukt_text("reference", "geo.altitude")
    assert "| `geo.altitude` | m | scalar |" in text
    assert flukt_json("reference", "aero")["match"] == "variables"
    missing = flukt_json("reference", "dragonly", code=1)
    assert missing["error"]["kind"] == "not_found"
    assert missing["error"]["suggestion"] == "drag_only"
    _, err = flukt_text("reference", "docs/reference.md", code=1)
    assert "flukt reference --out docs/reference.md" in err
    flukt_text("reference", "--out", str(tmp_path / "reference.md"))
    assert lf(tmp_path / "reference.md") == lf(DOCS / "reference.md")
    everything = flukt_json("reference")
    assert {"models", "controllers", "methods", "variables"} <= set(everything)


def test_confine_keeps_files_in_one_folder(tmp_path):
    """--confine, for configurations that someone else wrote, such as an AI agent's: every file
    read or written inside one folder, and no Lua library that reaches outside."""
    work = tmp_path / "work"
    work.mkdir()
    (tmp_path / "outside.jsonc").write_text(json.dumps(ROCKET))
    rocket = write(work, ROCKET)
    confine = ["--confine", str(work)]

    done = flukt_json("run", rocket, "--out", str(work / "results"), *confine)
    assert done["ok"] is True
    assert (work / "results" / "flight.json").exists()
    # Outputs outside the folder are refused before the run.
    outside = flukt_json("run", rocket, "--out", str(tmp_path / "results"), *confine, code=1)
    assert "is outside the folder" in outside["error"]["message"]
    assert not (tmp_path / "results").exists()
    escaping = json.loads(json.dumps(ROCKET))
    escaping["setup"]["record"]["flight"]["file"] = "../../escaped.json"
    refused = flukt_json("run", write(work, escaping, "escaping.jsonc"), "--out",
                         str(work / "results"), *confine, code=1)
    assert "is outside the folder" in refused["error"]["message"]
    assert not (tmp_path / "escaped.json").exists()
    # So are files read outside it: the configuration itself, or what it includes.
    assert flukt_json("check", str(tmp_path / "outside.jsonc"), *confine,
                      code=1)["error"]["kind"] == "configuration"
    including = write(work, {"format_version": 1, "include": "../outside.jsonc"}, "inc.jsonc")
    error = flukt_json("check", including, *confine, code=1)["error"]
    assert error["kind"] == "configuration" and "is outside the folder" in error["message"]
    assert flukt_json("check", including)["ok"] is True  # without --confine
    # Other commands that write.
    assert flukt_json("examples", "--copy", str(tmp_path / "examples"), *confine,
                      code=1)["ok"] is False
    assert flukt_json("examples", "--copy", str(work / "examples"), *confine)["ok"] is True
    for command in (["fmu", rocket], ["download", "de440s"]):
        assert flukt_json(*command, *confine, code=64)["error"]["kind"] == "usage"
    assert flukt_json("check", rocket, "--allow-lua", "io", code=64)["error"]["kind"] == "usage"
    assert flukt_json("check", rocket, *confine, "--allow-lua", "utf8",
                      code=64)["error"]["kind"] == "usage"


@pytest.mark.skipif(not flukt.has_lua, reason="Flukt was built without Lua")
def test_confine_refuses_lua_libraries_unless_allowed(tmp_path):
    with_io = json.loads(json.dumps(ROCKET))
    with_io["run"]["lua"] = {"libraries": ["io", "utf8"]}
    path = write(tmp_path, with_io)
    confine = ["--confine", str(tmp_path)]
    error = flukt_json("check", path, *confine, code=1)["error"]
    assert error["kind"] == "configuration"
    assert error["where"] == "run.lua.libraries[0]"
    assert "--allow-lua io" in error["message"]
    assert flukt_json("check", path, *confine, "--allow-lua", "io,os")["ok"] is True
    assert flukt_json("check", path)["ok"] is True  # without --confine

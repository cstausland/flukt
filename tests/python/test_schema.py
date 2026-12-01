"""The JSON schemas of configuration files (schema/flukt.schema.json), vehicle files
(schema/flukt-vehicle.schema.json) and group files (schema/flukt-group.schema.json) accept every
example, and catch common mistakes."""

import json
import os
import pathlib

import pytest

import flukt

jsonschema = pytest.importorskip("jsonschema")

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
SCHEMA = json.loads((SOURCE / "schema" / "flukt.schema.json").read_text(encoding="utf-8"))
VALIDATOR = jsonschema.Draft202012Validator(SCHEMA)
VEHICLE_SCHEMA = json.loads(
    (SOURCE / "schema" / "flukt-vehicle.schema.json").read_text(encoding="utf-8"))
VEHICLE_VALIDATOR = jsonschema.Draft202012Validator(VEHICLE_SCHEMA)
GROUP_SCHEMA = json.loads(
    (SOURCE / "schema" / "flukt-group.schema.json").read_text(encoding="utf-8"))
GROUP_VALIDATOR = jsonschema.Draft202012Validator(GROUP_SCHEMA)


def configurations():
    for path in sorted((SOURCE / "examples").rglob("*.jsonc")):
        yield pytest.param(path, id=str(path.relative_to(SOURCE / "examples")))


def test_the_schemas_are_valid():
    jsonschema.Draft202012Validator.check_schema(SCHEMA)
    jsonschema.Draft202012Validator.check_schema(VEHICLE_SCHEMA)
    jsonschema.Draft202012Validator.check_schema(GROUP_SCHEMA)


@pytest.mark.parametrize("path", list(configurations()))
def test_every_example_follows_the_schema(path):
    config = flukt.load_jsonc(str(path))
    if config.get("plugins"):
        # Its types are a plugin's: "flukt schema --plugin" makes the schema that knows them
        # (test_plugins.py).
        pytest.skip("uses a plugin's types")
    validator = {"vehicle": VEHICLE_VALIDATOR, "group": GROUP_VALIDATOR}.get(config.get("kind"),
                                                                              VALIDATOR)
    errors = sorted(validator.iter_errors(config), key=lambda e: list(e.path))
    assert not errors, "\n".join(f"{list(e.path)}: {e.message}" for e in errors[:5])


@pytest.mark.parametrize("mistake, where", [
    ({"format_version": 2}, "format_version"),
    ({"format_version": 1, "setup": {"vehicle": {"mas": 1}}}, "vehicle"),
    ({"format_version": 1, "setup": {"models": {"drag": {"type": "drag_only", "cdd": 0.3}}}}, "models"),
    ({"format_version": 1, "setup": {"models": {"drag": {"type": "no_such_type"}}}}, "models"),
    ({"format_version": 1, "setup": {"integrator": {"method": "rk45"}}}, "integrator"),
    ({"format_version": 1, "phases": [{"until": "time > 1"}]}, "phases"),
])
def test_the_schema_catches_mistakes(mistake, where):
    errors = list(VALIDATOR.iter_errors(mistake))
    assert errors, f"the schema accepts a wrong {where}"


@pytest.mark.parametrize("mistake, where", [
    ({"format_version": 1, "kind": "vehicle"}, "name"),
    ({"format_version": 1, "kind": "vehicle", "name": "x", "setup": {"integrator": {}}}, "setup"),
    ({"format_version": 1, "kind": "vehicle", "name": "x",
      "setup": {"models": {"gravity": {"type": "j2"}}}}, "models"),
    ({"format_version": 1, "kind": "vehicle", "name": "x",
      "parameters": {"m": {"value": 1, "range": [0]}}}, "parameters"),
    ({"format_version": 1, "kind": "vehicle", "name": "x",
      "extensions": {"viewer": {}}}, "extensions"),
])
def test_the_vehicle_schema_catches_mistakes(mistake, where):
    errors = list(VEHICLE_VALIDATOR.iter_errors(mistake))
    assert errors, f"the vehicle schema accepts a wrong {where}"


def test_the_schema_knows_vehicles_and_changes_to_their_phases():
    config = {"format_version": 1,
              "vehicle": {"file": "v.jsonc", "profile": "p", "parameters": {"m": 2.0}},
              "phases": {"coast": {"integrator": {"rtol": 1e-6}}},
              "extensions": {"example.viewer": {"camera": "chase"}}}
    assert not list(VALIDATOR.iter_errors(config))
    config["phases"]["coast"]["name"] = "glide"
    assert list(VALIDATOR.iter_errors(config))


@pytest.mark.parametrize("mistake, where", [
    ({"format_version": 1, "kind": "group", "members": {}, "exchange": {"every": 1}}, "members"),
    ({"format_version": 1, "kind": "group", "members": {"a": {"configuration": "a.jsonc"}}},
     "exchange"),
    ({"format_version": 1, "kind": "group", "members": {"a": {"configuration": "a.jsonc"}},
      "exchange": {"every": 1}, "relative": {"p": {"from": "a", "to": "b", "frame": "ned"}}},
     "frame"),
])
def test_the_group_schema_catches_mistakes(mistake, where):
    errors = list(GROUP_VALIDATOR.iter_errors(mistake))
    assert errors, f"the group schema accepts a wrong {where}"

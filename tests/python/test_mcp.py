"""The MCP server for AI agents, flukt-mcp, and the skill (milestone 29; docs/agents.md).
Run with: python -m pytest tests/python."""

import json
import os
import pathlib
import shutil
import subprocess
import sys
import time
import zipfile

import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
SKILL = SOURCE / "plugins" / "flukt" / "skills" / "flukt" / "SKILL.md"

try:
    import anyio
    from mcp import Client, StdioServerParameters

    from flukt.mcp_server import create_server
    HAVE_MCP = True
except ImportError:
    HAVE_MCP = False


def program():
    return os.environ.get("FLUKT_PROGRAM") or shutil.which("flukt")


needs_server = pytest.mark.skipif(not HAVE_MCP or program() is None,
                                  reason="needs the MCP SDK (flukt[mcp]) and the program flukt")


def lf(path):
    return pathlib.Path(path).read_bytes().decode("utf-8").replace("\r\n", "\n")


def call(server, *calls):
    """Calls tools of a server in one session, in-process as a client would; the results:
    text, or the JSON answer of tools that give one; an error's text as ("error", text)."""
    async def session():
        out = []
        async with Client(server) as client:
            for name, arguments in calls:
                r = await client.call_tool(name, arguments)
                text = "".join(c.text for c in r.content if c.type == "text")
                if r.is_error:
                    out.append(("error", text))
                    continue
                try:
                    out.append(json.loads(text))
                except ValueError:
                    out.append(text)
        return out
    return anyio.run(session)


@needs_server
def test_the_tools_an_agent_sees(tmp_path):
    server = create_server(tmp_path, program=program())

    async def tools():
        async with Client(server) as client:
            return (await client.list_tools()).tools, client.server_info, client.instructions
    listed, info, instructions = anyio.run(tools)
    names = {t.name for t in listed}
    assert names == {"guide", "docs", "examples", "copy_examples", "reference", "check", "run",
                     "monte_carlo", "resolve", "list_files", "read_file", "write_file"}
    read_only = {t.name for t in listed if t.annotations and t.annotations.read_only_hint}
    assert read_only == {"guide", "docs", "examples", "reference", "check", "resolve",
                         "list_files", "read_file"}
    assert all(t.description for t in listed)
    assert info.name == "flukt" and info.version == flukt.__version__
    assert "call guide first" in instructions and str(tmp_path.resolve()) in instructions


@needs_server
def test_an_agent_learns_writes_checks_and_runs(tmp_path):
    server = create_server(tmp_path, program=program())
    guide, topics, units, listing, example, reference = call(
        server, ("guide", {}), ("docs", {}), ("docs", {"topic": "units"}), ("examples", {}),
        ("examples", {"name": "flat_earth_rocket.jsonc"}), ("reference", {"name": "drag_only"}))
    assert guide == lf(SOURCE / "docs" / "writing_configurations.md")
    names = [t["name"] for t in topics["topics"]]
    assert "writing_configurations" in names and "agents" in names
    assert units == lf(SOURCE / "docs" / "units.md")
    assert "flat_earth_rocket.jsonc" in [e["file"] for e in listing["examples"]]
    assert example == lf(SOURCE / "examples" / "flat_earth_rocket.jsonc")
    assert reference["match"] == "model_type"

    copied, checked, ran, files, results = call(
        server, ("copy_examples", {}),
        ("check", {"path": "examples/flat_earth_rocket.jsonc"}),
        ("run", {"path": "examples/flat_earth_rocket.jsonc"}),
        ("list_files", {"folder": "results"}),
        ("read_file", {"path": "results/flat_earth_rocket.resolved.json", "length": 100}))
    assert copied["ok"] is True and (tmp_path / "examples" / "flat_earth_rocket.jsonc").exists()
    assert checked["ok"] is True and checked["warnings"] == []
    assert ran["ok"] is True and ran["status"] == "finished"
    assert "results/flat_earth_rocket.json" in files
    assert results.startswith("{") and "more characters; read_file with start=" in results

    # A mistake, as an agent may make one: Flukt says where, and what was probably meant.
    rocket = json.loads(json.dumps(flukt.load_jsonc(str(tmp_path / "examples" /
                                                        "flat_earth_rocket.jsonc"))))
    rocket["setup"]["models"]["gravity"]["type"] = "constnt"
    written, wrong = call(server, ("write_file", {"path": "mine/rocket.jsonc",
                                                  "content": json.dumps(rocket, indent=1)}),
                          ("check", {"path": "mine/rocket.jsonc"}))
    assert written.startswith("wrote mine/rocket.jsonc")
    assert wrong["ok"] is False and wrong["error"]["suggestion"] == "constant"

    study = call(server, ("monte_carlo", {"path": "examples/monte_carlo_rocket.jsonc",
                                          "runs": 4, "seed": 1}))[0]
    assert study["ok"] is True and study["runs"] == 4


@needs_server
def test_an_agent_stays_in_the_working_folder(tmp_path):
    work = tmp_path / "work"
    work.mkdir()
    (tmp_path / "secret.txt").write_text("secret")
    server = create_server(work, program=program())
    read, write, listed, include, out = call(
        server, ("read_file", {"path": "../secret.txt"}),
        ("write_file", {"path": "../escaped.txt", "content": "x"}),
        ("list_files", {"folder": ".."}),
        ("write_file", {"path": "inc.jsonc", "content": json.dumps(
            {"format_version": 1, "include": "../secret.txt"})}),
        ("run", {"path": "inc.jsonc", "out": "../results"}))
    assert read[0] == "error" and "outside the working folder" in read[1]
    assert write[0] == "error" and not (tmp_path / "escaped.txt").exists()
    assert listed[0] == "error"
    assert "is outside the folder" in out["error"]["message"]
    # Nor can a name be taken for an option of the program.
    option = call(server, ("check", {"path": "--plugin"}))[0]
    assert option[0] == "error" and "begins with '-'" in option[1]
    checked = call(server, ("check", {"path": "inc.jsonc"}))[0]
    assert checked["ok"] is False and "is outside the folder" in checked["error"]["message"]
    assert not (tmp_path / "results").exists()


@needs_server
@pytest.mark.skipif(not flukt.has_lua, reason="Flukt was built without Lua")
def test_lua_libraries_need_the_users_permission(tmp_path):
    config = {"format_version": 1, "run": {"central_body": "flat_earth",
                                           "lua": {"libraries": ["io"]}},
              "setup": {"initial_state": {"velocity": {"launch": {
                            "speed": 100, "azimuth": 0, "elevation": 0.7}}},
                        "models": {"gravity": {"type": "constant"}}, "stop": "time >= 1"}}
    (tmp_path / "io.jsonc").write_text(json.dumps(config))
    refused = call(create_server(tmp_path, program=program()),
                   ("check", {"path": "io.jsonc"}))[0]
    assert refused["error"]["where"] == "run.lua.libraries[0]"
    allowed = call(create_server(tmp_path, program=program(), allow_lua=("io",)),
                   ("check", {"path": "io.jsonc"}))[0]
    assert allowed["ok"] is True
    with pytest.raises(ValueError):
        create_server(tmp_path, program=program(), allow_lua=("utf8",))


@needs_server
def test_a_command_that_takes_too_long_is_stopped(tmp_path):
    # A flight that would take days: tiny fixed steps, no end in sight.
    endless = {"format_version": 1,
               "run": {"central_body": "flat_earth", "max_steps": 1000000000000},
               "setup": {"initial_state": {"velocity": {"launch": {
                             "speed": 100, "azimuth": 0, "elevation": 0.7}}},
                         "models": {"gravity": {"type": "constant"}},
                         "integrator": {"method": "euler", "step": 1e-6},
                         "stop": "time >= 1e9"}}
    (tmp_path / "endless.jsonc").write_text(json.dumps(endless))
    server = create_server(tmp_path, program=program(), timeout=1.0)
    started = time.monotonic()
    answer = call(server, ("run", {"path": "endless.jsonc"}))[0]
    assert answer["ok"] is False and answer["error"]["kind"] == "timeout"
    assert time.monotonic() - started < 60  # the program was stopped, not waited for


@needs_server
def test_the_server_over_stdio(tmp_path):
    """The server as a client starts it: a program speaking MCP on its standard streams."""
    env = dict(os.environ, FLUKT_PROGRAM=program())
    params = StdioServerParameters(command=sys.executable,
                                   args=["-m", "flukt.mcp_server", str(tmp_path)], env=env)

    async def session():
        async with Client(params) as client:
            r = await client.call_tool("guide", {})
            return "".join(c.text for c in r.content if c.type == "text")
    assert anyio.run(session).startswith("# Writing a configuration")


@pytest.mark.skipif(not HAVE_MCP or shutil.which("flukt-mcp") is None,
                    reason="flukt-mcp, or the MCP SDK, is not installed")
def test_the_installed_command(tmp_path):
    done = subprocess.run(["flukt-mcp", "--help"], capture_output=True, text=True)
    assert done.returncode == 0 and "--allow-lua" in done.stdout
    missing = subprocess.run(["flukt-mcp", str(tmp_path / "missing")], capture_output=True,
                             text=True)
    assert missing.returncode == 1 and "is not a folder" in missing.stderr


def test_the_skill_comes_with_the_package(tmp_path):
    text = subprocess.run([sys.executable, "-m", "flukt", "skill"], capture_output=True,
                          check=True).stdout.decode("utf-8").replace("\r\n", "\n")
    assert text == lf(SKILL)
    assert text.startswith("---\nname: flukt\ndescription: ")
    subprocess.run([sys.executable, "-m", "flukt", "skill", "--zip", str(tmp_path / "s.zip")],
                   check=True, capture_output=True)
    with zipfile.ZipFile(tmp_path / "s.zip") as z:
        assert z.namelist() == ["flukt/SKILL.md"]
        assert z.read("flukt/SKILL.md").decode("utf-8") == lf(SKILL)


def test_the_claude_code_plugin_points_at_the_skill_and_the_server():
    marketplace = json.loads((SOURCE / ".claude-plugin" / "marketplace.json").read_text())
    entry = marketplace["plugins"][0]
    plugin = SOURCE / entry["source"]
    manifest = json.loads((plugin / ".claude-plugin" / "plugin.json").read_text())
    assert entry["name"] == manifest["name"] == marketplace["name"] == "flukt"
    assert (plugin / "skills" / "flukt" / "SKILL.md").samefile(SKILL)
    server = json.loads((plugin / ".mcp.json").read_text())["mcpServers"]["flukt"]
    assert server["command"] == "flukt-mcp"
    assert server["args"][0] == "${CLAUDE_PROJECT_DIR}"
    assert "allow_lua" in manifest["userConfig"]

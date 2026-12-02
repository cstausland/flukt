"""flukt-mcp: Flukt as an MCP server, for AI agents (docs/agents.md).

    flukt-mcp [<folder>] [--allow-lua <names>] [--plugin <file>]... [--timeout <seconds>]

The server lets an agent read Flukt's guide, documentation, examples and reference, write
configurations, and check and run them, all inside one folder (default: the current folder).
It calls the command-line program `flukt` with --json and --confine <folder>, so Flukt itself
refuses every file outside the folder (outside the data folder FLUKT_DATA, for reading) and the
Lua libraries that reach outside the simulation (io, os, package, debug) unless --allow-lua
names them. Plugins load only when --plugin names them here, never at an agent's request.

It needs the MCP SDK: pip install "flukt[mcp]".
"""

import argparse
import json
import os
import pathlib
import shutil
import subprocess
import sys
import sysconfig

import flukt

LUA_LIBRARIES = ("io", "os", "package", "debug")

INSTRUCTIONS = """\
Flukt simulates flying rigid bodies (rockets, aircraft, balloons, satellites), set up in JSON
configuration files. No model knows its format from training: call guide first, and look things
up with docs, examples and reference as you go. Start from the closest example (copy_examples),
change it, then check until it reports ok without warnings you cannot explain, and run. Every
file is inside the working folder {folder}; give paths relative to it. Report the files, the
numbers you had to assume, the main results from the run's summary, and any warning left.
"""

TEXT = {"structured_output": False}


def find_program():
    """The command-line program flukt: FLUKT_PROGRAM, else the one installed with this package,
    else the first on the PATH."""
    if os.environ.get("FLUKT_PROGRAM"):
        return os.environ["FLUKT_PROGRAM"]
    name = "flukt.exe" if sys.platform == "win32" else "flukt"
    folders = [pathlib.Path(sys.argv[0]).resolve().parent, sysconfig.get_path("scripts")]
    scheme = f"{os.name}_user"
    if scheme in sysconfig.get_scheme_names():
        folders.append(sysconfig.get_path("scripts", scheme))
    for folder in folders:
        candidate = pathlib.Path(folder) / name
        if candidate.is_file():
            return str(candidate)
    found = shutil.which("flukt")
    if found:
        return found
    raise FileNotFoundError("the program flukt was not found; install Flukt with "
                            "pip install \"flukt[mcp]\", or set FLUKT_PROGRAM")


def create_server(folder=".", *, allow_lua=(), plugins=(), timeout=600.0, program=None):
    """The MCP server for one working folder. `allow_lua` names the Lua libraries that reach
    outside the simulation that configurations may open; `plugins` are plugin files to load for
    every command; `timeout` limits each command, in seconds."""
    try:
        import anyio
        from mcp.server.mcpserver import MCPServer
        from mcp.server.mcpserver.exceptions import ToolError
        from mcp.types import ToolAnnotations
    except ImportError as e:
        raise ImportError("flukt-mcp needs the MCP SDK: pip install \"flukt[mcp]\"") from e

    root = pathlib.Path(folder).resolve()
    if not root.is_dir():
        raise NotADirectoryError(f"'{folder}' is not a folder")
    for name in allow_lua:
        if name not in LUA_LIBRARIES:
            raise ValueError(f"--allow-lua takes {', '.join(LUA_LIBRARIES)}, not '{name}'")
    program = program or find_program()
    common = ["--json", "--confine", str(root)]
    if allow_lua:
        common += ["--allow-lua", ",".join(allow_lua)]
    for plugin in plugins:
        common += ["--plugin", str(pathlib.Path(plugin).resolve())]

    server = MCPServer("flukt", version=flukt.__version__,
                       instructions=INSTRUCTIONS.format(folder=root),
                       website_url="https://github.com/cstausland/flukt")
    reading = ToolAnnotations(read_only_hint=True, open_world_hint=False)
    writing = ToolAnnotations(read_only_hint=False, destructive_hint=True, open_world_hint=False)

    async def run_flukt(*args):
        """Runs the program with --json in the folder; its JSON answer, or a problem as Flukt
        reports one ({"ok": false, "error": {"kind", "message"}})."""
        command = [program, *args, *common]
        try:
            with anyio.fail_after(timeout):
                done = await anyio.run_process(command, cwd=root, stdin=subprocess.DEVNULL,
                                               check=False)
        except TimeoutError:
            return {"ok": False, "error": {"kind": "timeout", "message":
                    f"stopped after {timeout:g} s; a shorter flight, a coarser recorder or "
                    "fewer runs may help"}}
        try:
            return json.loads(done.stdout.decode("utf-8", errors="replace"))
        except ValueError:
            problem = done.stderr.decode("utf-8", errors="replace").strip()[-2000:]
            return {"ok": False, "error": {"kind": "error", "message":
                    f"flukt ended with exit code {done.returncode} and no answer: {problem}"}}

    def value(text):
        """A name or path from the agent, which the program must not take for an option."""
        if text.startswith("-"):
            raise ToolError(f"'{text}' begins with '-', which the program would take for an "
                            "option; name a file such as ./{text} instead")
        return text

    def inside(path):
        """A path in the folder; refuses one outside it."""
        full = (root / path).resolve()
        if full != root and root not in full.parents:
            raise ToolError(f"'{path}' is outside the working folder {root}")
        return full

    @server.tool(annotations=reading, **TEXT)
    async def guide() -> str:
        """The guide to writing a Flukt configuration: the steps, the parts every configuration
        has, the easy mistakes and the warnings. Read it before writing a configuration."""
        answer = await run_flukt("guide")
        return answer.get("text") or json.dumps(answer)

    @server.tool(annotations=reading, **TEXT)
    async def docs(topic: str = "") -> str:
        """A page of Flukt's documentation, such as user_guide, reference, conventions, units,
        vehicles or results; without a topic, the list of pages with what each covers."""
        answer = await run_flukt("docs", *([value(topic)] if topic else []))
        return answer["text"] if "text" in answer else json.dumps(answer, indent=1)

    @server.tool(annotations=reading, **TEXT)
    async def examples(name: str = "") -> str:
        """An example configuration that comes with Flukt, such as flat_earth_rocket.jsonc;
        without a name, the list of examples with what each shows."""
        answer = await run_flukt("examples", *([value(name)] if name else []))
        return answer["text"] if "text" in answer else json.dumps(answer, indent=1)

    @server.tool(annotations=writing)
    async def copy_examples(folder: str = "examples") -> dict:
        """Copies all the examples, with their data files, into a folder of the working folder,
        to start from the closest one."""
        return await run_flukt("examples", "--copy", value(folder))

    @server.tool(annotations=reading)
    async def reference(name: str) -> dict:
        """What Flukt's reference says about a name: a model or controller type (drag_only), a
        variable (geo.altitude), a group of variables (aero), or any word, such as parachute,
        that finds the types and variables mentioning it. Gives parameters, defaults and units."""
        return await run_flukt("reference", value(name))

    @server.tool(annotations=reading)
    async def check(path: str, variables: bool = False) -> dict:
        """Sets up a configuration, group or vehicle file without running it: says what is
        wrong and where, with a suggestion for a misspelt name, and warns of what is allowed but
        probably not meant. With variables, lists every variable with its unit."""
        return await run_flukt("check", value(path), *(["--variables"] if variables else []))

    @server.tool(annotations=writing)
    async def run(path: str, out: str = "results", all_recorders: bool = False,
                  format: str = "") -> dict:
        """Runs a configuration or group file and writes its recorders' files and its resolved
        configuration into the folder `out`. Returns the events, the values at the end, each
        recorded column's first, last, smallest and largest value with their times, warnings,
        and the files written. format: json, csv, parquet or mat, for recorders without a file
        (with all_recorders)."""
        args = ["run", value(path), "--out", value(out)]
        if all_recorders:
            args.append("--all")
        if format:
            args += ["--format", value(format)]
        return await run_flukt(*args)

    @server.tool(annotations=writing)
    async def monte_carlo(path: str, runs: int = 0, seed: int = -1,
                          out: str = "results") -> dict:
        """Runs the study in a configuration's "monte_carlo" section (runs and seed replace its
        own when given) and writes its table into `out`. Returns the numbers of runs finished
        and failed, the first failures, and each column's mean, standard deviation, extremes
        and percentiles."""
        args = ["monte-carlo", value(path), "--out", value(out)]
        if runs > 0:
            args += ["--runs", str(runs)]
        if seed >= 0:
            args += ["--seed", str(seed)]
        return await run_flukt(*args)

    @server.tool(annotations=reading)
    async def resolve(path: str, phase: str = "") -> dict:
        """A configuration with everything it includes and inherits resolved, as Flukt sees it;
        or one phase of it."""
        return await run_flukt("resolve", value(path),
                               *(["--phase", value(phase)] if phase else []))

    @server.tool(annotations=reading, **TEXT)
    async def list_files(folder: str = ".") -> str:
        """The files in a folder of the working folder and below it, with their sizes."""
        start = inside(folder)
        if not start.is_dir():
            raise ToolError(f"'{folder}' is not a folder in the working folder")
        lines = []
        for path in sorted(start.rglob("*")):
            relative = path.relative_to(root)
            if path.is_file() and not any(p.startswith(".") or p == "__pycache__"
                                          for p in relative.parts):
                lines.append(f"{relative.as_posix()}  {path.stat().st_size} bytes")
            if len(lines) >= 1000:
                lines.append("... (more files not listed)")
                break
        return "\n".join(lines) if lines else "(no files)"

    @server.tool(annotations=reading, **TEXT)
    async def read_file(path: str, start: int = 0, length: int = 50000) -> str:
        """A text file of the working folder, such as a configuration or results: `length`
        characters from character `start`."""
        try:
            text = inside(path).read_text(encoding="utf-8", errors="replace")
        except OSError as e:
            raise ToolError(f"cannot read '{path}': {e.strerror or e}") from e
        part = text[start:start + length]
        rest = len(text) - (start + len(part))
        if rest > 0:
            part += (f"\n[... {rest} more characters; read_file with start={start + len(part)} "
                     "reads on]")
        return part

    @server.tool(annotations=writing, **TEXT)
    async def write_file(path: str, content: str) -> str:
        """Writes a text file into the working folder, such as a configuration (.jsonc), a
        table (.csv) or a Lua script, creating its folder; replaces a file that is there."""
        full = inside(path)
        try:
            full.parent.mkdir(parents=True, exist_ok=True)
            full.write_text(content, encoding="utf-8", newline="\n")
        except OSError as e:
            raise ToolError(f"cannot write '{path}': {e.strerror or e}") from e
        return f"wrote {full.relative_to(root).as_posix()} ({len(content)} characters)"

    return server


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="flukt-mcp", description="Flukt as an MCP server (stdio), for AI agents: guide, "
        "docs, examples, reference, check and run, with every file inside one folder.")
    parser.add_argument("folder", nargs="?", default=".",
                        help="the working folder (default: the current folder)")
    parser.add_argument("--allow-lua", default="", metavar="NAMES",
                        help="Lua libraries that reach outside the simulation that "
                             "configurations may open, separated by commas: io, os, package, "
                             "debug (default: none)")
    parser.add_argument("--plugin", action="append", default=[], metavar="FILE",
                        help="a plugin to load for every command (as often as needed)")
    parser.add_argument("--timeout", type=float, default=600.0, metavar="SECONDS",
                        help="the longest a command may take (default: 600)")
    args = parser.parse_args(argv)
    allow_lua = tuple(n.strip() for n in args.allow_lua.split(",") if n.strip())
    try:
        server = create_server(args.folder, allow_lua=allow_lua, plugins=args.plugin,
                               timeout=args.timeout)
    except (ImportError, OSError, ValueError) as e:
        print(f"flukt-mcp: {e}", file=sys.stderr)
        return 1
    server.run("stdio")
    return 0


if __name__ == "__main__":
    sys.exit(main())

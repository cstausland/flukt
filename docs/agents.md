# AI agents

Flukt is new, so no AI model knows its configuration format from its training. An agent learns
it from the version installed: the program carries its own guide, documentation, examples and
reference (`flukt guide`, `flukt docs`, `flukt examples`, `flukt reference`), and every command
can answer in JSON (`--json`; see "For programs" in `writing_configurations.md`). This page
shows three ways to give an agent Flukt: the MCP server `flukt-mcp`, the skill, and the Claude
Code plugin that holds both.

## The MCP server

`flukt-mcp` is a server of the [Model Context Protocol](https://modelcontextprotocol.io), which
most AI agents and assistants can use. It comes with the Python package, with the MCP SDK as an
extra:

```sh
pip install "flukt[mcp]"
flukt-mcp <folder>
```

It talks over its standard input and output, as the agent's program starts it; it is not run
by hand. It works in one folder, the working folder (default: the current folder), and gives
the agent these tools:

| Tool | What it does |
|---|---|
| `guide` | The guide to writing a configuration (`flukt guide`) |
| `docs` | A page of the documentation, or the list of pages |
| `examples` | An example configuration, or the list of examples with what each shows |
| `copy_examples` | Copies the examples, with their data files, into the working folder |
| `reference` | What the reference says about a model type, a variable or a word |
| `check` | Sets up a configuration, group or vehicle file and reports problems and warnings |
| `run` | Runs a configuration or group and returns the summary of the run |
| `monte_carlo` | Runs a configuration's Monte Carlo study and returns its statistics |
| `resolve` | A configuration with everything it includes and inherits resolved |
| `list_files`, `read_file`, `write_file` | The files of the working folder |

The answers are those of the program with `--json`. A problem comes back as Flukt reports it,
`{"ok": false, "error": {"kind", "where", "message", "suggestion"}}`, so that the agent can fix
it.

### What the agent can and cannot do

The server runs every command with `--confine <folder>` (below), so Flukt itself refuses:

- every file outside the working folder, to read or to write: a configuration, a file it
  includes, a table, a recorder's file, an output folder. Data files in the data folder
  `FLUKT_DATA` can be read;
- the Lua libraries that reach outside the simulation (`io`, `os`, `package`, `debug`): Lua
  scripts can compute, but not open files or start programs;
- plugins: only those that the person starting the server names load.

The file tools of the server keep to the working folder too. Options, for the person who sets
up the server:

| Option | What it does |
|---|---|
| `--allow-lua <names>` | Allows Lua libraries that reach outside the simulation, separated by commas: `io`, `os`, `package`, `debug`. Only for configurations you trust: `os` can start any program |
| `--plugin <file>` | Loads a plugin for every command (as often as needed; `plugins.md`) |
| `--timeout <seconds>` | The longest a command may take (default 600) |

The program `flukt` that the server calls is the one installed with the package, or the one
`FLUKT_PROGRAM` names.

### Setting it up

**Claude Code**: the plugin (below) sets up the server for the project's folder. Without it:

```sh
claude mcp add flukt -- flukt-mcp <folder>
```

**Claude Desktop**: in its settings, "Developer", "Edit Config" opens
`claude_desktop_config.json`; add the server under `mcpServers`, with the full path of
`flukt-mcp` (`where flukt-mcp` on Windows, `which flukt-mcp` elsewhere, in the environment
where Flukt is installed):

```json
{
  "mcpServers": {
    "flukt": {
      "command": "C:/Users/you/flukt/.venv/Scripts/flukt-mcp.exe",
      "args": ["C:/Users/you/flights"]
    }
  }
}
```

**Other agents**: a server started as a program, over standard input and output (stdio), with
the command `flukt-mcp` and the working folder as its argument.

## The skill

The skill is a short text, `SKILL.md`, that tells an agent when Flukt is the tool and how to
work with it: read the guide first, start from an example, check, run, and report the
assumptions and the results. It names the server's tools and the program's commands, so it
works with either. Its details stay in the guide of the version installed, so the skill does
not go out of date.

`python -m flukt skill` prints it, and `python -m flukt skill --zip flukt-skill.zip` writes it
into a zip, as an assistant that takes skills by upload (such as claude.ai) wants it. In Claude
Code, the plugin brings it.

## The Claude Code plugin

This repository is also a plugin marketplace for Claude Code, with the plugin `flukt`: the
skill, and the MCP server working in the project's folder. With Flukt and its server installed
(`pip install "flukt[mcp]"`, where Claude Code finds `flukt-mcp`), in Claude Code:

```text
/plugin marketplace add cstausland/flukt
/plugin install flukt@flukt
```

The plugin's setting "Lua libraries to allow" is the server's `--allow-lua` (empty: none).

## Configurations that someone else wrote

`--confine <folder>`, given to any command of the program, is what the server uses, and it is
there for people too: for a configuration from someone else, it keeps every file the
configuration reads or writes inside the folder (data files may also come from the data folder
`FLUKT_DATA`), and refuses Lua's `io`, `os`, `package` and `debug` libraries unless
`--allow-lua <names>` allows some. `flukt fmu` and `flukt download` are not available with it.

```sh
flukt run downloaded/flight.jsonc --out downloaded/results --confine downloaded
```

In C++, `ConfinedFileProvider` (in `SetupOptions::files`) and
`SetupOptions::allowed_lua_libraries` do the same (`cpp.md`).

# Security

## What can run code

Treat a configuration from someone else as you would a script:

- **Lua.** A configuration may carry Lua scripts (`docs/lua.md`). They cannot read or write files or start programs unless the configuration opens the libraries for that under `run.lua.libraries` (`io`, `os`, `package` or `debug`). Look there before running a configuration you did not write.
- **Plugins.** A plugin is a shared library with native code (`docs/plugins.md`). Flukt loads one only when the program is told to: `--plugin <file>` on the command line, or `flukt.load_plugin` in Python. A configuration can name the plugin it needs, but cannot load it. Load only plugins you trust.
- **Python callbacks** are your own code, run by your own program.
- **FMUs** that `flukt fmu` packs hold the configuration, its files and Flukt itself; the tool that runs an FMU runs that code.

To run a configuration from someone else, give the program `--confine <folder>`: every file the configuration reads or writes must then be inside that folder (or, for reading, in the data folder `FLUKT_DATA`), and the Lua libraries above stay closed unless `--allow-lua <names>` opens some. The MCP server for AI agents, `flukt-mcp`, always runs Flukt this way (`docs/agents.md`).

`flukt download` fetches data files over HTTPS from their publishers (JPL, the IERS, CelesTrak) with `curl`, and checks that each can be read before it is used.

## Reporting a vulnerability

Please report a vulnerability privately, through GitHub's private vulnerability reporting: the repository's Security tab, "Report a vulnerability". Please do not open a public issue for it. You will get an answer as soon as possible, and credit if you want it.

Fixes go into the newest version; versions before 1.0 are not maintained separately.

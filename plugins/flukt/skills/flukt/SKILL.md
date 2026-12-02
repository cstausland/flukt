---
name: flukt
description: Set up, check and run flight simulations with Flukt (rockets, aircraft, balloons and airships, satellites and probes, orbits), configured in JSON. Use when the user asks to simulate a flight, trajectory or orbit with Flukt, or to write, fix or explain a Flukt configuration, vehicle file or its results.
---

# Flukt

Flukt simulates a rigid body in flight, set up in a JSON configuration file. Its format is
new, so do not write a configuration from memory: read the guide of the installed version
first, and look things up in its documentation as you go. Everything below holds for every
version; the details are in the guide.

## Tools

Use the tools of the `flukt` MCP server when they are there: `guide`, `docs`, `examples`,
`copy_examples`, `reference`, `check`, `run`, `monte_carlo`, `resolve`, `list_files`,
`read_file` and `write_file`. They work inside one folder, with paths relative to it.

Otherwise use the command-line program `flukt`, which `pip install flukt` installs. Add
`--json` to any command for one JSON document as the answer:

- `flukt guide`: the guide to writing a configuration
- `flukt docs [<topic>]`, `flukt examples [<name>]`, `flukt examples --copy <folder>`,
  `flukt reference <name>` (a model type, a variable, or any word)
- `flukt check <file>`, `flukt run <file> --out <folder>`, `flukt monte-carlo <file>`

For a configuration that someone else wrote, add `--confine <folder>`: Flukt then reads and
writes files only inside that folder and keeps Lua away from files and programs.

If neither is installed, ask the user to install Flukt: `pip install flukt`, or
`pip install "flukt[mcp]"` for the MCP server too (Python 3.10 or newer).

## Steps

1. Read the guide (`guide`, or `flukt guide`). It is short, and it belongs to the version
   installed.
2. Ask for the numbers that decide the result (masses, thrust, drag, where and when), and keep
   a list of the ones you have to assume.
3. Start from the closest example (`examples` lists them with what each shows;
   `copy_examples` copies them with their data files), and change it. Look up model types,
   parameters and variables with `reference` as you go.
4. Check until it reports ok, with no warning you cannot explain. An error says where it is
   and suggests the name you probably meant.
5. Run, and compare the summary with a rough estimate of your own (a height from the energy,
   an orbit's period, a range).
6. Report the files, the numbers you assumed, the main results from the run's summary, and
   any warning left with why it can stay.

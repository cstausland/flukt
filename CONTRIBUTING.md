# Contributing

Flukt is young, and what people need from it decides what comes next. Thank you for helping.

## Issues

Issues are welcome: questions, problems, wrong results, missing models, and comparisons with other tools or measured data. A good report has:

- the version: `flukt version`;
- the smallest configuration that shows the problem, with its data files;
- the command and what it printed; `--json` gives the whole picture (`flukt run flight.jsonc --json`);
- what you expected, and why: another tool's result, a measurement, a hand calculation.

A comparison that agrees is as useful as one that does not: `docs/validation.md` collects them, and each becomes an automated test.

## Pull requests

Please open an issue first and describe what you would like to change, so that we can agree on the way before you spend time on it. Then:

- keep to one subject per pull request;
- add tests: a unit test (`tests/unit`), a comparison with reference data (`tests/validation`, the data in `tests/data` with a README saying where it comes from and under which licence), or a Python test (`tests/python`);
- change the documentation with the code. A new or changed model type, parameter or variable changes the generated reference and schemas: `flukt reference --out docs/reference.md`, `flukt schema schema/flukt.schema.json`, `flukt schema --vehicle schema/flukt-vehicle.schema.json`, `flukt schema --group schema/flukt-group.schema.json` (a test checks that they are current);
- list every simplification of the physics in `docs/simplifications.md`: what it leaves out, how large the effect is, and why it is acceptable;
- note what a user may notice in `CHANGELOG.md`.

Contributions are under the MIT license, as Flukt is.

## Building and testing

```sh
cmake --preset clang            # or gcc, or msvc on Windows (presets in CMakePresets.json)
cmake --build --preset clang
ctest --preset clang
```

For the Python package and its tests:

```sh
pip install ".[test]"
pytest tests/python
```

The README lists the build options; `docs/cpp.md` describes the library, and `docs/conventions.md` the frames, rotations, signs and units that the code follows.

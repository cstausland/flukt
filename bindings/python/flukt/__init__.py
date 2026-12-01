"""Flukt: a simulation framework for flying rigid bodies.

Quick start::

    import flukt
    sim = flukt.Simulation.from_file("examples/flat_earth_rocket.jsonc")
    sim.run()
    trajectory = sim.results("trajectory")   # dict of NumPy arrays, one per column
    print(sim.time, sim.get("geo.altitude"))

Configurations can also be given as Python dictionaries with ``Simulation.from_dict``.

For many runs of one configuration, set it up once as a :class:`Model`::

    model = flukt.Model.from_file("examples/flat_earth_rocket.jsonc")
    sim = model.simulation({"launch_elevation": 1.4})        # stored variables start elsewhere
    batch = model.run_batch({"launch_elevation": [1.3, 1.4, 1.5]}, outputs=["state.position"])
    study = model.monte_carlo(runs=1000, seed=7)              # the "monte_carlo" section
Setup problems raise :class:`ConfigError`; a run that fails raises :class:`SimulationError`.

A vehicle file describes one vehicle apart from the configurations that fly it;
``flukt.read_vehicle(path)`` returns what it offers: parameters, inputs, profiles.

The examples come with the package: ``flukt.example("flat_earth_rocket.jsonc")`` is the path of
one, and ``python -m flukt examples <folder>`` copies them all into a folder.
"""

import pathlib as _pathlib

from ._flukt import (  # noqa: F401
    _export_fmu,
    ConfigError,
    ControllerContext,
    Error,
    Group,
    Model,
    Simulation,
    SimulationError,
    __version__,
    convert,
    git_revision,
    has_erfa,
    has_lua,
    load_jsonc,
    load_plugin,
    magnetic_field,
    check_vehicle,
    parse_jsonc,
    plugins,
    read_vehicle,
    unit_symbols,
)



def _fmu_binary():
    """Flukt's FMU library: FLUKT_FMU_BINARY, or next to the flukt program of this Python."""
    import os
    import sys
    import sysconfig

    if os.environ.get("FLUKT_FMU_BINARY"):
        return os.environ["FLUKT_FMU_BINARY"]
    name = "flukt_fmu" + {"win32": ".dll", "darwin": ".dylib"}.get(sys.platform, ".so")
    for folder in (sysconfig.get_path("scripts"), _pathlib.Path(__file__).resolve().parent):
        candidate = _pathlib.Path(folder) / name
        if candidate.exists():
            return str(candidate)
    raise FileNotFoundError(f"Flukt's FMU library {name} was not found; give binary=, or set "
                            "FLUKT_FMU_BINARY")


def export_fmu(configuration, output="", fmi_version=2, inputs=(), parameters=(), outputs=(),
               binary=None, model_name="", step=None, stop_time=None):
    """Packs a configuration, every file it reads and Flukt into a Functional Mock-up Unit for
    co-simulation (FMI 2.0 or 3.0; fmu.md). Inputs are stored variables set between steps,
    parameters stored variables set before the run, outputs any variables (vectors become their
    components; default: those of the first recorder). Returns what was written."""
    import math
    import os

    return _export_fmu(
        os.fspath(configuration), os.fspath(output), int(fmi_version), list(inputs),
        list(parameters), list(outputs), os.fspath(binary) if binary else _fmu_binary(),
        model_name, math.nan if step is None else float(step),
        math.nan if stop_time is None else float(stop_time))


def plugin_include_dir():
    """The folder that holds flukt/flukt_plugin.h, the header a plugin is built with
    (plugins.md): give it to the compiler, or to CMake as FLUKT_INCLUDE_DIR."""
    return str(_pathlib.Path(__file__).resolve().parent / "include")


def example(name=""):
    """The path of an example that comes with the package, such as
    ``example("flat_earth_rocket.jsonc")``, or of the folder of the examples."""
    folder = _pathlib.Path(__file__).resolve().parent / "examples"
    path = folder / name
    if not path.exists():
        raise FileNotFoundError(f"there is no example {name!r}; the examples are in {folder}")
    return str(path)


__all__ = [
    "ConfigError",
    "ControllerContext",
    "Error",
    "Group",
    "Model",
    "Simulation",
    "SimulationError",
    "__version__",
    "convert",
    "example",
    "export_fmu",
    "git_revision",
    "has_erfa",
    "has_lua",
    "load_jsonc",
    "load_plugin",
    "magnetic_field",
    "check_vehicle",
    "parse_jsonc",
    "plugin_include_dir",
    "plugins",
    "read_vehicle",
    "unit_symbols",
]

"""Optimise the pitch program of the made-up launcher in launch_to_orbit.jsonc.

The launcher must reach an orbit whose lowest point is 200 km up, and its second stage cuts
off as soon as it does. The optimiser looks for the pitch program that leaves the most
propellant at cutoff: the propellant that could instead lift more payload.

Flukt only simulates; the optimisation is SciPy's. Each candidate program is a run that
starts from other values of the stored pitch nodes, so the model is set up once, and a whole
population of candidates runs in parallel as one batch.

    python examples/optimize_launch_to_orbit.py            # several thousand flights, seconds
    python examples/optimize_launch_to_orbit.py --plot     # also plot it (needs matplotlib)
"""

from __future__ import annotations

import argparse
import pathlib
import time

import numpy as np
from scipy.optimize import differential_evolution, minimize

import flukt

HERE = pathlib.Path(__file__).resolve().parent
CONFIG = HERE / "launch_to_orbit.jsonc"

# The stored variables that the optimiser chooses: the pitch program's nodes, in degrees.
NODES = ["pitch_20", "pitch_50", "pitch_90", "pitch_140", "pitch_220", "pitch_320", "pitch_420"]
BOUNDS = [(-20.0, 90.0)] * len(NODES)
TARGET_PERIAPSIS = 200e3  # m, as in the configuration's cutoff condition
EMPTY_MASS = 400.0  # kg: the second stage without propellant, and the payload
OUTPUTS = ["vehicle.mass", "orbit.periapsis_altitude", "orbit.apoapsis_altitude", "time"]


def load_model() -> flukt.Model:
    return flukt.Model.from_file(str(CONFIG))


def nominal(model: flukt.Model) -> np.ndarray:
    """The pitch nodes of the configuration."""
    sim = model.simulation()
    return np.array([sim.get(name) for name in NODES])


def evaluate(model: flukt.Model, programs) -> dict:
    """Flies each pitch program (one row of degrees per program) and returns the outputs."""
    programs = np.atleast_2d(np.asarray(programs, dtype=float))
    batch = model.run_batch({name: programs[:, k] for k, name in enumerate(NODES)}, outputs=OUTPUTS)
    out = dict(batch["outputs"])
    out["status"] = np.array(batch["status"])
    return out


def cost(model: flukt.Model, programs) -> np.ndarray:
    """Minus the remaining propellant in kg if the orbit is reached; otherwise how far below
    200 km the periapsis stays, in km. Both are zero at the boundary, so the cost is continuous,
    and every program that reaches the orbit is better than every one that does not."""
    out = evaluate(model, programs)
    remaining = out["vehicle.mass"] - EMPTY_MASS
    shortfall = (TARGET_PERIAPSIS - out["orbit.periapsis_altitude"]) / 1e3
    reached = shortfall <= 1e-3  # within a metre: the cutoff is located to that precision
    c = np.where(reached, -remaining, shortfall)
    return np.where((out["status"] == "finished") & np.isfinite(c), c, 1e4)


def optimize(model: flukt.Model, generations: int = 60, seed: int = 1, polish_evaluations: int = 1500):
    """A global search (differential evolution, a population run as one batch per generation),
    then a local polish (Nelder-Mead, one run per evaluation). Returns the best program and
    the number of flights."""
    flights = 0

    def counted_cost(programs):
        nonlocal flights
        c = cost(model, programs)
        flights += c.size
        return c

    def population_cost(x):  # differential_evolution gives one candidate per column
        return counted_cost(x.T)

    search = differential_evolution(
        population_cost,
        BOUNDS,
        x0=nominal(model),
        vectorized=True,
        updating="deferred",
        popsize=12,
        maxiter=generations,
        tol=1e-8,
        seed=seed,
        polish=False,
    )
    polished = minimize(
        lambda x: float(counted_cost(x)[0]),
        search.x,
        method="Nelder-Mead",
        options={"maxfev": polish_evaluations, "xatol": 1e-3, "fatol": 1e-4, "adaptive": True},
    )
    best = polished if polished.fun <= search.fun else search
    return best.x, flights


def describe(model: flukt.Model, label: str, program) -> None:
    out = evaluate(model, program)
    print(
        f"{label:<10} cutoff {out['time'][0]:6.1f} s, propellant left {out['vehicle.mass'][0] - EMPTY_MASS:6.1f} kg, "
        f"orbit {out['orbit.periapsis_altitude'][0] / 1e3:6.1f} x {out['orbit.apoapsis_altitude'][0] / 1e3:7.1f} km"
    )
    print(f"{'':<10} pitch nodes (deg): " + ", ".join(f"{v:5.1f}" for v in np.ravel(program)))


def plot(model: flukt.Model, programs: dict) -> None:
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 7))
    for label, program in programs.items():
        sim = model.simulation(dict(zip(NODES, program)))
        sim.run()
        r = sim.results("trajectory")
        ax1.plot(r["time"], r["geo.altitude"] / 1e3, label=label)
        ax2.plot(r["time"], np.degrees(r["pitch_program"]), label=label)
    ax1.set_ylabel("altitude (km)")
    ax2.set_ylabel("pitch above the horizon (deg)")
    ax2.set_xlabel("time (s)")
    ax1.legend()
    ax1.grid(True)
    ax2.grid(True)
    plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--generations", type=int, default=60, help="differential evolution generations")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--plot", action="store_true", help="plot the nominal and optimised flights")
    args = parser.parse_args()

    model = load_model()
    start = nominal(model)
    describe(model, "nominal", start)
    t0 = time.perf_counter()
    best, runs = optimize(model, generations=args.generations, seed=args.seed)
    print(f"\n{runs} flights in {time.perf_counter() - t0:.1f} s\n")
    describe(model, "optimised", best)
    if args.plot:
        plot(model, {"nominal": start, "optimised": best})


if __name__ == "__main__":
    main()

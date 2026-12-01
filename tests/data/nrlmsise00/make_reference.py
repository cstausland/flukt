"""Writes reference.json: NRLMSISE-00 at random inputs, computed by pymsis.

    python tests/data/nrlmsise00/make_reference.py

pymsis (https://github.com/SWxTREC/pymsis, MIT license) runs NRL's Fortran of NRLMSISE-00
(version=0). It computes in single precision, with inputs rounded to single precision; the
inputs here are chosen so that this rounding changes nothing. pymsis takes the local solar time
as seconds / 3600 + longitude / 15, without wrapping it into 0 to 24 hours.
"""

import json
import random
from pathlib import Path

import numpy as np
import pymsis

# Heights where the model changes form, and random ones.
HEIGHTS = [0, 5, 10, 20, 32.5, 40, 55, 62.5, 65, 72.5, 80, 90, 100, 105, 110, 120, 140, 160, 200,
           240, 250, 300, 320, 400, 450, 500, 600, 800, 1000]


def grid(x, step):
    """x rounded to a multiple of step (a power of two), so that it is exact in single precision."""
    return round(x / step) * step


def cases():
    rng = random.Random(16)
    out = []
    for i in range(300):
        if i < len(HEIGHTS):
            alt = float(HEIGHTS[i])
        else:
            alt = grid(rng.choice([rng.uniform(0, 120), rng.uniform(72.5, 1000)]), 1 / 64)
        history = i % 3 == 2
        ap = [grid(rng.uniform(0, 300), 1 / 8) for _ in range(7)]
        if not history:
            ap = [ap[0]] * 7
        out.append({
            "day": rng.randint(1, 365),
            "seconds": float(rng.randint(0, 86399)),
            "altitude": alt,
            "latitude": grid(rng.uniform(-90, 90), 1 / 256),
            "longitude": grid(rng.uniform(-180, 180), 1 / 256),
            "f107a": grid(rng.uniform(65, 250), 1 / 16),
            "f107": grid(rng.uniform(65, 300), 1 / 16),
            "ap_history": history,
            "ap": ap,
        })
    return out


def main():
    inputs = cases()
    for history in (False, True):
        chosen = [c for c in inputs if c["ap_history"] == history]
        dates = [np.datetime64("2001-01-01T00:00:00") + np.timedelta64(c["day"] - 1, "D")
                 + np.timedelta64(int(c["seconds"]), "s") for c in chosen]
        result = pymsis.calculate(
            dates, [c["longitude"] for c in chosen], [c["latitude"] for c in chosen],
            [c["altitude"] for c in chosen], [c["f107"] for c in chosen],
            [c["f107a"] for c in chosen], [c["ap"] for c in chosen],
            version=0, geomagnetic_activity=-1 if history else 1)
        v = pymsis.Variable
        names = {"density": v.MASS_DENSITY, "n2": v.N2, "o2": v.O2, "o": v.O, "he": v.HE,
                 "h": v.H, "ar": v.AR, "n": v.N, "anomalous_o": v.ANOMALOUS_O,
                 "temperature": v.TEMPERATURE}
        for c, r in zip(chosen, result):
            # pymsis reports densities that are zero (O, H and N below 72.5 km) as NaN.
            c["expected"] = {k: float(np.nan_to_num(r[i], nan=0.0)) for k, i in names.items()}
    target = Path(__file__).resolve().parent / "reference.json"
    lines = ",\n".join("  " + json.dumps(c) for c in inputs)
    source = f"pymsis {pymsis.__version__}, version=0 (NRL's Fortran, single precision); SI units"
    target.write_text(f'{{"source": "{source}",\n "cases": [\n{lines}\n]}}\n',
                      encoding="utf-8", newline="\n")
    print("wrote", target, len(inputs), "cases")


if __name__ == "__main__":
    main()

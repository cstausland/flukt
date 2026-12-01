"""Writes harmonics_reference.json: gravity of the GEM-T1 8x8 field, computed independently.

    python tests/data/nesc_orbital/make_harmonics_reference.py

The potential U = mu/r sum (R/r)^n Pbar_nm(sin lat) (C cos(m lon) + S sin(m lon)) is summed
directly from fully normalized associated Legendre functions, in 40-digit arithmetic (mpmath),
and differentiated numerically. This shares nothing with Flukt's recursion.
"""

import json
from pathlib import Path

import mpmath as mp

mp.mp.dps = 40
here = Path(__file__).resolve().parent


def read_field(path):
    mu = radius = None
    coefficients = {}
    body = False
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if not parts:
            continue
        if not body:
            if parts[0] == "earth_gravity_constant":
                mu = mp.mpf(parts[1])
            elif parts[0] == "radius":
                radius = mp.mpf(parts[1])
            elif parts[0] == "end_of_head":
                body = True
            continue
        if parts[0] == "gfc":
            coefficients[(int(parts[1]), int(parts[2]))] = (mp.mpf(parts[3]), mp.mpf(parts[4]))
    return mu, radius, coefficients


def pbar(n, m, x):
    """Fully normalized associated Legendre function, without the Condon-Shortley phase."""
    p = mp.legenp(n, m, x) * (-1) ** m  # mpmath includes the phase
    norm = mp.sqrt((2 - (1 if m == 0 else 0)) * (2 * n + 1) * mp.factorial(n - m) / mp.factorial(n + m))
    return norm * p


def potential(mu, radius, coefficients, x, y, z, degree, order):
    r = mp.sqrt(x * x + y * y + z * z)
    sin_lat = z / r
    lon = mp.atan2(y, x)
    total = mp.mpf(0)
    for (n, m), (c, s) in coefficients.items():
        if n > degree or m > order:
            continue
        total += (radius / r) ** n * pbar(n, m, sin_lat) * (c * mp.cos(m * lon) + s * mp.sin(m * lon))
    return mu / r * total


def main():
    mu, radius, coefficients = read_field(here / "gem_t1_8x8.gfc")
    points = [
        [6.0e6, 2.5e6, 2.0e6],      # low orbit
        [-1.2e6, 3.0e5, 6.6e6],     # near the north pole
        [4.0e6, -5.0e6, -1.5e6],    # southern
        [3.0e7, 2.8e7, 1.0e6],      # high orbit
    ]
    cases = []
    h = mp.mpf("1e-6")
    for degree, order in [(8, 8), (4, 4), (8, 3)]:
        for p in points:
            x, y, z = (mp.mpf(v) for v in p)
            u = lambda dx, dy, dz: potential(mu, radius, coefficients, x + dx, y + dy, z + dz,
                                             degree, order)
            a = [(u(h, 0, 0) - u(-h, 0, 0)) / (2 * h),
                 (u(0, h, 0) - u(0, -h, 0)) / (2 * h),
                 (u(0, 0, h) - u(0, 0, -h)) / (2 * h)]
            cases.append({"degree": degree, "order": order, "position_fixed": p,
                          "acceleration_fixed": [float(v) for v in a]})
    out = here / "harmonics_reference.json"
    out.write_text(json.dumps({"note": "Written by make_harmonics_reference.py", "cases": cases},
                              indent=1) + "\n", encoding="utf-8")
    print("wrote", out)


if __name__ == "__main__":
    main()

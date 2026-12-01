"""Writes iau_reference.json: orientations of other bodies from SPICE.

Run from the repository root with SpiceyPy installed:

    python tests/data/frames/make_iau_reference.py

SPICE (through SpiceyPy) evaluates the IAU rotation models of NAIF's pck00011.tpc, the same
kernel Flukt's body data come from (third_party/naif). For each body and date it gives the
matrix from the J2000 frame to the body-fixed IAU frame and the body's angular velocity. Dates
are in TDB, so that no leap-second kernel is needed.
"""

import json
import sys
from pathlib import Path

import numpy as np
import spiceypy as spice

root = Path(__file__).resolve().parents[3]
spice.furnsh(str(root / "third_party" / "naif" / "pck00011.tpc"))

DATES = ["2020-03-15T06:00:00", "2027-06-01T12:00:00", "2041-11-07T21:17:33"]
BODIES = ["moon", "mars", "sun", "jupiter", "venus"]


def et_of(text):
    """TDB seconds since J2000.0 of an ISO date read as TDB."""
    from datetime import datetime
    d = datetime.fromisoformat(text)
    j2000 = datetime(2000, 1, 1, 12, 0, 0)
    return (d - j2000).total_seconds()


def main():
    cases = []
    for date in DATES:
        et = et_of(date)
        for body in BODIES:
            frame = "IAU_" + body.upper()
            r = np.array(spice.pxform("J2000", frame, et))
            x = np.array(spice.sxform("J2000", frame, et))
            dr = x[3:6, 0:3]
            # c_inertial_fixed = R^T, and [omega x] = dC/dt C^T = dR^T R (inertial components).
            w = dr.T @ r
            omega = [w[2, 1], w[0, 2], w[1, 0]]
            cases.append({"body": body, "tdb": date + " TDB", "j2000_to_fixed": r.tolist(),
                          "omega_inertial": omega})
    data = {"note": "Written by make_iau_reference.py; see the docstring there.",
            "versions": {"python": sys.version.split()[0], "spiceypy": spice.__version__,
                         "cspice": spice.tkvrsn("TOOLKIT")},
            "cases": cases}
    out = Path(__file__).with_name("iau_reference.json")
    out.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")
    print("wrote", out)


if __name__ == "__main__":
    main()

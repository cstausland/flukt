"""Writes ephemeris_reference.json: positions from JPL's DE440 for checking ERFA's ephemerides.

    python tests/data/frames/make_ephemeris_reference.py path/to/de440s.bsp

de440s.bsp is from https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/planets/ (32 MB; not
kept in the repository). SPICE (through SpiceyPy) gives each body's position relative to the
Earth or the Sun in the J2000 frame, which SPICE treats as the ICRF. Dates are in TDB.
"""

import json
import sys
from datetime import datetime
from pathlib import Path

import spiceypy as spice

DATES = ["2007-11-20T00:01:05.184", "2020-03-15T06:00:00", "2027-06-01T12:00:00"]
PAIRS = [("sun", "earth"), ("moon", "earth"), ("mars", "sun"), ("venus", "sun"),
         ("jupiter", "sun"), ("earth", "moon")]
NAMES = {"sun": "SUN", "earth": "EARTH", "moon": "MOON", "mars": "MARS BARYCENTER",
         "venus": "VENUS BARYCENTER", "jupiter": "JUPITER BARYCENTER"}


def main():
    spice.furnsh(sys.argv[1])
    j2000 = datetime(2000, 1, 1, 12, 0, 0)
    cases = []
    for date in DATES:
        et = (datetime.fromisoformat(date) - j2000).total_seconds()
        for body, center in PAIRS:
            state, _ = spice.spkezr(NAMES[body], et, "J2000", "NONE", NAMES[center])
            cases.append({"body": body, "center": center, "tdb": date + " TDB",
                          "position": [x * 1000.0 for x in state[:3]],
                          "velocity": [x * 1000.0 for x in state[3:]]})
    out = Path(__file__).with_name("ephemeris_reference.json")
    out.write_text(json.dumps({"note": "Written by make_ephemeris_reference.py from de440s.bsp",
                               "spiceypy": spice.__version__, "cases": cases}, indent=1) + "\n",
                   encoding="utf-8")
    print("wrote", out)


if __name__ == "__main__":
    main()

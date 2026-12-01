"""Writes reference.json: time scales and Earth-fixed to GCRS conversions computed with Astropy.

Run from the repository root with Astropy installed:

    python tests/data/frames/make_reference.py

Astropy converts between ITRS and GCRS with ERFA (IAU 2006/2000A, CIO based) and differentiates
the conversion numerically for velocities. Its Earth orientation data come from the IERS-B
table bundled with the astropy-iers-data package; no file is downloaded, so the result does not
depend on the day it is run. The values Astropy used are written next to each case, so that
Flukt can be given the same ones.
"""

import json
import sys
from pathlib import Path

import astropy
import astropy.units as u
import erfa
import numpy as np
from astropy.coordinates import GCRS, ITRS, CartesianDifferential, CartesianRepresentation
from astropy.time import Time
from astropy.utils import iers

import astropy_iers_data

iers.conf.auto_download = False
iers.conf.auto_max_age = None
iers.earth_orientation_table.set(iers.IERS_B.open())
table = iers.earth_orientation_table.get()

ARCSEC = np.pi / (180 * 3600)


def two_part(t):
    return [float(t.jd1), float(t.jd2)]


def time_cases():
    cases = []
    dut1 = 0.1234  # an arbitrary UT1 - UTC, set explicitly
    for text in [
        "1965-06-01T00:00:00",  # UTC with drifting rate, before 1972
        "1999-12-31T23:59:59",
        "2016-12-31T23:59:59.5",
        "2016-12-31T23:59:60.5",  # during the leap second
        "2017-01-01T00:00:00.5",
        "2027-06-01T12:00:00",
    ]:
        t = Time(text, scale="utc", precision=9)
        t.delta_ut1_utc = dut1
        cases.append(
            {
                "utc_text": text + "Z",
                "utc": two_part(t.utc),
                "tai": two_part(t.tai),
                "tt": two_part(t.tt),
                "tdb": two_part(t.tdb),  # geocentric: no location given
                "ut1": two_part(t.ut1),
                "ut1_minus_utc": dut1,
            }
        )
    # Dates given in other scales.
    reverse = []
    for text, scale in [("2027-06-01T12:00:00", "tt"), ("2027-06-01T12:00:00", "tdb"),
                        ("2027-06-01T12:00:00", "tai")]:
        t = Time(text, scale=scale, precision=9)
        reverse.append({"text": text + " " + scale.upper(), "utc": two_part(t.utc),
                        "tt": two_part(t.tt)})
    return cases, reverse


def frame_cases():
    points = [
        # A launch site at 61.3 degrees north, 15.5 degrees east, standing on the ground.
        {"name": "ground", "r": [2949378.3, 817839.2, 5571346.0], "v": [0.0, 0.0, 0.0]},
        # A low orbit moving relative to the Earth.
        {"name": "low_orbit", "r": [4.0e6, -3.5e6, 4.2e6], "v": [1500.0, 5000.0, 4000.0]},
        # A geostationary point.
        {"name": "geostationary", "r": [36514969.0, 21082000.0, 0.0], "v": [0.0, 0.0, 0.0]},
    ]
    cases = []
    for text in ["2005-06-15T03:00:00", "2016-12-31T23:59:30", "2020-03-15T06:00:00",
                 "2024-09-01T18:30:00.25"]:
        t = Time(text, scale="utc")
        xp, yp = table.pm_xy(t)  # arcsec
        dut1 = table.ut1_utc(t)  # s
        # The rate of UT1 - UTC that Astropy's linear interpolation of the table gives here, as
        # an excess length of day.
        step = 1.0 * u.s
        rate = (table.ut1_utc(t + step) - table.ut1_utc(t - step)) / (2 * step)
        lod = float(-rate.to_value(u.one) * 86400.0)
        rows = []
        for p in points:
            r = CartesianRepresentation(p["r"] * u.m)
            v = CartesianDifferential(p["v"] * u.m / u.s)
            itrs = ITRS(r.with_differentials(v), obstime=t)
            g = itrs.transform_to(GCRS(obstime=t))
            gr = g.cartesian.xyz.to_value(u.m)
            gv = g.cartesian.differentials["s"].d_xyz.to_value(u.m / u.s)
            rows.append({"name": p["name"], "itrs_position": p["r"], "itrs_velocity": p["v"],
                         "gcrs_position": gr.tolist(), "gcrs_velocity": gv.tolist()})
        cases.append({"utc_text": text + "Z", "x": float(xp.to_value(u.arcsec)),
                      "y": float(yp.to_value(u.arcsec)),
                      "ut1_minus_utc": float(dut1.to_value(u.s)), "lod": lod, "points": rows})
    return cases


def table_case():
    """A day between two rows of the IERS table, with the table as Flukt data."""
    start = 58923  # 2020-03-15
    mjd = np.arange(start - 3, start + 5, 1.0)
    times = Time(mjd, format="mjd", scale="utc")
    xp, yp = table.pm_xy(times)
    dut1 = table.ut1_utc(times)
    t = Time(start + 1.3, format="mjd", scale="utc")
    r = CartesianRepresentation([4.0e6, -3.5e6, 4.2e6] * u.m)
    g = ITRS(r, obstime=t).transform_to(GCRS(obstime=t))
    return {
        "epoch_text": Time(start, format="mjd", scale="utc").isot + "Z",
        "seconds_after_epoch": 1.3 * 86400.0,
        "mjd": mjd.tolist(),
        "x": xp.to_value(u.arcsec).tolist(),
        "y": yp.to_value(u.arcsec).tolist(),
        "ut1_minus_utc": dut1.to_value(u.s).tolist(),
        "itrs_position": [4.0e6, -3.5e6, 4.2e6],
        "gcrs_position": g.cartesian.xyz.to_value(u.m).tolist(),
    }


def erfa_cases():
    """The celestial-to-terrestrial matrix from ERFA, with celestial pole offsets."""
    out = []
    for tt, ut1, xp, yp, dx, dy in [
        ((2400000.5, 58920.25), (2400000.5, 58920.2492), 0.05, 0.31, 0.0003, -0.0002),
        ((2400000.5, 61192.5), (2400000.5, 61192.4992), -0.12, 0.42, -0.0001, 0.0004),
    ]:
        x, y, s = erfa.xys06a(*tt)
        rc2i = erfa.c2ixys(x + dx * ARCSEC, y + dy * ARCSEC, s)
        era = erfa.era00(*ut1)
        rpom = erfa.pom00(xp * ARCSEC, yp * ARCSEC, erfa.sp00(*tt))
        rc2t = erfa.c2tcio(rc2i, era, rpom)
        out.append({"tt": list(tt), "ut1": list(ut1), "x": xp, "y": yp, "dx": dx, "dy": dy,
                    "rc2t": np.asarray(rc2t).tolist()})
    return out


def main():
    times, reverse = time_cases()
    data = {
        "note": "Written by make_reference.py; see the docstring there.",
        "versions": {"python": sys.version.split()[0], "astropy": astropy.__version__,
                     "pyerfa": erfa.__version__, "astropy_iers_data": astropy_iers_data.__version__,
                     "erfa": erfa.version.version},
        "time_scales": times,
        "time_scales_reverse": reverse,
        "frames": frame_cases(),
        "frames_table": table_case(),
        "erfa_c2t": erfa_cases(),
    }
    out = Path(__file__).with_name("reference.json")
    out.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")
    print("wrote", out)


if __name__ == "__main__":
    main()

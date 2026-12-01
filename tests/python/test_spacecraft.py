"""Spacecraft physics (milestone 25), checked against independent implementations."""

import datetime
import math
import random

import numpy as np
import pytest

import flukt


def test_igrf_matches_ppigrf_from_1900_to_2030():
    """ppigrf (MIT) is an independent implementation of IGRF-14 in NumPy. It interpolates its
    coefficients linearly in elapsed days between epochs, where IGRF defines decimal years, so
    it is asked for the date at the same fraction of the interval."""
    ppigrf = pytest.importorskip("ppigrf")
    rng = random.Random(3)
    worst = 0.0
    for _ in range(200):
        year = rng.uniform(1900, 2030)
        lat, lon = rng.uniform(-89, 89), rng.uniform(-180, 180)
        h = rng.uniform(0, 1000)  # km
        epoch = min(int((year - 1900) // 5) * 5 + 1900, 2025)
        start, end = datetime.datetime(epoch, 1, 1), datetime.datetime(epoch + 5, 1, 1)
        date = start + (end - start) * ((year - epoch) / 5)
        be, bn, bu = ppigrf.igrf(lon, lat, h, date)
        b = np.array(flukt.magnetic_field("igrf", year, math.radians(lat), math.radians(lon), h * 1000)) * 1e9
        reference = np.array([bn.item(), be.item(), -bu.item()])
        worst = max(worst, np.max(np.abs(b - reference)) / np.linalg.norm(reference))
    assert worst < 1e-8


# Satellite 00005 (Vanguard 1, near the Earth) and 28129 (a GPS satellite, SDP4) of Vallado's
# verification cases, each with a run that starts a day after its TLE's epoch.
TLES = [
    ("2000-06-28T12:00:00Z",
     "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753",
     "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667"),
    ("2006-06-25T06:00:00Z",
     "1 28129U 03058A   06175.57071136 -.00000104  00000-0  10000-3 0   459",
     "2 28129  54.7298 324.8098 0048506 266.2640  93.1663  2.00562768 18443"),
]


@pytest.mark.parametrize("epoch, line1, line2", TLES)
def test_sgp4_model_matches_python_sgp4_and_skyfield(epoch, line1, line2):
    """python-sgp4 (Brandon Rhodes' translation of Vallado's code) propagates the TLE, and
    Skyfield turns its TEME states into the ITRS with the same UT1 and polar motion; Flukt
    integrates in the Earth-fixed frame, so its sgp4 model's outputs are in the ITRS. The
    length of day is left at zero here, as Skyfield's Earth turns at the rate of the sidereal
    time alone."""
    api = pytest.importorskip("sgp4.api")
    sgp4lib = pytest.importorskip("skyfield.sgp4lib")
    if not flukt.has_erfa:
        pytest.skip("needs ERFA for the full Earth orientation")
    dut1, xp, yp = 0.31, 0.12, 0.35  # s, arcseconds
    sim = flukt.Simulation.from_dict({
        "format_version": 1,
        "run": {"central_body": "earth", "integration_frame": "earth_fixed", "epoch": epoch,
                "earth_orientation": {"mode": "full",
                                      "data": {"ut1_minus_utc": dut1, "x": xp, "y": yp}}},
        "setup": {
            "vehicle": {"mass": 100},
            "initial_state": {"tle": [line1, line2]},
            "models": {"gravity": {"type": "point_mass"},
                       "target": {"type": "sgp4", "tle": [line1, line2]}},
            "stop": "time >= 86400",
            "record": {"track": {"variables": ["time", "target.position", "target.velocity"],
                                 "every": 900}},
        },
    })
    sim.run()
    rec = sim.results("track")
    t = np.array(rec["time"])
    satrec = api.Satrec.twoline2rv(line1, line2)
    start = datetime.datetime.fromisoformat(epoch.replace("Z", "+00:00"))
    jd0, fr0 = api.jday(start.year, start.month, start.day, start.hour, start.minute, start.second)
    arcsec = math.pi / (180 * 3600)
    worst_r = worst_v = 0.0
    for i, ti in enumerate(t):
        error, r, v = satrec.sgp4(jd0, fr0 + ti / 86400)
        assert error == 0
        r_itrs, v_itrs = sgp4lib.TEME_to_ITRF(jd0, np.array(r), np.array(v) * 86400, xp * arcsec,
                                              yp * arcsec, fr0 + (ti + dut1) / 86400)
        mine_r = np.array([rec[f"target.position.{c}"][i] for c in "xyz"])
        mine_v = np.array([rec[f"target.velocity.{c}"][i] for c in "xyz"])
        worst_r = max(worst_r, np.linalg.norm(mine_r - r_itrs * 1000))
        worst_v = max(worst_v, np.linalg.norm(mine_v - v_itrs * 1000 / 86400))
    assert len(t) == 97
    assert worst_r < 1e-3
    assert worst_v < 1e-6

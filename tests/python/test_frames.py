"""Milestone 9: time scales and Earth orientation through the Python module."""

import numpy as np
import pytest

import flukt

pytestmark = pytest.mark.skipif(not flukt.has_erfa, reason="built without ERFA")


def satellite(orientation, frame="earth_inertial", epoch="2020-03-15T06:00:00Z"):
    return {
        "format_version": 1,
        "run": {"central_body": "earth", "epoch": epoch, "integration_frame": frame,
                "earth_orientation": orientation},
        "setup": {
            "models": {"gravity": {"type": "j2"}},
            "vehicle": {"mass": 100},
            "initial_state": {
                "position": {"geodetic": {"latitude": 0.3, "longitude": 1.1, "altitude": 400000}},
                "velocity": {"ned": [4000, 6550, 0]},
            },
            "integrator": {"rtol": 1e-12, "atol": 1e-6},
        },
    }


def test_dates_in_every_time_scale():
    sim = flukt.Simulation.from_dict(satellite("frozen", epoch="2027-06-01T12:00:00 TT"))
    assert sim.get("time.mjd_tt") == pytest.approx(61557.5, abs=1e-9)
    assert sim.get("time.mjd_tai") == pytest.approx(61557.5 - 32.184 / 86400, abs=1e-9)
    # 37 leap seconds since 2017.
    assert sim.get("time.mjd_utc") == pytest.approx(61557.5 - (32.184 + 37) / 86400, abs=1e-9)
    sim.advance_to(3600.0)
    assert sim.get("time.mjd_tt") == pytest.approx(61557.5 + 1 / 24, abs=1e-9)


def test_inertial_and_fixed_frames_agree():
    data = {"ut1_minus_utc": -0.2, "lod": 0.0012, "x": 0.15, "y": 0.4}
    a = flukt.Simulation.from_dict(satellite({"mode": "full", "data": data}))
    b = flukt.Simulation.from_dict(satellite({"mode": "full", "data": data}, "earth_fixed"))
    a.advance_to(5400.0)
    b.advance_to(5400.0)
    assert np.linalg.norm(np.subtract(a.get("geo.position_fixed"),
                                      b.get("geo.position_fixed"))) < 1e-3
    assert np.linalg.norm(np.subtract(a.get("inertial.velocity"),
                                      b.get("inertial.velocity"))) < 1e-6


def test_earth_fixed_to_gcrs_matches_astropy():
    astropy = pytest.importorskip("astropy")
    import astropy.units as u
    from astropy.coordinates import GCRS, ITRS, CartesianRepresentation
    from astropy.time import Time
    from astropy.utils import iers

    del astropy
    iers.conf.auto_download = False
    iers.conf.auto_max_age = None
    with iers.earth_orientation_table.set(iers.IERS_B.open()):
        table = iers.earth_orientation_table.get()
        epoch = Time("2020-03-15T06:00:00", scale="utc")
        xp, yp = table.pm_xy(epoch)
        step = 1.0 * u.s
        rate = (table.ut1_utc(epoch + step) - table.ut1_utc(epoch - step)) / (2 * step)
        data = {"ut1_minus_utc": float(table.ut1_utc(epoch).to_value(u.s)),
                "lod": float(-rate.to_value(u.one) * 86400), "x": float(xp.to_value(u.arcsec)),
                "y": float(yp.to_value(u.arcsec))}
        sim = flukt.Simulation.from_dict(satellite({"mode": "full", "data": data}))
        for t in [0.0, 600.0]:
            sim.advance_to(t)
            when = epoch + t * u.s
            itrs = ITRS(CartesianRepresentation(sim.get("geo.position_fixed") * u.m),
                        obstime=when)
            gcrs = itrs.transform_to(GCRS(obstime=when)).cartesian.xyz.to_value(u.m)
            # The data change a little over 600 s in Astropy's table, not in the constants.
            assert np.linalg.norm(gcrs - sim.get("inertial.position")) < 0.01


def test_orientation_settings_are_checked():
    with pytest.raises(flukt.ConfigError, match="needs an epoch"):
        config = satellite("full")
        del config["run"]["epoch"]
        flukt.Simulation.from_dict(config)
    with pytest.raises(flukt.ConfigError, match="run.earth_orientation.data.x"):
        flukt.Simulation.from_dict(satellite({"data": {"x": [0.1]}}))

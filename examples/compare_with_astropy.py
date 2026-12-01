"""Runs examples/earth_orientation.jsonc and checks its frames and dates against Astropy.

Flukt records each position twice: in the GCRS (inertial.position) and in the Earth-fixed ITRS
(geo.position_fixed). Astropy converts the Earth-fixed positions to the GCRS independently, with
the same IERS data, and the two must agree.

Two differences in method remain, both small:
- Astropy leaves out the celestial pole offsets dX and dY, which correct the IAU 2006/2000A
  model by about 0.4 milliarcseconds here. The comparison is therefore made twice: as the
  example is written, and with the offsets left out as Astropy does.
- Astropy interpolates the daily data linearly, Flukt smoothly. That makes millimetres.

    python examples/compare_with_astropy.py

Needs the flukt module, NumPy and Astropy.
"""

import sys
from pathlib import Path

import numpy as np

import flukt

here = Path(__file__).resolve().parent
config = flukt.load_jsonc(str(here / "earth_orientation.jsonc"))


def run(cfg):
    sim = flukt.Simulation.from_dict(cfg, base_dir=str(here))
    sim.run()
    return sim.results("orbit")


r = run(config)
print(f"{len(r['time'])} samples over {r['time'][-1] / 3600:.1f} h; periapsis "
      f"{r['orbit.periapsis_altitude'].min() / 1000:.0f} km, inclination "
      f"{np.degrees(r['orbit.inclination'][-1]):.2f} degrees")

try:
    import astropy.units as u
    from astropy.coordinates import GCRS, ITRS, CartesianRepresentation
    from astropy.time import Time
    from astropy.utils import iers
except ImportError:
    print("Astropy is not installed; install it to compare (pip install astropy).")
    sys.exit(0)

# Without the pole offsets, as Astropy computes the orientation.
data = config["run"]["earth_orientation"]["data"]
without_offsets = run({**config, "run": {**config["run"], "earth_orientation": {
    "mode": "full", "data": {k: v for k, v in data.items() if k not in ("dx", "dy")}}}})

# The IERS data bundled with Astropy, without downloading anything.
iers.conf.auto_download = False
iers.conf.auto_max_age = None
with iers.earth_orientation_table.set(iers.IERS_B.open()):
    # Simulation time is SI seconds from the epoch; Astropy adds them the same way.
    t = Time("2024-09-01T18:30:00", scale="utc") + r["time"] * u.s
    fixed = np.vstack([r[f"geo.position_fixed.{c}"] for c in "xyz"])
    gcrs = ITRS(CartesianRepresentation(fixed * u.m), obstime=t).transform_to(GCRS(obstime=t))
    gcrs = gcrs.cartesian.xyz.to_value(u.m)
    for label, result in [("with the pole offsets", r), ("without them, as Astropy", without_offsets)]:
        inertial = np.vstack([result[f"inertial.position.{c}"] for c in "xyz"])
        difference = np.linalg.norm(gcrs - inertial, axis=0).max()
        print(f"GCRS positions {label}: largest difference from Astropy "
              f"{difference * 1000:.1f} mm")
    for scale in ["utc", "tt"]:
        dates = np.abs(getattr(t, scale).mjd - r[f"time.mjd_{scale}"]).max() * 86400e6
        print(f"{scale.upper()} dates: largest difference from Astropy {dates:.2f} microseconds")

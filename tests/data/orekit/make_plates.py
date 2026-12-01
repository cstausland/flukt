"""Writes orekit_plates.json: the push of sunlight and of the Earth's albedo and infrared
(Knocke's model) on flat plates, as Orekit computes them, for tests/validation/test_orekit.cpp.

    python tests/data/orekit/make_plates.py path/to/orekit-data.zip

The epoch is that of orekit_reference.json, whose Earth orientation data Flukt is given. Orekit
models the plates as FixedPanel objects of a BoxAndSolarArraySpacecraft, with the absorbed and
specularly reflected fractions (the rest reflected diffusely), and gives the spacecraft the
attitude of the GCRF; the accelerations are in the GCRF. Its sunlight has a pressure of
4.56e-6 N/m^2 at its reference distance of 149597870000 m.

Knocke's model integrates the Earth's albedo and infrared over the visible cap of a sphere of
the WGS-84 equatorial radius at the angular resolution given. Orekit adds up the light of all
the cap's elements into one flux and applies the spacecraft's model to it once, as if it all
came from one direction; for plates, which take light differently from each direction, that is
not the force, so the comparison is of the flux itself, through an isotropic body (whose force
is linear in the flux): the pressure vector, N/m^2. Orekit takes each element's latitude in
the frame of the state, so the state is given in the CIRF, whose pole is the Earth's, and the
flux turned into the GCRF.
"""

import importlib.metadata
import json
import math
import os
import sys
from pathlib import Path

import jdk4py

os.environ["JAVA_HOME"] = str(jdk4py.JAVA_HOME)
import orekit_jpype  # noqa: E402

orekit_jpype.initVM()
from orekit_jpype.pyhelpers import setup_orekit_data  # noqa: E402

setup_orekit_data(filenames=sys.argv[1], from_pip_library=False)

from java.util import ArrayList  # noqa: E402
from org.hipparchus.geometry.euclidean.threed import Vector3D  # noqa: E402
from org.orekit.bodies import CelestialBodyFactory, OneAxisEllipsoid  # noqa: E402
from org.orekit.forces import BoxAndSolarArraySpacecraft, FixedPanel  # noqa: E402
from org.orekit.forces.radiation import (IsotropicRadiationSingleCoefficient,  # noqa: E402
                                         KnockeRediffusedForceModel, SolarRadiationPressure)
from org.orekit.frames import FramesFactory  # noqa: E402
from org.orekit.orbits import CartesianOrbit  # noqa: E402
from org.orekit.propagation import SpacecraftState  # noqa: E402
from org.orekit.time import AbsoluteDate, TimeScalesFactory  # noqa: E402
from org.orekit.utils import Constants, IERSConventions, PVCoordinates  # noqa: E402

here = Path(__file__).resolve().parent
utc = TimeScalesFactory.getUTC()
gcrf = FramesFactory.getGCRF()
itrf = FramesFactory.getITRF(IERSConventions.IERS_2010, True)
EPOCH = (2024, 9, 1, 18, 30, 0.0)
epoch = AbsoluteDate(*EPOCH, utc)
sun = CelestialBodyFactory.getSun()
earth = OneAxisEllipsoid(Constants.WGS84_EARTH_EQUATORIAL_RADIUS, Constants.WGS84_EARTH_FLATTENING, itrf)
MASS = 100.0

# The plates: area, outward normal, specular and diffuse fractions.
PLATES = [
    {"area": 2.0, "normal": [1.0, 0.0, 0.0], "specular": 0.3, "diffuse": 0.1},
    {"area": 1.5, "normal": [0.0, -1.0, 0.0], "specular": 0.1, "diffuse": 0.4},
    {"area": 1.0, "normal": [0.0, 0.6, -0.8], "specular": 0.5, "diffuse": 0.2},
    {"area": 3.0, "normal": [-0.48, 0.6, 0.64], "specular": 0.0, "diffuse": 0.6},
]

panels = ArrayList()
for p in PLATES:
    n = Vector3D(*p["normal"]).normalize()
    panels.add(FixedPanel(n, p["area"], False, 0.0, 0.0, 1.0 - p["specular"] - p["diffuse"], p["specular"]))
spacecraft = BoxAndSolarArraySpacecraft(panels)

srp = SolarRadiationPressure(sun, earth, spacecraft)
RESOLUTION = 0.002
# One square metre, absorbing all, of unit mass: its acceleration is the pressure vector.
sphere = IsotropicRadiationSingleCoefficient(1.0, 1.0)
knocke = KnockeRediffusedForceModel(sun, sphere, Constants.WGS84_EARTH_EQUATORIAL_RADIUS, RESOLUTION)
cirf = FramesFactory.getCIRF(IERSConventions.IERS_2010, True)
to_gcrf = cirf.getTransformTo(gcrf, epoch)

sun_gcrf = sun.getPVCoordinates(epoch, gcrf).getPosition()
u = sun_gcrf.normalize()
# Directions across the Sun's, for points around the sunlit side.
a = Vector3D.crossProduct(u, Vector3D.PLUS_K).normalize()
b = Vector3D.crossProduct(u, a)

cases = []
for i, (k_sun, k_a, k_b, height) in enumerate([(1.0, 0.0, 0.0, 500e3), (0.6, 0.8, 0.0, 700e3),
                                               (0.3, -0.5, 0.81, 400e3), (0.05, 0.6, -0.8, 1200e3)]):
    d = Vector3D(k_sun, u, k_a, a).add(Vector3D(k_b, b)).normalize()
    r = d.scalarMultiply(Constants.WGS84_EARTH_EQUATORIAL_RADIUS + height)
    v = Vector3D.crossProduct(d, Vector3D.PLUS_K).normalize().scalarMultiply(7500.0)
    orbit = CartesianOrbit(PVCoordinates(r, v), gcrf, epoch, Constants.EIGEN5C_EARTH_MU)
    state = SpacecraftState(orbit, MASS)
    a_srp = srp.acceleration(state, srp.getParameters())
    in_cirf = CartesianOrbit(gcrf.getTransformTo(cirf, epoch).transformPVCoordinates(PVCoordinates(r, v)),
                             cirf, epoch, Constants.EIGEN5C_EARTH_MU)
    flux = to_gcrf.transformVector(knocke.acceleration(SpacecraftState(in_cirf, 1.0), knocke.getParameters()))
    cases.append({
        "position": [r.getX(), r.getY(), r.getZ()],
        "velocity": [v.getX(), v.getY(), v.getZ()],
        "sunlight": [a_srp.getX(), a_srp.getY(), a_srp.getZ()],
        "earth_flux": [flux.getX(), flux.getY(), flux.getZ()],
    })

# Knocke's albedo and emissivity at some latitudes, on the epoch and half a year later.
functions = []
for days in (0.0, 182.0):
    date = epoch.shiftedBy(days * 86400.0)
    for lat in (-1.2, -0.4, 0.0, 0.5, 1.3):
        functions.append({"days": days, "latitude": lat,
                          "albedo": knocke.computeAlbedo(date, lat),
                          "emissivity": knocke.computeEmissivity(date, lat)})

out = {
    "source": f"Orekit {importlib.metadata.version('orekit-jpype')} (orekit-jpype), Orekit's data archive",
    "epoch": "2024-09-01T18:30:00Z",
    "mass": MASS,
    "solar_flux": 4.56e-6 * 299792458.0,
    "reference_distance": 149597870000.0,
    "resolution": RESOLUTION,
    "plates": PLATES,
    "cases": cases,
    "knocke_functions": functions,
}
(here / "orekit_plates.json").write_text(json.dumps(out, indent=1) + "\n", newline="\n")
print("wrote", here / "orekit_plates.json")
for c in cases:
    print(c["sunlight"], c["earth_flux"])

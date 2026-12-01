"""Writes orekit_reference.json (and eigen6s_20x20.gfc): orbits propagated by Orekit, for Flukt to match.

    python tests/data/orekit/make_reference.py path/to/orekit-data.zip

Needs orekit-jpype and a Java runtime (jdk4py). orekit-data.zip is Orekit's data archive
(https://gitlab.orekit.org/orekit/orekit-data); it has the EIGEN-6S gravity field, JPL's DE440
ephemerides and the IERS Earth orientation data (finals2000A). Everything Orekit is given is
written next to its results, so that Flukt can be given exactly the same:

- the gravity field to degree and order 20 as Orekit evaluates it at the epoch (EIGEN-6S has
  time-variable terms; their values at the epoch are written as a static ICGEM file);
- the Earth orientation data around the epoch, as a table;
- the gravitational parameters of the bodies (from DE440).

Each case is propagated with Dormand-Prince 8(5,3) at tight tolerances, in the GCRF, or in a
frame centred on the Moon or the Sun with the axes of the ICRF. Orekit stops at the edges of the
Earth's shadow, but its orbit through the shadow still depends on the step: with steps of up to
300 s it is 1.9 m from its orbit with 3 s steps after a day in low orbit, with 10 s steps 1 mm.
The low orbit through the shadow is therefore propagated with steps of at most 3 s.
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

from org.hipparchus.geometry.euclidean.threed import Vector3D  # noqa: E402
from org.hipparchus.ode.nonstiff import DormandPrince853Integrator  # noqa: E402
from org.orekit.bodies import CelestialBodyFactory, OneAxisEllipsoid  # noqa: E402
from org.orekit.forces.drag import DragForce, IsotropicDrag  # noqa: E402
from org.orekit.forces.gravity import OceanTides, SolidTides  # noqa: E402
from org.orekit.forces.gravity.potential import TideSystem  # noqa: E402
from org.orekit.forces.gravity import (HolmesFeatherstoneAttractionModel,  # noqa: E402
                                       NewtonianAttraction, ThirdBodyAttraction)
from org.orekit.forces.gravity.potential import GravityFieldFactory  # noqa: E402
from org.orekit.forces.radiation import (IsotropicRadiationSingleCoefficient,  # noqa: E402
                                         SolarRadiationPressure)
from jpype import JArray, JDouble, JImplements, JOverride  # noqa: E402
from org.orekit.models.earth.atmosphere import NRLMSISE00  # noqa: E402
from org.orekit.frames import (FieldKinematicTransform, FieldStaticTransform,  # noqa: E402
                               FieldTransform, Frame, FramesFactory, KinematicTransform,
                               StaticTransform, Transform)
from org.orekit.orbits import CartesianOrbit, OrbitType  # noqa: E402
from org.orekit.propagation import SpacecraftState  # noqa: E402
from org.orekit.propagation.numerical import NumericalPropagator  # noqa: E402
from org.orekit.time import AbsoluteDate, TimeScalesFactory  # noqa: E402
from org.orekit.time import FieldAbsoluteDate  # noqa: E402
from org.orekit.utils import Constants, IERSConventions, PVCoordinates  # noqa: E402

here = Path(__file__).resolve().parent
ARCSEC = math.pi / (180 * 3600)
utc = TimeScalesFactory.getUTC()
gcrf = FramesFactory.getGCRF()
itrf = FramesFactory.getITRF(IERSConventions.IERS_2010, True)
EPOCH = (2024, 9, 1, 18, 30, 0.0)
epoch = AbsoluteDate(*EPOCH, utc)
sun = CelestialBodyFactory.getSun()
moon = CelestialBodyFactory.getMoon()
earth_body = CelestialBodyFactory.getEarth()


@JImplements("org.orekit.frames.TransformProvider")
class CentredOn:
    """A frame centred on a body, with the axes of the ICRF (Orekit's own body-centred
    "inertially oriented" frame of the Moon turns with the IAU pole of date). JPype cannot call
    the interface's default methods, so all are written out."""

    def __init__(self, body):
        self.body = body

    def _pv(self, date):
        return self.body.getPVCoordinates(date, FramesFactory.getICRF()).negate()

    @JOverride
    def getTransform(self, date):
        if isinstance(date, FieldAbsoluteDate):
            return FieldTransform(date, self._pv(date))
        return Transform(date, self._pv(date))

    @JOverride
    def getKinematicTransform(self, date):
        if isinstance(date, FieldAbsoluteDate):
            return FieldKinematicTransform.of(date, self._pv(date))
        return KinematicTransform.of(date, self._pv(date))

    @JOverride
    def getStaticTransform(self, date):
        if isinstance(date, FieldAbsoluteDate):
            return FieldStaticTransform.of(date, self._pv(date).getPosition())
        return StaticTransform.of(date, self._pv(date).getPosition())


def field_file(degree):
    """The field as Orekit evaluates it at the epoch, as a static ICGEM file."""
    provider = GravityFieldFactory.getNormalizedProvider(degree, degree)
    harmonics = provider.onDate(epoch)
    lines = ["Coefficients of EIGEN-6S to degree and order %d as Orekit evaluates them at" % degree,
             "%04d-%02d-%02dT%02d:%02d:%02gZ (static and time-variable terms together)." % EPOCH,
             "Written by tests/data/orekit/make_reference.py.", "",
             "product_type              gravity_field",
             "modelname                 EIGEN-6S_at_epoch",
             "earth_gravity_constant    %r" % provider.getMu(),
             "radius                    %r" % provider.getAe(),
             "max_degree                %d" % degree,
             "norm                      fully_normalized", "",
             "end_of_head ============================================================"]
    for n in range(degree + 1):
        for m in range(n + 1):
            c = harmonics.getNormalizedCnm(n, m)
            s = harmonics.getNormalizedSnm(n, m)
            lines.append("gfc %3d %3d %24.16e %24.16e" % (n, m, c, s))
    (here / ("eigen6s_%dx%d.gfc" % (degree, degree))).write_text("\n".join(lines) + "\n",
                                                                  encoding="utf-8", newline="\n")
    return provider


def fes_extract(degree):
    """The coefficients of FES2004 (IERS file fes2004_Cnm-Snm.dat in Orekit's archive) up to a
    degree, in the file's own format."""
    import zipfile
    with zipfile.ZipFile(sys.argv[1]) as z:
        name = next(n for n in z.namelist() if n.endswith("fes2004_Cnm-Snm.dat"))
        lines = z.read(name).decode("ascii").splitlines()
    out = lines[:4]
    for line in lines[4:]:
        f = line.split()
        if len(f) >= 8 and int(f[2]) <= degree:
            out.append(line)
    text = "\n".join(out) + "\n"
    (here / f"fes2004_{degree}x{degree}.dat").write_text(text, encoding="ascii", newline="\n")


def eop_table():
    """The Earth orientation data around the epoch, as Flukt's table."""
    history = FramesFactory.getEOPHistory(IERSConventions.IERS_2010, True)
    rows = {"mjd": [], "ut1_minus_utc": [], "lod": [], "x": [], "y": [], "dx": [], "dy": []}
    for entry in history.getEntries():
        mjd = entry.getMjd()
        if 60549 <= mjd <= 60562:
            rows["mjd"].append(int(mjd))
            rows["ut1_minus_utc"].append(entry.getUT1MinusUTC())
            rows["lod"].append(entry.getLOD())
            rows["x"].append(entry.getX() / ARCSEC)
            rows["y"].append(entry.getY() / ARCSEC)
            rows["dx"].append(entry.getDx() / ARCSEC)
            rows["dy"].append(entry.getDy() / ARCSEC)
    return rows


@JImplements("org.orekit.models.earth.atmosphere.NRLMSISE00InputParameters")
class ConstantActivity:
    """Solar and geomagnetic activity that does not change: F10.7 of the day before, its 81-day
    mean, and the daily Ap (all seven values of Ap, of which NRLMSISE-00 uses the first)."""

    def __init__(self, f107, f107a, ap):
        self.f107, self.f107a, self.ap = f107, f107a, ap

    @JOverride
    def getMinDate(self):
        return AbsoluteDate.PAST_INFINITY

    @JOverride
    def getMaxDate(self):
        return AbsoluteDate.FUTURE_INFINITY

    @JOverride
    def getDailyFlux(self, date):
        return self.f107

    @JOverride
    def getAverageFlux(self, date):
        return self.f107a

    @JOverride
    def getAp(self, date):
        return JArray(JDouble)([self.ap] * 7)


def to_axes(frame, target, date, vector):
    """A vector of `frame` in the axes of `target` (rotation only)."""
    w = frame.getTransformTo(target, date).transformVector(vector)
    return [w.getX(), w.getY(), w.getZ()]


def propagate(frame, mu, r, v, forces, duration, step, max_step=300.0, tolerance=1e-5):
    """Positions (and velocities) every `step` seconds. The states are given and returned with
    the axes of the ICRF (GCRF), centred on the frame's origin; the propagation is in `frame`.
    `tolerance` is on the position, m."""
    r = to_axes(gcrf, frame, epoch, Vector3D(*r))
    v = to_axes(gcrf, frame, epoch, Vector3D(*v))
    orbit = CartesianOrbit(PVCoordinates(Vector3D(*r), Vector3D(*v)), frame, epoch, mu)
    tolerances = NumericalPropagator.tolerances(tolerance, orbit, OrbitType.CARTESIAN)
    integrator = DormandPrince853Integrator(1e-6, max_step, tolerances[0], tolerances[1])
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, 100.0))
    propagator.setMu(mu)
    for f in forces:
        propagator.addForceModel(f)
    out = []
    t = 0.0
    while t <= duration + 1e-9:
        date = epoch.shiftedBy(t)
        pv = propagator.propagate(date).getPVCoordinates(frame)
        out.append({"t": t, "position": to_axes(frame, gcrf, date, pv.getPosition()),
                    "velocity": to_axes(frame, gcrf, date, pv.getVelocity())})
        t += step
    return out


def main():
    provider = field_file(20)
    earth_mu = provider.getMu()
    ellipsoid = OneAxisEllipsoid(Constants.WGS84_EARTH_EQUATORIAL_RADIUS,
                                 Constants.WGS84_EARTH_FLATTENING, itrf)
    # A slightly eccentric orbit at 500 km, inclined 51.6 degrees.
    r0 = 6878137.0
    v0 = 1.001 * math.sqrt(earth_mu / r0)
    i = math.radians(51.6)
    leo_r, leo_v = [r0, 0.0, 0.0], [0.0, v0 * math.cos(i), v0 * math.sin(i)]
    geo_r, geo_v = [42164e3 * 0.6, 42164e3 * 0.8, 0.0], [-3074.7 * 0.8, 3074.7 * 0.6, 50.0]
    srp = SolarRadiationPressure(sun, ellipsoid, IsotropicRadiationSingleCoefficient(2.0, 1.5))
    cases = []

    cases.append({"name": "leo_eigen6s_20x20", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v,
                                          [HolmesFeatherstoneAttractionModel(itrf, provider)],
                                          86400.0, 1800.0)})
    forces = [NewtonianAttraction(earth_mu), ThirdBodyAttraction(sun), ThirdBodyAttraction(moon), srp]
    cases.append({"name": "leo_sun_moon_srp", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "area": 2.0, "cr": 1.5, "mass": 100.0,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0,
                                          max_step=3.0, tolerance=1e-9)})
    # The parts of the case above, separately: third bodies only, and radiation pressure without
    # a shadow (a central body one metre across casts none).
    forces = [NewtonianAttraction(earth_mu), ThirdBodyAttraction(sun), ThirdBodyAttraction(moon)]
    cases.append({"name": "leo_sun_moon", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0)})
    tiny = OneAxisEllipsoid(1.0, 0.0, itrf)
    srp_lit = SolarRadiationPressure(sun, tiny, IsotropicRadiationSingleCoefficient(2.0, 1.5))
    forces = [NewtonianAttraction(earth_mu), srp_lit]
    cases.append({"name": "leo_srp_no_shadow", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "area": 2.0, "cr": 1.5, "mass": 100.0,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0)})
    forces = [NewtonianAttraction(earth_mu), ThirdBodyAttraction(sun), ThirdBodyAttraction(moon), srp]
    cases.append({"name": "geo_sun_moon_srp", "duration": 3 * 86400.0, "step": 7200.0,
                  "frame": "gcrf", "position": geo_r, "velocity": geo_v, "mu": earth_mu,
                  "area": 2.0, "cr": 1.5, "mass": 100.0,
                  "trajectory": propagate(gcrf, earth_mu, geo_r, geo_v, forces, 3 * 86400.0, 7200.0)})

    # Drag in NRLMSISE-00, with the air turning with the Earth.
    activity = {"f107": 160.0, "f107a": 140.0, "ap": 15.0}
    msis = NRLMSISE00(ConstantActivity(activity["f107"], activity["f107a"], activity["ap"]), sun,
                      ellipsoid)
    forces = [NewtonianAttraction(earth_mu), DragForce(msis, IsotropicDrag(2.0, 2.2))]
    cases.append({"name": "leo_drag_nrlmsise00", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "area": 2.0, "cd": 2.2, "mass": 100.0, "activity": activity,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0)})

    # Tides of the Earth (IERS Conventions 2010), computed exactly at each step (no cached and
    # interpolated fields), without the pole tides: Orekit's mean pole is the one of the 2010
    # conventions, Flukt's the secular pole of their 2018 update.
    ut1 = TimeScalesFactory.getUT1(IERSConventions.IERS_2010, True)
    ae = provider.getAe()
    forces = [NewtonianAttraction(earth_mu),
              SolidTides(itrf, ae, earth_mu, TideSystem.TIDE_FREE, False, 600.0, 0,
                         IERSConventions.IERS_2010, ut1, sun, moon)]
    cases.append({"name": "leo_solid_tides", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "radius": ae,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0)})
    forces = [NewtonianAttraction(earth_mu),
              OceanTides(itrf, ae, earth_mu, False, 600.0, 0, 20, 20,
                         IERSConventions.IERS_2010, ut1)]
    cases.append({"name": "leo_ocean_tides", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "radius": ae, "degree": 20,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0)})
    # Both, with a zero-tide field and the pole tides (Orekit's mean pole of 2010).
    forces = [NewtonianAttraction(earth_mu),
              SolidTides(itrf, ae, earth_mu, TideSystem.ZERO_TIDE, True, 600.0, 0,
                         IERSConventions.IERS_2010, ut1, sun, moon),
              OceanTides(itrf, ae, earth_mu, True, 600.0, 0, 20, 20,
                         IERSConventions.IERS_2010, ut1)]
    cases.append({"name": "leo_tides_with_pole_tides", "duration": 86400.0, "step": 1800.0,
                  "frame": "gcrf", "position": leo_r, "velocity": leo_v, "mu": earth_mu,
                  "radius": ae, "degree": 20,
                  "trajectory": propagate(gcrf, earth_mu, leo_r, leo_v, forces, 86400.0, 1800.0)})
    fes_extract(20)

    # Around the Moon, in a Moon-centred frame with the axes of the ICRF.
    moon_frame = Frame(FramesFactory.getICRF(), CentredOn(moon), "Moon ICRF", True)
    moon_r, moon_v = [1.6e6, 0.9e6, 0.4e6], [-600.0, 1100.0, 900.0]
    forces = [NewtonianAttraction(moon.getGM()), ThirdBodyAttraction(earth_body),
              ThirdBodyAttraction(sun)]
    cases.append({"name": "moon_orbit_earth_sun", "duration": 86400.0, "step": 1800.0,
                  "frame": "moon_icrf", "position": moon_r, "velocity": moon_v,
                  "mu": moon.getGM(), "mu_earth": earth_body.getGM(), "mu_sun": sun.getGM(),
                  "trajectory": propagate(moon_frame, moon.getGM(), moon_r, moon_v, forces,
                                          86400.0, 1800.0)})

    # Around the Sun, with the planets.
    sun_frame = sun.getInertiallyOrientedFrame()
    au = Constants.IAU_2012_ASTRONOMICAL_UNIT
    # Near the Earth's orbit, moving away from it.
    earth_pv = earth_body.getPVCoordinates(epoch, sun_frame)
    cruise_r = to_axes(sun_frame, gcrf, epoch, earth_pv.getPosition().scalarMultiply(1.05))
    cruise_v = to_axes(sun_frame, gcrf, epoch, earth_pv.getVelocity().scalarMultiply(1.02))
    planets = {"earth": earth_body, "venus": CelestialBodyFactory.getVenus(),
               "mars": CelestialBodyFactory.getMars(), "jupiter": CelestialBodyFactory.getJupiter()}
    forces = [NewtonianAttraction(sun.getGM())] + [ThirdBodyAttraction(b) for b in planets.values()]
    cases.append({"name": "cruise_planets", "duration": 30 * 86400.0, "step": 86400.0,
                  "frame": "sun_icrf", "position": cruise_r, "velocity": cruise_v,
                  "mu": sun.getGM(), "planet_mu": {k: b.getGM() for k, b in planets.items()},
                  "trajectory": propagate(sun_frame, sun.getGM(), cruise_r, cruise_v, forces,
                                          30 * 86400.0, 86400.0)})

    data = {"note": "Written by make_reference.py; see the docstring there.",
            "versions": {"orekit-jpype": importlib.metadata.version("orekit-jpype"),
                         "python": sys.version.split()[0]},
            "epoch": "%04d-%02d-%02dT%02d:%02d:%02gZ" % EPOCH,
            "earth_orientation": eop_table(),
            "cases": cases}
    (here / "orekit_reference.json").write_text(json.dumps(data, indent=1) + "\n",
                                                encoding="utf-8", newline="\n")
    print("wrote", here / "orekit_reference.json")


if __name__ == "__main__":
    main()

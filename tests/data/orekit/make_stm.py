"""Writes orekit_stm.json: state transition matrices that Orekit computed, for Flukt's to match.

    python tests/data/orekit/make_stm.py path/to/orekit-data.zip

Orekit integrates the variational equations of the motion with its own partial derivatives of
the forces (automatic differentiation through its "field" models), where Flukt differentiates
numerically. Two of the cases of make_reference.py, with the same set-up, over six hours:

- low orbit in the EIGEN-6S field to degree and order 20: the state transition matrix;
- low orbit with drag in NRLMSISE-00: the state transition matrix, and the sensitivity of the
  state to the drag coefficient.

The matrices are for Cartesian positions and velocities in the GCRF.
"""

import importlib.metadata
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_reference as ref  # noqa: E402  (starts Orekit with the archive given)

from org.hipparchus.geometry.euclidean.threed import Vector3D  # noqa: E402
from org.hipparchus.ode.nonstiff import DormandPrince853Integrator  # noqa: E402
from org.orekit.bodies import OneAxisEllipsoid  # noqa: E402
from org.orekit.forces.drag import DragForce, DragSensitive, IsotropicDrag  # noqa: E402
from org.orekit.forces.gravity import (HolmesFeatherstoneAttractionModel,  # noqa: E402
                                       NewtonianAttraction)
from org.orekit.models.earth.atmosphere import NRLMSISE00  # noqa: E402
from org.orekit.orbits import CartesianOrbit, OrbitType  # noqa: E402
from org.orekit.propagation import SpacecraftState  # noqa: E402
from org.orekit.propagation.numerical import NumericalPropagator  # noqa: E402
from org.orekit.utils import Constants, PVCoordinates  # noqa: E402

DURATION = 6 * 3600.0


def state_transition(mu, r, v, forces, selected=()):
    """The state transition matrix over DURATION in the GCRF, and the Jacobian by the selected
    parameter drivers (by name)."""
    orbit = CartesianOrbit(PVCoordinates(Vector3D(*r), Vector3D(*v)), ref.gcrf, ref.epoch, mu)
    tolerances = NumericalPropagator.tolerances(1e-6, orbit, OrbitType.CARTESIAN)
    integrator = DormandPrince853Integrator(1e-6, 60.0, tolerances[0], tolerances[1])
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, 100.0))
    propagator.setMu(mu)
    for f in forces:
        propagator.addForceModel(f)
        for d in f.getParametersDrivers():
            if d.getName() in selected:
                d.setSelected(True)
    harvester = propagator.setupMatricesComputation("stm", None, None)
    state = propagator.propagate(ref.epoch.shiftedBy(DURATION))
    phi = harvester.getStateTransitionMatrix(state)
    out = {"state_transition": [[phi.getEntry(i, j) for j in range(6)] for i in range(6)]}
    if selected:
        jac = harvester.getParametersJacobian(state)
        names = [str(n) for n in harvester.getJacobiansColumnsNames()]
        out["parameters"] = {name: [jac.getEntry(i, k) for i in range(6)]
                             for k, name in enumerate(names)}
    pv = state.getPVCoordinates(ref.gcrf)
    out["position"] = [pv.getPosition().getX(), pv.getPosition().getY(), pv.getPosition().getZ()]
    return out


def main():
    provider = ref.field_file(20)
    earth_mu = provider.getMu()
    ellipsoid = OneAxisEllipsoid(Constants.WGS84_EARTH_EQUATORIAL_RADIUS,
                                 Constants.WGS84_EARTH_FLATTENING, ref.itrf)
    # The orbit of make_reference.py: slightly eccentric, 500 km, inclined 51.6 degrees.
    import math
    r0 = 6878137.0
    v0 = 1.001 * math.sqrt(earth_mu / r0)
    i = math.radians(51.6)
    leo_r, leo_v = [r0, 0.0, 0.0], [0.0, v0 * math.cos(i), v0 * math.sin(i)]
    cases = []
    cases.append({"name": "leo_eigen6s_20x20", "duration": DURATION,
                  **state_transition(earth_mu, leo_r, leo_v,
                                     [HolmesFeatherstoneAttractionModel(ref.itrf, provider)])})
    activity = {"f107": 160.0, "f107a": 140.0, "ap": 15.0}
    msis = NRLMSISE00(ref.ConstantActivity(activity["f107"], activity["f107a"], activity["ap"]),
                      ref.sun, ellipsoid)
    drag = DragForce(msis, IsotropicDrag(2.0, 2.2))
    cases.append({"name": "leo_drag_nrlmsise00", "duration": DURATION,
                  **state_transition(earth_mu, leo_r, leo_v, [NewtonianAttraction(earth_mu), drag],
                                     selected=(DragSensitive.DRAG_COEFFICIENT,))})
    data = {"note": "State transition matrices (Cartesian, GCRF) after " + str(DURATION) +
                    " s from Orekit, for two of the cases of orekit_reference.json; made by "
                    "make_stm.py",
            "versions": {"orekit-jpype": importlib.metadata.version("orekit-jpype"),
                         "python": sys.version.split()[0]},
            "cases": cases}
    path = ref.here / "orekit_stm.json"
    path.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8", newline="\n")
    print("wrote", path)


if __name__ == "__main__":
    main()

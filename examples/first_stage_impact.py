"""Where does the launcher's spent first stage come down?

Flukt flies one body at a time. launch_to_orbit.jsonc flies the launcher into orbit; its
vehicle file releases the empty first stage at separation, and the run records the stage's
state at that moment. This script then flies the stage in a run of its own, from that state,
with the stage's own vehicle file (vehicles/example_first_stage), to the ground.

    python examples/first_stage_impact.py
"""

from __future__ import annotations

import math
import pathlib

import flukt

HERE = pathlib.Path(__file__).resolve().parent


def fly_launcher() -> flukt.Simulation:
    launcher = flukt.Simulation.from_file(str(HERE / "launch_to_orbit.jsonc"))
    launcher.run()
    return launcher


def stage_configuration(release: dict) -> dict:
    """A configuration that flies a released body from the state its release recorded, through
    the same world as the launcher (the same central body, gravity and atmosphere)."""
    return {
        "format_version": 1,
        "description": f"{release['name']}, released at {release['time']:.1f} s",
        "vehicle": {
            "file": release["vehicle"],
            "profile": release["profile"],
            "parameters": release["parameters"],
        },
        "run": {"central_body": "earth", "integration_frame": "earth_inertial",
                "epoch": release["epoch"]},
        "setup": {
            "initial_state": release["initial_state"],
            "models": {"gravity": {"type": "j2"}, "atmosphere": {"type": "us1976"}},
            "record": {"fall": {"variables": ["time", "geo.altitude", "geo.latitude",
                                              "geo.longitude", "geo.speed"], "every": 5.0}},
            "stop": "geo.altitude < 0",
        },
    }


def main() -> None:
    launcher = fly_launcher()
    release = launcher.releases[0]
    # The vehicle file is named relative to the folder of launch_to_orbit.jsonc.
    stage = flukt.Simulation.from_dict(stage_configuration(release), str(HERE))
    stage.run()

    lat, lon = stage.get("geo.latitude"), stage.get("geo.longitude")
    where = (f"{abs(math.degrees(lat)):.3f} {'N' if lat >= 0 else 'S'}, "
             f"{abs(math.degrees(lon)):.3f} {'E' if lon >= 0 else 'W'}")
    # The release record carries the launcher's launch point and azimuth, so the stage's
    # launch.* distances are measured from the pad, along the launcher's track.
    print(f"The launcher reached its orbit at {launcher.time:.1f} s.")
    print(f"The first stage separated at {release['time']:.1f} s, "
          f"{release['initial_state']['position']['geodetic']['altitude'] / 1000:.1f} km up.")
    print(f"It came down {stage.time:.1f} s later at {where}, "
          f"{stage.get('launch.ground_range') / 1000:.0f} km from the pad "
          f"({stage.get('launch.downrange') / 1000:.0f} km downrange, "
          f"{stage.get('launch.crossrange') / 1000:.1f} km crossrange), "
          f"at {stage.get('geo.speed'):.0f} m/s.")


if __name__ == "__main__":
    main()

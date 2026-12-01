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


def ground_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance on a sphere of the Earth's mean radius, in metres."""
    a = (math.sin((lat2 - lat1) / 2) ** 2
         + math.cos(lat1) * math.cos(lat2) * math.sin((lon2 - lon1) / 2) ** 2)
    return 2 * 6371e3 * math.asin(math.sqrt(a))


def main() -> None:
    launcher = fly_launcher()
    release = launcher.releases[0]
    # The vehicle file is named relative to the folder of launch_to_orbit.jsonc.
    stage = flukt.Simulation.from_dict(stage_configuration(release), str(HERE))
    stage.run()

    pad = flukt.load_jsonc(str(HERE / "launch_to_orbit.jsonc"))["setup"]["initial_state"]["position"]["geodetic"]
    lat, lon = stage.get("geo.latitude"), stage.get("geo.longitude")
    where = (f"{abs(math.degrees(lat)):.3f} {'N' if lat >= 0 else 'S'}, "
             f"{abs(math.degrees(lon)):.3f} {'E' if lon >= 0 else 'W'}")
    distance = ground_distance(pad["latitude"], pad["longitude"], lat, lon)
    print(f"The launcher reached its orbit at {launcher.time:.1f} s.")
    print(f"The first stage separated at {release['time']:.1f} s, "
          f"{release['initial_state']['position']['geodetic']['altitude'] / 1000:.1f} km up.")
    print(f"It came down {stage.time:.1f} s later at {where}, {distance / 1000:.0f} km from the "
          f"pad, at {stage.get('geo.speed'):.0f} m/s.")


if __name__ == "__main__":
    main()

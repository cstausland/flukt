"""A camera drone films the parachute descent of the rocket in lua_recovery.jsonc.

Two simulations run side by side: the rocket, and the drone of camera_drone.jsonc. This
program steps both to the same times and, in between, tells the drone where the rocket is.
The drone's own controller (lua/drone.lua) keeps it 20 m east of the rocket.

This is how Flukt simulates bodies that interact: each is its own simulation, and the host
program passes values between them.

    python examples/camera_drone.py            # prints how closely the drone kept station
    python examples/camera_drone.py --plot     # also plots it (needs matplotlib)
"""

from __future__ import annotations

import argparse
import pathlib

import numpy as np

import flukt

HERE = pathlib.Path(__file__).resolve().parent
OFFSET = np.array([0.0, 20.0, 0.0])  # the station point: 20 m east of the rocket
EXCHANGE = 0.1  # s between the exchanges of values


def fly(exchange: float = EXCHANGE):
    """Flies the rocket until its main parachute opens, then both together until it lands.
    Returns the times, the drone's distance from its station point, and both simulations."""
    rocket = flukt.Simulation.from_file(str(HERE / "lua_recovery.jsonc"))
    while rocket.phase != "main":
        rocket.step()
    start = rocket.time

    # The drone starts 15 m beyond its station point and 10 m higher, moving with the rocket.
    begin = rocket.get("state.position") + OFFSET + np.array([0.0, 15.0, -10.0])
    velocity = rocket.get("state.velocity")
    drone = flukt.Model.from_file(str(HERE / "camera_drone.jsonc")).simulation(
        {
            "start_north": begin[0],
            "start_east": begin[1],
            "start_down": begin[2],
            "start_velocity_north": velocity[0],
            "start_velocity_east": velocity[1],
            "start_velocity_down": velocity[2],
        }
    )

    times, distances = [], []
    t = 0.0
    while rocket.running:
        # What the drone is told holds until the next exchange.
        drone.set("target_position", rocket.get("state.position"))
        drone.set("target_velocity", rocket.get("state.velocity"))
        t += exchange
        rocket.advance_to(start + t)
        drone.advance_to(rocket.time - start)
        station = rocket.get("state.position") + OFFSET
        times.append(drone.time)
        distances.append(float(np.linalg.norm(drone.get("state.position") - station)))
    return np.array(times), np.array(distances), rocket, drone


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--plot", action="store_true", help="plot the descent and the distance")
    args = parser.parse_args()

    times, distances, rocket, drone = fly()
    settled = times >= 5.0
    print(f"The rocket landed {times[-1]:.1f} s after its main parachute opened.")
    print(f"The drone started {distances[0]:.1f} m from its station point, and after the first 5 s "
          f"stayed within {distances[settled].max():.2f} m of it (on average {distances[settled].mean():.2f} m).")

    if args.plot:
        import matplotlib.pyplot as plt

        track = drone.results("track")
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 7))
        ax1.plot(track["time"], -track["state.position.z"], label="drone")
        ax1.set_ylabel("altitude (m)")
        ax1.legend()
        ax1.grid(True)
        ax2.plot(times, distances)
        ax2.set_ylabel("distance from the station point (m)")
        ax2.set_xlabel("time since the main parachute opened (s)")
        ax2.grid(True)
        plt.show()


if __name__ == "__main__":
    main()

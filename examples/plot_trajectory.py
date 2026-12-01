"""Runs the example rocket over a flat Earth and plots its flight.

Usage (with the Python module built and on the path):
    python examples/plot_trajectory.py                 # opens a window
    python examples/plot_trajectory.py flight.png      # saves the figure instead
"""

import pathlib
import sys

import matplotlib

if len(sys.argv) > 1:
    matplotlib.use("Agg")  # no window needed when saving
import matplotlib.pyplot as plt
import numpy as np

import flukt

HERE = pathlib.Path(__file__).parent

sim = flukt.Simulation.from_file(str(HERE / "flat_earth_rocket.jsonc"))
sim.run()
r = sim.results("trajectory")

t = r["time"]
downrange = np.hypot(r["state.position.x"], r["state.position.y"])
altitude = r["geo.altitude"]

fig, axes = plt.subplots(2, 2, figsize=(10, 7), constrained_layout=True)
fig.suptitle(f"Example rocket over a flat Earth: apogee {altitude.max():.0f} m, flight {sim.time:.1f} s")

axes[0, 0].plot(downrange / 1000, altitude / 1000)
axes[0, 0].set(xlabel="Downrange [km]", ylabel="Altitude [km]", title="Trajectory")

axes[0, 1].plot(t, r["geo.speed"], label="speed [m/s]")
axes[0, 1].plot(t, 100 * r["aero.mach"], label="Mach x 100")
axes[0, 1].set(xlabel="Time [s]", title="Speed")
axes[0, 1].legend()

axes[1, 0].plot(t, r["thrust.magnitude"], label="thrust")
drag = np.sqrt(r["drag.force.x"] ** 2 + r["drag.force.y"] ** 2 + r["drag.force.z"] ** 2)
axes[1, 0].plot(t, drag, label="drag")
axes[1, 0].set(xlabel="Time [s]", ylabel="Force [N]", title="Forces", xlim=(0, 10))
axes[1, 0].legend()

axes[1, 1].plot(t, r["vehicle.mass"])
axes[1, 1].set(xlabel="Time [s]", ylabel="Mass [kg]", title="Mass", xlim=(0, 10))

for ax in axes.flat:
    ax.grid(True, alpha=0.3)

if len(sys.argv) > 1:
    fig.savefig(sys.argv[1], dpi=110)
    print(f"saved {sys.argv[1]}")
else:
    plt.show()

"""Writes orbit_*.csv: the range of the participating tools' results for NASA's orbital check cases.

    python tests/data/nesc_orbital/make_envelopes.py path/to/raw

The raw data are the files Orbit_<case>_sim_<X>.csv of the 2015 check-case study, as published at
https://nescacademy.nasa.gov/flightsim/2015 (the folders orbit_scn_<case>/). For every case and
every 1200 s, each output file holds the smallest and the largest value of the tools that are
included (see EXCLUDED below), for positions and velocities in the J2000 frame, positions in the
Earth-fixed frame, body rates relative to inertial space, and Euler angles relative to the local
orbit frame (LVLH). Angles are brought to one branch before the range is taken.
"""

import csv
import math
import sys
from pathlib import Path

CASES = ["02", "03_a", "03_b", "04", "05_a", "05_b", "05_c", "06_c", "06_d", "07_a", "07_b",
         "08_a", "08_b", "09_a", "09_b", "09_c", "09_d", "10_a", "10_b", "10_c", "10_d"]
QUANTITIES = [
    "eiPosition_m_X", "eiPosition_m_Y", "eiPosition_m_Z",
    "eiVelocity_m_s_X", "eiVelocity_m_s_Y", "eiVelocity_m_s_Z",
    "gePosition_m_X", "gePosition_m_Y", "gePosition_m_Z",
    "bodyAngularRateWrtEi_rad_s_Roll", "bodyAngularRateWrtEi_rad_s_Pitch",
    "bodyAngularRateWrtEi_rad_s_Yaw",
    "eulerAngle_rad_Roll", "eulerAngle_rad_Pitch", "eulerAngle_rad_Yaw",
]
ANGLES = {"eulerAngle_rad_Roll", "eulerAngle_rad_Pitch", "eulerAngle_rad_Yaw"}
# Results left out, with the reason (see the README).
EXCLUDED = {
    ("05_b", "A", None): "diverges from the start (positions off by thousands of km)",
    ("10_a", "C", "angles"): "Euler angles in another convention",
    ("10_b", "C", "angles"): "Euler angles in another convention",
    ("10_c", "C", "angles"): "Euler angles in another convention",
    ("10_d", "C", "angles"): "Euler angles in another convention",
}
STEP = 1200.0
END = 28800.0


def read(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        head = [h.strip() for h in next(reader)]
        rows = []
        for row in reader:
            if row:
                rows.append([float(x) if x.strip() not in ("", "nan", "NaN") else math.nan
                             for x in row])
    return head, rows


def sample(head, rows, name, t):
    """The value at time t, interpolated linearly between the rows around it."""
    i = head.index(name)
    times = [r[0] for r in rows]
    for k in range(len(times) - 1):
        if times[k] <= t <= times[k + 1] + 1e-9:
            if abs(times[k] - t) < 1e-6:
                return rows[k][i]
            f = (t - times[k]) / (times[k + 1] - times[k])
            a, b = rows[k][i], rows[k + 1][i]
            if name in ANGLES and abs(b - a) > math.pi:
                b -= 2 * math.pi * round((b - a) / (2 * math.pi))
            return a + f * (b - a)
    if abs(times[-1] - t) < 1.0:
        return rows[-1][i]
    return math.nan


def main():
    raw = Path(sys.argv[1])
    out_dir = Path(__file__).resolve().parent
    for case in CASES:
        files = sorted((raw / f"orbit_scn_{case}").glob(f"Orbit_{case.replace('_', '')}*_sim_*.csv"))
        if not files:
            files = sorted((raw / f"orbit_scn_{case}").glob("Orbit_*_sim_*.csv"))
        sims = []
        for f in files:
            sim = f.stem.split("_")[-1]
            if (case, sim, None) in EXCLUDED:
                continue
            head, rows = read(f)
            sims.append((sim, head, rows))
        times = [k * STEP for k in range(int(END / STEP) + 1)]
        lines = ["time," + ",".join(f"{q}_min,{q}_max" for q in QUANTITIES)]
        for t in times:
            cells = [f"{t:g}"]
            for q in QUANTITIES:
                values = []
                for sim, head, rows in sims:
                    if q not in head or (q in ANGLES and (case, sim, "angles") in EXCLUDED):
                        continue
                    v = sample(head, rows, q, t)
                    if not math.isnan(v):
                        values.append(v)
                if q in ANGLES and values:
                    # One branch: within half a turn of the first value.
                    ref = values[0]
                    values = [v - 2 * math.pi * round((v - ref) / (2 * math.pi)) for v in values]
                if values:
                    cells += [repr(min(values)), repr(max(values))]
                else:
                    cells += ["", ""]
            lines.append(",".join(cells))
        names = ", ".join(sim for sim, _, _ in sims)
        header = (f"# NASA orbital check case {case}: range of sims {names}; "
                  f"every {STEP:g} s. Made by make_envelopes.py.\n")
        (out_dir / f"orbit_{case}.csv").write_text(header + "\n".join(lines) + "\n",
                                                   encoding="utf-8")
        print(case, "from", names)


if __name__ == "__main__":
    main()

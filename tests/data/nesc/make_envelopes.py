"""Writes atmos_NN.csv: the range of the participating tools' results for NASA's atmospheric check
cases, once per second.

    python tests/data/nesc/make_envelopes.py path/to/raw 04 05 10

The raw data are the files Atmos_NN_sim_MM.csv of the 2015 check-case study, as published at
https://nescacademy.nasa.gov/flightsim/2015 (folders atmos_scn_NN/). Angles are brought to one
branch before the range is taken. The files of cases 1, 2, 3 and 6 to 9 were written the same way
during milestone 5.
"""

import csv
import math
import sys
from pathlib import Path

QUANTITIES = ["altitudeMsl_ft", "latitude_deg", "longitude_deg", "eulerAngle_deg_Yaw",
              "eulerAngle_deg_Pitch", "eulerAngle_deg_Roll", "bodyAngularRateWrtEi_deg_s_Roll",
              "bodyAngularRateWrtEi_deg_s_Pitch", "bodyAngularRateWrtEi_deg_s_Yaw",
              "feVelocity_ft_s_X", "feVelocity_ft_s_Y", "feVelocity_ft_s_Z"]
ANGLES = {"longitude_deg", "eulerAngle_deg_Yaw", "eulerAngle_deg_Roll"}
NAMES = {"04": "DroppedSphereSphericalNonRotatingEarth",
         "05": "DroppedSphereSphericalRotatingEarth",
         "10": "SphereLaunchedNorthwardAlongPrimeMeridian"}


def read(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        head = [h.strip() for h in next(reader)]
        rows = {}
        for row in reader:
            if row:
                values = [float(x) if x.strip() not in ("", "nan") else math.nan for x in row]
                rows[round(values[0], 6)] = dict(zip(head, values))
    return rows


def main():
    raw = Path(sys.argv[1])
    out_dir = Path(__file__).resolve().parent
    for case in sys.argv[2:]:
        files = sorted((raw / f"atmos_scn_{case}").glob(f"Atmos_{case}_sim_*.csv"))
        sims = [read(f) for f in files]
        lines = [f"# NESC atmospheric check-case {case} (Atmos_{case}_{NAMES.get(case, '')}): "
                 "envelope of the participating tools",
                 "# tools: " + " ".join(f.name for f in files),
                 "time," + ",".join(f"{q}_min,{q}_max" for q in QUANTITIES)]
        for second in range(0, 31):
            cells = [str(second)]
            for q in QUANTITIES:
                values = [s[float(second)][q] for s in sims
                          if float(second) in s and q in s[float(second)]
                          and not math.isnan(s[float(second)][q])]
                if q in ANGLES and values:
                    ref = values[0]
                    values = [v - 360.0 * round((v - ref) / 360.0) for v in values]
                cells += [repr(min(values)), repr(max(values))] if values else ["", ""]
            lines.append(",".join(cells))
        (out_dir / f"atmos_{case}.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(case, "from", len(files), "tools")


if __name__ == "__main__":
    main()

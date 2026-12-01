"""Writes atmos_NN.csv for NASA's F-16 check cases: the range of the participating tools'
results every half second.

    python tests/data/nesc/make_f16_envelopes.py path/to/raw 11 12 13p1 13p2 13p3 13p4 15 16

The raw data are the files Atmos_NN_sim_MM.csv of the 2015 check-case study, as published at
https://nescacademy.nasa.gov/flightsim/2015 (Atmos_NN_*.zip). The tools write different sets of
columns; each quantity's range is taken over the tools that give it. Angles are brought to one
branch first.
"""

import csv
import glob
import math
import sys
from pathlib import Path

QUANTITIES = ["altitudeMsl_ft", "latitude_deg", "longitude_deg", "eulerAngle_deg_Yaw",
              "eulerAngle_deg_Pitch", "eulerAngle_deg_Roll", "bodyAngularRateWrtEi_deg_s_Roll",
              "bodyAngularRateWrtEi_deg_s_Pitch", "bodyAngularRateWrtEi_deg_s_Yaw",
              "feVelocity_ft_s_X", "feVelocity_ft_s_Y", "feVelocity_ft_s_Z", "trueAirspeed_nmi_h",
              "mach", "aero_bodyForce_lbf_X", "aero_bodyForce_lbf_Y", "aero_bodyForce_lbf_Z",
              "aero_bodyMoment_ftlbf_L", "aero_bodyMoment_ftlbf_M", "aero_bodyMoment_ftlbf_N"]
ANGLES = {"longitude_deg", "eulerAngle_deg_Yaw", "eulerAngle_deg_Roll"}
NAMES = {"11": "TrimCheckSubsonicF16", "12": "TrimCheckSupersonicF16",
         "13p1": "SubsonicAltitudeChangeF16", "13p2": "SubsonicAirspeedChangeF16",
         "13p3": "SubsonicHeadingChangeF16", "13p4": "SubsonicLateralSideStepF16",
         "15": "CircleNorthPoleF16", "16": "CircleEquatorDateLineF16"}
STEP = 0.5


def read(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        head = [h.strip() for h in next(reader)]
        rows = {}
        for row in reader:
            if row:
                values = [float(x) if x.strip() not in ("", "nan") else math.nan for x in row]
                k = round(values[0] / STEP)
                if abs(values[0] - k * STEP) < 1e-6:
                    rows[k] = dict(zip(head, values))
    return rows


def main():
    raw = Path(sys.argv[1])
    out_dir = Path(__file__).resolve().parent
    for case in sys.argv[2:]:
        files = sorted(glob.glob(str(raw / f"**/Atmos_{case}_sim_*.csv"), recursive=True))
        files = [f for f in files if "__MACOSX" not in f]
        sims = [read(f) for f in files]
        ticks = sorted(set.intersection(*[set(s) for s in sims]))
        lines = [f"# NESC atmospheric check-case {case} (Atmos_{case}_{NAMES[case]}): "
                 "envelope of the participating tools",
                 "# tools: " + " ".join(Path(f).name for f in files),
                 "time," + ",".join(f"{q}_min,{q}_max" for q in QUANTITIES)]
        for k in ticks:
            cells = [repr(k * STEP)]
            for q in QUANTITIES:
                values = [s[k][q] for s in sims if q in s[k] and not math.isnan(s[k][q])]
                if q in ANGLES and values:
                    ref = values[0]
                    values = [v - 360.0 * round((v - ref) / 360.0) for v in values]
                cells += [repr(min(values)), repr(max(values))] if values else ["", ""]
            lines.append(",".join(cells))
        (out_dir / f"atmos_{case}.csv").write_text("\n".join(lines) + "\n", encoding="utf-8",
                                                   newline="\n")
        print(case, "from", len(files), "tools,", len(ticks), "rows")


if __name__ == "__main__":
    main()

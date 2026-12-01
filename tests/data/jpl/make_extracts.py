"""Makes small extracts of JPL's DE440 files for the tests, and reference values from SPICE.

    python tests/data/jpl/make_extracts.py <folder with de440s.bsp, moon_pa_de440_200625.bpc
                                            and moon_de440_250416.tf>

The files are those of NAIF (https://naif.jpl.nasa.gov/pub/naif/generic_kernels/), which
`flukt download de440s moon` fetches. The extracts keep, of every segment, the Chebyshev records
that cover a few windows of time, unchanged, in the same binary DAF format; anything that reads
the full files reads them. SPICE (through SpiceyPy) checks that the extracts give exactly what
the full files give, and writes jpl_reference.json: states of the Sun, the Moon and the planets,
and the orientation of the Moon's principal-axis and mean-Earth frames, at times in the windows.

Writes, next to this script: de440s_extract.bsp, moon_pa_de440_extract.bpc, jpl_reference.json.
"""

import json
import math
import struct
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import spiceypy as spice

HERE = Path(__file__).resolve().parent
J2000 = datetime(2000, 1, 1, 12, 0, 0)

# NAIF's rules for its kernels (https://naif.jpl.nasa.gov/naif/rules.html): a kernel that has been
# modified carries the name and institution of whoever modified it last instead of the original
# producer's, is annotated, renamed and validated. The extracts carry this name in their internal
# file name and these notes in their comment area; main() validates them against SPICE.
MODIFIER = "cstausland, the Flukt project"
NOTES = {
    "de440s.bsp": "JPL's DE440 planetary ephemerides (de440s.bsp)",
    "moon_pa_de440_200625.bpc": "JPL's orientation of the Moon from DE440 (moon_pa_de440_200625.bpc)",
}


def comments(source):
    """The comment area of an extract of `source`, in lines of at most 80 characters: who made
    it, from what, and how."""
    return [
        f"Extract of {NOTES[source]},",
        "as NAIF distributes it at https://naif.jpl.nasa.gov/pub/naif/generic_kernels/,",
        "made for the tests of Flukt.",
        "",
        f"Made by: {MODIFIER}.",
        "",
        "This file is not one of NAIF's or JPL's. It holds, unchanged, only the Chebyshev",
        "records of each segment that cover these windows of TDB dates:",
        *(f"  {a} to {b}" for a, b in WINDOWS),
        "tests/data/jpl/make_extracts.py in Flukt's repository made it, and checks with",
        "SPICE (SpiceyPy) that it gives the same states and rotations as the full file.",
        f"For JPL's description of the data, see the comments of {source}.",
    ]


def comment_records(lines):
    """DAF comment records: 1000 characters each, lines ended by NUL, the end marked by EOT."""
    text = ("\0".join(lines) + "\0\x04").encode("ascii")
    records = []
    for i in range(0, len(text), 1000):
        records.append(text[i:i + 1000].ljust(1024, b"\0"))
    return records


# Windows of TDB dates: the dates of the ephemeris test, the Orekit cases (from 2024-09-01, for
# up to 30 days), and the examples' epoch (2027-06-01).
WINDOWS = [("2007-11-18", "2007-11-23"), ("2020-03-13", "2020-03-18"),
           ("2024-08-29", "2024-10-05"), ("2027-05-28", "2027-06-08")]


def et(date):
    return (datetime.fromisoformat(date) - J2000).total_seconds()


def read_daf(path, kind):
    """The segments of a DAF file: (summary doubles, summary ints, name, data doubles)."""
    b = path.read_bytes()
    assert b[:8] == ("DAF/" + kind + " ").encode(), b[:8]
    assert b[88:96] == b"LTL-IEEE"
    nd, ni = struct.unpack("<ii", b[8:16])
    fward = struct.unpack("<i", b[76:80])[0]
    ss = nd + (ni + 1) // 2
    segments = []
    record = fward
    while record:
        base = (record - 1) * 1024
        nxt, _, nsum = struct.unpack("<3d", b[base:base + 24])
        names = b[base + 1024:base + 2048]
        for s in range(int(nsum)):
            at = base + 24 + s * ss * 8
            dc = struct.unpack("<%dd" % nd, b[at:at + 8 * nd])
            ic = struct.unpack("<%di" % ni, b[at + 8 * nd:at + 8 * nd + 4 * ni])
            begin, end = ic[-2], ic[-1]
            data = np.frombuffer(b, dtype="<f8", count=end - begin + 1, offset=(begin - 1) * 8)
            name = names[s * ss * 8:(s + 1) * ss * 8]
            segments.append((dc, ic, name, data.copy()))
        record = int(nxt)
    return b[:1024], nd, ni, segments


def extract(segments, windows):
    """Of each segment, the records over each window, as new segments."""
    out = []
    for dc, ic, name, data in segments:
        init, interval, rsize, n = data[-4:]
        rsize, n = int(rsize), int(n)
        for lo, hi in windows:
            a = max(lo, dc[0])
            z = min(hi, dc[1])
            if a >= z:
                continue
            i0 = max(0, int(math.floor((a - init) / interval)))
            i1 = min(n - 1, int(math.floor((z - init) / interval)))
            records = data[i0 * rsize:(i1 + 1) * rsize]
            start = init + i0 * interval
            stop = min(init + (i1 + 1) * interval, dc[1])
            directory = np.array([start, interval, rsize, i1 - i0 + 1])
            out.append(((max(start, dc[0]), stop), ic, name, np.concatenate([records, directory])))
    return out


def write_daf(path, file_record, nd, ni, segments, notes):
    """Writes segments into a new DAF file, with summary records of up to 24 segments, and the
    lines `notes` in its comment area."""
    ss = nd + (ni + 1) // 2
    per_record = (125 - 3) // ss
    groups = [segments[i:i + per_record] for i in range(0, len(segments), per_record)]
    records = [None] + comment_records(notes)  # record 1 is the file record
    address = None
    layout = []
    for g in groups:
        summary_record = len(records) + 1
        records += [None, None]  # summary and names, filled below
        address = len(records) * 128 + 1
        placed = []
        for dc, ic, name, data in g:
            begin = address
            end = begin + len(data) - 1
            placed.append((dc, ic[:-2] + (begin, end), name, data))
            address = end + 1
        layout.append((summary_record, placed))
        words = np.concatenate([p[3] for p in placed])
        pad = (-len(words)) % 128
        words = np.concatenate([words, np.zeros(pad)])
        for k in range(0, len(words), 128):
            records.append(words[k:k + 128].astype("<f8").tobytes())
    free = address
    for gi, (summary_record, placed) in enumerate(layout):
        nxt = layout[gi + 1][0] if gi + 1 < len(layout) else 0
        prev = layout[gi - 1][0] if gi > 0 else 0
        body = struct.pack("<3d", nxt, prev, len(placed))
        names = b""
        for dc, ic, name, _ in placed:
            packed = struct.pack("<%dd" % nd, *dc) + struct.pack("<%di" % ni, *ic)
            body += packed.ljust(ss * 8, b"\0")
            names += name.ljust(ss * 8, b" ")[:ss * 8]
        records[summary_record - 1] = body.ljust(1024, b"\0")
        records[summary_record] = names.ljust(1024, b" ")
    fr = bytearray(file_record)
    fr[76:88] = struct.pack("<iii", layout[0][0], layout[-1][0], free)
    fr[16:76] = f"Extract by {MODIFIER}".encode("ascii").ljust(60, b" ")[:60]
    records[0] = bytes(fr)
    path.write_bytes(b"".join(records))


def main():
    folder = Path(sys.argv[1])
    windows = [(et(a + "T00:00:00"), et(b + "T00:00:00")) for a, b in WINDOWS]
    files = {}
    for source, target, kind in [("de440s.bsp", "de440s_extract.bsp", "SPK"),
                                 ("moon_pa_de440_200625.bpc", "moon_pa_de440_extract.bpc", "PCK")]:
        fr, nd, ni, segments = read_daf(folder / source, kind)
        out = extract(segments, windows)
        write_daf(HERE / target, fr, nd, ni, out, comments(source))
        files[source] = target
        print(f"{target}: {len(out)} segments, {(HERE / target).stat().st_size} bytes")

    # The extracts must give exactly what the full files give.
    times = []
    for a, b in windows:
        times += list(np.linspace(a + 3600.0, b - 3600.0, 7))
    bodies = {"sun": 10, "mercury": 199, "venus": 299, "earth": 399, "moon": 301,
              "mars": 4, "jupiter": 5, "saturn": 6, "uranus": 7, "neptune": 8}
    pairs = [("sun", "earth"), ("moon", "earth"), ("earth", "moon"), ("sun", "moon"),
             ("mercury", "sun"), ("venus", "sun"), ("mars", "sun"), ("jupiter", "sun"),
             ("saturn", "sun"), ("uranus", "sun"), ("neptune", "sun"), ("earth", "sun"),
             ("mars", "earth")]

    def sample(kernels):
        spice.kclear()
        for k in kernels:
            spice.furnsh(str(k))
        states, rotations = [], []
        for t in times:
            for body, center in pairs:
                s, _ = spice.spkez(bodies[body], t, "J2000", "NONE", bodies[center])
                states.append(list(s))
            for frame in ("MOON_PA", "MOON_ME"):
                rotations.append([list(r) for r in spice.sxform("J2000", frame, t)])
        return np.array(states), np.array(rotations)

    fk = folder / "moon_de440_250416.tf"
    full = sample([folder / "de440s.bsp", folder / "moon_pa_de440_200625.bpc", fk])
    small = sample([HERE / files["de440s.bsp"], HERE / files["moon_pa_de440_200625.bpc"], fk])
    assert np.array_equal(full[0], small[0]), np.abs(full[0] - small[0]).max()
    assert np.array_equal(full[1], small[1]), np.abs(full[1] - small[1]).max()
    print("the extracts give the same states and rotations as the full files")

    # The rotation from the principal axes to the mean-Earth frame, from the frame kernel.
    spice.kclear()
    spice.furnsh(str(folder / "moon_pa_de440_200625.bpc"))
    spice.furnsh(str(fk))
    pa_to_me = spice.pxform("MOON_PA", "MOON_ME", 0.0)

    cases = []
    states, rotations = full
    k = 0
    for i, t in enumerate(times):
        for body, center in pairs:
            s = states[i * len(pairs) + pairs.index((body, center))]
            cases.append({"et": t, "body": body, "center": center,
                          "position": [x * 1000.0 for x in s[:3]],
                          "velocity": [x * 1000.0 for x in s[3:]]})
    orientation = []
    for i, t in enumerate(times):
        for j, frame in enumerate(("principal_axes", "mean_earth")):
            x = rotations[2 * i + j]
            r = x[:3, :3]               # ICRF to the frame
            dr = x[3:, :3]              # its rate
            w = -(dr @ r.T)             # skew matrix of the angular velocity, frame components
            omega_frame = [w[2, 1], w[0, 2], w[1, 0]]
            orientation.append({"et": t, "frame": frame, "matrix": r.tolist(),
                                "angular_velocity": list(r.T @ np.array(omega_frame))})
    reference = {
        "note": "Made by make_extracts.py with SPICE from de440s.bsp, moon_pa_de440_200625.bpc "
                "and moon_de440_250416.tf. Positions in m and m/s along the ICRF (J2000) axes; "
                "et is TDB seconds since J2000.0; matrix maps ICRF components to the frame's; "
                "angular_velocity is the frame's, in ICRF components.",
        "spiceypy": spice.__version__,
        "windows": WINDOWS,
        "principal_axes_to_mean_earth": pa_to_me.tolist(),
        "states": cases,
        "orientation": orientation,
    }
    (HERE / "jpl_reference.json").write_text(json.dumps(reference, indent=1) + "\n",
                                             encoding="utf-8", newline="\n")
    print("wrote jpl_reference.json:", len(cases), "states,", len(orientation), "orientations")


if __name__ == "__main__":
    main()

# Results and their formats

Flukt writes the rows of its recorders, and the tables of batch runs and Monte Carlo studies, in four formats:

| Format | Extension | For |
|---|---|---|
| JSON (the default) | `.json` | Reading anywhere: one file with the data, the units and where the results came from |
| CSV | `.csv` | Spreadsheets and quick looks; the oldest and plainest form |
| Parquet | `.parquet` | Long runs and large studies: binary, typed and column by column; read by pandas, Polars, Arrow, DuckDB, Spark and MATLAB |
| MAT | `.mat` | MATLAB and Simulink: `load` gives a struct of columns |

The extension of a file's name chooses the format. A recorder writes the file it names:

```jsonc
"record": {
  "trajectory": { "variables": ["time", "geo.altitude", "aero.mach"], "every": 0.1, "file": "flight.parquet" }
}
```

A name that ends in anything else is refused when the configuration is set up. Where no file name is given, the results are JSON: `flukt run --all` writes recorders without a `file` as `<recorder>.json`, and `flukt monte-carlo` writes `<name>.monte_carlo.json` and `<name>.monte_carlo_events.json`. Both take `--format csv`, `parquet` or `mat` instead.

Every format carries the same: the column names and units (SI units, or those the recorder names, `units.md`), the software's version and revision, and the provenance of the results (the SHA-256 of the configuration, the vehicle file and its parameters, and every data file read, as in the user guide's "Tracing results"). The resolved configuration, released bodies, sensitivities, linear models and saved runs are JSON always (`analysis.md`). The files of released bodies, sensitivities and linear models carry `format_version`, `software` and `provenance` as JSON results do, beside their own keys.

## JSON

```json
{
  "format_version": 1,
  "name": "trajectory",
  "notes": ["recorder: trajectory"],
  "software": { "name": "Flukt", "revision": "88836e1ea317", "version": "0.1.0" },
  "provenance": { "configuration_sha256": "b69d…", "files": [ … ], "vehicle": { … } },
  "columns": ["time", "geo.altitude", "aero.mach"],
  "units": { "time": "s", "geo.altitude": "m", "aero.mach": "" },
  "data": {
    "time": [0, 0.1, 0.2],
    "geo.altitude": [10, 12.913, 18.201],
    "aero.mach": [0.0187, 0.0943, 0.1772]
  }
}
```

The data is stored column by column, in the order of `columns`; numbers in the shortest form that reads back to the same value. JSON has no NaN or infinity: they are written as `null` (and −0 as `-0.0`, which keeps its sign). A table of a batch also has text columns (a run's status and message, an event's phase and text) and whole numbers (the run's index).

Reading it:

```python
import json, pandas as pd
d = json.load(open("flight.json"))
frame = pd.DataFrame(d["data"])        # pandas reads null as NaN
d["units"]["geo.altitude"]             # "m"
```

```matlab
d = jsondecode(fileread("flight.json"));
plot(d.data.time, d.data.geo_altitude)   % MATLAB makes the names valid: geo.altitude -> geo_altitude
```

## CSV

Comment lines (beginning with `#`) come first: the recorder, the software, the provenance and the units, then the column names and one line per row. Text is quoted when it holds a comma, a quote or a line break, with quotes doubled. NaN and infinities are written as `nan`, `inf` and `-inf`.

```
# recorder: trajectory
# software version 0.1.0, revision 88836e1ea317
# configuration sha256 b69d…
# units: s, m, -
time,geo.altitude,aero.mach
0,10,0.0187
```

```python
frame = pd.read_csv("flight.csv", comment="#")
```

## Parquet

One row group, written plainly and without compression. Numbers are 64-bit floating point (`double`), a run's index a 64-bit integer, text UTF-8 strings. The units, notes, software and provenance are in the file's key-value metadata under `flukt`, as JSON. NaN and infinities are kept. The file is about the size of the numbers themselves (8 bytes each): about half the JSON or CSV text of the same results.

```python
import pyarrow.parquet as pq
table = pq.read_table("flight.parquet")     # or pandas.read_parquet, polars.read_parquet
meta = json.loads(table.schema.metadata[b"flukt"])
meta["units"]["geo.altitude"]
```

MATLAB reads it with `parquetread("flight.parquet")`, R with `arrow::read_parquet`.

## MAT

MATLAB's version 5 format, which MATLAB and SciPy read. A file holds two variables, named after the recorder (or the table):

- `trajectory`: a struct with one field per column, each a column vector of doubles (text columns are cell arrays of text).
- `trajectory_info`: a struct with `columns` and `units` (each a struct with the same fields: the column's name as Flukt writes it, and its unit), `notes` (a cell array), `software` and `provenance` (JSON text).

Column names become valid MATLAB names: every run of other characters becomes one underscore (`geo.altitude` becomes `geo_altitude`, `state.velocity.x` becomes `state_velocity_x`), a name that does not begin with a letter gets an `x` before it, names are cut to 63 characters, and a name that would repeat another gets `_2`, `_3` and so on.

```matlab
load("flight.mat")
plot(trajectory.time, trajectory.geo_altitude)
trajectory_info.units.geo_altitude     % 'm'
```

For Simulink, a From Workspace block takes `[trajectory.time, trajectory.geo_altitude]`.

```python
import scipy.io
m = scipy.io.loadmat("flight.mat", simplify_cells=True)
m["trajectory"]["geo_altitude"]
```

## From the programming interfaces

| | Python | C | JavaScript |
|---|---|---|---|
| The rows | `sim.results(name)` (NumPy arrays), `sim.units(name)` | `flukt_recording_column`, `flukt_recording_column_unit` | `sim.results(name)` (`Float64Array`s) |
| As text or bytes | `sim.recording(name, format="json")`: `str` for JSON and CSV, `bytes` for Parquet and MAT; `sim.csv(name)` | `flukt_recording_json`, `flukt_recording_csv` | `sim.recording(name, format)`: a string for JSON and CSV, a `Uint8Array` for Parquet and MAT; `sim.csv(name)` |
| Into a file | `sim.write_recording(name, path)`; `sim.write_outputs(folder, all=True, format="json")` | `flukt_write_recording(sim, name, path)` | (a download of the bytes) |

In C++, `Simulation::recording(name, format)` and `Simulation::write_recording(name, path)`; `recording_table`, `batch_table` and `batch_events_table` give a `ResultTable` that `encode(table, format)` writes in any of the formats (`include/flukt/io/tables.hpp`).

## Reading results back

The check cases of a vehicle file compare a run with a reference written as JSON or CSV, as Flukt writes recorders (`vehicles.md`); `decode` in `tables.hpp` reads those two formats. Parquet and MAT are for other programs to read.

## Limits

- JSON writes NaN and infinities as `null`: a reader cannot tell them apart. CSV, Parquet and MAT keep them.
- Parquet files are not compressed and have no statistics (minimum and maximum per column), which readers use only to skip data.
- A MAT file of version 5 holds less than 2 GB in a variable, and is not compressed; larger results need Parquet.

These are listed in `simplifications.md` too.

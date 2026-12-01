"""Results in JSON (the default), CSV, Parquet and MAT, read by other programs: Python's json,
pandas, pyarrow and SciPy (milestone 23). Run with: python -m pytest tests/python."""

import json
import os
import pathlib
import shutil
import subprocess

import numpy as np
import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
EXAMPLES = SOURCE / "examples"


@pytest.fixture(scope="module")
def sim():
    s = flukt.Simulation.from_file(str(EXAMPLES / "six_dof_rocket.jsonc"))
    s.run()
    assert s.status == "finished"
    return s


def text(x):
    """A MATLAB text as SciPy reads it: an empty text is an empty array."""
    return x if isinstance(x, str) else "".join(np.asarray(x).ravel())


def same(a, b):
    """Equal values, NaN where NaN, bit for bit otherwise."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    return a.shape == b.shape and np.array_equal(a, b, equal_nan=True)


def test_json_is_the_default_and_holds_units_and_provenance(sim, tmp_path):
    results = sim.results("trajectory")
    d = json.loads(sim.recording("trajectory"))
    assert d["format_version"] == 1
    assert d["name"] == "trajectory"
    assert d["columns"] == list(results)
    assert d["units"] == sim.units("trajectory")
    assert d["software"]["version"] == flukt.__version__
    assert d["provenance"]["configuration_sha256"] == sim.provenance["configuration_sha256"]
    for name, values in results.items():
        assert same(d["data"][name], values), name
    # The recorder's file and the outputs without a file name.
    sim.write_recording("trajectory", str(tmp_path / "a" / "trajectory.json"))
    assert json.loads((tmp_path / "a" / "trajectory.json").read_text()) == d
    written = sim.write_outputs(str(tmp_path / "b"), all=True)
    assert sorted(pathlib.Path(p).name for p in written) == [
        "resolved_configuration.json", "six_dof_rocket.json"]


def test_csv_reads_into_pandas(sim, tmp_path):
    pd = pytest.importorskip("pandas")
    path = tmp_path / "trajectory.csv"
    sim.write_recording("trajectory", str(path))
    assert path.read_text() == sim.recording("trajectory", "csv") == sim.csv("trajectory")
    frame = pd.read_csv(path, comment="#")
    for name, values in sim.results("trajectory").items():
        assert same(frame[name], values), name


def test_parquet_reads_into_pyarrow_and_pandas(sim, tmp_path):
    pq = pytest.importorskip("pyarrow.parquet")
    path = tmp_path / "trajectory.parquet"
    sim.write_recording("trajectory", str(path))
    assert path.read_bytes() == sim.recording("trajectory", "parquet")
    table = pq.read_table(path)
    results = sim.results("trajectory")
    assert table.column_names == list(results)
    assert all(str(t) == "double" for t in table.schema.types)
    for name, values in results.items():
        assert same(table.column(name).to_numpy(), values), name
    meta = json.loads(table.schema.metadata[b"flukt"])
    assert meta["units"] == sim.units("trajectory")
    assert meta["provenance"]["configuration_sha256"] == sim.provenance["configuration_sha256"]
    assert meta["software"]["version"] == flukt.__version__
    info = pq.read_metadata(path)
    assert info.num_rows == len(results["time"])
    assert info.created_by.startswith("Flukt version")
    pd = pytest.importorskip("pandas")
    frame = pd.read_parquet(path)
    assert same(frame["geo.altitude"], results["geo.altitude"])


def test_mat_reads_into_scipy(sim, tmp_path):
    scipy_io = pytest.importorskip("scipy.io")
    path = tmp_path / "trajectory.mat"
    sim.write_recording("trajectory", str(path))
    assert path.read_bytes() == sim.recording("trajectory", "mat")
    m = scipy_io.loadmat(path, simplify_cells=True)
    assert sorted(k for k in m if not k.startswith("__")) == ["trajectory", "trajectory_info"]
    data, info = m["trajectory"], m["trajectory_info"]
    results = sim.results("trajectory")
    units = sim.units("trajectory")
    assert list(info["columns"].values()) == list(results)
    for field, column in info["columns"].items():
        assert same(data[field], results[column]), column
        assert text(info["units"][field]) == units[column]
    assert "body_angular_velocity_earth_x" in data
    assert json.loads(info["provenance"])["configuration_sha256"] == \
        sim.provenance["configuration_sha256"]
    assert json.loads(info["software"])["version"] == flukt.__version__
    assert info["notes"] == "recorder: trajectory"


def test_an_unknown_format_is_refused(sim, tmp_path):
    with pytest.raises(RuntimeError, match="the formats of results are json, csv, parquet and mat"):
        sim.recording("trajectory", "xlsx")
    with pytest.raises(RuntimeError, match="must end in .json, .csv, .parquet or .mat"):
        sim.write_recording("trajectory", str(tmp_path / "trajectory.txt"))


def program():
    """The command-line program: the one CTest names, or the one installed with the package."""
    return os.environ.get("FLUKT_PROGRAM") or shutil.which("flukt")


@pytest.mark.skipif(program() is None, reason="the command-line program is not available")
def test_monte_carlo_tables_with_text_and_whole_numbers(tmp_path):
    pq = pytest.importorskip("pyarrow.parquet")
    scipy_io = pytest.importorskip("scipy.io")
    config = str(EXAMPLES / "monte_carlo_rocket.jsonc")
    for fmt in ["json", "parquet", "mat", "csv"]:
        subprocess.run([program(), "monte-carlo", config, "--runs", "8", "--threads", "2",
                        "--out", str(tmp_path), "--format", fmt],
                       check=True, capture_output=True, text=True)
    runs = json.loads((tmp_path / "monte_carlo_rocket.monte_carlo.json").read_text())
    assert runs["name"] == "monte_carlo"
    assert runs["columns"][:3] == ["run", "status", "end_time"]
    assert runs["columns"][-1] == "message"
    assert runs["data"]["run"] == list(range(8))
    assert runs["data"]["status"] == ["finished"] * 8
    assert runs["units"]["geo.speed"] == "m/s"
    assert runs["notes"][0].startswith("monte carlo study of ")

    table = pq.read_table(tmp_path / "monte_carlo_rocket.monte_carlo.parquet")
    assert table.column_names == runs["columns"]
    assert str(table.schema.field("run").type) == "int64"
    assert str(table.schema.field("status").type) == "string"
    assert table.column("status").to_pylist() == runs["data"]["status"]
    assert table.column("message").to_pylist() == runs["data"]["message"]
    for name in runs["columns"][2:-1]:
        assert same(table.column(name).to_numpy(), runs["data"][name]), name

    m = scipy_io.loadmat(tmp_path / "monte_carlo_rocket.monte_carlo.mat", simplify_cells=True)
    mc = m["monte_carlo"]
    assert list(mc["status"]) == runs["data"]["status"]
    assert same(mc["run"], runs["data"]["run"])
    assert same(mc["geo_speed"], runs["data"]["geo.speed"])
    assert m["monte_carlo_info"]["units"]["geo_speed"] == "m/s"

    events = pq.read_table(tmp_path / "monte_carlo_rocket.monte_carlo_events.parquet")
    assert events.column_names[:4] == ["run", "time", "phase", "event"]
    assert events.column("event").to_pylist()[0] == "start"
    csv = (tmp_path / "monte_carlo_rocket.monte_carlo.csv").read_text()
    assert "\nrun,status,end_time," in csv

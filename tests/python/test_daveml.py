"""Tests of tools/daveml_to_flukt.py: a small DAVE-ML model with the parts of the format the
translator supports, translated and evaluated by Flukt, against the same formulas in Python."""

import json
import math
import os
import pathlib
import subprocess
import sys

import pytest

import flukt

SOURCE = pathlib.Path(os.environ.get("FLUKT_SOURCE_DIR", pathlib.Path(__file__).parents[2]))
TRANSLATOR = SOURCE / "tools" / "daveml_to_flukt.py"

MODEL = """<?xml version="1.0" encoding="UTF-8"?>
<DAVEfunc xmlns="http://daveml.org/2010/DAVEML">
  <fileHeader name="Test model"><author name="Flukt tests"/><creationDate date="2026-11-16"/></fileHeader>
  <variableDef name="inputX" varID="x" units="nd" minValue="-2" maxValue="2"><isInput/></variableDef>
  <variableDef name="inputY" varID="y" units="nd" initialValue="0.5"><isInput/></variableDef>
  <variableDef name="gain" varID="k" units="nd" initialValue="3"/>
  <variableDef name="arithmetic" varID="a" units="nd"><calculation><math xmlns="http://www.w3.org/1998/Math/MathML">
    <apply><minus/>
      <apply><divide/><apply><power/><apply><plus/><ci>x</ci><ci>y</ci><cn>1</cn></apply><cn>2</cn></apply><cn>2</cn></apply>
      <apply><times/><ci>k</ci><apply><abs/><ci>y</ci></apply><cn type="e-notation">1.5<sep/>-1</cn></apply>
    </apply></math></calculation></variableDef>
  <variableDef name="pieces" varID="p" units="nd"><calculation><math xmlns="http://www.w3.org/1998/Math/MathML">
    <piecewise>
      <piece><apply><sin/><ci>x</ci></apply><apply><gt/><ci>x</ci><cn>0</cn></apply></piece>
      <piece><cn>5</cn><apply><eq/><ci>x</ci><cn>0</cn></apply></piece>
      <otherwise><apply><cos/><ci>x</ci></apply></otherwise>
    </piecewise></math></calculation></variableDef>
  <variableDef name="functions" varID="f" units="nd"><calculation><math xmlns="http://www.w3.org/1998/Math/MathML">
    <apply><plus/>
      <apply><max/><ci>x</ci><ci>y</ci><cn>-1</cn></apply>
      <apply><min/><ci>x</ci><ci>y</ci></apply>
      <apply><quotient/><cn>7</cn><cn>2</cn></apply>
      <apply><rem/><cn>7</cn><cn>2</cn></apply>
      <apply><root/><degree><cn>3</cn></degree><cn>27</cn></apply>
      <apply><log/><logbase><cn>2</cn></logbase><cn>8</cn></apply>
      <apply><ln/><apply><exp/><cn>1.25</cn></apply></apply>
      <apply><ceiling/><cn>1.2</cn></apply>
      <apply><floor/><cn>-1.2</cn></apply>
      <apply><arctan/><ci>y</ci></apply>
      <apply><csymbol definitionURL="http://daveml.org/function_spaces.html#atan2" encoding="text">atan2</csymbol><ci>y</ci><ci>x</ci></apply>
    </apply></math></calculation></variableDef>
  <variableDef name="logic" varID="g" units="nd"><calculation><math xmlns="http://www.w3.org/1998/Math/MathML">
    <apply><or/>
      <apply><and/><apply><geq/><ci>x</ci><cn>0</cn></apply><apply><not/><apply><lt/><ci>y</ci><cn>0</cn></apply></apply></apply>
      <apply><leq/><ci>x</ci><cn>-1.5</cn></apply>
    </apply></math></calculation></variableDef>
  <variableDef name="limitedOutput" varID="lim" units="nd" maxValue="0.75"><calculation><math xmlns="http://www.w3.org/1998/Math/MathML">
    <apply><times/><cn>0.5</cn><ci>x</ci></apply></math></calculation></variableDef>
  <variableDef name="simpleTable" varID="t1" units="nd"/>
  <variableDef name="griddedTable" varID="t2" units="nd"/>
  <breakpointDef bpID="BPX"><bpVals>-1, 0, 1</bpVals></breakpointDef>
  <breakpointDef bpID="BPY"><bpVals>0, 1</bpVals></breakpointDef>
  <function name="simple">
    <independentVarPts varID="y">0, 1, 2</independentVarPts>
    <dependentVarPts varID="t1">10, 20, 40</dependentVarPts>
  </function>
  <function name="gridded">
    <independentVarRef varID="x" extrapolate="min"/>
    <independentVarRef varID="y" extrapolate="both"/>
    <dependentVarRef varID="t2"/>
    <functionDefn><griddedTableDef gtID="T2"><breakpointRefs><bpRef bpID="BPX"/><bpRef bpID="BPY"/></breakpointRefs>
      <dataTable>1, 2,  3, 5,  4, 8</dataTable></griddedTableDef></functionDefn>
  </function>
</DAVEfunc>
"""


def interp(xs, ys, x):
    """Linear interpolation with linear extrapolation."""
    i = max(0, min(len(xs) - 2, sum(1 for b in xs[1:-1] if x >= b)))
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])


def expected(x_in, y):
    x = max(-2.0, min(2.0, x_in))  # the input's limits
    a = (x + y + 1) ** 2 / 2 - 3 * abs(y) * 0.15
    p = math.sin(x) if x > 0 else (5.0 if x == 0 else math.cos(x))
    f = (max(x, y, -1) + min(x, y) + 3 + 1 + 3 + 3 + 1.25 + 2 - 2 + math.atan(y) + math.atan2(y, x))
    g = 1.0 if (x >= 0 and not y < 0) or x <= -1.5 else 0.0
    lim = min(0.5 * x, 0.75)
    t1 = interp([0, 1, 2], [10, 20, 40], max(0.0, min(2.0, y)))
    # Extrapolated below the first axis only, and in both directions along the second.
    xc = min(x, 1.0)
    rows = [interp([0, 1], r, y) for r in ([1, 2], [3, 5], [4, 8])]
    t2 = interp([-1, 0, 1], rows, xc)
    return {"a": a, "p": p, "f": f, "g": g, "lim": lim, "t1": t1, "t2": t2}


@pytest.fixture(scope="module")
def model(tmp_path_factory):
    folder = tmp_path_factory.mktemp("daveml")
    (folder / "test.dml").write_text(MODEL, encoding="utf-8")
    subprocess.run([sys.executable, str(TRANSLATOR), str(folder / "test.dml"), "m",
                    str(folder / "test.jsonc")], check=True, capture_output=True)
    config = {"format_version": 1, "include": ["test.jsonc"],
              "run": {"central_body": "flat_earth"}, "setup": {"stop": "time >= 1"}}
    return flukt.Model.from_text(json.dumps(config), str(folder))


@pytest.mark.parametrize("x, y", [(0.3, 0.5), (-0.7, 1.4), (0.0, -0.2), (-1.6, 2.5),
                                  (3.0, -0.6), (-5.0, 0.25)])
def test_translated_model_matches_its_formulas(model, x, y):
    sim = flukt.Simulation(model, {"m.x": x, "m.y": y})
    for name, value in expected(x, y).items():
        assert sim.get("m." + name) == pytest.approx(value, rel=1e-12, abs=1e-12), name


def test_inputs_have_their_initial_values(model):
    sim = flukt.Simulation(model)
    assert sim.get("m.y") == 0.5
    assert sim.get("m.x") == 0.0

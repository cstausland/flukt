"""Translates a DAVE-ML model (ANSI/AIAA S-119) into a Flukt configuration file to include.

    python tools/daveml_to_flukt.py model.dml prefix output.jsonc [checks.json]

Every variable of the model becomes a Flukt variable named prefix.varID: a number, an expression
(from its MathML calculation), or a table (from a function with a gridded table). The model's
inputs become stored variables with their initial values (zero if they have none); the including
configuration binds them by giving them definitions of its own, such as
"f16_aero.alpha": "aero.alpha * 180 / pi". Units stay those of the model; the file lists them.

The optional checks.json receives the model's own check cases (checkData static shots): their
inputs, the expected outputs and tolerances, as prefixed names, for a test to compare against.

Supported: variableDef with calculation in content MathML (arithmetic, powers, roots,
exponentials and logarithms, trigonometric functions, abs, floor, ceiling, min, max, quotient,
rem, comparisons, logical operators, piecewise, and the DAVE-ML atan2 csymbol); breakpointDef;
function with independentVarRef and griddedTableDef or griddedTableRef (any number of
dimensions, linear interpolation, with extrapolate and min/max limits on each input), or with
independentVarPts and dependentVarPts. Not supported (an error names them): ungridded tables,
interpolation other than linear, and dynamic models (state variables). The model must be
written in this subset; the NASA check-case models are.
"""

import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def local(tag):
    return tag.split("}")[-1]


def children(e, name=None):
    return [c for c in e if isinstance(c.tag, str) and (name is None or local(c.tag) == name)]


def child(e, name):
    for c in e:
        if isinstance(c.tag, str) and local(c.tag) == name:
            return c
    return None


def numbers(text):
    return [float(x) for x in re.split(r"[\s,]+", text.strip()) if x]


class Translator:
    def __init__(self, root, prefix):
        self.root = root
        self.prefix = prefix
        self.vars = {}  # varID -> info
        self.order = []
        self.names = {}  # variable name -> varID
        self.breakpoints = {}
        self.tables = {}
        self.extra = {}  # helper variables: name -> definition
        self.extra_comments = {}

    def name(self, var_id):
        clean = re.sub(r"[^A-Za-z0-9_]", "_", var_id)
        if not re.match(r"[A-Za-z_]", clean):
            clean = "v_" + clean
        return self.prefix + "." + clean

    # -- reading ---------------------------------------------------------------------------

    def read(self):
        for e in self.root.iter():
            if not isinstance(e.tag, str):
                continue
            tag = local(e.tag)
            if tag == "breakpointDef":
                self.breakpoints[e.get("bpID")] = numbers(child(e, "bpVals").text)
            elif tag == "griddedTableDef" and e.get("gtID"):
                self.tables[e.get("gtID")] = e
            elif tag in ("ungriddedTableDef", "ungriddedTableRef"):
                raise SystemExit("ungridded tables are not supported")
        defs = [v for v in self.root if isinstance(v.tag, str) and local(v.tag) == "variableDef"]
        # First the variables and their limits, so that references to a limited input can go
        # through its limited value wherever they appear.
        for v in defs:
            if child(v, "isState") is not None or child(v, "isStateDeriv") is not None:
                raise SystemExit(f"variable {v.get('varID')}: dynamic models (state "
                                 "variables) are not supported")
            desc = child(v, "description")
            info = {"name": v.get("name"), "units": v.get("units", ""),
                    "initial": v.get("initialValue"),
                    "input": child(v, "isInput") is not None,
                    "output": child(v, "isOutput") is not None,
                    "min": float(v.get("minValue")) if v.get("minValue") is not None else None,
                    "max": float(v.get("maxValue")) if v.get("maxValue") is not None else None,
                    "description": " ".join(desc.text.split()) if desc is not None and desc.text else "",
                    "definition": None}
            self.vars[v.get("varID")] = info
            self.order.append(v.get("varID"))
            if v.get("name") and v.get("name") not in self.names:
                self.names[v.get("name")] = v.get("varID")
        for v in defs:
            calc = child(v, "calculation")
            if calc is not None:
                self.vars[v.get("varID")]["definition"] = self.math(child(calc, "math"))
        for f in self.root:
            if isinstance(f.tag, str) and local(f.tag) == "function":
                self.function(f)
        # DAVE-ML's minValue and maxValue limit a variable's value. A computed variable is
        # limited where it is defined; an input keeps the value bound to it, and the model reads
        # it through a limited copy.
        for var_id in self.order:
            v = self.vars[var_id]
            if v["min"] is None and v["max"] is None:
                continue
            if v["input"]:
                self.extra[self.ref(var_id)] = self.limit(self.name(var_id), v["min"], v["max"])
                self.extra_comments[self.ref(var_id)] = f"{v['name']}, limited as the model says"
            elif isinstance(v["definition"], dict):
                raw = self.name(var_id) + "_unlimited"
                self.extra[raw] = v["definition"]
                self.extra_comments[raw] = f"{v['name']} before its limits"
                v["definition"] = self.limit(raw, v["min"], v["max"])
            elif v["definition"] is not None:
                v["definition"] = self.limit(v["definition"], v["min"], v["max"])

    def ref(self, var_id):
        """The name under which the model reads a variable: a limited copy for inputs with
        limits."""
        v = self.vars.get(var_id)
        if v is not None and v["input"] and (v["min"] is not None or v["max"] is not None):
            return self.name(var_id) + "_limited"
        return self.name(var_id)

    @staticmethod
    def limit(text, lo, hi):
        if lo is not None and hi is not None:
            return f"clamp({text}, {lo!r}, {hi!r})"
        if lo is not None:
            return f"max({text}, {lo!r})"
        return f"min({text}, {hi!r})"

    # -- MathML ----------------------------------------------------------------------------

    def math(self, m):
        items = [c for c in m if isinstance(c.tag, str)]
        if len(items) != 1:
            raise SystemExit("a calculation must hold one MathML expression")
        return self.expr(items[0])

    def expr(self, e):
        tag = local(e.tag)
        if tag == "ci":
            # The variable may be defined later in the file; Flukt reports unknown names.
            return self.ref(e.text.strip())
        if tag == "cn":
            kind = e.get("type", "real")
            parts = [e.text or ""] + [(s.tail or "") for s in e if local(s.tag) == "sep"]
            parts = [p.strip() for p in parts]
            if kind == "e-notation":
                return f"({float(parts[0] + 'e' + parts[1])!r})"
            if kind == "rational":
                return f"({float(parts[0])!r} / {float(parts[1])!r})"
            if kind in ("integer", "real", "double"):
                value = float(parts[0])
                return repr(value) if value >= 0 else f"({value!r})"
            raise SystemExit(f"cn of type {kind} is not supported")
        if tag in ("pi", "true", "false"):
            return tag
        if tag == "exponentiale":
            return "exp(1)"
        if tag == "piecewise":
            return self.piecewise(e)
        if tag != "apply":
            raise SystemExit(f"MathML element <{tag}> is not supported")
        items = [c for c in e if isinstance(c.tag, str)]
        op = items[0]
        opname = local(op.tag)
        args = items[1:]
        if opname == "piecewise" and not args:
            return self.piecewise(op)
        if opname == "csymbol":
            name = (op.get("definitionURL", "") + " " + (op.text or "")).lower()
            if "atan2" in name and len(args) == 2:
                return f"atan2({self.expr(args[0])}, {self.expr(args[1])})"
            raise SystemExit(f"csymbol {op.text!r} is not supported")
        # Qualifiers such as <degree> and <logbase>.
        qualifiers = {local(a.tag): a for a in args if local(a.tag) in ("degree", "logbase")}
        args = [a for a in args if local(a.tag) not in ("degree", "logbase")]
        x = [self.expr(a) for a in args]
        nary = {"plus": " + ", "times": " * ", "and": " && ", "or": " || "}
        if opname in nary:
            return "(" + nary[opname].join(x) + ")"
        if opname == "minus":
            return f"(-{x[0]})" if len(x) == 1 else f"({x[0]} - {x[1]})"
        if opname == "divide":
            return f"({x[0]} / {x[1]})"
        if opname == "power":
            return f"({x[0]} ^ {x[1]})"
        if opname == "root":
            if "degree" in qualifiers:
                d = self.expr(child(qualifiers["degree"], "cn"))
                return f"({x[0]} ^ (1 / {d}))"
            return f"sqrt({x[0]})"
        functions = {"abs": "abs", "sin": "sin", "cos": "cos", "tan": "tan", "arcsin": "asin",
                     "arccos": "acos", "arctan": "atan", "sinh": "sinh", "cosh": "cosh",
                     "tanh": "tanh", "exp": "exp", "ln": "log", "floor": "floor",
                     "ceiling": "ceil"}
        if opname in functions:
            return f"{functions[opname]}({x[0]})"
        if opname == "log":
            if "logbase" in qualifiers:
                b = self.expr(child(qualifiers["logbase"], "cn"))
                return f"(log({x[0]}) / log({b}))"
            return f"log10({x[0]})"
        if opname in ("max", "min"):
            out = x[-1]
            for a in reversed(x[:-1]):
                out = f"{opname}({a}, {out})"
            return out
        if opname == "quotient":
            return f"floor({x[0]} / {x[1]})"
        if opname == "rem":
            return f"mod({x[0]}, {x[1]})"
        if opname == "not":
            return f"(!{x[0]})"
        if opname == "xor":
            return f"(({x[0]} != 0) != ({x[1]} != 0))"
        compare = {"eq": "==", "neq": "!=", "gt": ">", "lt": "<", "geq": ">=", "leq": "<="}
        if opname in compare:
            pairs = [f"({x[i]} {compare[opname]} {x[i + 1]})" for i in range(len(x) - 1)]
            return pairs[0] if len(pairs) == 1 else "(" + " && ".join(pairs) + ")"
        raise SystemExit(f"MathML operator <{opname}> is not supported")

    def piecewise(self, p):
        pieces = []
        otherwise = None
        for c in p:
            if not isinstance(c.tag, str):
                continue
            if local(c.tag) == "piece":
                value, condition = [g for g in c if isinstance(g.tag, str)]
                pieces.append((self.expr(value), self.expr(condition)))
            elif local(c.tag) == "otherwise":
                otherwise = self.expr([g for g in c if isinstance(g.tag, str)][0])
        if otherwise is None:
            raise SystemExit("a piecewise without <otherwise> is not supported")
        out = otherwise
        for value, condition in reversed(pieces):
            out = f"if({condition}, {value}, {out})"
        return out

    # -- functions -------------------------------------------------------------------------

    def function(self, f):
        defn = child(f, "functionDefn")
        if defn is not None:
            dep = child(f, "dependentVarRef").get("varID")
            refs = children(f, "independentVarRef")
            table = child(defn, "griddedTableDef")
            if table is None:
                ref = child(defn, "griddedTableRef")
                if ref is None:
                    raise SystemExit(f"function for {dep}: only gridded tables are supported")
                table = self.tables[ref.get("gtID")]
            axes = [self.breakpoints[b.get("bpID")]
                    for b in children(child(table, "breakpointRefs"), "bpRef")]
            values = numbers(child(table, "dataTable").text)
        else:
            # The simple form: one input, its breakpoints and the values listed directly; the
            # elements name the variables and carry the input's attributes.
            pts = child(f, "independentVarPts")
            dep = child(f, "dependentVarPts").get("varID")
            refs = [pts]
            axes = [numbers(pts.text)]
            values = numbers(child(f, "dependentVarPts").text)
        if len(axes) != len(refs):
            raise SystemExit(f"function for {dep}: {len(refs)} inputs but {len(axes)} axes")
        expected = 1
        for a in axes:
            expected *= len(a)
        if expected != len(values):
            raise SystemExit(f"function for {dep}: {len(values)} values for a grid of {expected}")
        inputs, modes = [], []
        for k, (r, axis) in enumerate(zip(refs, axes)):
            if r.get("interpolate") not in (None, "linear"):
                raise SystemExit(f"function for {dep}: only linear interpolation is supported")
            var = self.ref(r.get("varID"))
            extrapolate = r.get("extrapolate", "neither")
            lo = float(r.get("min")) if r.get("min") is not None else None
            hi = float(r.get("max")) if r.get("max") is not None else None
            # One-sided extrapolation: clamp the input on the side that does not extrapolate,
            # and let the table extrapolate linearly.
            if extrapolate == "neither":
                modes.append("clamp")
            else:
                modes.append("linear")
                if extrapolate == "min":
                    hi = axis[-1] if hi is None else min(hi, axis[-1])
                elif extrapolate == "max":
                    lo = axis[0] if lo is None else max(lo, axis[0])
            # Limits of the input that lie inside the table's range (beyond it, clamping the
            # table already does it).
            if extrapolate == "neither":
                lo = lo if lo is not None and lo > axis[0] else None
                hi = hi if hi is not None and hi < axis[-1] else None
            if lo is not None or hi is not None:
                helper = f"{self.name(dep)}_input{k + 1}"
                text = var
                if lo is not None:
                    text = f"max({text}, {lo!r})"
                if hi is not None:
                    text = f"min({text}, {hi!r})"
                self.extra[helper] = text
                self.extra_comments[helper] = f"input {k + 1} of {dep}, limited"
                var = helper
            inputs.append(var)
        self.vars[dep]["definition"] = {"table": {"axes": axes, "values": values},
                                        "inputs": inputs,
                                        "out_of_range": modes if len(set(modes)) > 1 else modes[0]}

    # -- writing ---------------------------------------------------------------------------

    def definitions(self):
        out = []
        for var_id in self.order:
            v = self.vars[var_id]
            d = v["definition"]
            if d is None:
                initial = float(v["initial"]) if v["initial"] is not None else 0.0
                d = {"initial": initial} if v["input"] else initial
                if not v["input"] and v["initial"] is None:
                    raise SystemExit(f"variable {var_id} has no definition and no initial value")
            out.append((self.name(var_id), d, v))
        for name, d in self.extra.items():
            out.append((name, d, {"name": "", "units": "", "description": self.extra_comments[name],
                                  "input": False, "output": False}))
        return out

    def checks(self):
        shots = []
        data = None
        for e in self.root:
            if isinstance(e.tag, str) and local(e.tag) == "checkData":
                data = e
        if data is None:
            return shots

        def signals(e):
            out = {}
            if e is None:
                return out
            for s in children(e, "signal"):
                key = child(s, "varID")
                if key is not None:
                    var_id = key.text.strip()
                else:
                    var_id = self.names[child(s, "signalName").text.strip()]
                tol = child(s, "tol")
                out[self.name(var_id)] = {"value": float(child(s, "signalValue").text),
                                          "tol": float(tol.text) if tol is not None else None}
            return out
        for shot in children(data, "staticShot"):
            shots.append({"name": shot.get("name"),
                          "inputs": {k: v["value"] for k, v in signals(child(shot, "checkInputs")).items()},
                          "outputs": signals(child(shot, "checkOutputs")),
                          "internal": {k: v["value"] for k, v in signals(child(shot, "internalValues")).items()}})
        return shots


def format_value(d):
    if isinstance(d, dict) and "table" in d:
        axes = ",\n            ".join(json.dumps(a) for a in d["table"]["axes"])
        n_last = len(d["table"]["axes"][-1])
        rows = [d["table"]["values"][i:i + n_last] for i in range(0, len(d["table"]["values"]), n_last)]
        values = ",\n            ".join(", ".join(repr(x) for x in r) for r in rows)
        return ("{\n        \"table\": {\n          \"axes\": [\n            " + axes +
                "\n          ],\n          \"values\": [\n            " + values +
                "\n          ]\n        },\n        \"inputs\": " + json.dumps(d["inputs"]) +
                ",\n        \"out_of_range\": " + json.dumps(d["out_of_range"]) + "\n      }")
    return json.dumps(d)


def main():
    source, prefix, output = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
    root = ET.parse(source).getroot()
    t = Translator(root, prefix)
    t.read()
    defs = t.definitions()
    header = child(root, "fileHeader")
    title = header.get("name", source.name) if header is not None else source.name
    lines = [f"// {title}: translated from {source.name} (DAVE-ML) by tools/daveml_to_flukt.py.",
             "// Do not edit; translate again. Units are the model's own.", "//",
             "// Inputs, to bind in the including configuration:"]
    for name, d, v in defs:
        if v["input"]:
            lines.append(f"//   {name:34s} {v['name']} ({v['units']})")
    lines.append("// Outputs:")
    for name, d, v in defs:
        if v["output"]:
            lines.append(f"//   {name:34s} {v['name']} ({v['units']})")
    lines += ["{", '  "format_version": 1,', '  "setup": {', '    "variables": {']
    body = []
    for name, d, v in defs:
        note = ", ".join(x for x in [v["name"], v["units"]] if x)
        comment = f"      // {note}" + (": " + v["description"] if v["description"] else "")
        body.append(comment[:160] + "\n" + f"      {json.dumps(name)}: {format_value(d)}")
    lines.append(",\n".join(body))
    lines += ["    }", "  }", "}", ""]
    output.write_text("\n".join(lines), encoding="utf-8", newline="\n")
    print("wrote", output, "with", len(defs), "variables")
    if len(sys.argv) > 4:
        shots = t.checks()
        Path(sys.argv[4]).write_text(json.dumps({"source": source.name, "shots": shots}, indent=1)
                                     + "\n", encoding="utf-8", newline="\n")
        print("wrote", sys.argv[4], "with", len(shots), "check cases")


if __name__ == "__main__":
    main()

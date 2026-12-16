# Checks the file reader of pointloom_to_revit.py without Revit: python scripts/test_pointloom_to_revit.py [file.revit.txt]
import sys, os
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "pointloom_to_revit.py"), encoding="utf-8").read()
import math
ns = {"math": math}
exec(src.split("# --- parse start")[1].split("# --- parse end")[0].split("\n", 1)[1], ns)
parse = ns["parse"]
survey_shift = ns["survey_shift"]
square = ns["square"]
a, b, p = square([0.0, 0.0, 1.0], [10.0, 0.014, 1.0], [[5.0, 0.007, 2.0]])
assert abs(a[1] - b[1]) < 1e-9 and abs(a[1] - 0.007) < 1e-6 and abs(p[0] - 5.0) < 1e-9 and p[2] == 2.0, (a, b, p)
assert square([0.0, 0.0, 0.0], [10.0, 5.0, 0.0]) == [[0.0, 0.0, 0.0], [10.0, 5.0, 0.0]]
# 40 m at 0.1 degrees would move its ends 35 mm: left as scanned
assert square([0.0, 0.0, 0.0], [40.0, 0.07, 0.0]) == [[0.0, 0.0, 0.0], [40.0, 0.07, 0.0]]
import json
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "pointloom_to_revit.dyn"), encoding="utf-8") as f:
    nodes = json.load(f)["Nodes"]
assert [n["Code"] for n in nodes if n.get("NodeType") == "PythonScriptNode"] == [src], "run: python scripts/make_dyn.py"

sample = "\n".join([
    "pointloom-revit\t1", "base\t436000.000\t919000.000\t12.000",
    "pipe\t0\tDN200\t200.0\t219.1\t0\t0\t0\t1\t0\t0", "pipe\t1\tDN200\t200.0\t219.1\t1\t0\t0\t1\t2\t0",
    "elbow\t0\t1\t1\t0", "tee\t0\t1\t1\t1",
    "frame\t5\tcolumn\tHEA 140\ti\t133.0\t140.0\t5.5\t8.5\t1\t1\t0\t1\t1\t3", "xdir\t5\t1.000000\t0.000000\t0.000000",
    "wall\t6\tWall 200\t200.0\t3.0000\t0\t0\t0\t4\t0\t0", "opening\t6\twindow\t1\t0\t1\t2\t0\t2.2", "slab\t7\tSlab 200 cm\t200.0\t0\t0\t0\t5\t0\t0\t5\t4\t0\t0\t4\t0",
    "loop\t7\t0\t0\t0\t5\t0\t0\t5\t2\t0\t2\t2\t0\t2\t4\t0\t0\t4\t0", "loop\t7\t0.5\t0.5\t0\t1\t0.5\t0\t1\t1\t0"])
m = parse(sample)
assert m["base"] == [436000.0, 919000.0, 12.0] and len(m["pipes"]) == 2
assert m["elbows"] == [((0, 1), (1, 0))] and m["tees"] == [((0, 1), (1, 1))]
f = m["frames"][5]
assert f["role"] == "column" and f["sizes"] == [133.0, 140.0, 5.5, 8.5] and f["b"] == [1.0, 1.0, 3.0] and f["xdir"] == [1.0, 0.0, 0.0]
assert m["walls"][0]["openings"] == [{"kind": "window", "a": [1.0, 0.0, 1.0], "b": [2.0, 0.0, 2.2]}]
assert m["walls"][0]["height"] == 3.0 and m["walls"][0]["b"] == [4.0, 0.0, 0.0] and m["slabs"][0]["corners"][2] == [5.0, 4.0, 0.0]
assert len(m["slabs"][0]["loops"]) == 2 and len(m["slabs"][0]["loops"][0]) == 6 and m["slabs"][0]["loops"][0][3] == [2.0, 2.0, 0.0]
for bad in ("nothing", "pointloom-revit\t1\npipe\t0\tDN200", "pointloom-revit\t1\nwhat\t1"):
    try:
        parse(bad)
        raise SystemExit("should have failed: %r" % bad)
    except ValueError:
        pass
# the internal origin sits at survey (435990, 918990, 10) m = (1430512.6, 3015157.5, 32.8) ft: the base is 10, 10, 2 m from it
sh = survey_shift([436000.0, 919000.0, 12.0], [435990.0 / 0.3048, 918990.0 / 0.3048, 10.0 / 0.3048], 0.0)
assert all(abs(a - b) < 1e-6 for a, b in zip(sh, [10.0, 10.0, 2.0])), sh
for args in (([436000.0, 919000.0, 12.0], [0.0, 0.0, 0.0], 0.0), ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0.3)):
    try:
        survey_shift(*args)
        raise SystemExit("should have failed: %r" % (args,))
    except ValueError:
        pass
if len(sys.argv) > 1:
    real = parse(open(sys.argv[1], encoding="utf-8").read())
    print("real file:", len(real["pipes"]), "pipes,", len(real["elbows"]), "elbows,", len(real["tees"]), "tees,", len(real["frames"]), "frames")
print("ok")

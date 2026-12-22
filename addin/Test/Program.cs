// The same cases as scripts/test_pointloom_to_revit.py.
using Pointloom;

void Check(bool ok, string what)
{
    if (!ok) throw new Exception("failed: " + what);
}
bool Near(IEnumerable<double> a, params double[] b) => a.Zip(b).All(p => Math.Abs(p.First - p.Second) < 1e-6);
void Fails(Action act, string what)
{
    try { act(); }
    catch (Exception e) when (e is FormatException or ArgumentException) { return; }
    throw new Exception("should have failed: " + what);
}

var s = Model.Square(new double[] { 0, 0, 1 }, new double[] { 10, 0.014, 1 }, new[] { new[] { 5, 0.007, 2 } });
Check(Math.Abs(s[0][1] - s[1][1]) < 1e-9 && Math.Abs(s[0][1] - 0.007) < 1e-6 && Math.Abs(s[2][0] - 5) < 1e-9 && s[2][2] == 2, "square");
Check(Near(Model.Square(new double[] { 0, 0, 0 }, new double[] { 10, 5, 0 })[1], 10, 5, 0), "far off the axes is left");
Check(Near(Model.Square(new double[] { 0, 0, 0 }, new double[] { 40, 0.07, 0 })[1], 40, 0.07, 0), "long wall is left");

var sample = string.Join("\n",
    "pointloom-revit\t1", "base\t436000.000\t919000.000\t12.000",
    "pipe\t0\tDN200\t200.0\t219.1\t0\t0\t0\t1\t0\t0", "pipe\t1\tDN200\t200.0\t219.1\t1\t0\t0\t1\t2\t0",
    "elbow\t0\t1\t1\t0", "tee\t0\t1\t1\t1",
    "frame\t5\tcolumn\tHEA 140\ti\t133.0\t140.0\t5.5\t8.5\t1\t1\t0\t1\t1\t3", "xdir\t5\t1.000000\t0.000000\t0.000000",
    "wall\t6\tWall 200\t200.0\t3.0000\t0\t0\t0\t4\t0\t0", "opening\t6\twindow\t1\t0\t1\t2\t0\t2.2", "slab\t7\tSlab 200 cm\t200.0\t0\t0\t0\t5\t0\t0\t5\t4\t0\t0\t4\t0",
    "loop\t7\t0\t0\t0\t5\t0\t0\t5\t2\t0\t2\t2\t0\t2\t4\t0\t0\t4\t0", "loop\t7\t0.5\t0.5\t0\t1\t0.5\t0\t1\t1\t0");
var m = Model.Parse(sample);
Check(Near(m.Base, 436000, 919000, 12) && m.Pipes.Count == 2, "base and pipes");
Check(m.Elbows[0] == ((0, 1), (1, 0)) && m.Tees[0] == ((0, 1), (1, 1)), "joints");
var f = m.Frames[5];
Check(f.Role == "column" && Near(f.Sizes, 133, 140, 5.5, 8.5) && Near(f.B, 1, 1, 3) && Near(f.XDir, 1, 0, 0), "frame");
var w = m.Walls[0];
Check(w.Openings.Single().Kind == "window" && Near(w.Openings[0].B, 2, 0, 2.2) && w.Height == 3 && Near(w.B, 4, 0, 0), "wall");
var slab = m.Slabs[0];
Check(Near(slab.Corners[2], 5, 4, 0) && slab.Loops.Count == 2 && slab.Loops[0].Length == 6 && Near(slab.Loops[0][3], 2, 2, 0), "slab");
foreach (var bad in new[] { "nothing", "pointloom-revit\t1\npipe\t0\tDN200", "pointloom-revit\t1\nwhat\t1", "pointloom-revit\t1\nopening\t9\tdoor\t0\t0\t0\t1\t1\t1" })
    Fails(() => Model.Parse(bad), bad);
var shift = Model.SurveyShift(new double[] { 436000, 919000, 12 }, new[] { 435990 / 0.3048, 918990 / 0.3048, 10 / 0.3048 }, 0);
Check(Near(shift, 10, 10, 2), "survey shift");
Fails(() => Model.SurveyShift(new double[] { 436000, 919000, 12 }, new double[3], 0), "no shared coordinates");
Fails(() => Model.SurveyShift(new double[3], new double[3], 0.3), "rotated north");
Check(Math.Abs(Model.SectionAngle(new double[3], new double[] { 0, 0, 3 }, new double[] { 1, 0, 0 }, true)) < 1e-9, "column up");
Check(Math.Abs(Model.SectionAngle(new double[3], new double[] { 3, 0, 0 }, new double[] { 0, 1, 0 }, false)) < 1e-9, "beam up");
Console.WriteLine("ok");

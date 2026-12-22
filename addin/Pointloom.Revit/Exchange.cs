// The file Pointloom writes for Revit (see src/processing/revit.rs), read and measured without the Revit API.
// The same rules as scripts/pointloom_to_revit.py, which the Dynamo graph uses: change both.
using System.Globalization;

namespace Pointloom;

public record Pipe(string Name, double Nominal, double Outer, double[] A, double[] B);
public record Frame(string Role, string Name, string Shape, double[] Sizes, double[] A, double[] B)
{
    public double[] XDir { get; set; } = { 1, 0, 0 };
}
public record Opening(string Kind, double[] A, double[] B);
public record Wall(int Id, string Name, double Thick, double Height, double[] A, double[] B)
{
    public List<Opening> Openings { get; } = new();
}
public record Slab(int Id, string Name, double Thick, double[][] Corners)
{
    public List<double[][]> Loops { get; } = new();
}

public class Model
{
    public double[] Base = { 0, 0, 0 };
    public SortedDictionary<int, Pipe> Pipes = new();
    public List<((int Pipe, int End) A, (int Pipe, int End) B)> Elbows = new();
    public List<((int First, int Second) Run, (int Pipe, int End) Branch)> Tees = new();
    public SortedDictionary<int, Frame> Frames = new();
    public List<Wall> Walls = new();
    public List<Slab> Slabs = new();

    public static Model Parse(string text)
    {
        var rows = text.Split('\n').Select(l => l.TrimEnd('\r')).Where(l => l.Trim().Length > 0).Select(l => l.Split('\t')).ToList();
        if (rows.Count == 0 || rows[0].Length < 2 || rows[0][0] != "pointloom-revit" || rows[0][1] != "1")
            throw new FormatException("not a Pointloom Revit file (first line should be: pointloom-revit<TAB>1)");
        var m = new Model();
        for (int n = 1; n < rows.Count; n++)
        {
            var r = rows[n];
            double D(int i) => double.Parse(r[i], CultureInfo.InvariantCulture);
            int I(int i) => int.Parse(r[i], CultureInfo.InvariantCulture);
            double[] P(int i) => new[] { D(i), D(i + 1), D(i + 2) };
            try
            {
                switch (r[0])
                {
                    case "base": m.Base = P(1); break;
                    case "pipe": m.Pipes[I(1)] = new Pipe(r[2], D(3), D(4), P(5), P(8)); break;
                    case "elbow": m.Elbows.Add(((I(1), I(2)), (I(3), I(4)))); break;
                    case "tee": m.Tees.Add(((I(1), I(2)), (I(3), I(4)))); break;
                    case "frame": m.Frames[I(1)] = new Frame(r[2], r[3], r[4], new[] { D(5), D(6), D(7), D(8) }, P(9), P(12)); break;
                    case "wall": m.Walls.Add(new Wall(I(1), r[2], D(3), D(4), P(5), P(8))); break;
                    case "slab": m.Slabs.Add(new Slab(I(1), r[2], D(3), new[] { P(4), P(7), P(10), P(13) })); break;
                    case "loop":
                        // a ring of the outline of the slab before it: the first is the outside, the others holes
                        if ((r.Length - 2) % 3 != 0 || r.Length - 2 < 9) throw new FormatException("a slab outline needs 3 or more points");
                        m.Slabs[^1].Loops.Add(Enumerable.Range(0, (r.Length - 2) / 3).Select(j => P(2 + 3 * j)).ToArray());
                        break;
                    case "opening": m.Walls.Last(w => w.Id == I(1)).Openings.Add(new Opening(r[2], P(3), P(6))); break;
                    case "xdir": m.Frames[I(1)].XDir = P(2); break;
                    default: throw new FormatException("unknown row type " + r[0]);
                }
            }
            catch (Exception e) when (e is IndexOutOfRangeException or FormatException or OverflowException or KeyNotFoundException or InvalidOperationException or ArgumentOutOfRangeException)
            {
                throw new FormatException($"line {n + 1}: {e.Message}");
            }
        }
        return m;
    }

    /// Where the file's base point (survey metres) lies from Revit's internal origin, in metres, with shared coordinates.
    public static double[] SurveyShift(double[] basePoint, double[] eastNorthElevFeet, double angle)
    {
        if (Math.Abs(angle) > 1e-9)
            throw new ArgumentException($"the project north is rotated {angle * 180 / Math.PI:F2} degrees: not applied; place it at the internal origin instead");
        var shift = Enumerable.Range(0, 3).Select(i => basePoint[i] - eastNorthElevFeet[i] * 0.3048).ToArray();
        var far = shift.Max(Math.Abs);
        if (far > 50000)
            throw new ArgumentException($"the project has no shared coordinates (the survey point is at 0): the model would land {far / 1000:F0} km away. " +
                                        "Acquire coordinates from the linked point cloud first, or place it at the internal origin");
        return shift;
    }

    static double OffAxis(double[] a, double[] b)
    {
        var angle = Math.Atan2(b[1] - a[1], b[0] - a[0]) * 180 / Math.PI;
        return angle - 90 * Math.Round(angle / 90);
    }

    /// How far (m) the ends of a-b move when it is turned onto Revit's nearest axis.
    public static double Moved(double[] a, double[] b) =>
        double.Hypot(b[0] - a[0], b[1] - a[1]) / 2 * Math.Abs(Math.Sin(OffAxis(a, b) * Math.PI / 180));

    /// a, b and points turned about the middle of a-b (plan only) so that a-b runs along Revit's X or Y, when no end
    /// moves more than `limit` metres (else unchanged). Revit warns about every element a hair off its axes.
    public static double[][] Square(double[] a, double[] b, IEnumerable<double[]>? points = null, double limit = 0.015)
    {
        var all = new[] { a, b }.Concat(points ?? Array.Empty<double[]>()).ToArray();
        var off = OffAxis(a, b);
        if (Math.Abs(off) < 1e-9 || Moved(a, b) > limit) return all;
        double c = Math.Cos(-off * Math.PI / 180), s = Math.Sin(-off * Math.PI / 180), mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
        return all.Select(p => new[] { mx + (p[0] - mx) * c - (p[1] - my) * s, my + (p[0] - mx) * s + (p[1] - my) * c, p[2] }).ToArray();
    }

    /// Cross-section rotation (radians) from the file's section direction. Beams start with "up" = world Z,
    /// columns with "up" = world Y.
    public static double SectionAngle(double[] a, double[] b, double[] xdir, bool vertical)
    {
        static double[] Unit(double[] v)
        {
            var l = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            return l == 0 ? v : new[] { v[0] / l, v[1] / l, v[2] / l };
        }
        static double[] Cross(double[] u, double[] v) => new[] { u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0] };
        static double Dot(double[] u, double[] v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
        var axis = Unit(new[] { b[0] - a[0], b[1] - a[1], b[2] - a[2] });
        var y = Cross(axis, xdir);
        var reference = vertical ? new double[] { 0, 1, 0 } : new double[] { 0, 0, 1 };
        var d = Dot(reference, axis);
        var up = Unit(new[] { reference[0] - d * axis[0], reference[1] - d * axis[1], reference[2] - d * axis[2] });
        return Math.Atan2(Dot(Cross(up, y), axis), Dot(up, y));
    }
}

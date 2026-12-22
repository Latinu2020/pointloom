// Builds native Revit pipes, fittings, beams, columns, walls and slabs from a Model, in one transaction.
// The C# twin of scripts/pointloom_to_revit.py: change both.
using Autodesk.Revit.DB;
using Autodesk.Revit.DB.Plumbing;
using Autodesk.Revit.DB.Structure;
using RWall = Autodesk.Revit.DB.Wall;
using RPipe = Autodesk.Revit.DB.Plumbing.Pipe;

namespace Pointloom;

public static class Builder
{
    const double Feet = 1 / 0.3048; // Revit stores lengths in feet; the file is in metres

    /// Returns the report. It holds a line starting with STOPPED or NOTHING CREATED when the model was not changed.
    public static List<string> Build(Document doc, string path, bool useSurvey)
    {
        var report = new List<string>();
        try
        {
            var model = Model.Parse(File.ReadAllText(path));
            report.Add($"base point (survey, m): {string.Join(", ", model.Base)}");
            var shift = new double[3];
            if (useSurvey)
            {
                var pos = doc.ActiveProjectLocation.GetProjectPosition(XYZ.Zero);
                shift = Model.SurveyShift(model.Base, new[] { pos.EastWest, pos.NorthSouth, pos.Elevation }, pos.Angle);
                report.Add($"placed by the project's shared coordinates, shift (m): {string.Join(", ", shift.Select(v => v.ToString("F3")))}");
            }
            var level = All<Level>(doc).OrderBy(l => l.Elevation).FirstOrDefault();
            if (level == null)
            {
                report.Add("NOTHING CREATED: no level in the project");
                return report;
            }
            using var t = new Transaction(doc, "Pointloom");
            t.Start();
            var squared = new List<double>();
            Pipes(doc, model, shift, level, report);
            Frames(doc, model, shift, level, report, squared);
            Walls(doc, model, shift, level, report, squared);
            if (squared.Count > 0)
                report.Add($"walls and beams a hair off Revit's axes set exactly on them: {squared.Count} (ends moved at most {squared.Max() * 1000:F1} mm)");
            Slabs(doc, model, shift, level, report);
            if (t.Commit() != TransactionStatus.Committed)
                report.Add("STOPPED: Revit did not accept the changes");
        }
        catch (Exception e)
        {
            report.Add("STOPPED: " + e.Message);
        }
        return report;
    }

    static List<T> All<T>(Document doc) where T : Element => new FilteredElementCollector(doc).OfClass(typeof(T)).Cast<T>().ToList();

    static List<FamilySymbol> Symbols(Document doc, BuiltInCategory category) =>
        new FilteredElementCollector(doc).OfClass(typeof(FamilySymbol)).OfCategory(category).Cast<FamilySymbol>().ToList();

    static XYZ Pt(double[] p, double[] shift) => new((p[0] + shift[0]) * Feet, (p[1] + shift[1]) * Feet, (p[2] + shift[2]) * Feet);

    static Connector Nearest(RPipe pipe, XYZ point) =>
        pipe.ConnectorManager.Connectors.Cast<Connector>().OrderBy(c => c.Origin.DistanceTo(point)).First();

    static void Pipes(Document doc, Model model, double[] shift, Level level, List<string> report)
    {
        if (model.Pipes.Count == 0) return;
        var types = All<PipeType>(doc);
        // a type without elbow and junction routing rules (Revit's "Default") cannot get fittings: prefer one that has them
        var type = types.FirstOrDefault(e => e.RoutingPreferenceManager.GetNumberOfRules(RoutingPreferenceRuleGroupType.Elbows) > 0
                                             && e.RoutingPreferenceManager.GetNumberOfRules(RoutingPreferenceRuleGroupType.Junctions) > 0)
                   ?? types.FirstOrDefault();
        var system = All<PipingSystemType>(doc).FirstOrDefault();
        if (type == null || system == null)
        {
            report.Add("PIPES SKIPPED: " + (type == null ? "no pipe type in the project" : "no piping system type in the project"));
            return;
        }
        var made = new Dictionary<int, RPipe>();
        foreach (var (i, p) in model.Pipes)
        {
            try
            {
                var pipe = RPipe.Create(doc, system.Id, type.Id, level.Id, Pt(p.A, shift), Pt(p.B, shift));
                // Revit's diameter is the nominal size; the outer one measured on the scan is noted
                pipe.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(p.Nominal / 304.8);
                pipe.get_Parameter(BuiltInParameter.ALL_MODEL_INSTANCE_COMMENTS).Set($"Pointloom: outer diameter {Math.Round(p.Outer)} mm");
                made[i] = pipe;
            }
            catch (Exception e) { report.Add($"pipe {i} ({p.Name}) not created: {e.Message}"); }
        }
        report.Add($"pipes created: {made.Count} of {model.Pipes.Count}");
        doc.Regenerate();
        XYZ End((int Pipe, int End) e) => Pt(e.End == 0 ? model.Pipes[e.Pipe].A : model.Pipes[e.Pipe].B, shift);
        int elbows = 0, tees = 0;
        foreach (var (a, b) in model.Elbows)
        {
            try
            {
                doc.Create.NewElbowFitting(Nearest(made[a.Pipe], End(a)), Nearest(made[b.Pipe], End(b)));
                elbows++;
            }
            catch (Exception e) { report.Add($"elbow between pipes {a.Pipe} and {b.Pipe} not created: {e.Message}"); }
        }
        // the run of a tee is two pipes meeting at the junction; Revit only makes it for a 90 degree branch
        foreach (var (run, branch) in model.Tees)
        {
            try
            {
                var at = Pt(model.Pipes[run.First].B, shift);
                doc.Create.NewTeeFitting(Nearest(made[run.First], at), Nearest(made[run.Second], at), Nearest(made[branch.Pipe], at));
                tees++;
            }
            catch (Exception e) { report.Add($"tee at pipes {run.First}/{run.Second}/{branch.Pipe} not created (a branch not at 90 degrees cannot be made by the API; add it by hand): {e.Message}"); }
        }
        report.Add($"elbows: {elbows} of {model.Elbows.Count}, tees: {tees} of {model.Tees.Count}");
    }

    static void Frames(Document doc, Model model, double[] shift, Level level, List<string> report, List<double> squared)
    {
        int count = 0;
        foreach (var fr in model.Frames.Values)
        {
            bool column = fr.Role == "column";
            var category = column ? BuiltInCategory.OST_StructuralColumns : BuiltInCategory.OST_StructuralFraming;
            try
            {
                var symbol = Named(doc, category, fr.Name);
                if (symbol == null)
                {
                    (symbol, var note) = Generic(doc, category, fr);
                    var line = $"{fr.Role} {fr.Name}: {note}";
                    if (note != null && !report.Contains(line)) report.Add(line);
                    if (symbol == null) continue;
                }
                if (!symbol.IsActive)
                {
                    symbol.Activate();
                    doc.Regenerate();
                }
                var ends = Model.Square(fr.A, fr.B);
                if (!ends[0].SequenceEqual(fr.A)) squared.Add(Model.Moved(fr.A, fr.B));
                XYZ a = Pt(ends[0], shift), b = Pt(ends[1], shift);
                var angle = Model.SectionAngle(fr.A, fr.B, fr.XDir, column);
                if (column)
                {
                    var (low, high) = a.Z <= b.Z ? (a, b) : (b, a);
                    var instance = doc.Create.NewFamilyInstance(low, symbol, level, StructuralType.Column);
                    instance.get_Parameter(BuiltInParameter.FAMILY_BASE_LEVEL_OFFSET_PARAM).Set(low.Z - level.Elevation);
                    instance.get_Parameter(BuiltInParameter.FAMILY_TOP_LEVEL_PARAM).Set(level.Id);
                    instance.get_Parameter(BuiltInParameter.FAMILY_TOP_LEVEL_OFFSET_PARAM).Set(high.Z - level.Elevation);
                    ElementTransformUtils.RotateElement(doc, instance.Id, Line.CreateBound(low, low + XYZ.BasisZ), angle);
                }
                else
                {
                    var instance = doc.Create.NewFamilyInstance(Line.CreateBound(a, b), symbol, level, StructuralType.Beam);
                    var p = instance.get_Parameter(BuiltInParameter.STRUCTURAL_BEND_DIR_ANGLE);
                    if (p is { IsReadOnly: false }) p.Set(angle);
                }
                count++;
            }
            catch (Exception e) { report.Add($"{fr.Role} {fr.Name} not created: {e.Message}"); }
        }
        report.Add($"beams and columns created: {count} of {model.Frames.Count}");
    }

    static string Key(string name) => name.Replace(" ", "").ToLowerInvariant();

    /// A family type named like the profile, ignoring case and spaces ("HEA 140" = "HEA140").
    static FamilySymbol? Named(Document doc, BuiltInCategory category, string name)
    {
        var want = Key(name);
        return Symbols(doc, category).FirstOrDefault(s => Key(s.Name) == want || Key(s.FamilyName + s.Name).Contains(want));
    }

    /// No family is called like the profile: the first type of the category, duplicated under the profile's name and
    /// given its outer size where it has width and depth parameters. A type made before is taken again.
    static (FamilySymbol?, string?) Generic(Document doc, BuiltInCategory category, Frame fr)
    {
        var symbols = Symbols(doc, category);
        if (symbols.Count == 0) return (null, "no structural family of this kind is loaded in the project (Insert > Load Family > Structural)");
        var name = "Pointloom " + fr.Name;
        var same = symbols.FirstOrDefault(s => s.Name == name);
        if (same != null) return (same, null);
        var symbol = (FamilySymbol)symbols[0].Duplicate(name);
        if (!symbol.IsActive)
        {
            symbol.Activate();
            doc.Regenerate();
        }
        var sz = fr.Sizes; // mm: I and U: h, b; L: h, b; rectangle and box: w, h; circle and tube: d
        var (h, b) = fr.Shape is "i" or "u" or "l" ? (sz[0], sz[1]) : fr.Shape is "rect" or "box" ? (sz[1], sz[0]) : (sz[0], sz[0]);
        foreach (var (names, value) in new[] { (new[] { "h", "Height", "d", "Depth" }, h), (new[] { "b", "Width", "bf" }, b) })
        {
            var parameter = names.Select(n => symbol.LookupParameter(n)).FirstOrDefault(p => p is { IsReadOnly: false, StorageType: StorageType.Double });
            parameter?.Set(value / 304.8);
        }
        return (symbol, $"generic type '{name}' (rectangle {b:F0} x {h:F0} mm) - the real profile family is not loaded");
    }

    /// A wall or floor type of this thickness: a one layer type duplicated and resized (a type with several layers is
    /// left as it is and the report says so).
    static (T, string?) Sized<T>(List<T> types, string kind, double thick) where T : HostObjAttributes
    {
        var basis = types.FirstOrDefault(t => t.GetCompoundStructure()?.LayerCount == 1) ?? types[0];
        var full = $"Pointloom {kind} {thick:F0}";
        var same = types.FirstOrDefault(t => t.Name == full);
        if (same != null) return (same, null);
        var type = (T)basis.Duplicate(full);
        types.Add(type); // the next element of this thickness finds it
        var structure = type.GetCompoundStructure();
        if (structure is { LayerCount: 1 })
        {
            structure.SetLayerWidth(0, thick / 304.8);
            type.SetCompoundStructure(structure);
            return (type, null);
        }
        return (type, $"type '{basis.Name}' has several layers: thickness not set to {thick:F0} mm");
    }

    static void Walls(Document doc, Model model, double[] shift, Level level, List<string> report, List<double> squared)
    {
        int walls = 0, openings = 0;
        var types = All<WallType>(doc);
        foreach (var w in model.Walls)
        {
            try
            {
                if (types.Count == 0)
                {
                    report.Add("wall: no wall type in the project");
                    break;
                }
                var (type, note) = Sized(types, "wall", w.Thick);
                if (note != null) report.Add("wall: " + note);
                var turned = Model.Square(w.A, w.B, w.Openings.SelectMany(o => new[] { o.A, o.B }));
                if (!turned[0].SequenceEqual(w.A)) squared.Add(Model.Moved(w.A, w.B));
                XYZ a = Pt(turned[0], shift), b = Pt(turned[1], shift);
                var wall = RWall.Create(doc, Line.CreateBound(a, new XYZ(b.X, b.Y, a.Z)), type.Id, level.Id, w.Height * Feet, a.Z - level.Elevation, false, false);
                walls++;
                // a wall with openings is not joined at its ends, else Revit may undo the whole import
                if (w.Openings.Count > 0)
                {
                    WallUtils.DisallowWallJoinAtEnd(wall, 0);
                    WallUtils.DisallowWallJoinAtEnd(wall, 1);
                }
                for (int k = 0; k < w.Openings.Count; k++)
                {
                    try
                    {
                        doc.Regenerate();
                        doc.Create.NewOpening(wall, Pt(turned[2 + 2 * k], shift), Pt(turned[3 + 2 * k], shift));
                        openings++;
                    }
                    catch (Exception e) { report.Add("opening not cut: " + e.Message); }
                }
            }
            catch (Exception e) { report.Add("wall not created: " + e.Message); }
        }
        report.Add($"walls created: {walls} of {model.Walls.Count}");
        if (openings > 0) report.Add($"door and window openings cut: {openings}");
    }

    static void Slabs(Document doc, Model model, double[] shift, Level level, List<string> report)
    {
        int count = 0;
        // only real floors: FloorType also covers foundation slabs
        var types = All<FloorType>(doc).Where(t => t.Category?.Id.Value == (long)BuiltInCategory.OST_Floors).ToList();
        foreach (var slab in model.Slabs)
        {
            try
            {
                if (types.Count == 0)
                {
                    report.Add("slab: no floor type in the project");
                    break;
                }
                var (type, note) = Sized(types, "slab", slab.Thick);
                if (note != null) report.Add("slab: " + note);
                var rings = slab.Loops.Count > 0 ? slab.Loops : new List<double[][]> { slab.Corners };
                var z = Pt(rings[0][0], shift).Z;
                // an outline Revit refuses falls back to the outside alone, then to the rectangle around the slab
                var tries = new List<(List<double[][]> Rings, string? Note)> { (rings, null) };
                if (rings.Count > 1) tries.Add((rings.Take(1).ToList(), "no openings"));
                tries.Add((new List<double[][]> { slab.Corners }, "rectangle"));
                Floor? floor = null;
                Exception? last = null;
                foreach (var (tried, simpler) in tries)
                {
                    try
                    {
                        var loops = tried.Select(ring =>
                        {
                            var pts = ring.Select(c => Pt(c, shift)).ToList();
                            var loop = new CurveLoop();
                            for (int j = 0; j < pts.Count; j++)
                            {
                                XYZ p = pts[j], q = pts[(j + 1) % pts.Count];
                                loop.Append(Line.CreateBound(new XYZ(p.X, p.Y, z), new XYZ(q.X, q.Y, z)));
                            }
                            return loop;
                        }).ToList();
                        floor = Floor.Create(doc, loops, type.Id, level.Id);
                        if (simpler != null) report.Add($"slab {slab.Id}: outline kept simpler ({simpler})");
                        break;
                    }
                    catch (Exception e) { last = e; }
                }
                if (floor == null) throw last!;
                // Floor.Create puts the top on the level: lift it to the scanned height
                var lift = floor.get_Parameter(BuiltInParameter.FLOOR_HEIGHTABOVELEVEL_PARAM);
                if (lift is { IsReadOnly: false }) lift.Set(z - level.Elevation);
                count++;
            }
            catch (Exception e) { report.Add("slab not created: " + e.Message.Split('\n')[0]); }
        }
        report.Add($"slabs created: {count} of {model.Slabs.Count}");
    }
}

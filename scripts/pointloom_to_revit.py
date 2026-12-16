# -*- coding: utf-8 -*-
# Pointloom -> Revit: builds NATIVE pipes, pipe fittings, beams and columns from the file made by
# Pointloom (Export > Revit). IronPython 2.7 (Dynamo 2.x); also runs in CPython 3 Dynamo.
#
# WHAT IT DOES: it MODIFIES the open model. It creates pipes, elbows, tees, beams, columns, walls and slabs. Nothing is deleted.
# Undo with Ctrl+Z (one transaction). Needs a Revit project with a pipe type, a piping system type and a level
# (start from a Mechanical/Plumbing template; the Architectural template has none).
#
# INPUTS (Python Script node):
#   IN[0]  path of the file Pointloom wrote (a File Path node: press Browse and pick the .revit.txt)
#   IN[1]  optional [x, y, z] in METRES: where the file's base point lands in Revit's internal coordinates. Default [0,0,0].
#          The file holds metres from its base point (the scan origin, survey coordinates, written in its header),
#          so link the point cloud in Revit so that the same survey point sits at this position.
#          Or give the text "survey": the model is then placed by the project's shared (survey) coordinates, which needs
#          a project with coordinates acquired (Manage > Coordinates), and a project north that is not rotated.
#   IN[2]  optional pipe type name        IN[3] optional piping system type name        IN[4] optional level name
# OUTPUT: OUT = a short report: what was created, and what could not be (with the reason).
# Also run by the Pointloom button in Revit (pyRevit): it gives `doc` and IN itself.
import clr
clr.AddReference('RevitAPI')
# named one by one: pythonnet's "import *" misses the types not touched yet
from Autodesk.Revit.DB import (BuiltInCategory, BuiltInParameter, CurveLoop, ElementTransformUtils, FamilySymbol,
                               FilteredElementCollector, Floor, FloorType, Level, Line, RoutingPreferenceRuleGroupType,
                               StorageType, Wall, WallType, WallUtils, XYZ)
from Autodesk.Revit import DB
from Autodesk.Revit.DB.Plumbing import Pipe, PipeType, PipingSystemType
from Autodesk.Revit.DB.Structure import StructuralType
from System.Collections.Generic import List
import math, io

if "doc" in globals():
    class _Transactions(object):
        # the same three calls as Dynamo's TransactionManager, on one plain transaction
        t = None
        def EnsureInTransaction(self, d):
            self.t = DB.Transaction(d, "Pointloom")
            self.t.Start()
        def TransactionTaskDone(self):
            self.t.Commit()
            self.t = None
        def ForceCloseTransaction(self):
            if self.t is not None and self.t.HasStarted():
                self.t.RollBack()
            self.t = None
    class TransactionManager(object):
        Instance = _Transactions()
else:
    clr.AddReference('RevitServices')
    from RevitServices.Persistence import DocumentManager
    from RevitServices.Transactions import TransactionManager
    doc = DocumentManager.Instance.CurrentDBDocument

FEET = 1.0 / 0.3048   # Revit stores lengths in feet; the file is in metres


# --- parse start (plain Python, no Revit: tested on its own) ---
def parse(text):
    """The Pointloom file as a dict: base, pipes, elbows, tees, frames. Raises ValueError on a bad line."""
    rows = [l.rstrip("\r\n").split("\t") for l in text.splitlines() if l.strip()]
    if not rows or rows[0][:2] != ["pointloom-revit", "1"]:
        raise ValueError("not a Pointloom Revit file (first line should be: pointloom-revit<TAB>1)")
    out = {"base": [0.0, 0.0, 0.0], "pipes": {}, "elbows": [], "tees": [], "frames": {}, "walls": [], "slabs": []}
    for n, r in enumerate(rows[1:], 2):
        try:
            k = r[0]
            if k == "base":
                out["base"] = [float(v) for v in r[1:4]]
            elif k == "pipe":
                out["pipes"][int(r[1])] = {"name": r[2], "nominal": float(r[3]), "outer": float(r[4]),
                                           "a": [float(v) for v in r[5:8]], "b": [float(v) for v in r[8:11]]}
            elif k == "elbow":
                out["elbows"].append(((int(r[1]), int(r[2])), (int(r[3]), int(r[4]))))
            elif k == "tee":
                out["tees"].append(((int(r[1]), int(r[2])), (int(r[3]), int(r[4]))))
            elif k == "frame":
                out["frames"][int(r[1])] = {"role": r[2], "name": r[3], "shape": r[4],
                                            "sizes": [float(v) for v in r[5:9]],
                                            "a": [float(v) for v in r[9:12]], "b": [float(v) for v in r[12:15]]}
            elif k == "wall":
                out["walls"].append({"id": int(r[1]), "name": r[2], "thick": float(r[3]), "height": float(r[4]),
                                     "a": [float(v) for v in r[5:8]], "b": [float(v) for v in r[8:11]]})
            elif k == "slab":
                out["slabs"].append({"id": int(r[1]), "name": r[2], "thick": float(r[3]),
                                     "corners": [[float(v) for v in r[4 + 3 * j:7 + 3 * j]] for j in range(4)]})
            elif k == "loop":
                # a ring of the outline of the slab before it (the first is the outside, the others holes): x y z of each corner, in metres
                v = [float(x) for x in r[2:]]
                if len(v) % 3 or len(v) < 9:
                    raise ValueError("a slab outline needs 3 or more points")
                out["slabs"][-1].setdefault("loops", []).append([v[j:j + 3] for j in range(0, len(v), 3)])
            elif k == "opening":
                # a door or window of the wall before it: its low and high corners on the wall's middle line
                wall = [w for w in out["walls"] if w["id"] == int(r[1])][-1]
                wall.setdefault("openings", []).append({"kind": r[2], "a": [float(v) for v in r[3:6]], "b": [float(v) for v in r[6:9]]})
            elif k == "xdir":
                out["frames"][int(r[1])]["xdir"] = [float(v) for v in r[2:5]]
            else:
                raise ValueError("unknown row type " + k)
        except (IndexError, ValueError, KeyError) as e:
            raise ValueError("line %d: %s" % (n, e))
    return out
def survey_shift(base, east_north_elev_ft, angle):
    """Where the file's base point (survey metres) lies relative to Revit's internal origin, in metres, when the project
    has shared coordinates: survey minus the survey position of the internal origin. ValueError when it cannot be
    right: a rotated project north (not applied here) or an origin so far off that the project has no shared coordinates."""
    if abs(angle) > 1e-9:
        raise ValueError("the project north is rotated %.2f degrees: not applied; use IN[1] = [x, y, z] instead" % math.degrees(angle))
    shift = [base[i] - east_north_elev_ft[i] * 0.3048 for i in range(3)]
    if max(abs(v) for v in shift) > 50000.0:
        raise ValueError("the project has no shared coordinates (the survey point is at 0): the model would land %.0f km away. "
                         "Acquire coordinates from the linked point cloud first, or use IN[1] = [x, y, z]" % (max(abs(v) for v in shift) / 1000.0))
    return shift
def moved(a, b):
    """How far (m) the ends of a-b move when it is turned onto Revit's nearest axis."""
    ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    return math.hypot(b[0] - a[0], b[1] - a[1]) / 2.0 * abs(math.sin(math.radians(ang - 90.0 * round(ang / 90.0))))


def square(a, b, points=(), limit=0.015):
    """a, b and points turned about the middle of a-b (plan only) so that a-b runs along Revit's X or Y, when it is
    close enough that no end moves more than `limit` metres (else unchanged). Revit warns about every element a hair off
    its axes."""
    ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    off = ang - 90.0 * round(ang / 90.0)
    if abs(off) < 1e-9 or moved(a, b) > limit:
        return [list(p) for p in [a, b] + list(points)]
    c, s = math.cos(math.radians(-off)), math.sin(math.radians(-off))
    mx, my = (a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0
    return [[mx + (p[0] - mx) * c - (p[1] - my) * s, my + (p[0] - mx) * s + (p[1] - my) * c, p[2]] for p in [a, b] + list(points)]


# --- parse end ---


def pt(p, shift):
    """A point of the file (metres from the base) as a Revit point in feet."""
    return XYZ((p[0] + shift[0]) * FEET, (p[1] + shift[1]) * FEET, (p[2] + shift[2]) * FEET)


def pick(collector_class, name, label):
    """The element of a class with this name, else the first one; None (and a message) when there is none."""
    items = list(FilteredElementCollector(doc).OfClass(collector_class).ToElements())
    if not items:
        return None, "no %s in the project" % label
    if name:
        for e in items:
            if e.Name == name:
                return e, None
        return None, "%s '%s' not found (available: %s)" % (label, name, ", ".join(sorted(set(e.Name for e in items))))
    if collector_class is PipeType:
        # a type without elbow/junction routing rules (Revit's "Default") cannot get fittings: prefer one that has them
        for e in items:
            rp = e.RoutingPreferenceManager
            if rp.GetNumberOfRules(RoutingPreferenceRuleGroupType.Elbows) and rp.GetNumberOfRules(RoutingPreferenceRuleGroupType.Junctions):
                return e, None
    return items[0], None


def nearest_connector(element, point):
    """The connector of a pipe closest to a point."""
    best, d = None, 1e9
    for c in element.ConnectorManager.Connectors:
        dd = c.Origin.DistanceTo(point)
        if dd < d:
            best, d = c, dd
    return best


def find_symbol(category, name):
    """A family type whose name matches the profile name ignoring case and spaces ('HEA 140' = 'HEA140')."""
    want = name.replace(" ", "").lower()
    for s in FilteredElementCollector(doc).OfClass(FamilySymbol).OfCategory(category).ToElements():
        full = (s.FamilyName + s.Name).replace(" ", "").lower()
        if s.Name.replace(" ", "").lower() == want or want in full:
            return s
    return None


def generic_symbol(category, fr):
    """No family is called like the profile: take the first family type of the category, duplicate it under the profile's
    name and, where it has width and depth parameters (b, h), give it the profile's outer size. The shape is then a
    rectangle: load the real profile family and run again for the true shape."""
    base = None
    for s in FilteredElementCollector(doc).OfClass(FamilySymbol).OfCategory(category).ToElements():
        base = s
        break
    if base is None:
        return None, "no structural family of this kind is loaded in the project (Insert > Load Family > Structural)"
    name = "Pointloom " + fr["name"]
    for s in FilteredElementCollector(doc).OfClass(FamilySymbol).OfCategory(category).ToElements():
        if s.Name == name:
            return s, None
    sym = base.Duplicate(name)
    if not sym.IsActive:
        sym.Activate()
        doc.Regenerate()
    sz = fr["sizes"]  # mm: I and U: h, b; L: h, b; rectangle and box: w, h; circle/tube: d
    h, b = (sz[0], sz[1]) if fr["shape"] in ("i", "u", "l") else ((sz[1], sz[0]) if fr["shape"] in ("rect", "box") else (sz[0], sz[0]))
    for names, val in ((("h", "Height", "d", "Depth"), h), (("b", "Width", "bf"), b)):
        for n in names:
            p = sym.LookupParameter(n)
            if p is not None and not p.IsReadOnly and p.StorageType == StorageType.Double:
                p.Set(val / 304.8)
                break
    return sym, "generic type '%s' (rectangle %.0f x %.0f mm) - the real profile family is not loaded" % (name, b, h)


def single_layer_type(types, name, thick_mm):
    """A wall or floor type of this thickness: the first type, duplicated, its one layer resized (a multi-layer type is
    left as it is and the real thickness is reported)."""
    # the base: a one-layer type if there is one (its width can be set), else the first
    base = next((t for t in types if t.GetCompoundStructure() is not None and t.GetCompoundStructure().LayerCount == 1), types[0])
    full = "Pointloom %s %.0f" % (name, thick_mm)
    for t in types:
        if t.Name == full:
            return t, None
    t = base.Duplicate(full)
    types.append(t)   # the next element of this thickness finds it instead of making it again
    cs = t.GetCompoundStructure()
    if cs is not None and cs.LayerCount == 1:
        cs.SetLayerWidth(0, thick_mm / 304.8)
        t.SetCompoundStructure(cs)
        return t, None
    return t, "type '%s' has several layers: thickness not set to %.0f mm" % (base.Name, thick_mm)


def curve_loops(rings, shift, z):
    """Closed horizontal loops at height z, one per ring of [x, y, z] points (the outside first, then holes)."""
    loops = List[CurveLoop]()
    for ring in rings:
        pts = [pt(c, shift) for c in ring]
        loop = CurveLoop()
        for j in range(len(pts)):
            p0, p1 = pts[j], pts[(j + 1) % len(pts)]
            loop.Append(Line.CreateBound(XYZ(p0.X, p0.Y, z), XYZ(p1.X, p1.Y, z)))
        loops.Add(loop)
    return loops


def section_angle(a, b, xdir, vertical):
    """Cross-section rotation (radians) from the file's section direction. ydir = axis x xdir is the section's 'up'.
    Beams start with 'up' = world Z; columns start with 'up' = world Y. CHECK the first beam/column in Revit."""
    ax = [b[i] - a[i] for i in range(3)]
    ln = math.sqrt(sum(v * v for v in ax)) or 1.0
    ax = [v / ln for v in ax]
    y = [ax[1] * xdir[2] - ax[2] * xdir[1], ax[2] * xdir[0] - ax[0] * xdir[2], ax[0] * xdir[1] - ax[1] * xdir[0]]
    ref = [0.0, 1.0, 0.0] if vertical else [0.0, 0.0, 1.0]
    d = sum(ref[i] * ax[i] for i in range(3))
    up = [ref[i] - d * ax[i] for i in range(3)]
    ul = math.sqrt(sum(v * v for v in up)) or 1.0
    up = [v / ul for v in up]
    c = sum(up[i] * y[i] for i in range(3))
    cr = [up[1] * y[2] - up[2] * y[1], up[2] * y[0] - up[0] * y[2], up[0] * y[1] - up[1] * y[0]]
    s = sum(cr[i] * ax[i] for i in range(3))
    return math.atan2(s, c)


path = str(IN[0])   # the File Path node gives a path object
use_survey = len(IN) > 1 and isinstance(IN[1], str) and IN[1].strip().lower() == "survey"
shift = list(IN[1]) if len(IN) > 1 and IN[1] and not use_survey else [0.0, 0.0, 0.0]
type_name = IN[2] if len(IN) > 2 else None
system_name = IN[3] if len(IN) > 3 else None
level_name = IN[4] if len(IN) > 4 else None

report = []
result = report
try:
    with io.open(path, "r", encoding="utf-8") as f:
        model = parse(f.read())
    report.append("base point (survey, m): %s" % model["base"])
    if use_survey:
        pos = doc.ActiveProjectLocation.GetProjectPosition(XYZ.Zero)
        shift = survey_shift(model["base"], [pos.EastWest, pos.NorthSouth, pos.Elevation], pos.Angle)
        report.append("placed by the project's shared coordinates, shift (m): %s" % shift)

    pipe_type, e1 = pick(PipeType, type_name, "pipe type")
    system, e2 = pick(PipingSystemType, system_name, "piping system type")
    levels = sorted(FilteredElementCollector(doc).OfClass(Level).ToElements(), key=lambda l: l.Elevation)
    level = [l for l in levels if l.Name == level_name][0] if level_name and [l for l in levels if l.Name == level_name] else (levels[0] if levels else None)
    need_pipes = len(model["pipes"]) > 0
    # no pipe type or system: the pipes are skipped (said in the report), the rest is still built
    pipe_problems = [e for e in (e1, e2) if e] if need_pipes else []
    problems = ["no level in the project"] if level is None else []
    if pipe_problems:
        report.append("PIPES SKIPPED: " + "; ".join(pipe_problems))
    if problems:
        report.append("NOTHING CREATED: " + "; ".join(problems))
    else:
        TransactionManager.Instance.EnsureInTransaction(doc)
        made = {}
        # 1. straight pipes
        for i, p in sorted(model["pipes"].items() if not pipe_problems else []):
            try:
                pipe = Pipe.Create(doc, system.Id, pipe_type.Id, level.Id, pt(p["a"], shift), pt(p["b"], shift))
                # Revit's diameter is the NOMINAL size (DN); the file also has the outer diameter for non-DN pipes
                pipe.get_Parameter(BuiltInParameter.RBS_PIPE_DIAMETER_PARAM).Set(p["nominal"] / 304.8)
                # Revit takes the outer diameter from its own size table, so the one measured on the scan is noted
                pipe.get_Parameter(BuiltInParameter.ALL_MODEL_INSTANCE_COMMENTS).Set("Pointloom: outer diameter %d mm" % round(p["outer"]))
                made[i] = pipe
            except Exception as e:
                report.append("pipe %d (%s) not created: %s" % (i, p["name"], e))
        report.append("pipes created: %d of %d" % (len(made), len(model["pipes"])))
        doc.Regenerate()
        # 2. elbows: the file puts both pipe ends at the corner
        ne = 0
        for (a, b) in model["elbows"]:
            try:
                pa, pb = made[a[0]], made[b[0]]
                ca = nearest_connector(pa, pt(model["pipes"][a[0]]["a" if a[1] == 0 else "b"], shift))
                cb = nearest_connector(pb, pt(model["pipes"][b[0]]["a" if b[1] == 0 else "b"], shift))
                doc.Create.NewElbowFitting(ca, cb)
                ne += 1
            except Exception as e:
                report.append("elbow between pipes %d and %d not created: %s" % (a[0], b[0], e))
        # 3. tees: the run is two pipes meeting at the junction, the branch ends there too.
        #    Revit only makes a tee for a 90 degree branch; others are reported, the pipes stay.
        nt = 0
        for (run, br) in model["tees"]:
            try:
                r0, r1, bp = made[run[0]], made[run[1]], made[br[0]]
                junction = pt(model["pipes"][run[0]]["b"], shift)
                doc.Create.NewTeeFitting(nearest_connector(r0, junction), nearest_connector(r1, junction), nearest_connector(bp, junction))
                nt += 1
            except Exception as e:
                report.append("tee at pipes %d/%d/%d not created (a branch not at 90 degrees cannot be made by the API; add it by hand): %s" % (run[0], run[1], br[0], e))
        report.append("elbows: %d of %d, tees: %d of %d" % (ne, len(model["elbows"]), nt, len(model["tees"])))
        # 4. beams and columns, from family types named like the profile
        nf, squared = 0, []
        for i, fr in sorted(model["frames"].items()):
            column = fr["role"] == "column"
            sym = find_symbol(BuiltInCategory.OST_StructuralColumns if column else BuiltInCategory.OST_StructuralFraming, fr["name"])
            if sym is None:
                sym, note = generic_symbol(BuiltInCategory.OST_StructuralColumns if column else BuiltInCategory.OST_StructuralFraming, fr)
                if sym is None:
                    report.append("%s %s: %s" % (fr["role"], fr["name"], note))
                    continue
                if note not in report:
                    report.append("%s %s: %s" % (fr["role"], fr["name"], note))
            try:
                if not sym.IsActive:
                    sym.Activate()
                    doc.Regenerate()
                ends = square(fr["a"], fr["b"])
                if ends[0] != list(fr["a"]):
                    squared.append(moved(fr["a"], fr["b"]))
                a, b = pt(ends[0], shift), pt(ends[1], shift)
                ang = section_angle(fr["a"], fr["b"], fr.get("xdir", [1, 0, 0]), column)
                if column:
                    low, high = (a, b) if a.Z <= b.Z else (b, a)
                    inst = doc.Create.NewFamilyInstance(low, sym, level, StructuralType.Column)
                    inst.get_Parameter(BuiltInParameter.FAMILY_BASE_LEVEL_OFFSET_PARAM).Set(low.Z - level.Elevation)
                    inst.get_Parameter(BuiltInParameter.FAMILY_TOP_LEVEL_PARAM).Set(level.Id)
                    inst.get_Parameter(BuiltInParameter.FAMILY_TOP_LEVEL_OFFSET_PARAM).Set(high.Z - level.Elevation)
                    ElementTransformUtils.RotateElement(doc, inst.Id, Line.CreateBound(low, XYZ(low.X, low.Y, low.Z + 1.0)), ang)
                else:
                    inst = doc.Create.NewFamilyInstance(Line.CreateBound(a, b), sym, level, StructuralType.Beam)
                    p = inst.get_Parameter(BuiltInParameter.STRUCTURAL_BEND_DIR_ANGLE)
                    if p is not None and not p.IsReadOnly:
                        p.Set(ang)
                nf += 1
            except Exception as e:
                report.append("%s %s not created: %s" % (fr["role"], fr["name"], e))
        report.append("beams and columns created: %d of %d" % (nf, len(model["frames"])))
        # 5. walls: a line at the base, the height, the thickness
        nw, no = 0, 0
        wall_types = list(FilteredElementCollector(doc).OfClass(WallType).ToElements())
        for w in model["walls"]:
            try:
                wt, note = single_layer_type(wall_types, "wall", w["thick"]) if wall_types else (None, "no wall type in the project")
                if wt is None:
                    report.append("wall: " + note)
                    break
                if note:
                    report.append("wall: " + note)
                openings = w.get("openings", [])
                turned = square(w["a"], w["b"], [o[k] for o in openings for k in ("a", "b")])
                if turned[0] != list(w["a"]):
                    squared.append(moved(w["a"], w["b"]))
                a, b = pt(turned[0], shift), pt(turned[1], shift)
                wall = Wall.Create(doc, Line.CreateBound(XYZ(a.X, a.Y, a.Z), XYZ(b.X, b.Y, a.Z)), wt.Id, level.Id, w["height"] * FEET, a.Z - level.Elevation, False, False)
                nw += 1
                # doors and windows as rectangular openings cut in the wall; a wall with openings is not joined at its
                # ends, else Revit may fail to keep the joins once the openings are cut and undo the whole import
                if w.get("openings"):
                    WallUtils.DisallowWallJoinAtEnd(wall, 0)
                    WallUtils.DisallowWallJoinAtEnd(wall, 1)
                for k in range(len(openings)):
                    try:
                        doc.Regenerate()
                        doc.Create.NewOpening(wall, pt(turned[2 + 2 * k], shift), pt(turned[3 + 2 * k], shift))
                        no += 1
                    except Exception as e:
                        report.append("opening not cut: %s" % e)
            except Exception as e:
                report.append("wall not created: %s" % e)
        report.append("walls created: %d of %d" % (nw, len(model["walls"])))
        if no:
            report.append("door and window openings cut: %d" % no)
        if squared:
            report.append("walls and beams a hair off Revit's axes set exactly on them: %d (ends moved at most %.1f mm)" % (len(squared), max(squared) * 1000.0))
        # 6. slabs: the top outline at its height (Revit 2022 and later)
        ns = 0
        # only real floors: FloorType also covers foundation slabs
        floor_types = [t for t in FilteredElementCollector(doc).OfClass(FloorType).ToElements() if t.Category is not None and t.Category.Id.IntegerValue == int(BuiltInCategory.OST_Floors)]
        for sl in model["slabs"]:
            try:
                ft, note = single_layer_type(floor_types, "slab", sl["thick"]) if floor_types else (None, "no floor type in the project")
                if ft is None:
                    report.append("slab: " + note)
                    break
                if note:
                    report.append("slab: " + note)
                rings = sl.get("loops", [sl["corners"]])   # the outside first, then holes
                z = pt(rings[0][0], shift).Z
                # an outline Revit refuses (it crosses itself, a hole touches the edge) falls back to
                # the outside alone, then to the rectangle around the slab
                floor, last = None, None
                for k, tried in enumerate([rings, rings[:1], [sl["corners"]]]):
                    if k > 0 and tried == rings:
                        continue
                    try:
                        floor = Floor.Create(doc, curve_loops(tried, shift, z), ft.Id, level.Id)
                        if k > 0:
                            report.append("slab %d: outline kept simpler (%s)" % (sl["id"], "no openings" if k == 1 else "rectangle"))
                        break
                    except Exception as e:
                        last = e
                if floor is None:
                    raise last
                # Floor.Create puts the top on the level: lift it to the scanned height
                lift = floor.get_Parameter(BuiltInParameter.FLOOR_HEIGHTABOVELEVEL_PARAM)
                if lift is not None and not lift.IsReadOnly:
                    lift.Set(z - level.Elevation)
                ns += 1
            except Exception as e:
                report.append("slab not created: %s" % str(e).splitlines()[0])
        report.append("slabs created: %d of %d" % (ns, len(model["slabs"])))
        TransactionManager.Instance.TransactionTaskDone()
except Exception as e:
    try:
        TransactionManager.Instance.ForceCloseTransaction()
    except Exception:
        pass
    report.append("STOPPED: %s" % e)

OUT = report

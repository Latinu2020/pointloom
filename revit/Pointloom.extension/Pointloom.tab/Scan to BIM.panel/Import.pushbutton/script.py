#! python3
# -*- coding: utf-8 -*-
"""Builds what Pointloom sent (Send to Revit) as native pipes, fittings, beams, columns, walls and slabs."""
import io
import os
from Autodesk.Revit import DB
from Autodesk.Revit.UI import (FileOpenDialog, ItemSelectionDialogResult, TaskDialog, TaskDialogCommandLinkId,
                               TaskDialogCommonButtons, TaskDialogResult)
from System.Collections.Generic import List
import pointloom_link as link

uidoc = __revit__.ActiveUIDocument
doc = uidoc.Document
CATEGORIES = [DB.BuiltInCategory.OST_PipeCurves, DB.BuiltInCategory.OST_PipeFitting, DB.BuiltInCategory.OST_StructuralFraming,
              DB.BuiltInCategory.OST_StructuralColumns, DB.BuiltInCategory.OST_Walls, DB.BuiltInCategory.OST_Floors]


def net_list(kind, items):
    """A .NET List of kind (pythonnet cannot build one from a Python list)."""
    out = List[kind]()
    for i in items:
        out.Add(i)
    return out


def elements():
    """Every pipe, fitting, beam, column, wall and floor in the project, as (id number, ElementId)."""
    rule = DB.ElementMulticategoryFilter(net_list(DB.BuiltInCategory, CATEGORIES))
    return [(link.id_value(i), i) for i in DB.FilteredElementCollector(doc).WherePasses(rule).WhereElementIsNotElementType().ToElementIds()]


def ask(title, text, choices):
    """A Revit dialog with one link per choice: the index chosen, or None for Cancel."""
    td = TaskDialog("Pointloom")
    td.MainInstruction = title
    td.MainContent = text
    ids = [TaskDialogCommandLinkId.CommandLink1, TaskDialogCommandLinkId.CommandLink2, TaskDialogCommandLinkId.CommandLink3]
    for k, c in enumerate(choices):
        td.AddCommandLink(ids[k], c)
    td.CommonButtons = TaskDialogCommonButtons.Cancel
    r = td.Show()
    answers = [TaskDialogResult.CommandLink1, TaskDialogResult.CommandLink2, TaskDialogResult.CommandLink3]
    return answers.index(r) if r in answers else None


def pick_file():
    """A .revit.txt chosen in Revit's own file dialog, or None."""
    dialog = FileOpenDialog("Pointloom export (*.revit.txt)|*.revit.txt")
    dialog.Title = "Pick the file saved with Export > Revit"
    if dialog.Show() != ItemSelectionDialogResult.Confirmed:
        return None
    return DB.ModelPathUtils.ConvertModelPathToUserVisiblePath(dialog.GetSelectedModelPath())


def main():
    data = link.exchange_file(doc)
    if not os.path.isfile(data):
        k = ask("Nothing was sent from Pointloom to this project yet.",
                "Press Pointloom, open the scan and model the elements: Pointloom sends them by itself. Or pick a file saved with Export > Revit.",
                ["Pick a .revit.txt file"])
        data = pick_file() if k == 0 else None
        if data is None:
            return
    script = os.path.join(os.path.dirname(data), "pointloom_to_revit.py")
    if not os.path.isfile(script):
        TaskDialog.Show("Pointloom", "pointloom_to_revit.py is missing beside %s. Export from Pointloom again." % data)
        return
    saved = set()
    if os.path.isfile(link.ids_file(data)):
        with open(link.ids_file(data)) as f:
            saved = set(int(x) for x in f.read().split())
    old = [i for v, i in elements() if v in saved]
    replace = False
    if old:
        k = ask("%d elements from the last Pointloom import are in the project." % len(old),
                "A new import builds all the elements Pointloom sent, again.",
                ["Replace them with the new ones", "Keep them and add the new ones beside them"])
        if k is None:
            return
        replace = k == 0
    placement = [0.0, 0.0, 0.0]
    pos = doc.ActiveProjectLocation.GetProjectPosition(DB.XYZ.Zero)
    if any(abs(v) > 1e-6 for v in (pos.EastWest, pos.NorthSouth, pos.Elevation)):
        k = ask("Where should the elements go?", "The project has shared (survey) coordinates.",
                ["By the shared coordinates (the scan's survey position)", "Scan origin at the project's internal origin"])
        if k is None:
            return
        placement = "survey" if k == 0 else placement
    group = DB.TransactionGroup(doc, "Pointloom import")
    group.Start()
    try:
        if replace:
            t = DB.Transaction(doc, "Pointloom: remove the last import")
            t.Start()
            doc.Delete(net_list(DB.ElementId, old))
            t.Commit()
        before = max([v for v, _ in elements()] or [0])
        ns = {"doc": doc, "IN": [data, placement], "__name__": "pointloom_import"}
        with io.open(script, encoding="utf-8") as f:
            exec(compile(f.read(), script, "exec"), ns)
        report = [str(r) for r in ns.get("OUT", [])]
        failed = any(r.startswith("STOPPED") or r.startswith("NOTHING CREATED") for r in report)
        if failed:
            group.RollBack()
        else:
            group.Assimilate()
    except Exception as e:
        if group.HasStarted() and not group.HasEnded():
            group.RollBack()
        report, failed = ["STOPPED: %s" % e], True
    if failed:
        TaskDialog.Show("Pointloom", "Nothing was changed.\n\n" + "\n".join(report))
        return
    new = [i for v, i in elements() if v > before]
    keep = [] if replace else [v for v, _ in elements() if v in saved]
    with open(link.ids_file(data), "w") as f:
        f.write("\n".join(str(v) for v in keep + [link.id_value(i) for i in new]))
    if data == link.exchange_file(doc):
        os.replace(data, data[: -len(".txt")] + ".imported.txt")
    if new:
        uidoc.Selection.SetElementIds(net_list(DB.ElementId, new))
        uidoc.ShowElements(net_list(DB.ElementId, new))
    TaskDialog.Show("Pointloom", "%d elements made (selected in the view). Undo with Ctrl+Z.\n\n%s" % (len(new), "\n".join(report)))


main()

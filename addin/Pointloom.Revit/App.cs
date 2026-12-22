// The Pointloom tab: Pointloom opens the program for this project, Import builds what it sent.
using System.Diagnostics;
using System.Text.RegularExpressions;
using System.Windows.Media.Imaging;
using Autodesk.Revit.Attributes;
using Autodesk.Revit.DB;
using Autodesk.Revit.UI;

namespace Pointloom;

public class App : IExternalApplication
{
    public Result OnStartup(UIControlledApplication app)
    {
        // the tab is there already when the pyRevit extension is installed too
        try { app.CreateRibbonTab("Pointloom"); }
        catch (Autodesk.Revit.Exceptions.ArgumentException) { }
        var panel = app.CreateRibbonPanel("Pointloom", "Scan to BIM");
        Add(panel, typeof(OpenCommand), "Pointloom", "open.png",
            "Opens Pointloom for this project. Open the scan, model pipes, steel, walls and slabs, press Send to Revit, then press Import.");
        Add(panel, typeof(ImportCommand), "Import", "import.png",
            "Builds what Pointloom sent as native pipes, fittings, beams, columns, walls and slabs. One undo step.");
        return Result.Succeeded;
    }

    public Result OnShutdown(UIControlledApplication app) => Result.Succeeded;

    static void Add(RibbonPanel panel, Type command, string text, string icon, string tip)
    {
        var button = (PushButton)panel.AddItem(new PushButtonData(command.Name, text, command.Assembly.Location, command.FullName) { ToolTip = tip });
        var image = new BitmapImage();
        using var stream = command.Assembly.GetManifestResourceStream("Pointloom.Revit." + icon);
        image.BeginInit();
        image.CacheOption = BitmapCacheOption.OnLoad;
        image.StreamSource = stream;
        image.DecodePixelWidth = 32;
        image.EndInit();
        button.LargeImage = image;
    }
}

/// Where the exchange file lives and where pointloom.exe is: the same places as revit/.../pointloom_link.py.
static class Link
{
    static readonly string Local = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
    static readonly string Home = Path.Combine(Local, "Pointloom");
    static readonly string Setting = Path.Combine(Home, "pointloom_exe.txt");

    public static string ExchangeFile(Document doc)
    {
        var name = Regex.Replace(doc.Title ?? "", @"[^\w\- ]+", "_").Trim();
        var folder = Path.Combine(Home, "revit");
        Directory.CreateDirectory(folder);
        return Path.Combine(folder, (name.Length == 0 ? "project" : name) + ".revit.txt");
    }

    public static string IdsFile(string data) =>
        (data.EndsWith(".revit.txt", StringComparison.OrdinalIgnoreCase) ? data[..^".revit.txt".Length] : Path.ChangeExtension(data, null)) + ".imported-ids.txt";

    /// The pointloom.exe chosen before, else the installed one, else the one the user picks now; null when none.
    public static string? Exe()
    {
        var saved = File.Exists(Setting) ? File.ReadAllText(Setting).Trim() : null;
        var found = new[] { saved, Path.Combine(Local, "Programs", "Pointloom", "pointloom.exe") }.FirstOrDefault(File.Exists);
        if (found != null) return found;
        var dialog = new Microsoft.Win32.OpenFileDialog { Title = "Where is pointloom.exe?", Filter = "Pointloom|pointloom.exe" };
        if (dialog.ShowDialog() != true) return null;
        Directory.CreateDirectory(Home);
        File.WriteAllText(Setting, dialog.FileName);
        return dialog.FileName;
    }
}

[Transaction(TransactionMode.Manual)]
public class OpenCommand : IExternalCommand
{
    public Result Execute(ExternalCommandData data, ref string message, ElementSet elements)
    {
        var doc = data.Application.ActiveUIDocument?.Document;
        if (doc == null)
        {
            TaskDialog.Show("Pointloom", "Open a project first.");
            return Result.Cancelled;
        }
        var exe = Link.Exe();
        if (exe == null)
        {
            TaskDialog.Show("Pointloom", "Pointloom was not started: pointloom.exe was not chosen.");
            return Result.Cancelled;
        }
        Process.Start(new ProcessStartInfo(exe) { ArgumentList = { "--revit", Link.ExchangeFile(doc) }, WorkingDirectory = Path.GetDirectoryName(exe), UseShellExecute = false });
        return Result.Succeeded;
    }
}

[Transaction(TransactionMode.Manual)]
public class ImportCommand : IExternalCommand
{
    static readonly BuiltInCategory[] Categories =
    {
        BuiltInCategory.OST_PipeCurves, BuiltInCategory.OST_PipeFitting, BuiltInCategory.OST_StructuralFraming,
        BuiltInCategory.OST_StructuralColumns, BuiltInCategory.OST_Walls, BuiltInCategory.OST_Floors,
    };

    static List<ElementId> Made(Document doc) => new FilteredElementCollector(doc)
        .WherePasses(new ElementMulticategoryFilter(Categories)).WhereElementIsNotElementType().ToElementIds().ToList();

    /// The index of the link chosen, or -1 for Cancel.
    static int Ask(string title, string text, params string[] choices)
    {
        var dialog = new TaskDialog("Pointloom") { MainInstruction = title, MainContent = text, CommonButtons = TaskDialogCommonButtons.Cancel };
        for (int k = 0; k < choices.Length; k++) dialog.AddCommandLink(TaskDialogCommandLinkId.CommandLink1 + k, choices[k]);
        return dialog.Show() switch
        {
            TaskDialogResult.CommandLink1 => 0,
            TaskDialogResult.CommandLink2 => 1,
            _ => -1,
        };
    }

    public Result Execute(ExternalCommandData command, ref string message, ElementSet elements)
    {
        var ui = command.Application.ActiveUIDocument;
        if (ui == null || ui.Document.IsFamilyDocument)
        {
            TaskDialog.Show("Pointloom", "Open a project first.");
            return Result.Cancelled;
        }
        var doc = ui.Document;
        var data = Link.ExchangeFile(doc);
        if (!File.Exists(data))
        {
            if (Ask("Nothing was sent from Pointloom to this project yet.",
                    "Press Pointloom, open the scan and model the elements: Pointloom sends them by itself. Or pick a file saved with Export > Revit.",
                    "Pick a .revit.txt file") != 0) return Result.Cancelled;
            var picker = new Microsoft.Win32.OpenFileDialog { Title = "Pick the file saved with Export > Revit", Filter = "Pointloom export (*.revit.txt)|*.revit.txt" };
            if (picker.ShowDialog() != true) return Result.Cancelled;
            data = picker.FileName;
        }
        var ids = Link.IdsFile(data);
        var saved = File.Exists(ids) ? File.ReadAllText(ids).Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries).Select(long.Parse).ToHashSet() : new HashSet<long>();
        var old = Made(doc).Where(i => saved.Contains(i.Value)).ToList();
        bool replace = false;
        if (old.Count > 0)
        {
            var k = Ask($"{old.Count} elements from the last Pointloom import are in the project.",
                        "A new import builds all the elements Pointloom sent, again.",
                        "Replace them with the new ones", "Keep them and add the new ones beside them");
            if (k < 0) return Result.Cancelled;
            replace = k == 0;
        }
        bool survey = false;
        var pos = doc.ActiveProjectLocation.GetProjectPosition(XYZ.Zero);
        if (new[] { pos.EastWest, pos.NorthSouth, pos.Elevation }.Any(v => Math.Abs(v) > 1e-6))
        {
            var k = Ask("Where should the elements go?", "The project has shared (survey) coordinates.",
                        "By the shared coordinates (the scan's survey position)", "Scan origin at the project's internal origin");
            if (k < 0) return Result.Cancelled;
            survey = k == 0;
        }
        using var group = new TransactionGroup(doc, "Pointloom import");
        group.Start();
        if (replace)
        {
            using var t = new Transaction(doc, "Pointloom: remove the last import");
            t.Start();
            doc.Delete(old);
            t.Commit();
        }
        var before = Made(doc).Select(i => i.Value).DefaultIfEmpty(0).Max();
        var report = Builder.Build(doc, data, survey);
        if (report.Any(r => r.StartsWith("STOPPED") || r.StartsWith("NOTHING CREATED")))
        {
            group.RollBack();
            TaskDialog.Show("Pointloom", "Nothing was changed.\n\n" + string.Join("\n", report));
            return Result.Cancelled;
        }
        group.Assimilate();
        var now = Made(doc);
        var made = now.Where(i => i.Value > before).ToList();
        var keep = replace ? Enumerable.Empty<long>() : now.Select(i => i.Value).Where(saved.Contains);
        File.WriteAllLines(ids, keep.Concat(made.Select(i => i.Value)).Select(v => v.ToString()));
        if (data == Link.ExchangeFile(doc)) File.Move(data, data[..^".txt".Length] + ".imported.txt", true);
        if (made.Count > 0)
        {
            ui.Selection.SetElementIds(made);
            ui.ShowElements(made);
        }
        TaskDialog.Show("Pointloom", $"{made.Count} elements made (selected in the view). Undo with Ctrl+Z.\n\n{string.Join("\n", report)}");
        return Result.Succeeded;
    }
}

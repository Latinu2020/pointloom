# Writes scripts/pointloom_to_revit.dyn: a Dynamo 3.x graph (Revit 2025) with the script inside a Python node (CPython3),
# a File Path node (Browse) for the data file and one for the base point, and a Watch for the report.
# Pointloom replaces @@DATA@@ with the real path when it saves the export. Run: python scripts/make_dyn.py
import json, uuid, os
here = os.path.dirname(os.path.abspath(__file__))
code = open(os.path.join(here, "pointloom_to_revit.py"), encoding="utf-8").read()
def i(): return uuid.uuid4().hex
def port(name, desc): return {"Id": i(), "Name": name, "Description": desc, "UsingDefaultValue": False, "Level": 2, "UseLevels": False, "KeepListStructure": False}
def block(text, desc):
    return {"ConcreteType": "Dynamo.Graph.Nodes.CodeBlockNodeModel, DynamoCore", "NodeType": "CodeBlockNode", "Code": text, "Id": i(), "Inputs": [], "Outputs": [port("", desc)], "Replication": "Disabled", "Description": "Allows for DesignScript code to be authored directly"}
path = {"ConcreteType": "CoreNodeModels.Input.Filename, CoreNodeModels", "HintPath": "@@DATA@@", "InputValue": "@@DATA@@", "NodeType": "ExtensionNode", "Id": i(), "Inputs": [], "Outputs": [port("", "File Path")], "Replication": "Disabled", "Description": "Allows you to select a file on the system and returns its file path"}
base = block("[0, 0, 0];", "Where the file's base point lands in Revit, in metres")
py = {"ConcreteType": "PythonNodeModels.PythonNode, PythonNodeModels", "Code": code, "Engine": "CPython3", "EngineName": "CPython3", "VariableInputPorts": True, "Id": i(), "NodeType": "PythonScriptNode",
      "Inputs": [port("IN[0]", "Input #0"), port("IN[1]", "Input #1")], "Outputs": [port("OUT", "Result of the python script")], "Replication": "Disabled", "Description": "Runs an embedded Python script."}
watch = {"ConcreteType": "CoreNodeModels.Watch, CoreNodeModels", "NodeType": "ExtensionNode", "Id": i(), "Inputs": [port("", "Node to evaluate.")], "Outputs": [port("", "Watch contents.")], "Replication": "Disabled", "Description": "Visualize the output of node."}
def link(a, b): return {"Start": a["Outputs"][0]["Id"], "End": b, "Id": i(), "IsHidden": "False"}
graph = {
    "Uuid": i(), "IsCustomNode": False, "Description": "Builds the Pointloom export as native Revit pipes, fittings, beams and columns.", "Name": "pointloom_to_revit",
    "ElementResolver": {"ResolutionMap": {}}, "Inputs": [], "Outputs": [], "Nodes": [path, base, py, watch],
    "Connectors": [link(path, py["Inputs"][0]["Id"]), link(base, py["Inputs"][1]["Id"]), link(py, watch["Inputs"][0]["Id"])],
    "Dependencies": [], "NodeLibraryDependencies": [], "Thumbnail": "", "GraphDocumentationURL": None,
    "ExtensionWorkspaceData": [], "Author": "Pointloom", "Linting": {"activeLinter": "None", "activeLinterId": "7b75fb44-43fd-4631-a878-29f4d5d8399a", "warningCount": 0, "errorCount": 0},
    "Bindings": [],
    "View": {"Dynamo": {"ScaleFactor": 1.0, "HasRunWithoutCrash": False, "IsVisibleInDynamoLibrary": True, "Version": "3.3.0.6316", "RunType": "Manual", "RunPeriod": "1000"},
             "Camera": {"Name": "_Background Preview", "EyeX": -17.0, "EyeY": 24.0, "EyeZ": 50.0, "LookX": 12.0, "LookY": -13.0, "LookZ": -58.0, "UpX": 0.0, "UpY": 1.0, "UpZ": 0.0},
             "ConnectorPins": [], "NodeViews": [
                 {"Id": path["Id"], "Name": "File Path", "IsSetAsInput": False, "IsSetAsOutput": False, "Excluded": False, "ShowGeometry": True, "X": 0.0, "Y": 0.0},
                 {"Id": base["Id"], "Name": "Base point (m)", "IsSetAsInput": False, "IsSetAsOutput": False, "Excluded": False, "ShowGeometry": True, "X": 0.0, "Y": 150.0},
                 {"Id": py["Id"], "Name": "Pointloom to Revit", "IsSetAsInput": False, "IsSetAsOutput": False, "Excluded": False, "ShowGeometry": True, "X": 420.0, "Y": 60.0},
                 {"Id": watch["Id"], "Name": "Report", "IsSetAsInput": False, "IsSetAsOutput": False, "Excluded": False, "ShowGeometry": True, "X": 760.0, "Y": 60.0}],
             "Annotations": [], "X": 0.0, "Y": 0.0, "Zoom": 1.0},
}
out = os.path.join(here, "pointloom_to_revit.dyn")
json.dump(graph, open(out, "w", encoding="utf-8"), indent=2, ensure_ascii=False)
print(out)

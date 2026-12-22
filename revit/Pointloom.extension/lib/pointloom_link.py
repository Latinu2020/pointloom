# -*- coding: utf-8 -*-
"""Shared by the Pointloom buttons: where the exchange file lives and where pointloom.exe is.
Runs in IronPython 2.7 and CPython 3."""
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
EXTENSION = os.path.dirname(HERE)
HOME = os.path.join(os.environ.get("LOCALAPPDATA") or os.path.expanduser("~"), "Pointloom")
SETTING = os.path.join(HOME, "pointloom_exe.txt")


def exchange_file(doc):
    """The file Pointloom writes for this Revit project and the Import button reads (folder made if missing)."""
    name = re.sub(r"[^\w\- ]+", "_", doc.Title or "project").strip() or "project"
    folder = os.path.join(HOME, "revit")
    if not os.path.isdir(folder):
        os.makedirs(folder)
    return os.path.join(folder, name + ".revit.txt")


def ids_file(data):
    """Where the ids of the elements made by the last import are kept."""
    stem = data[: -len(".revit.txt")] if data.lower().endswith(".revit.txt") else os.path.splitext(data)[0]
    return stem + ".imported-ids.txt"


def candidates():
    """pointloom.exe as saved before, beside the extension (release zip), built in the repository, or installed by the setup."""
    out = []
    if os.path.isfile(SETTING):
        with open(SETTING) as f:
            out.append(f.read().strip())
    root = os.path.dirname(EXTENSION)
    out.append(os.path.join(root, "pointloom.exe"))
    out.append(os.path.join(os.path.dirname(root), "target", "release", "pointloom.exe"))
    out.append(os.path.join(os.path.dirname(HOME), "Programs", "Pointloom", "pointloom.exe"))
    return out


def find_exe():
    """The first pointloom.exe that exists, or None."""
    for c in candidates():
        if c and os.path.isfile(c):
            return c
    return None


def remember_exe(path):
    """Keeps the chosen pointloom.exe for the next clicks."""
    if not os.path.isdir(HOME):
        os.makedirs(HOME)
    with open(SETTING, "w") as f:
        f.write(path)


def id_value(element_id):
    """The number of an ElementId (Value from Revit 2024, IntegerValue before)."""
    v = getattr(element_id, "Value", None)
    return int(v if v is not None else element_id.IntegerValue)

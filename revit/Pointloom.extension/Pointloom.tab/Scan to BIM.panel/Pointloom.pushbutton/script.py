# -*- coding: utf-8 -*-
"""Opens Pointloom for this project. Model the scan there, press Send to Revit, then press Import here."""
import os
import clr
clr.AddReference("System")
clr.AddReference("System.Windows.Forms")
from System.Diagnostics import Process, ProcessStartInfo
from System.Windows.Forms import OpenFileDialog, DialogResult
from Autodesk.Revit.UI import TaskDialog
import pointloom_link as link

doc = __revit__.ActiveUIDocument.Document
exe = link.find_exe()
if exe is None:
    dialog = OpenFileDialog()
    dialog.Title = "Where is pointloom.exe?"
    dialog.Filter = "Pointloom|pointloom.exe"
    if dialog.ShowDialog() == DialogResult.OK:
        exe = dialog.FileName
        link.remember_exe(exe)
if exe is None:
    TaskDialog.Show("Pointloom", "Pointloom was not started: pointloom.exe was not chosen.")
else:
    data = link.exchange_file(doc)
    info = ProcessStartInfo(exe, '--revit "%s"' % data)
    info.WorkingDirectory = os.path.dirname(exe)
    info.UseShellExecute = False
    Process.Start(info)

# Roadmap

Ideas in rough order of priority. Nothing here is promised for a date.

## Next

- **Revit button.** A pyRevit ribbon button that starts Pointloom, waits for the Revit export and runs `pointloom_to_revit.py` on it, so the modelled elements arrive in the open project without leaving Revit. Needs the export path to be given to the app on the command line.
- **Import RCS (Autodesk ReCap).** Read `.rcs` scans directly. The [EPCC](https://github.com/EPCCdev/EPCC) converter (Apache-2.0) already reads them, so its reader can be reused with credit. Needs a real `.rcs` file to test with. Until then: export from ReCap as E57 or LAS, or convert with EPCC.
- **Import PTS and XYZ.** Plain-text point clouds that ReCap and many scanners write.

## Later

- DXF and IFC export of the modelled and the detected objects together.
- Slab thickness measured from the scan instead of the assumed 20 cm.
- Suggest the same size in another profile family (HEA, HEB, IPE) when the scan fits both.
- A side panel that can be dragged to the width you want.

## At the end

- **Interface tuning:** cards, spacing, consistent look across the tabs.
- **Code audit:** review the whole code base for bugs, dead code and risky spots.
- **Stability:** long-run and large-scan testing, crash handling, no lost work.

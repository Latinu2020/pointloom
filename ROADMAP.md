# Roadmap

Ideas in rough order of priority. Nothing here is promised for a date.

## Next

- **Import RCS (Autodesk ReCap).** Read `.rcs` scans directly. The [EPCC](https://github.com/EPCCdev/EPCC) converter (Apache-2.0) already reads them, so its reader can be reused with credit. Needs a real `.rcs` file to test with. Until then: export from ReCap as E57 or LAS, or convert with EPCC.

## Later

- DXF and IFC export of the modelled and the detected objects together.
- Suggest the same size in another profile family (HEA, HEB, IPE) when the scan fits both.
- A side panel that can be dragged to the width you want.

## At the end

- **Interface tuning:** cards, spacing, consistent look across the tabs.
- **Code audit:** review the whole code base for bugs, dead code and risky spots.
- **Stability:** long-run and large-scan testing, crash handling, no lost work.

<div align="center">

# Pointloom

**Weave point clouds into meshes, recognised objects and verified contours.**

[![Release](https://img.shields.io/github/v/release/Latinu2020/pointloom?color=2563eb)](https://github.com/Latinu2020/pointloom/releases/latest)
![Platform](https://img.shields.io/badge/platform-Windows-0078d4)
![Rust](https://img.shields.io/badge/built%20with-Rust-b7410e)
[![License: MIT](https://img.shields.io/badge/license-MIT-16a34a)](LICENSE)

<img src="docs/images/objects.png" alt="Pointloom: walls, floors and pipes detected in an industrial hall scan" width="900">

</div>

Pointloom is a native desktop app and command line tool for working with laser-scan point clouds (**LAS, LAZ, E57, RCS, PTS, XYZ, PTX, PLY**, also the binary `Index/Grid.pts` of an InfiPoints project, whose panoramas can be looked around in, also in stereo: red-cyan or side by side, measured in, used to place elements, and exported as a coloured PLY cloud; [third-party code](THIRD_PARTY.md)). It reconstructs a clean surface, recognises walls, floors and pipes, and cuts verified plan, façade and terrain contours, ready for **DXF** export to AutoCAD or Revit. The interface comes in **English and Romanian** (EN / RO button at the top).

## Download

Take `Pointloom-<version>-windows-x64.zip` from the [latest release](https://github.com/Latinu2020/pointloom/releases/latest), unzip it and run `pointloom.exe`. The program is not code-signed, so Windows SmartScreen may warn on the first start.

## Features

| | |
|---|---|
| **Mesh** | A clean surface that follows the points and stays open where there are none, or a closed solid (Poisson) for 3D printing. Export to OBJ, PLY (with the scan's coordinates and colours) or STL. |
| **Objects** | Detects walls, floors, sloped planes and pipes (diameter and axis included), colours them in the 3D view and exports them to DXF. Wrong detections can be deleted before export. With the section box on, only the points inside it are searched. |
| **Contours** | A plan section at a height you choose, a vertical façade section in a direction you choose, or terrain contour lines at an interval you choose. |
| **Verification** | The contour is drawn over the points of its slice and reports the share of points within 3 cm and the mean deviation. A measure tool gives distances between two clicks. |
| **DXF** | Metres, world coordinates, 3D polylines and 3D faces on named layers (below). |
| **Modelling** | Fits catalogue elements (pipes DN, IPE, IPN, HEA, HEB, HEM, UPN, UPE, angles, hollow sections, walls, slabs) onto the scan by a click, or takes every pipe, steel profile and floor slab automatically, in one chain, without duplicates. Detected pipes are fitted again on the points, keep the measured diameter and are put on the building's axes when they still lie on the points; slabs take their thickness from the scan when it shows the underside. Walls come from the detected vertical faces. All commands are on a ribbon. Pipes are fitted on their points, and every element gets a deviation map and a CSV report with its USIBD LOA level. Elbows and tees, picking a whole pipe run and resizing it at once, section box, window selection (Shift + drag or the toolbar tool), Orbit, Pan and Window tools in the 3D toolbar, stepping through the elements with the arrow keys, end coordinates, split, colour by quality with next-to-check, review by coverage, a list of your own catalogues, project save with autosave, IFC export. |
| **Revit** | Exports the modelled elements as native Revit pipes, fittings, beams, columns, walls and slabs through a Dynamo graph (`pointloom_to_revit.dyn`, Dynamo 3.3 / Revit 2025) and its script. See below. |
| **Large scans** | Several files at once, scans of tens of millions of points, evenly thinned above 8 million. GPU preview. |

<div align="center">
<img src="docs/images/contours.png" alt="A vertical section through an industrial hall with its verified contour" width="900">
</div>

### DXF layers

`WALLS`, `FLOORS`, `SLOPED_PLANES`, `PIPES`, `PIPE_AXES` (axis and diameter), `CONTOUR_PLAN`, `CONTOUR_FACADE`, `CONTOURS`, `CONTOURS_INDEX`.

## Using it

1. Drop one or more scans on the window (several files = one object) and press **Reconstruct surface**, or press **Detect objects**.
2. Switch to **Contours**, pick *Plan*, *Façade* or *Terrain*, set the cut and press **Extract contour**.
3. **Export** the mesh, or **Export DXF** the objects or the contours.

Left mouse rotates, right mouse pans, the wheel zooms, double-click fits everything. `F` fit, `T` top view, `Ctrl+O` open, `Ctrl+S` save.

## Revit

### Pointloom buttons in Revit 2025

The add-in gives Revit a **Pointloom** tab with two buttons, with no pyRevit needed:

1. **Pointloom** opens the app for the open project. Open the scan, model the elements, then press **Send to Revit** in the top bar.
2. **Import** builds what was sent as native pipes, elbows, tees, beams, columns, walls and slabs, in one undo step, and selects them. A second import asks whether to replace the elements of the first one or to add the new ones beside them, so nothing is doubled by mistake. When the project has shared coordinates it also asks where to place them.

Install: run `Pointloom-<version>-setup.exe` from the [latest release](https://github.com/Latinu2020/pointloom/releases/latest) with Revit closed. It needs no administrator rights. Without the setup, copy the content of the zip's `RevitAddin` folder into `%APPDATA%\Autodesk\Revit\Addins\2025`. The add-in is not signed, so Revit asks on the first start whether to load it.

pyRevit users can instead use `Pointloom.extension` from the zip (`pyrevit extensions paths add <folder>`). Use one of the two, or the tab shows both sets of buttons.

### Dynamo graph

**Modelling > Export > Revit** writes three files side by side: the data file (`*.revit.txt`), `pointloom_to_revit.py` and `pointloom_to_revit.dyn`. In Revit open **Manage > Dynamo**, open the `.dyn`, pick the data file with **Browse** and press Run. The report in the Watch node lists what was created and what was not, and why.

- The project needs a pipe type, a piping system type and a level (start from a Mechanical or Plumbing template).
- Beams and columns use a family type named like the profile (`HEA 140`). If none is loaded, a duplicate of the first structural type is made and sized to the profile, as a rectangle: load the real profile family and run again for the true shape.
- Positions: the model is in metres from the scan origin. Give `[x, y, z]` to the script's second input, or the text `survey` to place it by the project's shared coordinates.
- Tees whose branch is not at 90 degrees cannot be made by the Revit API; the pipes are created and the report names the tee to add by hand.
- Slab thickness is 20 cm unless the scan shows the underside. A slab keeps the outline of the floor seen, including L shapes and openings of half a square metre or more. The script was run in Revit 2025 on a small test file (pipes with elbow and tee, column, beam, wall, slab with a hole); report what the Watch node says on your own projects.

## Command line

```powershell
pointloom.exe mesh scan.laz -o model.ply --quality fin
pointloom.exe detect scan.e57 -o objects.dxf
```

Options: `--quality rapid|normal|fin`, `--solid`, `--cell <m>`, `--smooth 0..10`. `POINTLOOM_LANG=ro` starts the interface in Romanian.

## How it works

- **Reading** (`cloud.rs`): all files in parallel; E57 scans keep their pose and colour.
- **Surface** (`surface.rs`): even points → normals → normals aligned between neighbours → signed distance on a sparse grid → zero level surface. Faces appear only where there are points.
- **Closed solid** (`poisson.rs`): Poisson reconstruction on a grid.
- **Objects** (`detect.rs`): planes grow from points with the same normal on the same plane; from what remains, RANSAC finds cylinders. Strips of a pipe wall are not reported as walls.
- **Measuring** (`refine.rs`): every detected plane and pipe is fitted again on all the loaded points, so sizes do not depend on the thinning used to find them. `detect --quality fin` also finds smaller objects.
- **Contours** (`contour.rs`): the slice is put on a grid, thinned to a line and traced; the terrain is the lowest point of each cell (no roofs or trees), with lines by marching squares.
- **DXF** (`dxf.rs`) and **3D view** (`render.rs`, one draw call per layer on the GPU).

## Limitations

- Detection is heuristic. It was tried on a church and on an industrial hall, not on a large collection. Small pipes, rods and stairs are not recognised.
- A plan or façade contour follows the scanned face of a wall, not its centre line. Vertical sections are supported; a façade silhouette (elevation) is not.
- The terrain is the bottom of the scan, as the scans carry no ground classification.
- Output formats: OBJ, PLY, STL and DXF. No PDF or DWG.
- Windows is the tested platform.

## Build

```powershell
cargo build --release
cargo test
```

Requires a recent stable Rust toolchain.

## License

[MIT](LICENSE)

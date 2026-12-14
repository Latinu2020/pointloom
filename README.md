# Pointloom

Weave LAS, LAZ and E57 point clouds into 3D meshes, recognised objects and verified contours. A native desktop app and command line tool written in Rust; the interface is in English and Romanian (the **EN / RO** button in the top bar; `POINTLOOM_LANG=ro` starts in Romanian).

## What it does

1. **Mesh.** Drop one or more scans on the window (several files = one object), pick the quality and press **Reconstruct surface**. Export as OBJ, PLY (scan coordinates and colours) or STL (local coordinates). *Closed solid* gives a watertight volume for 3D printing.
2. **Objects.** **Detect objects** finds walls, floors, sloped planes and pipes and colours them in the view. Delete what is wrong, then **Export → DXF** (metres; layers `WALLS`, `FLOORS`, `SLOPED_PLANES`, `PIPES`; pipe axis and diameter on `PIPE_AXES`).
3. **Contours** (the *Contours* button at the top):
   - **Plan**: a horizontal section at the height you choose.
   - **Façade**: a vertical section, with the direction and position you choose.
   - **Terrain**: contour lines with the cell and interval you choose.

   The contour is drawn over the points of the slice, with the share of points within 3 cm of a line and the mean deviation, so you can check it against the scan. A measure tool gives distances between two clicks. **Export DXF** writes 3D polylines in world coordinates on the layers `CONTOUR_PLAN`, `CONTOUR_FACADE`, `CONTOURS` and `CONTOURS_INDEX`.

Left mouse rotates, right mouse pans, the wheel zooms, double-click fits everything. `F` fit, `T` top, `Ctrl+O` open, `Ctrl+S` save.

## Command line

```powershell
pointloom.exe mesh scan.laz -o model.ply --quality fine
pointloom.exe detect scan.e57 -o objects.dxf
```

Options: `--quality rapid|normal|fin`, `--solid`, `--cell <m>`, `--smooth 0..10`.

## How it works

- **Reading** (`cloud.rs`): all files in parallel (LAS, LAZ, E57); above 8 million points the scan is thinned evenly.
- **Surface** (`surface.rs`): even points → normals → normals aligned between neighbours → signed distance on a sparse grid → the zero level surface. Faces appear only where there are points.
- **Closed solid** (`poisson.rs`): Poisson reconstruction on a grid.
- **Objects** (`detect.rs`, `dxf.rs`): planes grow from points with the same normal on the same plane; from what remains, RANSAC finds cylinders. Strips of a pipe wall are not reported as walls.
- **Contours** (`contour.rs`): the slice is put on a grid, thinned to a line and traced; the terrain is the lowest point of each cell, without roofs and trees, with lines by marching squares.
- **3D view** (`render.rs`): the graphics card draws every point and every triangle.

## Limits

- Detection is heuristic: tested on a building scan and on an industrial hall scan, not on a large collection. Small pipes, rods and stairs are not recognised.
- A plan or façade contour follows the scanned face of a wall, not its centre line. The façade *silhouette* (elevation) is not implemented; only vertical sections are.
- Terrain has no ground classification: it is the bottom of the scan.
- Export formats: OBJ, PLY, STL and DXF. No PDF or DWG.

## Build

```powershell
cargo build --release
cargo test
```

Windows is the tested platform. MIT licence.

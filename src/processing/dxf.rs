//! Writes the detected objects as a DXF drawing (AutoCAD R12, ASCII, metres): the file every CAD and BIM program opens.
use super::detect::{Kind, Object, Shape};
use anyhow::{Context, Result};
use std::fmt::Write as _;
use std::path::Path;

/// Layer name and AutoCAD colour number of each kind.
pub fn layer(k: Kind) -> (&'static str, u8) {
    match k {
        Kind::Wall => ("WALLS", 1),
        Kind::Floor => ("FLOORS", 5),
        Kind::Ceiling => ("CEILINGS", 4),
        Kind::Slope => ("SLOPED_PLANES", 3),
        Kind::Door => ("DOORS", 6),
        Kind::Table => ("TABLES", 40),
        Kind::Seat => ("SEATS", 50),
        Kind::Furniture => ("FURNITURE", 8),
        Kind::Pipe => ("PIPES", 30),
    }
}

const SIDES: usize = 16;

/// Layers of the modelled elements, after those of the detected objects.
pub const MODEL_LAYERS: [(&str, u8); 4] = [("MODEL_PIPES", 150), ("MODEL_STEEL", 1), ("MODEL_WALLS", 9), ("MODEL_SLABS", 42)];

const LINE_LAYERS: [(&str, u8); 9] = [("CONTOUR_PLAN", 2), ("CONTOUR_FACADE", 4), ("CONTOURS", 3), ("CONTOURS_INDEX", 30), ("MODEL_PIPES", 150), ("MODEL_STEEL", 1), ("MODEL_WALLS", 9), ("MODEL_SLABS", 42), ("PIPE_AXES", 2)];

/// Everything up to the entities: the layers.
fn header(d: &mut String) {
    let _ = write!(d, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC\n0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n{}\n", Kind::ALL.len() + LINE_LAYERS.len());
    let solid = Kind::ALL.map(layer);
    for (name, c) in solid.into_iter().chain(LINE_LAYERS.into_iter().filter(|l| l.0 != "PIPE_AXES")).chain([("PIPE_AXES", 2)]) {
        let _ = write!(d, "0\nLAYER\n2\n{name}\n70\n0\n62\n{c}\n6\nCONTINUOUS\n");
    }
    d.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
}

/// A line in 3D, in world coordinates.
pub struct Poly {
    pub layer: &'static str,
    pub pts: Vec<[f64; 3]>,
    pub closed: bool,
}

/// Lines as 3D polylines (POLYLINE flag 8, closed adds 1; VERTEX flag 32), which every CAD program reads.
pub fn write_polylines(polys: &[Poly], path: &Path) -> Result<()> {
    let mut d = String::new();
    header(&mut d);
    for p in polys {
        let _ = write!(d, "0\nPOLYLINE\n8\n{}\n66\n1\n10\n0\n20\n0\n30\n0\n70\n{}\n", p.layer, 8 + p.closed as u8);
        for v in &p.pts {
            let _ = write!(d, "0\nVERTEX\n8\n{}\n10\n{}\n20\n{}\n30\n{}\n70\n32\n", p.layer, v[0], v[1], v[2]);
        }
        let _ = write!(d, "0\nSEQEND\n8\n{}\n", p.layer);
    }
    d.push_str("0\nENDSEC\n0\nEOF\n");
    std::fs::write(path, d).with_context(|| format!("Nu pot scrie {}", path.display()))
}

/// `origin` is added to every coordinate, so the drawing keeps the survey position of the scan. `model` holds the
/// modelled elements as triangles (local coordinates), each on its layer.
pub fn write(objects: &[&Object], model: &[(&str, [[f64; 3]; 3])], origin: [f64; 3], path: &Path) -> Result<()> {
    let mut d = String::new();
    header(&mut d);
    for (layer, t) in model {
        let w = |p: [f64; 3]| [0, 1, 2].map(|k| p[k] + origin[k]);
        face(&mut d, layer, [w(t[0]), w(t[1]), w(t[2]), w(t[2])]);
    }
    let w = |p: [f32; 3]| [0, 1, 2].map(|k| p[k] as f64 + origin[k]);
    for o in objects {
        let (name, _) = layer(o.kind);
        match &o.shape {
            Shape::Plane { corners } => face(&mut d, name, [w(corners[0]), w(corners[1]), w(corners[2]), w(corners[3])]),
            Shape::Pipe { a, b, r } => {
                let (a, b) = (a.map(|v| v as f64), b.map(|v| v as f64));
                let axis = norm(sub(b, a));
                let u = norm(cross(axis, if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] }));
                let v = cross(axis, u);
                let ring = |c: [f64; 3], i: usize| {
                    let t = i as f64 / SIDES as f64 * std::f64::consts::TAU;
                    [0, 1, 2].map(|k| c[k] + (u[k] * t.cos() + v[k] * t.sin()) * *r as f64 + origin[k])
                };
                for i in 0..SIDES {
                    face(&mut d, name, [ring(a, i), ring(a, i + 1), ring(b, i + 1), ring(b, i)]);
                }
                let (pa, pb) = ([0, 1, 2].map(|k| a[k] + origin[k]), [0, 1, 2].map(|k| b[k] + origin[k]));
                let _ = write!(d, "0\nLINE\n8\nPIPE_AXES\n10\n{}\n20\n{}\n30\n{}\n11\n{}\n21\n{}\n31\n{}\n", pa[0], pa[1], pa[2], pb[0], pb[1], pb[2]);
                // the diameter in mm, written at the middle of the pipe
                let m = [0, 1, 2].map(|k| (pa[k] + pb[k]) * 0.5);
                let _ = write!(d, "0\nTEXT\n8\nPIPE_AXES\n10\n{}\n20\n{}\n30\n{}\n40\n{}\n1\nD{:.0}\n", m[0], m[1], m[2], (*r as f64).max(0.05), *r * 2000.0);
            }
        }
    }
    d.push_str("0\nENDSEC\n0\nEOF\n");
    std::fs::write(path, d).with_context(|| format!("Nu pot scrie {}", path.display()))
}

fn face(d: &mut String, layer: &str, p: [[f64; 3]; 4]) {
    let _ = write!(d, "0\n3DFACE\n8\n{layer}\n");
    for (i, q) in p.iter().enumerate() {
        let _ = write!(d, "{}\n{}\n{}\n{}\n{}\n{}\n", 10 + i, q[0], 20 + i, q[1], 30 + i, q[2]);
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt().max(1e-12);
    a.map(|v| v / l)
}

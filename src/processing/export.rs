use super::Mesh;
use anyhow::{bail, Result};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

/// Writes OBJ, PLY or STL, by the extension of the path.
pub fn export(mesh: &Mesh, path: &Path) -> Result<()> {
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if !matches!(ext.as_str(), "obj" | "ply" | "stl") {
        tr!(bail!("Format necunoscut: .{ext} (folosește .obj, .ply sau .stl)"), bail!("Unknown format: .{ext} (use .obj, .ply or .stl)"));
    }
    let mut w = BufWriter::new(File::create(path)?);
    match ext.as_str() {
        "obj" => obj(mesh, &mut w)?,
        "ply" => ply(mesh, &mut w)?,
        _ => stl(mesh, &mut w)?,
    }
    w.flush()?;
    Ok(())
}

fn obj(m: &Mesh, w: &mut impl Write) -> Result<()> {
    writeln!(w, "# Pointloom")?;
    for (i, v) in m.vertices.iter().enumerate() {
        let p = m.world(*v);
        write!(w, "v {:.4} {:.4} {:.4}", p[0], p[1], p[2])?;
        match m.colors.get(i) {
            Some(c) => writeln!(w, " {:.3} {:.3} {:.3}", c[0] as f32 / 255.0, c[1] as f32 / 255.0, c[2] as f32 / 255.0)?,
            None => writeln!(w)?,
        }
    }
    for n in &m.normals {
        writeln!(w, "vn {:.4} {:.4} {:.4}", n[0], n[1], n[2])?;
    }
    for f in &m.faces {
        let [a, b, c] = f.map(|i| i + 1);
        writeln!(w, "f {a}//{a} {b}//{b} {c}//{c}")?;
    }
    Ok(())
}

fn ply(m: &Mesh, w: &mut impl Write) -> Result<()> {
    let color = !m.colors.is_empty();
    writeln!(w, "ply\nformat binary_little_endian 1.0\nelement vertex {}", m.vertices.len())?;
    for a in ["x", "y", "z"] {
        writeln!(w, "property double {a}")?;
    }
    for a in ["nx", "ny", "nz"] {
        writeln!(w, "property float {a}")?;
    }
    if color {
        for a in ["red", "green", "blue"] {
            writeln!(w, "property uchar {a}")?;
        }
    }
    writeln!(w, "element face {}\nproperty list uchar int vertex_indices\nend_header", m.faces.len())?;
    for (i, v) in m.vertices.iter().enumerate() {
        for c in m.world(*v) {
            w.write_all(&c.to_le_bytes())?;
        }
        for c in m.normals[i] {
            w.write_all(&c.to_le_bytes())?;
        }
        if color {
            w.write_all(&m.colors[i])?;
        }
    }
    for f in &m.faces {
        w.write_all(&[3])?;
        for i in f {
            w.write_all(&i.to_le_bytes())?;
        }
    }
    Ok(())
}

/// Binary STL. Its coordinates are 32-bit, so they stay relative to the origin of the mesh.
fn stl(m: &Mesh, w: &mut impl Write) -> Result<()> {
    let mut head = [0u8; 80];
    head[..8].copy_from_slice(b"Pointloom");
    w.write_all(&head)?;
    w.write_all(&(m.faces.len() as u32).to_le_bytes())?;
    for f in &m.faces {
        let n = m.face_normal(f);
        let l = super::mesh::dot(n, n).sqrt().max(1e-20);
        for v in [n.map(|c| c / l), m.vertices[f[0] as usize], m.vertices[f[1] as usize], m.vertices[f[2] as usize]] {
            for c in v {
                w.write_all(&c.to_le_bytes())?;
            }
        }
        w.write_all(&[0, 0])?;
    }
    Ok(())
}

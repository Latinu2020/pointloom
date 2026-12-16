//! The scan formats this program reads itself (LAS, LAZ and E57 are read by their libraries): PTS and XYZ text, the
//! binary `Grid.pts` of an InfiPoints project, PTX, PLY and RCS. Each gives its points one by one to a `Sink`.

use anyhow::{bail, ensure, Context, Result};
use std::io::{BufRead, Read, Seek, SeekFrom};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

/// Takes a point: its place in the world, its intensity and its colour.
pub type Sink<'a> = &'a mut dyn FnMut([f64; 3], u16, [u16; 3]);

fn extension(path: &Path) -> String {
    path.extension().map(|e| e.to_string_lossy().to_lowercase()).unwrap_or_default()
}

pub fn handles(path: &Path) -> bool {
    matches!(extension(path).as_str(), "pts" | "xyz" | "ptx" | "ply" | "rcs")
}

/// The number of points and the first one, which anchors the local coordinates.
pub fn peek(path: &Path) -> Result<(u64, [f64; 3])> {
    match extension(path).as_str() {
        "rcs" => {
            let r = Rcs::open(path)?;
            Ok((r.leaves.iter().map(|l| l.points).sum(), r.centre))
        }
        "ply" => {
            let ply = Ply::open(path)?;
            let count = ply.count;
            let mut first = None;
            ply.read(1, true, &AtomicBool::new(false), &mut |p, _, _| first = Some(p))?;
            Ok((count, first.context(empty(path))?))
        }
        _ => {
            // the text formats are counted by reading them
            let (mut n, mut first) = (0u64, None);
            read(path, 1, &AtomicBool::new(false), &mut |p, _, _| {
                n += 1;
                first.get_or_insert(p);
            })?;
            Ok((n, first.context(empty(path))?))
        }
    }
}

fn empty(path: &Path) -> String {
    tr!(format!("{} nu conține puncte.", path.display()), format!("{} contains no points.", path.display()))
}

/// Gives every `stride`-th point of the file to `point`.
pub fn read(path: &Path, stride: u64, cancel: &AtomicBool, point: Sink) -> Result<()> {
    match extension(path).as_str() {
        "rcs" => Rcs::open(path)?.read(path, stride, cancel, point),
        "ply" => Ply::open(path)?.read(stride, false, cancel, point),
        "ptx" => ptx_read(path, stride, cancel, point),
        _ if is_binary(path)? => binary_read(path, stride, cancel, point),
        _ => {
            let mut i = 0u64;
            for line in text_lines(path)? {
                let Some((p, intensity, rgb)) = text_point(&line?) else { continue };
                if i % stride == 0 {
                    point(p, intensity, rgb);
                }
                i += 1;
                if i % 500_000 == 0 {
                    ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
                }
            }
            Ok(())
        }
    }
}

/// One line of a PTS or XYZ file: x y z, then optionally intensity, or r g b, or intensity r g b. Other lines (the
/// point counts of a PTS file, headers) are None.
fn text_point(line: &str) -> Option<([f64; 3], u16, [u16; 3])> {
    let mut v = [0.0f64; 7];
    let mut n = 0;
    for part in line.split([' ', '\t', ',', ';']).filter(|s| !s.is_empty()).take(7) {
        v[n] = part.parse().ok()?;
        n += 1;
    }
    if n < 3 || !v[..3].iter().all(|x| x.is_finite()) {
        return None;
    }
    // PTS intensity runs from -2048 to 2047; others from 0 to 1 or to 65535
    let level = |i: f64| if i < 0.0 { (i + 2048.0) as u16 } else if i <= 1.0 { (i * 65535.0) as u16 } else { i as u16 };
    let colour = |k: usize| [v[k], v[k + 1], v[k + 2]].map(|c| c as u16);
    let (intensity, rgb) = match n {
        4 | 5 => (level(v[3]), [0; 3]),
        6 => (0, colour(3)),
        7 => (level(v[3]), colour(4)),
        _ => (0, [0; 3]),
    };
    Some(([v[0], v[1], v[2]], intensity, rgb))
}

fn text_lines(path: &std::path::Path) -> Result<impl Iterator<Item = std::io::Result<String>>> {
    let file = std::fs::File::open(path).with_context(|| tr!(format!("Nu pot deschide {}", path.display()), format!("Cannot open {}", path.display())))?;
    Ok(std::io::BufRead::lines(std::io::BufReader::new(file)))
}

/// A `.pts` that is not text: the point file of an InfiPoints project (`Index/Grid.pts`), 24 bytes a point: x, y, z
/// (f32), intensity (u16), 2 unused, colour as blue, green, red, alpha, 4 unused.
const RECORD: usize = 24;

fn is_binary(path: &std::path::Path) -> Result<bool> {
    let mut head = [0u8; 4096];
    let mut file = std::fs::File::open(path).with_context(|| tr!(format!("Nu pot deschide {}", path.display()), format!("Cannot open {}", path.display())))?;
    let n = std::io::Read::read(&mut file, &mut head)?;
    Ok(head[..n].contains(&0) && file.metadata()?.len() % RECORD as u64 == 0)
}

fn binary_point(r: &[u8]) -> ([f64; 3], u16, [u16; 3]) {
    let at = std::array::from_fn(|k| f32::from_le_bytes([r[4 * k], r[4 * k + 1], r[4 * k + 2], r[4 * k + 3]]) as f64);
    (at, u16::from_le_bytes([r[12], r[13]]), [r[18] as u16, r[17] as u16, r[16] as u16])
}

/// Calls `point` with every `stride`-th point of a binary `.pts` file.
fn binary_read(path: &Path, stride: u64, cancel: &AtomicBool, point: Sink) -> Result<()> {
    let mut file = std::fs::File::open(path)?;
    let mut block = vec![0u8; RECORD * 100_000];
    let mut i = 0u64;
    loop {
        ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
        let mut n = 0;
        while n < block.len() {
            match std::io::Read::read(&mut file, &mut block[n..])? {
                0 => break,
                m => n += m,
            }
        }
        if n < RECORD {
            return Ok(());
        }
        for r in block[..n].chunks_exact(RECORD) {
            if i % stride == 0 {
                let (p, intensity, rgb) = binary_point(r);
                if p.iter().all(|c| c.is_finite()) {
                    point(p, intensity, rgb);
                }
            }
            i += 1;
        }
    }
}

// ---- PTX (Leica): per scan a header (columns, rows, the scanner's position and its 4x4 transform), then the points.

fn numbers(line: &str) -> Vec<f64> {
    line.split_whitespace().filter_map(|w| w.parse().ok()).collect()
}

fn ptx_read(path: &Path, stride: u64, cancel: &AtomicBool, point: Sink) -> Result<()> {
    let mut lines = text_lines(path)?;
    let damaged = || tr!(format!("Fișier PTX deteriorat: {}", path.display()), format!("Damaged PTX file: {}", path.display()));
    let mut i = 0u64;
    while let Some(columns) = lines.next() {
        let columns = columns?;
        if columns.trim().is_empty() {
            continue;
        }
        let columns: u64 = columns.trim().parse().ok().with_context(damaged)?;
        let mut header = Vec::new();
        for _ in 0..9 {
            header.push(numbers(&lines.next().with_context(damaged)??));
        }
        let rows = *header[0].first().with_context(damaged)? as u64;
        // the last four lines: the transform, one column of the usual matrix per line, the shift last
        let m: Vec<&Vec<f64>> = header[5..].iter().collect();
        ensure!(m.iter().all(|r| r.len() == 4), damaged());
        for _ in 0..columns * rows {
            let line = lines.next().with_context(damaged)??;
            let v = numbers(&line);
            ensure!(v.len() >= 3, damaged());
            // 0 0 0 marks a direction with no return
            if v[..3] == [0.0; 3] {
                continue;
            }
            if i % stride == 0 {
                let p = [0, 1, 2].map(|k| v[0] * m[0][k] + v[1] * m[1][k] + v[2] * m[2][k] + m[3][k]);
                let intensity = v.get(3).map_or(0, |i| (i.clamp(0.0, 1.0) * 65535.0) as u16);
                let rgb = if v.len() >= 7 { [v[4], v[5], v[6]].map(|c| c as u16) } else { [0; 3] };
                point(p, intensity, rgb);
            }
            i += 1;
            if i % 500_000 == 0 {
                ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
            }
        }
    }
    Ok(())
}

// ---- PLY: the vertex element, text or binary little-endian.

#[derive(Clone, Copy)]
enum Scalar {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl Scalar {
    fn named(name: &str) -> Option<Scalar> {
        Some(match name {
            "char" | "int8" => Scalar::I8,
            "uchar" | "uint8" => Scalar::U8,
            "short" | "int16" => Scalar::I16,
            "ushort" | "uint16" => Scalar::U16,
            "int" | "int32" => Scalar::I32,
            "uint" | "uint32" => Scalar::U32,
            "float" | "float32" => Scalar::F32,
            "double" | "float64" => Scalar::F64,
            _ => return None,
        })
    }

    fn size(self) -> usize {
        match self {
            Scalar::I8 | Scalar::U8 => 1,
            Scalar::I16 | Scalar::U16 => 2,
            Scalar::I32 | Scalar::U32 | Scalar::F32 => 4,
            Scalar::F64 => 8,
        }
    }

    fn get(self, b: &[u8]) -> f64 {
        let mut x = [0u8; 8];
        x[..self.size()].copy_from_slice(&b[..self.size()]);
        match self {
            Scalar::I8 => x[0] as i8 as f64,
            Scalar::U8 => x[0] as f64,
            Scalar::I16 => i16::from_le_bytes([x[0], x[1]]) as f64,
            Scalar::U16 => u16::from_le_bytes([x[0], x[1]]) as f64,
            Scalar::I32 => i32::from_le_bytes([x[0], x[1], x[2], x[3]]) as f64,
            Scalar::U32 => u32::from_le_bytes([x[0], x[1], x[2], x[3]]) as f64,
            Scalar::F32 => f32::from_le_bytes([x[0], x[1], x[2], x[3]]) as f64,
            Scalar::F64 => f64::from_le_bytes(x),
        }
    }
}

struct Ply {
    body: std::io::BufReader<std::fs::File>,
    ascii: bool,
    count: u64,
    fields: Vec<(String, Scalar)>,
}

impl Ply {
    fn open(path: &Path) -> Result<Ply> {
        let bad = |why: &str| tr!(anyhow::anyhow!("PLY necitibil {}: {why}", path.display()), anyhow::anyhow!("Cannot read the PLY {}: {why}", path.display()));
        let file = std::fs::File::open(path).with_context(|| tr!(format!("Nu pot deschide {}", path.display()), format!("Cannot open {}", path.display())))?;
        let mut body = std::io::BufReader::new(file);
        let (mut ascii, mut count, mut fields) = (false, None, Vec::new());
        let (mut in_vertex, mut first) = (false, true);
        loop {
            let mut line = String::new();
            ensure!(body.read_line(&mut line)? > 0, bad("end_header"));
            let words: Vec<&str> = line.split_whitespace().collect();
            if std::mem::take(&mut first) {
                ensure!(words == ["ply"], bad("ply"));
                continue;
            }
            match words.as_slice() {
                ["format", "ascii", ..] => ascii = true,
                ["format", "binary_little_endian", ..] => {}
                ["format", other, ..] => return Err(bad(other)),
                ["element", "vertex", n] => (in_vertex, count) = (true, n.parse().ok()),
                // the points must come first: what follows them is left unread
                ["element", other, ..] => {
                    ensure!(count.is_some(), bad(other));
                    in_vertex = false;
                }
                ["property", kind, name] if in_vertex => fields.push((name.to_string(), Scalar::named(kind).ok_or_else(|| bad(kind))?)),
                ["property", ..] if in_vertex => return Err(bad("list")),
                ["end_header"] => break,
                _ => {}
            }
        }
        let count = count.ok_or_else(|| bad("vertex"))?;
        ensure!(["x", "y", "z"].iter().all(|a| fields.iter().any(|f| f.0 == *a)), bad("x y z"));
        Ok(Ply { body, ascii, count, fields })
    }

    fn read(mut self, stride: u64, first_only: bool, cancel: &AtomicBool, point: Sink) -> Result<()> {
        let find = |names: &[&str]| self.fields.iter().position(|f| names.contains(&f.0.as_str()));
        let xyz = ["x", "y", "z"].map(|a| find(&[a]).unwrap());
        let rgb = [["red", "diffuse_red"], ["green", "diffuse_green"], ["blue", "diffuse_blue"]].map(|n| find(&n));
        let intensity = find(&["intensity", "scalar_intensity", "scalar_Intensity"]);
        let offsets: Vec<usize> = self.fields.iter().scan(0, |at, f| Some(std::mem::replace(at, *at + f.1.size()))).collect();
        let size: usize = self.fields.iter().map(|f| f.1.size()).sum();
        let mut record = vec![0u8; size];
        let (mut line, mut values) = (String::new(), vec![0.0; self.fields.len()]);
        for i in 0..self.count {
            if self.ascii {
                line.clear();
                ensure!(self.body.read_line(&mut line)? > 0, tr!("Fișier PLY trunchiat.", "Truncated PLY file."));
                let v = numbers(&line);
                ensure!(v.len() >= values.len(), tr!("Fișier PLY deteriorat.", "Damaged PLY file."));
                values.copy_from_slice(&v[..self.fields.len()]);
            } else {
                self.body.read_exact(&mut record).context(tr!("Fișier PLY trunchiat.", "Truncated PLY file."))?;
                for (k, v) in values.iter_mut().enumerate() {
                    *v = self.fields[k].1.get(&record[offsets[k]..]);
                }
            }
            if i % stride == 0 {
                let p = xyz.map(|k| values[k]);
                if p.iter().all(|c| c.is_finite()) {
                    let colour = rgb.map(|k| k.map_or(0, |k| values[k] as u16));
                    let level = intensity.map_or(0.0, |k| values[k]);
                    point(p, if level <= 1.0 { (level * 65535.0) as u16 } else { level as u16 }, colour);
                    if first_only {
                        return Ok(());
                    }
                }
            }
            if i % 500_000 == 0 {
                ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
            }
        }
        Ok(())
    }
}

// ---- RCS (Autodesk ReCap).
// The layout and this reader follow EPCC (https://github.com/EPCCdev/EPCC), Copyright (c) 2026 EPCC Developers,
// MIT licence: see THIRD_PARTY.md.

const RCS_SECTIONS: usize = 0x129;
const RCS_LEAF: usize = 368;
const RCS_POINT: usize = 16;

struct Leaf {
    /// lower corner of the leaf's cube, from the scan's centre
    min: [f64; 3],
    points: u64,
    at: u64,
}

struct Rcs {
    centre: [f64; 3],
    colour: bool,
    leaves: Vec<Leaf>,
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

fn u64_at(b: &[u8], at: usize) -> u64 {
    u32_at(b, at) as u64 | (u32_at(b, at + 4) as u64) << 32
}

fn f64s_at(b: &[u8], at: usize) -> [f64; 3] {
    [0, 1, 2].map(|k| f64::from_bits(u64_at(b, at + 8 * k)))
}

impl Rcs {
    fn open(path: &Path) -> Result<Rcs> {
        let bad = || tr!(format!("Fișier RCS necunoscut sau deteriorat: {}", path.display()), format!("Unknown or damaged RCS file: {}", path.display()));
        let mut file = std::fs::File::open(path).with_context(|| tr!(format!("Nu pot deschide {}", path.display()), format!("Cannot open {}", path.display())))?;
        let size = file.metadata()?.len();
        let mut head = vec![0u8; RCS_SECTIONS + 4];
        file.read_exact(&mut head).with_context(bad)?;
        ensure!(head.starts_with(b"ADOCT"), bad());
        let sections = u32_at(&head, RCS_SECTIONS) as usize;
        ensure!(sections <= 64, bad());
        let mut table = vec![0u8; sections * 24];
        file.read_exact(&mut table).with_context(bad)?;
        let section = |kind: u64| table.chunks_exact(24).find(|e| u64_at(e, 0) == kind).map(|e| (u64_at(e, 8), u64_at(e, 16))).filter(|&(at, len)| at.checked_add(len).is_some_and(|end| end <= size));
        let (Some((leaves_at, leaves_len)), Some((points_at, points_len))) = (section(2), section(1)) else { bail!(bad()) };
        let mut records = vec![0u8; leaves_len as usize];
        file.seek(SeekFrom::Start(leaves_at))?;
        file.read_exact(&mut records).with_context(bad)?;
        ensure!(records.len() >= 8, bad());
        let count = u32_at(&records, 0) as usize;
        ensure!(count.checked_mul(RCS_LEAF).is_some_and(|n| n + 8 <= records.len()), bad());
        let mut at = points_at;
        let mut leaves = Vec::with_capacity(count);
        // a leaf's block: the words of its own octree (at least one a point), then the points
        for r in records[8..8 + count * RCS_LEAF].chunks_exact(RCS_LEAF) {
            let (points, block) = (u32_at(r, 100) as u64, u32_at(r, 104) as u64);
            let words = block.checked_sub(points * RCS_POINT as u64).filter(|w| *w >= 4 * points).with_context(bad)?;
            leaves.push(Leaf { min: f64s_at(r, 0), points, at: at + words });
            at += block;
        }
        ensure!(at == points_at + points_len, bad());
        Ok(Rcs { centre: f64s_at(&head, 0x10), colour: head[0xE0] != 0, leaves })
    }

    fn read(&self, path: &Path, stride: u64, cancel: &AtomicBool, point: Sink) -> Result<()> {
        let mut file = std::fs::File::open(path)?;
        let (mut records, mut i) = (Vec::new(), 0u64);
        for leaf in self.leaves.iter().filter(|l| l.points > 0) {
            ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
            records.resize(leaf.points as usize * RCS_POINT, 0);
            file.seek(SeekFrom::Start(leaf.at))?;
            file.read_exact(&mut records)?;
            let origin = [0, 1, 2].map(|k| self.centre[k] + leaf.min[k]);
            for r in records.chunks_exact(RCS_POINT) {
                if i % stride == 0 {
                    // x, y, z: 18 bits each, on a 1 mm grid from the leaf's corner
                    let packed = u64_at(r, 0);
                    let p = [0, 1, 2].map(|k| origin[k] + ((packed >> (18 * k)) & 0x3FFFF) as f64 * 0.001);
                    let rgb = if self.colour { [r[11], r[10], r[9]].map(|c| c as u16) } else { [0; 3] };
                    point(p, r[8] as u16 * 257, rgb);
                }
                i += 1;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::cloud::Cloud;

    #[test]
    fn a_pts_and_an_xyz_file_are_read() {
        assert!(text_point("12").is_none() && text_point("x y z").is_none());
        assert_eq!(text_point("1.5,2,3").unwrap().0, [1.5, 2.0, 3.0]);
        assert_eq!(text_point("1 2 3 -2048 10 20 30").unwrap(), ([1.0, 2.0, 3.0], 0, [10, 20, 30]));
        let path = std::env::temp_dir().join(format!("pointloom_test_{}.pts", std::process::id()));
        std::fs::write(&path, "2\n500000.0 400000.0 10.0 0 255 0 0\n500001.0 400002.0 11.0 100 0 255 0\n").unwrap();
        let c = Cloud::load(std::slice::from_ref(&path), &AtomicBool::new(false), &|_, _| {}).unwrap();
        std::fs::remove_file(path).ok();
        assert_eq!((c.points.len(), c.has_rgb), (2, true));
        let x: f64 = c.points.iter().map(|p| p.pos[0] as f64 + c.origin[0]).fold(f64::MIN, f64::max);
        assert!((x - 500001.0).abs() < 1e-3);
    }

    #[test]
    fn a_binary_pts_file_is_read() {
        let mut data = Vec::new();
        for i in 0..3u8 {
            data.extend([i as f32, 2.0, 3.0].iter().flat_map(|c| c.to_le_bytes()));
            data.extend([100, 0, 0, 0, 10, 20, 30, 255, 1, 0, 0, 0]);
        }
        let path = std::env::temp_dir().join(format!("pointloom_test_bin_{}.pts", std::process::id()));
        std::fs::write(&path, data).unwrap();
        let c = Cloud::load(std::slice::from_ref(&path), &AtomicBool::new(false), &|_, _| {}).unwrap();
        std::fs::remove_file(path).ok();
        assert_eq!((c.points.len(), c.points[0].rgb), (3, [30, 20, 10]));
    }

    /// POINTLOOM_SCAN=<file>[;<file>]: count, bounds and mean colour of each, to compare two forms of one scan.
    #[test]
    #[ignore]
    fn real_scan_bounds() {
        let Ok(paths) = std::env::var("POINTLOOM_SCAN") else { return };
        for path in paths.split(';') {
            let (mut lo, mut hi, mut colour, mut n) = ([f64::MAX; 3], [f64::MIN; 3], [0u64; 3], 0u64);
            read(Path::new(path), 1, &AtomicBool::new(false), &mut |p, _, rgb| {
                for k in 0..3 {
                    (lo[k], hi[k], colour[k]) = (lo[k].min(p[k]), hi[k].max(p[k]), colour[k] + rgb[k] as u64);
                }
                n += 1;
            })
            .unwrap();
            println!("{path}\n  {n} points, header {}\n  min {lo:.2?}\n  max {hi:.2?}\n  colour {:?}", peek(Path::new(path)).unwrap().0, colour.map(|c| c / n.max(1)));
        }
    }

    #[test]
    fn a_ply_and_a_ptx_file_are_read() {
        let dir = std::env::temp_dir();
        let all = |name: &str, data: &[u8]| {
            let path = dir.join(format!("pointloom_test_{}_{name}", std::process::id()));
            std::fs::write(&path, data).unwrap();
            let mut got = Vec::new();
            read(&path, 1, &AtomicBool::new(false), &mut |p, _, rgb| got.push((p, rgb))).unwrap();
            assert_eq!(peek(&path).unwrap(), (got.len() as u64, got[0].0));
            std::fs::remove_file(path).ok();
            got
        };
        let header = "ply\nformat binary_little_endian 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
        let mut binary = header.as_bytes().to_vec();
        binary.extend([1.0f32, 2.0, 3.0].iter().flat_map(|c| c.to_le_bytes()));
        binary.extend([10, 20, 30]);
        assert_eq!(all("b.ply", &binary), [([1.0, 2.0, 3.0], [10, 20, 30])]);
        let text = header.replace("binary_little_endian", "ascii") + "4 5 6 1 2 3\n";
        assert_eq!(all("a.ply", text.as_bytes()), [([4.0, 5.0, 6.0], [1, 2, 3])]);
        // one column of two rows, shifted by 100 along x; the second direction saw nothing
        let ptx = "1\n2\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n1 0 0 0\n0 1 0 0\n0 0 1 0\n100 0 0 1\n1 2 3 0.5 9 8 7\n0 0 0 0.5 0 0 0\n";
        assert_eq!(all("s.ptx", ptx.as_bytes()), [([101.0, 2.0, 3.0], [9, 8, 7])]);
    }
}

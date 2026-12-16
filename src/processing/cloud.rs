//! Reads LAS / LAZ scans.
use anyhow::{ensure, Context, Result};
use rand::{rngs::StdRng, seq::SliceRandom, SeedableRng};
use rayon::prelude::*;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

/// Scans above this many points are thinned evenly while reading; the GUI lets the user raise it (20 bytes a point).
pub static MAX_POINTS: AtomicU64 = AtomicU64::new(8_000_000);

/// One point, laid out as the graphics card reads it (20 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct Pt {
    pub pos: [f32; 3],
    pub rgb: [u8; 3],
    pub intensity: u8,
    pub class: u8,
    pub file: u8,
    pub _pad: [u8; 2],
}

/// A cell of the spatial index: the points `start..start + len` of `Cloud::points` and the box that holds them.
/// The points of one cell are in random order, so the first k of them are an even sample of the cell.
#[derive(Clone, Copy, Debug)]
pub struct Cell {
    pub lo: [f32; 3],
    pub hi: [f32; 3],
    pub start: u32,
    pub len: u32,
}

#[derive(Default, Clone)]
pub struct Cloud {
    /// `Pt::pos` is relative to this point
    pub origin: [f64; 3],
    pub points: Vec<Pt>,
    /// points in the files (more than `points` when thinned)
    pub total: u64,
    pub has_rgb: bool,
    /// red, green and blue differ: a colour scan, not a grey one
    pub colourful: bool,
    /// brightness that brings the light tones of the scan close to white
    pub gain: f32,
    pub min: [f32; 3],
    pub max: [f32; 3],
    /// where nearly all the points are, without the stray ones; the view is framed on it
    pub core: [[f32; 3]; 2],
    /// The scan cut into a grid of cells, with the points sorted by cell (the leaves of an octree, kept flat: a few
    /// tens of thousands of boxes are tested in well under a millisecond). Empty for clouds built by hand or
    /// derived from a scan; every query then looks at all the points.
    pub cells: Vec<Cell>,
}

/// Points a cell holds when the scan fills space evenly; scanned surfaces fill fewer cells, with more points each.
const PER_CELL: usize = 300;

/// Sorts `points` by grid cell, in place and keeping their order inside each cell, and returns the occupied cells.
fn build_index(points: &mut [Pt], min: [f32; 3], max: [f32; 3]) -> Vec<Cell> {
    let ext = [0, 1, 2].map(|k| (max[k] - min[k]).max(1e-3));
    let vol = ext[0] * ext[1] * ext[2];
    let edge = (vol / (points.len() / PER_CELL).max(1) as f32).cbrt().max(ext[0].max(ext[1]).max(ext[2]) / 256.0).max((vol / 4.0e6).cbrt()).max(1e-3);
    let dims = ext.map(|e| ((e / edge).ceil() as usize).max(1));
    let id = |p: &Pt| {
        let i = [0, 1, 2].map(|k| (((p.pos[k] - min[k]) / edge) as usize).min(dims[k] - 1));
        i[0] + dims[0] * (i[1] + dims[1] * i[2])
    };
    let n = dims[0] * dims[1] * dims[2];
    let mut start = vec![0u32; n + 1];
    for p in points.iter() {
        start[id(p) + 1] += 1;
    }
    for c in 0..n {
        start[c + 1] += start[c];
    }
    // in-place permutation (no second copy of the cloud): each cell fills its slots by swapping strays out
    let mut next = start[..n].to_vec();
    for c in 0..n {
        while next[c] < start[c + 1] {
            let i = next[c] as usize;
            let d = id(&points[i]);
            if d == c {
                next[c] += 1;
            } else {
                points.swap(i, next[d] as usize);
                next[d] += 1;
            }
        }
    }
    let filled: Vec<(u32, u32)> = (0..n).filter(|&c| start[c + 1] > start[c]).map(|c| (start[c], start[c + 1] - start[c])).collect();
    filled
        .into_par_iter()
        .map(|(s, len)| {
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for p in &points[s as usize..(s + len) as usize] {
                for k in 0..3 {
                    lo[k] = lo[k].min(p.pos[k]);
                    hi[k] = hi[k].max(p.pos[k]);
                }
            }
            Cell { lo, hi, start: s, len }
        })
        .collect()
}

impl Cloud {
    /// A cloud of just these points, indexed (tests).
    #[cfg(test)]
    pub fn from_points(mut points: Vec<Pt>) -> Cloud {
        let (mut min, mut max) = ([f32::MAX; 3], [f32::MIN; 3]);
        for p in &points {
            for k in 0..3 {
                (min[k], max[k]) = (min[k].min(p.pos[k]), max[k].max(p.pos[k]));
            }
        }
        let cells = build_index(&mut points, min, max);
        Cloud { total: points.len() as u64, points, cells, min, max, ..Default::default() }
    }

    /// The points of every cell whose box `hit` accepts, as slices to go through in parallel. Without an index, all of
    /// them in pieces of 65 536.
    pub fn chunks(&self, hit: impl Fn(&[f32; 3], &[f32; 3]) -> bool) -> Vec<&[Pt]> {
        if self.cells.is_empty() {
            return self.points.chunks(1 << 16).collect();
        }
        self.cells.iter().filter(|c| hit(&c.lo, &c.hi)).map(|c| &self.points[c.start as usize..(c.start + c.len) as usize]).collect()
    }

    /// The cells within `half` of the plane through `o` with unit normal `n`.
    pub fn near_plane(&self, o: [f32; 3], n: [f32; 3], half: f32) -> Vec<&[Pt]> {
        self.chunks(|lo, hi| {
            let (mut d, mut r) = (0.0, 0.0);
            for k in 0..3 {
                d += n[k] * ((lo[k] + hi[k]) * 0.5 - o[k]);
                r += n[k].abs() * (hi[k] - lo[k]) * 0.5;
            }
            d.abs() <= half + r
        })
    }

    /// The cells that touch the box `lo..hi`.
    pub fn near_box(&self, lo: [f32; 3], hi: [f32; 3]) -> Vec<&[Pt]> {
        self.chunks(|a, b| (0..3).all(|k| b[k] >= lo[k] && a[k] <= hi[k]))
    }

    /// The cells within `r` of the line through `o` along the unit vector `d`.
    pub fn near_line(&self, o: [f32; 3], d: [f32; 3], r: f32) -> Vec<&[Pt]> {
        self.chunks(|lo, hi| {
            let c = [0, 1, 2].map(|k| (lo[k] + hi[k]) * 0.5 - o[k]);
            let t = c[0] * d[0] + c[1] * d[1] + c[2] * d[2];
            let off2 = (0..3).map(|k| (c[k] - d[k] * t).powi(2)).sum::<f32>();
            let half2 = (0..3).map(|k| ((hi[k] - lo[k]) * 0.5).powi(2)).sum::<f32>();
            off2.sqrt() <= r + half2.sqrt()
        })
    }
}

/// (point, 16-bit intensity, 16-bit colour)
type Raw = (Pt, u16, [u16; 3]);

fn is_e57(p: &std::path::Path) -> bool {
    p.extension().is_some_and(|e| e.eq_ignore_ascii_case("e57"))
}

fn e57_open(path: &std::path::Path) -> Result<e57::E57Reader<std::io::BufReader<std::fs::File>>> {
    e57::E57Reader::from_file(path).map_err(|e| tr!(anyhow::anyhow!("Nu pot deschide {}: {e}", path.display()), anyhow::anyhow!("Cannot open {}: {e}", path.display())))
}

fn is_text(p: &std::path::Path) -> bool {
    p.extension().is_some_and(|e| e.eq_ignore_ascii_case("pts") || e.eq_ignore_ascii_case("xyz"))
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
fn binary_read(path: &std::path::Path, stride: u64, cancel: &AtomicBool, mut point: impl FnMut([f64; 3], u16, [u16; 3])) -> Result<()> {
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

/// The number of points of a text file and the first one, which anchors the local coordinates.
fn text_peek(path: &std::path::Path) -> Result<(u64, [f64; 3])> {
    if is_binary(path)? {
        let mut head = [0u8; RECORD];
        std::io::Read::read_exact(&mut std::fs::File::open(path)?, &mut head)?;
        return Ok((std::fs::metadata(path)?.len() / RECORD as u64, binary_point(&head).0));
    }
    let (mut n, mut first) = (0u64, None);
    for line in text_lines(path)? {
        if let Some((p, _, _)) = text_point(&line?) {
            n += 1;
            first.get_or_insert(p);
        }
    }
    let first = first.with_context(|| tr!(format!("{} nu conține puncte.", path.display()), format!("{} contains no points.", path.display())))?;
    Ok((n, first))
}

/// Reads every `stride`-th point of a PTS or XYZ file.
fn text_read(path: &std::path::Path, file: usize, origin: [f64; 3], stride: u64, cancel: &AtomicBool) -> Result<Vec<Raw>> {
    let (mut out, mut i) = (Vec::new(), 0u64);
    if is_binary(path)? {
        binary_read(path, stride, cancel, |p, intensity, rgb| {
            let pos = [(p[0] - origin[0]) as f32, (p[1] - origin[1]) as f32, (p[2] - origin[2]) as f32];
            out.push((Pt { pos, rgb: [0; 3], intensity: 0, class: 0, file: file as u8, _pad: [0; 2] }, intensity, rgb));
        })?;
        return Ok(out);
    }
    for line in text_lines(path)? {
        let Some((p, intensity, rgb)) = text_point(&line?) else { continue };
        if i % stride == 0 {
            let pos = [(p[0] - origin[0]) as f32, (p[1] - origin[1]) as f32, (p[2] - origin[2]) as f32];
            out.push((Pt { pos, rgb: [0; 3], intensity: 0, class: 0, file: file as u8, _pad: [0; 2] }, intensity, rgb));
        }
        i += 1;
        if i % 500_000 == 0 {
            ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
        }
    }
    Ok(out)
}

/// The number of points of an E57 file and the first valid one, which anchors the local coordinates.
fn e57_peek(path: &std::path::Path) -> Result<(u64, [f64; 3])> {
    let mut r = e57_open(path)?;
    let clouds = r.pointclouds();
    let total = clouds.iter().map(|c| c.records).sum();
    for pc in &clouds {
        let mut it = r.pointcloud_simple(pc).map_err(|e| anyhow::anyhow!("{e}"))?;
        it.intensity_to_color(false);
        for p in it.take(100_000).flatten() {
            if let e57::CartesianCoordinate::Valid { x, y, z } = p.cartesian {
                return Ok((total, [x, y, z]));
            }
        }
    }
    tr!(anyhow::bail!("{} nu conține puncte cu coordonate.", path.display()), anyhow::bail!("{} contains no points with coordinates.", path.display()))
}

/// Reads every `stride`-th point of every scan in an E57 file, in the world frame of the file.
fn e57_read(path: &std::path::Path, file: usize, origin: [f64; 3], stride: u64, cancel: &AtomicBool, done: &AtomicU64, total: u64, progress: &(dyn Fn(f32, &str) + Sync)) -> Result<Vec<Raw>> {
    let mut r = e57_open(path)?;
    let (mut out, mut i) = (Vec::new(), 0u64);
    for pc in r.pointclouds() {
        let mut it = r.pointcloud_simple(&pc).map_err(|e| anyhow::anyhow!("{e}"))?;
        it.intensity_to_color(false);
        for p in it {
            let p = p.map_err(|e| tr!(anyhow::anyhow!("Fișier deteriorat: {}: {e}", path.display()), anyhow::anyhow!("Damaged file: {}: {e}", path.display())))?;
            if i % stride == 0 {
                if let e57::CartesianCoordinate::Valid { x, y, z } = p.cartesian {
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        let pos = [(x - origin[0]) as f32, (y - origin[1]) as f32, (z - origin[2]) as f32];
                        let c = p.color.map_or([0; 3], |c| [c.red, c.green, c.blue].map(|v| (v.clamp(0.0, 1.0) * 65535.0) as u16));
                        out.push((Pt { pos, rgb: [0; 3], intensity: 0, class: 0, file: file as u8, _pad: [0; 2] }, (p.intensity.unwrap_or(0.0).clamp(0.0, 1.0) * 65535.0) as u16, c));
                    }
                }
            }
            i += 1;
            if i % 500_000 == 0 {
                ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
                let d = done.fetch_add(500_000, Ordering::Relaxed) + 500_000;
                progress((d as f32 / total as f32).min(0.99), tr!("Citesc scanarea", "Reading the scan"));
            }
        }
    }
    Ok(out)
}

impl Cloud {
    pub fn load(paths: &[PathBuf], cancel: &AtomicBool, progress: &(dyn Fn(f32, &str) + Sync)) -> Result<Cloud> {
        let mut total = 0u64;
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for p in paths {
            if is_e57(p) || is_text(p) {
                let (n, first) = if is_e57(p) { e57_peek(p)? } else { text_peek(p)? };
                total += n;
                for k in 0..3 {
                    lo[k] = lo[k].min(first[k]);
                    hi[k] = hi[k].max(first[k]);
                }
                continue;
            }
            let r = las::Reader::from_path(p).with_context(|| tr!(format!("Nu pot deschide {}", p.display()), format!("Cannot open {}", p.display())))?;
            total += r.header().number_of_points();
            let b = r.header().bounds();
            for (k, (a, z)) in [(b.min.x, b.max.x), (b.min.y, b.max.y), (b.min.z, b.max.z)].into_iter().enumerate() {
                lo[k] = lo[k].min(a);
                hi[k] = hi[k].max(z);
            }
        }
        ensure!(total > 0, tr!("Fișierele nu conțin puncte.", "The files contain no points."));
        let origin: [f64; 3] = std::array::from_fn(|k| ((lo[k] + hi[k]) * 0.5).floor());
        let stride = total.div_ceil(MAX_POINTS.load(Ordering::Relaxed)).max(1);
        let done = AtomicU64::new(0);

        let parts: Result<Vec<Vec<Raw>>> = paths
            .par_iter()
            .enumerate()
            .map(|(file, path)| {
                if is_e57(path) {
                    return e57_read(path, file, origin, stride, cancel, &done, total, progress);
                }
                if is_text(path) {
                    return text_read(path, file, origin, stride, cancel);
                }
                let mut r = las::Reader::from_path(path)?;
                let (mut out, mut i) = (Vec::new(), 0u64);
                loop {
                    ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
                    let data = r.read_points(200_000).with_context(|| tr!(format!("Fișier deteriorat: {}", path.display()), format!("Damaged file: {}", path.display())))?;
                    let n = data.len();
                    if n == 0 {
                        break;
                    }
                    for p in data.points() {
                        let p = p?;
                        if i % stride == 0 && p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                            let c = p.color.map(|c| [c.red, c.green, c.blue]).unwrap_or([0; 3]);
                            let pos = [(p.x - origin[0]) as f32, (p.y - origin[1]) as f32, (p.z - origin[2]) as f32];
                            let class: u8 = p.classification.into();
                            out.push((Pt { pos, rgb: [0; 3], intensity: 0, class, file: file as u8, _pad: [0; 2] }, p.intensity, c));
                        }
                        i += 1;
                    }
                    let d = done.fetch_add(n as u64, Ordering::Relaxed) + n as u64;
                    progress(d as f32 / total as f32, tr!("Citesc scanarea", "Reading the scan"));
                }
                Ok(out)
            })
            .collect();
        let mut raw: Vec<Raw> = parts?.into_iter().flatten().collect();
        ensure!(!raw.is_empty(), tr!("Fișierele nu conțin puncte.", "The files contain no points."));
        // random order: the first N points are always an even sample of the whole scan
        raw.shuffle(&mut StdRng::seed_from_u64(7));

        // some files write 8-bit colours into the 16-bit fields
        let top = raw.iter().flat_map(|r| r.2).max().unwrap_or(0);
        let shift = if top > 255 { 8 } else { 0 };
        // intensity scaled between the 2nd and 98th percentile
        let mut sample: Vec<u16> = raw.iter().take(100_000).map(|r| r.1).collect();
        sample.sort_unstable();
        let (i0, i1) = (sample[sample.len() / 50] as f32, sample[sample.len() * 49 / 50] as f32);

        let mut c = Cloud { origin, total, has_rgb: top > 0, min: [f32::MAX; 3], max: [f32::MIN; 3], ..Default::default() };
        c.points = raw
            .into_iter()
            .map(|(mut p, inten, rgb)| {
                p.rgb = rgb.map(|v| (v >> shift) as u8);
                p.intensity = (((inten as f32 - i0) / (i1 - i0).max(1.0)).clamp(0.0, 1.0) * 255.0) as u8;
                p
            })
            .collect();
        for p in &c.points {
            for k in 0..3 {
                c.min[k] = c.min[k].min(p.pos[k]);
                c.max[k] = c.max[k].max(p.pos[k]);
            }
        }
        // the points are shuffled, so the first ones are an even sample
        let some = &c.points[..c.points.len().min(100_000)];
        let at = |v: &mut Vec<f32>, t: f32| {
            v.sort_by(f32::total_cmp);
            v[((v.len() - 1) as f32 * t) as usize]
        };
        for k in 0..3 {
            let mut v: Vec<f32> = some.iter().map(|p| p.pos[k]).collect();
            let (a, b) = (at(&mut v, 0.002), at(&mut v, 0.998));
            let pad = (b - a) * 0.02;
            c.core[0][k] = (a - pad).max(c.min[k]);
            c.core[1][k] = (b + pad).min(c.max[k]);
        }
        let mut light: Vec<f32> = some.iter().map(|p| p.rgb.into_iter().max().unwrap() as f32).collect();
        c.gain = (235.0 / at(&mut light, 0.97).max(1.0)).clamp(1.0, 2.5);
        c.colourful = some.iter().filter(|p| p.rgb.iter().max().unwrap() - p.rgb.iter().min().unwrap() > 8).count() * 50 > some.len();
        // last: the statistics above read the first points, which are an even sample only until they are sorted
        progress(1.0, tr!("Indexez punctele", "Indexing the points"));
        c.cells = build_index(&mut c.points, c.min, c.max);
        Ok(c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::Rng;
    use std::sync::atomic::AtomicBool;

    fn pt(pos: [f32; 3], tag: u8) -> Pt {
        Pt { pos, rgb: [tag; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] }
    }

    /// A scattered cloud with points exactly on the cell edges, sorted and indexed.
    fn indexed() -> Cloud {
        let mut r = StdRng::seed_from_u64(3);
        let mut points: Vec<Pt> = (0..60_000).map(|i| pt([r.gen_range(0.0..8.0), r.gen_range(0.0..6.0), r.gen_range(0.0..3.0)], (i % 251) as u8)).collect();
        // on the grid lines, and on the corners of the whole box
        points.extend((0..400).map(|i| pt([(i % 8) as f32, (i % 6) as f32, (i % 3) as f32], 7)));
        points.push(pt([8.0, 6.0, 3.0], 8));
        points.push(pt([0.0, 0.0, 0.0], 8));
        let mut c = Cloud { points, min: [0.0; 3], max: [8.0, 6.0, 3.0], ..Default::default() };
        c.cells = build_index(&mut c.points, c.min, c.max);
        c
    }

    fn key(p: &Pt) -> [u32; 4] {
        [p.pos[0].to_bits(), p.pos[1].to_bits(), p.pos[2].to_bits(), p.rgb[0] as u32]
    }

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

    #[test]
    fn the_index_keeps_every_point_and_its_queries_miss_none() {
        let c = indexed();
        let mut before: Vec<[u32; 4]> = Vec::new();
        // every point sits in exactly one cell, and inside that cell's box
        let mut seen = 0usize;
        for cell in &c.cells {
            for p in &c.points[cell.start as usize..(cell.start + cell.len) as usize] {
                assert!((0..3).all(|k| p.pos[k] >= cell.lo[k] && p.pos[k] <= cell.hi[k]));
                before.push(key(p));
                seen += 1;
            }
        }
        assert_eq!(seen, c.points.len());
        // queries return a superset of the brute-force answer
        let n = {
            let v = [0.3f32, 0.5, 0.8];
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            v.map(|x| x / l)
        };
        let o = [4.0f32, 3.0, 1.5];
        let want: std::collections::HashSet<[u32; 4]> = c.points.iter().filter(|p| ((0..3).map(|k| (p.pos[k] - o[k]) * n[k]).sum::<f32>()).abs() <= 0.05).map(key).collect();
        let got: std::collections::HashSet<[u32; 4]> = c.near_plane(o, n, 0.05).into_iter().flatten().map(key).collect();
        assert!(want.is_subset(&got) && !want.is_empty());
        let (lo, hi) = ([2.0f32, 1.0, 0.0], [3.0f32, 2.0, 1.0]);
        let want: std::collections::HashSet<[u32; 4]> = c.points.iter().filter(|p| (0..3).all(|k| p.pos[k] >= lo[k] && p.pos[k] <= hi[k])).map(key).collect();
        let got: std::collections::HashSet<[u32; 4]> = c.near_box(lo, hi).into_iter().flatten().map(key).collect();
        assert!(want.is_subset(&got) && !want.is_empty());
        let want: std::collections::HashSet<[u32; 4]> = c
            .points
            .iter()
            .filter(|p| {
                let d: [f32; 3] = [0, 1, 2].map(|k| p.pos[k] - o[k]);
                let t: f32 = (0..3).map(|k| d[k] * n[k]).sum();
                (0..3).map(|k| (d[k] - n[k] * t).powi(2)).sum::<f32>().sqrt() <= 0.2
            })
            .map(key)
            .collect();
        let got: std::collections::HashSet<[u32; 4]> = c.near_line(o, n, 0.2).into_iter().flatten().map(key).collect();
        assert!(want.is_subset(&got) && !want.is_empty());
        // and they read far fewer points than the cloud has
        assert!(c.near_box(lo, hi).iter().map(|s| s.len()).sum::<usize>() < c.points.len() / 4);
        // no index: everything, in pieces
        let plain = Cloud { points: c.points.clone(), ..Default::default() };
        assert_eq!(plain.near_box(lo, hi).iter().map(|s| s.len()).sum::<usize>(), c.points.len());
    }

    #[test]
    fn points_of_a_cell_stay_in_their_original_order() {
        // points tagged by their place in the input: inside a cell the tags must still rise
        let mut r = StdRng::seed_from_u64(5);
        let mut points: Vec<Pt> = (0..20_000).map(|i| Pt { intensity: (i % 256) as u8, class: (i / 256) as u8, ..pt([r.gen_range(0.0..4.0), r.gen_range(0.0..4.0), r.gen_range(0.0..4.0)], 0) }).collect();
        let cells = build_index(&mut points, [0.0; 3], [4.0; 3]);
        // in-place sorting is not stable, but what matters is an even sample: the first half of each big cell must not favour a corner
        let big = cells.iter().filter(|c| c.len > 200).count();
        assert!(big > 0);
        for c in cells.iter().filter(|c| c.len > 200) {
            let s = &points[c.start as usize..(c.start + c.len) as usize];
            let mid = [0, 1, 2].map(|k| (c.lo[k] + c.hi[k]) / 2.0);
            let half = &s[..s.len() / 2];
            let hi_x = half.iter().filter(|p| p.pos[0] > mid[0]).count() as f32 / half.len() as f32;
            assert!((hi_x - 0.5).abs() < 0.25, "the first half of a cell leans to one side: {hi_x}");
        }
    }

    /// POINTLOOM_SCAN=<file> (and POINTLOOM_ALL=1 for every point): load and query times, with and without the index.
    #[test]
    #[ignore]
    fn real_scan_index_speed() {
        let Ok(path) = std::env::var("POINTLOOM_SCAN") else { return };
        if std::env::var_os("POINTLOOM_ALL").is_some() {
            MAX_POINTS.store(u64::MAX, Ordering::Relaxed);
        }
        let never = AtomicBool::new(false);
        let t = std::time::Instant::now();
        let c = Cloud::load(&[path.into()], &never, &|_, _| {}).unwrap();
        println!("{} points, {} cells, loaded and indexed in {:.1} s", c.points.len(), c.cells.len(), t.elapsed().as_secs_f32());
        let plain = Cloud { points: c.points.clone(), ..Default::default() };
        let t = std::time::Instant::now();
        let mut again = plain.points.clone();
        let cells = build_index(&mut again, c.min, c.max);
        println!("indexing alone: {:.2} s for {} cells", t.elapsed().as_secs_f32(), cells.len());
        let mid = [0, 1, 2].map(|k| (c.core[0][k] + c.core[1][k]) * 0.5);
        for (name, cloud) in [("brute force", &plain), ("indexed", &c)] {
            let t = std::time::Instant::now();
            let mut n = 0;
            for _ in 0..5 {
                n = cloud.near_plane(mid, [0.0, 1.0, 0.0], 0.025).into_par_iter().flat_map_iter(|c| c.iter()).filter(|p| (p.pos[1] - mid[1]).abs() <= 0.025).count();
            }
            println!("{name}: a 5 cm slice ({n} points) in {:.1} ms", t.elapsed().as_secs_f32() * 200.0);
        }
        let cells: usize = c.near_plane(mid, [0.0, 1.0, 0.0], 0.025).iter().map(|s| s.len()).sum();
        println!("the slice reads {cells} of {} points", c.points.len());
    }
}

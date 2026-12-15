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
}

/// (point, 16-bit intensity, 16-bit colour)
type Raw = (Pt, u16, [u16; 3]);

fn is_e57(p: &std::path::Path) -> bool {
    p.extension().is_some_and(|e| e.eq_ignore_ascii_case("e57"))
}

fn e57_open(path: &std::path::Path) -> Result<e57::E57Reader<std::io::BufReader<std::fs::File>>> {
    e57::E57Reader::from_file(path).map_err(|e| tr!(anyhow::anyhow!("Nu pot deschide {}: {e}", path.display()), anyhow::anyhow!("Cannot open {}: {e}", path.display())))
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
            if is_e57(p) {
                let (n, first) = e57_peek(p)?;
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
        Ok(c)
    }
}

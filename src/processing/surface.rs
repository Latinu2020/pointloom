//! Surface from points: even thinning, oriented normals, a signed distance field on a sparse grid (IMLS) and
//! its zero surface (surface nets). Faces appear only where there are points, and they never overlap.
use super::mesh::{dot, sub};
use super::{Cloud, Mesh, Pt};
use anyhow::{ensure, Result};
use nalgebra::{Matrix3, Point3, SymmetricEigen, Unit, Vector3};
use rayon::prelude::*;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Quality {
    Fast,
    Normal,
    Fine,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Surface {
    /// follows the points; open where the scanner saw nothing
    Open,
    /// closed solid (Poisson), for volumes and 3D printing
    Closed,
}

#[derive(Clone, Debug)]
pub struct Params {
    pub quality: Quality,
    pub surface: Surface,
    /// distance between points in metres; 0 = chosen from the quality
    pub cell: f32,
    pub smooth: usize,
    /// holes with at most this many edges are closed
    pub fill: usize,
}

impl Default for Params {
    fn default() -> Self {
        Self { quality: Quality::Normal, surface: Surface::Open, cell: 0.0, smooth: 3, fill: 40 }
    }
}

// ---------------------------------------------------------------- grid keys
#[derive(Default)]
struct Mix(u64);
impl Hasher for Mix {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, _: &[u8]) {
        unreachable!("u64 keys only")
    }
    fn write_u64(&mut self, k: u64) {
        let x = (k ^ (k >> 31)).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.0 = x ^ (x >> 29);
    }
}
type Map<V> = HashMap<u64, V, BuildHasherDefault<Mix>>;
type Set = HashSet<u64, BuildHasherDefault<Mix>>;

const BIAS: i32 = 1 << 20;
fn key(c: [i32; 3]) -> u64 {
    c.iter().fold(0, |k, &v| (k << 21) | ((v + BIAS) as u64 & 0x1F_FFFF))
}
fn unkey(k: u64) -> [i32; 3] {
    [42, 21, 0].map(|s| ((k >> s) & 0x1F_FFFF) as i32 - BIAS)
}
fn cell_of(p: [f32; 3], s: f32) -> [i32; 3] {
    p.map(|v| (v / s).floor() as i32)
}
fn around(c: [i32; 3]) -> impl Iterator<Item = [i32; 3]> {
    (0..27).map(move |i| [c[0] + i % 3 - 1, c[1] + i / 3 % 3 - 1, c[2] + i / 9 - 1])
}

/// Points grouped by grid cell.
pub(super) struct Index {
    size: f32,
    order: Vec<u32>,
    cells: Map<(u32, u32)>,
}

impl Index {
    pub(super) fn new(pts: &[Node], size: f32) -> Self {
        let mut keyed: Vec<(u64, u32)> = pts.par_iter().enumerate().map(|(i, p)| (key(cell_of(p.pos, size)), i as u32)).collect();
        keyed.par_sort_unstable();
        let mut cells: Map<(u32, u32)> = Map::default();
        for (i, (k, _)) in keyed.iter().enumerate() {
            cells.entry(*k).or_insert((i as u32, 0)).1 = i as u32 + 1;
        }
        Self { size, order: keyed.into_iter().map(|k| k.1).collect(), cells }
    }
    fn cell(&self, c: [i32; 3]) -> &[u32] {
        self.cells.get(&key(c)).map_or(&[], |&(a, b)| &self.order[a as usize..b as usize])
    }
    pub(super) fn near(&self, p: [f32; 3]) -> impl Iterator<Item = u32> + '_ {
        around(cell_of(p, self.size)).flat_map(|c| self.cell(c).iter().copied())
    }
}

// ---------------------------------------------------------------- points
#[derive(Clone, Copy)]
pub(super) struct Node {
    pub(super) pos: [f32; 3],
    pub(super) rgb: [u8; 3],
    pub(super) n: [f32; 3],
}

pub(super) fn dist2(a: [f32; 3], b: [f32; 3]) -> f32 {
    let d = sub(a, b);
    dot(d, d)
}

/// One averaged point per grid cell.
fn thin(pts: &[Pt], s: f32) -> Vec<Node> {
    let mut m: Map<([f32; 3], [u32; 3], u32)> = Map::default();
    for p in pts {
        let c = cell_of(p.pos, s);
        // sums relative to the cell corner keep the f32 precise
        let e = m.entry(key(c)).or_default();
        for k in 0..3 {
            e.0[k] += p.pos[k] - c[k] as f32 * s;
            e.1[k] += p.rgb[k] as u32;
        }
        e.2 += 1;
    }
    m.into_iter()
        .map(|(k, (sum, rgb, n))| {
            let c = unkey(k);
            Node { pos: std::array::from_fn(|k| c[k] as f32 * s + sum[k] / n as f32), rgb: rgb.map(|v| (v / n) as u8), n: [0.0; 3] }
        })
        .collect()
}

/// The thinned cloud and its spacing: as fine as the quality asks, but never finer than the scan can carry.
fn sample(cloud: &Cloud, p: &Params) -> (Vec<Node>, f32) {
    let extent = (0..3).map(|k| cloud.max[k] - cloud.min[k]).fold(0.0, f32::max).max(0.01);
    let target = match p.quality {
        Quality::Fast => 120_000.0,
        Quality::Normal => 400_000.0,
        Quality::Fine => 1_200_000.0,
    };
    let floor = extent / 100_000.0;
    let mut s = if p.cell > 0.0 {
        p.cell.max(floor)
    } else {
        // the number of cells on a surface grows with 1 / s²
        let coarse = extent / 128.0;
        let cells: Set = cloud.points.iter().map(|q| key(cell_of(q.pos, coarse))).collect();
        (coarse * (cells.len() as f32 / target).sqrt()).max(floor)
    };
    let mut out = thin(&cloud.points, s);
    if p.cell <= 0.0 {
        for _ in 0..4 {
            let filled = cloud.points.len() as f32 / out.len().max(1) as f32;
            if filled >= 3.0 {
                break;
            }
            s *= (3.5 / filled).sqrt();
            out = thin(&cloud.points, s);
        }
    }
    (out, s)
}

/// Removes isolated points and gives every other one a normal.
fn normals(pts: Vec<Node>, s: f32) -> Vec<Node> {
    let r = s * 3.0;
    let ix = Index::new(&pts, r);
    pts.par_iter()
        .filter_map(|p| {
            let near: Vec<[f32; 3]> = ix.near(p.pos).map(|j| pts[j as usize].pos).filter(|q| dist2(*q, p.pos) <= r * r).collect();
            if near.len() < 6 {
                return None;
            }
            let mean: [f32; 3] = std::array::from_fn(|k| near.iter().map(|q| q[k] - p.pos[k]).sum::<f32>() / near.len() as f32);
            let mut m = Matrix3::<f64>::zeros();
            for q in &near {
                let d = Vector3::from_fn(|k, _| (q[k] - p.pos[k] - mean[k]) as f64);
                m += d * d.transpose();
            }
            let e = SymmetricEigen::new(m);
            let v = e.eigenvectors.column(e.eigenvalues.imin());
            Some(Node { n: [v[0] as f32, v[1] as f32, v[2] as f32], ..*p })
        })
        .collect()
}

/// Makes neighbouring normals agree: walks from the flattest pair to the next (minimum spanning tree), starting
/// at the highest point of each separate part, where the normal points up.
fn orient(pts: &mut [Node], s: f32) {
    let r = s * 2.2;
    let ix = Index::new(pts, r);
    let all: &[Node] = pts;
    let near: Vec<Vec<u32>> = (0..all.len())
        .into_par_iter()
        .map(|i| ix.near(all[i].pos).filter(|&j| j as usize != i && dist2(all[j as usize].pos, all[i].pos) <= r * r).collect())
        .collect();
    let mut top: Vec<u32> = (0..pts.len() as u32).collect();
    top.sort_by(|a, b| pts[*b as usize].pos[2].total_cmp(&pts[*a as usize].pos[2]));
    let mut seen = vec![false; pts.len()];
    let mut heap = BinaryHeap::new();
    for t in top {
        if seen[t as usize] {
            continue;
        }
        if pts[t as usize].n[2] < 0.0 {
            pts[t as usize].n = pts[t as usize].n.map(|c| -c);
        }
        heap.push(Reverse((0u32, t, t)));
        while let Some(Reverse((_, i, from))) = heap.pop() {
            let i = i as usize;
            if std::mem::replace(&mut seen[i], true) {
                continue;
            }
            if dot(pts[i].n, pts[from as usize].n) < 0.0 {
                pts[i].n = pts[i].n.map(|c| -c);
            }
            for &j in &near[i] {
                if !seen[j as usize] {
                    let w = ((1.0 - dot(pts[i].n, pts[j as usize].n).abs()) * 1e6) as u32;
                    heap.push(Reverse((w, j, i as u32)));
                }
            }
        }
    }
}

// ---------------------------------------------------------------- surface nets on a sparse grid
const B: usize = 8; // cells per brick side
const N: usize = B + 1; // nodes per brick side (the last row repeats the neighbour's first)

struct Brick {
    /// (cell, vertex)
    verts: Vec<(u64, [f32; 3])>,
    /// (node, axis, is the node inside)
    edges: Vec<([i32; 3], u8, bool)>,
}

fn brick(b: [i32; 3], pts: &[Node], ix: &Index, h: f32) -> Brick {
    let (reach, valid, sigma2) = (2.6 * h, 1.8 * h, (1.1 * h) * (1.1 * h));
    let at = |x: usize, y: usize, z: usize| (x * N + y) * N + z;
    let base: [i32; 3] = b.map(|v| v * B as i32);
    let mut w = [0.0f32; N * N * N];
    let mut d = [0.0f32; N * N * N];
    let mut close = [f32::MAX; N * N * N];
    for c in around(b) {
        for &i in ix.cell(c) {
            let p = &pts[i as usize];
            let g: [f32; 3] = std::array::from_fn(|k| p.pos[k] / h - base[k] as f32);
            let rc = reach / h;
            if (0..3).any(|k| g[k] + rc < 0.0 || g[k] - rc > B as f32) {
                continue;
            }
            let lo = g.map(|v| (v - rc).ceil().max(0.0) as usize);
            let hi = g.map(|v| ((v + rc).floor() as usize).min(B));
            for x in lo[0]..=hi[0] {
                for y in lo[1]..=hi[1] {
                    for z in lo[2]..=hi[2] {
                        let o = [(x as f32 - g[0]) * h, (y as f32 - g[1]) * h, (z as f32 - g[2]) * h];
                        let r2 = dot(o, o);
                        if r2 > reach * reach {
                            continue;
                        }
                        let k = at(x, y, z);
                        let e = (-r2 / sigma2).exp();
                        w[k] += e;
                        d[k] += e * dot(o, p.n);
                        close[k] = close[k].min(r2);
                    }
                }
            }
        }
    }
    for k in 0..d.len() {
        d[k] = if close[k] <= valid * valid && w[k] > 0.0 { d[k] / w[k] } else { f32::NAN };
    }
    let mut out = Brick { verts: Vec::new(), edges: Vec::new() };
    for x in 0..B {
        for y in 0..B {
            for z in 0..B {
                let v: [f32; 8] = std::array::from_fn(|i| d[at(x + (i & 1), y + (i >> 1 & 1), z + (i >> 2))]);
                let node = [base[0] + x as i32, base[1] + y as i32, base[2] + z as i32];
                for (axis, j) in [1, 2, 4].into_iter().enumerate() {
                    if !v[0].is_nan() && !v[j].is_nan() && (v[0] < 0.0) != (v[j] < 0.0) {
                        out.edges.push((node, axis as u8, v[0] < 0.0));
                    }
                }
                if v.iter().any(|f| f.is_nan()) {
                    continue;
                }
                // the vertex: mean of the crossings on the 12 edges of the cell
                let (mut sum, mut n) = ([0.0f32; 3], 0.0);
                for i in 0..8 {
                    for (axis, bit) in [1usize, 2, 4].into_iter().enumerate() {
                        if i & bit == 0 && (v[i] < 0.0) != (v[i | bit] < 0.0) {
                            let mut c = [(i & 1) as f32, (i >> 1 & 1) as f32, (i >> 2) as f32];
                            c[axis] = v[i] / (v[i] - v[i | bit]);
                            for k in 0..3 {
                                sum[k] += c[k];
                            }
                            n += 1.0;
                        }
                    }
                }
                if n > 0.0 {
                    out.verts.push((key(node), std::array::from_fn(|k| (node[k] as f32 + sum[k] / n) * h)));
                }
            }
        }
    }
    out
}

fn extract(pts: &[Node], h: f32) -> Mesh {
    let ix = Index::new(pts, h * B as f32);
    let bricks: Set = ix.cells.keys().flat_map(|k| around(unkey(*k)).map(key)).collect();
    let bricks: Vec<u64> = bricks.into_iter().collect();
    let parts: Vec<Brick> = bricks.par_iter().map(|b| brick(unkey(*b), pts, &ix, h)).collect();
    let mut m = Mesh::default();
    let mut id: Map<u32> = Map::default();
    for (k, v) in parts.iter().flat_map(|p| &p.verts) {
        id.insert(*k, m.vertices.len() as u32);
        m.vertices.push(*v);
    }
    let faces: Vec<[[u32; 3]; 2]> = parts
        .par_iter()
        .flat_map_iter(|p| &p.edges)
        .filter_map(|(node, axis, inside)| {
            // the four cells around the edge
            let (u, v) = ((*axis as usize + 1) % 3, (*axis as usize + 2) % 3);
            let get = |du: i32, dv: i32| {
                let mut c = *node;
                c[u] -= du;
                c[v] -= dv;
                id.get(&key(c)).copied()
            };
            let mut q = [get(1, 1)?, get(0, 1)?, get(0, 0)?, get(1, 0)?];
            if !inside {
                q.reverse();
            }
            // split along the shorter diagonal
            let len = |a: u32, b: u32| dist2(m.vertices[a as usize], m.vertices[b as usize]);
            Some(if len(q[0], q[2]) <= len(q[1], q[3]) {
                [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
            } else {
                [[q[1], q[2], q[3]], [q[1], q[3], q[0]]]
            })
        })
        .collect();
    m.faces = faces.into_iter().flatten().collect();
    m
}

// ---------------------------------------------------------------- clean-up
/// Directed edges of all faces.
fn edges(m: &Mesh) -> Set {
    m.faces.iter().flat_map(|f| (0..3).map(|k| (f[k] as u64) << 32 | f[(k + 1) % 3] as u64)).collect()
}
fn flip(e: u64) -> u64 {
    e << 32 | e >> 32
}

/// Drops the loose fragments and the vertices without faces.
fn drop_fragments(m: &mut Mesh, min_faces: usize) {
    fn root(up: &mut [u32], mut i: u32) -> u32 {
        while up[i as usize] != i {
            up[i as usize] = up[up[i as usize] as usize];
            i = up[i as usize];
        }
        i
    }
    let mut up: Vec<u32> = (0..m.vertices.len() as u32).collect();
    for f in &m.faces {
        for j in 1..3 {
            let (a, b) = (root(&mut up, f[0]), root(&mut up, f[j]));
            up[a as usize] = b;
        }
    }
    let mut count = vec![0usize; up.len()];
    for f in &m.faces {
        count[root(&mut up, f[0]) as usize] += 1;
    }
    let limit = min_faces.min(count.iter().copied().max().unwrap_or(0));
    m.faces.retain(|f| count[root(&mut up, f[0]) as usize] >= limit);
    let mut map = vec![u32::MAX; m.vertices.len()];
    let mut kept = Vec::new();
    for f in &mut m.faces {
        for i in f {
            if map[*i as usize] == u32::MAX {
                map[*i as usize] = kept.len() as u32;
                kept.push(m.vertices[*i as usize]);
            }
            *i = map[*i as usize];
        }
    }
    m.vertices = kept;
}

/// Closes the small holes with a fan around their middle.
fn fill_holes(m: &mut Mesh, max: usize) {
    let edges = edges(m);
    // open edges, walked the other way round; a vertex with two of them is ambiguous and left alone
    let mut next: Map<u32> = Map::default();
    let mut twice: Set = Set::default();
    for e in &edges {
        let (a, b) = (e >> 32, e & 0xFFFF_FFFF);
        if !edges.contains(&flip(*e)) && next.insert(b, a as u32).is_some() {
            twice.insert(b);
        }
    }
    let mut starts: Vec<u64> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut done: Set = Set::default();
    for s in starts {
        let (mut ring, mut v) = (Vec::new(), s);
        let closed = loop {
            if v == s && ring.len() >= 3 {
                break true;
            }
            if twice.contains(&v) || ring.len() >= max || !done.insert(v) {
                break false;
            }
            ring.push(v as u32);
            match next.get(&v) {
                Some(n) => v = *n as u64,
                None => break false,
            }
        };
        if !closed {
            continue;
        }
        let mid: [f32; 3] = std::array::from_fn(|k| ring.iter().map(|&i| m.vertices[i as usize][k]).sum::<f32>() / ring.len() as f32);
        let c = m.vertices.len() as u32;
        m.vertices.push(mid);
        for i in 0..ring.len() {
            m.faces.push([ring[i], ring[(i + 1) % ring.len()], c]);
        }
    }
}

/// Taubin smoothing: removes the scanner noise without shrinking the model. The open borders stay in place.
fn smooth(m: &mut Mesh, rounds: usize) {
    let edges = edges(m);
    let mut near: Vec<Vec<u32>> = vec![Vec::new(); m.vertices.len()];
    let mut fixed = vec![false; m.vertices.len()];
    for e in &edges {
        let (a, b) = ((e >> 32) as usize, (e & 0xFFFF_FFFF) as usize);
        near[a].push(b as u32);
        if !edges.contains(&flip(*e)) {
            near[b].push(a as u32);
            (fixed[a], fixed[b]) = (true, true);
        }
    }
    for f in std::iter::repeat([0.5f32, -0.53]).take(rounds).flatten() {
        let old = std::mem::take(&mut m.vertices);
        m.vertices = old
            .par_iter()
            .enumerate()
            .map(|(i, v)| {
                if fixed[i] || near[i].is_empty() {
                    return *v;
                }
                std::array::from_fn(|k| {
                    let mean = near[i].iter().map(|&j| old[j as usize][k]).sum::<f32>() / near[i].len() as f32;
                    v[k] + (mean - v[k]) * f
                })
            })
            .collect();
    }
}

// ---------------------------------------------------------------- the whole chain
/// The mesh and the point spacing that was used (metres).
/// The thinned cloud with a normal on every point (not oriented), and its spacing.
pub(super) fn prepared(cloud: &Cloud, quality: Quality) -> (Vec<Node>, f32) {
    let (pts, s) = sample(cloud, &Params { quality, cell: 0.0, ..Params::default() });
    (normals(pts, s), s)
}

pub fn reconstruct(cloud: &Cloud, p: &Params, cancel: &AtomicBool, progress: &dyn Fn(f32, &str)) -> Result<(Mesh, f32)> {
    let step = |f: f32, msg: &str| -> Result<()> {
        ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
        progress(f, msg);
        Ok(())
    };
    step(0.05, tr!("Uniformizez punctele", "Evening out the points"))?;
    let (pts, s) = sample(cloud, p);
    step(0.20, tr!("Calculez orientarea suprafeței", "Computing the surface orientation"))?;
    let mut pts = normals(pts, s);
    ensure!(pts.len() >= 50, tr!("Prea puține puncte pentru o suprafață. Mărește distanța dintre puncte.", "Too few points for a surface. Increase the point spacing."));
    step(0.35, tr!("Aliniez normalele", "Aligning the normals"))?;
    orient(&mut pts, s);
    step(0.55, tr!("Extrag suprafața", "Extracting the surface"))?;
    let mut m = match p.surface {
        Surface::Open => extract(&pts, s),
        Surface::Closed => {
            let every = pts.len().div_ceil(250_000);
            let pos: Vec<_> = pts.iter().step_by(every).map(|n| Point3::from(n.pos.map(f64::from))).collect();
            let nrm: Vec<_> = pts.iter().step_by(every).map(|n| Unit::new_normalize(Vector3::from(n.n.map(f64::from)))).collect();
            let res = match p.quality {
                Quality::Fast => 72,
                Quality::Normal => 128,
                Quality::Fine => 160,
            };
            let r = super::poisson::poisson_mesh(&pos, &nrm, res, cancel, &mut |_, _| {})?;
            Mesh {
                vertices: r.vertices.iter().map(|v| [v.x as f32, v.y as f32, v.z as f32]).collect(),
                faces: r.faces.iter().map(|f| f.map(|i| i as u32)).collect(),
                ..Default::default()
            }
        }
    };
    step(0.80, tr!("Curăț și netezesc", "Cleaning and smoothing"))?;
    drop_fragments(&mut m, 300);
    if p.surface == Surface::Open {
        fill_holes(&mut m, p.fill);
    }
    smooth(&mut m, p.smooth);
    step(0.92, tr!("Colorez suprafața", "Colouring the surface"))?;
    if cloud.has_rgb {
        let ix = Index::new(&pts, s * 2.0);
        m.colors = m
            .vertices
            .par_iter()
            .map(|v| {
                let best = ix.near(*v).min_by(|a, b| dist2(pts[*a as usize].pos, *v).total_cmp(&dist2(pts[*b as usize].pos, *v)));
                best.map_or([170; 3], |i| pts[i as usize].rgb)
            })
            .collect();
    }
    m.compute_normals();
    m.origin = cloud.origin;
    ensure!(!m.faces.is_empty(), tr!("Nu s-a putut construi nicio suprafață din aceste puncte.", "No surface could be built from these points."));
    Ok((m, s))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sphere of radius 2 far from the origin, with a hole at the bottom as a scanner would leave.
    fn sphere() -> Cloud {
        let mut c = Cloud { origin: [500_000.0, 5_500_000.0, 100.0], min: [-2.0; 3], max: [2.0; 3], has_rgb: true, ..Default::default() };
        for i in 0..200_000 {
            let z = 1.0 - 2.0 * (i as f32 + 0.5) / 200_000.0;
            let (r, a) = ((1.0 - z * z).sqrt(), (i as f64 * 2.399_963_229_728_653 % std::f64::consts::TAU) as f32);
            if z > -0.7 {
                c.points.push(Pt { pos: [a.cos() * r * 2.0, a.sin() * r * 2.0, z * 2.0], rgb: [200, 100, 50], intensity: 0, class: 0, file: 0, _pad: [0; 2] });
            }
        }
        c
    }

    #[test]
    fn the_surface_is_clean_and_lies_on_the_points() {
        let (m, s) = reconstruct(&sphere(), &Params::default(), &AtomicBool::new(false), &|_, _| {}).unwrap();
        assert!(m.faces.len() > 5_000, "{} faces", m.faces.len());
        for v in &m.vertices {
            let r = dot(*v, *v).sqrt();
            assert!((r - 2.0).abs() < s * 0.5, "vertex {r} off the sphere, spacing {s}");
            assert!(v[2] > -1.4 - s * 3.0, "no faces over the part without points");
        }
        // every edge belongs to one or two faces: no overlapping sheets
        let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
        for f in &m.faces {
            for k in 0..3 {
                let (a, b) = (f[k], f[(k + 1) % 3]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
                assert!(dist2(m.vertices[a as usize], m.vertices[b as usize]).sqrt() < s * 5.0, "long edge");
            }
        }
        assert!(uses.values().all(|n| *n <= 2));
        // outward faces, the colour of the scan and the position in the world
        let inward = m.faces.iter().filter(|f| dot(m.face_normal(f), m.vertices[f[0] as usize]) <= 0.0).count();
        assert!(inward * 1000 < m.faces.len(), "{inward} of {} faces look inward", m.faces.len());
        assert_eq!(m.colors[0], [200, 100, 50]);
        assert!((m.world(m.vertices[0])[1] - 5_500_000.0).abs() < 3.0);
    }

    #[test]
    fn the_closed_surface_covers_the_hole() {
        let p = Params { surface: Surface::Closed, quality: Quality::Fast, ..Default::default() };
        let (m, _) = reconstruct(&sphere(), &p, &AtomicBool::new(false), &|_, _| {}).unwrap();
        let e = edges(&m);
        let open = e.iter().filter(|x| !e.contains(&flip(**x))).count();
        assert!(open * 100 < e.len(), "{open} open edges of {}", e.len());
    }
}

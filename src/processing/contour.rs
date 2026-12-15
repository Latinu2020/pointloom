//! Contours.
//!
//! Plan and elevation: a thin slice of the scan goes onto a grid, the grid is thinned to a line one cell wide and
//! the line is followed to polylines. The line runs along the scanned face (a scan sees only surfaces), not through
//! the middle of a wall.
//!
//! Terrain: the lowest points of each cell make a height grid, objects standing on it (roofs, trees) are cut away,
//! and the contour lines are drawn through the grid with marching squares.
use super::Cloud;
use anyhow::{ensure, Result};
use nalgebra::Vector3;
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};

type V = Vector3<f64>;

/// A plane with two axes in it; the section is drawn in these axes. All in the cloud's local coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Plane {
    pub origin: V,
    pub u: V,
    pub v: V,
    pub n: V,
}

impl Plane {
    /// A horizontal cut at the local height `z`.
    pub fn plan(z: f64) -> Self {
        Plane { origin: V::new(0.0, 0.0, z), u: V::x(), v: V::y(), n: V::z() }
    }
    /// A vertical cut whose normal points `angle` degrees from the x axis, `d` metres from the origin along it.
    pub fn facade(angle: f64, d: f64) -> Self {
        let a = angle.to_radians();
        let n = V::new(a.cos(), a.sin(), 0.0);
        Plane { origin: n * d, u: V::new(-a.sin(), a.cos(), 0.0), v: V::z(), n }
    }
    pub fn to_local(&self, p: [f32; 2]) -> V {
        self.origin + self.u * p[0] as f64 + self.v * p[1] as f64
    }
}

#[derive(Clone, Debug)]
pub struct Line {
    pub pts: Vec<[f32; 2]>,
    pub closed: bool,
    /// terrain: the height in absolute metres
    pub level: f32,
    pub index: bool,
}

/// The points within `half` metres of the plane, in the plane's axes.
pub fn slice(cloud: &Cloud, pl: &Plane, half: f64) -> Vec<[f32; 2]> {
    let f = |v: V| [v.x as f32, v.y as f32, v.z as f32];
    let (o, u, v, n) = (f(pl.origin), f(pl.u), f(pl.v), f(pl.n));
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let half = half as f32;
    cloud
        .near_plane(o, n, half)
        .into_par_iter()
        .flat_map_iter(|c| c.iter())
        .filter_map(|p| {
            let d = [p.pos[0] - o[0], p.pos[1] - o[1], p.pos[2] - o[2]];
            (dot(d, n).abs() <= half).then(|| [dot(d, u), dot(d, v)])
        })
        .collect()
}

// ---------------------------------------------------------------- slice -> lines
fn dilate(g: &[bool], w: usize, h: usize) -> Vec<bool> {
    let mut out = g.to_vec();
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            if g[y * w + x] {
                for k in [y * w + x - 1, y * w + x + 1, (y - 1) * w + x, (y + 1) * w + x, (y - 1) * w + x - 1, (y - 1) * w + x + 1, (y + 1) * w + x - 1, (y + 1) * w + x + 1] {
                    out[k] = true;
                }
            }
        }
    }
    out
}

/// Clears the groups of touching cells with fewer than `min` cells.
fn drop_small(g: &mut [bool], w: usize, h: usize, min: usize) {
    let mut seen = vec![false; g.len()];
    let mut stack = Vec::new();
    for s in 0..g.len() {
        if !g[s] || seen[s] {
            continue;
        }
        let mut group = vec![s];
        seen[s] = true;
        stack.push(s);
        while let Some(i) = stack.pop() {
            for k in around(i, w, h) {
                if g[k] && !seen[k] {
                    seen[k] = true;
                    group.push(k);
                    stack.push(k);
                }
            }
        }
        if group.len() < min {
            group.iter().for_each(|&i| g[i] = false);
        }
    }
}

fn around(i: usize, w: usize, h: usize) -> impl Iterator<Item = usize> {
    let (x, y) = ((i % w) as isize, (i / w) as isize);
    (0..9).filter(|&k| k != 4).filter_map(move |k| {
        let (nx, ny) = (x + k % 3 - 1, y + k / 3 - 1);
        (nx >= 0 && ny >= 0 && (nx as usize) < w && (ny as usize) < h).then(|| ny as usize * w + nx as usize)
    })
}

/// Zhang-Suen: peels the outside of every shape until one cell is left across.
fn thin(g: &mut [bool], w: usize, h: usize) {
    loop {
        let mut changed = false;
        for step in 0..2 {
            let mut del = Vec::new();
            for y in 1..h - 1 {
                for x in 1..w - 1 {
                    if !g[y * w + x] {
                        continue;
                    }
                    let p = |dx: isize, dy: isize| g[((y as isize + dy) as usize) * w + (x as isize + dx) as usize] as u8;
                    // north, then clockwise
                    let n = [p(0, -1), p(1, -1), p(1, 0), p(1, 1), p(0, 1), p(-1, 1), p(-1, 0), p(-1, -1)];
                    let b: u8 = n.iter().sum();
                    if !(2..=6).contains(&b) || (0..8).filter(|&i| n[i] == 0 && n[(i + 1) % 8] == 1).count() != 1 {
                        continue;
                    }
                    let (c1, c2) = if step == 0 { (n[0] * n[2] * n[4], n[2] * n[4] * n[6]) } else { (n[0] * n[2] * n[6], n[0] * n[4] * n[6]) };
                    if c1 == 0 && c2 == 0 {
                        del.push(y * w + x);
                    }
                }
            }
            changed |= !del.is_empty();
            del.into_iter().for_each(|i| g[i] = false);
        }
        if !changed {
            return;
        }
    }
}

/// The thinned cells as paths. A path ends where the line ends or splits.
fn trace(g: &[bool], w: usize, h: usize) -> (Vec<Vec<usize>>, Vec<u8>) {
    let nb = |i: usize| around(i, w, h).filter(|&k| g[k]).collect::<Vec<_>>();
    let deg: Vec<u8> = (0..g.len()).map(|i| if g[i] { nb(i).len() as u8 } else { 0 }).collect();
    let mut used: HashSet<(usize, usize)> = HashSet::new();
    let mut paths = Vec::new();
    let walk = |start: usize, first: usize, used: &mut HashSet<(usize, usize)>| {
        let mut path = vec![start, first];
        used.insert((start, first));
        used.insert((first, start));
        let (mut prev, mut cur) = (start, first);
        while deg[cur] == 2 {
            let Some(next) = nb(cur).into_iter().find(|&k| k != prev && !used.contains(&(cur, k))) else { break };
            used.insert((cur, next));
            used.insert((next, cur));
            path.push(next);
            (prev, cur) = (cur, next);
            if cur == start {
                break;
            }
        }
        path
    };
    for i in (0..g.len()).filter(|&i| g[i] && deg[i] != 2) {
        for k in nb(i) {
            if !used.contains(&(i, k)) {
                paths.push(walk(i, k, &mut used));
            }
        }
    }
    // what is left are closed loops
    for i in (0..g.len()).filter(|&i| g[i] && deg[i] == 2) {
        if let Some(k) = nb(i).into_iter().find(|&k| !used.contains(&(i, k))) {
            paths.push(walk(i, k, &mut used));
        }
    }
    (paths, deg)
}

/// Joins paths that meet at a point where exactly two of them end.
fn join(mut lines: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
    'again: loop {
        let mut ends: HashMap<usize, Vec<usize>> = HashMap::new();
        for (id, l) in lines.iter().enumerate() {
            if l.first() != l.last() {
                ends.entry(l[0]).or_default().push(id);
                ends.entry(*l.last().unwrap()).or_default().push(id);
            }
        }
        for (px, ids) in ends {
            if ids.len() == 2 && ids[0] != ids[1] {
                let (mut a, mut b) = (lines[ids[0]].clone(), lines[ids[1]].clone());
                if a[0] == px {
                    a.reverse();
                }
                if *b.last().unwrap() == px {
                    b.reverse();
                }
                a.extend_from_slice(&b[1..]);
                let (hi, lo) = (ids[0].max(ids[1]), ids[0].min(ids[1]));
                lines.remove(hi);
                lines[lo] = a;
                continue 'again;
            }
        }
        return lines;
    }
}

/// Douglas-Peucker.
fn simplify(p: &[[f32; 2]], eps: f32) -> Vec<[f32; 2]> {
    let mut keep = vec![false; p.len()];
    keep[0] = true;
    *keep.last_mut().unwrap() = true;
    let mut stack = vec![(0, p.len() - 1)];
    while let Some((a, b)) = stack.pop() {
        let (d, mut far) = ([p[b][0] - p[a][0], p[b][1] - p[a][1]], (0.0, a));
        let len = (d[0] * d[0] + d[1] * d[1]).sqrt().max(1e-9);
        for i in a + 1..b {
            let dist = ((p[i][0] - p[a][0]) * d[1] - (p[i][1] - p[a][1]) * d[0]).abs() / len;
            if dist > far.0 {
                far = (dist, i);
            }
        }
        if far.0 > eps {
            keep[far.1] = true;
            stack.push((a, far.1));
            stack.push((far.1, b));
        }
    }
    p.iter().zip(keep).filter(|x| x.1).map(|x| *x.0).collect()
}

fn length(p: &[[f32; 2]]) -> f32 {
    p.windows(2).map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt()).sum()
}

/// The lines of a slice, as drawn through the scanned face. `cell` is the size of the grid (metres).
pub fn outline(pts: &[[f32; 2]], cell: f32) -> Result<Vec<Line>> {
    ensure!(!pts.is_empty(), tr!("Felia nu conține puncte. Schimbă înălțimea sau grosimea.", "The slice contains no points. Change the height or the thickness."));
    let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
    for p in pts {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let pad = 4;
    let (w, h) = (((hi[0] - lo[0]) / cell) as usize + 1 + 2 * pad, ((hi[1] - lo[1]) / cell) as usize + 1 + 2 * pad);
    ensure!(w * h <= 8_000_000, tr!("Celula e prea mică pentru această întindere. Mărește celula.", "The cell is too small for this extent. Enlarge the cell."));
    let mut count = vec![0u8; w * h];
    for p in pts {
        let i = (((p[1] - lo[1]) / cell) as usize + pad) * w + ((p[0] - lo[0]) / cell) as usize + pad;
        count[i] = count[i].saturating_add(1);
    }
    // two points make a cell; a gap of one cell is closed
    let mut g = dilate(&count.iter().map(|&c| c >= 2).collect::<Vec<_>>(), w, h);
    drop_small(&mut g, w, h, (0.5 / cell) as usize + 1);
    thin(&mut g, w, h);
    let (mut paths, deg) = trace(&g, w, h);
    // short branches that end in nothing are the leftovers of the thinning
    let spur = (0.15 / cell) as usize + 2;
    paths.retain(|p| p.len() > spur || (deg[p[0]] != 1 && deg[*p.last().unwrap()] != 1));
    let paths = join(paths);
    let xy = |i: usize| [((i % w) as f32 - pad as f32 + 0.5) * cell + lo[0], ((i / w) as f32 - pad as f32 + 0.5) * cell + lo[1]];
    // the bits inside a corner are shorter than 10 cm
    let lines: Vec<Vec<[f32; 2]>> = paths.into_iter().map(|p| simplify(&p.iter().map(|&i| xy(i)).collect::<Vec<_>>(), cell * 1.5)).filter(|p| length(p) >= 0.1).collect();
    Ok(join_near(lines, cell * 4.0)
        .into_iter()
        .filter(|p| length(p) >= 0.3)
        .map(|pts| Line { closed: pts.len() > 3 && pts[0] == *pts.last().unwrap(), pts, level: f32::NAN, index: false })
        .collect())
}

/// At a corner the thinning leaves a few cells where the line splits. Two line ends close to each other, with no
/// third end around, are one line.
fn join_near(mut v: Vec<Vec<[f32; 2]>>, r: f32) -> Vec<Vec<[f32; 2]>> {
    let d = |a: [f32; 2], b: [f32; 2]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt();
    'again: loop {
        let ends: Vec<(usize, [f32; 2])> = v.iter().enumerate().filter(|(_, l)| l[0] != *l.last().unwrap()).flat_map(|(i, l)| [(i, l[0]), (i, *l.last().unwrap())]).collect();
        let others = |a: usize| (0..ends.len()).filter(move |&b| b != a).filter(|&b| d(ends[b].1, ends[a].1) <= r).collect::<Vec<_>>();
        for a in 0..ends.len() {
            let c = others(a);
            if c.len() != 1 || others(c[0]).len() != 1 {
                continue;
            }
            let (ia, ib) = (ends[a].0, ends[c[0]].0);
            if ia == ib {
                let first = v[ia][0];
                v[ia].push(first);
            } else {
                let (mut x, mut y) = (v[ia].clone(), v[ib].clone());
                if x[0] == ends[a].1 {
                    x.reverse();
                }
                if *y.last().unwrap() == ends[c[0]].1 {
                    y.reverse();
                }
                x.extend(y);
                v[ia.min(ib)] = x;
                v.remove(ia.max(ib));
            }
            continue 'again;
        }
        return v;
    }
}

/// How well the lines follow the points: the share of points within `tol` of a line, and their mean distance (m).
pub fn fit(pts: &[[f32; 2]], lines: &[Line], tol: f32) -> (f32, f32) {
    let g = tol * 2.0;
    let mut grid: HashMap<(i32, i32), Vec<[f32; 2]>> = HashMap::new();
    for l in lines {
        for w in l.pts.windows(2) {
            let n = ((length(w) / (tol * 0.5)) as usize).max(1);
            for i in 0..=n {
                let t = i as f32 / n as f32;
                let q = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
                grid.entry(((q[0] / g).floor() as i32, (q[1] / g).floor() as i32)).or_default().push(q);
            }
        }
    }
    let near = |p: &[f32; 2]| {
        let (cx, cy) = ((p[0] / g).floor() as i32, (p[1] / g).floor() as i32);
        let mut best = f32::MAX;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for q in grid.get(&(cx + dx, cy + dy)).into_iter().flatten() {
                    best = best.min(((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2)).sqrt());
                }
            }
        }
        best
    };
    let d: Vec<f32> = pts.par_iter().map(near).filter(|&d| d <= tol).collect();
    (d.len() as f32 / pts.len().max(1) as f32, d.iter().sum::<f32>() / d.len().max(1) as f32)
}

// ---------------------------------------------------------------- terrain
pub struct Terrain {
    pub w: usize,
    pub h: usize,
    pub cell: f32,
    pub lo: [f32; 2],
    /// local height of each cell, NaN where there is no ground
    pub z: Vec<f32>,
    /// share of the cells with no ground, inside the scan's outline box
    pub empty: f32,
}

pub fn terrain(cloud: &Cloud, cell: f32, cancel: &AtomicBool) -> Result<Terrain> {
    let (lo, hi) = ([cloud.core[0][0], cloud.core[0][1]], [cloud.core[1][0], cloud.core[1][1]]);
    let (w, h) = (((hi[0] - lo[0]) / cell) as usize + 1, ((hi[1] - lo[1]) / cell) as usize + 1);
    ensure!(w * h <= 6_000_000, tr!("Celula e prea mică pentru această întindere. Mărește celula.", "The cell is too small for this extent. Enlarge the cell."));
    let mut keyed: Vec<(u32, f32)> = cloud
        .points
        .par_iter()
        .filter(|p| p.pos[0] >= lo[0] && p.pos[0] < hi[0] && p.pos[1] >= lo[1] && p.pos[1] < hi[1])
        .map(|p| (((p.pos[1] - lo[1]) / cell) as u32 * w as u32 + ((p.pos[0] - lo[0]) / cell) as u32, p.pos[2]))
        .collect();
    ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
    keyed.par_sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut z = vec![f32::NAN; w * h];
    let mut i = 0;
    while i < keyed.len() {
        let j = i + keyed[i..].partition_point(|k| k.0 == keyed[i].0);
        // the lowest points, with at least 3 to trust (a single stray point makes no ground)
        if j - i >= 3 {
            z[keyed[i].0 as usize] = keyed[i + (j - i - 1) / 20].1;
        }
        i = j;
    }
    ensure!(z.iter().any(|v| !v.is_nan()), tr!("Nu există suficiente puncte pentru teren. Mărește celula.", "Not enough points for the terrain. Enlarge the cell."));
    // only the ground: cells joined by gentle slopes; roofs and treetops are separated by jumps
    let step = cell * 0.8 + 0.1;
    let mut group = vec![u32::MAX; w * h];
    let mut sizes: Vec<usize> = Vec::new();
    let mut stack = Vec::new();
    for s in 0..w * h {
        if z[s].is_nan() || group[s] != u32::MAX {
            continue;
        }
        let id = sizes.len() as u32;
        let mut n = 1;
        group[s] = id;
        stack.push(s);
        while let Some(c) = stack.pop() {
            let (x, y) = (c % w, c / w);
            for (nx, ny) in [(x.wrapping_sub(1), y), (x + 1, y), (x, y.wrapping_sub(1)), (x, y + 1)] {
                if nx < w && ny < h {
                    let k = ny * w + nx;
                    if !z[k].is_nan() && group[k] == u32::MAX && (z[k] - z[c]).abs() <= step {
                        group[k] = id;
                        n += 1;
                        stack.push(k);
                    }
                }
            }
        }
        sizes.push(n);
    }
    let big = *sizes.iter().max().unwrap();
    for i in 0..w * h {
        if !z[i].is_nan() && sizes[group[i] as usize] * 10 < big {
            z[i] = f32::NAN;
        }
    }
    // one pass of 3x3 averaging takes the roughness of single points out
    let src = z.clone();
    for y in 1..h.saturating_sub(1) {
        for x in 1..w - 1 {
            if !src[y * w + x].is_nan() {
                let v: Vec<f32> = around(y * w + x, w, h).map(|k| src[k]).filter(|v| !v.is_nan()).collect();
                z[y * w + x] = (v.iter().sum::<f32>() + src[y * w + x]) / (v.len() + 1) as f32;
            }
        }
    }
    let empty = z.iter().filter(|v| v.is_nan()).count() as f32 / z.len() as f32;
    Ok(Terrain { w, h, cell, lo, z, empty })
}

/// Contour lines every `interval` metres (absolute heights; `z0` is the cloud origin's height), every `index_every`-th marked.
pub fn contours(t: &Terrain, z0: f64, interval: f64, index_every: u32) -> Vec<Line> {
    let (w, h) = (t.w, t.h);
    let valid = t.z.iter().cloned().filter(|v| !v.is_nan());
    let (lo, hi) = valid.fold((f32::MAX, f32::MIN), |a, v| (a.0.min(v), a.1.max(v)));
    let (first, last) = (((lo as f64 + z0) / interval).ceil() as i64, ((hi as f64 + z0) / interval).floor() as i64);
    let pos = |x: usize, y: usize| [t.lo[0] + (x as f32 + 0.5) * t.cell, t.lo[1] + (y as f32 + 0.5) * t.cell];
    let mut out = Vec::new();
    for k in first..=last {
        let level = (k as f64 * interval - z0) as f32 + 1e-4;
        // a crossing sits on a grid edge: 2 * (y * w + x) for the edge going right, +1 for the one going up
        let mut at: HashMap<u64, [f32; 2]> = HashMap::new();
        let mut segs: Vec<(u64, u64)> = Vec::new();
        let mut cross = |x: usize, y: usize, up: bool, at: &mut HashMap<u64, [f32; 2]>| {
            let id = 2 * (y * w + x) as u64 + up as u64;
            at.entry(id).or_insert_with(|| {
                let (a, b) = if up { (t.z[y * w + x], t.z[(y + 1) * w + x]) } else { (t.z[y * w + x], t.z[y * w + x + 1]) };
                let f = ((level - a) / (b - a)).clamp(0.0, 1.0);
                let (p, q) = if up { (pos(x, y), pos(x, y + 1)) } else { (pos(x, y), pos(x + 1, y)) };
                [p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f]
            });
            id
        };
        for y in 0..h - 1 {
            for x in 0..w - 1 {
                let c = [t.z[y * w + x], t.z[y * w + x + 1], t.z[(y + 1) * w + x + 1], t.z[(y + 1) * w + x]];
                if c.iter().any(|v| v.is_nan()) {
                    continue;
                }
                let mask = (0..4).fold(0, |m, i| m | ((c[i] >= level) as u8) << i);
                if mask == 0 || mask == 15 {
                    continue;
                }
                let mut e = [0u64; 4];
                // edges: 0 bottom, 1 right, 2 top, 3 left
                let id = |i: usize, at: &mut HashMap<u64, [f32; 2]>, cross: &mut dyn FnMut(usize, usize, bool, &mut HashMap<u64, [f32; 2]>) -> u64| match i {
                    0 => cross(x, y, false, at),
                    1 => cross(x + 1, y, true, at),
                    2 => cross(x, y + 1, false, at),
                    _ => cross(x, y, true, at),
                };
                let centre_in = c.iter().sum::<f32>() / 4.0 >= level;
                let pairs: &[(usize, usize)] = match mask {
                    1 | 14 => &[(3, 0)],
                    2 | 13 => &[(0, 1)],
                    3 | 12 => &[(3, 1)],
                    4 | 11 => &[(1, 2)],
                    6 | 9 => &[(0, 2)],
                    7 | 8 => &[(2, 3)],
                    5 => if centre_in { &[(0, 1), (2, 3)] } else { &[(3, 0), (1, 2)] },
                    _ => if centre_in { &[(3, 0), (1, 2)] } else { &[(0, 1), (2, 3)] },
                };
                for &(a, b) in pairs {
                    e[a] = id(a, &mut at, &mut cross);
                    e[b] = id(b, &mut at, &mut cross);
                    segs.push((e[a], e[b]));
                }
            }
        }
        // chain the segments: from the ends first, then the closed rings
        let mut next: HashMap<u64, Vec<usize>> = HashMap::new();
        for (i, s) in segs.iter().enumerate() {
            next.entry(s.0).or_default().push(i);
            next.entry(s.1).or_default().push(i);
        }
        let mut done = vec![false; segs.len()];
        let mut starts: Vec<u64> = next.iter().filter(|e| e.1.len() == 1).map(|e| *e.0).collect();
        starts.sort_unstable();
        starts.extend(segs.iter().map(|s| s.0));
        for s in starts {
            let Some(&first) = next[&s].iter().find(|&&i| !done[i]) else { continue };
            let mut ids = vec![s];
            let (mut cur, mut seg) = (s, first);
            loop {
                done[seg] = true;
                cur = if segs[seg].0 == cur { segs[seg].1 } else { segs[seg].0 };
                ids.push(cur);
                match next[&cur].iter().find(|&&i| !done[i]) {
                    Some(&n) => seg = n,
                    None => break,
                }
            }
            if ids.len() >= 4 {
                let closed = ids[0] == *ids.last().unwrap();
                out.push(Line { pts: ids.iter().map(|i| at[i]).collect(), closed, level: (k as f64 * interval) as f32, index: index_every > 0 && k.rem_euclid(index_every as i64) == 0 });
            }
        }
    }
    out
}

// ---------------------------------------------------------------- one call for the window
#[derive(Clone, Debug)]
pub enum Request {
    Plan { z: f64, half: f64, cell: f32 },
    Facade { angle: f64, d: f64, half: f64, cell: f32 },
    Terrain { cell: f32, interval: f64, index_every: u32 },
}

pub struct Output {
    pub plane: Option<Plane>,
    pub lines: Vec<Line>,
    pub terrain: Option<Terrain>,
    /// share of the slice points within 3 cm of a line, and their mean distance in metres
    pub fit: Option<(f32, f32)>,
}

pub fn extract(cloud: &Cloud, req: &Request, cancel: &AtomicBool, say: &dyn Fn(f32, &str)) -> Result<Output> {
    let check = || -> Result<()> {
        ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
        Ok(())
    };
    match *req {
        Request::Plan { half, cell, .. } | Request::Facade { half, cell, .. } => {
            let plane = match *req {
                Request::Plan { z, .. } => Plane::plan(z),
                Request::Facade { angle, d, .. } => Plane::facade(angle, d),
                _ => unreachable!(),
            };
            say(0.1, tr!("Tai felia", "Cutting the slice"));
            let pts = slice(cloud, &plane, half);
            check()?;
            say(0.4, tr!("Urmăresc conturul", "Tracing the contour"));
            let lines = outline(&pts, cell)?;
            check()?;
            say(0.9, tr!("Verific conturul pe puncte", "Checking the contour against the points"));
            let fit = fit(&pts, &lines, 0.03);
            Ok(Output { plane: Some(plane), lines, terrain: None, fit: Some(fit) })
        }
        Request::Terrain { cell, interval, index_every } => {
            say(0.1, tr!("Construiesc harta de înălțimi", "Building the height map"));
            let t = terrain(cloud, cell, cancel)?;
            say(0.8, tr!("Trasez curbele de nivel", "Tracing the contour lines"));
            let lines = contours(&t, cloud.origin[2], interval, index_every);
            Ok(Output { plane: None, lines, terrain: Some(t), fit: None })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::Pt;
    use rand::{rngs::StdRng, Rng, SeedableRng};

    #[test]
    fn a_room_gives_its_perimeter() {
        let mut rng = StdRng::seed_from_u64(3);
        let mut pts = Vec::new();
        // 5 x 4 m, a door of 0.9 m in the bottom wall, points every 1 cm with 1.5 cm of noise
        for i in 0..500 {
            let t = i as f32 * 0.01;
            for (x, y) in [(t, 0.0), (t, 4.0), (0.0, t * 0.8), (5.0, t * 0.8)] {
                if y == 0.0 && (2.0..2.9).contains(&x) {
                    continue;
                }
                for _ in 0..2 {
                    pts.push([x + rng.gen_range(-0.015..0.015), y + rng.gen_range(-0.015..0.015)]);
                }
            }
        }
        let lines = outline(&pts, 0.03).unwrap();
        let len: f32 = lines.iter().map(|l| length(&l.pts)).sum();
        assert!((len - (18.0 - 0.9)).abs() < 1.0, "length {len}, {} lines", lines.len());
        assert!(lines.len() <= 2, "{:?}", lines.iter().map(|l| (l.pts.first().copied(), l.pts.last().copied(), l.pts.len(), length(&l.pts))).collect::<Vec<_>>());
        let (covered, mean) = fit(&pts, &lines, 0.03);
        assert!(covered > 0.9 && mean < 0.02, "{covered} {mean}");
    }

    #[test]
    fn a_cone_gives_circles_at_the_right_height() {
        let mut rng = StdRng::seed_from_u64(5);
        let points: Vec<Pt> = (0..400_000)
            .map(|_| {
                let (x, y): (f32, f32) = (rng.gen_range(-20.0..20.0), rng.gen_range(-20.0..20.0));
                let z = 10.0 - 0.5 * (x * x + y * y).sqrt();
                Pt { pos: [x, y, z + rng.gen_range(-0.02..0.02)], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] }
            })
            .collect();
        let cloud = Cloud { total: points.len() as u64, points, core: [[-20.0, -20.0, 0.0], [20.0, 20.0, 10.0]], ..Default::default() };
        let t = terrain(&cloud, 0.5, &AtomicBool::new(false)).unwrap();
        let lines = contours(&t, 0.0, 1.0, 5);
        // z = 5 lies on the circle of radius 10
        let ring = lines.iter().find(|l| l.level == 5.0).expect("no line at 5 m");
        assert!(ring.closed && ring.index, "closed {} index {}", ring.closed, ring.index);
        let r: f32 = ring.pts.iter().map(|p| (p[0] * p[0] + p[1] * p[1]).sqrt()).sum::<f32>() / ring.pts.len() as f32;
        assert!((r - 10.0).abs() < 0.3, "radius {r}");
        assert!(lines.iter().any(|l| l.level == 8.0));
    }
}

//! Fits a catalogue section onto the points of a cut, the way an operator lines up a profile in a section view:
//! the section is moved and turned until its outline lies on the scanned points, then followed along the scan to
//! find where the element starts and ends.
//!
//! A scan sees one or two sides of a steel member or a pipe, so the fit counts only points near the outline
//! (truncated least squares) and scores how much of the outline the points cover.
use super::catalog::{Family, Item, Section};
use super::contour::Plane;
use super::Cloud;

type P2 = [f64; 2];
type P3 = [f64; 3];

#[derive(Clone, Debug)]
pub struct Fit {
    pub centre: P2,
    /// turn of the section's x axis from the cut's u axis, radians
    pub angle: f64,
    /// root mean square distance of the points on the outline (m)
    pub rms: f64,
    pub points: usize,
    /// share of the outline with a point within the tolerance
    pub covered: f64,
    /// mean squared distance cut at the tolerance, over the tolerance squared: places the section
    loss: f64,
    /// `loss` plus the outline left uncovered: picks the size
    pub score: f64,
    /// the runner-up size, set by `fit_best`
    pub alt: Option<(String, f64)>,
}

/// What an element is in the model.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    Pipe,
    Beam,
    Column,
    Wall,
    Slab,
}

/// An element placed on the scan: a catalogue section swept along a straight axis.
#[derive(Clone, Debug)]
pub struct Member {
    pub role: Role,
    pub item: Item,
    /// the start of the axis, in the cloud's local coordinates
    pub start: P3,
    /// unit direction of the axis
    pub axis: P3,
    /// unit direction of the section's x axis
    pub xdir: P3,
    pub length: f64,
    pub rms: f64,
    pub covered: f64,
    /// a slab's outline in plan, as (along the axis, along xdir) from `start`: the outer ring, then any holes;
    /// empty = the rectangle of its section
    pub outline: Vec<Vec<[f64; 2]>>,
    /// the next best size of the family and how much worse it scored (a share), for the user to check; not saved
    pub alt: Option<(String, f64)>,
}

impl Member {
    pub fn describe(&self) -> String {
        format!("{}  ·  {:.2} m  ·  ±{:.1} mm  ·  {:.0} %", self.item.name, self.length, self.rms * 1000.0, self.covered * 100.0)
    }

}

fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn mul(a: P3, k: f64) -> P3 {
    a.map(|c| c * k)
}
fn rot(p: P2, a: f64) -> P2 {
    let (s, c) = a.sin_cos();
    [c * p[0] - s * p[1], s * p[0] + c * p[1]]
}

/// The section placed with `centre` and `angle` on the points `pts` (cut coordinates): squared distances cut at
/// `tol`, and which outline stretches have points.
fn evaluate(sec: &Section, pts: &[P2], centre: P2, angle: f64, tol: f64) -> Fit {
    let per = sec.perimeter();
    let bins = ((per / tol.max(0.005)).ceil() as usize).clamp(24, 2000);
    let mut seen = vec![false; bins];
    let o = sec.outline();
    // arc length at each corner, to say where along the outline a closest point lies
    let mut at = vec![0.0];
    for i in 0..o.len() {
        let (a, b) = (o[i], o[(i + 1) % o.len()]);
        at.push(at[i] + (b[0] - a[0]).hypot(b[1] - a[1]));
    }
    let (mut loss, mut on, mut sq) = (0.0, 0usize, 0.0);
    for &p in pts {
        let q = rot([p[0] - centre[0], p[1] - centre[1]], -angle);
        let c = sec.closest(q);
        let d2 = (q[0] - c[0]).powi(2) + (q[1] - c[1]).powi(2);
        loss += d2.min(tol * tol);
        if d2 < tol * tol {
            on += 1;
            sq += d2;
            let s = match sec.outer() {
                Section::Circle { .. } => (c[1].atan2(c[0]) / std::f64::consts::TAU + 0.5) * per,
                _ => {
                    let i = (0..o.len()).find(|&i| {
                        let (a, b) = (o[i], o[(i + 1) % o.len()]);
                        let ab = [b[0] - a[0], b[1] - a[1]];
                        ((c[0] - a[0]) * ab[1] - (c[1] - a[1]) * ab[0]).abs() < 1e-9 * (1.0 + ab[0].abs() + ab[1].abs()) && (c[0] - a[0]) * ab[0] + (c[1] - a[1]) * ab[1] >= -1e-12 && (c[0] - b[0]) * ab[0] + (c[1] - b[1]) * ab[1] <= 1e-12
                    });
                    i.map_or(0.0, |i| at[i] + (c[0] - o[i][0]).hypot(c[1] - o[i][1]))
                }
            };
            seen[((s / per * bins as f64) as usize).min(bins - 1)] = true;
        }
    }
    let covered = seen.iter().filter(|&&b| b).count() as f64 / bins as f64;
    let n = pts.len().max(1) as f64;
    Fit { centre, angle, rms: if on > 0 { (sq / on as f64).sqrt() } else { f64::INFINITY }, points: on, covered, loss: loss / (tol * tol * n), score: loss / (tol * tol * n) + (1.0 - covered), alt: None }
}

/// The points near `guess` that a section this size could touch.
fn window(pts: &[P2], guess: P2, reach: f64) -> Vec<P2> {
    pts.iter().copied().filter(|p| (p[0] - guess[0]).hypot(p[1] - guess[1]) <= reach).collect()
}

/// Lines the section up on the points around `guess`: tries it turned every 15 degrees, then moves and turns it
/// onto the nearest points (iterative closest point) with a band that narrows down to `tol`.
pub fn fit(sec: &Section, pts: &[P2], guess: P2, tol: f64) -> Option<Fit> {
    let (coarse, near) = icp(sec, pts, guess, tol)?;
    Some(polish(sec, &near, coarse, tol)).filter(|f| f.points >= 8)
}

/// ICP from every start: the best fit and the points it used.
fn icp(sec: &Section, pts: &[P2], guess: P2, tol: f64) -> Option<(Fit, Vec<P2>)> {
    let mut pts = window(pts, guess, 0.6 * sec.diag() + 3.0 * tol);
    // shortcut: a dense cut is thinned to 3000 points for speed; enough for millimetres on one section
    if pts.len() > 3000 {
        let step = pts.len() / 3000 + 1;
        pts = pts.into_iter().step_by(step).collect();
    }
    if pts.len() < 8 {
        return None;
    }
    let mean = pts.iter().fold([0.0, 0.0], |a, p| [a[0] + p[0] / pts.len() as f64, a[1] + p[1] / pts.len() as f64]);
    let turns: Vec<f64> = match sec.outer() {
        Section::Circle { .. } => vec![0.0],
        Section::I { .. } | Section::Rect { .. } => (0..12).map(|k| k as f64 * 15f64.to_radians()).collect(),
        _ => (0..24).map(|k| k as f64 * 15f64.to_radians()).collect(),
    };
    let mut best: Option<Fit> = None;
    for start in [guess, mean] {
        for &a0 in &turns {
            let (mut c, mut a) = (start, a0);
            let mut band = 0.25 * sec.diag();
            for _ in 0..30 {
                band = (band * 0.8).max(tol);
                // pairs: the nearest outline point (section coordinates) and the scanned point
                let (mut ps, mut qs) = (Vec::new(), Vec::new());
                for &p in &pts {
                    let q = rot([p[0] - c[0], p[1] - c[1]], -a);
                    let k = sec.closest(q);
                    if (q[0] - k[0]).hypot(q[1] - k[1]) < band {
                        ps.push(k);
                        qs.push(p);
                    }
                }
                if ps.len() < 6 {
                    break;
                }
                let m = ps.len() as f64;
                let pc = ps.iter().fold([0.0, 0.0], |s, p| [s[0] + p[0] / m, s[1] + p[1] / m]);
                let qc = qs.iter().fold([0.0, 0.0], |s, p| [s[0] + p[0] / m, s[1] + p[1] / m]);
                // the turn that best maps the outline points onto the scan (2D Kabsch); a circle has none
                if !sec.round() {
                    let (mut sxx, mut sxy) = (0.0, 0.0);
                    for (p, q) in ps.iter().zip(&qs) {
                        let (p, q) = ([p[0] - pc[0], p[1] - pc[1]], [q[0] - qc[0], q[1] - qc[1]]);
                        sxx += p[0] * q[0] + p[1] * q[1];
                        sxy += p[0] * q[1] - p[1] * q[0];
                    }
                    a = sxy.atan2(sxx);
                }
                let r = rot(pc, a);
                c = [qc[0] - r[0], qc[1] - r[1]];
            }
            let f = evaluate(sec, &pts, c, a, tol);
            if best.as_ref().map_or(true, |b| f.loss < b.loss) {
                best = Some(f);
            }
        }
    }
    best.map(|b| (b, pts))
}

/// ICP can settle one flange thickness off: search the neighbourhood on a grid, then on a finer one.
fn polish(sec: &Section, pts: &[P2], mut best: Fit, tol: f64) -> Fit {
    for (reach, step, turn) in [(0.04f64, 0.004f64, 2f64.to_radians()), (0.004, 0.0005, 0.3f64.to_radians())] {
        let n = (reach / step).round() as i32;
        let around = best.clone();
        for i in -n..=n {
            for j in -n..=n {
                for k in -2..=2 {
                    let f = evaluate(sec, pts, [around.centre[0] + i as f64 * step, around.centre[1] + j as f64 * step], around.angle + k as f64 * turn / 2.0, tol);
                    if f.loss < best.loss {
                        best = f;
                    }
                }
            }
        }
    }
    best
}

/// The direction of the element under a click: the normals of a pipe or a steel section all lie across its axis,
/// so the axis is the direction none of them has (least eigenvector of the sum of n nᵀ). `None` on a flat patch,
/// where every normal is the same and any direction along the face would do. Snaps to X, Y or Z within 8 degrees.
pub fn axis_at(pts: &[P3], at: P3) -> Option<P3> {
    use nalgebra::{Matrix3, SymmetricEigen, Vector3};
    let mut near: Vec<Vector3<f64>> = pts.iter().filter(|p| dot(sub(**p, at), sub(**p, at)) < 0.36).map(|p| Vector3::from(*p)).collect();
    // shortcut: at most 2000 points around the click, enough for the normals of one element
    if near.len() > 2000 {
        let step = near.len() / 2000 + 1;
        near = near.into_iter().step_by(step).collect();
    }
    if near.len() < 30 {
        return None;
    }
    let mut sum = Matrix3::zeros();
    let mut d: Vec<(f64, usize)> = Vec::with_capacity(near.len());
    for p in &near {
        d.clear();
        d.extend(near.iter().enumerate().map(|(j, q)| ((q - p).norm_squared(), j)));
        let k = 12.min(d.len() - 1);
        d.select_nth_unstable_by(k, |a, b| a.0.total_cmp(&b.0));
        let mean = d[..=k].iter().fold(Vector3::zeros(), |s, &(_, j)| s + near[j]) / (k + 1) as f64;
        let cov = d[..=k].iter().fold(Matrix3::zeros(), |s, &(_, j)| s + (near[j] - mean) * (near[j] - mean).transpose());
        let e = SymmetricEigen::new(cov);
        let i = (0..3).min_by(|&a, &b| e.eigenvalues[a].total_cmp(&e.eigenvalues[b])).unwrap();
        let n = e.eigenvectors.column(i).into_owned();
        sum += n * n.transpose();
    }
    let e = SymmetricEigen::new(sum);
    let mut order = [0, 1, 2];
    order.sort_by(|&a, &b| e.eigenvalues[a].total_cmp(&e.eigenvalues[b]));
    // flat: the normals spread in one direction only
    if e.eigenvalues[order[1]] < 0.04 * near.len() as f64 {
        return None;
    }
    let a = e.eigenvectors.column(order[0]).into_owned().normalize();
    let mut axis = [a.x, a.y, a.z];
    for k in 0..3 {
        if axis[k].abs() > 8f64.to_radians().cos() {
            axis = [0.0; 3];
            axis[k] = 1.0;
        }
    }
    Some(axis)
}

/// The floor under a click: the level of the scanned top face and the rectangle it covers, grown from the click over
/// 10 cm cells with points at that level (gaps up to 20 cm are bridged), turned to its main direction.
/// Gives the middle of the top face, the long direction, the length, the width, the share of it with points and the
/// outline of the cells in plan (world x, y; simplified to about 12 cm).
pub fn slab(pts: &[P3], at: P3, tol: f64) -> Option<(P3, P3, f64, f64, f64, Vec<Vec<[f64; 2]>>)> {
    let cell = 0.1;
    let band = 2.0 * tol + 0.01;
    let flat: Vec<P3> = pts.iter().copied().filter(|p| (p[2] - at[2]).abs() < band).collect();
    let key = |p: &P3| ((p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64);
    let mut cells: std::collections::HashMap<(i64, i64), (f64, u32)> = Default::default();
    for p in &flat {
        let e = cells.entry(key(p)).or_default();
        e.0 += p[2];
        e.1 += 1;
    }
    let start = key(&at);
    let start = (-2..=2).flat_map(|i| (-2..=2).map(move |j| (start.0 + i, start.1 + j))).filter(|c| cells.contains_key(c)).min_by_key(|c| (c.0 - start.0).pow(2) + (c.1 - start.1).pow(2))?;
    let mut seen: std::collections::HashSet<(i64, i64)> = [start].into();
    let mut todo = vec![start];
    while let Some(c) = todo.pop() {
        // shortcut: at most a million cells (100 x 100 m), the size of one floor
        if seen.len() > 1_000_000 {
            break;
        }
        for i in -2..=2 {
            for j in -2..=2 {
                let n = (c.0 + i, c.1 + j);
                if cells.contains_key(&n) && seen.insert(n) {
                    todo.push(n);
                }
            }
        }
    }
    if seen.len() < 20 {
        return None;
    }
    let (sum, count) = seen.iter().fold((0.0, 0u32), |a, c| (a.0 + cells[c].0, a.1 + cells[c].1));
    let z = sum / count as f64;
    // main direction of the cells (2D principal axis)
    let m = seen.len() as f64;
    let mid = seen.iter().fold([0.0, 0.0], |a, c| [a[0] + (c.0 as f64 + 0.5) * cell / m, a[1] + (c.1 as f64 + 0.5) * cell / m]);
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for c in &seen {
        let (x, y) = ((c.0 as f64 + 0.5) * cell - mid[0], (c.1 as f64 + 0.5) * cell - mid[1]);
        (xx, xy, yy) = (xx + x * x, xy + x * y, yy + y * y);
    }
    let a = 0.5 * (2.0 * xy).atan2(xx - yy);
    let (u, v) = ([a.cos(), a.sin()], [-a.sin(), a.cos()]);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for c in &seen {
        for (dx, dy) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
            let q = [(c.0 as f64 + dx) * cell - mid[0], (c.1 as f64 + dy) * cell - mid[1]];
            for (k, d) in [u, v].iter().enumerate() {
                let t = q[0] * d[0] + q[1] * d[1];
                lo[k] = lo[k].min(t);
                hi[k] = hi[k].max(t);
            }
        }
    }
    let (cu, cv) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
    let centre = [mid[0] + u[0] * cu + v[0] * cv, mid[1] + u[1] * cu + v[1] * cv, z];
    let (len, wid) = (hi[0] - lo[0], hi[1] - lo[1]);
    let share = (m * cell * cell / (len * wid)).min(1.0);
    let outline = smooth(&cell_outline(&seen, cell), cell);
    Some(if len >= wid { (centre, [u[0], u[1], 0.0], len, wid, share, outline) } else { (centre, [v[0], v[1], 0.0], wid, len, share, outline) })
}

/// The boundaries of a set of grid cells as corner points: the outer one first (counter-clockwise), then the holes of
/// at least half a square metre (clockwise).
fn cell_outline(cells: &std::collections::HashSet<(i64, i64)>, cell: f64) -> Vec<Vec<[f64; 2]>> {
    type V = (i64, i64);
    // two cells meeting only at a corner would pinch the boundary there: fill one of the other two
    let mut cells = cells.clone();
    loop {
        let fill: Vec<V> = cells
            .iter()
            .flat_map(|&(i, j)| [1i64, -1].into_iter().filter_map(move |d| Some((i, j, d))))
            .filter(|&(i, j, d)| cells.contains(&(i + 1, j + d)) && !cells.contains(&(i + 1, j)) && !cells.contains(&(i, j + d)))
            .map(|(i, j, _)| (i + 1, j))
            .collect();
        if fill.is_empty() {
            break;
        }
        cells.extend(fill);
    }
    let mut edges: std::collections::HashSet<(V, V)> = Default::default();
    for &(i, j) in &cells {
        for (a, b) in [((i, j), (i + 1, j)), ((i + 1, j), (i + 1, j + 1)), ((i + 1, j + 1), (i, j + 1)), ((i, j + 1), (i, j))] {
            // an edge shared with a neighbour appears twice, in opposite directions: neither is on the boundary
            if !edges.remove(&(b, a)) {
                edges.insert((a, b));
            }
        }
    }
    let mut from: std::collections::HashMap<V, Vec<V>> = Default::default();
    for &(a, b) in &edges {
        from.entry(a).or_default().push(b);
    }
    let mut rings: Vec<(f64, Vec<[f64; 2]>)> = Vec::new();
    // sorted, so the same floor always gives the same outline
    let mut starts: Vec<V> = from.keys().copied().collect();
    starts.sort();
    from.values_mut().for_each(|v| v.sort());
    for s in starts {
        while from.get(&s).is_some_and(|v| !v.is_empty()) {
            let mut ring = vec![s];
            let mut cur = s;
            while let Some(n) = from.get_mut(&cur).and_then(|v| v.pop()) {
                if n == s {
                    break;
                }
                ring.push(n);
                cur = n;
            }
            let pts: Vec<[f64; 2]> = ring.iter().map(|&(x, y)| [x as f64 * cell, y as f64 * cell]).collect();
            rings.push((area(&pts), pts));
        }
    }
    // the biggest counter-clockwise ring is the outside; clockwise rings are holes
    let Some(outer) = rings.iter().enumerate().filter(|(_, r)| r.0 > 0.0).max_by(|a, b| a.1 .0.total_cmp(&b.1 .0)).map(|(k, _)| k) else { return Vec::new() };
    let mut out = vec![rings[outer].1.clone()];
    // holes are the clockwise rings inside the outside one (cells across a gap make rings of their own)
    let outside = out[0].clone();
    out.extend(rings.iter().filter(|r| r.0 < -0.5 && inside_ring(&outside, [(r.1[0][0] + r.1[1][0]) / 2.0, (r.1[0][1] + r.1[1][1]) / 2.0])).map(|r| r.1.clone()));
    out
}

/// The rings with only the corners that matter: simplified as far as they stay a boundary Revit and IFC accept
/// (no edge crossing or touching another), down to the cell edges themselves.
fn smooth(rings: &[Vec<[f64; 2]>], cell: f64) -> Vec<Vec<[f64; 2]>> {
    let mut out = Vec::new();
    for tol in [1.2 * cell, 0.6 * cell, 0.25 * cell, 1e-6] {
        out = rings.iter().map(|r| simplify(r, tol)).filter(|r| r.len() >= 3).collect();
        if clean_rings(&out) {
            break;
        }
    }
    out
}

/// True when no edge of any ring crosses or touches another one (neighbours in a ring share their corner).
pub fn clean_rings(rings: &[Vec<[f64; 2]>]) -> bool {
    let edges: Vec<(usize, usize, usize, [f64; 2], [f64; 2])> = rings.iter().enumerate().flat_map(|(n, r)| (0..r.len()).map(move |i| (n, i, r.len(), r[i], r[(i + 1) % r.len()]))).collect();
    let side = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        let v = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        if v.abs() < 1e-9 { 0.0 } else { v.signum() }
    };
    let span = |a: f64, b: f64, c: f64, d: f64| a.min(b) <= c.max(d) + 1e-9 && c.min(d) <= a.max(b) + 1e-9;
    edges.iter().enumerate().all(|(x, &(n, i, len, a, b))| {
        edges[x + 1..].iter().all(|&(m, j, _, c, d)| {
            (n == m && (j - i == 1 || j - i == len - 1))
                || !(side(a, b, c) * side(a, b, d) <= 0.0 && side(c, d, a) * side(c, d, b) <= 0.0 && span(a[0], b[0], c[0], d[0]) && span(a[1], b[1], c[1], d[1]))
        })
    })
}

/// Douglas-Peucker on a closed polygon: the corners that matter at `tol`.
pub fn simplify(poly: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    if poly.len() < 4 {
        return poly.to_vec();
    }
    // split the ring at its first point and the point farthest from it
    let far = (1..poly.len()).max_by(|&a, &b| dist2(poly[0], poly[a]).total_cmp(&dist2(poly[0], poly[b]))).unwrap();
    let mut keep = vec![false; poly.len()];
    keep[0] = true;
    keep[far] = true;
    let n = poly.len();
    let mut stack = vec![(0, far), (far, n)];
    while let Some((i, j)) = stack.pop() {
        let (a, b) = (poly[i], poly[j % n]);
        let (m, d) = (i + 1..j).map(|k| (k, seg_dist(poly[k], a, b))).fold((0, -1.0), |w, c| if c.1 > w.1 { c } else { w });
        if d > tol {
            keep[m] = true;
            stack.push((i, m));
            stack.push((m, j));
        }
    }
    poly.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect()
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

pub fn seg_dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let l2 = dist2(a, b);
    let t = if l2 == 0.0 { 0.0 } else { (((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / l2).clamp(0.0, 1.0) };
    dist2(p, [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]).sqrt()
}

/// The area of a polygon, positive when it runs counter-clockwise.
pub fn area(poly: &[[f64; 2]]) -> f64 {
    poly.iter().zip(poly.iter().cycle().skip(1)).map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>() / 2.0
}

/// A pipe fitting joining two modelled pipes.
#[derive(Clone, Debug)]
pub enum Fitting {
    /// a bend: the arc leaves `start` along `dir` and turns about `centre`, round `normal`, by `angle`
    Elbow { item: Item, start: P3, dir: P3, centre: P3, normal: P3, angle: f64 },
    /// a branch off a run: the run piece is centred on `at`, the branch piece leaves `at` along `branch_dir`;
    /// both reach `reach` from `at`
    Tee { run: Item, branch: Item, at: P3, run_dir: P3, branch_dir: P3, reach: f64 },
}

fn cross(a: P3, b: P3) -> P3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn unit(a: P3) -> P3 {
    mul(a, 1.0 / dot(a, a).sqrt().max(1e-12))
}
/// `v` turned about the unit axis `n` by `t` (right hand).
pub fn turn(v: P3, n: P3, t: f64) -> P3 {
    let (s, c) = t.sin_cos();
    add(add(mul(v, c), mul(cross(n, v), s)), mul(n, dot(n, v) * (1.0 - c)))
}

impl Fitting {
    /// The straight pieces of a tee, as members to draw and write.
    pub fn pieces(&self) -> Vec<Member> {
        match self {
            Fitting::Elbow { .. } => Vec::new(),
            Fitting::Tee { run, branch, at, run_dir, branch_dir, reach } => {
                let side = |d: P3| unit(cross(d, if d[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] }));
                let piece = |item: &Item, start: P3, axis: P3, length: f64| Member { role: Role::Pipe, item: item.clone(), start, axis, xdir: side(axis), length, rms: 0.0, covered: 0.0, outline: Vec::new(), alt: None };
                vec![piece(run, sub(*at, mul(*run_dir, *reach)), *run_dir, 2.0 * reach), piece(branch, *at, *branch_dir, *reach)]
            }
        }
    }
}

/// Joins two pipes: an elbow when they meet end to end, a tee when one runs into the middle of the other. The pipes
/// are cut back or stretched to the ends of the fitting. Elbows are long radius (1.5 diameters).
pub fn connect(a: &mut Member, b: &mut Member) -> Result<Fitting, &'static str> {
    connect_as(a, b, true)
}

/// `connect`; `square` makes an elbow near a standard bend exactly that.
fn connect_as(a: &mut Member, b: &mut Member, square: bool) -> Result<Fitting, &'static str> {
    if a.role != Role::Pipe || b.role != Role::Pipe {
        return Err(tr!("Racordurile se fac doar între țevi.", "Fittings join pipes only."));
    }
    let (da, db) = (a.item.sec.diag(), b.item.sec.diag());
    // the closest points of the two axes
    let w0 = sub(a.start, b.start);
    let (aa, ab, bb, ad, bd) = (dot(a.axis, a.axis), dot(a.axis, b.axis), dot(b.axis, b.axis), dot(a.axis, w0), dot(b.axis, w0));
    let den = aa * bb - ab * ab;
    if den < 1e-4 {
        return Err(tr!("Țevile sunt paralele: nu se pot racorda cu un cot sau un teu.", "The pipes are parallel: no elbow or tee joins them."));
    }
    let (ta, tb) = ((ab * bd - bb * ad) / den, (aa * bd - ab * ad) / den);
    let (pa, pb) = (add(a.start, mul(a.axis, ta)), add(b.start, mul(b.axis, tb)));
    if dot(sub(pa, pb), sub(pa, pb)).sqrt() > da.max(db) / 2.0 + 0.05 {
        return Err(tr!("Axele țevilor nu se întâlnesc: aliniază-le întâi.", "The pipe axes do not meet: line them up first."));
    }
    let inner = |t: f64, m: &Member, d: f64| t > d && t < m.length - d;
    match (inner(ta, a, da), inner(tb, b, db)) {
        (false, false) => elbow(a, b, mul(add(pa, pb), 0.5), square),
        (true, false) => tee(a, b, pa),
        (false, true) => tee(b, a, pb),
        (true, true) => Err(tr!("Țevile se încrucișează la mijloc: nu e nici cot, nici teu.", "The pipes cross in their middles: neither an elbow nor a tee.")),
    }
}

/// The direction `m` leaves `p` in, and whether its start is the end at `p`.
fn leaving(m: &Member, p: P3) -> (P3, bool) {
    let end = add(m.start, mul(m.axis, m.length));
    let at_start = dot(sub(p, m.start), sub(p, m.start)) < dot(sub(p, end), sub(p, end));
    (if at_start { m.axis } else { mul(m.axis, -1.0) }, at_start)
}

/// Moves the end of `m` at `p` to `to`, on its axis.
fn trim(m: &mut Member, at_start: bool, to: P3) {
    let end = add(m.start, mul(m.axis, m.length));
    if at_start {
        m.length = dot(sub(end, to), m.axis);
        m.start = to;
    } else {
        m.length = dot(sub(to, m.start), m.axis);
    }
}

/// Moves `m` sideways, not along its axis, so that its axis passes through `p`: the pipes of a fitting must truly meet.
fn aim(m: &mut Member, p: P3) {
    let t = dot(sub(p, m.start), m.axis);
    let foot = add(m.start, mul(m.axis, t));
    m.start = add(m.start, sub(p, foot));
}

/// Bends a designer draws: an elbow within 3 degrees of one of them is made exactly that.
const BENDS: [f64; 6] = [15.0, 22.5, 30.0, 45.0, 60.0, 90.0];

fn bend_of(a: &Member, b: &Member, p: P3) -> f64 {
    let (u, w) = (leaving(a, p).0, leaving(b, p).0);
    std::f64::consts::PI - dot(u, w).clamp(-1.0, 1.0).acos()
}

/// Turns the shorter pipe about the corner `p`, round the elbow's normal, so the bend is a standard one.
fn square_bend(a: &mut Member, b: &mut Member, p: P3) {
    let bend = bend_of(a, b, p).to_degrees();
    let Some(&want) = BENDS.iter().find(|s| (*s - bend).abs() < 3.0 && (*s - bend).abs() > 1e-6) else { return };
    let n = unit(cross(leaving(a, p).0, leaving(b, p).0));
    if !n.iter().all(|c| c.is_finite()) {
        return;
    }
    let spin = |m: &Member, t: f64| {
        let mut m = m.clone();
        m.start = add(p, turn(sub(m.start, p), n, t));
        (m.axis, m.xdir) = (turn(m.axis, n, t), turn(m.xdir, n, t));
        m
    };
    let delta = (want - bend).to_radians();
    if a.length < b.length {
        let (one, two) = (spin(a, delta), spin(a, -delta));
        *a = if (bend_of(&one, b, p).to_degrees() - want).abs() <= (bend_of(&two, b, p).to_degrees() - want).abs() { one } else { two };
    } else {
        let (one, two) = (spin(b, delta), spin(b, -delta));
        *b = if (bend_of(a, &one, p).to_degrees() - want).abs() <= (bend_of(a, &two, p).to_degrees() - want).abs() { one } else { two };
    }
}

fn elbow(a: &mut Member, b: &mut Member, p: P3, square: bool) -> Result<Fitting, &'static str> {
    aim(a, p);
    aim(b, p);
    if square {
        square_bend(a, b, p);
    }
    let ((u, sa), (w, sb)) = (leaving(a, p), leaving(b, p));
    let bend = std::f64::consts::PI - dot(u, w).clamp(-1.0, 1.0).acos();
    if bend < 1f64.to_radians() {
        return Err(tr!("Țevile sunt în prelungire: nu e nevoie de cot.", "The pipes are in line: no elbow is needed."));
    }
    let r = 1.5 * a.item.sec.diag();
    let d = r * (bend / 2.0).tan();
    let (ta, tb) = (add(p, mul(u, d)), add(p, mul(w, d)));
    let far = |m: &Member, s: bool| if s { add(m.start, mul(m.axis, m.length)) } else { m.start };
    if dot(sub(far(a, sa), p), u) <= d + 0.01 || dot(sub(far(b, sb), p), w) <= d + 0.01 {
        return Err(tr!("Țevile sunt prea scurte pentru cot.", "The pipes are too short for the elbow."));
    }
    trim(a, sa, ta);
    trim(b, sb, tb);
    let centre = add(p, mul(unit(add(u, w)), r / (bend / 2.0).cos()));
    let mut normal = unit(cross(u, w));
    // the arc must reach b's end: turn the other way round if it does not
    if dot(sub(add(centre, turn(sub(ta, centre), normal, bend)), tb), sub(add(centre, turn(sub(ta, centre), normal, bend)), tb)) > 1e-6 {
        normal = mul(normal, -1.0);
    }
    Ok(Fitting::Elbow { item: a.item.clone(), start: ta, dir: mul(u, -1.0), centre, normal, angle: bend })
}

fn tee(run: &mut Member, branch: &mut Member, at: P3) -> Result<Fitting, &'static str> {
    aim(branch, at);
    let (dr, dbr) = (run.item.sec.diag(), branch.item.sec.diag());
    let reach = 0.5 * (dr + dbr);
    let (w, sb) = leaving(branch, at);
    let to = add(at, mul(w, reach));
    let far = if sb { add(branch.start, mul(branch.axis, branch.length)) } else { branch.start };
    if dot(sub(far, at), w) <= reach + 0.01 {
        return Err(tr!("Ramificația e prea scurtă pentru teu.", "The branch is too short for the tee."));
    }
    trim(branch, sb, to);
    Ok(Fitting::Tee { run: run.item.clone(), branch: branch.item.clone(), at, run_dir: run.axis, branch_dir: w, reach })
}

/// A pipe found by the automatic detection, as a catalogue member (pipes in the scan are cylinders, so the circle is exact).
pub fn detected_pipe(o: &super::detect::Object) -> Option<Member> {
    use super::catalog::nearest_pipe;
    let super::detect::Shape::Pipe { a, b, r } = o.shape else { return None };
    let (a, b) = (a.map(|c| c as f64), b.map(|c| c as f64));
    let d = 2.0 * r as f64;
    let item = nearest_pipe(d).unwrap_or(Item { name: format!("D{:.0}", d * 1000.0), sec: Section::Circle { d } });
    let axis = unit(sub(b, a));
    let xdir = unit(cross(axis, if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] }));
    let length = dot(sub(b, a), sub(b, a)).sqrt();
    Some(Member { role: Role::Pipe, item, start: a, axis, xdir, length, rms: o.rms as f64, covered: 1.0, outline: Vec::new(), alt: None })
}

/// A wall face or a whole wall in plan: its direction, where it is across it, and its extent along it and upwards.
struct Face {
    d: [f64; 2],
    across: f64,
    t: [f64; 2],
    z: [f64; 2],
    thick: Option<f64>,
    rms: f64,
    points: f64,
}

/// The walls of the detected vertical planes at least 1 m long and 2 m high (lower ones are mostly cars and
/// furniture). Two faces of the same stretch, 8 to 60 cm apart, make one wall of that thickness; a face seen from one
/// side only gets `thick` and stays on the face. `spacing` (m) is that of the detection's points.
pub fn detected_walls(objects: &[super::detect::Object], shift: [f64; 3], thick: f64, spacing: f64) -> Vec<Member> {
    use super::detect::{Kind, Shape};
    let mut faces: Vec<Face> = objects
        .iter()
        .filter(|o| o.kind == Kind::Wall)
        .filter_map(|o| {
            let Shape::Plane { corners } = o.shape else { return None };
            let c = corners.map(|c| [0, 1, 2].map(|k| c[k] as f64 + shift[k]));
            // the longer of the level edges of the rectangle gives the direction
            let e = [sub(c[1], c[0]), sub(c[3], c[0])].into_iter().max_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1])))?;
            let len = e[0].hypot(e[1]);
            let d = [e[0] / len, e[1] / len];
            let range = |f: &dyn Fn(&P3) -> f64| c.iter().map(f).fold([f64::MAX, f64::MIN], |r, v| [r[0].min(v), r[1].max(v)]);
            let t = range(&|p| p[0] * d[0] + p[1] * d[1]);
            let z = range(&|p| p[2]);
            let across = c.iter().map(|p| p[1] * d[0] - p[0] * d[1]).sum::<f64>() / 4.0;
            (t[1] - t[0] >= 1.0 && z[1] - z[0] >= 2.0).then_some(Face { d, across, t, z, thick: None, rms: o.rms as f64, points: o.points as f64 })
        })
        .collect();
    // the biggest first: the others join it
    faces.sort_by(|a, b| b.points.total_cmp(&a.points));
    let mut walls: Vec<Face> = Vec::new();
    'next: for f in faces {
        for w in &mut walls {
            let same = f.d[0] * w.d[0] + f.d[1] * w.d[1];
            if same.abs() < 0.996 {
                continue;
            }
            // the face in the wall's own direction
            let (across, t) = if same > 0.0 { (f.across, f.t) } else { (-f.across, [-f.t[1], -f.t[0]]) };
            let gap = across - w.across;
            let over = |a: [f64; 2], b: [f64; 2]| a[1].min(b[1]) - a[0].max(b[0]) > 0.5 * (a[1] - a[0]).min(b[1] - b[0]);
            if gap.abs() > 0.6 || !over(t, w.t) || !over(f.z, w.z) {
                continue;
            }
            if gap.abs() >= 0.08 && w.thick.is_none() {
                (w.thick, w.across) = (Some(gap.abs()), w.across + gap / 2.0);
            }
            w.t = [w.t[0].min(t[0]), w.t[1].max(t[1])];
            w.z = [w.z[0].min(f.z[0]), w.z[1].max(f.z[1])];
            w.points += f.points;
            continue 'next;
        }
        walls.push(f);
    }
    walls
        .into_iter()
        .map(|w| {
            let (len, height, mid) = (w.t[1] - w.t[0], w.z[1] - w.z[0], (w.t[0] + w.t[1]) / 2.0);
            let thick = w.thick.unwrap_or(thick);
            let item = Item { name: format!("{} {:.0} cm", tr!("Perete", "Wall"), thick * 100.0), sec: Section::Rect { w: len, h: thick } };
            let start = [w.d[0] * mid - w.d[1] * w.across, w.d[1] * mid + w.d[0] * w.across, w.z[0]];
            let faces = if w.thick.is_some() { 2.0 } else { 1.0 };
            let covered = (w.points * spacing * spacing / (faces * len * height)).min(1.0);
            Member { role: Role::Wall, item, start, axis: [0.0, 0.0, 1.0], xdir: [w.d[0], w.d[1], 0.0], length: height, rms: w.rms, covered, outline: Vec::new(), alt: None }
        })
        .collect()
}

/// True when two walls are the same stretch of wall.
pub fn same_wall(a: &Member, b: &Member) -> bool {
    let (d, e) = (a.xdir, sub(b.start, a.start));
    let width = |m: &Member| if let Section::Rect { w, .. } = m.item.sec { w } else { 0.0 };
    a.role == Role::Wall && b.role == Role::Wall && dot(d, b.xdir).abs() > 0.99 && (e[1] * d[0] - e[0] * d[1]).abs() < 0.2
        && (e[0] * d[0] + e[1] * d[1]).abs() < 0.5 * width(a).max(width(b)) && e[2].abs() < 1.0
}

/// Cuts away what a wall shares with a larger one in its plane (Revit flags any overlap as two walls in one place):
/// the smaller loses the shared part along its length or its height, whichever leaves less of it uncovered, and goes
/// when nothing of 0.3 m is left. Returns how many walls were cut or removed. Openings of a cut wall are cleared.
/// shortcut: a wall overlapping only at a corner loses the whole strip, not just the corner; split it in two if it shows.
pub fn trim_walls(members: &mut Vec<Member>) -> usize {
    let size = |m: &Member| if let Section::Rect { w, h } = m.item.sec { (w, h) } else { (0.0, 0.0) };
    let area = |m: &Member| size(m).0 * m.length;
    let (mut queue, mut done): (Vec<Member>, Vec<Member>) = std::mem::take(members).into_iter().partition(|m| m.role == Role::Wall);
    // the largest last, so it is taken first
    queue.sort_by(|a, b| area(a).total_cmp(&area(b)));
    let others = done.len();
    let mut cut = 0;
    'next: while let Some(m) = queue.pop() {
        for k in done[others..].iter() {
            let (d, e) = (k.xdir, sub(m.start, k.start));
            let ((wk, hk), (wm, hm)) = (size(k), size(&m));
            if dot(d, m.xdir).abs() < 0.996 || (e[1] * d[0] - e[0] * d[1]).abs() >= (hk + hm) / 2.0 {
                continue;
            }
            // along the larger wall and up, both measured from its start
            let (u, z) = (e[0] * d[0] + e[1] * d[1], e[2]);
            let (u0, u1, z0, z1) = (u - wm / 2.0, u + wm / 2.0, z, z + m.length);
            let (su, sz) = (u1.min(wk / 2.0) - u0.max(-wk / 2.0), z1.min(k.length) - z0.max(0.0));
            if su <= 0.001 || sz <= 0.001 {
                continue;
            }
            let along = su * (m.length - sz) <= sz * (wm - su);
            let pieces = if along { [(u0, -wk / 2.0, z0, z1), (wk / 2.0, u1, z0, z1)] } else { [(u0, u1, z0, 0.0), (u0, u1, k.length, z1)] };
            for (a, b, low, high) in pieces {
                if b - a < 0.3 || high - low < 0.3 {
                    continue;
                }
                let mut p = m.clone();
                let shift = (a + b) / 2.0 - u;
                // m.xdir may run against the larger wall's: move along d
                p.start = add(add(m.start, mul(d, shift)), [0.0, 0.0, low - z]);
                p.length = high - low;
                p.item.sec = Section::Rect { w: b - a, h: hm };
                p.outline.clear();
                queue.push(p);
            }
            cut += 1;
            continue 'next;
        }
        done.push(m);
    }
    *members = done;
    cut
}

/// True when `a` lies along `b`: parallel, on its axis, and over half of the shorter one's length shared.
pub fn same_run(a: &Member, b: &Member) -> bool {
    if dot(a.axis, b.axis).abs() < 0.98 {
        return false;
    }
    let off = |p: P3| {
        let t = dot(sub(p, b.start), b.axis);
        let q = sub(sub(p, b.start), mul(b.axis, t));
        dot(q, q).sqrt()
    };
    let t = |p: P3| dot(sub(p, b.start), b.axis);
    let end = add(a.start, mul(a.axis, a.length));
    let (t0, t1) = (t(a.start).min(t(end)), t(a.start).max(t(end)));
    let shared = (t1.min(b.length) - t0.max(0.0)).max(0.0);
    let mid = mul(add(a.start, end), 0.5);
    off(mid) < 0.5 * b.item.sec.diag() + 0.05 && shared > 0.5 * a.length.min(b.length)
}

/// True when a point (local coordinates) lies on a slab's top face: inside its outline, or its rectangle when it has none,
/// and within 5 cm of its level.
pub fn slab_contains(m: &Member, p: P3) -> bool {
    slab_over(m, p, 0.05)
}

/// `slab_contains` for a point up to `dz` above or below the slab's top.
pub fn slab_over(m: &Member, p: P3, dz: f64) -> bool {
    let Section::Rect { w, h } = m.item.sec else { return false };
    let d = [p[0] - m.start[0], p[1] - m.start[1]];
    let (t, s) = (d[0] * m.axis[0] + d[1] * m.axis[1], d[0] * m.xdir[0] + d[1] * m.xdir[1]);
    // the slab's start is the middle of its thickness: its top is half a thickness above
    if (p[2] - (m.start[2] + h / 2.0)).abs() >= dz {
        return false;
    }
    match m.outline.first() {
        Some(ring) if ring.len() >= 3 => inside_ring(ring, [t, s]) && !m.outline[1..].iter().any(|hole| inside_ring(hole, [t, s])),
        _ => t > 0.0 && t < m.length && s.abs() < w / 2.0,
    }
}

/// Even-odd point in polygon.
pub fn inside_ring(ring: &[[f64; 2]], p: [f64; 2]) -> bool {
    let mut inside = false;
    for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0] {
            inside = !inside;
        }
    }
    inside
}

/// True when `a` and `b` are the same element made twice: pipes, beams and columns along one another (`same_run`),
/// or slabs at one level of which most of the smaller lies on the other.
pub fn duplicate(a: &Member, b: &Member) -> bool {
    if a.role != b.role {
        return false;
    }
    match a.role {
        Role::Pipe | Role::Beam | Role::Column => same_run(a, b),
        Role::Slab => {
            // 12 x 12 samples over a's rectangle: the share that lies on b
            let Section::Rect { w, h } = a.item.sec else { return false };
            let n = 12;
            let hit = (0..n * n)
                .filter(|k| {
                    let (t, s) = (((k % n) as f64 + 0.5) / n as f64 * a.length, ((k / n) as f64 + 0.5) / n as f64 * w - w / 2.0);
                    let p = [0, 1].map(|c| a.start[c] + a.axis[c] * t + a.xdir[c] * s);
                    // only the samples that are on a itself count
                    slab_contains(a, [p[0], p[1], a.start[2] + h / 2.0]) && slab_contains(b, [p[0], p[1], a.start[2] + h / 2.0])
                })
                .count();
            let own = (0..n * n)
                .filter(|k| {
                    let (t, s) = (((k % n) as f64 + 0.5) / n as f64 * a.length, ((k / n) as f64 + 0.5) / n as f64 * w - w / 2.0);
                    let p = [0, 1].map(|c| a.start[c] + a.axis[c] * t + a.xdir[c] * s);
                    slab_contains(a, [p[0], p[1], a.start[2] + h / 2.0])
                })
                .count();
            own > 0 && hit as f64 > 0.8 * own as f64
        }
        // walls are put in one by one, by hand
        Role::Wall => false,
    }
}

impl Fitting {
    /// Where the axes of an elbow's two pipes cross: the tangent point plus the bend's tangent length along its direction.
    pub fn corner(&self) -> Option<P3> {
        let Fitting::Elbow { start, dir, centre, angle, .. } = self else { return None };
        let d = sub(*start, *centre);
        Some(add(*start, mul(*dir, dot(d, d).sqrt() * (angle / 2.0).tan())))
    }
}

/// Where the fittings join pipes: the end of every pipe piece they cover.
pub fn ports(f: &Fitting) -> Vec<P3> {
    match f {
        Fitting::Elbow { start, centre, normal, angle, .. } => {
            vec![*start, add(*centre, turn(sub(*start, *centre), *normal, *angle))]
        }
        Fitting::Tee { at, run_dir, branch_dir, reach, .. } => vec![add(*at, mul(*run_dir, *reach)), sub(*at, mul(*run_dir, *reach)), add(*at, mul(*branch_dir, *reach))],
    }
}

/// How much an element needs a look: 0 good, 1 check it, 2 poor. From how much of it the scan shows and how close
/// the points lie (the limits grow with the size); a slab's `covered` is only how rectangular it is, so it is not used.
/// A scan from one side shows at most about half of a section, so only well under that is weak.
pub fn grade(m: &Member) -> u8 {
    let limit = (0.02 * m.item.sec.diag()).max(0.015);
    let by_rms = if m.rms > 2.0 * limit { 2 } else if m.rms > limit { 1 } else { 0 };
    let (poor, weak) = match m.role {
        Role::Pipe => (0.25, 0.4),
        Role::Beam | Role::Column => (0.25, 0.35),
        // a wall seen over little of its face may be furniture, a car or a fence
        Role::Wall => (0.15, 0.3),
        Role::Slab => (0.0, 0.0),
    };
    by_rms.max(if m.covered < poor { 2 } else if m.covered < weak { 1 } else { 0 })
}

/// Makes an element that is all but vertical or level exactly so, turning it about its middle, when neither end moves
/// more than `max_shift`. A slab is flat already.
pub fn straighten(m: &mut Member, max_shift: f64) {
    if m.role == Role::Slab {
        return;
    }
    let level = (m.axis[0] * m.axis[0] + m.axis[1] * m.axis[1]).sqrt();
    let to = if level < 0.1 {
        [0.0, 0.0, m.axis[2].signum()]
    } else if m.axis[2].abs() < 0.1 {
        [m.axis[0] / level, m.axis[1] / level, 0.0]
    } else {
        return;
    };
    let half = m.length / 2.0;
    if half * dot(sub(to, m.axis), sub(to, m.axis)).sqrt() > max_shift {
        return;
    }
    let mid = add(m.start, mul(m.axis, half));
    (m.axis, m.start) = (to, sub(mid, mul(to, half)));
    m.xdir = unit(sub(m.xdir, mul(to, dot(m.xdir, to))));
}

/// The plan angle of a level element, `None` for a sloped or vertical one and for a slab.
fn heading(m: &Member) -> Option<f64> {
    if m.role == Role::Wall {
        // a wall stands: its run is across the section
        return Some(m.xdir[1].atan2(m.xdir[0]));
    }
    (m.role != Role::Slab && m.axis[2].abs() < 0.1).then(|| m.axis[1].atan2(m.axis[0]))
}

/// How far the element runs in plan.
fn run_length(m: &Member) -> f64 {
    match m.item.sec {
        Section::Rect { w, .. } if m.role == Role::Wall => w,
        _ => m.length,
    }
}

/// The turn from `a` to `b`, taking directions a right angle apart as the same: within ±45°.
fn quarter_turn(a: f64, b: f64) -> f64 {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    (b - a + FRAC_PI_4).rem_euclid(FRAC_PI_2) - FRAC_PI_4
}

/// The direction of the building's axes (radians, modulo a right angle): the one most of the level elements' length
/// follows. `None` when fewer than three, or less than 30 % of the length, agree within 1.5°.
pub fn building_axis<'a>(members: impl IntoIterator<Item = &'a Member>) -> Option<f64> {
    let level: Vec<(f64, f64)> = members.into_iter().filter_map(|m| Some((heading(m)?, run_length(m)))).collect();
    let total: f64 = level.iter().map(|e| e.1).sum();
    let near = |a: f64| level.iter().filter(move |e| quarter_turn(a, e.0).abs() < 1.5f64.to_radians());
    let (a, length) = level.iter().map(|e| (e.0, near(e.0).map(|f| f.1).sum::<f64>())).max_by(|x, y| x.1.total_cmp(&y.1))?;
    if near(a).count() < 3 || length < 0.3 * total {
        return None;
    }
    Some(a + near(a).map(|e| quarter_turn(a, e.0) * e.1).sum::<f64>() / length)
}

/// Turns a level element that runs nearly along or across the building's axes exactly onto them, about its middle,
/// when neither end moves more than `max_shift`. False when nothing changed.
pub fn align(m: &mut Member, axis: f64, max_shift: f64) -> bool {
    let Some(a) = heading(m) else { return false };
    let turn = quarter_turn(a, axis);
    let half = run_length(m) / 2.0;
    if turn.abs() < 1e-9 || turn.abs() > 1.5f64.to_radians() || half * turn.abs() > max_shift {
        return false;
    }
    let (s, c) = turn.sin_cos();
    let spin = |v: P3| [v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]];
    let mid = add(m.start, mul(m.axis, m.length / 2.0));
    (m.axis, m.xdir) = (spin(m.axis), spin(m.xdir));
    m.start = sub(mid, mul(m.axis, m.length / 2.0));
    true
}

/// True when an end of `m` sits at `port` of a fitting.
pub fn ends_at(m: &Member, port: P3) -> bool {
    let end = add(m.start, mul(m.axis, m.length));
    [m.start, end].iter().any(|&p| dot(sub(p, port), sub(p, port)) < 0.05 * 0.05)
}

/// The pipes of the run `from` belongs to: every pipe joined to it through elbows and tees, itself included, in order.
pub fn run_of(members: &[Member], fittings: &[Fitting], from: usize) -> Vec<usize> {
    let joined: Vec<Vec<usize>> = fittings.iter().map(|f| (0..members.len()).filter(|&i| members[i].role == Role::Pipe && ports(f).iter().any(|&p| ends_at(&members[i], p))).collect()).collect();
    let mut run = vec![from];
    let mut k = 0;
    while k < run.len() {
        let at = run[k];
        for group in joined.iter().filter(|g| g.contains(&at)) {
            for &i in group {
                if !run.contains(&i) {
                    run.push(i);
                }
            }
        }
        k += 1;
    }
    run.sort_unstable();
    run
}

/// How far the axes of `a` and `b` pass from each other, the point on `a`, and where both points lie along their axes.
fn meet(a: &Member, b: &Member) -> Option<(f64, P3, f64, f64)> {
    let w0 = sub(a.start, b.start);
    let (ab, ad, bd) = (dot(a.axis, b.axis), dot(a.axis, w0), dot(b.axis, w0));
    let den = 1.0 - ab * ab;
    if den < 1e-4 {
        return None;
    }
    let (ta, tb) = ((ab * bd - ad) / den, (bd - ab * ad) / den);
    let (pa, pb) = (add(a.start, mul(a.axis, ta)), add(b.start, mul(b.axis, tb)));
    Some((dot(sub(pa, pb), sub(pa, pb)).sqrt(), pa, ta, tb))
}

/// How far past its nearer end `m` the point at `t` along it lies (negative when inside the pipe), and whether that end is the start.
fn past_end(m: &Member, t: f64) -> (f64, bool) {
    if t < m.length / 2.0 {
        (-t, true)
    } else {
        (t - m.length, false)
    }
}

/// Joins the pipes that meet by themselves: an elbow where two pipes of one size come to a corner, a tee where a pipe
/// ends on the side of a larger or equal one. Pipe ends that already have a fitting are left alone, so running it
/// twice adds nothing. Only pipes `use_it` accepts are looked at. Returns the fittings made.
#[cfg(test)]
pub fn auto_connect(members: &mut [Member], fittings: &[Fitting], use_it: &dyn Fn(&Member) -> bool) -> Vec<Fitting> {
    auto_connect_if(members, fittings, use_it, &|_, _| true)
}

/// `auto_connect` that leaves out a fitting when `ok` refuses what it does to one of its pipes (before, after).
pub fn auto_connect_if(members: &mut [Member], fittings: &[Fitting], use_it: &dyn Fn(&Member) -> bool, ok: &dyn Fn(&Member, &Member) -> bool) -> Vec<Fitting> {
    let taken: Vec<P3> = fittings.iter().flat_map(ports).collect();
    // an end is busy when a fitting already covers it; ends made busy here are remembered by pipe and end
    let busy = |m: &Member, start: bool| {
        let e = if start { m.start } else { add(m.start, mul(m.axis, m.length)) };
        taken.iter().any(|p| dot(sub(*p, e), sub(*p, e)) < 0.015 * 0.015)
    };
    let mut used: Vec<(usize, bool)> = Vec::new();
    let mut made = Vec::new();
    let pipes: Vec<usize> = (0..members.len()).filter(|&i| members[i].role == Role::Pipe && use_it(&members[i])).collect();
    let mut elbows = Vec::new();
    let mut tees = Vec::new();
    for (x, &i) in pipes.iter().enumerate() {
        for &j in &pipes[x + 1..] {
            let (a, b) = (&members[i], &members[j]);
            let Some((gap, p, ta, tb)) = meet(a, b) else { continue };
            let (da, db) = (a.item.sec.diag(), b.item.sec.diag());
            if gap > 0.25 * da.min(db) + 0.03 {
                continue;
            }
            let (oa, sa) = past_end(a, ta);
            let (ob, sb) = past_end(b, tb);
            let ang = dot(a.axis, b.axis).abs().clamp(0.0, 1.0).acos();
            // elbow: both pipes come to the corner, about a bend's tangent length from it at most
            if a.item.name == b.item.name && ang.to_degrees() > 10.0 {
                let (u, _) = leaving(a, p);
                let (w, _) = leaving(b, p);
                let bend = std::f64::consts::PI - dot(u, w).clamp(-1.0, 1.0).acos();
                let reach = 1.5 * da * (bend / 2.0).tan() + 0.3 + da / 2.0;
                if bend.to_degrees() > 10.0 && bend.to_degrees() < 100.0 && oa > -0.05 && ob > -0.05 && oa < reach && ob < reach {
                    elbows.push((oa + ob, i, sa, j, sb, gap));
                    continue;
                }
            }
            // tee: one pipe's end near the side of the other, square to it (within 10 degrees): a tee at another angle is
            // not made, and the pipes are left as they are
            for (run, br, tr, ob, sb, dr, dbr) in [(i, j, ta, ob, sb, da, db), (j, i, tb, oa, sa, db, da)] {
                let side = tr > dr && tr < members[run].length - dr;
                if side && dbr <= dr + 0.001 && ob > -0.05 && ob < 0.4 + dr / 2.0 && dot(members[run].axis, members[br].axis).abs() < 0.17 {
                    tees.push((ob, run, br, sb, gap));
                }
            }
        }
    }
    elbows.sort_by(|a, b| a.0.total_cmp(&b.0));
    // a pipe is moved sideways to meet its fitting; that would pull away a fitting already at its other end
    for (_, i, sa, j, sb, gap) in elbows {
        if used.contains(&(i, sa)) || used.contains(&(j, sb)) || busy(&members[i], sa) || busy(&members[j], sb) {
            continue;
        }
        if gap / 2.0 > 0.01 && (used.contains(&(i, !sa)) || used.contains(&(j, !sb)) || busy(&members[i], !sa) || busy(&members[j], !sb)) {
            continue;
        }
        // a standard bend first; when that turns a pipe off its points, the bend the scan shows
        let tried = [true, false].into_iter().find_map(|square| {
            let (mut a, mut b) = (members[i].clone(), members[j].clone());
            let f = connect_as(&mut a, &mut b, square).ok()?;
            (ok(&members[i], &a) && ok(&members[j], &b)).then_some((a, b, f))
        });
        if let Some((a, b, f)) = tried {
            (members[i], members[j]) = (a, b);
            used.extend([(i, sa), (j, sb)]);
            made.push(f);
        }
    }
    tees.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, run, br, sb, gap) in tees {
        if used.contains(&(br, sb)) || busy(&members[br], sb) {
            continue;
        }
        if gap > 0.01 && (used.contains(&(br, !sb)) || busy(&members[br], !sb)) {
            continue;
        }
        let (mut a, mut b) = (members[run].clone(), members[br].clone());
        if let Ok(f) = connect(&mut a, &mut b) {
            // connect decides which of the two is the run; only accept the one we meant
            if matches!(&f, Fitting::Tee { run: r, .. } if r.name == members[run].item.name) && ok(&members[br], &b) {
                (members[run], members[br]) = (a, b);
                used.push((br, sb));
                made.push(f);
            }
        }
    }
    made
}

/// Settles a section placed by hand onto the points near it: within a few centimetres and degrees of where it is.
pub fn refine(sec: &Section, pts: &[P2], centre: P2, angle: f64, tol: f64) -> Option<Fit> {
    let near = window(pts, centre, 0.6 * sec.diag() + 3.0 * tol);
    if near.len() < 8 {
        return None;
    }
    let mut f = polish(sec, &near, evaluate(sec, &near, centre, angle, tol), tol);
    // each pass reaches a few degrees further; stop when it no longer helps
    for _ in 0..4 {
        let g = polish(sec, &near, f.clone(), tol);
        if g.loss >= f.loss - 1e-9 {
            break;
        }
        f = g;
    }
    Some(f).filter(|f| f.points >= 8)
}

/// The size of a family that fits the points best: each size is fitted and scored by its loss and coverage.
pub fn fit_best(family: Family, pts: &[P2], guess: P2, tol: f64) -> Option<(Item, Fit)> {
    // every size gets the cheap ICP; only the best one is polished
    let mut all: Vec<(Item, (Fit, Vec<P2>))> = family.items().into_iter().filter_map(|i| icp(&i.sec, pts, guess, tol).map(|r| (i, r))).collect();
    all.sort_by(|a, b| a.1 .0.score.total_cmp(&b.1 .0.score));
    // the runner-up and how much worse its score is: sizes that differ by a few mm are easy to mix up
    let alt = all.get(1).map(|(i, r)| (i.name.clone(), (r.0.score / all[0].1 .0.score.max(1e-9) - 1.0).max(0.0)));
    let (item, (coarse, near)) = all.into_iter().next()?;
    let mut f = polish(&item.sec, &near, coarse, tol);
    f.alt = alt;
    Some((item, f)).filter(|(_, f)| f.points >= 8)
}

/// The circle the click is on (or inside): of the circles through three points near `guess`, the one with the most
/// points within `tol` (RANSAC), then least squares on those points. For a pipe of any size; its diameter then picks
/// the catalogue pipe.
pub fn circle(pts: &[P2], guess: P2, reach: f64, tol: f64) -> Option<(P2, f64)> {
    use rand::{rngs::StdRng, Rng, SeedableRng};
    let mut near = window(pts, guess, reach);
    if near.len() > 4000 {
        let step = near.len() / 4000 + 1;
        near = near.into_iter().step_by(step).collect();
    }
    if near.len() < 8 {
        return None;
    }
    let through = |a: P2, b: P2, c: P2| -> Option<(P2, f64)> {
        let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
        if d.abs() < 1e-12 {
            return None;
        }
        let (a2, b2, c2) = (a[0] * a[0] + a[1] * a[1], b[0] * b[0] + b[1] * b[1], c[0] * c[0] + c[1] * c[1]);
        let x = (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d;
        let y = (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d;
        Some(([x, y], (a[0] - x).hypot(a[1] - y)))
    };
    let count = |c: P2, r: f64| near.iter().filter(|p| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs() < tol).count();
    let mut rng = StdRng::seed_from_u64(17);
    let mut best: Option<(usize, P2, f64)> = None;
    for _ in 0..3000 {
        let (a, b, c) = (near[rng.gen_range(0..near.len())], near[rng.gen_range(0..near.len())], near[rng.gen_range(0..near.len())]);
        let Some((c0, r)) = through(a, b, c) else { continue };
        // a pipe in reach, with the click on its wall or inside it
        if r < 2.0 * tol || r > reach || (guess[0] - c0[0]).hypot(guess[1] - c0[1]) > r + 3.0 * tol.max(0.02) {
            continue;
        }
        let n = count(c0, r);
        if best.map_or(true, |b| n > b.0) {
            best = Some((n, c0, r));
        }
    }
    let (_, mut c, mut r) = best?;
    // least squares on the points of that circle: x² + y² + A x + B y + C = 0
    for _ in 0..3 {
        let on: Vec<P2> = near.iter().copied().filter(|p| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs() < tol).collect();
        if on.len() < 8 {
            break;
        }
        let (mut m, mut rhs) = (nalgebra::Matrix3::<f64>::zeros(), nalgebra::Vector3::<f64>::zeros());
        for p in &on {
            let (x, y) = (p[0] - c[0], p[1] - c[1]);
            let row = nalgebra::Vector3::new(x, y, 1.0);
            m += row * row.transpose();
            rhs -= row * (x * x + y * y);
        }
        let Some(s) = m.lu().solve(&rhs) else { break };
        c = [c[0] - s.x / 2.0, c[1] - s.y / 2.0];
        r = (s.x * s.x / 4.0 + s.y * s.y / 4.0 - s.z).max(0.0).sqrt();
    }
    Some((c, r))
}

/// How far the element whose section sits at `centre`/`angle` in the cut `pl` runs along the cut's normal: from the
/// cut, both ways, while the scan keeps having points on the outline with gaps no longer than `gap`.
/// `keep` leaves out points (outside a section box).
pub fn extent(cloud: &Cloud, pl: &Plane, sec: &Section, centre: P2, angle: f64, tol: f64, gap: f64, keep: &dyn Fn(&[f32; 3]) -> bool) -> Option<(f64, f64)> {
    let step = 0.05;
    let reach = 0.6 * sec.diag() + tol;
    let (o, u, v, n) = ([pl.origin.x, pl.origin.y, pl.origin.z], [pl.u.x, pl.u.y, pl.u.z], [pl.v.x, pl.v.y, pl.v.z], [pl.n.x, pl.n.y, pl.n.z]);
    let mut hits: std::collections::HashMap<i64, u32> = Default::default();
    // only the cells around the line the section runs along
    let line = add(o, add(mul(u, centre[0]), mul(v, centre[1])));
    let cells = cloud.near_line(line.map(|c| c as f32), n.map(|c| c as f32), (reach * 1.5) as f32);
    for p in cells.into_iter().flatten().filter(|p| keep(&p.pos)) {
        let d = sub(p.pos.map(|c| c as f64), o);
        let q = [dot(d, u) - centre[0], dot(d, v) - centre[1]];
        if q[0].abs() > reach || q[1].abs() > reach {
            continue;
        }
        let q = rot(q, -angle);
        let c = sec.closest(q);
        if (q[0] - c[0]).hypot(q[1] - c[1]) < tol {
            *hits.entry((dot(d, n) / step).floor() as i64).or_default() += 1;
        }
    }
    let filled = |k: i64| hits.get(&k).copied().unwrap_or(0) >= 2;
    let max_gap = (gap / step).ceil() as i64;
    let walk = |dir: i64| {
        let (mut k, mut last, mut empty) = (0i64, None, 0);
        while empty <= max_gap && k.abs() < 20_000 {
            if filled(k) {
                last = Some(k);
                empty = 0;
            } else {
                empty += 1;
            }
            k += dir;
        }
        last
    };
    let (lo, hi) = (walk(-1)?, walk(1)?);
    Some((lo as f64 * step, (hi + 1) as f64 * step))
}

/// A member from a fit in the cut `pl`, running from `t0` to `t1` along the cut's normal.
pub fn member(role: Role, item: Item, f: &Fit, pl: &Plane, t0: f64, t1: f64) -> Member {
    let (o, u, v, n) = ([pl.origin.x, pl.origin.y, pl.origin.z], [pl.u.x, pl.u.y, pl.u.z], [pl.v.x, pl.v.y, pl.v.z], [pl.n.x, pl.n.y, pl.n.z]);
    let at = add(o, add(mul(u, f.centre[0]), mul(v, f.centre[1])));
    let (s, c) = f.angle.sin_cos();
    Member { role, item, start: add(at, mul(n, t0)), axis: n, xdir: add(mul(u, c), mul(v, s)), length: t1 - t0, rms: f.rms, covered: f.covered, outline: Vec::new(), alt: f.alt.clone() }
}

/// A wall clicked in a plan cut: the face nearest `guess` (a line through the points), the other face if the scan
/// saw it, the thickness from the catalogue nearest to the measured one, and the length along the face.
/// Returns the wall as a rectangle section (length across x, thickness across y) and its fit.
pub fn wall(pts: &[P2], guess: P2, tol: f64) -> Option<(Item, Fit)> {
    let near = window(pts, guess, 0.6);
    if near.len() < 10 {
        return None;
    }
    // the dominant line: the direction of most points within `tol` of a line through the nearest point
    let start = *near.iter().min_by(|a, b| (a[0] - guess[0]).hypot(a[1] - guess[1]).total_cmp(&(b[0] - guess[0]).hypot(b[1] - guess[1])))?;
    let along = |a: f64, p: P2, q: P2| (q[0] - p[0]) * a.cos() + (q[1] - p[1]) * a.sin();
    let across = |a: f64, p: P2, q: P2| -(q[0] - p[0]) * a.sin() + (q[1] - p[1]) * a.cos();
    let mut best = (0usize, 0.0);
    for k in 0..360 {
        let a = k as f64 * 0.5f64.to_radians();
        let c = near.iter().filter(|&&q| across(a, start, q).abs() < tol).count();
        if c > best.0 {
            best = (c, a);
        }
    }
    let mut a = best.1;
    // refine the face: least squares line through its points
    let face: Vec<P2> = near.iter().copied().filter(|&q| across(a, start, q).abs() < tol).collect();
    let m = face.len() as f64;
    let fc = face.iter().fold([0.0, 0.0], |s, p| [s[0] + p[0] / m, s[1] + p[1] / m]);
    let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
    for p in &face {
        let (x, y) = (p[0] - fc[0], p[1] - fc[1]);
        (sxx, syy, sxy) = (sxx + x * x, syy + y * y, sxy + x * y);
    }
    a = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    // the face's extent along the line, over the whole cut, from the clicked spot while gaps stay under 0.3 m
    let mut ts: Vec<f64> = pts.iter().filter(|&&q| across(a, fc, q).abs() < tol).map(|&q| along(a, fc, q)).collect();
    ts.sort_by(f64::total_cmp);
    let t_click = along(a, fc, guess);
    let i = ts.partition_point(|&t| t < t_click).min(ts.len().saturating_sub(1));
    let (mut lo, mut hi) = (i, i);
    while lo > 0 && ts[lo] - ts[lo - 1] < 0.3 {
        lo -= 1;
    }
    while hi + 1 < ts.len() && ts[hi + 1] - ts[hi] < 0.3 {
        hi += 1;
    }
    let (t0, t1) = (ts[lo], ts[hi]);
    if t1 - t0 < 0.3 {
        return None;
    }
    // the other face: the strongest parallel line 5 to 70 cm away, over the same stretch
    let mut offsets: Vec<f64> = pts
        .iter()
        .filter(|&&q| (t0..=t1).contains(&along(a, fc, q)))
        .map(|&q| across(a, fc, q))
        .filter(|d| d.abs() > 0.05 && d.abs() < 0.7)
        .collect();
    offsets.sort_by(f64::total_cmp);
    let mut other = None;
    let mut most = (t1 - t0) / 0.05 * 0.3; // a face, not a few stray points: at least a third of the length at 5 cm
    for (j, &d) in offsets.iter().enumerate() {
        let c = offsets[j..].iter().take_while(|&&e| e - d < 2.0 * tol).count() as f64;
        if c > most {
            most = c;
            other = Some(d + tol);
        }
    }
    // the side of the wall: towards the second face, else away from the click (the click is in the room)
    let side = match other {
        Some(d) => d.signum(),
        None => -across(a, fc, guess).signum(),
    };
    let measured = other.map(|d| d.abs());
    let items = Family::Wall.items();
    let item = match measured {
        Some(t) => items.into_iter().min_by(|x, y| {
            let th = |i: &Item| if let Section::Rect { h, .. } = i.sec { (h - t).abs() } else { f64::INFINITY };
            th(x).total_cmp(&th(y))
        })?,
        None => items.into_iter().find(|i| matches!(i.sec, Section::Rect { h, .. } if (h - 0.2).abs() < 1e-9))?,
    };
    let Section::Rect { h: thick, .. } = item.sec else { return None };
    let len = t1 - t0;
    let item = Item { name: item.name, sec: Section::Rect { w: len, h: thick } };
    let (s, c) = a.sin_cos();
    let mid = (t0 + t1) / 2.0;
    let off = side * thick / 2.0;
    let centre = [fc[0] + c * mid - s * off, fc[1] + s * mid + c * off];
    let rms = (face.iter().map(|&q| across(a, fc, q).powi(2)).sum::<f64>() / m).sqrt();
    let strips = ((len / 0.02).ceil() as usize).max(1);
    let mut seen = vec![false; strips];
    for &t in &ts[lo..=hi] {
        seen[(((t - ts[lo]) / 0.02) as usize).min(strips - 1)] = true;
    }
    let covered = seen.iter().filter(|&&b| b).count() as f64 / strips as f64;
    Some((item, Fit { centre, angle: a, rms, points: hi - lo + 1, covered, loss: 0.0, score: 0.0, alt: None }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::{rngs::StdRng, Rng, SeedableRng};

    /// Points on the outline of `sec` placed at `c`/`a`, only where the outline faces `view` (one scanner), with noise.
    fn scan(sec: &Section, c: P2, a: f64, view: P2, noise: f64, rng: &mut StdRng) -> Vec<P2> {
        let o = sec.outline();
        let mut pts = Vec::new();
        for i in 0..o.len() {
            let (p, q) = (o[i], o[(i + 1) % o.len()]);
            let len = (q[0] - p[0]).hypot(q[1] - p[1]);
            // the outward normal of a counter-clockwise edge
            let nrm = [(q[1] - p[1]) / len, -(q[0] - p[0]) / len];
            let nw = rot(nrm, a);
            if nw[0] * view[0] + nw[1] * view[1] <= 0.1 {
                continue;
            }
            for k in 0..(len / 0.004) as usize {
                let t = k as f64 * 0.004 / len;
                let w = rot([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t], a);
                pts.push([c[0] + w[0] + rng.gen_range(-noise..noise), c[1] + w[1] + rng.gen_range(-noise..noise)]);
            }
        }
        pts
    }

    #[test]
    fn walls_in_one_place_are_cut_back() {
        let wall = |x: f64, z: f64, w: f64, height: f64| Member { role: Role::Wall, item: Item { name: "W".into(), sec: Section::Rect { w, h: 0.2 } }, start: [x, 0.0, z], axis: [0.0, 0.0, 1.0], xdir: [1.0, 0.0, 0.0], length: height, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        // one above another with 0.3 m shared, one inside the first, one apart
        let mut v = vec![wall(0.0, 0.0, 8.0, 14.0), wall(0.0, 13.7, 6.0, 2.6), wall(1.0, 0.0, 3.0, 3.0), wall(20.0, 0.0, 3.0, 3.0)];
        assert_eq!(trim_walls(&mut v), 2);
        assert_eq!(v.len(), 3);
        let top = v.iter().find(|m| m.start[2] > 1.0).unwrap();
        assert!((top.start[2] - 14.0).abs() < 1e-9 && (top.length - 2.3).abs() < 1e-9, "{:?}", top);
        assert_eq!(trim_walls(&mut v), 0);
    }

    #[test]
    fn a_half_seen_heb_200_is_found_in_place_and_by_size() {
        let mut rng = StdRng::seed_from_u64(3);
        let heb = Family::Heb.items();
        let truth = heb.iter().find(|i| i.name == "HEB 200").unwrap();
        let (c, a) = ([2.0, 1.0], 0.3);
        let mut pts = scan(&truth.sec, c, a, [1.0, 0.6], 0.002, &mut rng);
        // clutter around it
        pts.extend((0..300).map(|_| [rng.gen_range(1.0..3.0), rng.gen_range(0.0..2.0)]));
        let f = fit(&truth.sec, &pts, [2.05, 1.05], 0.008).unwrap();
        assert!((f.centre[0] - c[0]).hypot(f.centre[1] - c[1]) < 0.004, "{f:?}");
        let da = (f.angle - a).rem_euclid(std::f64::consts::PI);
        assert!(da.min(std::f64::consts::PI - da) < 0.02, "{f:?}");
        assert!(f.rms < 0.003);
        let (item, f) = fit_best(Family::Heb, &pts, [2.05, 1.05], 0.008).unwrap();
        assert_eq!(item.name, "HEB 200");
        let (next, worse) = f.alt.unwrap();
        assert!(next != "HEB 200" && worse >= 0.0, "{next} {worse}");
    }

    /// a pipe of 0.2 m along y from -2 to 3 with a 0.3 m hole in it: a gap limit of 0.5 m runs through, 0.2 m stops
    #[test]
    fn the_length_follows_the_scan_across_small_gaps_only() {
        use super::super::contour::Plane;
        use super::super::cloud::Pt;
        let mut rng = StdRng::seed_from_u64(9);
        let mut points = Vec::new();
        for k in 0..500 {
            let y = -2.0 + k as f32 * 0.01;
            if (0.5..0.8).contains(&y) {
                continue;
            }
            for j in 0..40 {
                let a = j as f32 / 40.0 * std::f32::consts::TAU;
                points.push(Pt { pos: [0.1 * a.cos() + rng.gen_range(-0.002..0.002), y, 0.1 * a.sin()], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] });
            }
        }
        let cloud = Cloud { total: points.len() as u64, points, ..Default::default() };
        // the cut is the plane y = 0: u runs along x, v along z
        let pl = Plane { origin: nalgebra::Vector3::zeros(), u: nalgebra::Vector3::x(), v: nalgebra::Vector3::z(), n: nalgebra::Vector3::y() };
        let sec = Section::Circle { d: 0.2 };
        let (t0, t1) = extent(&cloud, &pl, &sec, [0.0, 0.0], 0.0, 0.01, 0.5, &|_| true).unwrap();
        assert!((t0 + 2.0).abs() < 0.06 && (t1 - 3.0).abs() < 0.06, "{t0} {t1}");
        let (t0, t1) = extent(&cloud, &pl, &sec, [0.0, 0.0], 0.0, 0.01, 0.2, &|_| true).unwrap();
        assert!((t0 + 2.0).abs() < 0.06 && (t1 - 0.5).abs() < 0.06, "{t0} {t1}");
    }

    #[test]
    fn the_axis_of_a_pipe_is_found_from_a_click_on_it() {
        let mut rng = StdRng::seed_from_u64(4);
        let ax = [0.8f64.cos(), 0.8f64.sin(), 0.0];
        let (x, y) = ([-ax[1], ax[0], 0.0], [0.0, 0.0, 1.0]);
        // 0.3 m pipe, 4 m long, seen on 220 degrees
        let pts: Vec<P3> = (0..6000)
            .map(|_| {
                let (t, a) = (rng.gen_range(0.0..4.0), rng.gen_range(-1.9..1.9f64));
                let r = 0.15 + rng.gen_range(-0.002..0.002);
                add(mul(ax, t), add(mul(x, r * a.cos()), mul(y, r * a.sin())))
            })
            .collect();
        let a = axis_at(&pts, add(mul(ax, 2.0), mul(x, 0.15))).unwrap();
        assert!(dot(a, ax).abs() > 3f64.to_radians().cos(), "{a:?}");
        // a flat wall has no axis
        let wall: Vec<P3> = (0..3000).map(|_| [rng.gen_range(0.0..2.0), 0.0, rng.gen_range(0.0..2.0)]).collect();
        assert!(axis_at(&wall, [1.0, 0.0, 1.0]).is_none());
    }

    #[test]
    fn a_floor_is_found_from_a_click_on_it() {
        let mut rng = StdRng::seed_from_u64(6);
        let a = 0.3f64;
        let (u, v) = ([a.cos(), a.sin(), 0.0], [-a.sin(), a.cos(), 0.0]);
        // a 6 x 4 m floor at z 1.0, a 15 cm gap across it, and a table 0.75 m above it
        let mut pts: Vec<P3> = (0..40000)
            .filter_map(|_| {
                let (s, t) = (rng.gen_range(0.0..6.0), rng.gen_range(0.0..4.0));
                ((s - 3.0f64).abs() > 0.075).then(|| add(add(mul(u, s), mul(v, t)), [0.0, 0.0, 1.0 + rng.gen_range(-0.003..0.003)]))
            })
            .collect();
        pts.extend((0..3000).map(|_| [rng.gen_range(1.0..2.0), rng.gen_range(1.0..2.0), 1.75]));
        let (c, dir, len, wid, _, plan) = slab(&pts, add(mul(u, 1.0), add(mul(v, 1.0), [0.0, 0.0, 1.0])), 0.01).unwrap();
        assert!((len - 6.0).abs() < 0.25 && (wid - 4.0).abs() < 0.25, "{len} {wid}");
        assert!(dot(dir, u).abs() > 0.99, "{dir:?}");
        assert!((c[2] - 1.0).abs() < 0.005);
        let mid = add(mul(u, 3.0), mul(v, 2.0));
        assert!((c[0] - mid[0]).hypot(c[1] - mid[1]) < 0.15, "{c:?}");
        // its outline is a few corners, not one per cell, and covers about the floor's 24 m2
        assert!(plan.len() == 1 && plan[0].len() <= 12 && (area(&plan[0]) - 24.0).abs() < 1.5, "{} {}", plan[0].len(), area(&plan[0]));
    }

    #[test]
    fn an_l_shaped_floor_keeps_its_notch() {
        let mut rng = StdRng::seed_from_u64(9);
        // 6 x 4 m with a 3 x 2 m corner missing: 18 m2
        let pts: Vec<P3> = (0..60000)
            .filter_map(|_| {
                let (x, y) = (rng.gen_range(0.0..6.0), rng.gen_range(0.0..4.0));
                (!(x > 3.0 && y > 2.0)).then(|| [x, y, 1.0 + rng.gen_range(-0.003..0.003)])
            })
            .collect();
        let (_, _, len, wid, _, plan) = slab(&pts, [1.0, 1.0, 1.0], 0.01).unwrap();
        assert!(len * wid > 22.0, "{len} {wid}");
        assert!(plan.len() == 1 && (area(&plan[0]) - 18.0).abs() < 1.0 && plan[0].len() >= 6 && plan[0].len() <= 8, "{} {}", plan[0].len(), area(&plan[0]));
    }

    #[test]
    fn cells_meeting_at_a_corner_still_make_a_clean_outline() {
        // two blocks touching at one corner, the case that made Revit refuse the floor
        let cells: std::collections::HashSet<(i64, i64)> = (0..10).flat_map(|i| (0..10).flat_map(move |j| [(i, j), (i + 10, j + 10)])).collect();
        let rings = smooth(&cell_outline(&cells, 0.1), 0.1);
        assert_eq!(rings.len(), 1);
        assert!(clean_rings(&rings));
        assert!(!clean_rings(&[vec![[0.0, 0.0], [1.0, 1.0], [1.0, 0.0], [0.0, 1.0]]]));
    }

    #[test]
    fn a_nearly_level_element_is_made_level_and_a_sloped_one_is_left() {
        let item = Item { name: "x".into(), sec: Section::Circle { d: 0.2 } };
        let mut m = Member { role: Role::Pipe, item, start: [0.0, 0.0, 1.0], axis: unit([1.0, 0.0, 0.002]), xdir: [0.0, 1.0, 0.0], length: 4.0, rms: 0.0, covered: 0.6, outline: Vec::new(), alt: None };
        let mut sloped = m.clone();
        straighten(&mut m, 0.01);
        assert!(m.axis[2] == 0.0 && (m.start[2] - 1.004).abs() < 1e-6, "{:?} {:?}", m.axis, m.start);
        sloped.axis = unit([1.0, 0.0, 0.05]);
        straighten(&mut sloped, 0.01);
        assert!(sloped.axis[2] > 0.04);
        assert_eq!(grade(&m), 0);
        m.covered = 0.45; // seen from one side: fine
        assert_eq!(grade(&m), 0);
        m.covered = 0.1;
        assert_eq!(grade(&m), 2);
    }

    #[test]
    fn elements_nearly_on_the_building_axes_are_put_on_them() {
        let item = Item { name: "x".into(), sec: Section::Circle { d: 0.2 } };
        let at = |deg: f64, length: f64| {
            let (s, c) = deg.to_radians().sin_cos();
            Member { role: Role::Pipe, item: item.clone(), start: [0.0; 3], axis: [c, s, 0.0], xdir: [0.0, 0.0, 1.0], length, rms: 0.0, covered: 0.6, outline: Vec::new(), alt: None }
        };
        let mut all = vec![at(30.0, 10.0), at(120.0, 8.0), at(210.0, 6.0), at(30.6, 2.0), at(73.0, 3.0)];
        let axis = building_axis(&all).unwrap();
        assert!(quarter_turn(axis, 30f64.to_radians()).abs() < 0.2f64.to_radians(), "{axis}");
        assert!(align(&mut all[3], axis, 0.05) && !align(&mut all[4], axis, 0.05));
        assert!(quarter_turn(heading(&all[3]).unwrap(), axis).abs() < 1e-9);
        assert!(building_axis(&all[3..]).is_none());
    }

    #[test]
    fn two_faces_make_one_wall_and_low_planes_none() {
        use crate::processing::detect::{Kind, Object, Shape};
        // a 4 m face at y = 0 and y = 0.3, and a 1.5 m high one (a car)
        let face = |y: f32, h: f32| Object { kind: Kind::Wall, shape: Shape::Plane { corners: [[0.0, y, 0.0], [4.0, y, 0.0], [4.0, y, h], [0.0, y, h]] }, points: 500, rms: 0.01 };
        let walls = detected_walls(&[face(0.0, 3.0), face(0.3, 3.0), face(5.0, 1.5)], [10.0, 20.0, 0.0], 0.2, 0.1);
        assert_eq!(walls.len(), 1);
        let w = &walls[0];
        let Section::Rect { w: len, h } = w.item.sec else { panic!() };
        assert!((len - 4.0).abs() < 1e-6 && (h - 0.3).abs() < 1e-6 && (w.length - 3.0).abs() < 1e-6, "{len} {h} {}", w.length);
        assert!((w.start[0] - 12.0).abs() < 1e-6 && (w.start[1] - 20.15).abs() < 1e-6, "{:?}", w.start);
        assert!(same_wall(w, w));
    }

    #[test]
    fn a_stair_opening_in_a_floor_is_a_hole() {
        let mut rng = StdRng::seed_from_u64(10);
        // 6 x 4 m with a 2 x 1 m opening in the middle: 22 m2
        let pts: Vec<P3> = (0..80000)
            .filter_map(|_| {
                let (x, y) = (rng.gen_range(0.0..6.0), rng.gen_range(0.0..4.0));
                (!((2.0..4.0).contains(&x) && (1.5..2.5).contains(&y))).then(|| [x, y, 1.0 + rng.gen_range(-0.003..0.003)])
            })
            .collect();
        let (.., plan) = slab(&pts, [1.0, 1.0, 1.0], 0.01).unwrap();
        assert_eq!(plan.len(), 2, "{}", plan.len());
        assert!((area(&plan[0]) + area(&plan[1]) - 22.0).abs() < 1.0, "{} {}", area(&plan[0]), area(&plan[1]));
        assert!(area(&plan[1]) < 0.0);
    }

    #[test]
    fn a_section_dropped_near_its_points_snaps_onto_them() {
        let mut rng = StdRng::seed_from_u64(8);
        let hea = Family::Hea.items().into_iter().find(|i| i.name == "HEA 140").unwrap();
        let (c, a) = ([0.5, 0.2], 0.0);
        let pts = scan(&hea.sec, c, a, [1.0, 0.3], 0.002, &mut rng);
        let f = refine(&hea.sec, &pts, [0.53, 0.175], 3f64.to_radians(), 0.008).unwrap();
        assert!((f.centre[0] - c[0]).hypot(f.centre[1] - c[1]) < 0.003, "{f:?}");
        assert!(f.angle.abs() < 0.6f64.to_radians(), "{f:?}");
    }

    fn pipe(start: P3, axis: P3, length: f64) -> Member {
        let it = Family::Pipe.items().into_iter().find(|i| i.name == "DN200").unwrap();
        Member { role: Role::Pipe, item: it, start, axis: unit(axis), xdir: [0.0, 0.0, 1.0], length, rms: 0.0, covered: 0.0, outline: Vec::new(), alt: None }
    }

    fn dn(n: &str) -> Item {
        Family::Pipe.items().into_iter().find(|i| i.name == n).unwrap()
    }
    fn run(start: P3, axis: P3, length: f64) -> Member {
        Member { item: dn("DN200"), ..pipe(start, axis, length) }
    }

    #[test]
    fn pipes_that_meet_are_joined_once() {
        // an L: the pipes stop a little short of the corner, as a scan leaves them
        let mut l = vec![run([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.9), run([0.05, 0.1, 0.0], [0.0, 1.0, 0.0], 4.0)];
        let f = auto_connect(&mut l, &[], &|_| true);
        assert!(f.len() == 1 && matches!(f[0], Fitting::Elbow { .. }), "{f:?}");
        // a second run adds nothing: the ends now sit on the fitting
        assert!(auto_connect(&mut l, &f, &|_| true).is_empty());
        // an 88 degree corner becomes a 90 degree elbow, the shorter pipe turning about the corner
        let item = Family::Pipe.items().into_iter().find(|i| i.name == "DN200").unwrap();
        let tilt = 2f64.to_radians();
        let (mut x, mut y) = (
            Member { role: Role::Pipe, item: item.clone(), start: [-5.0, 0.0, 0.0], axis: [1.0, 0.0, 0.0], xdir: [0.0, 0.0, 1.0], length: 5.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None },
            Member { role: Role::Pipe, item, start: [0.0, 0.0, 0.0], axis: [tilt.sin(), tilt.cos(), 0.0], xdir: [0.0, 0.0, 1.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None },
        );
        let Ok(Fitting::Elbow { angle, .. }) = connect(&mut x, &mut y) else { panic!() };
        assert!((angle.to_degrees() - 90.0).abs() < 1e-6 && x.axis == [1.0, 0.0, 0.0], "{} {:?}", angle.to_degrees(), x.axis);
        // a fitting that is refused is not made, and the pipes stay as they were
        let mut keep = l.clone();
        assert!(auto_connect_if(&mut keep, &[], &|_| true, &|_, _| false).is_empty());
        assert_eq!(format!("{keep:?}"), format!("{l:?}"));
        // a T: the branch stops 4 cm short of the run
        let mut t = vec![run([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0), run([0.0, 3.0, 0.0], [0.0, -1.0, 0.0], 2.96)];
        let f = auto_connect(&mut t, &[], &|_| true);
        assert!(f.len() == 1 && matches!(f[0], Fitting::Tee { .. }), "{f:?}");
        assert!(auto_connect(&mut t, &f, &|_| true).is_empty());
        // far apart, parallel, or of different sizes at a corner: nothing
        let mut far = vec![run([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0), run([3.0, 1.0, 0.0], [0.0, 1.0, 0.0], 4.0)];
        assert!(auto_connect(&mut far, &[], &|_| true).is_empty());
        let mut par = vec![run([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0), run([0.0, 0.4, 0.0], [1.0, 0.0, 0.0], 4.0)];
        assert!(auto_connect(&mut par, &[], &|_| true).is_empty());
        let mut odd = vec![run([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 5.0), Member { item: dn("DN100"), ..pipe([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 4.0) }];
        assert!(auto_connect(&mut odd, &[], &|_| true).is_empty());
    }

    #[test]
    fn a_detected_pipe_that_lies_on_a_modelled_one_is_the_same_run() {
        let a = run([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0);
        assert!(same_run(&run([1.0, 0.01, 0.0], [1.0, 0.0, 0.0], 6.0), &a));
        assert!(!same_run(&run([1.0, 0.5, 0.0], [1.0, 0.0, 0.0], 6.0), &a));
        assert!(!same_run(&run([20.0, 0.0, 0.0], [1.0, 0.0, 0.0], 6.0), &a));
        assert!(!same_run(&run([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 6.0), &a));
    }

    #[test]
    fn two_pipes_meeting_at_a_corner_get_an_elbow() {
        // one along x ending at the origin, one along y starting there
        let (mut a, mut b) = (pipe([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 5.0), pipe([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 4.0));
        let Fitting::Elbow { start, centre, normal, angle, .. } = connect(&mut a, &mut b).unwrap() else { panic!() };
        let r = 1.5 * 0.2191;
        assert!((angle - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        // the pipes stop where the bend starts, one radius from the corner
        assert!((a.length - (5.0 - r)).abs() < 1e-9 && (b.length - (4.0 - r)).abs() < 1e-9, "{} {}", a.length, b.length);
        assert!((b.start[1] - r).abs() < 1e-9);
        // the arc goes from a's end to b's start
        let end = add(centre, turn(sub(start, centre), normal, angle));
        assert!(dot(sub(end, b.start), sub(end, b.start)) < 1e-12, "{end:?}");
    }

    #[test]
    fn a_pipe_running_into_another_gets_a_tee() {
        let mut run = pipe([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0);
        // the branch stops 3 cm short of the run's axis, as a scan leaves it
        let mut branch = pipe([0.0, 3.0, 0.02], [0.0, -1.0, 0.0], 2.97);
        let Fitting::Tee { at, branch_dir, reach, .. } = connect(&mut run, &mut branch).unwrap() else { panic!() };
        assert!(at[0].abs() < 1e-9 && at[1].abs() < 1e-9);
        assert!((branch_dir[1] - 1.0).abs() < 1e-9);
        // the branch now ends on the side of the tee
        let end = add(branch.start, mul(branch.axis, branch.length));
        assert!((end[1] - reach).abs() < 1e-9, "{end:?}");
        assert!((run.length - 10.0).abs() < 1e-12);
    }

    #[test]
    fn only_a_square_branch_gets_an_automatic_tee() {
        let tee_for = |axis: P3| {
            let mut m = vec![pipe([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0), pipe([0.0, 3.0, 0.0], axis, 2.97)];
            // the branch comes down onto the run: axis points back towards it
            auto_connect(&mut m, &[], &|_| true).len()
        };
        assert_eq!(tee_for([0.0, -1.0, 0.0]), 1);
        // 45 degrees is not square: no tee, the pipes stay as they are
        assert_eq!(tee_for([0.7071, -0.7071, 0.0]), 0);
    }

    #[test]
    fn a_channel_is_turned_the_right_way_round() {
        let mut rng = StdRng::seed_from_u64(5);
        let upn = Family::Upn.items().into_iter().find(|i| i.name == "UPN 200").unwrap();
        let (c, a) = ([0.0, 0.0], 2.0);
        let mut pts = scan(&upn.sec, c, a, [0.0, 1.0], 0.001, &mut rng);
        pts.extend(scan(&upn.sec, c, a, [0.0, -1.0], 0.001, &mut rng));
        let f = fit(&upn.sec, &pts, [0.02, -0.03], 0.006).unwrap();
        let da = (f.angle - a).rem_euclid(std::f64::consts::TAU);
        assert!(da.min(std::f64::consts::TAU - da) < 0.02, "{f:?}");
    }

    #[test]
    fn a_pipe_seen_from_one_side_gives_its_nominal_size() {
        let mut rng = StdRng::seed_from_u64(9);
        let d = 0.1683; // DN150
        let pts: Vec<P2> = (0..400).map(|k| (k as f64 / 400.0 * 3.4 - 1.7).sin_cos()).map(|(s, c)| [5.0 + c * d / 2.0 + rng.gen_range(-0.0015..0.0015), 2.0 + s * d / 2.0 + rng.gen_range(-0.0015..0.0015)]).collect();
        let (c, r) = circle(&pts, [5.05, 2.0], 0.4, 0.005).unwrap();
        assert!((c[0] - 5.0).abs() < 0.003 && (c[1] - 2.0).abs() < 0.003, "{c:?}");
        assert_eq!(super::super::catalog::nearest_pipe(2.0 * r).unwrap().name, "DN150");
    }

    #[test]
    fn a_wall_with_both_faces_gets_its_thickness() {
        let mut rng = StdRng::seed_from_u64(1);
        let mut pts = Vec::new();
        for k in 0..1000 {
            let x = k as f64 * 0.004;
            pts.push([x, 0.0 + rng.gen_range(-0.002..0.002)]);
            pts.push([x, 0.25 + rng.gen_range(-0.002..0.002)]);
        }
        let (item, f) = wall(&pts, [1.5, -0.3], 0.01).unwrap();
        let Section::Rect { w, h } = item.sec else { panic!() };
        assert!((h - 0.25).abs() < 1e-9, "{item:?}");
        assert!((w - 4.0).abs() < 0.02, "{w}");
        assert!((f.centre[1] - 0.125).abs() < 0.01, "{f:?}");
    }
}

#[cfg(test)]
mod on_a_real_scan {
    use super::super::catalog::nearest_pipe;
    use super::super::contour::{slice, Plane};
    use super::super::detect::Shape;
    use super::*;
    use std::sync::atomic::AtomicBool;

    /// Cuts across each detected pipe of a local scan and places the catalogue pipe there by "clicking" next to it.
    /// `cargo test --release real_scan -- --ignored --nocapture` with POINTLOOM_SCAN set to an .e57/.las file.
    #[test]
    #[ignore]
    fn real_scan_pipes_placed_from_a_click() {
        let Ok(path) = std::env::var("POINTLOOM_SCAN") else { return };
        let never = AtomicBool::new(false);
        let cloud = Cloud::load(&[path.into()], &never, &|_, _| {}).unwrap();
        let d = super::super::detect(&cloud, super::super::Quality::Normal, &never, &|_, _| {}).unwrap();
        for o in d.objects.iter() {
            let Shape::Pipe { a, b, r } = o.shape else { continue };
            let (a, b) = (a.map(|c| c as f64), b.map(|c| c as f64));
            let ax = { let v = sub(b, a); let l = dot(v, v).sqrt(); mul(v, 1.0 / l) };
            if ax[2].abs() > 0.3 { continue; }
            let mid = mul(add(a, b), 0.5);
            // a scanned point on the pipe near its middle, in survey coordinates: a click for the 3D view
            if let Some(q) = cloud.points.iter().map(|p| p.pos.map(|c| c as f64)).find(|q| {
                let d = sub(*q, mid);
                let t = dot(d, ax);
                t.abs() < 0.3 && ((dot(d, d) - t * t).sqrt() - r as f64).abs() < 0.01
            }) {
                println!("pick {:.3},{:.3},{:.3}", q[0] + cloud.origin[0], q[1] + cloud.origin[1], q[2] + cloud.origin[2]);
            }
            let ang = ax[1].atan2(ax[0]);
            let n = [ang.cos(), ang.sin(), 0.0];
            let pl = Plane::facade(ang.to_degrees(), dot(mid, n));
            let pts: Vec<P2> = slice(&cloud, &pl, 0.025).iter().map(|q| [q[0] as f64, q[1] as f64]).collect();
            let rel = sub(mid, [pl.origin.x, pl.origin.y, pl.origin.z]);
            let at = [dot(rel, [pl.u.x, pl.u.y, pl.u.z]) + 0.6 * r as f64, dot(rel, [pl.v.x, pl.v.y, pl.v.z])];
            let tol = 0.015;
            let Some((c, rr)) = circle(&pts, at, 1.0, tol) else { println!("D{:.0}: no circle at the click", r * 2000.0); continue };
            let it = nearest_pipe(2.0 * rr).unwrap_or(Item { name: format!("D{:.0}", 2000.0 * rr), sec: Section::Circle { d: 2.0 * rr } });
            let Some(f) = fit(&it.sec, &pts, c, tol) else { continue };
            let ext = extent(&cloud, &pl, &it.sec, f.centre, f.angle, tol, 0.5, &|_| true);
            println!(
                "detected D{:.0} len {:.2}  ->  {} (circle D{:.0})  rms {:.1} mm  covered {:.0} %  extent {:?}",
                r * 2000.0,
                dot(sub(b, a), ax),
                it.name,
                rr * 2000.0,
                f.rms * 1000.0,
                f.covered * 100.0,
                ext.map(|(t0, t1)| format!("{:.2} m", t1 - t0))
            );
        }
    }
}

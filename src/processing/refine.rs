//! Measures every detected plane and pipe again on all the loaded points. Detection runs on points thinned to a few
//! centimetres, which is enough to find things but not to size them.
use super::detect::{f, pick, rectangle, v, Object, Shape};
use super::surface::Node;
use super::Cloud;
use nalgebra::{Matrix3, Matrix5, SymmetricEigen, Vector3, Vector5};
use rayon::prelude::*;
use std::collections::HashMap;

type V = Vector3<f64>;
type Cell = [i32; 3];

fn cell_of(p: [f32; 3], s: f32) -> Cell {
    p.map(|v| (v / s).floor() as i32)
}

/// The points of the cloud in or next to a thinned point that detection gave to object `id`.
fn points_of(cloud: &Cloud, owner: &HashMap<Cell, u32>, id: u32, lo: [f32; 3], hi: [f32; 3], s: f32) -> Vec<Node> {
    let mine = |p: [f32; 3]| {
        let c = cell_of(p, s);
        (0..27).any(|i| owner.get(&[c[0] + i % 3 - 1, c[1] + i / 3 % 3 - 1, c[2] + i / 9 - 1]) == Some(&id))
    };
    let (lo, hi) = (lo.map(|x| x - 2.0 * s), hi.map(|x| x + 2.0 * s));
    cloud
        .near_box(lo, hi)
        .into_iter()
        .flatten()
        .filter(|p| (0..3).all(|k| p.pos[k] >= lo[k] && p.pos[k] <= hi[k]) && mine(p.pos))
        .map(|p| Node { pos: p.pos, rgb: p.rgb, n: [0.0; 3] })
        .collect()
}

/// The next band: 2.5 standard deviations, estimated from the median distance so that stray points do not widen it.
fn narrowed(mut dist: Vec<f64>, widest: f64) -> f64 {
    let mid = dist.len() / 2;
    let median = *dist.select_nth_unstable_by(mid, f64::total_cmp).1;
    (2.5 * 1.4826 * median).clamp(0.003, widest)
}

/// Plane fit in which a point counts less the farther it is (Tukey's biweight), so that what stands on or beside the
/// surface does not pull it. `None` with too few points in the band.
fn weighted_plane(pts: &[Node], c: V, n: V, band: f64) -> Option<(V, V)> {
    let (mut sum, mut mean, mut count) = (0.0, V::zeros(), 0);
    let weight = |p: V| {
        let t = (p - c).dot(&n) / band;
        (t.abs() < 1.0).then(|| (1.0 - t * t).powi(2))
    };
    for p in pts {
        if let Some(w) = weight(v(p.pos)) {
            (sum, mean, count) = (sum + w, mean + v(p.pos) * w, count + 1);
        }
    }
    if count < 100 {
        return None;
    }
    mean /= sum;
    let mut m = Matrix3::zeros();
    for p in pts {
        if let Some(w) = weight(v(p.pos)) {
            let d = v(p.pos) - mean;
            m += d * d.transpose() * w;
        }
    }
    let e = SymmetricEigen::new(m);
    Some((mean, e.eigenvectors.column(e.eigenvalues.imin()).into_owned()))
}

/// Fits the plane again, the band narrowing onto the scanned surface, then its rectangle and scatter.
fn plane(o: &mut Object, pts: &[Node], tol: f64) {
    let Shape::Plane { corners: k } = o.shape else { return };
    let n0 = (v(k[1]) - v(k[0])).cross(&(v(k[3]) - v(k[0]))).normalize();
    let c0 = (v(k[0]) + v(k[2])) * 0.5;
    let (mut c, mut n, mut band) = (c0, n0, tol);
    // 12 mm is about three times the noise of a terrestrial scanner
    let narrowest = 0.012;
    for _ in 0..12 {
        let Some(next) = weighted_plane(pts, c, n, band) else { break };
        (c, n) = next;
        band = (band * 0.8).max(narrowest);
    }
    // a fit that turned away has locked onto something else
    if n.dot(&n0).abs() < 0.995 || (c - c0).dot(&n0).abs() > tol {
        return;
    }
    let on: Vec<u32> = (0..pts.len() as u32).filter(|&i| (v(pts[i as usize].pos) - c).dot(&n).abs() <= (2.0 * narrowest).min(tol)).collect();
    if on.len() < 100 {
        return;
    }
    let rms = (on.iter().map(|&i| (v(pts[i as usize].pos) - c).dot(&n).powi(2)).sum::<f64>() / on.len() as f64).sqrt();
    let (corners, ..) = rectangle(pts, &on, c, n);
    (o.shape, o.rms) = (Shape::Plane { corners }, rms as f32);
}

/// Robust geometric fit of the cylinder (Gauss-Newton on the distances to its wall). Unlike the circle fit used to
/// find it, it does not shrink the radius of a pipe seen from one side.
fn pipe(o: &mut Object, pts: &[Node], tol: f64) {
    let Shape::Pipe { a, b, r: r0 } = o.shape else { return };
    let (mut d, mut c, mut r) = ((v(b) - v(a)).normalize(), (v(a) + v(b)) * 0.5, r0 as f64);
    let start = (c, r);
    let radial = |p: &Node, c: V, d: V| {
        let q = v(p.pos) - c;
        let t = q.dot(&d);
        (q - d * t, t)
    };
    let mut band = tol;
    for _ in 0..12 {
        let res: Vec<f64> = pts.iter().map(|p| radial(p, c, d).0.norm() - r).filter(|e| e.abs() <= band).map(f64::abs).collect();
        if res.len() < 100 {
            return;
        }
        let e1 = d.cross(&if d.x.abs() < 0.9 { V::x() } else { V::y() }).normalize();
        let e2 = d.cross(&e1);
        let (mut jj, mut je) = (Matrix5::zeros(), Vector5::zeros());
        for p in pts {
            let (q, t) = radial(p, c, d);
            let len = q.norm();
            let e = len - r;
            if e.abs() > band || len < 1e-9 {
                continue;
            }
            let (u1, u2) = (q.dot(&e1) / len, q.dot(&e2) / len);
            let j = Vector5::new(-u1, -u2, -t * u1, -t * u2, -1.0);
            jj += j * j.transpose();
            je += j * e;
        }
        let Some(x) = jj.cholesky().map(|m| m.solve(&-je)) else { return };
        c += e1 * x[0] + e2 * x[1];
        d = (d + e1 * x[2] + e2 * x[3]).normalize();
        r += x[4];
        band = narrowed(res, tol);
    }
    // a fit that wandered off has locked onto something else
    let moved = c - start.0;
    if (r - start.1).abs() > 0.2 * start.1 + 0.01 || (moved - d * moved.dot(&d)).norm() > 0.25 * start.1 + 0.01 {
        return;
    }
    let (mut along, mut sq) = (Vec::new(), 0.0);
    for p in pts {
        let (q, t) = radial(p, c, d);
        let e = q.norm() - r;
        if e.abs() <= band {
            along.push(t);
            sq += e * e;
        }
    }
    if along.len() < 100 {
        return;
    }
    along.sort_by(f64::total_cmp);
    let (t0, t1) = (pick(&along, 0.002), pick(&along, 0.998));
    o.rms = (sq / along.len() as f64).sqrt() as f32;
    o.shape = Shape::Pipe { a: f(c + d * t0), b: f(c + d * t1), r: r as f32 };
}

/// `label` holds for each thinned point the object it belongs to, as its index + 2.
pub(super) fn refine(cloud: &Cloud, thin: &[Node], s: f32, label: &[u32], objs: &mut [Object]) {
    let mut owner: HashMap<Cell, u32> = HashMap::new();
    let mut boxes = vec![([f32::MAX; 3], [f32::MIN; 3]); objs.len()];
    for (p, &l) in thin.iter().zip(label) {
        if l < 2 {
            continue;
        }
        owner.insert(cell_of(p.pos, s), l);
        let (lo, hi) = &mut boxes[l as usize - 2];
        for k in 0..3 {
            (lo[k], hi[k]) = (lo[k].min(p.pos[k]), hi[k].max(p.pos[k]));
        }
    }
    objs.par_iter_mut().zip(boxes).enumerate().for_each(|(i, (o, (lo, hi)))| {
        let pts = points_of(cloud, &owner, i as u32 + 2, lo, hi, s);
        match o.shape {
            Shape::Plane { .. } => plane(o, &pts, (s as f64 * 0.7).max(0.015)),
            Shape::Pipe { .. } => pipe(o, &pts, (s as f64).max(0.01)),
        }
    });
}

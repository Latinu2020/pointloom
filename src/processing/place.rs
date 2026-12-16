//! Puts catalogue elements on a scan: the one under a click, and in a batch every steel profile or slab the scan has.
//! Both go through the same code, so a batch finds what a click would.
use super::catalog::{nearest_pipe, Family, Item, Section};
use super::cloud::Cloud;
use super::contour::Plane;
use super::fit::{self, Member, Role};
use nalgebra::Vector3;
use rayon::prelude::*;
use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};

/// Why nothing was placed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Why {
    /// the patch is flat: the direction of the element cannot be told from the normals
    Flat,
    /// the section does not fit the points there
    NoFit,
    /// the section does not continue along the scan
    NoExtent,
}

/// What to place and how.
pub struct Spec<'a> {
    pub family: Family,
    /// a size of the family; None picks the best fitting one
    pub size: Option<usize>,
    /// the element's direction; None finds it from the surface normals
    pub axis: Option<[f64; 3]>,
    pub tol: f64,
    /// the longest gap the element may have in the scan and still be one
    pub gap: f64,
    /// the least share of the outline the points must cover for the fit to count (a click takes any, a batch asks more)
    pub min_cover: f64,
    /// points outside a section box are left out
    pub keep: &'a (dyn Fn(&[f32; 3]) -> bool + Sync),
}

/// A cut across `n` through `o`, whose x and y axes are chosen so that z is up (or y when `n` is nearly vertical).
pub fn across(o: [f64; 3], n: [f64; 3]) -> Plane {
    let n = Vector3::from(n).normalize();
    let up = if n.z.abs() < 0.9 { Vector3::z() } else { Vector3::y() };
    let v = (up - n * up.dot(&n)).normalize();
    Plane { origin: Vector3::from(o), u: v.cross(&n), v, n }
}

/// The points within `half` of the plane, in its axes, that `keep` accepts.
pub fn slice(cloud: &Cloud, pl: &Plane, half: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Vec<[f32; 2]> {
    let f = |v: Vector3<f64>| [v.x as f32, v.y as f32, v.z as f32];
    let (o, u, v, n) = (f(pl.origin), f(pl.u), f(pl.v), f(pl.n));
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    cloud
        .near_plane(o, n, half as f32)
        .into_par_iter()
        .flat_map_iter(|c| c.iter())
        .filter(|p| keep(&p.pos))
        .filter_map(|p| {
            let d = [p.pos[0] - o[0], p.pos[1] - o[1], p.pos[2] - o[2]];
            ((dot(d, n) as f64).abs() <= half).then(|| [dot(d, u), dot(d, v)])
        })
        .collect()
}

/// The scan points within 0.6 m of `at` (a cube), that `keep` accepts.
fn around(cloud: &Cloud, at: [f64; 3], keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Vec<[f64; 3]> {
    let (lo, hi) = (at.map(|c| c as f32 - 0.61), at.map(|c| c as f32 + 0.61));
    cloud.near_box(lo, hi).into_iter().flatten().filter(|p| keep(&p.pos)).map(|p| p.pos.map(|c| c as f64)).filter(|p| (0..3).all(|k| (p[k] - at[k]).abs() < 0.6)).collect()
}

/// The cuts across a pipe at `n` places along it: each cut's plane and its points within `window` of the axis.
fn cuts(cloud: &Cloud, m: &Member, window: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Vec<(Plane, Vec<[f64; 2]>)> {
    let n = ((m.length / 0.5) as usize).clamp(4, 24);
    (0..n)
        .map(|i| {
            let at = [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length * (i as f64 + 0.5) / n as f64);
            let pl = across(at, m.axis);
            let reach = window as f32 * 1.5;
            let pts = cloud
                .near_box(at.map(|c| c as f32 - reach), at.map(|c| c as f32 + reach))
                .into_iter()
                .flatten()
                .filter(|p| keep(&p.pos))
                .filter_map(|p| {
                    let d = Vector3::new(p.pos[0] as f64, p.pos[1] as f64, p.pos[2] as f64) - pl.origin;
                    let q = [d.dot(&pl.u), d.dot(&pl.v)];
                    (d.dot(&pl.n).abs() <= 0.02 && q[0].hypot(q[1]) <= window).then_some(q)
                })
                .collect();
            (pl, pts)
        })
        .collect()
}

/// How well the scan shows pipe `m`: the rms (m) of the points near its surface, and the share of its circumference
/// that has points on it (a scan from one side shows at most half), the middle value over the cuts.
pub fn pipe_quality(cloud: &Cloud, m: &Member, tol: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> (f64, f64) {
    let r = m.item.sec.diag() / 2.0;
    let (mut sum, mut count) = (0.0, 0usize);
    let mut shares: Vec<f64> = Vec::new();
    for (_, pts) in cuts(cloud, m, r + 0.08, keep) {
        let mut seen = [false; 36];
        for q in pts {
            let off = q[0].hypot(q[1]) - r;
            if off.abs() < 0.06 {
                sum += off * off;
                count += 1;
            }
            if off.abs() < (2.0 * tol).max(0.015) {
                seen[((q[1].atan2(q[0]) / std::f64::consts::TAU + 0.5) * 36.0) as usize % 36] = true;
            }
        }
        shares.push(seen.iter().filter(|s| **s).count() as f64 / 36.0);
    }
    shares.sort_by(f64::total_cmp);
    ((sum / count.max(1) as f64).sqrt(), shares.get(shares.len() / 2).copied().unwrap_or(0.0))
}

/// Fits a detected pipe again from circles on cuts along it: its axis goes through their centres and its size is
/// their middle radius. The new fit is kept only when the points lie closer to it; `rms` and `covered` are then measured.
pub fn refit_pipe(cloud: &Cloud, m: &mut Member, tol: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) {
    let r0 = m.item.sec.diag() / 2.0;
    let before = pipe_quality(cloud, m, tol, keep);
    let (mut centres, mut radii) = (Vec::new(), Vec::new());
    for (pl, pts) in cuts(cloud, m, 1.25 * r0 + 0.08, keep) {
        let Some((c, r)) = fit::circle(&pts, [0.0, 0.0], 1.25 * r0 + 0.08, tol) else { continue };
        if (r - r0).abs() < 0.15 * r0 + 0.02 && c[0].hypot(c[1]) < 0.2 * r0 + 0.05 {
            centres.push(pl.origin + pl.u * c[0] + pl.v * c[1]);
            radii.push(r);
        }
    }
    let mut new = m.clone();
    if centres.len() >= 3 {
        // the line through the centres, fitted again without the ones far off it
        let line = |pts: &[Vector3<f64>]| {
            let mid = pts.iter().sum::<Vector3<f64>>() / pts.len() as f64;
            let cov = pts.iter().fold(nalgebra::Matrix3::zeros(), |s, p| s + (p - mid) * (p - mid).transpose());
            let e = nalgebra::SymmetricEigen::new(cov);
            let top = (0..3).max_by(|&a, &b| e.eigenvalues[a].total_cmp(&e.eigenvalues[b])).unwrap_or(0);
            (mid, e.eigenvectors.column(top).into_owned())
        };
        let (mid, d) = line(&centres);
        let near: Vec<Vector3<f64>> = centres.iter().copied().filter(|p| ((p - mid) - d * (p - mid).dot(&d)).norm() < 0.03).collect();
        let (mid, mut d) = if near.len() >= 3 { line(&near) } else { (mid, d) };
        let axis = Vector3::from(m.axis);
        if d.dot(&axis) < 0.0 {
            d = -d;
        }
        // a short pipe's centres give a poor direction: only a small correction is believed
        if d.dot(&axis) > 3f64.to_radians().cos() {
            let start = mid + d * (Vector3::from(m.start) - mid).dot(&d);
            let end = mid + d * (Vector3::from(m.start) + axis * m.length - mid).dot(&d);
            let x = d.cross(&if d.z.abs() < 0.9 { Vector3::z() } else { Vector3::x() }).normalize();
            radii.sort_by(f64::total_cmp);
            let dia = 2.0 * radii[radii.len() / 2];
            // the DN name stays (Revit's nominal size), the diameter drawn is the one measured
            let name = nearest_pipe(dia).map_or_else(|| format!("D{:.0}", dia * 1000.0), |i| i.name);
            new.item = Item { name, sec: Section::Circle { d: dia } };
            (new.start, new.axis, new.xdir, new.length) = (start.into(), d.into(), x.into(), (end - start).norm());
        }
    }
    let after = pipe_quality(cloud, &new, tol, keep);
    // better: the points lie closer to it, and about as much of the circumference is still seen
    let better = after.0 < before.0 && after.1 >= before.1 - 0.08;
    if std::env::var_os("POINTLOOM_REFIT_LOG").is_some() {
        let mut r = radii.clone();
        r.sort_by(f64::total_cmp);
        let measured = r.get(r.len() / 2).map_or(f64::NAN, |r| 2000.0 * r);
        eprintln!("refit {} : measured diameter {measured:.0} mm, catalogue {:.0} mm, moved {:.0} mm", m.item.name, 1000.0 * new.item.sec.diag(), 1000.0 * (Vector3::from(new.start) - Vector3::from(m.start)).norm());
    }
    let (rms, covered) = if better { *m = new; after } else { before };
    (m.rms, m.covered) = (rms, covered);
    if super::loa::fine_pipe(cloud, m, keep) {
        (m.rms, m.covered) = pipe_quality(cloud, m, tol, keep);
    }
}

/// Puts a detected pipe that runs nearly along or across the building's axes exactly onto them, when its points
/// still lie on it: a pipe really laid at a small angle keeps it.
pub fn align_pipe(cloud: &Cloud, m: &mut Member, axis: f64, tol: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) {
    let mut new = m.clone();
    if !fit::align(&mut new, axis, 0.1) {
        return;
    }
    let (rms, covered) = pipe_quality(cloud, &new, tol, keep);
    // aligning is for a model that reads well; it may not cost more than half a millimetre on the points
    let (old, moved) = super::loa::compare(cloud, m, &new, keep);
    if moved < old + 0.0005 && covered >= m.covered - 0.05 {
        (new.rms, new.covered) = (rms, covered);
        if std::env::var_os("POINTLOOM_REFIT_LOG").is_some() {
            eprintln!("aligned {} {:.1} m: rms {:.1} -> {:.1} mm", m.item.name, m.length, m.rms * 1000.0, rms * 1000.0);
        }
        *m = new;
    }
}

/// The element of `spec.family` on the scan point `at` (local coordinates).
pub fn member(cloud: &Cloud, at: [f64; 3], spec: &Spec) -> Result<Member, Why> {
    let axis = match (spec.axis, spec.family) {
        (Some(a), _) => a,
        (None, Family::Wall) => [0.0, 0.0, 1.0],
        (None, _) => fit::axis_at(&around(cloud, at, spec.keep), at).ok_or(Why::Flat)?,
    };
    let pl = across(at, axis);
    let pts: Vec<[f64; 2]> = slice(cloud, &pl, 0.025, spec.keep).iter().map(|q| [q[0] as f64, q[1] as f64]).collect();
    let (guess, tol) = ([0.0, 0.0], spec.tol);
    let fitted: Option<(Item, fit::Fit)> = match (spec.family, spec.size) {
        (Family::Wall, _) => fit::wall(&pts, guess, tol),
        (f, Some(i)) => f.items().get(i).and_then(|it| fit::fit(&it.sec, &pts, guess, tol).map(|r| (it.clone(), r))),
        (Family::Pipe, None) => fit::circle(&pts, guess, 1.0, tol).and_then(|(c, r)| {
            let it = nearest_pipe(2.0 * r).unwrap_or(Item { name: format!("D{:.0}", 2000.0 * r), sec: Section::Circle { d: 2.0 * r } });
            fit::fit(&it.sec, &pts, c, tol).map(|f| (it, f))
        }),
        (f, None) => fit::fit_best(f, &pts, guess, tol),
    };
    let (item, f) = fitted.filter(|(_, f)| f.covered >= spec.min_cover).ok_or(Why::NoFit)?;
    let (t0, t1) = fit::extent(cloud, &pl, &item.sec, f.centre, f.angle, tol, spec.gap, spec.keep).ok_or(Why::NoExtent)?;
    let role = match spec.family {
        Family::Pipe => Role::Pipe,
        Family::Wall => Role::Wall,
        _ if axis[2].abs() > 0.9 => Role::Column,
        _ => Role::Beam,
    };
    Ok(fit::member(role, item, &f, &pl, t0, t1))
}

/// I-sections are made in several families of near sizes: the size of another of them that fits a beam or a column
/// about as well (within 15 %) or better, and how much worse it scores (below 0 when it scores better). Only sizes
/// within a quarter of its height and width are tried, on a sample of the cut: a fit costs a good part of a second.
pub fn other_family(cloud: &Cloud, m: &Member, tol: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Option<(String, f64)> {
    const I: [Family; 5] = [Family::Ipe, Family::Ipn, Family::Hea, Family::Heb, Family::Hem];
    let own = I.into_iter().find(|f| f.items().iter().any(|i| i.name == m.item.name))?;
    let mid = [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length / 2.0);
    let pl = across(mid, m.axis);
    let cut = slice(cloud, &pl, 0.025, keep);
    let pts: Vec<[f64; 2]> = cut.iter().step_by((cut.len() / 600).max(1)).map(|q| [q[0] as f64, q[1] as f64]).collect();
    let Section::I { h: h0, b: b0, .. } = m.item.sec else { return None };
    let base = fit::fit(&m.item.sec, &pts, [0.0, 0.0], tol)?.score.max(1e-9);
    let near = |s: &Section| matches!(*s, Section::I { h, b, .. } if (h - h0).abs() <= 0.25 * h0 && (b - b0).abs() <= 0.25 * b0);
    let sizes: Vec<Item> = I.into_iter().filter(|&f| f != own).flat_map(|f| f.items()).filter(|i| near(&i.sec)).collect();
    sizes
        .into_par_iter()
        .filter_map(|item| fit::fit(&item.sec, &pts, [0.0, 0.0], tol).map(|f| (item.name, f.score / base - 1.0)))
        .filter(|c| c.1 < 0.15)
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// The floor slab under `at`: its top on the scanned floor, its outline where the floor has points, `thick` metres thick.
pub fn slab(cloud: &Cloud, at: [f64; 3], tol: f64, thick: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Option<Member> {
    let near: Vec<[f64; 3]> = cloud
        .near_box([f32::MIN, f32::MIN, at[2] as f32 - 0.11], [f32::MAX, f32::MAX, at[2] as f32 + 0.11])
        .into_iter()
        .flatten()
        .filter(|p| keep(&p.pos))
        .map(|p| p.pos.map(|c| c as f64))
        .filter(|p| (p[2] - at[2]).abs() < 0.1)
        .collect();
    let (c, dir, len, wid, share, plan) = fit::slab(&near, at, tol)?;
    // how far the floor points stray from the level found
    let on: Vec<f64> = near.iter().filter(|p| (p[2] - c[2]).abs() < 2.0 * tol + 0.01).map(|p| p[2] - c[2]).collect();
    let rms = (on.iter().map(|d| d * d).sum::<f64>() / on.len().max(1) as f64).sqrt();
    let start = [c[0] - dir[0] * len / 2.0, c[1] - dir[1] * len / 2.0, c[2] - thick / 2.0];
    let xdir = [-dir[1], dir[0], 0.0];
    // the outline in the slab's own axes; a floor that is just a rectangle keeps the rectangle
    let local: Vec<Vec<[f64; 2]>> = plan.iter().map(|r| r.iter().map(|p| [(p[0] - start[0]) * dir[0] + (p[1] - start[1]) * dir[1], (p[0] - start[0]) * xdir[0] + (p[1] - start[1]) * xdir[1]]).collect()).collect();
    let outline = if !local.is_empty() && (local.len() > 1 || fit::area(&local[0]) < 0.97 * len * wid) { local } else { Vec::new() };
    Some(Member {
        role: Role::Slab,
        item: Item { name: format!("{} {:.0} cm", tr!("Placă", "Slab"), thick * 100.0), sec: Section::Rect { w: wid, h: thick } },
        start,
        axis: dir,
        xdir,
        length: len,
        rms,
        covered: share,
        outline,
        alt: None,
    })
}

/// True when the scan really shows `m` along its length: at least 70 % of up to twelve cuts across it have the points
/// of at least a third of the outline, and no more points beside the outline than on it. A floor, a plate or a big
/// pipe passes the fit at one place by chance, but not this.
fn supported(cloud: &Cloud, m: &Member, tol: f64, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> bool {
    let sec = &m.item.sec;
    // points along the outline, 1.5 cm apart
    let poly = sec.outline();
    let mut samples: Vec<[f64; 2]> = Vec::new();
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        let n = (((b[0] - a[0]).hypot(b[1] - a[1])) / 0.015).ceil().max(1.0) as usize;
        samples.extend((0..n).map(|k| [a[0] + (b[0] - a[0]) * k as f64 / n as f64, a[1] + (b[1] - a[1]) * k as f64 / n as f64]));
    }
    let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
    let y = a.cross(&x);
    let window = 0.75 * sec.diag();
    let stations = ((m.length / 0.3) as usize).clamp(3, 12);
    let mut ok = 0;
    for i in 0..stations {
        let at = Vector3::from(m.start) + a * (m.length * (i as f64 + 0.5) / stations as f64);
        let pl = Plane { origin: at, u: x, v: y, n: a };
        let (mut on, mut off) = (0usize, 0usize);
        let mut hit = vec![false; samples.len()];
        for q in slice(cloud, &pl, 0.025, keep) {
            let q = [q[0] as f64, q[1] as f64];
            if q[0].abs() > window || q[1].abs() > window {
                continue;
            }
            let c = sec.closest(q);
            if (q[0] - c[0]).hypot(q[1] - c[1]) < tol {
                on += 1;
            } else {
                off += 1;
            }
            for (h, s) in hit.iter_mut().zip(&samples) {
                *h |= (q[0] - s[0]).hypot(q[1] - s[1]) < 2.0 * tol;
            }
        }
        let seen = hit.iter().filter(|h| **h).count() as f64 / samples.len().max(1) as f64;
        if seen >= 0.35 && off <= on {
            ok += 1;
        }
    }
    ok as f64 >= 0.7 * stations as f64
}

/// True when `m` runs along an existing pipe, inside it: a pipe's silhouette in a cut can fit a wide profile, and the
/// pipe is already taken.
fn inside_pipe(m: &Member, pipes: &[Member]) -> bool {
    let end = |m: &Member| [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length);
    pipes.iter().filter(|e| e.role == Role::Pipe).any(|e| {
        let par = (0..3).map(|k| e.axis[k] * m.axis[k]).sum::<f64>().abs();
        let (r, from, to) = (e.item.sec.diag() / 2.0, m.start, end(m));
        // both ends of m within the pipe's radius of its axis, and m's span overlapping the pipe's
        let off = |p: [f64; 3]| {
            let d = [0, 1, 2].map(|k| p[k] - e.start[k]);
            let t = (0..3).map(|k| d[k] * e.axis[k]).sum::<f64>();
            ((0..3).map(|k| (d[k] - e.axis[k] * t).powi(2)).sum::<f64>().sqrt(), t)
        };
        let ((o0, t0), (o1, t1)) = (off(from), off(to));
        par > 0.98 && o0 < r && o1 < r && t0.max(t1) > 0.0 && t0.min(t1) < e.length
    })
}

/// True when the point lies within the element's footprint: near its axis and between its ends.
fn on_member(m: &Member, p: [f64; 3], slack: f64) -> bool {
    let d = [p[0] - m.start[0], p[1] - m.start[1], p[2] - m.start[2]];
    let t = d[0] * m.axis[0] + d[1] * m.axis[1] + d[2] * m.axis[2];
    let off = (0..3).map(|k| (d[k] - m.axis[k] * t).powi(2)).sum::<f64>().sqrt();
    t > -slack && t < m.length + slack && off < 0.6 * m.item.sec.diag() + slack
}

/// One point per 60 cm cube (a profile worth taking is over 1 m long, so it crosses several) of the scan, from a sample of every cell, on surfaces that are not flat (a floor or a wall
/// is no steel profile), most crowded cubes first.
fn seeds(cloud: &Cloud, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Vec<[f64; 3]> {
    use std::collections::HashMap;
    let mut cubes: HashMap<[i32; 3], ([f64; 3], u32)> = HashMap::new();
    for c in cloud.chunks(|_, _| true) {
        // the first points of a cell are an even sample of it
        for p in c.iter().take(c.len().min(400)).filter(|p| keep(&p.pos)) {
            let e = cubes.entry(p.pos.map(|v| (v / 0.6).floor() as i32)).or_insert((p.pos.map(|v| v as f64), 0));
            e.1 += 1;
        }
    }
    let mut list: Vec<([f64; 3], u32)> = cubes.into_values().filter(|c| c.1 >= 8).collect();
    list.sort_by(|a, b| b.1.cmp(&a.1));
    list.into_par_iter().map(|c| c.0).filter(|&at| !flat_around(cloud, at, keep)).collect()
}

/// True when the points within 30 cm of `at` lie on one plane: the smallest spread of their covariance is tiny.
fn flat_around(cloud: &Cloud, at: [f64; 3], keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> bool {
    use nalgebra::{Matrix3, SymmetricEigen};
    let (lo, hi) = (at.map(|c| c as f32 - 0.31), at.map(|c| c as f32 + 0.31));
    let near: Vec<Vector3<f64>> = cloud
        .near_box(lo, hi)
        .into_iter()
        .flatten()
        .filter(|p| keep(&p.pos))
        .map(|p| Vector3::new(p.pos[0] as f64, p.pos[1] as f64, p.pos[2] as f64))
        .filter(|p| (p - Vector3::from(at)).norm() < 0.3)
        .step_by(7)
        .collect();
    if near.len() < 20 {
        return true;
    }
    let mean = near.iter().sum::<Vector3<f64>>() / near.len() as f64;
    let cov = near.iter().fold(Matrix3::zeros(), |s, p| s + (p - mean) * (p - mean).transpose());
    let e = SymmetricEigen::new(cov).eigenvalues;
    let (small, total) = (e.min(), e.sum());
    small < 0.01 * total
}

/// Every steel profile of `spec.family` the scan has (best fitting size of the family, or `spec.size`), apart from where
/// `existing` elements already are. Seeds are tried in waves in parallel; a seed on an element found by an earlier
/// wave is not tried again. A profile is kept when it is at least 0.6 m long, its outline is seen for at least a
/// third of its length around, and it is not the same run as one already found.
pub fn steel(cloud: &Cloud, spec: &Spec, existing: &[Member], cancel: &AtomicBool, progress: &(dyn Fn(f32, &str) + Sync)) -> Vec<Member> {
    progress(0.0, tr!("Caut puncte de pornire", "Looking for starting points"));
    let all = seeds(cloud, spec.keep);
    let mut found: Vec<Member> = Vec::new();
    let mut todo: Vec<[f64; 3]> = all.iter().copied().filter(|&p| !existing.iter().any(|m| on_member(m, p, 0.1))).collect();
    let total = todo.len().max(1);
    while !todo.is_empty() && !cancel.load(Ordering::Relaxed) {
        let wave: Vec<[f64; 3]> = todo.drain(..todo.len().min(64)).collect();
        let results: Vec<Option<Member>> = wave
            .par_iter()
            .map(|&at| member(cloud, at, spec).ok().filter(|m| m.length >= 1.0 && m.length >= 3.0 * m.item.sec.diag() && m.length < 60.0 && m.rms <= spec.tol && !inside_pipe(m, existing) && supported(cloud, m, spec.tol, spec.keep)))
            .collect();
        for m in results.into_iter().flatten() {
            if !found.iter().chain(existing).any(|e| fit::same_run(&m, e)) {
                found.push(m);
            }
        }
        // seeds that lie on what was found are done
        todo.retain(|&p| !found.iter().any(|m| on_member(m, p, 0.1)));
        progress(1.0 - todo.len() as f32 / total as f32, &tr!(format!("{} profile găsite", found.len()), format!("{} profiles found", found.len())));
    }
    found
}

/// A slab for every floor point in `at` (one per detected floor), `thick` metres thick, skipping floors inside a slab
/// already made or in `existing`.
pub fn slabs(cloud: &Cloud, at: &[[f64; 3]], tol: f64, thick: f64, existing: &[Member], keep: &(dyn Fn(&[f32; 3]) -> bool + Sync), cancel: &AtomicBool) -> Vec<Member> {
    // the biggest floor first, so a patch of it does not cut it up
    let mut order: Vec<(f64, [f64; 3])> = at.iter().filter_map(|&p| slab(cloud, p, tol, thick, keep).map(|m| (m.length * m.item.sec.diag() * m.covered, p))).collect();
    order.sort_by(|a, b| b.0.total_cmp(&a.0));
    // slabs never share a plan cell at levels closer than their thickness: their solids would overlap
    let mut taken: Vec<(f64, HashSet<(i64, i64)>)> = existing.iter().filter(|m| m.role == Role::Slab).map(|m| plan_cells(m)).collect();
    let mut found: Vec<Member> = Vec::new();
    for (_, p) in order {
        if cancel.load(Ordering::Relaxed) {
            break;
        }
        let free = |q: &[f32; 3]| keep(q) && !taken.iter().any(|(top, cells)| (q[2] as f64 - top).abs() < thick && cells.contains(&cell_of([q[0] as f64, q[1] as f64])));
        if !free(&p.map(|c| c as f32)) {
            continue;
        }
        // a sliver left between floors already made is not a floor of its own
        let Some(m) = slab(cloud, p, tol, thick, &free).filter(|m| plan_cells(m).1.len() >= 100) else { continue };
        taken.push(plan_cells(&m));
        let mut m = m;
        measure_thickness(cloud, &mut m, keep);
        found.push(m);
    }
    thin_overlapping(&mut found);
    found
}

/// Two slabs side by side at a small step would overlap where their outlines meet: the upper one is made no thicker
/// than the step.
fn thin_overlapping(slabs: &mut [Member]) {
    let plans: Vec<(f64, HashSet<(i64, i64)>)> = slabs.iter().map(plan_cells).collect();
    for (i, m) in slabs.iter_mut().enumerate() {
        let Section::Rect { w, h } = m.item.sec else { continue };
        let (top, cells) = &plans[i];
        let step = plans.iter().filter(|(below, _)| top - below > 0.05 && top - below < h).filter(|(_, o)| cells.iter().any(|c| (-1..=1).any(|a| (-1..=1).any(|b| o.contains(&(c.0 + a, c.1 + b)))))).map(|(below, _)| top - below).fold(h, f64::min);
        if step < h {
            let down = (step * 100.0).floor();
            m.item = Item { name: format!("{} {down} cm", tr!("Placă", "Slab")), sec: Section::Rect { w, h: down / 100.0 } };
            m.start[2] = top - down / 200.0;
        }
    }
}

/// Takes a slab's thickness from the scan when it shows the underside: the highest level 10 to 60 cm below the top
/// with points over at least half of the slab, with an empty gap above it (noise of the top face has none). The assumed thickness stays otherwise.
pub fn measure_thickness(cloud: &Cloud, m: &mut Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) {
    let Section::Rect { w, h } = m.item.sec else { return };
    let top = m.start[2] + h / 2.0;
    // the slab's cells, without the margin
    let r = m.length + w;
    let (lo, hi) = (cell_of([m.start[0] - r, m.start[1] - r]), cell_of([m.start[0] + r, m.start[1] + r]));
    let cells: HashSet<(i64, i64)> = (lo.0..=hi.0).flat_map(|i| (lo.1..=hi.1).map(move |j| (i, j))).filter(|c| fit::slab_over(m, [(c.0 as f64 + 0.5) * 0.1, (c.1 as f64 + 0.5) * 0.1, top], 1.0)).collect();
    let corner = |c: (i64, i64), z: f64| [(c.0 as f64 * 0.1) as f32, (c.1 as f64 * 0.1) as f32, z as f32];
    // one set of cells per centimetre below the top
    let mut levels: Vec<HashSet<(i64, i64)>> = vec![HashSet::new(); 61];
    for p in cloud.near_box(corner(lo, top - 0.61), corner(hi, top - 0.04)).into_iter().flatten().filter(|p| keep(&p.pos)) {
        let down = ((top - p.pos[2] as f64) * 100.0).round() as i64;
        let c = cell_of([p.pos[0] as f64, p.pos[1] as f64]);
        if (4..=60).contains(&down) && cells.contains(&c) {
            levels[down as usize].insert(c);
        }
    }
    // three centimetres together: a scanned face is not perfectly flat
    let Some(down) = (10..60).find(|&d| {
        let both: HashSet<&(i64, i64)> = levels[d - 1].iter().chain(&levels[d]).chain(&levels[d + 1]).collect();
        2 * both.len() >= cells.len().max(1) && (5..d - 1).any(|g| 10 * levels[g].len() < cells.len())
    }) else { return };
    // the fullest of the next levels is the face itself
    let down = (down..(down + 3).min(60)).max_by_key(|&d| levels[d].len()).unwrap_or(down);
    let thick = down as f64 / 100.0;
    m.item = Item { name: format!("{} {down} cm", tr!("Placă", "Slab")), sec: Section::Rect { w, h: thick } };
    m.start[2] = top - thick / 2.0;
}

/// The 10 cm cell of a plan point (the grid `fit::slab` works on).
fn cell_of(p: [f64; 2]) -> (i64, i64) {
    ((p[0] / 0.1).floor() as i64, (p[1] / 0.1).floor() as i64)
}

/// A slab's top and the cells its outline covers, one cell wider all round (the outline is simplified by about that).
fn plan_cells(m: &Member) -> (f64, HashSet<(i64, i64)>) {
    let Section::Rect { w, h } = m.item.sec else { return (0.0, Default::default()) };
    let top = m.start[2] + h / 2.0;
    let r = m.length + w;
    let (lo, hi) = (cell_of([m.start[0] - r, m.start[1] - r]), cell_of([m.start[0] + r, m.start[1] + r]));
    let inside: Vec<(i64, i64)> = (lo.0..=hi.0).flat_map(|i| (lo.1..=hi.1).map(move |j| (i, j))).filter(|c| fit::slab_over(m, [(c.0 as f64 + 0.5) * 0.1, (c.1 as f64 + 0.5) * 0.1, top], 1.0)).collect();
    (top, inside.iter().flat_map(|&(i, j)| (-1..=1).flat_map(move |a| (-1..=1).map(move |b| (i + a, j + b)))).collect())
}

#[cfg(test)]
mod on_a_real_scan {
    use super::*;

    /// POINTLOOM_SCAN=<file> POINTLOOM_FAMILY=HEA: seeds, time and what a batch finds.
    /// POINTLOOM_SCAN=<file> POINTLOOM_PROJECT=<saved project>: the pipes of the project before and after `refit_pipe`.
    #[test]
    #[ignore]
    fn real_scan_pipe_refit() {
        let (Ok(scan), Ok(project)) = (std::env::var("POINTLOOM_SCAN"), std::env::var("POINTLOOM_PROJECT")) else { return };
        let cloud = Cloud::load(&[scan.into()], &AtomicBool::new(false), &|_, _| {}).unwrap();
        let project = crate::processing::project::load(&std::fs::read_to_string(project).unwrap(), cloud.origin).unwrap();
        let keep = |_: &[f32; 3]| true;
        let mut all: Vec<[f64; 4]> = Vec::new();
        for m in project.members.iter().filter(|m| m.role == Role::Pipe) {
            let before = pipe_quality(&cloud, m, 0.01, &keep);
            let mut n = m.clone();
            refit_pipe(&cloud, &mut n, 0.01, &keep);
            println!("{} -> {}  len {:.2}  rms {:.1} -> {:.1} mm  seen {:.0} -> {:.0} %", m.item.name, n.item.name, n.length, before.0 * 1000.0, n.rms * 1000.0, before.1 * 100.0, n.covered * 100.0);
            all.push([before.0 * 1000.0, n.rms * 1000.0, before.1 * 100.0, n.covered * 100.0]);
        }
        let median = |k: usize| {
            let mut v: Vec<f64> = all.iter().map(|a| a[k]).collect();
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        println!("{} pipes, median rms {:.1} -> {:.1} mm, seen {:.0} -> {:.0} %", all.len(), median(0), median(1), median(2), median(3));
    }

    #[test]
    #[ignore]
    fn real_scan_steel_batch() {
        let Ok(path) = std::env::var("POINTLOOM_SCAN") else { return };
        let name = std::env::var("POINTLOOM_FAMILY").unwrap_or("HEA".into());
        let never = AtomicBool::new(false);
        let cloud = Cloud::load(&[path.into()], &never, &|_, _| {}).unwrap();
        let keep = |_: &[f32; 3]| true;
        let t = std::time::Instant::now();
        let all = seeds(&cloud, &keep);
        println!("{} seeds in {:.1} s", all.len(), t.elapsed().as_secs_f32());
        let family = Family::all().into_iter().find(|f| f.name() == name).unwrap();
        let spec = Spec { family, size: None, axis: None, tol: 0.01, gap: 0.5, min_cover: 0.3, keep: &keep };
        // time a sample of seeds one by one, split by outcome
        let t = std::time::Instant::now();
        let (mut flat, mut nofit, mut noext, mut ok) = (0, 0, 0, 0);
        let sample: Vec<_> = all.iter().step_by((all.len() / 60).max(1)).collect();
        for &&at in &sample {
            match member(&cloud, at, &spec) {
                Err(Why::Flat) => flat += 1,
                Err(Why::NoFit) => nofit += 1,
                Err(Why::NoExtent) => noext += 1,
                Ok(_) => ok += 1,
            }
        }
        println!("{} seeds sampled: flat {flat}, no fit {nofit}, no extent {noext}, fitted {ok}; {:.0} ms each", sample.len(), t.elapsed().as_secs_f32() * 1000.0 / sample.len() as f32);
        let t = std::time::Instant::now();
        let found = steel(&cloud, &spec, &[], &never, &|_, _| {});
        println!("{} {name} found in {:.1} s", found.len(), t.elapsed().as_secs_f32());
        for m in &found {
            println!("  {} {:.2} m rms {:.1} mm seen {:.0} %  dir {:.2} {:.2} {:.2}", m.item.name, m.length, m.rms * 1000.0, m.covered * 100.0, m.axis[0], m.axis[1], m.axis[2]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::catalog::Family;

    fn member(family: Family, role: Role, name: &str, start: [f64; 3], axis: [f64; 3], length: f64) -> Member {
        let item = family.items().into_iter().find(|i| i.name == name).unwrap();
        Member { role, item, start, axis, xdir: [0.0, 0.0, 1.0], length, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None }
    }

    #[test]
    fn a_pipe_detected_off_its_points_is_fitted_back() {
        // a 219.1 mm pipe along x, seen from above
        let r = 0.10955;
        let points = (0..600).flat_map(|i| (0..60).map(move |j| (i as f64 * 0.005, j as f64 / 59.0 * std::f64::consts::PI))).map(|(x, a)| crate::processing::cloud::Pt { pos: [x as f32, (r * a.cos()) as f32, (r * a.sin()) as f32], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] }).collect();
        let cloud = Cloud::from_points(points);
        // as detected: 2 cm to the side
        let mut m = member(Family::Pipe, Role::Pipe, "DN200", [0.0, 0.02, 0.0], [1.0, 0.0, 0.0], 3.0);
        refit_pipe(&cloud, &mut m, 0.01, &|_| true);
        assert!(m.start[1].abs() < 0.004 && m.start[2].abs() < 0.004, "{:?}", m.start);
        assert!(m.item.name == "DN200" && (m.item.sec.diag() - 2.0 * r).abs() < 0.002, "{} {}", m.item.name, m.item.sec.diag());
        assert!(m.rms < 0.004 && m.covered > 0.4 && m.covered < 0.65, "{} {}", m.rms, m.covered);
    }

    #[test]
    fn an_heb_modelled_as_hea_gets_the_heb_suggested() {
        // the outline of an HEB 200 along x, sampled every 5 mm, 2 m long
        let heb = Family::Heb.items().into_iter().find(|i| i.name == "HEB 200").unwrap();
        let ring = heb.sec.outline();
        let mut points = Vec::new();
        for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / 0.005).ceil() as usize;
            for k in 0..n {
                let t = k as f64 / n as f64;
                for x in 0..400 {
                    let (y, z) = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t);
                    points.push(crate::processing::cloud::Pt { pos: [x as f32 * 0.005, y as f32, z as f32], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] });
                }
            }
        }
        let cloud = Cloud::from_points(points);
        let pl = across([1.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        // the cut's own axes: line the HEA up the same way
        let mut m = member(Family::Hea, Role::Beam, "HEA 200", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2.0);
        m.xdir = pl.u.into();
        let (name, worse) = other_family(&cloud, &m, 0.005, &|_| true).expect("a suggestion");
        assert!(name.starts_with("HEB") && worse < 0.0, "{name} {worse}");
    }

    #[test]
    fn a_slab_takes_the_thickness_the_scan_shows() {
        // 4 x 3 m: top at 1.0 m, underside 0.27 m below
        let points = (0..200).flat_map(|i| (0..150).flat_map(move |j| [1.0f32, 0.73].map(|z| crate::processing::cloud::Pt { pos: [i as f32 * 0.02, j as f32 * 0.02, z], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] }))).collect();
        let cloud = Cloud::from_points(points);
        let made = slabs(&cloud, &[[1.0, 1.0, 1.0]], 0.01, 0.2, &[], &|_| true, &AtomicBool::new(false));
        assert_eq!(made.len(), 1);
        let Section::Rect { h, .. } = made[0].item.sec else { panic!() };
        assert!((h - 0.27).abs() < 0.015 && (made[0].start[2] + h / 2.0 - 1.0).abs() < 0.015, "{h} {}", made[0].start[2]);
    }

    #[test]
    fn two_slabs_at_a_small_step_do_not_overlap() {
        // two 3 x 3 m floors side by side, 18 cm apart in height
        let points = (0..300).flat_map(|i| (0..150).map(move |j| crate::processing::cloud::Pt { pos: [i as f32 * 0.02, j as f32 * 0.02, if i < 150 { 1.0 } else { 1.18 }], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] })).collect();
        let cloud = Cloud::from_points(points);
        let made = slabs(&cloud, &[[1.0, 1.0, 1.0], [5.0, 1.0, 1.18]], 0.01, 0.2, &[], &|_| true, &AtomicBool::new(false));
        assert_eq!(made.len(), 2);
        let upper = made.iter().max_by(|a, b| a.start[2].total_cmp(&b.start[2])).unwrap();
        let Section::Rect { h, .. } = upper.item.sec else { panic!() };
        assert!(h <= 0.18 && h > 0.15 && (upper.start[2] + h / 2.0 - 1.18).abs() < 0.015, "{h} {}", upper.start[2]);
    }

    #[test]
    fn a_floor_scanned_in_two_layers_is_one_slab() {
        // 6 x 4 m: one half at z 0, the other 4 cm higher, overlapping in the middle metre
        let mut points = Vec::new();
        for i in 0..300 {
            for j in 0..200 {
                let (x, y) = (i as f32 * 0.02, j as f32 * 0.02);
                if x < 3.5 {
                    points.push(crate::processing::cloud::Pt { pos: [x, y, 0.0], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] });
                }
                if x > 2.5 {
                    points.push(crate::processing::cloud::Pt { pos: [x, y, 0.04], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] });
                }
            }
        }
        let cloud = Cloud::from_points(points);
        let made = slabs(&cloud, &[[1.0, 2.0, 0.0], [5.0, 2.0, 0.04]], 0.01, 0.2, &[], &|_| true, &AtomicBool::new(false));
        let cells: Vec<HashSet<(i64, i64)>> = made.iter().map(|m| plan_cells(m).1).collect();
        assert!(!made.is_empty());
        // whatever is made, the outlines do not lie on one another
        for i in 0..made.len() {
            for j in 0..i {
                let shared = cells[i].intersection(&cells[j]).count();
                assert!(shared * 10 < cells[i].len().min(cells[j].len()), "{shared}");
            }
        }
    }

    #[test]
    fn a_profile_inside_a_pipe_is_that_pipe_and_one_beside_it_is_not() {
        let pipe = member(Family::Pipe, Role::Pipe, "DN700", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0);
        let inside = member(Family::Hea, Role::Beam, "HEA 600", [1.0, 0.05, 0.0], [1.0, 0.0, 0.0], 5.0);
        let beside = member(Family::Hea, Role::Beam, "HEA 200", [1.0, 1.0, 0.0], [1.0, 0.0, 0.0], 5.0);
        let across = member(Family::Hea, Role::Beam, "HEA 200", [2.0, -1.0, 0.0], [0.0, 1.0, 0.0], 2.0);
        assert!(inside_pipe(&inside, &[pipe.clone()]));
        assert!(!inside_pipe(&beside, &[pipe.clone()]) && !inside_pipe(&across, &[pipe]));
    }
}

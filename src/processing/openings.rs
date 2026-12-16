//! Door and window openings in a wall, from the scan: a rectangle of its face with no points on it and nothing in front
//! of it, framed by the wall. A gap with something in front of it (a tree, a car) is only hidden, not an opening; what is
//! seen through an opening lands elsewhere on the grid when seen at a slant, so it is not asked for.

use super::cloud::Cloud;
use super::catalog::Section;
use super::fit::{Member, Role};
use nalgebra::Vector3;

/// Grid cell over the face (m).
const CELL: f64 = 0.1;

/// A rectangle in the wall, as (height above its base, distance along it from its middle): low and high corners.
pub type Opening = [[f64; 2]; 2];

/// The openings of wall `m`, door-like ones first, as rings for `Member::outline` (height, along).
pub fn find(cloud: &Cloud, m: &Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Vec<Vec<[f64; 2]>> {
    let (Role::Wall, Section::Rect { w, h }) = (m.role, m.item.sec) else { return Vec::new() };
    let (up, x) = (Vector3::from(m.axis), Vector3::from(m.xdir));
    let n = up.cross(&x).normalize();
    let start = Vector3::from(m.start);
    let (cols, rows) = ((w / CELL).ceil() as usize, (m.length / CELL).ceil() as usize);
    if cols < 4 || rows < 4 {
        return Vec::new();
    }
    // a box around the wall reaching 8 m either side, for what stands in front of it
    let corners = [-1.0, 1.0].iter().flat_map(|&s| [0.0, m.length].map(move |z| [-1.0, 1.0].map(move |r| start + x * (s * w / 2.0) + up * z + n * (r * (h / 2.0 + 8.0))))).flatten().collect::<Vec<_>>();
    let lo = [0, 1, 2].map(|k| corners.iter().map(|c| c[k]).fold(f64::MAX, f64::min) as f32);
    let hi = [0, 1, 2].map(|k| corners.iter().map(|c| c[k]).fold(f64::MIN, f64::max) as f32);
    // per cell: points on the near face, on the far face, behind, in front; and the points per side, to know the near one
    let mut cell = vec![[0usize; 4]; cols * rows];
    let mut pts = Vec::new();
    for p in cloud.near_box(lo, hi).into_iter().flatten().filter(|p| keep(&p.pos)) {
        let q = Vector3::from(p.pos.map(|c| c as f64)) - start;
        let (t, z, d) = (q.dot(&x) + w / 2.0, q.dot(&up), q.dot(&n));
        if t >= 0.0 && t < w && z >= 0.0 && z < m.length && d.abs() < h / 2.0 + 8.0 {
            pts.push(((t / CELL) as usize + (z / CELL) as usize * cols, d));
        }
    }
    let on = |s: f64| pts.iter().filter(|p| (p.1 * s - h / 2.0).abs() < 0.03).count();
    let s = if on(1.0) >= on(-1.0) { 1.0 } else { -1.0 };
    for &(i, d) in &pts {
        let e = d * s - h / 2.0;
        let k = if e.abs() < 0.03 || (e + h).abs() < 0.03 { 0 } else if e < -0.05 { 2 } else if e > 0.1 { 3 } else { 1 };
        cell[i][k] += 1;
    }
    let open: Vec<bool> = cell.iter().map(|c| c[0] == 0 && c[3] == 0).collect();
    // the open cells, in connected groups, each to its bounding rectangle
    let mut seen = vec![false; open.len()];
    let mut out: Vec<Opening> = Vec::new();
    for first in 0..open.len() {
        if !open[first] || seen[first] {
            continue;
        }
        let (mut stack, mut group) = (vec![first], Vec::new());
        seen[first] = true;
        while let Some(i) = stack.pop() {
            group.push(i);
            let (c, r) = (i % cols, i / cols);
            for (dc, dr) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                let (cc, rr) = (c as i64 + dc, r as i64 + dr);
                if cc >= 0 && rr >= 0 && (cc as usize) < cols && (rr as usize) < rows {
                    let j = cc as usize + rr as usize * cols;
                    if open[j] && !seen[j] {
                        seen[j] = true;
                        stack.push(j);
                    }
                }
            }
        }
        let c0 = group.iter().map(|i| i % cols).min().unwrap_or(0);
        let c1 = group.iter().map(|i| i % cols).max().unwrap_or(0) + 1;
        let r0 = group.iter().map(|i| i / cols).min().unwrap_or(0);
        let r1 = group.iter().map(|i| i / cols).max().unwrap_or(0) + 1;
        let (wide, high) = ((c1 - c0) as f64 * CELL, (r1 - r0) as f64 * CELL);
        // a hole about as wide and high as a window or a door, mostly open inside its rectangle, not the whole wall
        let fill = group.len() as f64 / ((c1 - c0) * (r1 - r0)) as f64;
        // framed by the wall: most of the cells round it have points on the face; a gap at the wall's sides or top is
        // where the wall ends, not an opening (a door may reach the base)
        let ring: Vec<usize> = (c0.saturating_sub(1)..(c1 + 1).min(cols))
            .flat_map(|c| (r0.saturating_sub(1)..(r1 + 1).min(rows)).map(move |r| (c, r)))
            .filter(|&(c, r)| c < c0 || c >= c1 || r < r0 || r >= r1)
            .map(|(c, r)| c + r * cols)
            .collect();
        let framed = !ring.is_empty() && ring.iter().filter(|&&i| cell[i][0] > 0).count() * 2 >= ring.len();
        if framed && c0 > 0 && c1 < cols && r1 < rows && wide >= 0.4 && high >= 0.4 && wide <= 6.0 && high <= 3.2 && fill >= 0.55 && wide * high < 0.6 * w * m.length {
            out.push([[r0 as f64 * CELL, c0 as f64 * CELL - w / 2.0], [(r1 as f64 * CELL).min(m.length), (c1 as f64 * CELL).min(w) - w / 2.0]]);
        }
    }
    out.sort_by(|a, b| a[0][0].total_cmp(&b[0][0]).then(a[0][1].total_cmp(&b[0][1])));
    out.into_iter().map(|[a, b]| vec![a, [a[0], b[1]], b, [b[0], a[1]]]).collect()
}

/// An opening reaching the wall's base and 1.8 m high or more, given its low and high corners.
pub fn is_door(o: &Opening) -> bool {
    o[0][0] < 0.2 && o[1][0] - o[0][0] >= 1.8
}

/// The low and high corners of each opening ring.
pub fn rects(m: &Member) -> Vec<Opening> {
    if m.role != Role::Wall {
        return Vec::new();
    }
    m.outline
        .iter()
        .filter(|r| r.len() >= 3)
        .map(|r| {
            let lo = [r.iter().map(|q| q[0]).fold(f64::MAX, f64::min), r.iter().map(|q| q[1]).fold(f64::MAX, f64::min)];
            let hi = [r.iter().map(|q| q[0]).fold(f64::MIN, f64::max), r.iter().map(|q| q[1]).fold(f64::MIN, f64::max)];
            [lo, hi]
        })
        .collect()
}

/// The wall as boxes around its openings, for drawing: a column of boxes between every two opening edges.
pub fn pieces(m: &Member) -> Vec<Member> {
    let holes = rects(m);
    let Section::Rect { w, h } = m.item.sec else { return vec![m.clone()] };
    if holes.is_empty() {
        return vec![m.clone()];
    }
    let mut ts: Vec<f64> = vec![-w / 2.0, w / 2.0];
    let mut zs: Vec<f64> = vec![0.0, m.length];
    for [a, b] in &holes {
        ts.extend([a[1].clamp(-w / 2.0, w / 2.0), b[1].clamp(-w / 2.0, w / 2.0)]);
        zs.extend([a[0].clamp(0.0, m.length), b[0].clamp(0.0, m.length)]);
    }
    for v in [&mut ts, &mut zs] {
        v.sort_by(f64::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    }
    let mut out = Vec::new();
    for c in ts.windows(2) {
        // the kept cells of this column, joined where they touch
        let mut run: Option<(f64, f64)> = None;
        let mut flush = |run: &mut Option<(f64, f64)>| {
            if let Some((z0, z1)) = run.take() {
                let mut p = m.clone();
                let mid = (c[0] + c[1]) / 2.0;
                p.start = [0, 1, 2].map(|k| m.start[k] + m.xdir[k] * mid + m.axis[k] * z0);
                (p.item.sec, p.length, p.outline) = (Section::Rect { w: c[1] - c[0], h }, z1 - z0, Vec::new());
                out.push(p);
            }
        };
        for z in zs.windows(2) {
            let (tm, zm) = ((c[0] + c[1]) / 2.0, (z[0] + z[1]) / 2.0);
            let hole = holes.iter().any(|[a, b]| tm > a[1] && tm < b[1] && zm > a[0] && zm < b[0]);
            if hole {
                flush(&mut run);
            } else {
                run = Some((run.map_or(z[0], |r| r.0), z[1]));
            }
        }
        flush(&mut run);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::catalog::Item;
    use crate::processing::cloud::Pt;

    #[test]
    fn a_window_and_a_door_are_found_but_not_a_hidden_patch() {
        // a wall 6 m long, 3 m high along x, its face at y = 0.1 seen from +y; the room behind it at y = -4
        let at = |x: f64, y: f64, z: f64| Pt { pos: [x as f32, y as f32, z as f32], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] };
        let window = |x: f64, z: f64| x > 0.5 && x < 1.7 && z > 1.0 && z < 2.2;
        let door = |x: f64, z: f64| x > -2.0 && x < -1.0 && z < 2.1;
        let tree = |x: f64, z: f64| x > 1.9 && x < 2.6 && z > 0.5 && z < 1.5;
        let mut points = Vec::new();
        for i in 0..120 {
            for j in 0..60 {
                let (x, z) = (-3.0 + (i as f64 + 0.5) * 0.05, (j as f64 + 0.5) * 0.05);
                if window(x, z) || door(x, z) {
                    points.push(at(x * 1.5, -4.0, z));
                } else if tree(x, z) {
                    points.push(at(x, 1.5, z));
                } else {
                    points.push(at(x, 0.1, z));
                }
            }
        }
        let cloud = Cloud::from_points(points);
        let m = Member { role: Role::Wall, item: Item { name: "W".into(), sec: Section::Rect { w: 6.0, h: 0.2 } }, start: [0.0, 0.0, 0.0], axis: [0.0, 0.0, 1.0], xdir: [-1.0, 0.0, 0.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let found = find(&cloud, &m, &|_| true);
        assert_eq!(found.len(), 2, "{found:?}");
        let mut wall = m.clone();
        wall.outline = found.clone();
        assert!(rects(&wall).iter().filter(|o| is_door(o)).count() == 1);
        // the boxes around the openings cover the wall less the openings
        let area: f64 = pieces(&wall).iter().map(|p| p.item.sec.diag().powi(0) * if let Section::Rect { w, .. } = p.item.sec { w * p.length } else { 0.0 }).sum();
        assert!((area - (18.0 - 1.2 * 1.2 - 1.0 * 2.1)).abs() < 0.4, "{area}");
    }
}

//! Finds planes (walls, floors, roofs) and cylinders (pipes) in a scan.
//!
//! The scan is thinned to an even grid and every point gets a normal (as for the surface). Planes grow outwards from
//! a seed over neighbours with the same normal on the same plane. Of what is left, neighbouring points form groups,
//! and in each group RANSAC looks for the circle that the most normals point away from, along one axis.
//! Last, `semantic` says what each plane is (floor, ceiling, wall, door, furniture) from how it sits among the others.
use super::surface::{dist2, prepared, Index, Node};
use super::{Cloud, Pt, Quality};
use anyhow::{ensure, Result};
use nalgebra::{Matrix3, SymmetricEigen, Vector3};
use rand::{rngs::StdRng, Rng, SeedableRng};
use rayon::prelude::*;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

type V = Vector3<f64>;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Wall,
    Floor,
    Ceiling,
    Slope,
    Door,
    Table,
    Seat,
    Furniture,
    Pipe,
}

impl Kind {
    pub const ALL: [Kind; 9] = [Kind::Wall, Kind::Floor, Kind::Ceiling, Kind::Slope, Kind::Door, Kind::Table, Kind::Seat, Kind::Furniture, Kind::Pipe];
    pub fn name(self) -> &'static str {
        [
            tr!("Pereți", "Walls"),
            tr!("Pardoseli", "Floors"),
            tr!("Tavane", "Ceilings"),
            tr!("Plane înclinate", "Sloped planes"),
            tr!("Uși", "Doors"),
            tr!("Mese", "Tables"),
            tr!("Scaune", "Seats"),
            tr!("Mobilier", "Furniture"),
            tr!("Țevi", "Pipes"),
        ][self as usize]
    }
    /// The LAS class the preview colours the points with (64 and up are the user-defined classes of LAS 1.4).
    pub fn class(self) -> u8 {
        [6, 9, 64, 4, 65, 66, 67, 68, 10][self as usize]
    }
}

#[derive(Clone, Debug)]
pub enum Shape {
    /// the rectangle around the points of the plane
    Plane { corners: [[f32; 3]; 4] },
    Pipe { a: [f32; 3], b: [f32; 3], r: f32 },
}

#[derive(Clone, Debug)]
pub struct Object {
    pub kind: Kind,
    pub shape: Shape,
    pub points: usize,
    /// how far (m) the points lay from the plane or the cylinder, as a root mean square
    pub rms: f32,
}

impl Object {
    pub fn describe(&self) -> String {
        match &self.shape {
            Shape::Plane { corners: c } => {
                let len = |a: [f32; 3], b: [f32; 3]| dist2(a, b).sqrt();
                format!("{:.1} × {:.1} m, ±{:.0} mm", len(c[0], c[1]), len(c[0], c[3]), self.rms * 1000.0)
            }
            Shape::Pipe { a, b, r } => format!("Ø{:.0} mm, {:.1} m, ±{:.0} mm", r * 2000.0, dist2(*a, *b).sqrt(), self.rms * 1000.0),
        }
    }
}

pub struct Detection {
    pub origin: [f64; 3],
    pub objects: Vec<Object>,
    /// The thinned scan, coloured by what was found in it.
    pub cloud: Arc<Cloud>,
    /// For each point of `cloud`: 0 for none, else the object's index + 1.
    owner: Vec<u32>,
    pub spacing: f32,
}

impl Detection {
    pub fn remove(&mut self, i: usize) {
        self.objects.remove(i);
        for o in &mut self.owner {
            *o = match (*o as usize).cmp(&(i + 1)) {
                std::cmp::Ordering::Less => *o,
                std::cmp::Ordering::Equal => 0,
                std::cmp::Ordering::Greater => *o - 1,
            };
        }
        self.recolor();
    }

    fn recolor(&mut self) {
        for (p, &o) in Arc::make_mut(&mut self.cloud).points.iter_mut().zip(&self.owner) {
            p.class = if o == 0 { 1 } else { self.objects[o as usize - 1].kind.class() };
        }
    }
}

pub(super) fn v(p: [f32; 3]) -> V {
    V::new(p[0] as f64, p[1] as f64, p[2] as f64)
}
pub(super) fn f(p: V) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

/// Centre and normal of the plane that fits the points best.
fn fit_plane(pts: &[Node], ids: &[u32]) -> (V, V) {
    let c = ids.iter().fold(V::zeros(), |a, &i| a + v(pts[i as usize].pos)) / ids.len() as f64;
    let mut m = Matrix3::zeros();
    for &i in ids {
        let d = v(pts[i as usize].pos) - c;
        m += d * d.transpose();
    }
    let e = SymmetricEigen::new(m);
    (c, e.eigenvectors.column(e.eigenvalues.imin()).into_owned())
}

/// The value at `t` (0..1) of a list.
pub(super) fn pick(sorted: &[f64], t: f64) -> f64 {
    sorted[((sorted.len() - 1) as f64 * t) as usize]
}

/// The rectangle around the points of a plane, without the stray ones, and its two sides.
pub(super) fn rectangle(pts: &[Node], ids: &[u32], c: V, n: V) -> ([[f32; 3]; 4], f64, f64) {
    let (u, w) = if n.z.abs() < 0.5 {
        // a wall: one side along the floor, the other up
        let u = n.cross(&V::z()).normalize();
        (u, n.cross(&u))
    } else {
        // else along the directions the points spread most
        let e1 = n.cross(&if n.x.abs() < 0.9 { V::x() } else { V::y() }).normalize();
        let e2 = n.cross(&e1);
        let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
        for &i in ids {
            let d = v(pts[i as usize].pos) - c;
            let (x, y) = (d.dot(&e1), d.dot(&e2));
            (sxx, syy, sxy) = (sxx + x * x, syy + y * y, sxy + x * y);
        }
        let t = 0.5 * (2.0 * sxy).atan2(sxx - syy);
        let u = e1 * t.cos() + e2 * t.sin();
        (u, n.cross(&u))
    };
    let range = |axis: V| {
        let mut d: Vec<f64> = ids.iter().map(|&i| (v(pts[i as usize].pos) - c).dot(&axis)).collect();
        d.sort_by(f64::total_cmp);
        (pick(&d, 0.005), pick(&d, 0.995))
    };
    let ((u0, u1), (w0, w1)) = (range(u), range(w));
    let at = |a: f64, b: f64| f(c + u * a + w * b);
    ([at(u0, w0), at(u1, w0), at(u1, w1), at(u0, w1)], u1 - u0, w1 - w0)
}

/// Planes: grow from a seed while the next point has the same normal and lies on the same plane.
fn planes(pts: &[Node], s: f32, ix: &Index, label: &mut [u32], objs: &mut Vec<Object>, cancel: &AtomicBool, say: &dyn Fn(f32, &str)) -> Result<()> {
    let tol = (s as f64 * 0.7).max(0.015);
    let reach = (s * 2.5).powi(2);
    let min_pts = ((1.0 / (s * s)) as usize).max(60);
    // 18 degrees
    let cos = 0.965;
    let (mut members, mut stack): (Vec<u32>, Vec<u32>) = (Vec::new(), Vec::new());
    for seed in 0..pts.len() {
        if label[seed] != 0 {
            continue;
        }
        if seed % 8192 == 0 {
            ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
            say(0.15 + 0.45 * seed as f32 / pts.len() as f32, tr!("Caut pereți și planșee", "Looking for walls and floors"));
        }
        let id = objs.len() as u32 + 2;
        let (mut c, mut n) = (v(pts[seed].pos), v(pts[seed].n));
        label[seed] = id;
        members.clear();
        members.push(seed as u32);
        stack.clear();
        stack.push(seed as u32);
        let mut refit = 32;
        while let Some(i) = stack.pop() {
            let p = pts[i as usize].pos;
            for j in ix.near(p) {
                let q = &pts[j as usize];
                // labels 0 (free) and 1 (tried, too small) can still join
                if label[j as usize] > 1 || dist2(q.pos, p) > reach || v(q.n).dot(&n).abs() < cos || (v(q.pos) - c).dot(&n).abs() > tol {
                    continue;
                }
                label[j as usize] = id;
                members.push(j);
                stack.push(j);
            }
            if members.len() >= refit {
                refit *= 2;
                (c, n) = fit_plane(pts, &members);
            }
        }
        let mut ok = members.len() >= min_pts;
        if ok {
            (c, n) = fit_plane(pts, &members);
            let rms = (members.iter().map(|&i| (v(pts[i as usize].pos) - c).dot(&n).powi(2)).sum::<f64>() / members.len() as f64).sqrt();
            let (corners, a, b) = rectangle(pts, &members, c, n);
            ok = rms < tol && a.min(b) >= 0.5;
            if ok {
                let kind = if n.z.abs() > 0.9 {
                    Kind::Floor
                } else if n.z.abs() < 0.3 {
                    Kind::Wall
                } else {
                    Kind::Slope
                };
                objs.push(Object { kind, shape: Shape::Plane { corners }, points: members.len(), rms: rms as f32 });
            }
        }
        if !ok {
            for &i in &members {
                label[i as usize] = 1;
            }
        }
    }
    Ok(())
}

/// A circle seen along an axis, with the points that lie on it.
struct Candidate {
    centre: V,
    axis: V,
    r: f64,
    inliers: usize,
}

struct Limits {
    s: f64,
    tol: f64,
    r_min: f64,
    r_max: f64,
}

/// Does the point lie on the cylinder, with its normal pointing away from the axis?
fn on_cylinder(p: &Node, centre: V, axis: V, r: f64, l: &Limits) -> bool {
    let n = v(p.n);
    if n.dot(&axis).abs() > 0.3 {
        return false;
    }
    let q = v(p.pos) - centre;
    let q = q - axis * q.dot(&axis);
    let d = q.norm();
    (d - r).abs() < l.tol && n.dot(&q).abs() > 0.85 * d
}

/// Two points of the same ring give the axis (both normals are perpendicular to it) and the centre (where the normals meet).
fn trial(t: u64, pts: &[Node], comp: &[u32], l: &Limits) -> Option<Candidate> {
    let mut rng = StdRng::seed_from_u64(t);
    let a = &pts[comp[rng.gen_range(0..comp.len())] as usize];
    let (pa, na) = (v(a.pos), v(a.n));
    for _ in 0..16 {
        let b = &pts[comp[rng.gen_range(0..comp.len())] as usize];
        let (pb, nb) = (v(b.pos), v(b.n));
        let d = (pb - pa).norm();
        if d < 3.0 * l.s || d > 2.0 * l.r_max {
            continue;
        }
        let axis = na.cross(&nb);
        if axis.norm() < 0.35 {
            continue;
        }
        let axis = axis.normalize();
        let (qa, qb) = (pa - axis * pa.dot(&axis), pb - axis * pb.dot(&axis));
        let (w, den) = (qb - qa, na.cross(&nb).dot(&axis));
        let (ta, tb) = (w.cross(&nb).dot(&axis) / den, w.cross(&na).dot(&axis) / den);
        let (ra, rb) = (ta.abs(), tb.abs());
        if ra < l.r_min || ra > l.r_max || (ra - rb).abs() > 0.35 * ra {
            continue;
        }
        let (centre, r) = (qa + na * ta, (ra + rb) * 0.5);
        let inliers = comp.iter().filter(|&&i| on_cylinder(&pts[i as usize], centre, axis, r, l)).count();
        return Some(Candidate { centre, axis, r, inliers });
    }
    None
}

/// Improves a candidate with all its points, and accepts it only if it looks like a pipe: long enough and
/// seen from enough sides and along its whole length. Returns the pipe and the points on it.
fn refine(c: &Candidate, pts: &[Node], comp: &[u32], l: &Limits) -> Option<(Object, Vec<u32>)> {
    let inl = |centre, axis, r| comp.iter().copied().filter(|&i| on_cylinder(&pts[i as usize], centre, axis, r, l)).collect::<Vec<u32>>();
    let first = inl(c.centre, c.axis, c.r);
    // the axis: the direction all normals are perpendicular to
    let mut m = Matrix3::zeros();
    for &i in &first {
        let n = v(pts[i as usize].n);
        m += n * n.transpose();
    }
    let e = SymmetricEigen::new(m);
    let axis: V = e.eigenvectors.column(e.eigenvalues.imin()).into_owned();
    let p0 = first.iter().fold(V::zeros(), |a, &i| a + v(pts[i as usize].pos)) / first.len() as f64;
    let e1 = axis.cross(&if axis.x.abs() < 0.9 { V::x() } else { V::y() }).normalize();
    let e2 = axis.cross(&e1);
    // circle through the points seen along the axis: x² + y² + A x + B y + C = 0, least squares
    let (mut a, mut rhs) = (Matrix3::zeros(), V::zeros());
    for &i in &first {
        let d = v(pts[i as usize].pos) - p0;
        let (x, y) = (d.dot(&e1), d.dot(&e2));
        let row = V::new(x, y, 1.0);
        a += row * row.transpose();
        rhs -= row * (x * x + y * y);
    }
    let abc = a.lu().solve(&rhs)?;
    let r = (abc.x * abc.x / 4.0 + abc.y * abc.y / 4.0 - abc.z).max(0.0).sqrt();
    if r < l.r_min || r > l.r_max {
        return None;
    }
    let centre = p0 + e1 * (-abc.x / 2.0) + e2 * (-abc.y / 2.0);
    let on = inl(centre, axis, r);
    if on.len() < 120 {
        return None;
    }
    let (mut along, mut angle): (Vec<f64>, [usize; 12]) = (Vec::with_capacity(on.len()), [0; 12]);
    for &i in &on {
        let d = v(pts[i as usize].pos) - centre;
        along.push(d.dot(&axis));
        let t = d.dot(&e2).atan2(d.dot(&e1));
        angle[(((t / std::f64::consts::TAU + 0.5) * 12.0) as usize).min(11)] += 1;
    }
    along.sort_by(f64::total_cmp);
    let (t0, t1) = (pick(&along, 0.01), pick(&along, 0.99));
    if t1 - t0 < 3.0 * r {
        return None;
    }
    // the longest unbroken arc (in 30 degree steps) over which every step holds at least `share` of the points
    let arc = |share: f64| {
        let seen = angle.map(|n| n as f64 >= (share * on.len() as f64).max(3.0));
        (0..12).map(|s| (0..12).take_while(|k| seen[(s + k) % 12]).count()).max().unwrap_or(0)
    };
    // the points of the group between the axis and the wall, and those near the wall
    let (mut inside, mut ring) = (0usize, 0usize);
    for &i in comp {
        let d = v(pts[i as usize].pos) - centre;
        let (a, q) = (d.dot(&axis), (d - axis * d.dot(&axis)).norm());
        if a >= t0 && a <= t1 {
            inside += (q < 0.6 * r) as usize;
            ring += (q > 0.6 * r && q < 1.4 * r) as usize;
        }
    }
    let rms = (on.iter().map(|&i| { let d = v(pts[i as usize].pos) - centre; ((d - axis * d.dot(&axis)).norm() - r).powi(2) }).sum::<f64>() / on.len() as f64).sqrt();
    let n = on.len() as f64;
    if arc(0.01) >= 10 {
        // seen nearly all round (300 degrees): a pipe, unless the circle only sits in a cloud of other things
        if inside as f64 > 0.5 * n || n < 0.25 * ring as f64 {
            return None;
        }
    } else {
        // seen from one side: at least 150 degrees (a rounded corner shows a quarter), hollow (a plate or a wall the
        // circle only touches fills it), and round to a few percent of the radius (furniture and clutter are not)
        if arc(0.03) < 5 || inside as f64 > 0.08 * n || rms > 0.05 * r + 0.004 {
            return None;
        }
    }
    let step = r.max(4.0 * l.s);
    let bins = ((t1 - t0) / step).ceil() as usize + 1;
    let mut covered = vec![false; bins];
    for &t in along.iter().filter(|&&t| t >= t0 && t <= t1) {
        covered[((t - t0) / step) as usize] = true;
    }
    if (covered.iter().filter(|&&b| b).count() as f64) < 0.6 * bins as f64 {
        return None;
    }
    let shape = Shape::Pipe { a: f(centre + axis * t0), b: f(centre + axis * t1), r: r as f32 };
    Some((Object { kind: Kind::Pipe, shape, points: on.len(), rms: rms as f32 }, on))
}

/// Pipes: what the planes left is split into groups of touching points, each group is searched for cylinders.
fn pipes(pts: &[Node], s: f32, ix: &Index, label: &mut [u32], objs: &mut Vec<Object>, cancel: &AtomicBool, say: &dyn Fn(f32, &str)) -> Result<()> {
    let l = Limits { s: s as f64, tol: (s as f64).max(0.01), r_min: (2.0 * s as f64).max(0.015), r_max: 1.0 };
    let reach = (s * 2.5).powi(2);
    let mut seen = vec![false; pts.len()];
    let mut stack = Vec::new();
    for seed in 0..pts.len() {
        if label[seed] > 1 || seen[seed] {
            continue;
        }
        ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
        say(0.65 + 0.3 * seed as f32 / pts.len() as f32, tr!("Caut țevi", "Looking for pipes"));
        let mut comp = vec![seed as u32];
        seen[seed] = true;
        stack.push(seed as u32);
        while let Some(i) = stack.pop() {
            for j in ix.near(pts[i as usize].pos) {
                if label[j as usize] <= 1 && !seen[j as usize] && dist2(pts[j as usize].pos, pts[i as usize].pos) <= reach {
                    seen[j as usize] = true;
                    comp.push(j);
                    stack.push(j);
                }
            }
        }
        // a pipe in a group, then the same search in what remains; a circle that is not a pipe takes its points
        // out of the search, so the next best one is tried
        let mut misses = 0;
        for round in 0..200u64 {
            if comp.len() < 120 || misses >= 12 {
                break;
            }
            ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
            let best = (0..400u64).into_par_iter().filter_map(|t| trial(round * 400 + t, pts, &comp, &l)).max_by_key(|c| c.inliers);
            let Some(c) = best.filter(|c| c.inliers >= 120) else { break };
            match refine(&c, pts, &comp, &l) {
                Some((obj, on)) => {
                    let id = objs.len() as u32 + 2;
                    for &i in &on {
                        label[i as usize] = id;
                    }
                    objs.push(obj);
                    comp.retain(|&i| label[i as usize] <= 1);
                    misses = 0;
                }
                None => {
                    comp.retain(|&i| !on_cylinder(&pts[i as usize], c.centre, c.axis, c.r, &l));
                    misses += 1;
                }
            }
        }
    }
    Ok(())
}

/// A strip of a pipe wall seen as a plane: it touches a pipe, runs along its axis and is no wider than the pipe.
fn is_pipe_strip(o: &Object, pipes: &[(V, V, f64)]) -> bool {
    let Shape::Plane { corners: c } = &o.shape else { return false };
    let (p0, p1, p3) = (v(c[0]), v(c[1]), v(c[3]));
    let n = (p1 - p0).cross(&(p3 - p0)).normalize();
    let centre = (p0 + v(c[2])) * 0.5;
    let width = (p1 - p0).norm().min((p3 - p0).norm());
    pipes.iter().any(|&(a, d, r)| {
        let off = centre - a;
        let lateral = (off - d * off.dot(&d)).norm();
        n.dot(&d).abs() < 0.25 && (n.dot(&off).abs() - r).abs() < 0.2 * r + 0.03 && lateral < 1.3 * r && width < 2.2 * r
    })
}

pub fn detect(cloud: &Cloud, quality: Quality, cancel: &AtomicBool, say: &dyn Fn(f32, &str)) -> Result<Detection> {
    say(0.02, tr!("Uniformizez punctele", "Evening out the points"));
    let (pts, s) = prepared(cloud, quality);
    ensure!(pts.len() >= 200, tr!("Prea puține puncte pentru detecție.", "Too few points for detection."));
    ensure!(!cancel.load(Ordering::Relaxed), tr!("Oprit.", "Stopped."));
    let ix = Index::new(&pts, s * 3.0);
    let (mut label, mut objs) = (vec![0u32; pts.len()], Vec::new());
    planes(&pts, s, &ix, &mut label, &mut objs, cancel, say)?;
    pipes(&pts, s, &ix, &mut label, &mut objs, cancel, say)?;
    say(0.96, tr!("Măsor pe toate punctele", "Measuring on all the points"));
    super::refine::refine(cloud, &pts, s, &label, &mut objs);
    say(0.97, tr!("Aranjez rezultatul", "Arranging the result"));
    // planes that are only strips of a pipe wall are not walls
    let axes: Vec<(V, V, f64)> = objs.iter().filter_map(|o| if let Shape::Pipe { a, b, r } = o.shape { Some((v(a), (v(b) - v(a)).normalize(), r as f64)) } else { None }).collect();
    let strip: Vec<bool> = objs.iter().map(|o| is_pipe_strip(o, &axes)).collect();
    super::semantic::classify(&mut objs);
    // largest first within each kind, as the lists show them
    let mut order: Vec<usize> = (0..objs.len()).filter(|&i| !strip[i]).collect();
    order.sort_by_key(|&i| (objs[i].kind as usize, std::cmp::Reverse(objs[i].points)));
    let mut new_id = vec![0u32; objs.len()];
    for (pos, &old) in order.iter().enumerate() {
        new_id[old] = pos as u32 + 1;
    }
    let owner: Vec<u32> = label.iter().map(|&l| if l >= 2 { new_id[l as usize - 2] } else { 0 }).collect();
    let objects = order.iter().map(|&i| objs[i].clone()).collect();
    let points = pts.iter().map(|n| Pt { pos: n.pos, rgb: n.rgb, intensity: 0, class: 1, file: 0, _pad: [0; 2] }).collect();
    let cloud = Cloud {
        origin: cloud.origin,
        points,
        total: pts.len() as u64,
        has_rgb: cloud.has_rgb,
        colourful: cloud.colourful,
        gain: cloud.gain,
        min: cloud.min,
        max: cloud.max,
        core: cloud.core,
        // reordering is not allowed here: `owner` follows the order of these points
        cells: Vec::new(),
    };
    let mut d = Detection { origin: cloud.origin, objects, cloud: Arc::new(cloud), owner, spacing: s };
    d.recolor();
    Ok(d)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall, a floor and a pipe of 100 mm radius with a little noise.
    fn scene() -> Cloud {
        let mut rng = StdRng::seed_from_u64(7);
        let mut points = Vec::new();
        let mut put = |p: [f32; 3], rng: &mut StdRng| {
            let j = |rng: &mut StdRng| rng.gen_range(-0.002..0.002f32);
            points.push(Pt { pos: [p[0] + j(rng), p[1] + j(rng), p[2] + j(rng)], rgb: [200; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] });
        };
        for a in 0..400 {
            for b in 0..250 {
                put([0.0, a as f32 * 0.015, b as f32 * 0.012], &mut rng); // wall x = 0, 6 x 3 m
            }
        }
        for a in 0..300 {
            for b in 0..400 {
                put([a as f32 * 0.015, b as f32 * 0.015, 0.0], &mut rng); // floor, 4.5 x 6 m
            }
        }
        for a in 0..300 {
            for k in 0..60 {
                let t = k as f32 / 60.0 * std::f32::consts::TAU;
                put([2.5 + 0.1 * t.cos(), 0.5 + a as f32 * 0.01, 1.5 + 0.1 * t.sin()], &mut rng); // pipe along y
            }
        }
        Cloud { total: points.len() as u64, points, min: [0.0; 3], max: [4.5, 6.0, 3.0], core: [[0.0; 3], [4.5, 6.0, 3.0]], gain: 1.0, ..Default::default() }
    }

    #[test]
    fn finds_the_wall_the_floor_and_the_pipe() {
        let d = detect(&scene(), Quality::Normal, &AtomicBool::new(false), &|_, _| {}).unwrap();
        let count = |k| d.objects.iter().filter(|o| o.kind == k).count();
        assert!(count(Kind::Wall) >= 1 && count(Kind::Floor) >= 1 && count(Kind::Ceiling) == 0, "{:?}", d.objects.iter().map(|o| (o.kind, o.describe())).collect::<Vec<_>>());
        let pipes: Vec<_> = d.objects.iter().filter(|o| o.kind == Kind::Pipe).collect();
        assert_eq!(pipes.len(), 1, "{:?}", d.objects.iter().map(|o| (o.kind, o.describe())).collect::<Vec<_>>());
        let Shape::Pipe { r, a, b } = pipes[0].shape else { unreachable!() };
        assert!((r - 0.1).abs() < 0.01, "radius {r}");
        assert!((dist2(a, b).sqrt() - 3.0).abs() < 0.3);
    }

    #[test]
    fn a_section_box_limits_the_detection() {
        // around the pipe, clear of the wall and the floor
        let cut = scene().inside([1.5, 0.0, 0.5], [3.5, 6.0, 2.5]);
        let d = detect(&cut, Quality::Normal, &AtomicBool::new(false), &|_, _| {}).unwrap();
        assert_eq!(d.objects.iter().map(|o| o.kind).collect::<Vec<_>>(), [Kind::Pipe]);
    }

    fn cloud_of(points: Vec<[f32; 3]>) -> Cloud {
        let mut rng = StdRng::seed_from_u64(11);
        let pts: Vec<Pt> = points.iter().map(|p| Pt { pos: p.map(|c| c + rng.gen_range(-0.004..0.004f32)), rgb: [200; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] }).collect();
        Cloud { total: pts.len() as u64, points: pts, min: [-1.0; 3], max: [7.0; 3], core: [[-1.0; 3], [7.0; 3]], gain: 1.0, ..Default::default() }
    }
    /// a 6 x 3 m wall at x = 0
    fn wall() -> Vec<[f32; 3]> {
        (0..300).flat_map(|a| (0..150).map(move |b| [0.0, a as f32 * 0.02, b as f32 * 0.02])).collect()
    }
    fn pipes_in(points: Vec<[f32; 3]>) -> Vec<Object> {
        let d = detect(&cloud_of(points), Quality::Normal, &AtomicBool::new(false), &|_, _| {}).unwrap();
        d.objects.into_iter().filter(|o| o.kind == Kind::Pipe).collect()
    }

    /// 300 mm pipe along a wall, seen only from the room: 200 degrees of the circle, the rest is against the wall
    #[test]
    fn a_pipe_seen_from_one_side_is_found() {
        let mut p = wall();
        for a in 0..250 {
            for k in 0..40 {
                let t = (k as f32 / 40.0 - 0.5) * 200f32.to_radians();
                p.push([0.16 + 0.15 * t.cos(), 1.0 + a as f32 * 0.02, 1.5 + 0.15 * t.sin()]);
            }
        }
        let found = pipes_in(p);
        assert_eq!(found.len(), 1, "{found:?}");
    }

    /// the rounded corner between two walls is a quarter of a circle
    #[test]
    fn a_rounded_corner_is_not_a_pipe() {
        let mut p: Vec<[f32; 3]> = Vec::new();
        for a in 0..300 {
            for b in 0..150 {
                let (y, z) = (a as f32 * 0.02, b as f32 * 0.02);
                p.push([0.0, y, z]);
                p.push([0.2 + y * 0.0 + 0.0, y, z]); // placeholder keeps the density of the wall behind
            }
        }
        p.clear();
        for a in 0..300 {
            for b in 0..150 {
                let (u, z) = (a as f32 * 0.02, b as f32 * 0.02);
                p.push([0.0, 0.3 + u, z]); // wall along y, from y = 0.3
                p.push([0.3 + u, 0.0, z]); // wall along x, from x = 0.3
            }
            for k in 0..15 {
                let t = k as f32 / 15.0 * std::f32::consts::FRAC_PI_2;
                for b in 0..150 {
                    p.push([0.3 - 0.3 * t.sin(), 0.3 - 0.3 * t.cos(), b as f32 * 0.02]);
                }
            }
        }
        let found = pipes_in(p);
        assert!(found.is_empty(), "{found:?}");
    }

    /// a board with an upright board at each end: solid between two strips
    #[test]
    fn a_plate_between_two_strips_is_not_a_pipe() {
        let mut p = Vec::new();
        for a in 0..250 {
            let y = a as f32 * 0.02;
            for c in 0..30 {
                p.push([2.0 + c as f32 * 0.02, y, 0.8]);
            }
            for h in 0..25 {
                p.push([2.0, y, 0.8 + h as f32 * 0.02]);
                p.push([2.6, y, 0.8 + h as f32 * 0.02]);
            }
        }
        let found = pipes_in(p);
        assert!(found.is_empty(), "{found:?}");
    }

    /// A large floor makes the detection points coarse (several cm); the wall and the pipe seen from one side must still
    /// come out to the millimetre, as they are measured on all the points.
    #[test]
    fn sizes_are_measured_on_all_the_points() {
        let mut p: Vec<[f32; 3]> = (0..1500).flat_map(|a| (0..1000).map(move |b| [a as f32 * 0.02, b as f32 * 0.02, 0.0])).collect();
        p.extend((0..500).flat_map(|a| (0..250).map(move |b| [3.013, a as f32 * 0.012, 0.5 + b as f32 * 0.012])));
        for a in 0..800 {
            for k in 0..80 {
                let t = (k as f32 / 80.0 - 0.5) * 180f32.to_radians();
                p.push([10.0 + 0.207 * t.cos(), 2.0 + a as f32 * 0.01, 1.5 + 0.207 * t.sin()]);
            }
        }
        let mut c = cloud_of(p);
        (c.max, c.core[1]) = ([30.0, 20.0, 4.0], [30.0, 20.0, 4.0]);
        let d = detect(&c, Quality::Fast, &AtomicBool::new(false), &|_, _| {}).unwrap();
        assert!(d.spacing > 0.04, "spacing {}", d.spacing);
        let pipe = d.objects.iter().find_map(|o| if let Shape::Pipe { r, a, .. } = o.shape { Some((r, a)) } else { None }).expect("pipe");
        assert!((pipe.0 - 0.207).abs() < 0.002, "radius {}", pipe.0);
        assert!((pipe.1[0] - 10.0).abs() < 0.003 && (pipe.1[2] - 1.5).abs() < 0.003, "axis {:?}", pipe.1);
        let x = d.objects.iter().find_map(|o| match o.shape {
            Shape::Plane { corners } if o.kind != Kind::Floor && (corners[0][0] - 3.0).abs() < 0.1 => Some(corners.map(|c| c[0])),
            _ => None,
        });
        for x in x.expect("wall") {
            assert!((x - 3.013).abs() < 0.001, "wall at {x}");
        }
    }
}

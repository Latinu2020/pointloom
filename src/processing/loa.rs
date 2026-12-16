//! How far the scan lies from the modelled elements: the distance of a point to an element, the fine fit of a pipe,
//! the figures for a report with their USIBD LOA band, and the colouring of the scan by deviation.

use super::catalog::{nearest_pipe, Item, Section};
use super::cloud::{Cloud, Pt};
use super::fit::{self, Member, Role};
use nalgebra::{SMatrix, SVector, Vector3};
use rayon::prelude::*;

/// Points farther than this from an element's surface are not taken as its points (the upper edge of LOA20).
pub const GATE: f64 = 0.05;

/// USIBD LOA bands by the 95th percentile of the deviation, in metres: up to the figure, that level.
const BANDS: [(f64, &str); 4] = [(0.001, "LOA50"), (0.005, "LOA40"), (0.015, "LOA30"), (0.05, "LOA20")];

/// The signed distance (m) of `p` to the surface of `m`; `None` beyond its ends.
pub fn distance(m: &Member, p: [f64; 3]) -> Option<f64> {
    if m.role == Role::Slab {
        let Section::Rect { h, .. } = m.item.sec else { return None };
        // the middle of the thickness is at `start`, so both faces are within one thickness of the top
        return fit::slab_over(m, p, h + GATE).then(|| (p[2] - m.start[2]).abs() - h / 2.0);
    }
    let q = Vector3::from(p) - Vector3::from(m.start);
    let (a, x) = (Vector3::from(m.axis), Vector3::from(m.xdir));
    let t = q.dot(&a);
    if t < 0.0 || t > m.length {
        return None;
    }
    let at = [q.dot(&x), q.dot(&a.cross(&x))];
    Some(match m.item.sec {
        Section::Circle { d } | Section::Tube { d, .. } => (q - a * t).norm() - d / 2.0,
        _ => {
            let ring = m.item.sec.outline();
            let near = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(&s, &e)| fit::seg_dist(at, s, e)).fold(f64::MAX, f64::min);
            if fit::inside_ring(&ring, at) { -near } else { near }
        }
    })
}

/// The box that holds `m` and the points within `GATE` of it.
fn bounds(m: &Member) -> [[f32; 3]; 2] {
    let side = match m.outline.first() {
        Some(ring) => ring.iter().map(|p| p[1].abs()).fold(0.0, f64::max),
        None => 0.0,
    };
    let reach = side.max(m.item.sec.diag() / 2.0) + GATE;
    let ends = [0.0, m.length].map(|t| [0, 1, 2].map(|k| m.start[k] + m.axis[k] * t));
    [
        [0, 1, 2].map(|k| (ends[0][k].min(ends[1][k]) - reach) as f32),
        [0, 1, 2].map(|k| (ends[0][k].max(ends[1][k]) + reach) as f32),
    ]
}

/// The points within `GATE` of `m`, with their signed distances.
fn near(cloud: &Cloud, m: &Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Vec<([f64; 3], f64)> {
    let [lo, hi] = bounds(m);
    cloud
        .near_box(lo, hi)
        .into_iter()
        .flatten()
        .filter(|p| (0..3).all(|k| p.pos[k] >= lo[k] && p.pos[k] <= hi[k]) && keep(&p.pos))
        .filter_map(|p| {
            let p = p.pos.map(|c| c as f64);
            distance(m, p).filter(|d| d.abs() <= GATE).map(|d| (p, d))
        })
        .collect()
}

/// The rms of the distances of `pts` to `m`, each counted as no more than 15 mm: the same points judge two fits
/// fairly, since none can be dropped to look better.
fn capped_rms(m: &Member, pts: &[[f64; 3]]) -> f64 {
    let sum: f64 = pts.iter().map(|&p| distance(m, p).map_or(0.015, |d| d.abs().min(0.015)).powi(2)).sum();
    (sum / pts.len().max(1) as f64).sqrt()
}

/// `capped_rms` of two fits of an element over the points near the first.
pub fn compare(cloud: &Cloud, old: &Member, new: &Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> (f64, f64) {
    let pts: Vec<[f64; 3]> = near(cloud, old, keep).into_iter().map(|p| p.0).collect();
    (capped_rms(old, &pts), capped_rms(new, &pts))
}

/// Whether `after`, moved and trimmed by a fitting, still lies on the points as well as `before` did along the same
/// stretch: within a millimetre.
pub fn keeps_fit(cloud: &Cloud, before: &Member, after: &Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> bool {
    let axis = Vector3::from(before.axis);
    let from = (Vector3::from(after.start) - Vector3::from(before.start)).dot(&axis);
    let to = from + after.length * Vector3::from(after.axis).dot(&axis);
    let (lo, hi) = (from.min(to).max(0.0), from.max(to).min(before.length));
    if hi - lo < 0.1 {
        return true;
    }
    let mut stretch = before.clone();
    (stretch.start, stretch.length) = ([0, 1, 2].map(|k| before.start[k] + before.axis[k] * lo), hi - lo);
    let (old, new) = compare(cloud, &stretch, after, keep);
    new < old + 0.001
}

/// Fits a pipe's axis and, when enough of its round is seen, its diameter to all the points near it by least squares,
/// giving less weight to the ones far off (flanges, supports, a wall beside it). True when `m` became better.
pub fn fine_pipe(cloud: &Cloud, m: &mut Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> bool {
    let Section::Circle { d: d0 } = m.item.sec else { return false };
    let all: Vec<[f64; 3]> = near(cloud, m, keep).into_iter().map(|p| p.0).collect();
    if all.len() < 200 {
        return false;
    }
    let pts: Vec<Vector3<f64>> = all.iter().step_by((all.len() / 60_000).max(1)).map(|&p| Vector3::from(p)).collect();
    let axis0 = Vector3::from(m.axis);
    // the diameter is fitted only with a quarter of the round or more in sight, or it cannot be told from the position
    let free = {
        let u = axis0.cross(&if axis0.z.abs() < 0.9 { Vector3::z() } else { Vector3::x() }).normalize();
        let v = axis0.cross(&u);
        let mut bins = [0usize; 36];
        for p in &pts {
            let q = p - Vector3::from(m.start);
            bins[((q.dot(&v).atan2(q.dot(&u)) / std::f64::consts::TAU + 0.5) * 36.0) as usize % 36] += 1;
        }
        bins.iter().filter(|&&n| n * 300 > pts.len()).count() >= 10
    };
    let (mut c, mut d, mut r) = (Vector3::from(m.start) + axis0 * m.length / 2.0, axis0, d0 / 2.0);
    let mut window: f64 = GATE;
    for _ in 0..30 {
        let u = d.cross(&if d.z.abs() < 0.9 { Vector3::z() } else { Vector3::x() }).normalize();
        let v = d.cross(&u);
        let (mut a, mut b) = (SMatrix::<f64, 5, 5>::zeros(), SVector::<f64, 5>::zeros());
        let mut off = Vec::with_capacity(pts.len());
        for p in &pts {
            let q = p - c;
            let t = q.dot(&d);
            let radial = q - d * t;
            let rho = radial.norm();
            let e = rho - r;
            if e.abs() >= window || rho < 1e-6 {
                continue;
            }
            off.push(e.abs());
            let w = (1.0 - (e / window).powi(2)).powi(2);
            let n = radial / rho;
            let j = SVector::<f64, 5>::from([-n.dot(&u), -n.dot(&v), -t * n.dot(&u), -t * n.dot(&v), if free { -1.0 } else { 0.0 }]);
            a += j * j.transpose() * w;
            b += j * (e * w);
        }
        if off.len() < 100 {
            return false;
        }
        for k in 0..5 {
            a[(k, k)] += 1e-9 + a[(k, k)] * 1e-6;
        }
        let Some(step) = a.cholesky().map(|x| x.solve(&-b)) else { return false };
        c += u * step[0] + v * step[1];
        d = (d + u * step[2] + v * step[3]).normalize();
        r += step[4];
        let mid = off.len() / 2;
        let spread = 1.4826 * *off.select_nth_unstable_by(mid, f64::total_cmp).1;
        window = (window * 0.8).max(3.0 * spread).clamp(0.006, GATE);
    }
    // a fit that wandered off is not the same pipe
    if d.dot(&axis0) < 2f64.to_radians().cos() || (2.0 * r - d0).abs() > 0.08 * d0 {
        return false;
    }
    let mut new = m.clone();
    let start = c + d * (Vector3::from(m.start) - c).dot(&d);
    let x = d.cross(&if d.z.abs() < 0.9 { Vector3::z() } else { Vector3::x() }).normalize();
    (new.start, new.axis, new.xdir) = (start.into(), d.into(), x.into());
    if free {
        let name = nearest_pipe(2.0 * r).map_or_else(|| format!("D{:.0}", r * 2000.0), |i| i.name);
        new.item = Item { name, sec: Section::Circle { d: 2.0 * r } };
    }
    if capped_rms(&new, &all) >= capped_rms(m, &all) {
        return false;
    }
    *m = new;
    true
}

/// Fits the faces of a wall or a slab to the points near them: each face's offset by a robust line (a wall may also
/// turn a little about its middle), the thickness when both faces are seen. True when `m` became better.
/// A wall seen from one side only is detected with its face on its middle line: finds the face in the points and puts
/// the wall behind it, on the side where there are fewer points (the scanner cannot see behind the face).
fn seat_wall(cloud: &Cloud, m: &Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Option<Member> {
    let Section::Rect { w, h } = m.item.sec else { return None };
    let (a, x) = (Vector3::from(m.axis), Vector3::from(m.xdir));
    let n = a.cross(&x).normalize();
    let mut wide = m.clone();
    wide.item.sec = Section::Rect { w, h: h + 1.0 };
    let [lo, hi] = bounds(&wide);
    let reach = h / 2.0 + 0.45;
    let d: Vec<f64> = cloud
        .near_box(lo, hi)
        .into_iter()
        .flatten()
        .filter(|p| keep(&p.pos))
        .filter_map(|p| {
            let q = Vector3::from(p.pos.map(|c| c as f64)) - Vector3::from(m.start);
            let t = q.dot(&a);
            (t > 0.0 && t < m.length && q.dot(&x).abs() < w / 2.0).then(|| q.dot(&n)).filter(|d| d.abs() < reach)
        })
        .collect();
    let bins = ((2.0 * reach) * 100.0) as usize + 1;
    let mut count = vec![0usize; bins];
    for v in &d {
        count[((v + reach) * 100.0) as usize] += 1;
    }
    let (peak, most) = count.iter().enumerate().max_by_key(|c| *c.1).map(|(i, &c)| (i as f64 / 100.0 - reach + 0.005, c))?;
    let at = |c: f64| d.iter().filter(|v| (**v - c).abs() < 0.02).count();
    // already on a face of the model, or no clear face
    if most < 100 || peak.abs() > h / 2.0 - 0.03 || at(h / 2.0).max(at(-h / 2.0)) * 2 > at(peak) {
        return None;
    }
    let side = |s: f64| d.iter().filter(|v| (**v - peak) * s > 0.05 && (**v - peak) * s < 0.4).count();
    let behind = if side(1.0) < side(-1.0) { 1.0 } else { -1.0 };
    let mut new = m.clone();
    new.start = (Vector3::from(m.start) + n * (peak + behind * h / 2.0)).into();
    Some(new)
}

pub fn fine_plane(cloud: &Cloud, out: &mut Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> bool {
    let m = &*out;
    let Section::Rect { w, h } = m.item.sec else { return false };
    let wall = m.role == Role::Wall;
    if !wall && m.role != Role::Slab {
        return false;
    }
    let old = m.clone();
    let seated = if wall { seat_wall(cloud, m, keep) } else { None };
    // the points near the element as it was and as it is now: both fits are judged on the same ones
    let mut all: Vec<[f64; 3]> = near(cloud, m, keep).into_iter().map(|p| p.0).collect();
    if let Some(s) = &seated {
        all.extend(near(cloud, s, keep).into_iter().map(|p| p.0).filter(|p| distance(m, *p).map_or(true, |d| d.abs() > GATE)));
    }
    let m = &mut seated.clone().unwrap_or_else(|| m.clone());
    if all.len() < 200 {
        return false;
    }
    let start = Vector3::from(m.start);
    // the face normal and the direction along the face that a wall may turn in
    let (n, along) = if wall { (Vector3::from(m.axis).cross(&Vector3::from(m.xdir)).normalize(), Vector3::from(m.xdir)) } else { (Vector3::z(), Vector3::from(m.axis)) };
    let step = (all.len() / 60_000).max(1);
    let pts: Vec<(f64, f64)> = all.iter().step_by(step).map(|&p| {
        let q = Vector3::from(p) - start;
        (q.dot(&n), q.dot(&along))
    }).collect();
    // per side (+n, -n): the face's offset a and slope b, e = a + b t
    let mut fits = [None, None];
    for (k, sign) in [1.0, -1.0].into_iter().enumerate() {
        let (mut a, mut b, mut window) = (0.0, 0.0, GATE);
        let mut ok = false;
        for _ in 0..20 {
            let (mut s, mut st, mut stt, mut se, mut ste, mut count) = (0.0, 0.0, 0.0, 0.0, 0.0, 0usize);
            let mut off = Vec::new();
            for &(d, t) in &pts {
                if d * sign <= 0.0 {
                    continue;
                }
                let e = d * sign - h / 2.0 - (a + b * t);
                if e.abs() >= window {
                    continue;
                }
                let wt = (1.0 - (e / window).powi(2)).powi(2);
                let e = e + a + b * t;
                (s, st, stt, se, ste) = (s + wt, st + wt * t, stt + wt * t * t, se + wt * e, ste + wt * e * t);
                off.push((d * sign - h / 2.0 - (a + b * t)).abs());
                count += 1;
            }
            if count < 100 || s <= 0.0 {
                ok = false;
                break;
            }
            let den = s * stt - st * st;
            if wall && den > 1e-9 * s * s {
                b = (s * ste - st * se) / den;
                a = (se - b * st) / s;
            } else {
                (a, b) = (se / s, 0.0);
            }
            let mid = off.len() / 2;
            let spread = 1.4826 * *off.select_nth_unstable_by(mid, f64::total_cmp).1;
            window = (window * 0.8).max(3.0 * spread).clamp(0.006, GATE);
            ok = true;
        }
        if ok {
            fits[k] = Some((a, b));
        }
    }
    let (shift, thick, slope) = match fits {
        [Some(p), Some(q)] => ((p.0 - q.0) / 2.0, h + p.0 + q.0, (p.1 - q.1) / 2.0),
        [Some(p), None] => (p.0, h, p.1),
        [None, Some(q)] => (-q.0, h, -q.1),
        [None, None] => (0.0, h, 0.0),
    };
    // more than a few centimetres or a degree is not the same element
    let (shift, thick, slope) = if shift.abs() > 0.04 || slope.abs() > 1f64.to_radians().tan() || thick < 0.05 || (thick - h).abs() > 0.05 { (0.0, h, 0.0) } else { (shift, thick, slope) };
    let mut new = m.clone();
    new.start = (start + n * shift).into();
    if let Section::Rect { .. } = new.item.sec {
        new.item.sec = Section::Rect { w, h: thick };
    }
    if wall && slope != 0.0 {
        // turn about the wall's middle, round the vertical, so the face follows the slope
        let x = (Vector3::from(m.xdir) + n * slope).normalize();
        new.xdir = x.into();
    }
    if capped_rms(&new, &all) >= capped_rms(&old, &all) {
        return false;
    }
    if (thick - h).abs() > 0.001 {
        let base = m.item.name.split_whitespace().next().unwrap_or("").to_string();
        new.item.name = format!("{base} {:.0} cm", thick * 100.0);
    }
    *out = new;
    true
}

/// The deviation of the points of one element.
#[derive(Debug, Default, Clone, Copy)]
pub struct Dev {
    pub points: usize,
    pub rms: f64,
    pub p95: f64,
    /// the share within 5 mm
    pub within5: f64,
    /// the rms of those within 10 mm: the element's own surface, without flanges and supports beside it
    pub close: f64,
}

impl Dev {
    fn of(mut off: Vec<f64>) -> Dev {
        if off.is_empty() {
            return Dev::default();
        }
        off.iter_mut().for_each(|d| *d = d.abs());
        let n = off.len();
        let rms = (off.iter().map(|d| d * d).sum::<f64>() / n as f64).sqrt();
        let within5 = off.iter().filter(|d| **d <= 0.005).count() as f64 / n as f64;
        let (sum, count) = off.iter().filter(|d| **d <= 0.01).fold((0.0, 0usize), |a, d| (a.0 + d * d, a.1 + 1));
        let close = (sum / count.max(1) as f64).sqrt();
        let at = ((n - 1) as f64 * 0.95).round() as usize;
        let p95 = *off.select_nth_unstable_by(at, f64::total_cmp).1;
        Dev { points: n, rms, p95, within5, close }
    }

    /// `None` with too few points to say.
    pub fn loa(&self) -> Option<&'static str> {
        (self.points >= 100).then(|| BANDS.iter().find(|b| self.p95 <= b.0).map_or("LOA10", |b| b.1))
    }
}

pub fn deviation(cloud: &Cloud, m: &Member, keep: &(dyn Fn(&[f32; 3]) -> bool + Sync)) -> Dev {
    Dev::of(near(cloud, m, keep).into_iter().map(|p| p.1).collect())
}

fn role(r: Role, english: bool) -> String {
    let ro = match r {
        Role::Pipe => "Țeavă",
        Role::Beam => "Grindă",
        Role::Column => "Stâlp",
        Role::Wall => "Perete",
        Role::Slab => "Placă",
    };
    if english { format!("{r:?}") } else { ro.into() }
}

/// The report as a table. A Romanian Excel wants `;` between cells and a decimal comma.
pub fn csv(cloud: &Cloud, members: &[Member], keep: &(dyn Fn(&[f32; 3]) -> bool + Sync), english: bool) -> String {
    let sep = if english { "," } else { ";" };
    let num = |v: f64, places: usize| {
        let s = format!("{v:.places$}");
        if english { s } else { s.replace('.', ",") }
    };
    let head = if english {
        "element,role,start x (m),start y (m),start z (m),length (m),points,rms (mm),95% (mm),within 5 mm (%),rms of points within 10 mm (mm),level"
    } else {
        "element;rol;start x (m);start y (m);start z (m);lungime (m);puncte;rms (mm);95% (mm);sub 5 mm (%);rms puncte sub 10 mm (mm);nivel"
    };
    let mut out = format!("\u{feff}{head}\n");
    let mut count = std::collections::BTreeMap::new();
    for m in members {
        let d = deviation(cloud, m, keep);
        let level = d.loa().unwrap_or("-");
        *count.entry(level).or_insert(0) += 1;
        let at = [0, 1, 2].map(|k| num(cloud.origin[k] + m.start[k], 3));
        let cells = [m.item.name.replace([',', ';'], " "), role(m.role, english), at[0].clone(), at[1].clone(), at[2].clone(), num(m.length, 3), d.points.to_string(), num(d.rms * 1000.0, 1), num(d.p95 * 1000.0, 1), num(d.within5 * 100.0, 0), num(d.close * 1000.0, 1), level.to_string()];
        out += &(cells.join(sep) + "\n");
    }
    out += "\n";
    for (level, n) in count {
        out += &format!("{level}{sep}{n}\n");
    }
    out += if english {
        "\"Deviation of the scan from the fitted geometry, over the points within 50 mm of each element. It does not include the accuracy of the scanner or of the registration.\"\n"
    } else {
        "\"Abaterea scanării față de geometria potrivită, pe punctele aflate la cel mult 50 mm de fiecare element. Nu include precizia scannerului sau a înregistrării.\"\n"
    };
    out
}

/// The colour bands of the map, in metres, with their colours.
pub const COLOURS: [(f64, [u8; 3]); 3] = [(0.005, [40, 200, 90]), (0.015, [240, 200, 40]), (GATE, [235, 70, 60])];

/// The scan with every point coloured by its distance to the nearest element; dim where there is none.
pub fn map(cloud: &Cloud, members: &[Member]) -> Cloud {
    let boxes: Vec<[[f32; 3]; 2]> = members.iter().map(bounds).collect();
    let paint = |p: &mut Pt| {
        let at = p.pos.map(|c| c as f64);
        let near = members
            .iter()
            .zip(&boxes)
            .filter(|(_, b)| (0..3).all(|k| p.pos[k] >= b[0][k] && p.pos[k] <= b[1][k]))
            .filter_map(|(m, _)| distance(m, at))
            .fold(f64::MAX, |a, d| a.min(d.abs()));
        p.rgb = COLOURS.iter().find(|c| near <= c.0).map_or([62, 66, 74], |c| c.1);
    };
    let mut points = cloud.points.clone();
    points.par_iter_mut().for_each(paint);
    Cloud { points, cells: cloud.cells.clone(), origin: cloud.origin, total: cloud.total, has_rgb: true, colourful: true, gain: 1.0, min: cloud.min, max: cloud.max, core: cloud.core }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::catalog::Family;

    /// Noise of standard deviation `s`, the same on every run.
    fn noise(i: usize, s: f64) -> f64 {
        let u = |k: f64| ((i as f64 * k).sin() * 43758.5453).fract().abs().max(1e-12);
        (-2.0 * u(12.9898).ln()).sqrt() * (std::f64::consts::TAU * u(78.233)).cos() * s
    }

    #[test]
    fn a_noisy_pipe_off_by_millimetres_is_fitted_to_the_noise() {
        // 3 m of pipe of 0.22 m, seen over two thirds of its round, 2 mm of noise, with a plate near it
        let r = 0.11;
        let mut points = Vec::new();
        let at = |x: f64, y: f64, z: f64| Pt { pos: [x as f32, y as f32, z as f32], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] };
        for i in 0..30_000 {
            let (x, a) = ((i % 600) as f64 * 0.005, (i / 600) as f64 / 49.0 * 4.2);
            let rr = r + noise(i + 1, 0.002);
            points.push(at(x, rr * a.cos(), rr * a.sin()));
        }
        for i in 0..1500 {
            points.push(at((i % 100) as f64 * 0.005 + 1.0, r + 0.03, (i / 100) as f64 * 0.005));
        }
        let cloud = Cloud::from_points(points);
        let item = Family::Pipe.items().into_iter().find(|i| i.name == "DN200").unwrap();
        // 15 mm to the side, tilted 0.3 degrees
        let tilt = 0.3f64.to_radians();
        let mut m = Member { role: Role::Pipe, item, start: [0.0, 0.015, 0.0], axis: [tilt.cos(), tilt.sin(), 0.0], xdir: [0.0, 0.0, 1.0], length: 3.0, rms: 0.0, covered: 0.66, outline: Vec::new(), alt: None };
        assert!(fine_pipe(&cloud, &mut m, &|_| true));
        assert!(m.start[1].abs() < 0.001 && m.start[2].abs() < 0.001, "{:?}", m.start);
        assert!((m.item.sec.diag() - 2.0 * r).abs() < 0.001, "{}", m.item.sec.diag());
        let d = deviation(&cloud, &m, &|_| true);
        // the plate is 5% of the points and sits at 30 mm, so the 95th percentile is the pipe's own noise or a little over
        assert!(d.within5 > 0.9 && d.p95 < 0.031, "{d:?}");
        // a fitting may shorten the pipe, but not push it 10 mm off its points
        let (mut cut, mut pushed) = (m.clone(), m.clone());
        cut.length = 2.0;
        pushed.start[1] += 0.01;
        assert!(keeps_fit(&cloud, &m, &cut, &|_| true) && !keeps_fit(&cloud, &m, &pushed, &|_| true));
        assert_eq!(map(&cloud, &[m]).points.len(), cloud.points.len());
    }

    #[test]
    fn a_wall_off_by_centimetres_and_turned_is_fitted_to_both_faces() {
        // a wall 4 m long, 3 m high, 0.25 thick along x, both faces scanned with 2 mm of noise
        let at = |x: f64, y: f64, z: f64| Pt { pos: [x as f32, y as f32, z as f32], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] };
        let mut points = Vec::new();
        for i in 0..40_000 {
            let (x, z) = ((i % 200) as f64 * 0.02 - 2.0, (i / 200 % 100) as f64 * 0.03);
            let side = if i % 2 == 0 { 0.125 } else { -0.125 };
            points.push(at(x, side + noise(i + 1, 0.002), z));
        }
        let cloud = Cloud::from_points(points);
        // modelled 20 cm thick, 15 mm to the side, turned half a degree
        let turn = 0.5f64.to_radians();
        let mut m = Member { role: Role::Wall, item: Item { name: "Wall 20 cm".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [0.0, 0.015, 0.0], axis: [0.0, 0.0, 1.0], xdir: [turn.cos(), turn.sin(), 0.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        assert!(fine_plane(&cloud, &mut m, &|_| true));
        let Section::Rect { h, .. } = m.item.sec else { panic!() };
        assert!(m.start[1].abs() < 0.001 && (h - 0.25).abs() < 0.002 && m.xdir[1].abs() < 0.0005, "{:?} {h} {:?}", m.start, m.xdir);
        assert_eq!(m.item.name, "Wall 25 cm");
        assert!(deviation(&cloud, &m, &|_| true).within5 > 0.95);
    }

    #[test]
    fn a_wall_seen_from_one_side_goes_behind_its_face() {
        // the face at y = 0; the scanner's side (+y) has things standing in front of it
        let at = |x: f64, y: f64, z: f64| Pt { pos: [x as f32, y as f32, z as f32], rgb: [0; 3], intensity: 0, class: 0, file: 0, _pad: [0; 2] };
        let mut points: Vec<Pt> = (0..20_000).map(|i| at((i % 200) as f64 * 0.02 - 2.0, noise(i + 1, 0.002), (i / 200) as f64 * 0.03)).collect();
        points.extend((0..3000).map(|i| at((i % 100) as f64 * 0.04 - 2.0, 0.15 + (i / 100) as f64 * 0.01, 0.5)));
        let cloud = Cloud::from_points(points);
        let mut m = Member { role: Role::Wall, item: Item { name: "Wall 20 cm".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [0.0, 0.0, 0.0], axis: [0.0, 0.0, 1.0], xdir: [1.0, 0.0, 0.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        assert!(fine_plane(&cloud, &mut m, &|_| true));
        // xdir along +x and the axis up: the normal is -y... the face sits 10 cm from the middle, on the empty side
        assert!((m.start[1] + 0.1).abs() < 0.002, "{:?}", m.start);
    }

    #[test]
    fn distances_to_a_wall_and_a_slab() {
        let wall = Member { role: Role::Wall, item: Item { name: "W".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [0.0, 0.0, 0.0], axis: [0.0, 0.0, 1.0], xdir: [1.0, 0.0, 0.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        assert!((distance(&wall, [1.0, 0.103, 1.0]).unwrap() - 0.003).abs() < 1e-9);
        assert!(distance(&wall, [1.0, 0.1, 3.5]).is_none());
        let slab = Member { role: Role::Slab, start: [0.0, 0.0, 1.0], axis: [1.0, 0.0, 0.0], xdir: [0.0, 1.0, 0.0], length: 4.0, item: Item { name: "S".into(), sec: Section::Rect { w: 2.0, h: 0.2 } }, ..wall };
        assert!((distance(&slab, [1.0, 0.0, 1.104]).unwrap() - 0.004).abs() < 1e-9);
        assert!((distance(&slab, [1.0, 0.0, 0.89]).unwrap() - 0.01).abs() < 1e-9);
        assert_eq!(Dev { points: 100, p95: 0.004, ..Default::default() }.loa(), Some("LOA40"));
    }

    #[test]
    fn the_romanian_report_has_semicolons_and_decimal_commas() {
        let cloud = Cloud::from_points(Vec::new());
        let m = Member { role: Role::Wall, item: Item { name: "W".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [1.5, 0.0, 0.0], axis: [0.0, 0.0, 1.0], xdir: [1.0, 0.0, 0.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let text = csv(&cloud, &[m], &|_| true, false);
        assert!(text.starts_with('\u{feff}') && text.contains("W;Perete;1,500;0,000;0,000;3,000;0;0,0;0,0;0;0,0;-"), "{text}");
    }

    /// POINTLOOM_SCAN and POINTLOOM_PROJECT: each pipe of the project before and after the fine fit, on the thinned
    /// scan, then on the full one with POINTLOOM_ALL.
    #[test]
    #[ignore]
    fn real_scan_fine_fit() {
        let (Ok(scan), Ok(project)) = (std::env::var("POINTLOOM_SCAN"), std::env::var("POINTLOOM_PROJECT")) else { return };
        if std::env::var_os("POINTLOOM_ALL").is_some() {
            crate::processing::cloud::MAX_POINTS.store(u64::MAX, std::sync::atomic::Ordering::Relaxed);
        }
        let cloud = Cloud::load(&[scan.into()], &std::sync::atomic::AtomicBool::new(false), &|_, _| {}).unwrap();
        let project = crate::processing::project::load(&std::fs::read_to_string(project).unwrap(), cloud.origin).unwrap();
        for m in project.members.iter().filter(|m| m.role == Role::Pipe) {
            let mut new = m.clone();
            let before = deviation(&cloud, m, &|_| true);
            let better = fine_pipe(&cloud, &mut new, &|_| true);
            let after = deviation(&cloud, &new, &|_| true);
            let moved = (Vector3::from(new.start) - Vector3::from(m.start)).norm() * 1000.0;
            let say = |d: Dev| format!("rms {:.1} p95 {:.1} 5mm {:.0}% n {}", d.rms * 1000.0, d.p95 * 1000.0, d.within5 * 100.0, d.points);
            println!("{} D {:.1} start {:.4} {:.4} {:.4} | {} -> {}: {} (D {:.1}, moved {moved:.1}) {:?}", m.item.name, m.item.sec.diag() * 1000.0, new.start[0], new.start[1], new.start[2], say(before), better, say(after), new.item.sec.diag() * 1000.0, after.loa());
        }
    }
}

//! What each found plane is: floor, ceiling, wall, door, table, seat or other furniture.
//!
//! As in N3D, a plane is judged by its own shape (size, which way it faces, its height) and by how it sits against
//! the others (what stands on it, what it caps, what it lies parallel to). N3D feeds these to a trained random
//! forest; here they go through plain rules, tuned for scans of building interiors.
use super::detect::{Kind, Object, Shape};
use nalgebra::Vector3;

type V = Vector3<f64>;

/// How far (m) the end of a wall may stop short of the floor or ceiling it meets: furniture hides the foot of walls.
const MEET: f64 = 0.3;
/// A floor or ceiling, as opposed to a table or a shelf, covers at least this much (m²).
const BIG: f64 = 4.0;
/// Furniture stays below this height above its floor (m); above it are walls, soffits and beams.
const REACH: f64 = 2.2;

struct Seg {
    lo: V,
    hi: V,
    n: V,
    centre: V,
    /// along the floor, for an upright plane
    width: f64,
    height: f64,
    area: f64,
}

impl Seg {
    fn of(o: &Object) -> Option<Seg> {
        let Shape::Plane { corners } = &o.shape else { return None };
        let c = corners.map(|p| V::new(p[0] as f64, p[1] as f64, p[2] as f64));
        let (u, w) = (c[1] - c[0], c[3] - c[0]);
        let lo = c.iter().fold(c[0], |a, p| a.inf(p));
        let hi = c.iter().fold(c[0], |a, p| a.sup(p));
        Some(Seg { lo, hi, n: u.cross(&w).normalize(), centre: (c[0] + c[2]) * 0.5, width: u.norm(), height: hi.z - lo.z, area: u.norm() * w.norm() })
    }
    fn flat(&self) -> bool {
        self.n.z.abs() > 0.9
    }
    fn upright(&self) -> bool {
        self.n.z.abs() < 0.3
    }
    fn z(&self) -> f64 {
        self.centre.z
    }
    /// Do the two overlap seen from above, give or take `m`?
    fn over(&self, o: &Seg, m: f64) -> bool {
        self.lo.x - m <= o.hi.x && o.lo.x - m <= self.hi.x && self.lo.y - m <= o.hi.y && o.lo.y - m <= self.hi.y
    }
}

/// Gives every plane in `objs` its kind; pipes are left as they are.
pub(super) fn classify(objs: &mut [Object]) {
    let seg: Vec<Option<Seg>> = objs.iter().map(Seg::of).collect();
    let all = || seg.iter().enumerate().filter_map(|(i, s)| s.as_ref().map(|s| (i, s)));
    let tall = || all().filter(|(_, s)| s.upright() && s.height >= 1.5);
    let mut kind: Vec<Kind> = objs.iter().map(|o| o.kind).collect();

    // 1. Large flat planes: a floor carries walls that rise from it, a ceiling caps walls that end at it.
    for (i, s) in all().filter(|(_, s)| s.flat() && s.area >= BIG) {
        let up = tall().filter(|(_, w)| s.over(w, MEET) && (w.lo.z - s.z()).abs() < MEET).count();
        let down = tall().filter(|(_, w)| s.over(w, MEET) && (w.hi.z - s.z()).abs() < MEET).count();
        let ceiling = if up != down {
            down > up
        } else {
            // no walls to tell: a ceiling has another large flat plane a storey below it
            all().any(|(_, f)| f.flat() && f.area >= BIG && f.z() < s.z() - 1.8 && s.over(f, 0.0))
        };
        kind[i] = if ceiling { Kind::Ceiling } else { Kind::Floor };
    }
    let floors: Vec<&Seg> = all().filter(|(i, s)| kind[*i] == Kind::Floor && s.area >= BIG).map(|(_, s)| s).collect();
    let ceilings: Vec<&Seg> = all().filter(|(i, _)| kind[*i] == Kind::Ceiling).map(|(_, s)| s).collect();
    let lowest = all().map(|(_, s)| s.lo.z).fold(f64::INFINITY, f64::min);
    // the floor under a plane: the highest one below it, else the lowest of all, else the bottom of the scan
    let floor_under = |s: &Seg, z: f64| {
        let below = floors.iter().filter(|f| s.over(f, 0.0) && f.z() <= z + 0.1).map(|f| f.z()).fold(f64::NEG_INFINITY, f64::max);
        if below.is_finite() {
            below
        } else {
            floors.iter().map(|f| f.z()).reduce(f64::min).unwrap_or(lowest)
        }
    };

    for (i, s) in all() {
        if s.flat() && s.area < BIG {
            // 2. Small flat planes: by their height above the floor.
            let h = s.z() - floor_under(s, s.z());
            kind[i] = if ceilings.iter().any(|c| s.over(c, 0.0) && (c.z() - s.z()).abs() < MEET) {
                Kind::Ceiling
            } else if h < 0.15 {
                Kind::Floor
            } else if (0.35..0.6).contains(&h) {
                Kind::Seat
            } else if (0.6..=1.2).contains(&h) {
                Kind::Table
            } else if h > REACH {
                // the underside of a beam or a lowered ceiling
                Kind::Ceiling
            } else {
                Kind::Furniture
            };
        } else if s.upright() {
            // 3. Upright planes: a door leaf is door-sized, stands on the floor, and lies close along a wall.
            let door = (0.6..=1.3).contains(&s.width)
                && (1.8..=2.5).contains(&s.height)
                && (s.lo.z - floor_under(s, s.lo.z)).abs() < 0.15
                && tall().any(|(j, w)| j != i && w.width > 1.3 && s.n.dot(&w.n).abs() > 0.95 && (s.centre - w.centre).dot(&w.n).abs() < 0.4 && s.over(w, 0.2));
            kind[i] = if door {
                Kind::Door
            } else if s.height >= 1.5 || s.hi.z - floor_under(s, s.lo.z) > REACH {
                // a wall whose foot is hidden behind furniture still reaches higher than furniture does
                Kind::Wall
            } else {
                Kind::Furniture
            };
        }
    }
    for (o, k) in objs.iter_mut().zip(kind) {
        o.kind = k;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane(c: [[f32; 3]; 4]) -> Object {
        Object { kind: Kind::Slope, shape: Shape::Plane { corners: c }, points: 1000, rms: 0.0 }
    }
    /// flat, from (x0, y0) to (x1, y1) at height z
    fn flat(x0: f32, y0: f32, x1: f32, y1: f32, z: f32) -> Object {
        plane([[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]])
    }
    /// upright along y = y, from x0 to x1 and z0 to z1
    fn upright(x0: f32, x1: f32, y: f32, z0: f32, z1: f32) -> Object {
        plane([[x0, y, z0], [x1, y, z0], [x1, y, z1], [x0, y, z1]])
    }

    #[test]
    fn a_furnished_room() {
        let mut objs = vec![
            flat(0.0, 0.0, 5.0, 4.0, 0.0),        // floor
            flat(0.0, 0.0, 5.0, 4.0, 2.7),        // ceiling
            upright(0.0, 5.0, 0.0, 0.05, 2.65),   // wall
            upright(0.0, 5.0, 4.0, 0.2, 2.7),     // wall, foot hidden
            upright(1.0, 1.9, 0.15, 0.02, 2.05),  // door leaf by the first wall
            flat(2.0, 1.5, 3.2, 2.3, 0.75),       // table
            flat(0.5, 2.5, 1.0, 3.0, 0.45),       // seat
            flat(4.0, 3.0, 4.8, 3.8, 1.6),        // shelf
            upright(2.0, 3.2, 1.5, 0.0, 0.75),    // side of a cabinet
            upright(0.0, 3.0, 2.0, 1.7, 2.9),     // upper part of a wall, a cupboard in front
            flat(1.0, 1.0, 4.0, 1.4, 2.35),       // underside of a beam
        ];
        classify(&mut objs);
        let got: Vec<Kind> = objs.iter().map(|o| o.kind).collect();
        use Kind::*;
        assert_eq!(got, [Floor, Ceiling, Wall, Wall, Door, Table, Seat, Furniture, Furniture, Wall, Ceiling]);
    }

    #[test]
    fn two_storeys_without_walls() {
        let mut objs = vec![flat(0.0, 0.0, 6.0, 6.0, 0.0), flat(0.0, 0.0, 6.0, 6.0, 3.0)];
        classify(&mut objs);
        assert_eq!(objs.iter().map(|o| o.kind).collect::<Vec<_>>(), [Kind::Floor, Kind::Ceiling]);
    }
}

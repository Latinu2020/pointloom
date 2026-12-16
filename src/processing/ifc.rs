//! Writes the detected objects as an IFC4 model (STEP text, metres): walls, slabs, ceilings, doors, furniture and pipes
//! under one project, site, building and storey, which Revit, ArchiCAD, Solibri and BIMvision open.
//!
//! A scan sees only the faces of things, so every plane becomes a thin box whose face lies exactly on the plane that
//! was measured: 0.2 m thick for walls and floors, 0.05 m for doors, 0.04 m for furniture, grown away from the visible
//! side. Each element's description gives how far its points lay from the plane. There are no openings in the walls,
//! no rooms and no materials.
use super::catalog::{Item, Section};
use super::detect::{Kind, Object, Shape};
use super::fit::{Fitting, Member, Role};
use anyhow::{Context, Result};
use rand::{rngs::StdRng, Rng, SeedableRng};
use std::fmt::Write as _;
use std::path::Path;

type P = [f64; 3];
const SIDES: usize = 16;

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn mul(a: P, k: f64) -> P {
    a.map(|c| c * k)
}
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn unit(a: P) -> P {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt().max(1e-12);
    mul(a, 1.0 / l)
}

/// Triangles with outward normals, 0-based.
#[derive(Default)]
struct Tris {
    pts: Vec<P>,
    idx: Vec<[usize; 3]>,
}

impl Tris {
    /// The rectangle `c` (counter-clockwise seen from its normal) thickened from `back` to `front` along the normal.
    fn slab(c: [P; 4], back: f64, front: f64) -> Tris {
        let n = unit(cross(sub(c[1], c[0]), sub(c[3], c[0])));
        let mut t = Tris::default();
        for k in [back, front] {
            t.pts.extend(c.iter().map(|&p| add(p, mul(n, k))));
        }
        t.idx.extend([[4, 5, 6], [4, 6, 7], [0, 2, 1], [0, 3, 2]]);
        for i in 0..4 {
            let j = (i + 1) % 4;
            t.idx.extend([[i, j, 4 + j], [i, 4 + j, 4 + i]]);
        }
        t
    }

    fn cylinder(a: P, b: P, r: f64) -> Tris {
        let axis = unit(sub(b, a));
        let u = unit(cross(axis, if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] }));
        let v = cross(axis, u);
        let mut t = Tris::default();
        for c in [a, b] {
            for i in 0..SIDES {
                let q = i as f64 / SIDES as f64 * std::f64::consts::TAU;
                t.pts.push(add(c, add(mul(u, r * q.cos()), mul(v, r * q.sin()))));
            }
        }
        t.pts.extend([a, b]);
        let (ca, cb) = (2 * SIDES, 2 * SIDES + 1);
        for i in 0..SIDES {
            let j = (i + 1) % SIDES;
            t.idx.extend([[i, j, SIDES + j], [i, SIDES + j, SIDES + i], [ca, j, i], [cb, SIDES + i, SIDES + j]]);
        }
        t
    }

    /// Six times the volume, positive when every triangle faces outwards.
    #[cfg(test)]
    fn volume(&self) -> f64 {
        self.idx.iter().map(|&[a, b, c]| cross(self.pts[a], self.pts[b])[0] * self.pts[c][0] + cross(self.pts[a], self.pts[b])[1] * self.pts[c][1] + cross(self.pts[a], self.pts[b])[2] * self.pts[c][2]).sum::<f64>() / 6.0
    }
}

struct File {
    body: String,
    n: usize,
    rng: StdRng,
}

impl File {
    /// Adds an entity and returns its number.
    fn add(&mut self, text: impl AsRef<str>) -> usize {
        self.n += 1;
        let _ = writeln!(self.body, "#{}={};", self.n, text.as_ref());
        self.n
    }

    /// An IFC GUID: 128 random bits as 22 characters of a 64 character alphabet.
    fn guid(&mut self) -> String {
        const A: &[u8; 64] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";
        let mut n: u128 = self.rng.gen();
        let mut s = [b'0'; 22];
        for c in s.iter_mut().rev().take(21) {
            *c = A[(n & 63) as usize];
            n >>= 6;
        }
        s[0] = A[(n & 3) as usize];
        String::from_utf8_lossy(&s).into_owned()
    }

    fn point(&mut self, p: P) -> usize {
        self.add(format!("IFCCARTESIANPOINT(({},{},{}))", r(p[0]), r(p[1]), r(p[2])))
    }

    fn placement(&mut self, rel: Option<usize>, at: P) -> usize {
        let p = self.point(at);
        let axes = self.add(format!("IFCAXIS2PLACEMENT3D(#{p},$,$)"));
        self.add(format!("IFCLOCALPLACEMENT({},#{axes})", rel.map_or("$".into(), |n| format!("#{n}"))))
    }
}

/// A STEP real: always with a decimal point.
fn r(x: f64) -> String {
    format!("{x:.4}")
}

/// Text for a STEP string: plain ASCII, quotes doubled.
fn text(s: &str) -> String {
    s.chars().map(|c| if c.is_ascii() && c != '\\' { c } else { '?' }).collect::<String>().replace('\'', "''")
}

/// The IFC class, its last arguments and the name of an object.
fn entity(o: &Object) -> (&'static str, &'static str, String) {
    let size = |what: &str| match &o.shape {
        Shape::Plane { corners: c } => format!("{what} {:.1} x {:.1} m", super::surface::dist2(c[0], c[1]).sqrt(), super::surface::dist2(c[0], c[3]).sqrt()),
        Shape::Pipe { r, .. } => format!("Pipe D{:.0} mm", r * 2000.0),
    };
    match o.kind {
        Kind::Wall => ("IFCWALL", ".NOTDEFINED.", size("Wall")),
        Kind::Floor => ("IFCSLAB", ".FLOOR.", size("Floor")),
        Kind::Ceiling => ("IFCCOVERING", ".CEILING.", size("Ceiling")),
        Kind::Slope => ("IFCSLAB", ".NOTDEFINED.", size("Sloped plane")),
        Kind::Door => ("IFCDOOR", "$,$,.DOOR.,.NOTDEFINED.,$", size("Door")),
        Kind::Table => ("IFCBUILDINGELEMENTPROXY", ".NOTDEFINED.", size("Table")),
        Kind::Seat => ("IFCBUILDINGELEMENTPROXY", ".NOTDEFINED.", size("Seat")),
        Kind::Furniture => ("IFCBUILDINGELEMENTPROXY", ".NOTDEFINED.", size("Furniture")),
        Kind::Pipe => ("IFCPIPESEGMENT", ".NOTDEFINED.", size("Pipe")),
    }
}

/// The solid of an object. The face the scan saw stays exactly where it was measured; the thickness grows away from it:
/// down for floors and furniture, up for ceilings, and for walls, doors and slopes away from `room`, the middle of the scan.
fn solid(o: &Object, room: P) -> Tris {
    let v = |p: [f32; 3]| p.map(|c| c as f64);
    match &o.shape {
        Shape::Pipe { a, b, r } => Tris::cylinder(v(*a), v(*b), *r as f64),
        Shape::Plane { corners: c } => {
            let c = [v(c[0]), v(c[1]), v(c[2]), v(c[3])];
            let n = unit(cross(sub(c[1], c[0]), sub(c[3], c[0])));
            let centre = mul(add(c[0], c[2]), 0.5);
            let away = unit(sub(centre, room));
            let (dir, thick) = match o.kind {
                Kind::Floor => ([0.0, 0.0, -1.0], 0.2),
                Kind::Table | Kind::Seat | Kind::Furniture => ([0.0, 0.0, -1.0], 0.04),
                Kind::Ceiling => ([0.0, 0.0, 1.0], 0.1),
                Kind::Door => (away, 0.05),
                Kind::Wall => (away, 0.2),
                _ => (away, 0.1),
            };
            // the scanned face at offset 0, the body on the side of `dir`
            let side = if n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2] >= 0.0 { 1.0 } else { -1.0 };
            if side > 0.0 {
                Tris::slab(c, 0.0, thick)
            } else {
                Tris::slab(c, -thick, 0.0)
            }
        }
    }
}

/// The profile of a catalogue item, as IFC's parameterised profile. Its position is written out: IFC4 lets it be left
/// out, but Revit then builds the element with no shape at all.
fn profile(f: &mut File, it: &Item) -> usize {
    let n = text(&it.name);
    let p2 = f.add("IFCCARTESIANPOINT((0.,0.))");
    let at = format!("#{}", f.add(format!("IFCAXIS2PLACEMENT2D(#{p2},$)")));
    f.add(match it.sec {
        Section::Circle { d } => format!("IFCCIRCLEPROFILEDEF(.AREA.,'{n}',{at},{})", r(d / 2.0)),
        Section::I { h, b, tw, tf } => format!("IFCISHAPEPROFILEDEF(.AREA.,'{n}',{at},{},{},{},{},$,$,$)", r(b), r(h), r(tw), r(tf)),
        Section::U { h, b, tw, tf } => format!("IFCUSHAPEPROFILEDEF(.AREA.,'{n}',{at},{},{},{},{},$,$,$)", r(h), r(b), r(tw), r(tf)),
        Section::L { h, b, t } => format!("IFCLSHAPEPROFILEDEF(.AREA.,'{n}',{at},{},{},{},$,$,$)", r(h), r(b), r(t)),
        Section::Rect { w, h } => format!("IFCRECTANGLEPROFILEDEF(.AREA.,'{n}',{at},{},{})", r(w), r(h)),
        Section::Tube { d, t } => format!("IFCCIRCLEHOLLOWPROFILEDEF(.AREA.,'{n}',{at},{},{})", r(d / 2.0), r(t)),
        Section::Box { w, h, t } => format!("IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,'{n}',{at},{},{},{},$,$)", r(w), r(h), r(t)),
    })
}

/// `members` are the elements placed from the catalogue; they are written as their exact section swept along the axis.
/// `origin` is the survey position of the scan: it becomes the place of the site, so the model keeps its coordinates
/// while every shape stays small and precise.
/// Detected pipes become exact cylinders, at the catalogue diameter when the measured one is that close to it.
pub fn write(objects: &[&Object], members: &[Member], fittings: &[Fitting], origin: [f64; 3], path: &Path) -> Result<()> {
    let mut f = File { body: String::new(), n: 0, rng: StdRng::seed_from_u64(0x1fc4) };
    let g = |f: &mut File| f.guid();

    // context and units
    let o = f.point([0.0; 3]);
    let axes = f.add(format!("IFCAXIS2PLACEMENT3D(#{o},$,$)"));
    let ctx = f.add(format!("IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#{axes},$)"));
    let body = f.add(format!("IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,#{ctx},$,.MODEL_VIEW.,$)"));
    let units: Vec<String> = [("LENGTHUNIT", "METRE"), ("AREAUNIT", "SQUARE_METRE"), ("VOLUMEUNIT", "CUBIC_METRE"), ("PLANEANGLEUNIT", "RADIAN")]
        .iter()
        .map(|(k, u)| format!("#{}", f.add(format!("IFCSIUNIT(*,.{k}.,$,.{u}.)"))))
        .collect();
    let units = f.add(format!("IFCUNITASSIGNMENT(({}))", units.join(",")));

    // project, site, building, storey
    let guid = g(&mut f);
    let project = f.add(format!("IFCPROJECT('{guid}',$,'Pointloom',$,$,$,$,(#{ctx}),#{units})"));
    let site_place = f.placement(None, origin);
    let guid = g(&mut f);
    let site = f.add(format!("IFCSITE('{guid}',$,'Site',$,$,#{site_place},$,$,.ELEMENT.,$,$,$,$,$)"));
    let building_place = f.placement(Some(site_place), [0.0; 3]);
    let guid = g(&mut f);
    let building = f.add(format!("IFCBUILDING('{guid}',$,'Building',$,$,#{building_place},$,$,.ELEMENT.,$,$,$)"));
    // the storey stands at the lowest floor
    let level = objects.iter().filter(|o| o.kind == Kind::Floor).filter_map(|o| if let Shape::Plane { corners: c } = &o.shape { Some(c.iter().map(|p| p[2] as f64).fold(f64::INFINITY, f64::min)) } else { None }).fold(f64::INFINITY, f64::min);
    let level = if level.is_finite() { level } else { 0.0 };
    let storey_place = f.placement(Some(building_place), [0.0, 0.0, level]);
    let guid = g(&mut f);
    let storey = f.add(format!("IFCBUILDINGSTOREY('{guid}',$,'Level 0',$,$,#{storey_place},$,$,.ELEMENT.,{})", r(origin[2] + level)));
    for (a, b) in [(project, site), (site, building), (building, storey)] {
        let guid = g(&mut f);
        f.add(format!("IFCRELAGGREGATES('{guid}',$,$,$,#{a},(#{b}))"));
    }

    // the middle of the scan: walls grow away from it
    let centres: Vec<P> = objects.iter().filter_map(|o| if let Shape::Plane { corners: c } = &o.shape { Some([0, 1, 2].map(|k| (c[0][k] + c[2][k]) as f64 * 0.5)) } else { None }).collect();
    let room = if centres.is_empty() { [0.0; 3] } else { [0, 1, 2].map(|k| centres.iter().map(|c| c[k]).sum::<f64>() / centres.len() as f64) };

    // the elements; their shapes are given in the storey's frame
    let mut elements = Vec::new();
    for obj in objects.iter().filter(|o| !matches!(o.shape, Shape::Pipe { .. })) {
        let mut t = solid(obj, room);
        t.pts.iter_mut().for_each(|p| p[2] -= level);
        // a faceted brep, not a triangulated face set: Revit's IFC import shows the latter as nothing
        let pts: Vec<usize> = t.pts.iter().map(|p| f.point(*p)).collect();
        let faces: Vec<String> = t
            .idx
            .iter()
            .map(|i| {
                let lp = f.add(format!("IFCPOLYLOOP((#{},#{},#{}))", pts[i[0] as usize], pts[i[1] as usize], pts[i[2] as usize]));
                let bound = f.add(format!("IFCFACEOUTERBOUND(#{lp},.T.)"));
                format!("#{}", f.add(format!("IFCFACE((#{bound}))")))
            })
            .collect();
        let shell = f.add(format!("IFCCLOSEDSHELL(({}))", faces.join(",")));
        let set = f.add(format!("IFCFACETEDBREP(#{shell})"));
        let shape = f.add(format!("IFCSHAPEREPRESENTATION(#{body},'Body','Brep',(#{set}))"));
        let def = f.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape}))"));
        let place = f.placement(Some(storey_place), [0.0; 3]);
        let (class, tail, name) = entity(obj);
        let guid = g(&mut f);
        elements.push(f.add(format!("{class}('{guid}',$,'{}','{}',$,#{place},#{def},$,{tail})", text(&name), text(&format!("Fitted to {} points, RMS {:.0} mm", obj.points, obj.rms * 1000.0)))));
    }
    let pipes: Vec<Member> = objects.iter().filter_map(|o| super::fit::detected_pipe(o)).collect();
    let up = f.add("IFCDIRECTION((0.,0.,1.))");
    for m in members.iter().chain(&pipes) {
        // the holes of a slab: their profiles and where they stand, voided after the slab is written
        let mut slab_holes: Vec<usize> = Vec::new();
        let solid = if m.role == Role::Slab && m.outline.first().is_some_and(|r| r.len() >= 3) {
            // a floor with its own outline: the polygon lies flat on the top face and is extruded down by the thickness
            let Section::Rect { h: thick, .. } = m.item.sec else { continue };
            let mut lines = Vec::new();
            for ring in &m.outline {
                let pts: Vec<usize> = ring.iter().chain(ring.first()).map(|q| f.add(format!("IFCCARTESIANPOINT(({},{}))", r(q[0]), r(q[1])))).collect();
                lines.push(f.add(format!("IFCPOLYLINE(({}))", pts.iter().map(|n| format!("#{n}")).collect::<Vec<_>>().join(","))));
            }
            let name = text(&m.item.name);
            // the first ring is the outside; the others are holes, cut as openings: Revit's IFC import gives a
            // profile with voids no shape at all
            let prof = f.add(format!("IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'{name}',#{})", lines[0]));
            let ax = f.add("IFCDIRECTION((0.,0.,1.))");
            let xd = f.add(format!("IFCDIRECTION(({},{},0.))", r(m.axis[0]), r(m.axis[1])));
            let down = f.add("IFCDIRECTION((0.,0.,-1.))");
            for l in &lines[1..] {
                let hole = f.add(format!("IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#{l})"));
                let loc = f.point([m.start[0], m.start[1], m.start[2] + thick / 2.0 + 0.05 - level]);
                let pos = f.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{ax},#{xd})"));
                slab_holes.push(f.add(format!("IFCEXTRUDEDAREASOLID(#{hole},#{pos},#{down},{})", r(thick + 0.1))));
            }
            let loc = f.point([m.start[0], m.start[1], m.start[2] + thick / 2.0 - level]);
            let pos = f.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{ax},#{xd})"));
            f.add(format!("IFCEXTRUDEDAREASOLID(#{prof},#{pos},#{down},{})", r(thick)))
        } else {
            let prof = profile(&mut f, &m.item);
            let loc = f.point([m.start[0], m.start[1], m.start[2] - level]);
            let ax = f.add(format!("IFCDIRECTION(({},{},{}))", r(m.axis[0]), r(m.axis[1]), r(m.axis[2])));
            let xd = f.add(format!("IFCDIRECTION(({},{},{}))", r(m.xdir[0]), r(m.xdir[1]), r(m.xdir[2])));
            let pos = f.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{ax},#{xd})"));
            f.add(format!("IFCEXTRUDEDAREASOLID(#{prof},#{pos},#{up},{})", r(m.length)))
        };
        let shape = f.add(format!("IFCSHAPEREPRESENTATION(#{body},'Body','SweptSolid',(#{solid}))"));
        let def = f.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape}))"));
        let place = f.placement(Some(storey_place), [0.0; 3]);
        let (class, tail) = match m.role {
            Role::Pipe => ("IFCPIPESEGMENT", ".RIGIDSEGMENT."),
            Role::Beam => ("IFCBEAM", ".BEAM."),
            Role::Column => ("IFCCOLUMN", ".COLUMN."),
            Role::Wall => ("IFCWALL", ".STANDARD."),
            Role::Slab => ("IFCSLAB", ".FLOOR."),
        };
        let guid = g(&mut f);
        let about = format!("Fitted to the scan, RMS {:.1} mm, outline seen {:.0} %, length {:.3} m", m.rms * 1000.0, m.covered * 100.0, m.length);
        let element = f.add(format!("{class}('{guid}',$,'{}','{}',$,#{place},#{def},$,{tail})", text(&m.item.name), text(&about)));
        elements.push(element);
        for solid in slab_holes {
            let shape = f.add(format!("IFCSHAPEREPRESENTATION(#{body},'Body','SweptSolid',(#{solid}))"));
            let def = f.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape}))"));
            let place = f.placement(Some(storey_place), [0.0; 3]);
            let guid = g(&mut f);
            let hole = f.add(format!("IFCOPENINGELEMENT('{guid}',$,'Slab opening',$,$,#{place},#{def},$,.OPENING.)"));
            let guid = g(&mut f);
            f.add(format!("IFCRELVOIDSELEMENT('{guid}',$,$,$,#{element},#{hole})"));
        }
        // doors and windows: a box through the wall, voiding it
        if let Section::Rect { h: thick, .. } = m.item.sec {
            for o in super::openings::rects(m) {
                let [lo, hi] = o;
                let n = [m.axis[1] * m.xdir[2] - m.axis[2] * m.xdir[1], m.axis[2] * m.xdir[0] - m.axis[0] * m.xdir[2], m.axis[0] * m.xdir[1] - m.axis[1] * m.xdir[0]];
                let (tc, zc) = ((lo[1] + hi[1]) / 2.0, (lo[0] + hi[0]) / 2.0);
                let c = [0, 1, 2].map(|k| m.start[k] + m.xdir[k] * tc + m.axis[k] * zc - n[k] * (thick / 2.0 + 0.05));
                let p2 = f.add("IFCCARTESIANPOINT((0.,0.))".to_string());
                let a2 = f.add(format!("IFCAXIS2PLACEMENT2D(#{p2},$)"));
                let prof = f.add(format!("IFCRECTANGLEPROFILEDEF(.AREA.,$,#{a2},{},{})", r(hi[1] - lo[1]), r(hi[0] - lo[0])));
                let loc = f.point([c[0], c[1], c[2] - level]);
                let ax = f.add(format!("IFCDIRECTION(({},{},{}))", r(n[0]), r(n[1]), r(n[2])));
                let xd = f.add(format!("IFCDIRECTION(({},{},{}))", r(m.xdir[0]), r(m.xdir[1]), r(m.xdir[2])));
                let pos = f.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{ax},#{xd})"));
                let solid = f.add(format!("IFCEXTRUDEDAREASOLID(#{prof},#{pos},#{up},{})", r(thick + 0.1)));
                let shape = f.add(format!("IFCSHAPEREPRESENTATION(#{body},'Body','SweptSolid',(#{solid}))"));
                let def = f.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape}))"));
                let place = f.placement(Some(storey_place), [0.0; 3]);
                let kind = if super::openings::is_door(&o) { "Door" } else { "Window" };
                let guid = g(&mut f);
                let hole = f.add(format!("IFCOPENINGELEMENT('{guid}',$,'{kind} opening',$,$,#{place},#{def},$,.OPENING.)"));
                let guid = g(&mut f);
                f.add(format!("IFCRELVOIDSELEMENT('{guid}',$,$,$,#{element},#{hole})"));
            }
        }
    }
    // fittings: an elbow is its circle turned about the bend centre, a tee its two straight pieces
    for fit in fittings {
        let shapes: Vec<usize> = match fit {
            Fitting::Elbow { item, start, dir, centre, normal, angle } => {
                let prof = profile(&mut f, item);
                let d = [0, 1, 2].map(|k| centre[k] - start[k]);
                let radius = (0..3).map(|k| d[k] * d[k]).sum::<f64>().sqrt();
                let x = d.map(|c| c / radius);
                // local y = z x x; the bend turns about the line through (radius, 0, 0) along local y, or against it
                let y = [dir[1] * x[2] - dir[2] * x[1], dir[2] * x[0] - dir[0] * x[2], dir[0] * x[1] - dir[1] * x[0]];
                let sign = if (0..3).map(|k| y[k] * normal[k]).sum::<f64>() >= 0.0 { "1." } else { "-1." };
                let loc = f.point([start[0], start[1], start[2] - level]);
                let ax = f.add(format!("IFCDIRECTION(({},{},{}))", r(dir[0]), r(dir[1]), r(dir[2])));
                let xd = f.add(format!("IFCDIRECTION(({},{},{}))", r(x[0]), r(x[1]), r(x[2])));
                let pos = f.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{ax},#{xd})"));
                let pivot = f.point([radius, 0.0, 0.0]);
                let along = f.add(format!("IFCDIRECTION((0.,{sign},0.))"));
                let axis = f.add(format!("IFCAXIS1PLACEMENT(#{pivot},#{along})"));
                vec![f.add(format!("IFCREVOLVEDAREASOLID(#{prof},#{pos},#{axis},{})", r(*angle)))]
            }
            Fitting::Tee { .. } => fit
                .pieces()
                .iter()
                .map(|m| {
                    let prof = profile(&mut f, &m.item);
                    let loc = f.point([m.start[0], m.start[1], m.start[2] - level]);
                    let ax = f.add(format!("IFCDIRECTION(({},{},{}))", r(m.axis[0]), r(m.axis[1]), r(m.axis[2])));
                    let xd = f.add(format!("IFCDIRECTION(({},{},{}))", r(m.xdir[0]), r(m.xdir[1]), r(m.xdir[2])));
                    let pos = f.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{ax},#{xd})"));
                    f.add(format!("IFCEXTRUDEDAREASOLID(#{prof},#{pos},#{up},{})", r(m.length)))
                })
                .collect(),
        };
        let list: Vec<String> = shapes.iter().map(|n| format!("#{n}")).collect();
        let shape = f.add(format!("IFCSHAPEREPRESENTATION(#{body},'Body','SweptSolid',({}))", list.join(",")));
        let def = f.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape}))"));
        let place = f.placement(Some(storey_place), [0.0; 3]);
        let (name, kind) = match fit {
            Fitting::Elbow { item, angle, .. } => (format!("{} {} {:.0}°", tr!("Cot", "Elbow"), item.name, angle.to_degrees()), ".BEND."),
            Fitting::Tee { run, branch, .. } => (format!("{} {}x{}", tr!("Teu", "Tee"), run.name, branch.name), ".JUNCTION."),
        };
        let guid = g(&mut f);
        elements.push(f.add(format!("IFCPIPEFITTING('{guid}',$,'{}',$,$,#{place},#{def},$,{kind})", text(&name))));
    }
    if !elements.is_empty() {
        let list: Vec<String> = elements.iter().map(|n| format!("#{n}")).collect();
        let guid = g(&mut f);
        f.add(format!("IFCRELCONTAINEDINSPATIALSTRUCTURE('{guid}',$,$,$,({}),#{storey})", list.join(",")));
    }

    let out = format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');\nFILE_NAME('{}','',(''),(''),'Pointloom','Pointloom','');\nFILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
        text(&path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned())),
        f.body
    );
    std::fs::write(path, out).with_context(|| format!("Nu pot scrie {}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane(kind: Kind, c: [[f32; 3]; 4]) -> Object {
        Object { kind, shape: Shape::Plane { corners: c }, points: 100, rms: 0.004 }
    }

    #[test]
    fn a_plane_becomes_a_closed_box_facing_outwards() {
        let t = Tris::slab([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 3.0, 0.0], [0.0, 3.0, 0.0]], -0.1, 0.1);
        assert!((t.volume() - 1.2).abs() < 1e-9, "{}", t.volume());
        let c = Tris::cylinder([0.0; 3], [0.0, 0.0, 2.0], 0.1);
        let exact = std::f64::consts::PI * 0.01 * 2.0;
        assert!(c.volume() > 0.0 && (c.volume() - exact).abs() < 0.05 * exact, "{}", c.volume());
    }

    #[test]
    fn writes_a_model_whose_references_all_exist() {
        let objs = [
            plane(Kind::Floor, [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [5.0, 4.0, 0.0], [0.0, 4.0, 0.0]]),
            plane(Kind::Wall, [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [5.0, 0.0, 2.7], [0.0, 0.0, 2.7]]),
            plane(Kind::Door, [[1.0, 0.0, 0.0], [1.9, 0.0, 0.0], [1.9, 0.0, 2.0], [1.0, 0.0, 2.0]]),
            plane(Kind::Table, [[2.0, 1.0, 0.75], [3.0, 1.0, 0.75], [3.0, 2.0, 0.75], [2.0, 2.0, 0.75]]),
            Object { kind: Kind::Pipe, shape: Shape::Pipe { a: [0.0, 1.0, 2.0], b: [4.0, 1.0, 2.0], r: 0.108 }, points: 100, rms: 0.004 },
        ];
        let path = std::env::temp_dir().join("pointloom_test.ifc");
        let beam = Member {
            role: Role::Beam,
            item: super::super::catalog::Family::Heb.items().remove(5),
            start: [0.0, 0.0, 2.5],
            axis: [1.0, 0.0, 0.0],
            xdir: [0.0, 1.0, 0.0],
            length: 5.0,
            rms: 0.002,
            covered: 0.6,
            outline: Vec::new(),
            alt: None,
        };
        // an L-shaped floor: its outline becomes a flat polygon extruded down
        let l = Member { role: Role::Slab, item: Item { name: "Slab 20 cm".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [0.0, 2.0, -0.1], axis: [1.0, 0.0, 0.0], xdir: [0.0, -1.0, 0.0], length: 5.0, rms: 0.0, covered: 1.0, outline: vec![vec![[0.0, -2.0], [5.0, -2.0], [5.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]], vec![[0.5, 1.0], [0.5, 1.5], [1.0, 1.5], [1.0, 1.0]]] , alt: None };
        let elbow = Fitting::Elbow { item: beam.item.clone(), start: [0.0, 0.0, 3.0], dir: [1.0, 0.0, 0.0], centre: [0.0, 0.3, 3.0], normal: [0.0, 0.0, 1.0], angle: 1.5 };
        write(&objs.iter().collect::<Vec<_>>(), &[beam, l], &[elbow], [436000.0, 919000.0, 12.0], &path).unwrap();
        let s = std::fs::read_to_string(&path).unwrap();
        for class in ["IFCPROJECT(", "IFCSITE(", "IFCBUILDING(", "IFCBUILDINGSTOREY(", "IFCWALL(", "IFCSLAB(", "IFCDOOR(", "IFCBUILDINGELEMENTPROXY(", "IFCPIPESEGMENT(", "IFCBEAM(", "IFCOPENINGELEMENT(", "'Slab opening'", "IFCFACETEDBREP(", "IFCISHAPEPROFILEDEF(.AREA.,'HEB 200',#", "IFCCIRCLEPROFILEDEF(.AREA.,'DN200',#", "IFCEXTRUDEDAREASOLID(", "IFCREVOLVEDAREASOLID(", "IFCPIPEFITTING("] {
            assert!(s.contains(class), "{class}");
        }
        // every #n that is used was defined, and defined once
        let defined: Vec<usize> = s.lines().filter_map(|l| l.strip_prefix('#')?.split('=').next()?.parse().ok()).collect();
        assert!(defined.iter().enumerate().all(|(i, &n)| n == i + 1));
        for line in s.lines().filter(|l| l.starts_with('#')) {
            let args = &line[line.find('=').unwrap()..];
            for part in args.split('#').skip(1) {
                let n: usize = part.chars().take_while(|c| c.is_ascii_digit()).collect::<String>().parse().unwrap();
                assert!(n >= 1 && n <= defined.len(), "{line}");
            }
        }
        // guids have 22 characters and the survey position sits on the site only
        assert!(s.contains("IFCCARTESIANPOINT((436000.0000,919000.0000,12.0000))"));
        let guid = s.split("IFCPROJECT('").nth(1).unwrap().split('\'').next().unwrap();
        assert_eq!(guid.len(), 22);
    }
}

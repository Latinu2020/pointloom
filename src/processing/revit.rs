//! The modelled elements as a text file for the Dynamo script that builds them in Revit as native elements: pipes,
//! pipe fittings, beams, columns, walls and slabs. Revit makes its own elbows and tees, so the file holds what it needs for that:
//! straight pipes whose ends meet at the corner of an elbow, the run of a tee split in two at the branch, and a list
//! of joints. Coordinates are metres from the base point (the scan's origin, given in survey coordinates), so that
//! large survey numbers never reach Revit.
use super::catalog::Section;
use super::fit::{ports, Fitting, Member, Role};

type P3 = [f64; 3];

/// A straight pipe of the file: the piece between two joints.
#[derive(Clone, Debug)]
pub struct Pipe {
    pub name: String,
    pub nominal_mm: f64,
    pub outer_mm: f64,
    pub ends: [P3; 2],
}

/// What Revit must join: pipe ends are (pipe, end) with end 0 for the start and 1 for the finish.
#[derive(Clone, Debug, PartialEq)]
pub enum Joint {
    Elbow([(usize, usize); 2]),
    /// the two pieces of the run (the first one's finish meets the second one's start) and the branch end
    Tee { run: [usize; 2], branch: (usize, usize) },
}

fn d(a: P3, b: P3) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// The straight pipes with their ends brought to the fittings, and the joints between them, plus what could not be placed.
pub fn layout(members: &[Member], fittings: &[Fitting]) -> (Vec<Pipe>, Vec<Joint>, Vec<String>) {
    let mut pipes: Vec<Pipe> = members
        .iter()
        .filter(|m| m.role == Role::Pipe)
        .map(|m| {
            let outer = m.item.sec.diag() * 1000.0;
            // DN sizes are nominal; other pipes are named by what was measured
            let nominal = m.item.name.strip_prefix("DN").and_then(|n| n.parse().ok()).unwrap_or(outer);
            Pipe { name: m.item.name.clone(), nominal_mm: nominal, outer_mm: outer, ends: [m.start, [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length)] }
        })
        .collect();
    let (mut joints, mut notes) = (Vec::new(), Vec::new());
    // the pipe end nearest to a point, within 3 cm
    let end_near = |pipes: &[Pipe], p: P3, not: &[usize]| -> Option<(usize, usize)> {
        let mut best: Option<(f64, usize, usize)> = None;
        for (i, pipe) in pipes.iter().enumerate().filter(|(i, _)| !not.contains(i)) {
            for e in 0..2 {
                let dist = d(pipe.ends[e], p);
                if dist < 0.03 && best.map_or(true, |b| dist < b.0) {
                    best = Some((dist, i, e));
                }
            }
        }
        best.map(|b| (b.1, b.2))
    };
    // tees first: they split a run, which changes which pipe an end belongs to
    for f in fittings {
        let Fitting::Tee { at, run_dir, branch_dir, reach, .. } = f else { continue };
        let branch_port = [0, 1, 2].map(|k| at[k] + branch_dir[k] * reach);
        let Some((b, be)) = end_near(&pipes, branch_port, &[]) else {
            notes.push("tee: no pipe ends where the branch should".into());
            continue;
        };
        // the run: the pipe whose axis passes through the junction, with the junction inside it
        let on_run = |p: &Pipe| {
            let a = [0, 1, 2].map(|k| p.ends[1][k] - p.ends[0][k]);
            let len = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            let u = a.map(|c| c / len.max(1e-12));
            let w = [0, 1, 2].map(|k| at[k] - p.ends[0][k]);
            let t = w[0] * u[0] + w[1] * u[1] + w[2] * u[2];
            let off = (0..3).map(|k| (w[k] - u[k] * t).powi(2)).sum::<f64>().sqrt();
            let par = (u[0] * run_dir[0] + u[1] * run_dir[1] + u[2] * run_dir[2]).abs();
            (off < 0.03 && par > 0.99 && t > 0.01 && t < len - 0.01).then_some(off)
        };
        let Some(r) = (0..pipes.len()).filter(|&i| i != b).filter_map(|i| on_run(&pipes[i]).map(|o| (o, i))).min_by(|a, b| a.0.total_cmp(&b.0)).map(|x| x.1) else {
            notes.push("tee: no run passes through the junction".into());
            continue;
        };
        pipes[b].ends[be] = *at;
        let mut second = pipes[r].clone();
        second.ends[0] = *at;
        pipes[r].ends[1] = *at;
        pipes.push(second);
        joints.push(Joint::Tee { run: [r, pipes.len() - 1], branch: (b, be) });
    }
    for f in fittings {
        let Some(corner) = f.corner() else { continue };
        let [pa, pb] = [ports(f)[0], ports(f)[1]];
        let Some(a) = end_near(&pipes, pa, &[]) else {
            notes.push("elbow: no pipe ends at its start".into());
            continue;
        };
        let Some(b) = end_near(&pipes, pb, &[a.0]) else {
            notes.push("elbow: no pipe ends at its finish".into());
            continue;
        };
        pipes[a.0].ends[a.1] = corner;
        pipes[b.0].ends[b.1] = corner;
        joints.push(Joint::Elbow([a, b]));
    }
    (pipes, joints, notes)
}

/// The file for the Dynamo script. `origin` is the scan's survey position; member coordinates are local to it.
pub fn write(members: &[Member], fittings: &[Fitting], origin: P3) -> (String, Vec<String>) {
    let (pipes, joints, notes) = layout(members, fittings);
    let at = |p: P3| format!("{:.5}\t{:.5}\t{:.5}", p[0], p[1], p[2]);
    let mut out = format!("pointloom-revit\t1\nbase\t{:.3}\t{:.3}\t{:.3}\n", origin[0], origin[1], origin[2]);
    for (i, p) in pipes.iter().enumerate() {
        out += &format!("pipe\t{i}\t{}\t{:.1}\t{:.1}\t{}\t{}\n", p.name.replace(['\t', '\n'], " "), p.nominal_mm, p.outer_mm, at(p.ends[0]), at(p.ends[1]));
    }
    for j in &joints {
        out += &match j {
            Joint::Elbow([a, b]) => format!("elbow\t{}\t{}\t{}\t{}\n", a.0, a.1, b.0, b.1),
            Joint::Tee { run, branch } => format!("tee\t{}\t{}\t{}\t{}\n", run[0], run[1], branch.0, branch.1),
        };
    }
    for (i, m) in members.iter().enumerate() {
        let name = m.item.name.replace(['\t', '\n'], " ");
        let along = |t: f64| [0, 1, 2].map(|k| m.start[k] + m.axis[k] * t);
        match m.role {
            Role::Pipe => {}
            Role::Beam | Role::Column => {
                let (shape, mut v) = m.item.sec.row();
                v.resize(4, 0.0);
                let role = if m.role == Role::Beam { "beam" } else { "column" };
                let sizes: Vec<String> = v.iter().map(|x| x.to_string()).collect();
                out += &format!("frame\t{i}\t{role}\t{name}\t{shape}\t{}\t{}\t{}\n", sizes.join("\t"), at(m.start), at(along(m.length)));
                out += &format!("xdir\t{i}\t{:.6}\t{:.6}\t{:.6}\n", m.xdir[0], m.xdir[1], m.xdir[2]);
            }
            // a wall stands on its start: the section's length across x, its thickness across y, the axis up
            Role::Wall => {
                let Section::Rect { w: len, h: thick } = m.item.sec else { continue };
                let (a, b) = ([0, 1, 2].map(|k| m.start[k] - m.xdir[k] * len / 2.0), [0, 1, 2].map(|k| m.start[k] + m.xdir[k] * len / 2.0));
                out += &format!("wall\t{i}\t{name}\t{:.1}\t{:.4}\t{}\t{}\n", thick * 1000.0, m.length, at(a), at(b));
                // a door or window: its low and high corners on the wall's middle line
                for o in super::openings::rects(m) {
                    let [lo, hi] = o;
                    let on = |q: [f64; 2]| [0, 1, 2].map(|k| m.start[k] + m.axis[k] * q[0] + m.xdir[k] * q[1]);
                    let kind = if super::openings::is_door(&o) { "door" } else { "window" };
                    out += &format!("opening\t{i}\t{kind}\t{}\t{}\n", at(on(lo)), at(on(hi)));
                }
            }
            // a slab lies along its axis (length) and across xdir (width), its start in the middle of the thickness
            Role::Slab => {
                let Section::Rect { w: wid, h: thick } = m.item.sec else { continue };
                let top = [0.0, 0.0, thick / 2.0];
                let corner = |t: f64, s: f64| [0, 1, 2].map(|k| m.start[k] + m.axis[k] * t + m.xdir[k] * s + top[k]);
                let c = [corner(0.0, -wid / 2.0), corner(m.length, -wid / 2.0), corner(m.length, wid / 2.0), corner(0.0, wid / 2.0)];
                out += &format!("slab\t{i}\t{name}\t{:.1}\t{}\t{}\t{}\t{}\n", thick * 1000.0, at(c[0]), at(c[1]), at(c[2]), at(c[3]));
                // a floor that is not a rectangle: its outline at the top, one point after the other
                // (the first ring is the outside, the others are holes)
                for ring in m.outline.iter().filter(|r| r.len() >= 3) {
                    let pts: Vec<String> = ring.iter().map(|q| at(corner(q[0], q[1]))).collect();
                    out += &format!("loop\t{i}\t{}\n", pts.join("\t"));
                }
            }
        }
    }
    (out, notes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::catalog::Family;
    use crate::processing::fit::auto_connect;

    fn pipe(start: P3, axis: P3, length: f64) -> Member {
        let item = Family::Pipe.items().into_iter().find(|i| i.name == "DN200").unwrap();
        Member { role: Role::Pipe, item, start, axis, xdir: [0.0, 0.0, 1.0], length, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None }
    }

    /// POINTLOOM_PROJECT=<file.pointloom> prints how well each fitting of a real project finds its pipes.
    #[test]
    #[ignore]
    fn real_project_layout() {
        let Ok(path) = std::env::var("POINTLOOM_PROJECT") else { return };
        let p = crate::processing::project::load(&std::fs::read_to_string(path).unwrap(), [0.0; 3]).unwrap();
        for f in &p.fittings {
            let pts = ports(f);
            for q in pts {
                let best = p.members.iter().filter(|m| m.role == Role::Pipe).flat_map(|m| [m.start, [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length)]).map(|e| d(e, q)).fold(f64::MAX, f64::min);
                println!("{} port nearest pipe end {:.3} m", if matches!(f, Fitting::Tee { .. }) { "tee  " } else { "elbow" }, best);
            }
        }
        let (_, _, notes) = layout(&p.members, &p.fittings);
        println!("{notes:?}");
    }

    #[test]
    fn an_elbow_gets_pipes_that_meet_at_its_corner() {
        let mut m = vec![pipe([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.9), pipe([0.05, 0.1, 0.0], [0.0, 1.0, 0.0], 4.0)];
        let f = auto_connect(&mut m, &[], &|_| true);
        let (pipes, joints, notes) = layout(&m, &f);
        assert!(notes.is_empty(), "{notes:?}");
        let Joint::Elbow([a, b]) = joints[0].clone() else { panic!("{joints:?}") };
        // both ends are on the same point, where the axes cross (x = 0.05, where the second pipe runs)
        let (ea, eb) = (pipes[a.0].ends[a.1], pipes[b.0].ends[b.1]);
        assert!(d(ea, eb) < 1e-9 && d(ea, [0.05, 0.0, 0.0]) < 1e-9, "{ea:?} {eb:?}");
    }

    #[test]
    fn walls_and_slabs_get_their_rows() {
        use crate::processing::catalog::{Item, Section};
        let wall = Member { role: Role::Wall, item: Item { name: "Wall 200".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [2.0, 1.0, 0.0], axis: [0.0, 0.0, 1.0], xdir: [1.0, 0.0, 0.0], length: 3.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let slab = Member { role: Role::Slab, item: Item { name: "Slab 20 cm".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, start: [0.0, 2.0, -0.1], axis: [1.0, 0.0, 0.0], xdir: [0.0, -1.0, 0.0], length: 5.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let (text, notes) = write(&[wall.clone(), slab.clone()], &[], [0.0; 3]);
        assert!(notes.is_empty(), "{notes:?}");
        let rows: Vec<&str> = text.lines().collect();
        // the wall's line runs 2 m either side of its middle at the base, 3 m high, 200 mm thick
        assert_eq!(rows[2], "wall\t0\tWall 200\t200.0\t3.0000\t0.00000\t1.00000\t0.00000\t4.00000\t1.00000\t0.00000");
        // a door 1 m wide from 0.5 m past the middle: its corners on the middle line
        let door = Member { outline: vec![vec![[0.0, 0.5], [0.0, 1.5], [2.1, 1.5], [2.1, 0.5]]], ..wall.clone() };
        let (text, _) = write(&[door], &[], [0.0; 3]);
        assert!(text.contains("opening\t0\tdoor\t2.50000\t1.00000\t0.00000\t3.50000\t1.00000\t2.10000\n"), "{text}");
        // the slab's top outline is 0.1 m above its start, 5 m long and 4 m wide
        // an L-shaped floor also gets its outline, at the top, in the slab's own axes from its start
        let l = Member { outline: vec![vec![[0.0, -2.0], [5.0, -2.0], [5.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]], ..slab.clone() };
        let (text, _) = write(&[l], &[], [0.0; 3]);
        let lp = text.lines().find(|r| r.starts_with("loop\t0\t")).expect("loop row");
        assert_eq!(lp.split('\t').count(), 2 + 6 * 3);
        assert!(lp.starts_with("loop\t0\t0.00000\t4.00000\t0.00000\t5.00000\t4.00000\t0.00000\t5.00000\t2.00000"), "{lp}");
        assert!(rows[3].starts_with("slab\t1\tSlab 20 cm\t200.0\t0.00000\t4.00000\t0.00000\t5.00000\t4.00000\t0.00000\t5.00000\t0.00000\t0.00000\t0.00000\t0.00000\t0.00000"), "{}", rows[3]);
    }

    #[test]
    fn a_tee_splits_its_run_at_the_branch() {
        // the branch axis passes 6 cm beside the run's, as scanned pipes do
        let mut m = vec![pipe([-5.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0), pipe([0.0, 3.0, 0.06], [0.0, -1.0, 0.0], 2.96)];
        let f = auto_connect(&mut m, &[], &|_| true);
        let (pipes, joints, notes) = layout(&m, &f);
        assert!(notes.is_empty() && pipes.len() == 3, "{notes:?} {}", pipes.len());
        let Joint::Tee { run, branch } = joints[0].clone() else { panic!("{joints:?}") };
        // the run's two pieces meet at the junction, and the branch ends there too
        assert!(d(pipes[run[0]].ends[1], pipes[run[1]].ends[0]) < 1e-12);
        assert!(d(pipes[run[0]].ends[1], pipes[branch.0].ends[branch.1]) < 1e-12);
        assert!(d(pipes[run[0]].ends[1], [0.0, 0.0, 0.0]) < 1e-9);
        // the whole run is still there
        assert!((d(pipes[run[0]].ends[0], pipes[run[0]].ends[1]) + d(pipes[run[1]].ends[0], pipes[run[1]].ends[1]) - 10.0).abs() < 1e-9);
        let (text, _) = write(&m, &f, [436000.0, 919000.0, 12.0]);
        assert!(text.starts_with("pointloom-revit\t1\nbase\t436000.000\t919000.000\t12.000\n") && text.contains("\ntee\t"));
    }
}

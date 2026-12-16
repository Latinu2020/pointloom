//! A project file: the scans and everything modelled on them, as tab-separated text. Points are in survey
//! coordinates, so a project still fits when scan files are added and the cloud's origin moves.
use super::catalog::{Item, Section};
use super::fit::{Fitting, Member, Role};
use std::path::PathBuf;

pub struct Project {
    pub files: Vec<PathBuf>,
    pub members: Vec<Member>,
    pub fittings: Vec<Fitting>,
}

const HEAD: &str = "pointloom project 1";
const ROLES: [(Role, &str); 5] = [(Role::Pipe, "pipe"), (Role::Beam, "beam"), (Role::Column, "column"), (Role::Wall, "wall"), (Role::Slab, "slab")];

/// The project as text; `origin` turns the cloud's local coordinates into survey ones.
pub fn save(p: &Project, origin: [f64; 3]) -> String {
    let item = |it: &Item| {
        let (shape, mut v) = it.sec.row();
        v.resize(4, 0.0);
        format!("{}\t{shape}\t{}", it.name.replace(['\t', '\n'], " "), v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join("\t"))
    };
    let at = |q: [f64; 3]| format!("{:.5}\t{:.5}\t{:.5}", q[0] + origin[0], q[1] + origin[1], q[2] + origin[2]);
    let dir = |q: [f64; 3]| format!("{:.10}\t{:.10}\t{:.10}", q[0], q[1], q[2]);
    let mut out = format!("{HEAD}\n");
    for f in &p.files {
        out += &format!("scan\t{}\n", f.display());
    }
    for m in &p.members {
        let role = ROLES.iter().find(|r| r.0 == m.role).map_or("beam", |r| r.1);
        out += &format!("member\t{role}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n", item(&m.item), at(m.start), dir(m.axis), dir(m.xdir), m.length, m.rms, m.covered);
        // a slab's outline follows its member line
        for ring in &m.outline {
            out += &format!("outline\t{}\n", ring.iter().map(|q| format!("{}\t{}", q[0], q[1])).collect::<Vec<_>>().join("\t"));
        }
    }
    for f in &p.fittings {
        out += &match f {
            Fitting::Elbow { item: it, start, dir: d, centre, normal, angle } => format!("elbow\t{}\t{}\t{}\t{}\t{}\t{angle}\n", item(it), at(*start), dir(*d), at(*centre), dir(*normal)),
            Fitting::Tee { run, branch, at: a, run_dir, branch_dir, reach } => format!("tee\t{}\t{}\t{}\t{}\t{}\t{reach}\n", item(run), item(branch), at(*a), dir(*run_dir), dir(*branch_dir)),
        };
    }
    out
}

/// The cells of one line, read in order.
struct Cells<'a> {
    it: std::str::Split<'a, char>,
}

impl Cells<'_> {
    fn text(&mut self) -> Option<String> {
        self.it.next().map(str::to_string)
    }
    fn num(&mut self) -> Option<f64> {
        self.it.next()?.parse().ok()
    }
    fn p3(&mut self, shift: [f64; 3]) -> Option<[f64; 3]> {
        Some([self.num()? - shift[0], self.num()? - shift[1], self.num()? - shift[2]])
    }
    fn item(&mut self) -> Option<Item> {
        let (name, shape) = (self.text()?, self.text()?);
        let v: Vec<f64> = [self.num()?, self.num()?, self.num()?, self.num()?].into_iter().filter(|x| *x > 0.0).map(|x| x / 1000.0).collect();
        Some(Item { name, sec: Section::from_row(&shape, &v)? })
    }
}

/// Reads a project; `origin` turns its survey coordinates into the cloud's local ones.
pub fn load(text: &str, origin: [f64; 3]) -> Result<Project, String> {
    let mut lines = text.lines();
    if lines.next().map(|l| l.trim_start_matches('\u{feff}').trim()) != Some(HEAD) {
        return Err(tr!("Nu e un fișier de proiect Pointloom.", "Not a Pointloom project file.").into());
    }
    let mut p = Project { files: Vec::new(), members: Vec::new(), fittings: Vec::new() };
    let o = origin;
    let z = [0.0; 3];
    for (n, line) in lines.enumerate().filter(|(_, l)| !l.trim().is_empty()) {
        let mut c = Cells { it: line.split('\t') };
        let mut read = || -> Option<()> {
            match c.text()?.as_str() {
                "scan" => p.files.push(PathBuf::from(c.text()?)),
                "member" => {
                    let role = c.text()?;
                    let role = ROLES.iter().find(|r| r.1 == role)?.0;
                    let item = c.item()?;
                    let (start, axis, xdir) = (c.p3(o)?, c.p3(z)?, c.p3(z)?);
                    p.members.push(Member { role, item, start, axis, xdir, length: c.num()?, rms: c.num()?, covered: c.num()?, outline: Vec::new(), alt: None });
                }
                "outline" => {
                    let mut v = Vec::new();
                    while let Some(t) = c.num() {
                        v.push([t, c.num()?]);
                    }
                    p.members.last_mut()?.outline.push(v);
                }
                "elbow" => {
                    let item = c.item()?;
                    let (start, dir, centre, normal) = (c.p3(o)?, c.p3(z)?, c.p3(o)?, c.p3(z)?);
                    p.fittings.push(Fitting::Elbow { item, start, dir, centre, normal, angle: c.num()? });
                }
                "tee" => {
                    let (run, branch) = (c.item()?, c.item()?);
                    let (at, run_dir, branch_dir) = (c.p3(o)?, c.p3(z)?, c.p3(z)?);
                    p.fittings.push(Fitting::Tee { run, branch, at, run_dir, branch_dir, reach: c.num()? });
                }
                _ => return None,
            }
            Some(())
        };
        read().ok_or_else(|| format!("{} {}: {line}", tr!("Rând de proiect greșit", "Bad project line"), n + 2))?;
    }
    Ok(p)
}

/// Writes `text` to a file beside `path`, then puts it in its place: a crash while writing leaves the old file whole.
pub fn write_whole(path: &std::path::Path, text: &str) -> std::io::Result<()> {
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, text)?;
    std::fs::rename(&tmp, path)
}

/// Where the project of a scan is saved by itself as you work: one file per set of scan files.
pub fn autosave_path(files: &[PathBuf]) -> Option<PathBuf> {
    // FNV-1a over the file paths: the same scan always lands on the same file
    let mut h: u64 = 0xcbf29ce484222325;
    for b in files.iter().flat_map(|f| f.display().to_string().into_bytes().into_iter().chain([0])) {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    let dir = PathBuf::from(std::env::var_os("APPDATA")?).join("pointloom").join("projects");
    Some(dir.join(format!("{h:016x}.pointloom")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processing::catalog::Family;

    #[test]
    fn a_file_is_replaced_whole() {
        let path = std::env::temp_dir().join(format!("pointloom_whole_{}.pointloom", std::process::id()));
        write_whole(&path, "old").unwrap();
        write_whole(&path, "new").unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "new");
        assert!(!path.with_extension("tmp").exists());
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn a_project_reads_back_as_it_was_written() {
        let pipe = Family::Pipe.items().into_iter().find(|i| i.name == "DN200").unwrap();
        let hea = Family::Hea.items().into_iter().find(|i| i.name == "HEA 140").unwrap();
        let m = Member { role: Role::Column, item: hea, start: [1.5, -2.25, 3.0], axis: [0.0, 0.0, 1.0], xdir: [0.6, 0.8, 0.0], length: 3.2, rms: 0.004, covered: 0.6, outline: vec![vec![[0.0, -1.0], [2.0, -1.0], [2.0, 0.5], [0.0, 0.5]], vec![[0.5, -0.5], [0.5, 0.0], [1.0, 0.0]]] , alt: None };
        let elbow = Fitting::Elbow { item: pipe.clone(), start: [1.0, 2.0, 3.0], dir: [1.0, 0.0, 0.0], centre: [1.0, 2.3, 3.0], normal: [0.0, 0.0, 1.0], angle: 1.25 };
        let tee = Fitting::Tee { run: pipe.clone(), branch: pipe, at: [4.0, 5.0, 6.0], run_dir: [0.0, 1.0, 0.0], branch_dir: [1.0, 0.0, 0.0], reach: 0.22 };
        let p = Project { files: vec![PathBuf::from("C:/scans/a b.e57")], members: vec![m], fittings: vec![elbow, tee] };
        // saved from one origin, read into another: the survey position stays
        let text = save(&p, [100.0, 200.0, 10.0]);
        let q = load(&text, [101.0, 199.0, 10.0]).unwrap();
        assert_eq!(q.files, p.files);
        let r = &q.members[0];
        assert_eq!((r.role, r.item.name.as_str(), r.item.sec.row()), (Role::Column, "HEA 140", p.members[0].item.sec.row()));
        assert!((r.start[0] - 0.5).abs() < 1e-9 && (r.start[1] + 1.25).abs() < 1e-9 && (r.length - 3.2).abs() < 1e-12);
        assert_eq!(r.outline, p.members[0].outline);
        assert!(matches!(q.fittings[0], Fitting::Elbow { centre, angle, .. } if (centre[1] - 3.3).abs() < 1e-9 && angle == 1.25));
        assert!(matches!(q.fittings[1], Fitting::Tee { at, reach, .. } if (at[0] - 3.0).abs() < 1e-9 && reach == 0.22));
        assert!(load("not a project", [0.0; 3]).is_err());
    }
}

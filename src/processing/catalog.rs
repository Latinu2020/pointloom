//! The catalogue a fitted element is chosen from: steel pipes by nominal size, the European steel sections
//! (IPE, HEA, HEB, UPN, equal angles) and wall thicknesses. All sizes in metres, corner radii left out.
//!
//! A section lies in its own x-y plane centred on its bounding box, as IFC's parameterised profiles do: an I with
//! its web along y, a U with its web on the -x side and its flanges towards +x, an L with one leg along -x and
//! one along -y.

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Section {
    /// outside diameter
    Circle { d: f64 },
    I { h: f64, b: f64, tw: f64, tf: f64 },
    U { h: f64, b: f64, tw: f64, tf: f64 },
    L { h: f64, b: f64, t: f64 },
    /// `w` across x, `h` across y
    Rect { w: f64, h: f64 },
    /// a round hollow section: outside diameter and wall
    Tube { d: f64, t: f64 },
    /// a square or rectangular hollow section: outside sizes as `Rect`, and wall
    Box { w: f64, h: f64, t: f64 },
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Family {
    Pipe,
    Ipe,
    Ipn,
    Hea,
    Heb,
    Hem,
    Upn,
    Upe,
    Angle,
    Chs,
    Shs,
    Rhs,
    Wall,
    /// floor slabs, by thickness
    Slab,
    /// a family read from a CSV file (see `import`), by its place in the list of those
    Custom(u8),
}

/// Families read from CSV files: name and sizes.
static CUSTOM: std::sync::RwLock<Vec<(&'static str, Vec<Item>)>> = std::sync::RwLock::new(Vec::new());

#[derive(Clone, PartialEq, Debug)]
pub struct Item {
    pub name: String,
    pub sec: Section,
}

impl Family {
    pub const ALL: [Family; 14] = [
        Family::Pipe, Family::Ipe, Family::Ipn, Family::Hea, Family::Heb, Family::Hem, Family::Upn, Family::Upe, Family::Angle, Family::Chs, Family::Shs, Family::Rhs, Family::Wall, Family::Slab,
    ];

    /// The built-in families and those read from CSV files.
    pub fn all() -> Vec<Family> {
        let n = CUSTOM.read().unwrap().len();
        Family::ALL.into_iter().chain((0..n).map(|i| Family::Custom(i as u8))).collect()
    }

    pub fn name(self) -> &'static str {
        match self {
            Family::Pipe => tr!("Țeavă (DN)", "Pipe (DN)"),
            Family::Ipe => "IPE",
            Family::Ipn => "IPN",
            Family::Hea => "HEA",
            Family::Heb => "HEB",
            Family::Hem => "HEM",
            Family::Upn => "UPN",
            Family::Upe => "UPE",
            Family::Angle => tr!("Cornier L", "Angle L"),
            Family::Chs => "CHS",
            Family::Shs => "SHS",
            Family::Rhs => "RHS",
            Family::Wall => tr!("Perete", "Wall"),
            Family::Slab => tr!("Placă", "Slab"),
            Family::Custom(i) => CUSTOM.read().unwrap().get(i as usize).map_or("?", |f| f.0),
        }
    }

    /// The sizes of the family, smallest first.
    pub fn items(self) -> Vec<Item> {
        let mut v = self.rows();
        v.sort_by(|a, b| a.sec.diag().total_cmp(&b.sec.diag()));
        v
    }

    fn rows(self) -> Vec<Item> {
        let mm = |v: f64| v / 1000.0;
        // (size, h, b, tw, tf) in mm, EN 10365
        let ishape = |prefix: &str, rows: &[(u32, f64, f64, f64, f64)], u: bool| -> Vec<Item> {
            rows.iter()
                .map(|&(n, h, b, tw, tf)| {
                    let (h, b, tw, tf) = (mm(h), mm(b), mm(tw), mm(tf));
                    Item { name: format!("{prefix} {n}"), sec: if u { Section::U { h, b, tw, tf } } else { Section::I { h, b, tw, tf } } }
                })
                .collect()
        };
        match self {
            // nominal size and outside diameter (mm), EN 10220 / ASME B36.10
            Family::Pipe => [
                (15, 21.3), (20, 26.9), (25, 33.7), (32, 42.4), (40, 48.3), (50, 60.3), (65, 76.1), (80, 88.9), (100, 114.3), (125, 139.7), (150, 168.3), (200, 219.1),
                (250, 273.0), (300, 323.9), (350, 355.6), (400, 406.4), (450, 457.0), (500, 508.0), (600, 610.0), (700, 711.0), (800, 813.0), (900, 914.0), (1000, 1016.0),
                (1200, 1219.0), (1400, 1422.0), (1600, 1626.0), (1800, 1829.0), (2000, 2032.0),
            ]
            .iter()
            .map(|&(n, d)| Item { name: format!("DN{n}"), sec: Section::Circle { d: mm(d) } })
            .collect(),
            Family::Ipe => ishape(
                "IPE",
                &[
                    (80, 80., 46., 3.8, 5.2), (100, 100., 55., 4.1, 5.7), (120, 120., 64., 4.4, 6.3), (140, 140., 73., 4.7, 6.9), (160, 160., 82., 5.0, 7.4), (180, 180., 91., 5.3, 8.0),
                    (200, 200., 100., 5.6, 8.5), (220, 220., 110., 5.9, 9.2), (240, 240., 120., 6.2, 9.8), (270, 270., 135., 6.6, 10.2), (300, 300., 150., 7.1, 10.7), (330, 330., 160., 7.5, 11.5),
                    (360, 360., 170., 8.0, 12.7), (400, 400., 180., 8.6, 13.5), (450, 450., 190., 9.4, 14.6), (500, 500., 200., 10.2, 16.0), (550, 550., 210., 11.1, 17.2), (600, 600., 220., 12.0, 19.0),
                ],
                false,
            ),
            Family::Hea => ishape(
                "HEA",
                &[
                    (100, 96., 100., 5.0, 8.0), (120, 114., 120., 5.0, 8.0), (140, 133., 140., 5.5, 8.5), (160, 152., 160., 6.0, 9.0), (180, 171., 180., 6.0, 9.5), (200, 190., 200., 6.5, 10.0),
                    (220, 210., 220., 7.0, 11.0), (240, 230., 240., 7.5, 12.0), (260, 250., 260., 7.5, 12.5), (280, 270., 280., 8.0, 13.0), (300, 290., 300., 8.5, 14.0), (320, 310., 300., 9.0, 15.5),
                    (340, 330., 300., 9.5, 16.5), (360, 350., 300., 10.0, 17.5), (400, 390., 300., 11.0, 19.0), (450, 440., 300., 11.5, 21.0), (500, 490., 300., 12.0, 23.0), (600, 590., 300., 13.0, 25.0),
                ],
                false,
            ),
            Family::Heb => ishape(
                "HEB",
                &[
                    (100, 100., 100., 6.0, 10.0), (120, 120., 120., 6.5, 11.0), (140, 140., 140., 7.0, 12.0), (160, 160., 160., 8.0, 13.0), (180, 180., 180., 8.5, 14.0), (200, 200., 200., 9.0, 15.0),
                    (220, 220., 220., 9.5, 16.0), (240, 240., 240., 10.0, 17.0), (260, 260., 260., 10.0, 17.5), (280, 280., 280., 10.5, 18.0), (300, 300., 300., 11.0, 19.0), (320, 320., 300., 11.5, 20.5),
                    (340, 340., 300., 12.0, 21.5), (360, 360., 300., 12.5, 22.5), (400, 400., 300., 13.5, 24.0), (450, 450., 300., 14.0, 26.0), (500, 500., 300., 14.5, 28.0), (600, 600., 300., 15.5, 30.0),
                ],
                false,
            ),
            Family::Upn => ishape(
                "UPN",
                &[
                    (80, 80., 45., 6.0, 8.0), (100, 100., 50., 6.0, 8.5), (120, 120., 55., 7.0, 9.0), (140, 140., 60., 7.0, 10.0), (160, 160., 65., 7.5, 10.5), (180, 180., 70., 8.0, 11.0),
                    (200, 200., 75., 8.5, 11.5), (220, 220., 80., 9.0, 12.5), (240, 240., 85., 9.5, 13.0), (260, 260., 90., 10.0, 14.0), (280, 280., 95., 10.0, 15.0), (300, 300., 100., 10.0, 16.0),
                    (320, 320., 100., 14.0, 17.5), (350, 350., 100., 14.0, 16.0), (380, 380., 102., 13.5, 16.0), (400, 400., 110., 14.0, 18.0),
                ],
                true,
            ),
            Family::Upe => ishape(
                "UPE",
                &[
                    (80, 80., 50., 4.0, 7.0), (100, 100., 55., 4.5, 7.5), (120, 120., 60., 5.0, 8.0), (140, 140., 65., 5.0, 9.0), (160, 160., 70., 5.5, 9.5), (180, 180., 75., 5.5, 10.5),
                    (200, 200., 80., 6.0, 11.0), (220, 220., 85., 6.5, 12.0), (240, 240., 90., 7.0, 12.5), (270, 270., 95., 7.5, 13.5), (300, 300., 100., 9.5, 15.0), (330, 330., 105., 11.0, 16.0),
                    (360, 360., 110., 12.0, 17.0), (400, 400., 115., 13.5, 18.0),
                ],
                true,
            ),
            // shortcut: IPN flanges are tapered; the mean flange thickness stands for them, within a millimetre of the scan
            Family::Ipn => ishape(
                "IPN",
                &[
                    (80, 80., 42., 3.9, 5.9), (100, 100., 50., 4.5, 6.8), (120, 120., 58., 5.1, 7.7), (140, 140., 66., 5.7, 8.6), (160, 160., 74., 6.3, 9.5), (180, 180., 82., 6.9, 10.4),
                    (200, 200., 90., 7.5, 11.3), (220, 220., 98., 8.1, 12.2), (240, 240., 106., 8.7, 13.1), (260, 260., 113., 9.4, 14.1), (280, 280., 119., 10.1, 15.2), (300, 300., 125., 10.8, 16.2),
                    (320, 320., 131., 11.5, 17.3), (340, 340., 137., 12.2, 18.3), (360, 360., 143., 13.0, 19.5), (400, 400., 155., 14.4, 21.6), (450, 450., 170., 16.2, 24.3), (500, 500., 185., 18.0, 27.0),
                    (550, 550., 200., 19.0, 30.0), (600, 600., 215., 21.6, 32.4),
                ],
                false,
            ),
            Family::Hem => ishape(
                "HEM",
                &[
                    (100, 120., 106., 12.0, 20.0), (120, 140., 126., 12.5, 21.0), (140, 160., 146., 13.0, 22.0), (160, 180., 166., 14.0, 23.0), (180, 200., 186., 14.5, 24.0), (200, 220., 206., 15.0, 25.0),
                    (220, 240., 226., 15.5, 26.0), (240, 270., 248., 18.0, 32.0), (260, 290., 268., 18.0, 32.5), (280, 310., 288., 18.5, 33.0), (300, 340., 310., 21.0, 39.0), (320, 359., 309., 21.0, 40.0),
                    (340, 377., 309., 21.0, 40.0), (360, 395., 308., 21.0, 40.0), (400, 432., 307., 21.0, 40.0), (450, 478., 307., 21.0, 40.0), (500, 524., 306., 21.0, 40.0), (600, 620., 305., 21.0, 40.0),
                ],
                false,
            ),
            // EN 10219
            Family::Chs => [
                (48.3, 3.2), (60.3, 4.0), (76.1, 4.0), (88.9, 5.0), (114.3, 5.0), (139.7, 6.3), (168.3, 6.3), (193.7, 8.0), (219.1, 8.0), (244.5, 10.0), (273.0, 10.0), (323.9, 10.0),
                (355.6, 12.5), (406.4, 12.5), (457.0, 12.5), (508.0, 12.5),
            ]
            .iter()
            .map(|&(d, t)| Item { name: format!("CHS {d}x{t}"), sec: Section::Tube { d: mm(d), t: mm(t) } })
            .collect(),
            Family::Shs => [
                (40., 4.), (50., 4.), (60., 5.), (70., 5.), (80., 6.), (90., 6.), (100., 6.3), (120., 8.), (140., 8.), (150., 10.), (160., 10.), (180., 10.), (200., 10.), (250., 12.5),
                (300., 12.5), (350., 16.), (400., 16.),
            ]
            .iter()
            .map(|&(a, t): &(f64, f64)| Item { name: format!("SHS {a}x{a}x{t}"), sec: Section::Box { w: mm(a), h: mm(a), t: mm(t) } })
            .collect(),
            Family::Rhs => [
                (60., 40., 4.), (80., 40., 4.), (100., 50., 5.), (120., 60., 6.), (120., 80., 6.), (140., 80., 6.), (160., 80., 8.), (150., 100., 8.), (180., 100., 8.), (200., 100., 10.),
                (200., 120., 10.), (250., 150., 10.), (300., 200., 12.5), (400., 200., 12.5), (450., 250., 16.), (500., 300., 16.),
            ]
            .iter()
            .map(|&(h, b, t): &(f64, f64, f64)| Item { name: format!("RHS {h}x{b}x{t}"), sec: Section::Box { w: mm(b), h: mm(h), t: mm(t) } })
            .collect(),
            // equal and unequal angles, EN 10056: (long leg, short leg, thickness)
            Family::Angle => [
                (40, 40, 4.), (45, 45, 5.), (50, 50, 5.), (50, 50, 6.), (60, 60, 6.), (65, 65, 7.), (70, 70, 7.), (75, 75, 8.), (80, 80, 8.), (90, 90, 9.), (100, 100, 10.), (110, 110, 10.),
                (120, 120, 12.), (130, 130, 12.), (150, 150, 15.), (160, 160, 15.), (180, 180, 18.), (200, 200, 20.), (60, 40, 6.), (75, 50, 7.), (80, 40, 6.), (100, 50, 8.), (100, 65, 9.),
                (120, 80, 10.), (150, 75, 10.), (150, 90, 10.), (200, 100, 12.),
            ]
            .iter()
            .map(|&(a, b, t): &(u32, u32, f64)| Item { name: format!("L {a}x{b}x{t}"), sec: Section::L { h: mm(a as f64), b: mm(b as f64), t: mm(t) } })
            .collect(),
            Family::Slab => [100., 120., 150., 180., 200., 220., 250., 300., 350., 400.]
                .iter()
                .map(|&t| Item { name: format!("{} {:.0} cm", tr!("Placă", "Slab"), t / 10.0), sec: Section::Rect { w: 1.0, h: mm(t) } })
                .collect(),
            Family::Custom(i) => CUSTOM.read().unwrap().get(i as usize).map_or(Vec::new(), |f| f.1.clone()),
            Family::Wall => [100., 120., 150., 200., 250., 300., 375., 400., 450., 500., 600.]
                .iter()
                .map(|&t| Item { name: format!("{} {:.1} cm", tr!("Perete", "Wall"), t / 10.0), sec: Section::Rect { w: 1.0, h: mm(t) } })
                .collect(),
        }
    }
}

/// The columns of a catalogue file, in millimetres. Saved from Excel as CSV (comma, or semicolon with decimal commas).
pub const CSV_HEADER: &str = "family;name;shape;a;b;c;d";
const CSV_HELP: &str = "# shape: circle(d) tube(d,t) i(h,b,tw,tf) u(h,b,tw,tf) l(h,b,t) rect(h,b) box(h,b,t); sizes in mm";

impl Section {
    /// The section from a shape code and its sizes in metres; None for an unknown shape or missing sizes.
    pub fn from_row(shape: &str, v: &[f64]) -> Option<Section> {
        let need = |k: usize| v.len() >= k && v[..k].iter().all(|x| *x > 0.0);
        Some(match shape.to_ascii_lowercase().as_str() {
            "circle" if need(1) => Section::Circle { d: v[0] },
            "tube" if need(2) => Section::Tube { d: v[0], t: v[1] },
            "i" if need(4) => Section::I { h: v[0], b: v[1], tw: v[2], tf: v[3] },
            "u" if need(4) => Section::U { h: v[0], b: v[1], tw: v[2], tf: v[3] },
            "l" if need(3) => Section::L { h: v[0], b: v[1], t: v[2] },
            "rect" if need(2) => Section::Rect { w: v[1], h: v[0] },
            "box" if need(3) => Section::Box { w: v[1], h: v[0], t: v[2] },
            _ => return None,
        })
    }

    /// The shape code and its sizes in mm, as in a catalogue file.
    pub fn row(&self) -> (&'static str, Vec<f64>) {
        let mm = |v: &[f64]| v.iter().map(|x| (x * 1e4).round() / 10.0).collect();
        match *self {
            Section::Circle { d } => ("circle", mm(&[d])),
            Section::Tube { d, t } => ("tube", mm(&[d, t])),
            Section::I { h, b, tw, tf } => ("i", mm(&[h, b, tw, tf])),
            Section::U { h, b, tw, tf } => ("u", mm(&[h, b, tw, tf])),
            Section::L { h, b, t } => ("l", mm(&[h, b, t])),
            Section::Rect { w, h } => ("rect", mm(&[h, w])),
            Section::Box { w, h, t } => ("box", mm(&[h, w, t])),
        }
    }
}

/// The catalogue as a file to open in Excel: one size per row.
pub fn to_csv(families: &[Family]) -> String {
    let mut out = format!("{CSV_HEADER}\n{CSV_HELP}\n");
    for f in families {
        for it in f.items() {
            let (shape, v) = it.sec.row();
            let mut cells: Vec<String> = v.iter().map(|x| format!("{x}").replace('.', ",")).collect();
            cells.resize(4, String::new());
            out += &format!("{};{};{shape};{}\n", f.name(), it.name.replace(';', ","), cells.join(";"));
        }
    }
    out
}

/// Reads a catalogue file and adds its families (replacing any of the same name read before).
/// Gives the families and how many sizes each has, or the first line that could not be read.
pub fn import(text: &str) -> Result<Vec<(String, usize)>, String> {
    let mut read: Vec<(String, Vec<Item>)> = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.trim().trim_start_matches('\u{feff}');
        if line.is_empty() || line.starts_with('#') || line.to_ascii_lowercase().starts_with("family") {
            continue;
        }
        let cells: Vec<String> = if line.contains(';') { line.split(';').map(|c| c.trim().replace(',', ".")).collect() } else { line.split(',').map(|c| c.trim().to_string()).collect() };
        let bad = |why: &str| format!("{} {}: {why}  ({line})", tr!("Rândul", "Line"), n + 1);
        if cells.len() < 4 {
            return Err(bad(tr!("trebuie cel puțin familie, nume, formă și o dimensiune", "needs at least family, name, shape and one size")));
        }
        let v: Vec<f64> = cells[3..].iter().filter(|c| !c.is_empty()).map(|c| c.parse::<f64>().map(|x| x / 1000.0)).collect::<Result<_, _>>().map_err(|_| bad(tr!("dimensiune care nu e număr", "a size that is not a number")))?;
        let sec = match Section::from_row(&cells[2], &v) {
            Some(sec) => sec,
            None if ["circle", "tube", "i", "u", "l", "rect", "box"].contains(&cells[2].to_ascii_lowercase().as_str()) => {
                return Err(bad(tr!("formei îi lipsesc dimensiuni sau au valori nepozitive", "the shape has missing or non-positive sizes")))
            }
            None => return Err(bad(&format!("{} '{}'", tr!("formă necunoscută", "unknown shape"), cells[2]))),
        };
        let item = Item { name: cells[1].clone(), sec };
        match read.iter_mut().find(|f| f.0 == cells[0]) {
            Some(f) => f.1.push(item),
            None => read.push((cells[0].clone(), vec![item])),
        }
    }
    if read.is_empty() {
        return Err(tr!("Fișierul nu are niciun rând de catalog.", "The file has no catalogue rows.").into());
    }
    let mut all = CUSTOM.write().unwrap();
    let out = read.iter().map(|f| (f.0.clone(), f.1.len())).collect();
    for (name, mut items) in read {
        items.sort_by(|a, b| a.sec.diag().total_cmp(&b.sec.diag()));
        let n = all.len();
        match all.iter().position(|f| f.0 == name) {
            Some(i) => all[i].1 = items,
            // shortcut: family names are leaked to be &'static like the built-in ones; a few bytes per imported family
            None if n < 200 => all.push((Box::leak(name.into_boxed_str()), items)),
            None => {}
        }
    }
    Ok(out)
}

/// The families read from catalogue files: name and number of sizes.
pub fn customs() -> Vec<(String, usize)> {
    CUSTOM.read().unwrap().iter().map(|f| (f.0.to_string(), f.1.len())).collect()
}

/// Forgets a family read from a catalogue file; false when there is none of that name.
pub fn remove_custom(name: &str) -> bool {
    let mut all = CUSTOM.write().unwrap();
    let n = all.len();
    all.retain(|f| f.0 != name);
    all.len() != n
}

/// Keeps the families read from files for the next start, as one file; the copies of single imports are removed
/// (what they held is in memory by now), so that a family removed here does not come back.
pub fn save_custom() -> std::io::Result<()> {
    let Some(dir) = saved_dir() else { return Ok(()) };
    std::fs::create_dir_all(&dir)?;
    let own: Vec<Family> = Family::all().into_iter().filter(|f| matches!(f, Family::Custom(_))).collect();
    for f in std::fs::read_dir(&dir)?.flatten() {
        let _ = std::fs::remove_file(f.path());
    }
    if own.is_empty() {
        return Ok(());
    }
    std::fs::write(dir.join("custom.csv"), to_csv(&own))
}

/// Where imported catalogue files are kept, so they are there at the next start.
pub fn saved_dir() -> Option<std::path::PathBuf> {
    std::env::var_os("APPDATA").map(|a| std::path::PathBuf::from(a).join("pointloom").join("catalog"))
}

/// Reads the catalogue files kept from earlier imports.
pub fn load_saved() {
    let Some(dir) = saved_dir() else { return };
    let Ok(files) = std::fs::read_dir(dir) else { return };
    for f in files.flatten() {
        if let Ok(text) = std::fs::read_to_string(f.path()) {
            let _ = import(&text);
        }
    }
}

impl Section {
    /// The outside of the section: a hollow one is scanned only on its outer face.
    pub fn outer(&self) -> Section {
        match *self {
            Section::Tube { d, .. } => Section::Circle { d },
            Section::Box { w, h, .. } => Section::Rect { w, h },
            s => s,
        }
    }

    /// True for a round section, which has no turn of its own.
    pub fn round(&self) -> bool {
        matches!(self.outer(), Section::Circle { .. })
    }

    /// The size across its bounding box.
    pub fn diag(&self) -> f64 {
        match self.outer() {
            Section::Circle { d } => d,
            Section::I { h, b, .. } | Section::U { h, b, .. } | Section::L { h, b, .. } => h.hypot(b),
            Section::Rect { w, h } => w.hypot(h),
            Section::Tube { .. } | Section::Box { .. } => unreachable!("outer() is never hollow"),
        }
    }

    /// The outline as a closed polygon, counter-clockwise; a circle as 48 sides.
    pub fn outline(&self) -> Vec<[f64; 2]> {
        match self.outer() {
            Section::Circle { d } => (0..48).map(|i| (i as f64 / 48.0 * std::f64::consts::TAU).sin_cos()).map(|(s, c)| [c * d / 2.0, s * d / 2.0]).collect(),
            Section::I { h, b, tw, tf } => {
                let (x, y, w) = (b / 2.0, h / 2.0, tw / 2.0);
                vec![[-x, -y], [x, -y], [x, -y + tf], [w, -y + tf], [w, y - tf], [x, y - tf], [x, y], [-x, y], [-x, y - tf], [-w, y - tf], [-w, -y + tf], [-x, -y + tf]]
            }
            Section::U { h, b, tw, tf } => {
                let (x, y) = (b / 2.0, h / 2.0);
                vec![[-x, -y], [x, -y], [x, -y + tf], [-x + tw, -y + tf], [-x + tw, y - tf], [x, y - tf], [x, y], [-x, y]]
            }
            Section::L { h, b, t } => {
                let (x, y) = (b / 2.0, h / 2.0);
                vec![[-x, -y], [x, -y], [x, -y + t], [-x + t, -y + t], [-x + t, y], [-x, y]]
            }
            Section::Rect { w, h } => {
                let (x, y) = (w / 2.0, h / 2.0);
                vec![[-x, -y], [x, -y], [x, y], [-x, y]]
            }
            Section::Tube { .. } | Section::Box { .. } => unreachable!("outer() is never hollow"),
        }
    }

    /// The nearest point of the outline to `p`.
    pub fn closest(&self, p: [f64; 2]) -> [f64; 2] {
        if let Section::Circle { d } = self.outer() {
            let l = p[0].hypot(p[1]).max(1e-12);
            return [p[0] / l * d / 2.0, p[1] / l * d / 2.0];
        }
        let o = self.outline();
        let mut best = (f64::INFINITY, o[0]);
        for i in 0..o.len() {
            let (a, b) = (o[i], o[(i + 1) % o.len()]);
            let ab = [b[0] - a[0], b[1] - a[1]];
            let t = (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / (ab[0] * ab[0] + ab[1] * ab[1])).clamp(0.0, 1.0);
            let q = [a[0] + ab[0] * t, a[1] + ab[1] * t];
            let d = (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2);
            if d < best.0 {
                best = (d, q);
            }
        }
        best.1
    }

    /// The length of the outline.
    pub fn perimeter(&self) -> f64 {
        let o = self.outline();
        (0..o.len()).map(|i| {
            let (a, b) = (o[i], o[(i + 1) % o.len()]);
            (b[0] - a[0]).hypot(b[1] - a[1])
        }).sum()
    }
}

/// The catalogue pipe nearest to an outside diameter, if it is within 6 % or 6 mm of it.
pub fn nearest_pipe(d: f64) -> Option<Item> {
    Family::Pipe.items().into_iter().filter(|i| matches!(i.sec, Section::Circle { d: c } if (c - d).abs() <= (0.06 * d).max(0.006))).min_by(|a, b| {
        let e = |i: &Item| if let Section::Circle { d: c } = i.sec { (c - d).abs() } else { f64::INFINITY };
        e(a).total_cmp(&e(b))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_catalogue_written_for_excel_reads_back() {
        let text = to_csv(&[Family::Heb, Family::Rhs, Family::Pipe]);
        // as Excel saves it again, renamed
        let text = text.replace("HEB;", "Mine HEB;").replace("RHS;", "Mine RHS;").replace("Pipe (DN);", "Mine pipes;").replace("Țeavă (DN);", "Mine pipes;");
        let got = import(&text).unwrap();
        assert_eq!(got.iter().map(|g| g.1).collect::<Vec<_>>(), vec![Family::Heb.items().len(), Family::Rhs.items().len(), Family::Pipe.items().len()]);
        let f = Family::all().into_iter().find(|f| f.name() == "Mine HEB").unwrap();
        assert_eq!(f.items(), Family::Heb.items());
        let f = Family::all().into_iter().find(|f| f.name() == "Mine RHS").unwrap();
        assert_eq!(f.items(), Family::Rhs.items());
        // comma separated, with a mistake
        assert!(import("family,name,shape,a,b,c,d\nW,W10x26,i,262,147,6.6,11.2\n").is_ok());
        let e = import("W,W10x26,i,262,147\n").unwrap_err();
        assert!(e.contains('1'), "{e}");
    }

    #[test]
    fn a_family_can_be_removed_again() {
        import("family;name;shape;a;b;c;d\nTo remove;X1;rect;100;50;;\n").unwrap();
        assert!(customs().iter().any(|c| c.0 == "To remove" && c.1 == 1));
        assert!(remove_custom("To remove") && !remove_custom("To remove"));
        assert!(!customs().iter().any(|c| c.0 == "To remove"));
    }

    #[test]
    fn the_catalogue_is_sane() {
        for f in Family::ALL {
            let items = f.items();
            assert!(items.len() >= 10, "{f:?}");
            // sizes grow along the list
            assert!(items.windows(2).all(|w| w[0].sec.diag() <= w[1].sec.diag() + 1e-9), "{f:?}");
        }
        let heb200 = Family::Heb.items().into_iter().find(|i| i.name == "HEB 200").unwrap();
        // the outline of an I: 2 b + 2 (h - tw ... ) checked against its own polygon length
        let Section::I { h, b, tw, tf: _ } = heb200.sec else { panic!() };
        assert!((heb200.sec.perimeter() - (2.0 * h + 4.0 * b - 2.0 * tw)).abs() < 1e-9);
        assert_eq!(nearest_pipe(0.170).unwrap().name, "DN150");
        assert!(nearest_pipe(0.190).is_none());
        // a point outside the right flange of an I comes back onto it
        let c = heb200.sec.closest([0.2, 0.0]);
        assert!((c[0] - 0.1).abs() < 1e-9 && c[1].abs() > 0.08, "{c:?}");
    }
}

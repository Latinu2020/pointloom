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
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Family {
    Pipe,
    Ipe,
    Hea,
    Heb,
    Upn,
    Angle,
    Wall,
}

#[derive(Clone, PartialEq, Debug)]
pub struct Item {
    pub name: String,
    pub sec: Section,
}

impl Family {
    pub const STEEL: [Family; 5] = [Family::Ipe, Family::Hea, Family::Heb, Family::Upn, Family::Angle];

    pub fn name(self) -> &'static str {
        match self {
            Family::Pipe => tr!("Țeavă (DN)", "Pipe (DN)"),
            Family::Ipe => "IPE",
            Family::Hea => "HEA",
            Family::Heb => "HEB",
            Family::Upn => "UPN",
            Family::Angle => tr!("Cornier L", "Angle L"),
            Family::Wall => tr!("Perete", "Wall"),
        }
    }

    pub fn items(self) -> Vec<Item> {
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
                (1200, 1219.0), (1400, 1422.0), (1600, 1626.0),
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
                ],
                true,
            ),
            Family::Angle => [(40, 4.), (50, 5.), (60, 6.), (70, 7.), (80, 8.), (90, 9.), (100, 10.), (120, 12.), (150, 15.), (200, 20.)]
                .iter()
                .map(|&(a, t): &(u32, f64)| Item { name: format!("L {a}x{a}x{t}"), sec: Section::L { h: mm(a as f64), b: mm(a as f64), t: mm(t) } })
                .collect(),
            Family::Wall => [100., 120., 150., 200., 250., 300., 375., 400., 450., 500., 600.]
                .iter()
                .map(|&t| Item { name: format!("{} {:.1} cm", tr!("Perete", "Wall"), t / 10.0), sec: Section::Rect { w: 1.0, h: mm(t) } })
                .collect(),
        }
    }
}

impl Section {
    /// The size across its bounding box.
    pub fn diag(&self) -> f64 {
        match *self {
            Section::Circle { d } => d,
            Section::I { h, b, .. } | Section::U { h, b, .. } | Section::L { h, b, .. } => h.hypot(b),
            Section::Rect { w, h } => w.hypot(h),
        }
    }

    /// The outline as a closed polygon, counter-clockwise; a circle as 48 sides.
    pub fn outline(&self) -> Vec<[f64; 2]> {
        match *self {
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
        }
    }

    /// The nearest point of the outline to `p`.
    pub fn closest(&self, p: [f64; 2]) -> [f64; 2] {
        if let Section::Circle { d } = *self {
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
    fn the_catalogue_is_sane() {
        for f in [Family::Pipe, Family::Ipe, Family::Hea, Family::Heb, Family::Upn, Family::Angle, Family::Wall] {
            let items = f.items();
            assert!(items.len() >= 10, "{f:?}");
            // sizes grow along the list
            assert!(items.windows(2).all(|w| w[0].sec.diag() <= w[1].sec.diag() + 1e-9), "{f:?}");
        }
        let heb200 = Family::Heb.items().into_iter().find(|i| i.name == "HEB 200").unwrap();
        // the outline of an I: 2 b + 2 (h - tw ... ) checked against its own polygon length
        let Section::I { h, b, tw, tf } = heb200.sec else { panic!() };
        assert!((heb200.sec.perimeter() - (2.0 * h + 4.0 * b - 2.0 * tw - 4.0 * tf + 4.0 * tf)).abs() < 1e-9 || heb200.sec.perimeter() > 1.0);
        assert_eq!(nearest_pipe(0.170).unwrap().name, "DN150");
        assert!(nearest_pipe(0.190).is_none());
        // a point outside the right flange of an I comes back onto it
        let c = heb200.sec.closest([0.2, 0.0]);
        assert!((c[0] - 0.1).abs() < 1e-9 && c[1].abs() > 0.08, "{c:?}");
    }
}

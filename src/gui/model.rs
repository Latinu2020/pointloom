//! Modelling in the 3D view: pick a catalogue item, click the element in the scan, and the section is lined up on
//! the points across it and stretched along it. The section of the scan at the selected element is shown beside.

use super::render::Solid;
use super::theme::{bold, gap, title, Palette};
use crate::processing::catalog::{self, Family, Section};
use crate::processing::contour::Plane;
use crate::processing::detect::Object;
use crate::processing::fit::{self, Fitting, Member, Role};
use crate::processing::place::{self, Spec, Why};
use crate::processing::Cloud;
use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke};
use egui_phosphor::regular as icon;
use nalgebra::Vector3;

#[derive(Clone, Copy, PartialEq)]
enum Dir {
    Auto,
    X,
    Y,
    Z,
}

pub struct Modeller {
    family: Family,
    /// the size within the family, or none for the one that fits best
    size: Option<usize>,
    dir: Dir,
    tol_mm: f32,
    gap_m: f32,
    pub members: Vec<Member>,
    selected: Option<usize>,
    /// more elements picked with a window (Shift + drag), besides `selected`
    group: Vec<usize>,
    /// a box the 3D view should look at (the element just picked in the list), taken by the view
    focus: Option<([f32; 3], [f32; 3])>,
    said: String,
    /// the scan cut across the selected element at its middle, in its section's axes
    inset: Option<Inset>,
    /// the end being dragged in the 3D view: 0 start, 1 far end
    grab: Option<usize>,
    /// elbows and tees joining the pipes
    pub fittings: Vec<Fitting>,
    /// the second element picked with Ctrl+click, to join to the selected one
    second: Option<usize>,
    /// the elements and fittings before each change, for Ctrl+Z
    undo: Vec<(Vec<Member>, Vec<Fitting>)>,
    /// the end arrows, drawn over the 3D view once it is painted
    arrows: Vec<Shape>,
    /// the section box: points outside it are left out of every fit
    pub bounds: Option<[[f32; 3]; 2]>,
    /// the scan's survey position: the end coordinates are shown and typed in survey coordinates
    pub origin: [f64; 3],
    /// where Split cuts the selected element, metres from its start
    split_t: f64,
    /// an end coordinate is being edited: one undo step for the whole edit
    editing: bool,
    /// review: the least share of the outline the scan must show (percent) for a steel or wall element to stay
    review: f32,
    /// elements drawn green, amber or red by how much they need a look
    by_quality: bool,
}

/// The settings of a batch run, copied so that it can go on another thread.
pub struct Batch {
    pub family: Family,
    pub size: Option<usize>,
    pub tol: f64,
    pub gap: f64,
    pub thick: f64,
    pub bounds: Option<[[f32; 3]; 2]>,
    pub existing: Vec<Member>,
}

impl Batch {
    /// Points outside the section box are left out.
    pub fn keep(&self) -> impl Fn(&[f32; 3]) -> bool + Sync + Send + 'static {
        let bounds = self.bounds;
        move |p| bounds.map_or(true, |[lo, hi]| (0..3).all(|k| p[k] >= lo[k] && p[k] <= hi[k]))
    }
}

/// The scan cut across an element, in a frame fixed when it was cut (so the element can move in it), and the view.
struct Inset {
    element: usize,
    origin: Vector3<f64>,
    u: Vector3<f64>,
    v: Vector3<f64>,
    pts: Vec<[f32; 2]>,
    /// middle of the view in the frame, metres; zoom over the fit-to-element scale
    look: [f64; 2],
    zoom: f32,
    big: bool,
}

impl Default for Modeller {
    fn default() -> Self {
        // the catalogue files imported before
        catalog::load_saved();
        Modeller { family: Family::Pipe, size: None, dir: Dir::Auto, tol_mm: 10.0, gap_m: 0.5, members: Vec::new(), selected: None, group: Vec::new(), focus: None, said: String::new(), inset: None, grab: None, undo: Vec::new(), arrows: Vec::new(), bounds: None, fittings: Vec::new(), second: None, origin: [0.0; 3], split_t: 0.0, editing: false, review: 40.0, by_quality: false }
    }
}

const PIPE: [u8; 3] = [70, 160, 225];
const STEEL: [u8; 3] = [225, 115, 70];
const WALL: [u8; 3] = [200, 200, 210];
const SLAB: [u8; 3] = [175, 150, 115];
const FITTING: [u8; 3] = [40, 120, 200];
const SECOND: [u8; 3] = [90, 225, 235];
const PICKED: [u8; 3] = [250, 195, 50];

/// Triangles that fill a simple counter-clockwise polygon (ear clipping).
fn fill(poly: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut left: Vec<usize> = (0..poly.len()).collect();
    let mut out = Vec::new();
    while left.len() > 3 {
        let n = left.len();
        let ear = (0..n).find(|&i| {
            let (a, b, c) = (poly[left[(i + n - 1) % n]], poly[left[i]], poly[left[(i + 1) % n]]);
            cross(a, b, c) > 1e-12 && left.iter().all(|&j| {
                let p = poly[j];
                p == a || p == b || p == c || cross(a, b, p) < 0.0 || cross(b, c, p) < 0.0 || cross(c, a, p) < 0.0
            })
        });
        let Some(i) = ear else { break };
        out.push([left[(i + n - 1) % n], left[i], left[(i + 1) % n]]);
        left.remove(i);
    }
    if left.len() == 3 {
        out.push([left[0], left[1], left[2]]);
    }
    out
}

/// One simple polygon from an outline and its holes: each hole is joined to the outside by a bridge that crosses no edge.
fn keyhole(rings: &[Vec<[f64; 2]>]) -> Vec<[f64; 2]> {
    let ccw = |r: &[[f64; 2]]| r.windows(2).map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1]).sum::<f64>() + r[r.len() - 1][0] * r[0][1] - r[0][0] * r[r.len() - 1][1] > 0.0;
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let crosses = |a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]| {
        let (c1, c2, c3, c4) = (cross(a, b, c), cross(a, b, d), cross(c, d, a), cross(c, d, b));
        c1 * c2 < -1e-12 && c3 * c4 < -1e-12
    };
    let mut poly = rings[0].clone();
    if !ccw(&poly) {
        poly.reverse();
    }
    for hole in &rings[1..] {
        let mut hole = hole.clone();
        if ccw(&hole) {
            hole.reverse();
        }
        let edges: Vec<([f64; 2], [f64; 2])> = rings.iter().flat_map(|r| r.iter().copied().zip(r.iter().copied().cycle().skip(1))).collect();
        let mut pairs: Vec<(usize, usize)> = (0..poly.len()).flat_map(|o| (0..hole.len()).map(move |h| (o, h))).collect();
        let d2 = |&(o, h): &(usize, usize)| (poly[o][0] - hole[h][0]).powi(2) + (poly[o][1] - hole[h][1]).powi(2);
        pairs.sort_by(|a, b| d2(a).total_cmp(&d2(b)));
        let Some(&(o, h)) = pairs.iter().find(|&&(o, h)| edges.iter().all(|&(c, d)| !crosses(poly[o], hole[h], c, d))) else { continue };
        let mut merged: Vec<[f64; 2]> = poly[..=o].to_vec();
        merged.extend(hole[h..].iter().chain(&hole[..=h]));
        merged.extend(&poly[o..]);
        poly = merged;
    }
    poly
}

impl Modeller {
    fn inside(&self, p: &[f32; 3]) -> bool {
        self.bounds.map_or(true, |[lo, hi]| (0..3).all(|k| p[k] >= lo[k] && p[k] <= hi[k]))
    }

    /// The points within `half` of the plane and inside the section box, in the plane's axes.
    fn slice(&self, cloud: &Cloud, pl: &Plane, half: f64) -> Vec<[f32; 2]> {
        place::slice(cloud, pl, half, &|p| self.inside(p))
    }

    /// The box of element `i` with half a metre around it, for the section box and the camera.
    fn bounds_of(&self, i: usize) -> Option<([f32; 3], [f32; 3])> {
        let m = self.members.get(i)?;
        let end = [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length);
        let r = m.item.sec.diag() / 2.0 + 0.5;
        Some(([0, 1, 2].map(|k| (m.start[k].min(end[k]) - r) as f32), [0, 1, 2].map(|k| (m.start[k].max(end[k]) + r) as f32)))
    }

    /// The selected element's box with half a metre around it, for the section box.
    pub fn selected_bounds(&self) -> Option<([f32; 3], [f32; 3])> {
        self.bounds_of(self.selected?)
    }

    /// The box to bring into view, once: set when an element is picked from the list or stepped to with the arrow keys.
    pub fn take_focus(&mut self) -> Option<([f32; 3], [f32; 3])> {
        self.focus.take()
    }

    /// Picks element `i` and asks the 3D view to look at it.
    fn pick_element(&mut self, i: usize) {
        (self.selected, self.second, self.inset) = (Some(i), None, None);
        self.group.clear();
        self.focus = self.bounds_of(i);
        self.said = self.members[i].describe();
    }

    /// Every element that has a point of its axis (an end or the middle) inside the window is picked: a window
    /// drawn with Shift and the mouse. Returns how many.
    pub fn select_window(&mut self, win: Rect, proj: &dyn Fn([f64; 3]) -> Option<Pos2>) -> usize {
        let hit: Vec<usize> = (0..self.members.len())
            .filter(|&i| {
                let m = &self.members[i];
                [0.0, 0.5, 1.0].iter().any(|t| proj([0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length * t)).is_some_and(|p| win.contains(p)))
            })
            .collect();
        (self.selected, self.second, self.inset) = (hit.first().copied(), None, None);
        self.group = hit.iter().copied().skip(1).collect();
        self.said = match hit.len() {
            0 => tr!("Nimic în fereastră.", "Nothing in the window.").into(),
            1 => self.members[hit[0]].describe(),
            n => tr!(format!("{n} elemente alese. Delete le șterge, Ctrl+Z anulează."), format!("{n} elements picked. Delete removes them, Ctrl+Z undoes.")),
        };
        hit.len()
    }

    /// Picks the whole run of the selected pipe: every pipe joined to it by elbows and tees.
    pub fn pick_run(&mut self) {
        let Some(i) = self.selected else { return };
        let run = fit::run_of(&self.members, &self.fittings, i);
        self.group = run.iter().copied().filter(|&j| j != i).collect();
        self.second = None;
        self.said = tr!(format!("Traseu: {} țevi alese. Profilul ales se aplică la toate.", run.len()), format!("Run: {} pipes picked. A size chosen now applies to all of them.", run.len()));
    }

    /// Gives the selected pipe, the other picked pipes and the fittings on them the size `item`; one undo step.
    fn resize_pipes(&mut self, item: crate::processing::catalog::Item) {
        let all: Vec<usize> = self.selected.into_iter().chain(self.group.iter().copied()).filter(|&i| self.members.get(i).is_some_and(|m| m.role == Role::Pipe)).collect();
        let group = self.group.clone();
        self.keep();
        self.group = group;
        let picked: Vec<Member> = all.iter().map(|&i| self.members[i].clone()).collect();
        let on = |p: [f64; 3]| picked.iter().any(|m| fit::ends_at(m, p));
        // shortcut: a bend keeps its radius; join the pipes again if the new size needs the longer one
        for f in &mut self.fittings {
            let ports = fit::ports(f);
            match f {
                Fitting::Elbow { item: size, .. } if ports.iter().any(|&p| on(p)) => *size = item.clone(),
                Fitting::Tee { run, branch, .. } => {
                    if on(ports[0]) || on(ports[1]) {
                        *run = item.clone();
                    }
                    if on(ports[2]) {
                        *branch = item.clone();
                    }
                }
                _ => {}
            }
        }
        for &i in &all {
            self.members[i].item = item.clone();
        }
        self.said = tr!(format!("{} țevi: {}. Ctrl+Z anulează.", all.len(), item.name), format!("{} pipes: {}. Ctrl+Z undoes.", all.len(), item.name));
    }

    /// Picks the next element after the picked one that needs a look (see `fit::grade`), going round.
    pub fn next_to_check(&mut self) {
        let n = self.members.len();
        let from = self.selected.map_or(0, |i| i + 1);
        match (from..from + n).map(|i| i % n.max(1)).find(|&i| fit::grade(&self.members[i]) > 0) {
            Some(i) => self.pick_element(i),
            None => self.said = tr!("Nimic de verificat: toate stau bine pe puncte.", "Nothing to check: all lie well on the points.").into(),
        }
    }

    /// Steps the pick to the next or previous element (the arrow keys) and looks at it.
    fn step_through(&mut self, forward: bool) {
        let n = self.members.len();
        if n == 0 {
            return;
        }
        let i = match self.selected {
            Some(i) if forward => (i + 1) % n,
            Some(i) => (i + n - 1) % n,
            None if forward => 0,
            None => n - 1,
        };
        self.pick_element(i);
    }

    /// A new scan: what was modelled on the old one does not belong to it.
    pub fn clear(&mut self) {
        *self = Modeller { family: self.family, size: self.size, dir: self.dir, tol_mm: self.tol_mm, gap_m: self.gap_m, origin: self.origin, ..Default::default() };
    }

    /// Places the chosen catalogue item on the element under `at` (a point of the scan, local coordinates).
    pub fn place(&mut self, cloud: &Cloud, at: [f32; 3]) {
        let at = at.map(|c| c as f64);
        let tol = self.tol_mm as f64 / 1000.0;
        let bounds = self.bounds;
        let keep = move |p: &[f32; 3]| bounds.map_or(true, |[lo, hi]| (0..3).all(|k| p[k] >= lo[k] && p[k] <= hi[k]));
        let m = if self.family == Family::Slab {
            let thick = self.size.and_then(|i| Family::Slab.items().get(i).cloned()).map_or(0.2, |it| if let Section::Rect { h, .. } = it.sec { h } else { 0.2 });
            place::slab(cloud, at, tol, thick, &keep).ok_or(Why::NoFit)
        } else {
            let axis = match self.dir {
                Dir::X => Some([1.0, 0.0, 0.0]),
                Dir::Y => Some([0.0, 1.0, 0.0]),
                Dir::Z => Some([0.0, 0.0, 1.0]),
                Dir::Auto => None,
            };
            place::member(cloud, at, &Spec { family: self.family, size: self.size, axis, tol, gap: self.gap_m as f64, min_cover: 0.0, keep: &keep })
        };
        match m {
            Ok(m) => {
                self.said = m.describe();
                self.keep();
                self.members.push(m);
                self.selected = Some(self.members.len() - 1);
                self.inset = None;
            }
            Err(why) => {
                self.said = match (why, self.family) {
                    (Why::Flat, _) => tr!("Acolo e o suprafață plană: alege direcția elementului (X, Y sau Z) și dă din nou clic.", "That is a flat surface: choose the element's direction (X, Y or Z) and click again.").into(),
                    (Why::NoFit, Family::Slab) => tr!("Nu găsesc o suprafață orizontală acolo. Dă clic pe pardoseală sau pe fața de sus a plăcii.", "No level surface there. Click on the floor or the top of the slab.").into(),
                    (Why::NoFit, _) => tr!("Profilul nu se potrivește pe punctele de acolo. Încearcă altă mărime, altă direcție sau o toleranță mai mare.", "The section does not fit the points there. Try another size, another direction or a larger tolerance.").into(),
                    (Why::NoExtent, _) => tr!("Profilul nu se continuă de-a lungul norului.", "The section does not continue along the scan.").into(),
                };
            }
        }
    }

    /// Whether the picked element is a beam or a column of an I-section family.
    pub fn picked_i_section(&self) -> bool {
        self.selected.and_then(|i| self.members.get(i)).is_some_and(|m| matches!(m.role, Role::Beam | Role::Column) && matches!(m.item.sec, Section::I { .. }))
    }

    /// Tries the I-section families other than the picked element's: one that fits about as well or better is said
    /// and kept as the element's near alternative.
    pub fn other_family(&mut self, cloud: &Cloud) {
        let Some(i) = self.selected.filter(|_| self.picked_i_section()) else { return };
        let keep = self.batch().keep();
        let m = &mut self.members[i];
        self.said = match place::other_family(cloud, m, self.tol_mm as f64 / 1000.0, &keep) {
            Some((name, worse)) => {
                let said = if worse < 0.0 {
                    tr!(format!("{name} se potrivește cu {:.0} % mai bine decât {}.", -worse * 100.0, m.item.name), format!("{name} fits {:.0} % better than {}.", -worse * 100.0, m.item.name))
                } else {
                    tr!(format!("{name} se potrivește aproape la fel ({:+.0} %): verifică pe desen.", worse * 100.0), format!("{name} fits nearly as well ({:+.0} %): check the drawing.", worse * 100.0))
                };
                m.alt = Some((name, worse));
                said
            }
            None => tr!(format!("Nicio altă familie nu se potrivește la fel de bine ca {}.", m.item.name), format!("No other family fits as well as {}.", m.item.name)),
        };
    }

    pub fn choose(&mut self, f: Family) {
        self.family = f;
        self.size = None;
    }

    pub fn family(&self) -> Family {
        self.family
    }

    pub fn said(&self) -> &str {
        &self.said
    }

    /// What a batch run needs from the panel: the chosen family and size, the tolerances, the section box, the
    /// thickness for slabs, and the elements already modelled.
    pub fn batch(&self) -> Batch {
        let thick = self.size.and_then(|i| Family::Slab.items().get(i).cloned()).map_or(0.2, |it| if let Section::Rect { h, .. } = it.sec { h } else { 0.2 });
        Batch { family: self.family, size: self.size, tol: self.tol_mm as f64 / 1000.0, gap: self.gap_m as f64, thick, bounds: self.bounds, existing: self.members.clone() }
    }

    /// Removes the elements that are the same one made twice (see `fit::duplicate`), keeping the one the scan shows
    /// more of. Returns how many went.
    pub fn clean(&mut self) -> usize {
        let mut gone: Vec<usize> = Vec::new();
        for i in 0..self.members.len() {
            for j in 0..i {
                if gone.contains(&i) || gone.contains(&j) || !fit::duplicate(&self.members[i], &self.members[j]) {
                    continue;
                }
                let (a, b) = (&self.members[i], &self.members[j]);
                // the better covered stays; when equal, the longer
                let worse = if (a.covered, a.length) < (b.covered, b.length) { i } else { j };
                gone.push(worse);
            }
        }
        if gone.is_empty() {
            return 0;
        }
        gone.sort_unstable();
        self.keep();
        for &i in gone.iter().rev() {
            self.members.remove(i);
        }
        (self.selected, self.second, self.inset) = (None, None, None);
        gone.len()
    }

    /// Adds elements made in a batch, leaving out those already modelled; one undo step.
    pub fn adopt_members(&mut self, new: Vec<Member>) {
        let mut fresh: Vec<Member> = Vec::new();
        for mut m in new {
            fit::straighten(&mut m, 0.01);
            if !self.members.iter().chain(&fresh).any(|e| fit::duplicate(&m, e)) {
                fresh.push(m);
            }
        }
        if fresh.is_empty() {
            self.said = tr!("Nimic nou găsit.", "Nothing new found.").into();
            return;
        }
        self.keep();
        self.said = tr!(format!("{} elemente adăugate. Verifică-le și corectează.", fresh.len()), format!("{} elements added. Check them and correct.", fresh.len())).into();
        self.members.extend(fresh);
        self.selected = None;
        self.inset = None;
    }

    fn mid_inside(&self, m: &Member) -> bool {
        let h = m.length / 2.0;
        self.inside(&[0, 1, 2].map(|k| (m.start[k] + m.axis[k] * h) as f32))
    }

    /// Takes the pipes found by the automatic detection as modelled pipes (in the section box, when it is on), leaving
    /// out those already modelled. `shift` moves the detection's coordinates into the scan's.
    pub fn adopt(&mut self, cloud: &Cloud, objects: &[Object], shift: [f64; 3]) {
        let mut new: Vec<Member> = Vec::new();
        let mut skipped = 0;
        let inside = self.batch().keep();
        for mut m in objects.iter().filter_map(fit::detected_pipe) {
            m.start = [0, 1, 2].map(|k| m.start[k] + shift[k]);
            if !self.mid_inside(&m) || self.members.iter().chain(&new).any(|e| e.role == Role::Pipe && fit::same_run(&m, e)) {
                skipped += 1;
            } else {
                // the detection is rough: fit it again on the points, and measure how well the scan shows it
                crate::processing::place::refit_pipe(cloud, &mut m, self.tol_mm as f64 / 1000.0, &inside);
                fit::straighten(&mut m, 0.01);
                new.push(m);
            }
        }
        if new.is_empty() {
            self.said = tr!(format!("Nicio țeavă nouă ({skipped} sărite: deja modelate sau în afara cutiei)."), format!("No new pipes ({skipped} skipped: already modelled or outside the box).")).into();
            return;
        }
        self.keep();
        self.said = tr!(format!("{} țevi preluate din detecție, {skipped} sărite. Verifică-le și corectează.", new.len()), format!("{} pipes taken from the detection, {skipped} skipped. Check them and correct.", new.len())).into();
        self.members.extend(new);
        self.selected = None;
        self.inset = None;
    }

    /// Whether anything is picked, whether a second one is too, and whether there is something to undo.
    pub fn picked(&self) -> (bool, bool, bool) {
        (self.selected.is_some() || !self.group.is_empty(), self.selected.is_some() && self.second.is_some(), !self.undo.is_empty())
    }

    /// The switch of the colouring by quality.
    pub fn quality_colours(&mut self) -> &mut bool {
        &mut self.by_quality
    }

    /// Fits every pipe that is in no fitting, every wall and every slab finely on its points.
    pub fn fine_fit(&mut self, cloud: &Cloud) {
        let inside = self.batch().keep();
        let ports: Vec<[f64; 3]> = self.fittings.iter().flat_map(fit::ports).collect();
        let mut members = self.members.clone();
        let (mut better, mut joined, mut holes) = (0, 0, 0);
        for m in members.iter_mut() {
            if matches!(m.role, Role::Wall | Role::Slab) {
                if crate::processing::loa::fine_plane(cloud, m, &inside) {
                    better += 1;
                }
                continue;
            }
            if m.role != Role::Pipe {
                continue;
            }
            if ports.iter().any(|&p| fit::ends_at(m, p)) {
                joined += 1;
            } else if crate::processing::loa::fine_pipe(cloud, m, &inside) {
                (m.rms, m.covered) = crate::processing::place::pipe_quality(cloud, m, self.tol_mm as f64 / 1000.0, &inside);
                better += 1;
            }
        }
        // walls in one another's place are cut back before their openings are looked for
        let cut = fit::trim_walls(&mut members);
        better += cut;
        // doors and windows, where the walls now stand
        for m in members.iter_mut().filter(|m| m.role == Role::Wall) {
            let found = crate::processing::openings::find(cloud, m, &inside);
            holes += found.len();
            better += usize::from(found != m.outline);
            m.outline = found;
        }
        if better > 0 {
            (self.selected, self.second) = (None, None);
            self.keep();
            self.members = members;
            self.inset = None;
        }
        self.said = tr!(format!("{better} elemente potrivite mai fin, {cut} pereți suprapuși tăiați sau scoși, {holes} goluri de uși și ferestre; {joined} țevi cu racorduri au rămas cum erau."), format!("{better} elements fitted more finely, {cut} overlapping walls cut or removed, {holes} door and window openings; {joined} pipes with fittings left as they were.")).into();
    }

    /// Takes the detected walls as modelled walls (in the section box, when it is on), leaving out those already there.
    pub fn adopt_walls(&mut self, objects: &[Object], shift: [f64; 3], spacing: f64) {
        let new: Vec<Member> = fit::detected_walls(objects, shift, 0.2, spacing).into_iter().filter(|m| self.mid_inside(m) && !self.members.iter().any(|e| fit::same_wall(m, e))).collect();
        if new.is_empty() {
            return;
        }
        self.keep();
        self.members.extend(new);
        self.selected = None;
        self.inset = None;
    }

    /// Puts the elements that run nearly along or across the building's axes exactly onto them; those already in a
    /// fitting stay. A pipe moves only while its points still lie on it.
    pub fn align(&mut self, cloud: &Cloud) {
        let Some(axis) = fit::building_axis(&self.members) else { return };
        let inside = self.batch().keep();
        let tol = self.tol_mm as f64 / 1000.0;
        let ports: Vec<[f64; 3]> = self.fittings.iter().flat_map(fit::ports).collect();
        for m in self.members.iter_mut().filter(|m| !ports.iter().any(|&p| fit::ends_at(m, p))) {
            if m.role == Role::Pipe {
                crate::processing::place::align_pipe(cloud, m, axis, tol, &inside);
            } else {
                // a detected wall is rough: it may turn further
                fit::align(m, axis, if m.role == Role::Wall { 0.15 } else { 0.02 });
            }
        }
    }

    /// Adds an elbow or a tee wherever pipes meet (in the section box, when it is on).
    pub fn auto_join(&mut self, cloud: Option<&Cloud>) {
        let mut members = self.members.clone();
        let inside = self.batch().keep();
        // a fitting that would pull a pipe off its points is not made
        let made = fit::auto_connect_if(&mut members, &self.fittings, &|m| self.mid_inside(m), &|before, after| cloud.map_or(true, |c| crate::processing::loa::keeps_fit(c, before, after, &inside)));
        if made.is_empty() {
            self.said = format!("{}", tr!("Nu găsesc țevi care să se întâlnească și să aibă nevoie de racord.", "No pipes meeting that need a fitting."));
            return;
        }
        let elbows = made.iter().filter(|f| matches!(f, Fitting::Elbow { .. })).count();
        self.keep();
        self.said = tr!(format!("{elbows} coturi și {} teuri adăugate.", made.len() - elbows), format!("{elbows} elbows and {} tees added.", made.len() - elbows)).into();
        self.members = members;
        self.fittings.extend(made);
        self.inset = None;
    }

    pub fn pipes(&self) -> usize {
        self.members.iter().filter(|m| m.role == Role::Pipe).count()
    }

    /// Joins the selected and the second pipe with an elbow or a tee.
    pub fn join(&mut self) {
        let (Some(i), Some(j)) = (self.selected, self.second) else { return };
        let (mut a, mut b) = (self.members[i].clone(), self.members[j].clone());
        match fit::connect(&mut a, &mut b) {
            Ok(f) => {
                self.keep();
                (self.members[i], self.members[j]) = (a, b);
                self.said = match &f {
                    Fitting::Elbow { angle, .. } => tr!(format!("Cot de {:.0}° adăugat.", angle.to_degrees()), format!("{:.0}° elbow added.", angle.to_degrees())),
                    Fitting::Tee { .. } => tr!("Teu adăugat.", "Tee added.").into(),
                };
                self.fittings.push(f);
                self.second = None;
                self.inset = None;
            }
            Err(e) => self.said = e.into(),
        }
    }

    /// Remembers the elements as they are, before a change.
    fn keep(&mut self) {
        self.group.clear();
        self.undo.push((self.members.clone(), self.fittings.clone()));
        if self.undo.len() > 50 {
            self.undo.remove(0);
        }
    }

    fn delete(&mut self, i: usize) {
        self.keep();
        self.members.remove(i);
        self.selected = None;
        self.second = None;
        self.inset = None;
        self.said = tr!("Element șters. Ctrl+Z îl aduce înapoi.", "Element deleted. Ctrl+Z brings it back.").into();
    }

    /// Deletes the picked elements together: one undo step.
    pub fn delete_picked(&mut self) {
        let mut all: Vec<usize> = self.group.iter().copied().chain(self.selected).filter(|&i| i < self.members.len()).collect();
        all.sort_unstable();
        all.dedup();
        if all.is_empty() {
            return;
        }
        self.keep();
        for &i in all.iter().rev() {
            self.members.remove(i);
        }
        (self.selected, self.second, self.inset) = (None, None, None);
        self.said = tr!(format!("{} elemente șterse. Ctrl+Z le aduce înapoi.", all.len()), format!("{} elements deleted. Ctrl+Z brings them back.", all.len())).into();
    }

    pub fn back(&mut self) {
        if let Some((m, f)) = self.undo.pop() {
            (self.members, self.fittings) = (m, f);
            self.second = None;
            self.group.clear();
            self.selected = self.selected.filter(|&i| i < self.members.len());
            self.inset = None;
            self.said = tr!("Anulat.", "Undone.").into();
        }
    }

    /// Delete removes the selected element, Ctrl+Z undoes the last change (not while typing in a field).
    pub fn keys(&mut self, ctx: &egui::Context) {
        if ctx.memory(|m| m.focused().is_some()) {
            return;
        }
        let (del, undo) = ctx.input(|i| (i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace), i.modifiers.command && i.key_pressed(egui::Key::Z)));
        if del {
            self.delete_picked();
        }
        // the arrow keys go through the elements one by one, the view following: a quick review
        if ctx.input(|i| i.key_pressed(egui::Key::ArrowDown) || i.key_pressed(egui::Key::ArrowRight)) {
            self.step_through(true);
        } else if ctx.input(|i| i.key_pressed(egui::Key::ArrowUp) || i.key_pressed(egui::Key::ArrowLeft)) {
            self.step_through(false);
        }
        if undo {
            self.back();
        }
    }

    /// Selects the element drawn under `at`, if there is one.
    /// With `add` (Ctrl), the element becomes the second one, to join to the selected one.
    pub fn select_at(&mut self, at: Pos2, proj: &dyn Fn([f64; 3]) -> Option<Pos2>, add: bool) -> bool {
        let mut best: Option<(f32, usize)> = None;
        for (i, m) in self.members.iter().enumerate() {
            let end = [0, 1, 2].map(|k| m.start[k] + m.axis[k] * m.length);
            let side = [0, 1, 2].map(|k| m.start[k] + m.xdir[k] * m.item.sec.diag() / 2.0);
            let (Some(a), Some(b), Some(r)) = (proj(m.start), proj(end), proj(side)) else { continue };
            // distance from the click to the axis on the screen, against the element's half width there
            let ab = b - a;
            let t = ((at - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
            let d = (a + ab * t - at).length();
            if d < (r - a).length().max(8.0) && best.map_or(true, |b| d < b.0) {
                best = Some((d, i));
            }
        }
        let Some((_, i)) = best else { return false };
        if add && self.selected.is_some_and(|s| s != i) {
            self.second = Some(i);
            self.said = tr!("Două țevi alese: apasă „Racordează” în dreapta pentru cot sau teu.", "Two pipes picked: press “Join” on the right for an elbow or a tee.").into();
            return true;
        }
        self.second = None;
        self.selected = Some(i);
        self.said = self.members[i].describe();
        true
    }

    /// The arrows of the selected element: one at each end, and for a wall or slab one on each side as well, so all
    /// four edges can be dragged. True while an arrow is held, so the camera stays still.
    pub fn ui_handles(&mut self, ui: &egui::Ui, r: &egui::Response, proj: &dyn Fn([f64; 3]) -> Option<Pos2>) -> bool {
        self.arrows.clear();
        let Some(i) = self.selected.filter(|&i| i < self.members.len()) else {
            self.grab = None;
            return false;
        };
        let m = &self.members[i];
        let (s, a, x) = (Vector3::from(m.start), Vector3::from(m.axis), Vector3::from(m.xdir));
        let mid = s + a * (m.length / 2.0);
        let width = if let Section::Rect { w, .. } = m.item.sec { Some(w) } else { None };
        // each handle: where it sits and which way is out, in the scan
        let mut world = vec![(s, -a), (s + a * m.length, a)];
        if let Some(w) = width {
            world.extend([(mid - x * (w / 2.0), -x), (mid + x * (w / 2.0), x)]);
        }
        let v3 = |v: Vector3<f64>| [v.x, v.y, v.z];
        // on the screen: the base, and pixels per metre outward; none when that edge points at the eye
        let handles: Vec<Option<(Pos2, egui::Vec2)>> = world
            .iter()
            .map(|&(w, e)| {
                let (b, t) = (proj(v3(w))?, proj(v3(w + e * 0.1))?);
                let per = (t - b) / 0.1;
                (per.length() > 1.0).then_some((b, per))
            })
            .collect();
        let grip = |k: usize| handles[k].map(|(b, per)| b + per.normalized() * 34.0);
        let near = |k: usize, p: Pos2| handles[k].is_some_and(|(b, _)| (b - p).length() < 10.0) || grip(k).is_some_and(|g| (g - p).length() < 14.0);
        let press = ui.input(|i| i.pointer.press_origin());
        if r.drag_started_by(egui::PointerButton::Primary) {
            self.grab = press.and_then(|p| (0..handles.len()).find(|&k| near(k, p)));
            if self.grab.is_some() {
                self.keep();
            }
        }
        if let Some((k, Some((_, per)))) = self.grab.map(|k| (k, handles.get(k).copied().flatten())) {
            // metres the edge moves outward
            let t = (r.drag_delta().dot(per) / per.length_sq()) as f64;
            let m = &mut self.members[i];
            let shift = |m: &mut Member, d: Vector3<f64>| m.start = [m.start[0] + d.x, m.start[1] + d.y, m.start[2] + d.z];
            match k {
                0 if m.length + t > 0.01 => {
                    shift(m, -a * t);
                    m.length += t;
                }
                1 => m.length = (m.length + t).max(0.01),
                2 | 3 => {
                    if let Section::Rect { w, h } = m.item.sec {
                        let t = t.max(0.02 - w);
                        m.item.sec = Section::Rect { w: w + t, h };
                        shift(m, x * (if k == 3 { t } else { -t } / 2.0));
                    }
                }
                _ => {}
            }
            if !r.dragged() {
                self.grab = None;
                self.inset = None;
            }
        }
        // draw: a red arrow out of each edge, a blue grip on the edge itself
        let paint = ui.painter();
        let mut shapes = Vec::new();
        let hover = r.hover_pos();
        for k in 0..handles.len() {
            let Some((base, per)) = handles[k] else { continue };
            let out = per.normalized();
            let tip = base + out * 34.0;
            let hot = self.grab == Some(k) || hover.is_some_and(|h| near(k, h));
            let col = if hot { Color32::from_rgb(255, 120, 100) } else { Color32::from_rgb(225, 60, 50) };
            shapes.push(Shape::line_segment([base, tip], Stroke::new(if hot { 4.0_f32 } else { 3.0 }, col)));
            let side = vec2(-out.y, out.x) * 7.0;
            shapes.push(Shape::convex_polygon(vec![tip + out * 12.0, tip + side, tip - side], col, Stroke::NONE));
            shapes.push(Shape::circle_filled(base, if hot { 7.0 } else { 6.0 }, Color32::WHITE));
            shapes.push(Shape::circle_filled(base, if hot { 5.5 } else { 4.5 }, Color32::from_rgb(40, 90, 230)));
        }
        let shown = self.grab.or_else(|| hover.and_then(|h| (0..handles.len()).find(|&k| near(k, h))));
        if let (Some(k), Some((base, _))) = (shown, shown.and_then(|k| handles[k])) {
            let m = &self.members[i];
            let txt = match (k, m.item.sec) {
                (2 | 3, Section::Rect { w, .. }) => format!("{} {w:.3} m", tr!("lățime", "width")),
                _ => format!("{} {:.3} m", tr!("lungime", "length"), m.length),
            };
            let galley = paint.layout_no_wrap(txt, bold(13.5), Color32::WHITE);
            let back = Rect::from_center_size(base - vec2(0.0, 26.0), galley.size() + vec2(14.0, 8.0));
            shapes.push(Shape::rect_filled(back, 5.0, Color32::from_black_alpha(190)));
            shapes.push(Shape::galley(back.center() - galley.size() / 2.0, galley, Color32::WHITE));
        }
        self.arrows = shapes;
        self.grab.is_some()
    }

    /// The elements as triangles for a drawing, each with the DXF layer of its kind (local coordinates).
    pub fn triangles(&self) -> Vec<(&'static str, [[f64; 3]; 3])> {
        let layers = crate::processing::dxf::MODEL_LAYERS;
        let mut out = Vec::new();
        for (roles, layer) in [(&[Role::Pipe][..], layers[0].0), (&[Role::Beam, Role::Column][..], layers[1].0), (&[Role::Wall][..], layers[2].0), (&[Role::Slab][..], layers[3].0)] {
            let mut one = Modeller { members: self.members.iter().filter(|m| roles.contains(&m.role)).cloned().collect(), ..Default::default() };
            if roles[0] == Role::Pipe {
                one.fittings = self.fittings.clone();
            }
            let v: Vec<[f64; 3]> = one.solids().iter().map(|s| s.pos.map(|c| c as f64)).collect();
            out.extend(v.chunks_exact(3).map(|t| (layer, [t[0], t[1], t[2]])));
        }
        out
    }

    /// The elements as shaded triangles for the 3D view.
    pub fn solids(&self) -> Vec<Solid> {
        let mut out = Vec::new();
        let tees: Vec<Member> = self.fittings.iter().flat_map(|f| f.pieces()).collect();
        for (i, m) in self.members.iter().chain(&tees).enumerate() {
            let rgb = if self.selected == Some(i) || self.group.contains(&i) {
                PICKED
            } else if self.second == Some(i) {
                SECOND
            } else if i >= self.members.len() {
                FITTING
            } else if self.by_quality {
                [[84, 170, 92], [235, 170, 40], [222, 82, 72]][fit::grade(m) as usize]
            } else {
                match m.role {
                    Role::Pipe => PIPE,
                    Role::Wall => WALL,
                    Role::Slab => SLAB,
                    _ => STEEL,
                }
            };
            // a wall with openings is drawn as the boxes around them
            for m in &crate::processing::openings::pieces(m) {
                // a floor with its own outline: a flat polygon, its top face at start + half the thickness
                if let (Role::Slab, Section::Rect { h: thick, .. }) = (m.role, m.item.sec) {
                    if m.outline.first().is_some_and(|r| r.len() >= 3) {
                        let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
                        let top = |q: [f64; 2], dz: f64| Vector3::from(m.start) + a * q[0] + x * q[1] + Vector3::new(0.0, 0.0, thick / 2.0 + dz);
                        let mut put = |p: Vector3<f64>, n: Vector3<f64>| out.push(Solid { pos: [p.x as f32, p.y as f32, p.z as f32], normal: [n.x as f32, n.y as f32, n.z as f32], rgba: [rgb[0], rgb[1], rgb[2], 255] });
                        let o = &keyhole(&m.outline);
                        for tri in fill(o) {
                            for k in tri {
                                put(top(o[k], 0.0), Vector3::z());
                            }
                            for k in tri.into_iter().rev() {
                                put(top(o[k], -thick), -Vector3::z());
                            }
                        }
                        // the walls of the slab: round every ring, the outside and the holes
                        for (q0, q1) in m.outline.iter().flat_map(|ring| ring.iter().copied().zip(ring.iter().copied().cycle().skip(1))) {
                            let n = (a * (q1[0] - q0[0]) + x * (q1[1] - q0[1])).cross(&Vector3::z()).try_normalize(1e-12).unwrap_or(Vector3::z());
                            for (q, dz) in [(q0, 0.0), (q1, -thick), (q1, 0.0), (q0, 0.0), (q0, -thick), (q1, -thick)] {
                                put(top(q, dz), n);
                            }
                        }
                        continue;
                    }
                }
                let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
                let y = a.cross(&x);
                let s = Vector3::from(m.start);
                let o = m.item.sec.outline();
                let at = |q: [f64; 2], t: f64| s + x * q[0] + y * q[1] + a * t;
                let mut put = |p: Vector3<f64>, n: Vector3<f64>| out.push(Solid { pos: [p.x as f32, p.y as f32, p.z as f32], normal: [n.x as f32, n.y as f32, n.z as f32], rgba: [rgb[0], rgb[1], rgb[2], 255] });
                let round = m.item.sec.round();
                for k in 0..o.len() {
                    let (q0, q1) = (o[k], o[(k + 1) % o.len()]);
                    // a pipe is smooth: each corner keeps its own radial normal
                    let side = |q: [f64; 2]| if round { (x * q[0] + y * q[1]).normalize() } else { (x * (q1[1] - q0[1]) - y * (q1[0] - q0[0])).normalize() };
                    let (n0, n1) = (side(q0), side(q1));
                    for (q, t, n) in [(q0, 0.0, n0), (q1, 0.0, n1), (q1, m.length, n1), (q0, 0.0, n0), (q1, m.length, n1), (q0, m.length, n0)] {
                        put(at(q, t), n);
                    }
                }
                for (t, n) in [(0.0, -a), (m.length, a)] {
                    for tri in fill(&o) {
                        for k in tri {
                            put(at(o[k], t), n);
                        }
                    }
                }
            }
        }
        // elbows: rings of the pipe circle along the arc
        for f in &self.fittings {
            let Fitting::Elbow { item, start, centre, normal, angle, .. } = f else { continue };
            let r = item.sec.diag() / 2.0;
            let (c, n) = (Vector3::from(*centre), Vector3::from(*normal));
            let steps = ((angle.to_degrees() / 6.0).ceil() as usize).max(4);
            let ring = |s: usize| -> Vec<(Vector3<f64>, Vector3<f64>)> {
                let t = angle * s as f64 / steps as f64;
                let q = Vector3::from(fit::turn([start[0] - centre[0], start[1] - centre[1], start[2] - centre[2]], *normal, t));
                let e = q.normalize();
                (0..24).map(|k| {
                    let b = k as f64 / 24.0 * std::f64::consts::TAU;
                    let d = e * b.cos() + n * b.sin();
                    (c + q + d * r, d)
                }).collect()
            };
            let mut put = |p: Vector3<f64>, d: Vector3<f64>| out.push(Solid { pos: [p.x as f32, p.y as f32, p.z as f32], normal: [d.x as f32, d.y as f32, d.z as f32], rgba: [FITTING[0], FITTING[1], FITTING[2], 255] });
            for s in 0..steps {
                let (r0, r1) = (ring(s), ring(s + 1));
                for k in 0..24 {
                    let l = (k + 1) % 24;
                    for v in [r0[k], r0[l], r1[l], r0[k], r1[l], r1[k]] {
                        put(v.0, v.1);
                    }
                }
            }
        }
        out
    }

    // ------------------------------------------------------------ panels
    fn step(ui: &mut egui::Ui, p: &Palette, n: &str, text: &str) {
        ui.add_space(12.0);
        ui.label(RichText::new(format!("{n}   {text}")).font(bold(14.0)).color(p.accent));
        ui.add_space(2.0);
    }

    fn choice<T: PartialEq + Copy>(ui: &mut egui::Ui, p: &Palette, now: &mut T, all: &[(T, &str)]) -> bool {
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(4.0, 4.0);
            for &(v, name) in all {
                let on = *now == v;
                let b = egui::Button::new(RichText::new(name).size(13.0).color(if on { p.on_accent } else { p.text })).fill(if on { p.accent } else { p.field }).min_size(vec2(44.0, 28.0));
                if ui.add(b).clicked() && !on {
                    *now = v;
                    changed = true;
                }
            }
        });
        changed
    }

    /// The left panel: catalogue, direction, tolerances and what a click does.
    pub fn ui_left(&mut self, ui: &mut egui::Ui, p: &Palette) {
        title(ui, tr!("Modelare din catalog", "Model from the catalogue"));
        ui.label(RichText::new(tr!("Elementul ales se aliniază pe norul de puncte și se întinde pe lungimea lui.", "The chosen element is lined up on the point cloud and stretched along its length.")).size(12.0).color(p.dim));

        Self::step(ui, p, "1", tr!("Catalog", "Catalogue"));
        let families: Vec<(Family, &str)> = Family::all().into_iter().map(|f| (f, f.name())).collect();
        if Self::choice(ui, p, &mut self.family, &families) {
            self.size = None;
        }
        if self.family == Family::Slab {
            ui.label(RichText::new(tr!("Dă clic pe pardoseală: nivelul și conturul plăcii se iau din scanare. Alege grosimea mai jos (Auto = 20 cm).", "Click on the floor: the level and outline of the slab come from the scan. Pick the thickness below (Auto = 20 cm).")).size(12.0).color(p.dim));
        }
        if self.family == Family::Wall {
            ui.label(RichText::new(tr!("Grosimea se citește din cele două fețe scanate și se rotunjește la catalog (10–60 cm). Dă clic pe o față a peretelui.", "The thickness is read from the two scanned faces and rounded to the catalogue (10–60 cm). Click on a face of the wall.")).size(12.0).color(p.dim));
        } else {
            ui.add_space(4.0);
            let items = self.family.items();
            egui::Frame::none().fill(p.field).rounding(6.0).inner_margin(4.0).show(ui, |ui| {
                egui::ScrollArea::vertical().id_salt("sizes").max_height(230.0).show(ui, |ui| {
                    let mut rows: Vec<(Option<usize>, String, Option<Section>)> = vec![(None, tr!("Auto · cea mai potrivită", "Auto · best fit").to_string(), None)];
                    rows.extend(items.iter().enumerate().map(|(i, it)| (Some(i), it.name.clone(), Some(it.sec))));
                    for (i, name, sec) in rows {
                        let on = self.size == i;
                        let (rect, r) = ui.allocate_exact_size(vec2(ui.available_width() - 10.0, 30.0), Sense::click());
                        if on || r.hovered() {
                            ui.painter().rect_filled(rect, 4.0, if on { p.accent } else { p.line });
                        }
                        let ink = if on { p.on_accent } else { p.text };
                        let c = rect.left_center() + vec2(18.0, 0.0);
                        match sec {
                            Some(s) => {
                                let k = 22.0 / s.diag() as f32;
                                let mut line: Vec<Pos2> = s.outline().iter().map(|q| c + vec2(q[0] as f32 * k, -(q[1] as f32) * k)).collect();
                                line.push(line[0]);
                                ui.painter().add(Shape::line(line, Stroke::new(1.5_f32, ink)));
                            }
                            None => {
                                ui.painter().text(c, Align2::CENTER_CENTER, icon::MAGIC_WAND, FontId::proportional(16.0), ink);
                            }
                        }
                        ui.painter().text(rect.left_center() + vec2(40.0, 0.0), Align2::LEFT_CENTER, name, FontId::proportional(13.5), ink);
                        if r.clicked() {
                            self.size = i;
                        }
                    }
                });
            });
        }

        ui.add_space(6.0);
        ui.horizontal(|ui| {
            let w = (ui.available_width() - 6.0) / 2.0;
            if ui.add_sized([w, 28.0], egui::Button::new(format!("{}  {}", icon::FILE_ARROW_DOWN, tr!("Importă", "Import")))).on_hover_text(tr!("Adaugă familii din Excel: salvează foaia ca CSV cu coloanele family;name;shape;a;b;c;d (mm). Exportă catalogul ca să vezi un exemplu.", "Add families from Excel: save the sheet as CSV with the columns family;name;shape;a;b;c;d (mm). Export the catalogue to see an example.")).clicked() {
                self.import();
            }
            if ui.add_sized([w, 28.0], egui::Button::new(format!("{}  {}", icon::FILE_ARROW_UP, tr!("Exportă", "Export")))).on_hover_text(tr!("Salvează tot catalogul ca CSV pentru Excel, ca model pentru familiile tale.", "Save the whole catalogue as CSV for Excel, as a model for your own families.")).clicked() {
                if let Some(path) = rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name("pointloom-catalog.csv").save_file() {
                    self.said = match std::fs::write(&path, catalog::to_csv(&Family::all())) {
                        Ok(()) => tr!(format!("Catalog salvat: {}", path.display()), format!("Catalogue saved: {}", path.display())),
                        Err(e) => e.to_string(),
                    };
                }
            }
        });

        // the families imported: each can be removed again
        let mine = catalog::customs();
        if !mine.is_empty() {
            let mut gone = None;
            ui.collapsing(tr!(format!("Cataloagele mele · {}", mine.len()), format!("My catalogues · {}", mine.len())), |ui| {
                for (name, n) in &mine {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("{name}  ·  {n} {}", tr!("mărimi", "sizes"))).size(12.5));
                        if ui.small_button(icon::TRASH).on_hover_text(tr!("Scoate familia din catalog", "Remove the family from the catalogue")).clicked() {
                            gone = Some(name.clone());
                        }
                    });
                }
            });
            if let Some(name) = gone {
                catalog::remove_custom(&name);
                let _ = catalog::save_custom();
                // the family picked may have been the one removed, or may have moved up the list
                self.choose(Family::Pipe);
                self.said = tr!(format!("Familia „{name}” scoasă din catalog."), format!("Family “{name}” removed from the catalogue.")).into();
            }
        }

        Self::step(ui, p, "2", tr!("Direcția elementului", "Element direction"));
        Self::choice(ui, p, &mut self.dir, &[(Dir::Auto, "Auto"), (Dir::X, "X"), (Dir::Y, "Y"), (Dir::Z, tr!("Z · vertical", "Z · vertical"))]);
        ui.label(RichText::new(tr!("Auto: direcția se citește din forma punctelor din jurul clicului.", "Auto: the direction is read from the shape of the points around the click.")).size(12.0).color(p.dim));
        ui.add_space(4.0);
        egui::Grid::new("fit settings").num_columns(2).spacing(vec2(8.0, 6.0)).show(ui, |ui| {
            ui.label(RichText::new(tr!("Toleranță", "Tolerance")).size(12.5).color(p.dim));
            ui.add(egui::Slider::new(&mut self.tol_mm, 2.0..=40.0).suffix(" mm").max_decimals(0));
            ui.end_row();
            ui.label(RichText::new(tr!("Gol maxim", "Largest gap")).size(12.5).color(p.dim));
            ui.add(egui::Slider::new(&mut self.gap_m, 0.1..=3.0).suffix(" m").max_decimals(1));
            ui.end_row();
        });

        Self::step(ui, p, "3", tr!("Clic pe element în 3D", "Click the element in 3D"));
        ui.label(RichText::new(tr!("Dă clic pe suprafața țevii sau a profilului. Rotești cu clic-tras, muți cu clic dreapta.", "Click on the surface of the pipe or section. Drag to rotate, right-drag to pan.")).size(12.0).color(p.dim));
        ui.label(RichText::new(tr!("Clic pe un element modelat îl selectează. Trage săgețile roșii de la capete ca să-l lungești sau scurtezi. Delete îl șterge, Ctrl+Z anulează.", "A click on a modelled element selects it. Drag the red arrows at its ends to lengthen or shorten it. Delete removes it, Ctrl+Z undoes.")).size(12.0).color(p.dim));
        ui.label(RichText::new(tr!("Mai multe elemente: ține Shift și trage o fereastră. Săgețile ↑ ↓ trec prin elemente, iar vederea merge după ele.", "Several elements: hold Shift and drag a window. The ↑ ↓ keys step through the elements, the view following.")).size(12.0).color(p.dim));
        ui.label(RichText::new(tr!("Cot sau teu: selectezi o țeavă, Ctrl+clic pe a doua, apoi „Racordează”.", "Elbow or tee: select one pipe, Ctrl+click the second, then “Join”.")).size(12.0).color(p.dim));
        if !self.said.is_empty() {
            ui.add_space(6.0);
            egui::Frame::none().fill(p.field).rounding(6.0).inner_margin(8.0).show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(RichText::new(&self.said).size(12.5).color(p.accent));
            });
        }
    }

    /// Reads a catalogue file chosen by the user and keeps a copy for the next start.
    fn import(&mut self) {
        let Some(path) = rfd::FileDialog::new().add_filter("CSV", &["csv", "txt"]).pick_file() else { return };
        let text = match std::fs::read(&path) {
            // Excel saves CSV in the Windows code page when not asked for UTF-8: keep what reads
            Ok(b) => String::from_utf8(b.clone()).unwrap_or_else(|_| b.iter().map(|&c| c as char).collect()),
            Err(e) => {
                self.said = e.to_string();
                return;
            }
        };
        self.said = match catalog::import(&text) {
            Ok(got) => {
                let _ = catalog::save_custom();
                let list: Vec<String> = got.iter().map(|(f, n)| format!("{f} ({n})")).collect();
                tr!(format!("Adăugat în catalog: {}", list.join(", ")), format!("Added to the catalogue: {}", list.join(", ")))
            }
            Err(e) => e,
        };
    }

    /// The right panel: the list of elements and the sheet of the selected one.
    pub fn ui_right(&mut self, ui: &mut egui::Ui, p: &Palette) {
        title(ui, &tr!(format!("Elemente · {}", self.members.len()), format!("Elements · {}", self.members.len())));
        if self.members.is_empty() {
            ui.label(RichText::new(tr!("Nimic modelat încă.", "Nothing modelled yet.")).size(12.0).color(p.dim));
            return;
        }
        let count = |g: u8| self.members.iter().filter(|m| fit::grade(m) == g).count();
        let (check, poor) = (count(1), count(2));
        ui.checkbox(&mut self.by_quality, tr!("Culori după calitate", "Colour by quality")).on_hover_text(tr!("Verde: stă bine pe puncte. Galben: de verificat. Roșu: slab susținut de scanare.", "Green: lies well on the points. Amber: check it. Red: the scan hardly supports it."));
        if check + poor > 0 && ui.button(tr!(format!("{}  De verificat: {}", icon::CROSSHAIR, check + poor), format!("{}  Next to check: {}", icon::CROSSHAIR, check + poor))).clicked() {
            self.next_to_check();
        }
        let mut drop = None;
        let mut clicked = None;
        egui::ScrollArea::vertical().id_salt("members").max_height(220.0).show(ui, |ui| {
            for (i, m) in self.members.iter().enumerate() {
                let on = self.selected == Some(i) || self.group.contains(&i);
                let (rect, r) = ui.allocate_exact_size(vec2(ui.available_width() - 8.0, 34.0), Sense::click());
                if on || r.hovered() {
                    ui.painter().rect_filled(rect, 4.0, if on { p.accent } else { p.field });
                }
                let ink = if on { p.on_accent } else { p.text };
                let rgb = match m.role {
                    Role::Pipe => PIPE,
                    Role::Wall => WALL,
                    Role::Slab => SLAB,
                    _ => STEEL,
                };
                ui.painter().circle_filled(rect.left_center() + vec2(10.0, 0.0), 4.5, Color32::from_rgb(rgb[0], rgb[1], rgb[2]));
                ui.painter().text(rect.left_top() + vec2(22.0, 3.0), Align2::LEFT_TOP, &m.item.name, bold(13.0), ink);
                ui.painter().text(rect.left_bottom() + vec2(22.0, -3.0), Align2::LEFT_BOTTOM, {
                    // a pipe's diameter is measured on the scan, so it can differ from its DN name
                    let dia = if m.role == Role::Pipe { format!("Ø{:.0} · ", m.item.sec.diag() * 1000.0) } else { String::new() };
                    format!("{dia}{:.1} m · ±{:.0} mm · {:.0}%", m.length, m.rms * 1000.0, m.covered * 100.0)
                }, FontId::proportional(11.5), if on { p.on_accent } else if m.role == Role::Pipe && m.covered < 0.25 { p.bad } else { p.dim });
                let bin = Rect::from_center_size(rect.right_center() - vec2(16.0, 0.0), vec2(24.0, 24.0));
                let b = ui.interact(bin, ui.id().with(("drop", i)), Sense::click()).on_hover_text(tr!("Șterge", "Delete"));
                ui.painter().text(bin.center(), Align2::CENTER_CENTER, icon::TRASH, FontId::proportional(15.0), if b.hovered() { p.bad } else { ink });
                if b.clicked() {
                    drop = Some(i);
                } else if r.clicked() {
                    clicked = Some(i);
                }
            }
        });
        if let Some(i) = drop {
            self.delete(i);
        }
        if let Some(i) = clicked {
            self.pick_element(i);
        }
        // review: what the scan shows least is where a batch is most likely wrong
        let weak = self.members.iter().filter(|m| !matches!(m.role, Role::Pipe | Role::Slab) && (m.covered * 100.0) < self.review as f64).count();
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new(tr!("Acoperire minimă", "Least coverage")).size(12.0).color(p.dim));
            ui.add(egui::Slider::new(&mut self.review, 0.0..=100.0).suffix(" %"));
        });
        if ui.add_enabled(weak > 0, egui::Button::new(tr!(format!("Șterge cele {weak} sub prag"), format!("Delete the {weak} below it")))).on_hover_text(tr!("Șterge grinzile, stâlpii și pereții pe care scanarea le arată pe mai puțin din contur decât pragul. Țevile rămân. Ctrl+Z anulează.", "Deletes the beams, columns and walls whose outline the scan shows less of than the threshold. Pipes stay. Ctrl+Z undoes it.")).clicked() {
            self.keep();
            let least = self.review as f64;
            self.members.retain(|m| matches!(m.role, Role::Pipe | Role::Slab) || m.covered * 100.0 >= least);
            (self.selected, self.second, self.inset) = (None, None, None);
            self.said = tr!(format!("{weak} elemente șterse. Ctrl+Z le aduce înapoi."), format!("{weak} elements deleted. Ctrl+Z brings them back.")).into();
        }
        if !self.fittings.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new(tr!(format!("Racorduri · {}", self.fittings.len()), format!("Fittings · {}", self.fittings.len()))).font(bold(13.5)));
            let mut gone = None;
            for (k, f) in self.fittings.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(match f {
                        Fitting::Elbow { item, angle, .. } => format!("{} {} · {:.0}°", tr!("Cot", "Elbow"), item.name, angle.to_degrees()),
                        Fitting::Tee { run, branch, .. } => format!("{} {} × {}", tr!("Teu", "Tee"), run.name, branch.name),
                    }).size(12.5));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button(icon::TRASH).on_hover_text(tr!("Șterge racordul", "Delete the fitting")).clicked() {
                            gone = Some(k);
                        }
                    });
                });
            }
            if let Some(k) = gone {
                self.keep();
                self.fittings.remove(k);
            }
        }
        if let (Some(i), Some(j)) = (self.selected, self.second) {
            ui.add_space(10.0);
            ui.separator();
            ui.label(RichText::new(tr!(format!("{} + {}", self.members[i].item.name, self.members[j].item.name), format!("{} + {}", self.members[i].item.name, self.members[j].item.name))).font(bold(14.0)));
            ui.label(RichText::new(tr!("Cot dacă se întâlnesc la capete, teu dacă una intră în mijlocul celeilalte. Țevile se taie sau se prelungesc până la racord.", "An elbow when they meet end to end, a tee when one runs into the middle of the other. The pipes are cut or stretched to the fitting.")).size(12.0).color(p.dim));
            let b = egui::Button::new(RichText::new(format!("{}  {}", icon::PLUGS_CONNECTED, tr!("Racordează", "Join"))).color(p.on_accent)).fill(p.accent);
            if ui.add_sized([ui.available_width(), 32.0], b).clicked() {
                self.join();
            }
            if ui.button(tr!("Renunță la a doua țeavă", "Drop the second pipe")).clicked() {
                self.second = None;
            }
            return;
        }
        let Some(m) = self.selected.and_then(|i| self.members.get_mut(i)) else { return };
        ui.add_space(10.0);
        gap(ui);
        title(ui, tr!("Element selectat", "Selected element"));
        let mut resized = None;
        egui::Grid::new("sheet").num_columns(2).spacing(vec2(10.0, 7.0)).show(ui, |ui| {
            let dim = |t: &str| RichText::new(t).size(12.5).color(p.dim);
            ui.label(dim(tr!("Tip", "Type")));
            ui.label(match m.role {
                Role::Pipe => tr!("Țeavă", "Pipe"),
                Role::Beam => tr!("Grindă", "Beam"),
                Role::Column => tr!("Stâlp", "Column"),
                Role::Wall => tr!("Perete", "Wall"),
                Role::Slab => tr!("Placă", "Slab"),
            });
            ui.end_row();
            ui.label(dim(tr!("Profil", "Section")));
            // another size of the same family, centred where the fitted one was
            let family = Family::ALL.into_iter().find(|f| f.items().iter().any(|i| i.name == m.item.name));
            match family {
                Some(f) => {
                    let mut pick = m.item.name.clone();
                    egui::ComboBox::from_id_salt("resize").width(120.0).selected_text(&pick).height(320.0).show_ui(ui, |ui| {
                        for it in f.items() {
                            ui.selectable_value(&mut pick, it.name.clone(), &it.name);
                        }
                    });
                    if pick != m.item.name {
                        if let Some(mut it) = f.items().into_iter().find(|i| i.name == pick) {
                            // a wall or slab keeps its own width; only the thickness comes from the catalogue
                            if let (Section::Rect { w, .. }, Section::Rect { h, .. }) = (m.item.sec, it.sec) {
                                it.sec = Section::Rect { w, h };
                            }
                            if m.role == Role::Pipe {
                                resized = Some(it);
                            } else {
                                m.item = it;
                            }
                        }
                    }
                }
                None => {
                    ui.label(&m.item.name);
                }
            }
            ui.end_row();
            // stretch either end along the axis
            let (mut start, mut end) = (0.0f64, 0.0f64);
            ui.label(dim(tr!("Lungime", "Length")));
            ui.label(RichText::new(format!("{:.3} m", m.length)).font(bold(13.0)));
            ui.end_row();
            ui.label(dim(tr!("Capăt început", "Start end")));
            ui.add(egui::DragValue::new(&mut start).speed(0.005).suffix(" m").max_decimals(3)).on_hover_text(tr!("Trage ca să lungești sau să scurtezi de la început", "Drag to lengthen or shorten at the start"));
            ui.end_row();
            ui.label(dim(tr!("Capăt sfârșit", "Far end")));
            ui.add(egui::DragValue::new(&mut end).speed(0.005).suffix(" m").max_decimals(3)).on_hover_text(tr!("Trage ca să lungești sau să scurtezi la capăt", "Drag to lengthen or shorten at the far end"));
            ui.end_row();
            if start != 0.0 && m.length + start > 0.01 {
                m.start = [0, 1, 2].map(|k| m.start[k] - m.axis[k] * start);
                m.length += start;
            }
            if end != 0.0 {
                m.length = (m.length + end).max(0.01);
            }
            ui.label(dim(tr!("Abatere RMS", "RMS deviation")));
            ui.label(format!("{:.1} mm", m.rms * 1000.0));
            ui.end_row();
            ui.label(dim(tr!("Contur văzut", "Outline seen")));
            ui.label(format!("{:.0} %", m.covered * 100.0));
            ui.end_row();
            ui.label(dim(tr!("Direcție", "Direction")));
            ui.label(format!("{:.2}, {:.2}, {:.2}", m.axis[0], m.axis[1], m.axis[2]));
            ui.end_row();
        });
        let pipe = m.role == Role::Pipe;
        if let Some(it) = resized {
            self.resize_pipes(it);
        }
        if let Some(i) = self.selected.filter(|_| pipe) {
            let run = fit::run_of(&self.members, &self.fittings, i).len();
            let b = egui::Button::new(tr!(format!("{}  Alege tot traseul ({run} țevi)", icon::PLUGS_CONNECTED), format!("{}  Pick the whole run ({run} pipes)", icon::PLUGS_CONNECTED)));
            if ui.add_enabled(run > 1, b).on_hover_text(tr!("Țevile legate prin coturi și teuri. Un profil ales apoi se aplică la toate.", "The pipes joined by elbows and tees. A size chosen then applies to all of them.")).clicked() {
                self.pick_run();
            }
        }
        if let Some(i) = self.selected.filter(|&i| i < self.members.len()) {
            ui.add_space(6.0);
            ui.label(RichText::new(tr!("Coordonatele capetelor (m)", "End coordinates (m)")).size(12.5).color(p.dim));
            let m = &self.members[i];
            let (o, a) = (self.origin, m.axis);
            let survey = |q: [f64; 3]| [q[0] + o[0], q[1] + o[1], q[2] + o[2]];
            let (s0, e0) = (survey(m.start), survey([0, 1, 2].map(|k| m.start[k] + a[k] * m.length)));
            let (mut s, mut e) = (s0, e0);
            let mut changed = false;
            for (name, v) in [(tr!("Început", "Start"), &mut s), (tr!("Sfârșit", "End"), &mut e)] {
                ui.label(RichText::new(name).size(12.0));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    let w = (ui.available_width() - 8.0) / 3.0 - 1.0;
                    for (k, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                        changed |= ui.add_sized([w, 22.0], egui::DragValue::new(&mut v[k]).speed(0.005).max_decimals(3).prefix(format!("{axis} "))).changed();
                    }
                });
            }
            if changed {
                if !self.editing {
                    self.keep();
                    self.editing = true;
                }
                self.set_ends(i, [0, 1, 2].map(|k| s[k] - o[k]), [0, 1, 2].map(|k| e[k] - o[k]));
            } else if !ui.ctx().is_using_pointer() {
                self.editing = false;
            }
            // split
            let len = self.members[i].length;
            if !(self.split_t > 0.01 && self.split_t < len - 0.01) {
                self.split_t = len / 2.0;
            }
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut self.split_t).speed(0.01).range(0.011..=(len - 0.011).max(0.012)).max_decimals(3).suffix(" m")).on_hover_text(tr!("Distanța de la început la locul tăieturii", "Distance from the start to the cut"));
                if ui.add_sized([ui.available_width(), 24.0], egui::Button::new(format!("{}  {}", icon::SCISSORS, tr!("Împarte aici", "Split here")))).on_hover_text(tr!("Taie elementul în două la distanța aleasă", "Cuts the element in two at the chosen distance")).clicked() {
                    self.split(i, self.split_t);
                    self.split_t = 0.0;
                }
            });
        }
        ui.add_space(8.0);
        let mut gone = false;
        ui.horizontal(|ui| {
            let w = (ui.available_width() - 6.0) / 2.0;
            if ui.add_sized([w, 30.0], egui::Button::new(RichText::new(format!("{}  {}", icon::TRASH, tr!("Șterge", "Delete"))).color(p.bad))).on_hover_text("Delete").clicked() {
                gone = true;
            }
            if ui.add_enabled(!self.undo.is_empty(), egui::Button::new(format!("{}  {}", icon::ARROW_COUNTER_CLOCKWISE, tr!("Anulează", "Undo"))).min_size(vec2(w, 30.0))).on_hover_text("Ctrl+Z").clicked() {
                self.back();
            }
        });
        if let (true, Some(i)) = (gone, self.selected) {
            self.delete(i);
        }
    }

    /// Puts the ends of element `i` at `s` and `e` (local coordinates): the axis follows, the section keeps its turn about it.
    fn set_ends(&mut self, i: usize, s: [f64; 3], e: [f64; 3]) {
        let (s, e) = (Vector3::from(s), Vector3::from(e));
        let len = (e - s).norm();
        if len < 0.01 {
            return;
        }
        let a = (e - s) / len;
        let m = &mut self.members[i];
        let x = Vector3::from(m.xdir);
        let mut x = x - a * x.dot(&a);
        if x.norm() < 1e-6 {
            x = a.cross(&if a.z.abs() < 0.9 { Vector3::z() } else { Vector3::x() });
        }
        let x = x.normalize();
        (m.start, m.axis, m.xdir, m.length) = ([s.x, s.y, s.z], [a.x, a.y, a.z], [x.x, x.y, x.z], len);
        self.inset = None;
    }

    /// Cuts element `i` in two at `t` metres from its start; the halves are separate elements that meet there.
    fn split(&mut self, i: usize, t: f64) {
        let Some(m) = self.members.get(i).filter(|m| t > 0.01 && t < m.length - 0.01) else { return };
        let mut second = m.clone();
        second.start = [0, 1, 2].map(|k| m.start[k] + m.axis[k] * t);
        second.length = m.length - t;
        self.keep();
        self.members[i].length = t;
        self.members.insert(i + 1, second);
        self.inset = None;
        self.said = tr!(format!("Împărțit la {t:.3} m: două elemente."), format!("Split at {t:.3} m: two elements.")).into();
    }

    /// Moves the element across its axis by `d` (metres in the frame), and turns it about its own centre line by `turn`.
    fn shift(&mut self, i: usize, d: [f64; 2], turn: f64) {
        let Some(f) = &self.inset else { return };
        let (u, v) = (f.u, f.v);
        let m = &mut self.members[i];
        let s = Vector3::from(m.start) + u * d[0] + v * d[1];
        let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
        let x = x * turn.cos() + a.cross(&x) * turn.sin();
        m.start = [s.x, s.y, s.z];
        m.xdir = [x.x, x.y, x.z];
    }

    /// Where the element's centre and section x axis lie in the inset frame.
    fn pose(&self, i: usize) -> Option<([f64; 2], f64)> {
        let f = self.inset.as_ref()?;
        let m = &self.members[i];
        let d = Vector3::from(m.start) - f.origin;
        let x = Vector3::from(m.xdir);
        Some(([d.dot(&f.u), d.dot(&f.v)], x.dot(&f.v).atan2(x.dot(&f.u))))
    }

    /// Lines the selected element up on the points of the inset from where it is now.
    fn snap(&mut self, i: usize) {
        let (Some((c, a)), Some(f)) = (self.pose(i), &self.inset) else { return };
        let pts: Vec<[f64; 2]> = f.pts.iter().map(|q| [q[0] as f64, q[1] as f64]).collect();
        let m = &self.members[i];
        match fit::refine(&m.item.sec, &pts, c, a, self.tol_mm as f64 / 1000.0) {
            Some(r) => {
                self.shift(i, [r.centre[0] - c[0], r.centre[1] - c[1]], r.angle - a);
                let m = &mut self.members[i];
                (m.rms, m.covered) = (r.rms, r.covered);
                self.said = m.describe();
            }
            None => self.said = tr!("Prea puține puncte lângă profil ca să-l aliniez.", "Too few points near the section to line it up.").into(),
        }
    }

    /// The section of the scan at the selected element, in a box in the corner of the 3D view, where the element can
    /// be moved, turned, resized and lined up: drag moves it, Shift+drag turns it, right-drag pans, the wheel zooms.
    pub fn ui_inset(&mut self, ui: &mut egui::Ui, view: Rect, p: &Palette, cloud: &Cloud) {
        ui.painter_at(view).extend(std::mem::take(&mut self.arrows));
        let Some(i) = self.selected.filter(|&i| i < self.members.len()) else { return };
        if self.inset.as_ref().map(|s| s.element) != Some(i) {
            let m = &self.members[i];
            let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
            let mid = Vector3::from(m.start) + a * (m.length / 2.0);
            let pl = Plane { origin: mid, u: x, v: a.cross(&x), n: a };
            let reach = (1.5 * m.item.sec.diag() + 0.6).min(4.0) as f32;
            let pts = self.slice(cloud, &pl, 0.025).into_iter().filter(|q| q[0].abs() < reach && q[1].abs() < reach).collect();
            let big = self.inset.as_ref().is_some_and(|f| f.big);
            self.inset = Some(Inset { element: i, origin: mid, u: x, v: a.cross(&x), pts, look: [0.0, 0.0], zoom: 1.0, big });
        }
        let Some((centre, _)) = self.pose(i) else { return };
        let f = self.inset.as_ref().unwrap();
        let side = if f.big { (view.height() - 120.0).min(640.0) } else { 340.0 };
        let frame = Rect::from_min_size(pos2(view.right() - 60.0 - side, view.top() + 14.0), vec2(side, side + 92.0));
        let area = Rect::from_min_size(frame.left_top() + vec2(8.0, 48.0), vec2(side - 16.0, side - 4.0));
        let k = area.width() / (1.6 * self.members[i].item.sec.diag().max(0.05)) as f32 * f.zoom;
        let look = f.look;
        let to = |q: [f64; 2]| area.center() + vec2((q[0] - look[0]) as f32 * k, -((q[1] - look[1]) as f32) * k);

        // the box and its input, on top of the 3D view so the view does not turn or zoom under it
        let id = ui.id().with("inset");
        let r = ui.interact(area, id, Sense::click_and_drag());
        ui.interact(frame, id.with("frame"), Sense::click());
        let shift = ui.input(|i| i.modifiers.shift);
        if r.drag_started_by(egui::PointerButton::Primary) {
            self.keep();
        }
        if r.dragged_by(egui::PointerButton::Primary) {
            let d = r.drag_delta();
            if shift {
                // turn about the centre by the angle the pointer sweeps around it
                if let Some(h) = r.hover_pos() {
                    let c = to(centre);
                    let (a0, a1) = ((h - d - c).angle(), (h - c).angle());
                    self.shift(i, [0.0, 0.0], -(a1 - a0) as f64);
                }
            } else {
                self.shift(i, [(d.x / k) as f64, -(d.y / k) as f64], 0.0);
            }
        }
        if r.drag_stopped_by(egui::PointerButton::Primary) {
            self.said = self.members[i].describe();
        }
        let f = self.inset.as_mut().unwrap();
        if r.dragged_by(egui::PointerButton::Secondary) || r.dragged_by(egui::PointerButton::Middle) {
            let d = r.drag_delta();
            f.look = [f.look[0] - (d.x / k) as f64, f.look[1] + (d.y / k) as f64];
        }
        if r.hovered() {
            let z = ui.input(|i| i.smooth_scroll_delta.y);
            if z != 0.0 {
                // zoom about the pointer
                if let Some(h) = r.hover_pos() {
                    let before = [look[0] + ((h.x - area.center().x) / k) as f64, look[1] - ((h.y - area.center().y) / k) as f64];
                    f.zoom = (f.zoom * (z * 0.003).exp()).clamp(0.2, 40.0);
                    let k1 = area.width() / (1.6 * self.members[i].item.sec.diag().max(0.05)) as f32 * f.zoom;
                    f.look = [before[0] - ((h.x - area.center().x) / k1) as f64, before[1] + ((h.y - area.center().y) / k1) as f64];
                }
            }
        }
        if r.double_clicked() {
            (f.look, f.zoom) = ([0.0, 0.0], 1.0);
        }

        // drawing
        let (centre, angle) = self.pose(i).unwrap();
        let f = self.inset.as_ref().unwrap();
        let (look, k) = (f.look, area.width() / (1.6 * self.members[i].item.sec.diag().max(0.05)) as f32 * f.zoom);
        let to = |q: [f64; 2]| area.center() + vec2((q[0] - look[0]) as f32 * k, -((q[1] - look[1]) as f32) * k);
        let m = &self.members[i];
        let paint = ui.painter_at(frame);
        paint.rect(frame, 8.0, p.panel.gamma_multiply(0.96), Stroke::new(1.0_f32, p.line));
        paint.text(frame.left_top() + vec2(12.0, 10.0), Align2::LEFT_TOP, tr!(format!("Secțiune · {}", m.item.name), format!("Section · {}", m.item.name)), bold(13.5), p.text);
        paint.text(frame.left_top() + vec2(12.0, 29.0), Align2::LEFT_TOP, {
            // a size that scored almost as well is worth a look: HEA, HEB and IPE differ by a few millimetres
            let close = m.alt.as_ref().filter(|(_, worse)| *worse < 0.5).map_or(String::new(), |(n, worse)| format!("  ·  {} {n} ({:+.0} %)", tr!("aproape:", "close:"), worse * 100.0));
            format!("±{:.1} mm  ·  {:.0} %{close}", m.rms * 1000.0, m.covered * 100.0)
        }, FontId::proportional(11.5), p.dim);
        let clip = ui.painter_at(area);
        clip.rect_filled(area, 4.0, Color32::from_black_alpha(70));
        let dot = (1.0 + 0.25 * f.zoom.sqrt()).min(2.5);
        for q in &f.pts {
            clip.circle_filled(to([q[0] as f64, q[1] as f64]), dot, Color32::from_rgb(120, 205, 170));
        }
        let (sn, cs) = angle.sin_cos();
        let mut line: Vec<Pos2> = m.item.sec.outline().iter().map(|q| to([centre[0] + cs * q[0] - sn * q[1], centre[1] + sn * q[0] + cs * q[1]])).collect();
        line.push(line[0]);
        let held = r.dragged_by(egui::PointerButton::Primary);
        let col = if held { Color32::from_rgb(255, 225, 120) } else { Color32::from_rgb(PICKED[0], PICKED[1], PICKED[2]) };
        clip.add(Shape::line(line, Stroke::new(2.0_f32, col)));
        let c = to(centre);
        clip.line_segment([c - vec2(7.0, 0.0), c + vec2(7.0, 0.0)], Stroke::new(1.0_f32, col));
        clip.line_segment([c - vec2(0.0, 7.0), c + vec2(0.0, 7.0)], Stroke::new(1.0_f32, col));
        let len = super::render::nice(70.0 / k);
        let (x0, y) = (area.left() + 8.0, area.bottom() - 8.0);
        clip.line_segment([pos2(x0, y), pos2(x0 + len * k, y)], Stroke::new(1.5_f32, p.text));
        let txt = if len >= 1.0 { format!("{len:.0} m") } else if len >= 0.01 { format!("{:.0} cm", len * 100.0) } else { format!("{:.0} mm", len * 1000.0) };
        clip.text(pos2(x0 + len * k / 2.0, y - 4.0), Align2::CENTER_BOTTOM, txt, FontId::proportional(11.0), p.text);
        if r.hovered() && !held {
            clip.text(area.right_top() + vec2(-6.0, 6.0), Align2::RIGHT_TOP, tr!("trage: mută · Shift: rotește · dreapta: pan · rotiță: zoom", "drag: move · Shift: turn · right: pan · wheel: zoom"), FontId::proportional(10.5), p.dim);
        }

        // the tools under the section
        let bar = Rect::from_min_size(pos2(frame.left() + 8.0, area.bottom() + 8.0), vec2(side - 16.0, 30.0));
        let mut act = None;
        ui.allocate_new_ui(egui::UiBuilder::new().max_rect(bar), |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let tools = [
                    (icon::MAGNET, tr!("Aliniază pe puncte", "Line up on the points"), 0),
                    (icon::MINUS, tr!("Mărimea mai mică", "Smaller size"), 1),
                    (icon::PLUS, tr!("Mărimea mai mare", "Larger size"), 2),
                    (icon::ARROW_CLOCKWISE, tr!("Rotește 90°", "Turn 90°"), 3),
                    (icon::FLIP_HORIZONTAL, tr!("Oglindește", "Mirror"), 4),
                    (icon::CORNERS_OUT, tr!("Mărește / micșorează fereastra", "Larger / smaller box"), 5),
                ];
                for (glyph, tip, k) in tools {
                    let b = if k == 0 { egui::Button::new(RichText::new(format!("{glyph} {}", tr!("Aliniază", "Snap"))).color(p.on_accent)).fill(p.accent) } else { egui::Button::new(RichText::new(glyph).size(15.0)) };
                    if ui.add(b.min_size(vec2(30.0, 28.0))).on_hover_text(tip).clicked() {
                        act = Some(k);
                    }
                }
            });
        });
        match act {
            Some(0) => {
                self.keep();
                self.snap(i);
            }
            Some(k @ (1 | 2)) => {
                let m = &self.members[i];
                let fam = Family::all().into_iter().find(|f| f.items().iter().any(|it| it.name == m.item.name));
                if let Some(items) = fam.map(|f| f.items()) {
                    let at = items.iter().position(|it| it.name == m.item.name).unwrap();
                    let next = if k == 1 { at.checked_sub(1) } else { Some(at + 1).filter(|&n| n < items.len()) };
                    if let Some(n) = next {
                        self.keep();
                        let mut it = items[n].clone();
                        if let (Section::Rect { w, .. }, Section::Rect { h, .. }) = (self.members[i].item.sec, it.sec) {
                            it.sec = Section::Rect { w, h };
                        }
                        self.members[i].item = it;
                        self.said = self.members[i].describe();
                    }
                }
            }
            Some(3) => {
                self.keep();
                self.shift(i, [0.0, 0.0], -std::f64::consts::FRAC_PI_2);
            }
            Some(4) => {
                // mirror: run the element the other way and turn its x axis over, the outline flips left to right
                self.keep();
                let m = &mut self.members[i];
                m.start = [0, 1, 2].map(|j| m.start[j] + m.axis[j] * m.length);
                m.axis = m.axis.map(|c| -c);
                m.xdir = m.xdir.map(|c| -c);
                // the inset frame looks down the old axis: keep it, the outline now shows mirrored in it
            }
            Some(5) => {
                let f = self.inset.as_mut().unwrap();
                f.big = !f.big;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_drawing_gets_each_kind_on_its_layer() {
        let pipe = Member { role: Role::Pipe, item: Family::Pipe.items().remove(3), start: [0.0; 3], axis: [1.0, 0.0, 0.0], xdir: [0.0, 0.0, 1.0], length: 2.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let wall = Member { role: Role::Wall, item: crate::processing::catalog::Item { name: "W".into(), sec: Section::Rect { w: 4.0, h: 0.2 } }, axis: [0.0, 0.0, 1.0], xdir: [1.0, 0.0, 0.0], length: 3.0, ..pipe.clone() };
        let m = Modeller { members: vec![pipe, wall], ..Default::default() };
        let t = m.triangles();
        let on = |l: &str| t.iter().filter(|x| x.0 == l).count();
        assert!(on("MODEL_PIPES") > 0 && on("MODEL_WALLS") == 12 && on("MODEL_STEEL") == 0, "{} {}", on("MODEL_PIPES"), on("MODEL_WALLS"));
        let path = std::env::temp_dir().join(format!("pointloom_{}.dxf", std::process::id()));
        crate::processing::dxf::write(&[], &t, [100.0, 0.0, 0.0], &path).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(text.matches("3DFACE\n8\nMODEL_WALLS").count(), 12);
    }

    #[test]
    fn the_same_element_made_twice_stays_once() {
        let pipe = |x: f64, covered: f64| Member { role: Role::Pipe, item: Family::Pipe.items().remove(3), start: [x, 0.0, 0.0], axis: [0.0, 1.0, 0.0], xdir: [1.0, 0.0, 0.0], length: 2.0, rms: 0.0, covered, outline: Vec::new(), alt: None };
        let sec = Section::Rect { w: 4.0, h: 0.2 };
        let item = crate::processing::catalog::Item { name: "Slab".into(), sec };
        let slab = |x: f64, outline: Vec<Vec<[f64; 2]>>| Member { role: Role::Slab, item: item.clone(), start: [x, 2.0, -0.1], axis: [1.0, 0.0, 0.0], xdir: [0.0, -1.0, 0.0], length: 5.0, rms: 0.0, covered: 1.0, outline, alt: None };
        let l = vec![vec![[0.0, -2.0], [5.0, -2.0], [5.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]];
        // a pipe found twice (the second a bit off to the side), a slab found twice, and a slab in the notch of an L
        let mut md = Modeller { members: vec![pipe(0.0, 0.7), pipe(0.01, 0.9), pipe(3.0, 1.0), slab(0.0, l.clone()), slab(0.0, l), slab(3.0, Vec::new())], ..Default::default() };
        let before = md.members.len();
        assert_eq!(md.clean(), 2);
        assert_eq!(md.members.len(), before - 2);
        // the better covered pipe stayed
        assert!(md.members.iter().any(|m| m.role == Role::Pipe && (m.covered - 0.9).abs() < 1e-9) && !md.members.iter().any(|m| (m.covered - 0.7).abs() < 1e-9));
        // asked again, nothing more goes; and batch results that repeat what is there are left out
        assert_eq!(md.clean(), 0);
        let n = md.members.len();
        md.adopt_members(vec![pipe(0.0, 0.5)]);
        assert_eq!(md.members.len(), n);
    }

    #[test]
    fn a_run_is_picked_and_resized_together() {
        let pipe = |start: [f64; 3], axis: [f64; 3]| Member { role: Role::Pipe, item: Family::Pipe.items().remove(3), start, axis, xdir: [0.0, 0.0, 1.0], length: 2.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        // two pipes meeting at a corner, and one far off
        let mut members = vec![pipe([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]), pipe([2.0, 0.0, 0.0], [0.0, 1.0, 0.0]), pipe([20.0, 0.0, 0.0], [1.0, 0.0, 0.0])];
        let fittings = fit::auto_connect(&mut members, &[], &|_| true);
        assert_eq!(fittings.len(), 1);
        let mut md = Modeller { members, fittings, selected: Some(0), ..Default::default() };
        md.pick_run();
        assert_eq!(md.group, vec![1]);
        let big = Family::Pipe.items().remove(8);
        md.resize_pipes(big.clone());
        assert!(md.members[..2].iter().all(|m| m.item.name == big.name) && md.members[2].item.name != big.name);
        assert!(matches!(&md.fittings[0], Fitting::Elbow { item, .. } if item.name == big.name));
    }

    #[test]
    fn a_window_picks_elements_and_the_list_moves_the_view() {
        let pipe = |x: f64| Member { role: Role::Pipe, item: Family::Pipe.items().remove(3), start: [x, 0.0, 0.0], axis: [0.0, 1.0, 0.0], xdir: [1.0, 0.0, 0.0], length: 1.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let mut md = Modeller { members: vec![pipe(0.0), pipe(5.0), pipe(10.0)], ..Default::default() };
        // the screen shows x, y in tens of pixels
        let proj = |p: [f64; 3]| Some(pos2(p[0] as f32 * 10.0, p[1] as f32 * 10.0));
        let n = md.select_window(Rect::from_min_max(pos2(-5.0, -5.0), pos2(60.0, 20.0)), &proj);
        assert_eq!(n, 2);
        md.delete_picked();
        assert_eq!(md.members.len(), 1);
        assert!((md.members[0].start[0] - 10.0).abs() < 1e-9);
        md.back();
        assert_eq!(md.members.len(), 3);
        // the arrow keys step to the next one and ask the view to look at it
        md.pick_element(0);
        md.step_through(true);
        assert_eq!(md.selected, Some(1));
        let (lo, hi) = md.take_focus().unwrap();
        assert!(lo[0] < 5.0 && hi[0] > 5.0 && md.take_focus().is_none());
    }

    #[test]
    fn an_l_shaped_slab_is_drawn_as_its_outline() {
        let sec = Section::Rect { w: 4.0, h: 0.2 };
        let m = Member { role: Role::Slab, item: crate::processing::catalog::Item { name: "Slab".into(), sec }, start: [0.0, 2.0, -0.1], axis: [1.0, 0.0, 0.0], xdir: [0.0, -1.0, 0.0], length: 5.0, rms: 0.0, covered: 1.0, outline: vec![vec![[0.0, -2.0], [5.0, -2.0], [5.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]], vec![[0.5, 1.0], [0.5, 1.5], [1.0, 1.5], [1.0, 1.0]]] , alt: None };
        let md = Modeller { members: vec![m], ..Default::default() };
        // the solid's volume (signed tetrahedra to the origin) is the L's 14 m2 less a 0.25 m2 hole, times 0.2 m
        let v: f64 = md.solids().chunks(3).map(|t| {
            let p = |k: usize| Vector3::new(t[k].pos[0] as f64, t[k].pos[1] as f64, t[k].pos[2] as f64);
            p(0).dot(&p(1).cross(&p(2))) / 6.0
        }).sum();
        assert!((v.abs() - 13.75 * 0.2).abs() < 1e-3, "{v}");
    }

    #[test]
    fn ends_can_be_moved_and_an_element_split() {
        let hea = Family::Hea.items().into_iter().find(|i| i.name == "HEA 140").unwrap();
        let m = Member { role: Role::Beam, item: hea, start: [0.0, 0.0, 3.0], axis: [1.0, 0.0, 0.0], xdir: [0.0, 0.0, 1.0], length: 4.0, rms: 0.0, covered: 1.0, outline: Vec::new(), alt: None };
        let mut md = Modeller { members: vec![m], ..Default::default() };
        // the far end moves up: the beam tilts, its section stays square to the new axis
        md.set_ends(0, [0.0, 0.0, 3.0], [3.0, 0.0, 7.0]);
        let m = &md.members[0];
        assert!((m.length - 5.0).abs() < 1e-12 && (m.axis[0] - 0.6).abs() < 1e-12 && (m.axis[2] - 0.8).abs() < 1e-12);
        assert!((0..3).map(|k| m.axis[k] * m.xdir[k]).sum::<f64>().abs() < 1e-12);
        // a cut in two: lengths add up, the halves meet, one undo brings it back
        md.split(0, 2.0);
        assert_eq!(md.members.len(), 2);
        let (a, b) = (&md.members[0], &md.members[1]);
        assert!((a.length + b.length - 5.0).abs() < 1e-12);
        assert!((0..3).all(|k| (a.start[k] + a.axis[k] * a.length - b.start[k]).abs() < 1e-12));
        md.back();
        assert_eq!(md.members.len(), 1);
        // outside the element nothing is cut
        md.split(0, 5.0);
        assert_eq!(md.members.len(), 1);
    }

    #[test]
    fn an_i_section_is_filled_without_overlaps() {
        let it = Family::Heb.items().remove(5);
        let o = it.sec.outline();
        let area = |t: &[usize; 3]| {
            let (a, b, c) = (o[t[0]], o[t[1]], o[t[2]]);
            ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2.0
        };
        let Section::I { h, b, tw, tf } = it.sec else { panic!() };
        let tris = fill(&o);
        assert_eq!(tris.len(), o.len() - 2);
        assert!(tris.iter().all(|t| area(t) > 0.0));
        let total: f64 = tris.iter().map(area).sum();
        assert!((total - (2.0 * b * tf + (h - 2.0 * tf) * tw)).abs() < 1e-9, "{total}");
    }
}

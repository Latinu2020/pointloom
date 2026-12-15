//! The contour window: a plan section, a façade section, or the contour lines of the terrain, over the scan's points.
use super::render::{nice, turbo};
use super::theme::{bold, Palette};
use crate::processing::contour::{self, Output, Plane, Request};
use crate::processing::dxf::Poly;
use crate::processing::catalog::{nearest_pipe, Family, Item, Section};
use crate::processing::fit::{self, Member, Role};
use crate::processing::Cloud;
use eframe::egui::{self, pos2, vec2, Align2, Color32, ColorImage, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, TextureHandle, TextureOptions};
use egui_phosphor::regular as icon;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Plan,
    Facade,
    Terrain,
}

/// The scan seen from above, to place a façade cut on.
struct Overview {
    tex: TextureHandle,
    lo: [f32; 2],
    hi: [f32; 2],
}

/// Drawing at most this many points of the slice.
const MAX_DRAWN: usize = 300_000;

pub struct PlanView {
    pub mode: Mode,
    cloud_id: usize,
    z: f64,
    thick_cm: f32,
    cell_cm: f32,
    angle: f64,
    offset: f64,
    t_cell: f32,
    interval: f64,
    index_every: u32,
    live: Vec<[f32; 2]>,
    live_key: [u64; 7],
    out: Option<Output>,
    out_mode: Mode,
    out_key: [u64; 7],
    asked_key: [u64; 7],
    overview: Option<Overview>,
    terrain_tex: Option<TextureHandle>,
    terrain_dirty: bool,
    /// façade: the section (true) or where the cut goes (false)
    show_section: bool,
    centre: [f32; 2],
    scale: f32,
    fit: bool,
    show_points: bool,
    show_lines: bool,
    measure: bool,
    taken: Vec<[f32; 2]>,
    /// modelling: a click on the cut places the chosen catalogue section there
    /// the Modelling tab: the same view, with the catalogue in front and no contour tools
    pub modelling: bool,
    place: bool,
    family: Family,
    /// the size within the family, or none for the one that fits best
    size: Option<usize>,
    tol_mm: f32,
    gap_m: f32,
    pub members: Vec<Member>,
    selected: Option<usize>,
    said: String,
}

impl Default for PlanView {
    fn default() -> Self {
        PlanView {
            mode: Mode::Plan,
            cloud_id: 0,
            z: 0.0,
            thick_cm: 5.0,
            cell_cm: 3.0,
            angle: 90.0,
            offset: 0.0,
            t_cell: 0.5,
            interval: 1.0,
            index_every: 5,
            live: Vec::new(),
            live_key: [0; 7],
            out: None,
            out_mode: Mode::Plan,
            out_key: [1; 7],
            asked_key: [0; 7],
            overview: None,
            terrain_tex: None,
            terrain_dirty: false,
            modelling: false,
            place: false,
            family: Family::Pipe,
            size: None,
            tol_mm: 10.0,
            gap_m: 0.5,
            members: Vec::new(),
            selected: None,
            said: String::new(),
            show_section: false,
            centre: [0.0; 2],
            scale: 20.0,
            fit: true,
            show_points: true,
            show_lines: true,
            measure: false,
            taken: Vec::new(),
        }
    }
}

fn id_of(c: &Arc<Cloud>) -> usize {
    Arc::as_ptr(c) as usize
}

impl PlanView {
    /// New scan: the values that make sense for it.
    fn reset(&mut self, c: &Arc<Cloud>) {
        *self = PlanView { mode: self.mode, modelling: self.modelling, cloud_id: id_of(c), ..Default::default() };
        let (lo, hi) = (c.core[0], c.core[1]);
        self.z = (lo[2] as f64 + c.origin[2] + 1.2).min((hi[2] as f64 + lo[2] as f64) / 2.0 + c.origin[2]);
        let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1.0);
        self.t_cell = nice(extent / 300.0).clamp(0.1, 2.0);
        self.interval = nice((hi[2] - lo[2]) / 25.0).max(0.1) as f64;
    }

    fn key(&self) -> [u64; 7] {
        // millimetres, so the rounding a slider does to its value is not a change
        let q = |v: f64| (v * 1000.0).round() as i64 as u64;
        [self.mode as u64, q(self.z), q(self.thick_cm as f64), q(self.angle), q(self.offset), q(self.cell_cm as f64), self.cloud_id as u64]
    }

    /// The cut as the cloud's local axes.
    fn plane(&self, c: &Cloud) -> Plane {
        match self.mode {
            Mode::Facade => {
                let n = Plane::facade(self.angle, 0.0).n;
                let centre = n.x * (c.core[0][0] + c.core[1][0]) as f64 / 2.0 + n.y * (c.core[0][1] + c.core[1][1]) as f64 / 2.0;
                Plane::facade(self.angle, centre + self.offset)
            }
            _ => Plane::plan(self.z - c.origin[2]),
        }
    }

    pub fn request(&mut self, c: &Cloud) -> Request {
        self.asked_key = self.key();
        let (half, cell) = (self.thick_cm as f64 / 200.0, self.cell_cm / 100.0);
        match self.mode {
            Mode::Plan => Request::Plan { z: self.z - c.origin[2], half, cell },
            Mode::Facade => {
                let d = {
                    let p = self.plane(c);
                    p.origin.dot(&p.n)
                };
                self.show_section = true;
                Request::Facade { angle: self.angle, d, half, cell }
            }
            Mode::Terrain => Request::Terrain { cell: self.t_cell, interval: self.interval, index_every: self.index_every },
        }
    }

    pub fn set_output(&mut self, out: Output) {
        self.out_mode = self.mode;
        self.out_key = self.asked_key;
        self.terrain_dirty = out.terrain.is_some();
        self.out = Some(out);
        self.fit = true;
    }

    /// Tests: sets the cut from a text like "plan,1.2,5" (absolute height, thickness cm), "facade,angle,offset,thickness" or "terrain,cell,interval".
    pub fn preset(&mut self, c: &Arc<Cloud>, spec: &str) {
        if self.cloud_id != id_of(c) {
            self.reset(c);
        }
        let v: Vec<&str> = spec.split(',').collect();
        let num = |i: usize| v.get(i).and_then(|s| s.parse::<f64>().ok());
        match v[0] {
            "plan" => {
                self.mode = Mode::Plan;
                self.z = num(1).unwrap_or(self.z);
                self.thick_cm = num(2).map_or(self.thick_cm, |t| t as f32);
            }
            "facade" => {
                self.mode = Mode::Facade;
                self.angle = num(1).unwrap_or(self.angle);
                self.offset = num(2).unwrap_or(self.offset);
                self.thick_cm = num(3).map_or(self.thick_cm, |t| t as f32);
            }
            "terrain" => {
                self.mode = Mode::Terrain;
                self.t_cell = num(1).map_or(self.t_cell, |t| t as f32);
                self.interval = num(2).unwrap_or(self.interval);
            }
            _ => {}
        }
        self.fit = true;
    }

    pub fn has_output(&self) -> bool {
        self.out.as_ref().is_some_and(|o| !o.lines.is_empty())
    }

    /// The lines of the last extraction, in world coordinates, for the DXF.
    pub fn polys(&self, origin: [f64; 3]) -> Vec<Poly> {
        let Some(o) = &self.out else { return Vec::new() };
        o.lines
            .iter()
            .map(|l| {
                let (layer, pts) = match (&o.plane, self.out_mode) {
                    (Some(pl), mode) => {
                        let pts = l.pts.iter().map(|&p| pl.to_local(p)).map(|v| [v.x + origin[0], v.y + origin[1], v.z + origin[2]]).collect();
                        (if mode == Mode::Plan { "CONTOUR_PLAN" } else { "CONTOUR_FACADE" }, pts)
                    }
                    _ => (if l.index { "CONTOURS_INDEX" } else { "CONTOURS" }, l.pts.iter().map(|p| [p[0] as f64 + origin[0], p[1] as f64 + origin[1], l.level as f64]).collect()),
                };
                Poly { layer, pts, closed: l.closed }
            })
            .collect()
    }

    fn stale(&self) -> bool {
        self.out.is_some() && (self.out_key != self.key() || self.out_mode != self.mode)
    }

    // ------------------------------------------------------------ side panels
    /// The controls of the left panel. True when the cut or the data changed.
    pub fn ui_left(&mut self, ui: &mut egui::Ui, p: &Palette, cloud: &Arc<Cloud>) {
        if self.cloud_id != id_of(cloud) {
            self.reset(cloud);
        }
        if self.modelling {
            return self.ui_model_left(ui, p, cloud);
        }
        self.place = false;
        ui.label(RichText::new(tr!("Contururi", "Contours")).font(bold(14.5)));
        ui.label(RichText::new(tr!("Alegi tipul și locul tăieturii, apoi extragi conturul.", "Choose the kind and place of the cut, then extract the contour.")).size(12.0).color(p.dim));
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            let w = (ui.available_width() - 8.0) / 3.0;
            for (m, name) in [(Mode::Plan, "Plan"), (Mode::Facade, tr!("Fațadă", "Façade")), (Mode::Terrain, tr!("Teren", "Terrain"))] {
                let on = self.mode == m;
                let b = egui::Button::new(RichText::new(name).color(if on { p.on_accent } else { p.text })).fill(if on { p.accent } else { p.field });
                if ui.add_sized([w, 30.0], b).clicked() && !on {
                    self.mode = m;
                    self.fit = true;
                }
            }
        });
        self.ui_cut(ui, p, cloud);
        if self.mode != Mode::Terrain {
            ui.label(RichText::new(tr!("Grosimea feliei", "Slice thickness")).size(12.5).color(p.dim));
            ui.add(egui::Slider::new(&mut self.thick_cm, 1.0..=20.0).suffix(" cm").max_decimals(0));
            ui.label(RichText::new(tr!("Celula conturului", "Contour cell")).size(12.5).color(p.dim));
            ui.add(egui::Slider::new(&mut self.cell_cm, 1.0..=10.0).suffix(" cm").max_decimals(0));
            self.refresh_live(cloud);
            let shown = self.live.len();
            ui.label(RichText::new(tr!(format!("{} puncte în felie", super::app::thousands(shown as u64)), format!("{} points in the slice", super::app::thousands(shown as u64)))).color(if shown == 0 { p.bad } else { p.dim }));
            if cloud.points.len() as u64 > 0 && (cloud.points.len() as u64) < cloud.total {
                ui.label(RichText::new(tr!("Scanarea e rărită la citire; felia are mai puține puncte decât în fișier.", "The scan is thinned when read; the slice has fewer points than the file.")).size(12.0).color(p.dim));
            }
        }
    }

    /// The place of the cut: its height (plan), or its direction and position (section).
    fn ui_cut(&mut self, ui: &mut egui::Ui, p: &Palette, cloud: &Arc<Cloud>) {
        let (lo, hi) = (cloud.core[0], cloud.core[1]);
        let z0 = cloud.origin[2];
        match self.mode {
            Mode::Plan => {
                ui.label(RichText::new(tr!("Înălțimea tăieturii", "Cut height")).size(12.5).color(p.dim));
                ui.spacing_mut().slider_width = (ui.available_width() - 86.0).max(60.0);
                ui.add(egui::Slider::new(&mut self.z, lo[2] as f64 + z0..=hi[2] as f64 + z0).suffix(" m").max_decimals(2));
                ui.label(RichText::new(tr!("Felia: de la ea în sus și în jos cu jumătate din grosime. Conturul urmărește fața scanată a peretelui, nu axa lui.", "The slice reaches half its thickness above and below the cut. The contour follows the scanned face of the wall, not its centre line.")).size(12.0).color(p.dim));
            }
            Mode::Facade => {
                ui.label(RichText::new(tr!("Direcția planului", "Plane direction")).size(12.5).color(p.dim));
                ui.horizontal(|ui| {
                    if ui.button(tr!("Paralel cu X", "Parallel to X")).clicked() {
                        self.angle = 90.0;
                    }
                    if ui.button(tr!("Paralel cu Y", "Parallel to Y")).clicked() {
                        self.angle = 0.0;
                    }
                });
                ui.spacing_mut().slider_width = (ui.available_width() - 86.0).max(60.0);
                ui.add(egui::Slider::new(&mut self.angle, 0.0..=180.0).suffix(" °").max_decimals(0));
                let n = Plane::facade(self.angle, 0.0).n;
                let half = ((hi[0] - lo[0]) as f64 * n.x.abs() + (hi[1] - lo[1]) as f64 * n.y.abs()) / 2.0;
                ui.label(RichText::new(tr!("Poziția planului", "Plane position")).size(12.5).color(p.dim));
                ui.add(egui::Slider::new(&mut self.offset, -half..=half).suffix(" m").max_decimals(2));
                ui.horizontal(|ui| {
                    if self.modelling {
                        return;
                    }
                    for (on, name) in [(false, tr!("Poziția tăieturii", "Cut position")), (true, tr!("Secțiunea", "Section"))] {
                        let b = egui::Button::new(RichText::new(name).color(if self.show_section == on { p.on_accent } else { p.text })).fill(if self.show_section == on { p.accent } else { p.field });
                        if ui.add(b).clicked() {
                            self.show_section = on;
                            self.fit = true;
                        }
                    }
                });
                ui.label(RichText::new(tr!("Secțiunea taie clădirea pe plan vertical. Silueta fațadei (elevația) nu e în această versiune.", "The section cuts the building on a vertical plane. The façade silhouette (elevation) is not in this version.")).size(12.0).color(p.dim));
            }
            Mode::Terrain => {
                ui.spacing_mut().slider_width = (ui.available_width() - 86.0).max(60.0);
                ui.label(RichText::new(tr!("Celula hărții de înălțimi", "Height-map cell")).size(12.5).color(p.dim));
                ui.add(egui::Slider::new(&mut self.t_cell, 0.05..=5.0).logarithmic(true).suffix(" m").max_decimals(2));
                ui.label(RichText::new(tr!("Echidistanța curbelor", "Contour interval")).size(12.5).color(p.dim));
                ui.add(egui::Slider::new(&mut self.interval, 0.05..=10.0).logarithmic(true).suffix(" m").max_decimals(2));
                ui.label(RichText::new(tr!("Curbă principală din", "Index contour every")).size(12.5).color(p.dim));
                ui.add(egui::Slider::new(&mut self.index_every, 0..=10).suffix(tr!(" în", " every")).max_decimals(0));
                let area = ((hi[0] - lo[0]) * (hi[1] - lo[1])).max(1.0);
                let data = (area / cloud.points.len().max(1) as f32).sqrt();
                if self.t_cell < data * 1.5 {
                    ui.label(RichText::new(tr!(format!("Celula e mai fină decât scanarea (puncte la ~{:.0} cm): vor fi goluri.", data * 100.0), format!("The cell is finer than the scan (points at ~{:.0} cm): there will be gaps.", data * 100.0))).size(12.0).color(p.bad));
                }
                ui.label(RichText::new(tr!("Terenul e partea de jos a scanării; acoperișurile și coroanele copacilor se taie. Nu se trasează peste celule fără puncte.", "The terrain is the bottom of the scan; roofs and tree crowns are cut away. Nothing is traced over cells without points.")).size(12.0).color(p.dim));
            }
        }
    }

    /// A numbered heading of the Modelling tab.
    fn step(ui: &mut egui::Ui, p: &Palette, n: &str, text: &str) {
        ui.add_space(10.0);
        ui.label(RichText::new(format!("{n}.  {text}")).font(bold(14.5)).color(p.accent));
    }

    /// The Modelling tab, top to bottom: the view, the catalogue, the click.
    fn ui_model_left(&mut self, ui: &mut egui::Ui, p: &Palette, cloud: &Arc<Cloud>) {
        self.place = true;
        self.measure = false;
        if self.mode == Mode::Terrain {
            self.mode = Mode::Plan;
        }
        if self.mode == Mode::Facade {
            self.show_section = true;
        }
        ui.label(RichText::new(tr!("Modelare", "Modelling")).font(bold(14.5)));
        ui.label(RichText::new(tr!("Pui în model țevi, grinzi, stâlpi și pereți din catalog, aliniați pe norul de puncte.", "Put pipes, beams, columns and walls from the catalogue into the model, lined up on the point cloud.")).size(12.0).color(p.dim));

        Self::step(ui, p, "1", tr!("Alege vederea", "Pick the view"));
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            let w = (ui.available_width() - 4.0) / 2.0;
            for (m, name) in [(Mode::Plan, tr!("Plan", "Plan")), (Mode::Facade, tr!("Secțiune", "Section"))] {
                let on = self.mode == m;
                let b = egui::Button::new(RichText::new(name).color(if on { p.on_accent } else { p.text })).fill(if on { p.accent } else { p.field });
                if ui.add_sized([w, 30.0], b).clicked() && !on {
                    self.mode = m;
                    self.fit = true;
                }
            }
        });
        let help = match self.mode {
            Mode::Plan => tr!("Din plan modelezi stâlpi, țevi verticale și pereți. Taie la înălțimea la care se vede secțiunea lor.", "From the plan you model columns, vertical pipes and walls. Cut at a height where their section shows."),
            _ => tr!("Din secțiune modelezi grinzi și țevi orizontale. Taie perpendicular pe ele.", "From the section you model beams and horizontal pipes. Cut across them."),
        };
        ui.label(RichText::new(help).size(12.0).color(p.dim));
        self.ui_cut(ui, p, cloud);
        ui.label(RichText::new(tr!("Grosimea feliei", "Slice thickness")).size(12.5).color(p.dim));
        ui.add(egui::Slider::new(&mut self.thick_cm, 1.0..=20.0).suffix(" cm").max_decimals(0));
        self.refresh_live(cloud);
        let shown = self.live.len();
        ui.label(RichText::new(tr!(format!("{} puncte în felie", super::app::thousands(shown as u64)), format!("{} points in the slice", super::app::thousands(shown as u64)))).color(if shown == 0 { p.bad } else { p.dim }));

        Self::step(ui, p, "2", tr!("Alege din catalog", "Pick from the catalogue"));
        let families: Vec<Family> = [Family::Pipe].into_iter().chain(Family::STEEL).chain((self.mode == Mode::Plan).then_some(Family::Wall)).collect();
        if !families.contains(&self.family) {
            self.family = Family::Pipe;
        }
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(4.0, 4.0);
            for f in families {
                let on = self.family == f;
                let b = egui::Button::new(RichText::new(f.name()).color(if on { p.on_accent } else { p.text })).fill(if on { p.accent } else { p.field });
                if ui.add(b).clicked() && !on {
                    self.family = f;
                    self.size = None;
                }
            }
        });
        if self.family == Family::Wall {
            ui.label(RichText::new(tr!("Grosimea peretelui se ia din cele două fețe scanate și se rotunjește la catalog (10–60 cm).", "The wall thickness is read from its two scanned faces and rounded to the catalogue (10–60 cm).")).size(12.0).color(p.dim));
        } else {
            let items = self.family.items();
            egui::ScrollArea::vertical().id_salt("sizes").max_height(190.0).show(ui, |ui| {
                // "Auto" first, then every size with a small drawing of its section
                let mut rows: Vec<(Option<usize>, String, Option<Item>)> = vec![(None, tr!("Auto: cea mai potrivită", "Auto: the best fit").to_string(), None)];
                rows.extend(items.iter().enumerate().map(|(i, it)| (Some(i), it.name.clone(), Some(it.clone()))));
                for (i, name, item) in rows {
                    let on = self.size == i;
                    let (rect, r) = ui.allocate_exact_size(egui::vec2(ui.available_width() - 12.0, 28.0), Sense::click());
                    if on || r.hovered() {
                        ui.painter().rect_filled(rect, 4.0, if on { p.accent } else { p.field });
                    }
                    let ink = if on { p.on_accent } else { p.text };
                    if let Some(it) = item {
                        // the section, scaled into a 22 px square
                        let o = it.sec.outline();
                        let k = 22.0 / it.sec.diag() as f32;
                        let at = rect.left_center() + egui::vec2(16.0, 0.0);
                        let mut line: Vec<Pos2> = o.iter().map(|q| at + egui::vec2(q[0] as f32 * k, -(q[1] as f32) * k)).collect();
                        line.push(line[0]);
                        ui.painter().add(Shape::line(line, Stroke::new(1.5_f32, ink)));
                    }
                    ui.painter().text(rect.left_center() + egui::vec2(38.0, 0.0), egui::Align2::LEFT_CENTER, name, egui::FontId::proportional(13.5), ink);
                    if r.clicked() {
                        self.size = i;
                    }
                }
            });
        }
        ui.label(RichText::new(tr!("Toleranța potrivirii", "Fit tolerance")).size(12.5).color(p.dim));
        ui.add(egui::Slider::new(&mut self.tol_mm, 2.0..=40.0).suffix(" mm").max_decimals(0));
        ui.label(RichText::new(tr!("Gol maxim în lungime", "Largest gap in the length")).size(12.5).color(p.dim));
        ui.add(egui::Slider::new(&mut self.gap_m, 0.1..=3.0).suffix(" m").max_decimals(1));

        Self::step(ui, p, "3", tr!("Dă clic în vedere", "Click in the view"));
        let pick = if self.family == Family::Wall { tr!("Perete", "Wall").to_string() } else { self.size.and_then(|i| self.family.items().get(i).map(|it| it.name.clone())).unwrap_or_else(|| format!("{} · auto", self.family.name())) };
        ui.label(RichText::new(tr!(format!("Clic pe secțiunea elementului din vederea din dreapta. Se plasează: {pick}.", ), format!("Click the element's section in the view on the right. It places: {pick}."))).size(12.5));
        ui.label(RichText::new(tr!("Profilul se aliniază pe puncte, iar lungimea se întinde singură de-a lungul norului. Mai jos, în dreapta, o poți ajusta.", "The section lines up on the points and its length stretches along the cloud by itself. Adjust it on the right.")).size(12.0).color(p.dim));
        if !self.said.is_empty() {
            ui.label(RichText::new(&self.said).size(12.5).color(p.accent));
        }
    }

    /// Places the chosen section on the points of the cut near `at` (cut coordinates) and follows it along the scan.
    fn place_at(&mut self, cloud: &Cloud, at: [f32; 2]) {
        let pl = self.plane(cloud);
        let pts: Vec<[f64; 2]> = self.live.iter().map(|q| [q[0] as f64, q[1] as f64]).collect();
        let (guess, tol) = ([at[0] as f64, at[1] as f64], self.tol_mm as f64 / 1000.0);
        let items = self.family.items();
        let fitted: Option<(Item, fit::Fit)> = match (self.family, self.size) {
            (Family::Wall, _) => fit::wall(&pts, guess, tol),
            (_, Some(i)) => items.get(i).and_then(|it| fit::fit(&it.sec, &pts, guess, tol).map(|f| (it.clone(), f))),
            (Family::Pipe, None) => fit::circle(&pts, guess, 1.0, tol).and_then(|(c, r)| {
                // the catalogue pipe of that diameter, put back on the points with its own diameter
                let it = nearest_pipe(2.0 * r).unwrap_or(Item { name: format!("D{:.0}", 2000.0 * r), sec: Section::Circle { d: 2.0 * r } });
                fit::fit(&it.sec, &pts, c, tol).map(|f| (it, f))
            }),
            (f, None) => fit::fit_best(f, &pts, guess, tol),
        };
        let Some((item, f)) = fitted else {
            self.said = tr!("Nu am găsit destule puncte acolo pentru acest profil.", "Not enough points there for this section.").into();
            return;
        };
        let Some((t0, t1)) = fit::extent(cloud, &pl, &item.sec, f.centre, f.angle, tol, self.gap_m as f64) else {
            self.said = tr!("Profilul nu se continuă de-a lungul norului.", "The section does not continue along the scan.").into();
            return;
        };
        let role = match (self.family, self.mode) {
            (Family::Pipe, _) => Role::Pipe,
            (Family::Wall, _) => Role::Wall,
            (_, Mode::Plan) => Role::Column,
            _ => Role::Beam,
        };
        let m = fit::member(role, item, &f, &pl, t0, t1);
        self.said = m.describe();
        self.members.push(m);
        self.selected = Some(self.members.len() - 1);
    }

    fn refresh_live(&mut self, cloud: &Cloud) {
        if self.live_key == self.key() {
            return;
        }
        self.live_key = self.key();
        self.live = contour::slice(cloud, &self.plane(cloud), self.thick_cm as f64 / 200.0);
    }

    /// The right panel. True when the user asks to save the DXF.
    pub fn ui_right(&mut self, ui: &mut egui::Ui, p: &Palette) -> bool {
        if self.modelling {
            ui.label(RichText::new(tr!("Afișare", "Display")).font(bold(14.5)));
            ui.checkbox(&mut self.show_points, tr!("Punctele din felie", "Slice points"));
            if self.members.is_empty() {
                ui.add_space(6.0);
                ui.label(RichText::new(tr!("Nimic modelat încă. Elementele plasate apar aici, cu mărime, lungime și abatere.", "Nothing modelled yet. Placed elements show up here with size, length and deviation.")).size(12.0).color(p.dim));
            }
            self.ui_members(ui, p);
            return false;
        }
        let mut save = false;
        ui.label(RichText::new(tr!("Afișare", "Display")).font(bold(14.5)));
        ui.checkbox(&mut self.show_points, tr!("Punctele din felie", "Slice points"));
        ui.checkbox(&mut self.show_lines, tr!("Conturul", "Contour"));
        if ui.checkbox(&mut self.measure, tr!("Măsoară (două clicuri)", "Measure (two clicks)")).changed() && self.measure {
            self.place = false;
        }
        if self.measure && self.taken.len() == 2 {
            let d = ((self.taken[1][0] - self.taken[0][0]).powi(2) + (self.taken[1][1] - self.taken[0][1]).powi(2)).sqrt();
            ui.label(RichText::new(format!("{d:.3} m")).font(bold(15.0)).color(p.accent));
        }
        self.ui_members(ui, p);
        ui.add_space(8.0);
        ui.separator();
        ui.label(RichText::new(tr!("Rezultat", "Result")).font(bold(14.5)));
        match &self.out {
            None => {
                ui.label(RichText::new(tr!("Încă nimic extras.", "Nothing extracted yet.")).color(p.dim));
            }
            Some(o) => {
                if self.stale() {
                    ui.label(RichText::new(tr!("Parametrii s-au schimbat după extragere. Extrage din nou.", "The settings changed after the extraction. Extract again.")).size(12.5).color(p.bad));
                }
                let len: f32 = o.lines.iter().map(|l| l.pts.windows(2).map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt()).sum::<f32>()).sum();
                row(ui, p, tr!("Linii", "Lines"), &o.lines.len().to_string());
                row(ui, p, tr!("Închise", "Closed"), &o.lines.iter().filter(|l| l.closed).count().to_string());
                row(ui, p, tr!("Lungime", "Length"), &format!("{len:.1} m"));
                if let Some((covered, mean)) = o.fit {
                    ui.add_space(4.0);
                    ui.label(RichText::new(tr!("Potrivire pe puncte", "Fit to the points")).font(bold(13.0)));
                    row(ui, p, tr!("Puncte la ≤ 3 cm", "Points within 3 cm"), &format!("{:.0} %", covered * 100.0));
                    row(ui, p, tr!("Abatere medie", "Mean deviation"), &format!("{:.1} cm", mean * 100.0));
                    let ok = covered >= 0.85;
                    ui.label(RichText::new(if ok { tr!("Conturul urmărește scanarea.", "The contour follows the scan.") } else { tr!("Multe puncte sunt departe de contur: verifică felia sau mărește celula.", "Many points are far from the contour: check the slice or enlarge the cell.") }).size(12.0).color(if ok { p.dim } else { p.bad }));
                }
                if let Some(t) = &o.terrain {
                    row(ui, p, tr!("Celule fără teren", "Cells without ground"), &format!("{:.0} %", t.empty * 100.0));
                }
            }
        }
        ui.add_space(8.0);
        let b = egui::Button::new(RichText::new(tr!(format!("{}  Exportă DXF", icon::EXPORT), format!("{}  Export DXF", icon::EXPORT))).color(p.on_accent)).fill(p.accent);
        if ui.add_enabled_ui(self.has_output(), |ui| ui.add_sized([ui.available_width(), 34.0], b)).inner.clicked() {
            save = true;
        }
        save
    }

    /// The placed elements and the sheet of the selected one: its size, where it starts and how long it is.
    fn ui_members(&mut self, ui: &mut egui::Ui, p: &Palette) {
        if self.members.is_empty() {
            return;
        }
        ui.add_space(8.0);
        ui.separator();
        ui.label(RichText::new(tr!(format!("Elemente modelate · {}", self.members.len()), format!("Modelled elements · {}", self.members.len()))).font(bold(14.5)));
        let mut drop = None;
        egui::ScrollArea::vertical().id_salt("members").max_height(180.0).show(ui, |ui| {
            for (i, m) in self.members.iter().enumerate() {
                ui.horizontal(|ui| {
                    if ui.selectable_label(self.selected == Some(i), RichText::new(m.describe()).size(12.0)).clicked() {
                        self.selected = Some(i);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button(icon::TRASH).on_hover_text(tr!("Șterge", "Delete")).clicked() {
                            drop = Some(i);
                        }
                    });
                });
            }
        });
        if let Some(i) = drop {
            self.members.remove(i);
            self.selected = None;
        }
        let Some(m) = self.selected.and_then(|i| self.members.get_mut(i)) else { return };
        ui.add_space(4.0);
        ui.label(RichText::new(&m.item.name).font(bold(13.0)));
        // another size of the same family, centred where the fitted one was
        let family = [Family::Pipe, Family::Ipe, Family::Hea, Family::Heb, Family::Upn, Family::Angle].into_iter().find(|f| f.items().iter().any(|i| i.name == m.item.name));
        if let Some(f) = family {
            let mut pick = m.item.name.clone();
            egui::ComboBox::from_id_salt("resize").width(ui.available_width() - 8.0).selected_text(&pick).height(320.0).show_ui(ui, |ui| {
                for it in f.items() {
                    ui.selectable_value(&mut pick, it.name.clone(), &it.name);
                }
            });
            if pick != m.item.name {
                if let Some(it) = f.items().into_iter().find(|i| i.name == pick) {
                    m.item = it;
                }
            }
        }
        // stretch the ends along the axis
        let mut start = 0.0f64;
        let mut len = m.length;
        ui.horizontal(|ui| {
            ui.label(RichText::new(tr!("Mută începutul", "Move the start")).size(12.5).color(p.dim));
            ui.add(egui::DragValue::new(&mut start).speed(0.005).suffix(" m").max_decimals(3));
        });
        ui.horizontal(|ui| {
            ui.label(RichText::new(tr!("Lungime", "Length")).size(12.5).color(p.dim));
            ui.add(egui::DragValue::new(&mut len).speed(0.005).range(0.01..=500.0).suffix(" m").max_decimals(3));
        });
        if start != 0.0 {
            m.start = [0, 1, 2].map(|k| m.start[k] + m.axis[k] * start);
            m.length = (m.length - start).max(0.01);
        } else if len != m.length {
            m.length = len;
        }
        row(ui, p, tr!("Abatere (RMS)", "Deviation (RMS)"), &format!("{:.1} mm", m.rms * 1000.0));
        row(ui, p, tr!("Contur acoperit", "Outline covered"), &format!("{:.0} %", m.covered * 100.0));
    }

    // ------------------------------------------------------------ the view
    fn to_screen(&self, rect: Rect, q: [f32; 2]) -> Pos2 {
        let c = rect.center();
        pos2(c.x + (q[0] - self.centre[0]) * self.scale, c.y - (q[1] - self.centre[1]) * self.scale)
    }

    fn to_world(&self, rect: Rect, s: Pos2) -> [f32; 2] {
        let c = rect.center();
        [self.centre[0] + (s.x - c.x) / self.scale, self.centre[1] - (s.y - c.y) / self.scale]
    }

    /// The box the current picture covers, in its own axes.
    fn extent(&self, cloud: &Cloud) -> [[f32; 2]; 2] {
        let (lo, hi) = (cloud.core[0], cloud.core[1]);
        match (self.mode, self.show_section) {
            (Mode::Facade, true) => {
                let pl = self.plane(cloud);
                let (u, o) = ([pl.u.x as f32, pl.u.y as f32], [pl.origin.x as f32, pl.origin.y as f32]);
                let us: Vec<f32> = [(lo[0], lo[1]), (hi[0], lo[1]), (lo[0], hi[1]), (hi[0], hi[1])].iter().map(|c| (c.0 - o[0]) * u[0] + (c.1 - o[1]) * u[1]).collect();
                [[us.iter().cloned().fold(f32::MAX, f32::min), lo[2]], [us.iter().cloned().fold(f32::MIN, f32::max), hi[2]]]
            }
            _ => [[lo[0], lo[1]], [hi[0], hi[1]]],
        }
    }

    fn make_overview(&mut self, ctx: &egui::Context, cloud: &Cloud) {
        let (lo, hi) = (cloud.core[0], cloud.core[1]);
        let n = 900.0 / (hi[0] - lo[0]).max(hi[1] - lo[1]).max(0.01);
        let (w, h) = (((hi[0] - lo[0]) * n) as usize + 1, ((hi[1] - lo[1]) * n) as usize + 1);
        let mut top = vec![f32::MIN; w * h];
        for p in &cloud.points {
            let (x, y) = (((p.pos[0] - lo[0]) * n) as isize, ((p.pos[1] - lo[1]) * n) as isize);
            if x >= 0 && y >= 0 && (x as usize) < w && (y as usize) < h {
                let i = (h - 1 - y as usize) * w + x as usize;
                top[i] = top[i].max(p.pos[2]);
            }
        }
        let mut img = ColorImage::new([w, h], Color32::TRANSPARENT);
        for (px, z) in img.pixels.iter_mut().zip(top) {
            if z > f32::MIN {
                let [r, g, b] = turbo(0.06 + 0.88 * ((z - lo[2]) / (hi[2] - lo[2]).max(0.01)).clamp(0.0, 1.0));
                *px = Color32::from_rgb(r / 2 + 20, g / 2 + 20, b / 2 + 20);
            }
        }
        self.overview = Some(Overview { tex: ctx.load_texture("overview", img, TextureOptions::LINEAR), lo: [lo[0], lo[1]], hi: [hi[0], hi[1]] });
    }

    fn make_terrain_tex(&mut self, ctx: &egui::Context) {
        self.terrain_dirty = false;
        let Some(t) = self.out.as_ref().and_then(|o| o.terrain.as_ref()) else { return };
        let (lo, hi) = t.z.iter().filter(|v| !v.is_nan()).fold((f32::MAX, f32::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
        let mut img = ColorImage::new([t.w, t.h], Color32::TRANSPARENT);
        for y in 0..t.h {
            for x in 0..t.w {
                let z = t.z[y * t.w + x];
                if !z.is_nan() {
                    let [r, g, b] = turbo(0.06 + 0.88 * ((z - lo) / (hi - lo).max(0.01)));
                    img.pixels[(t.h - 1 - y) * t.w + x] = Color32::from_rgb(r / 2 + 30, g / 2 + 30, b / 2 + 30);
                }
            }
        }
        self.terrain_tex = Some(ctx.load_texture("terrain", img, TextureOptions::NEAREST));
    }

    pub fn ui_view(&mut self, ui: &mut egui::Ui, p: &Palette, cloud: &Arc<Cloud>) {
        if self.cloud_id != id_of(cloud) {
            self.reset(cloud);
        }
        let ctx = ui.ctx().clone();
        let (rect, r) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        let sky = p.sky[1].map(|v| (v * 255.0) as u8);
        painter.rect_filled(rect, 0.0, Color32::from_rgb(sky[0], sky[1], sky[2]));
        if self.mode != Mode::Terrain {
            self.refresh_live(cloud);
        }
        let overview_view = self.mode == Mode::Facade && !self.show_section;
        if overview_view && self.overview.is_none() {
            self.make_overview(&ctx, cloud);
        }
        if self.terrain_dirty {
            self.make_terrain_tex(&ctx);
        }
        if self.fit {
            let [lo, hi] = self.extent(cloud);
            self.centre = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
            self.scale = (rect.width() / (hi[0] - lo[0]).max(0.1)).min(rect.height() / (hi[1] - lo[1]).max(0.1)) * 0.9;
            self.fit = false;
        }
        // pan and zoom
        let d = r.drag_delta();
        self.centre[0] -= d.x / self.scale;
        self.centre[1] += d.y / self.scale;
        if let (true, Some(m)) = (r.hovered(), r.hover_pos()) {
            let zoom = ui.input(|i| i.smooth_scroll_delta.y);
            if zoom != 0.0 {
                let before = self.to_world(rect, m);
                self.scale = (self.scale * (zoom * 0.002).exp()).clamp(0.01, 20_000.0);
                let after = self.to_world(rect, m);
                self.centre = [self.centre[0] + before[0] - after[0], self.centre[1] + before[1] - after[1]];
            }
        }
        if r.double_clicked() {
            self.fit = true;
        }
        if self.place && !self.measure && self.mode != Mode::Terrain {
            let hint = tr!(format!("Clic pe secțiunea unui element: {}", self.family.name()), format!("Click an element's section: {}", self.family.name()));
            painter.text(rect.center_top() + egui::vec2(0.0, 34.0), egui::Align2::CENTER_TOP, hint, egui::FontId::proportional(14.0), Color32::from_rgb(247, 163, 36));
        }
        if self.place && !self.measure && r.clicked() && self.mode != Mode::Terrain && !(self.mode == Mode::Facade && !self.show_section) {
            if let Some(m) = r.interact_pointer_pos() {
                let at = self.to_world(rect, m);
                self.place_at(cloud, at);
            }
        }
        if self.measure && r.clicked() {
            if let Some(m) = r.interact_pointer_pos() {
                if self.taken.len() >= 2 {
                    self.taken.clear();
                }
                self.taken.push(self.to_world(rect, m));
            }
        }
        // the picture
        if overview_view {
            if let Some(o) = &self.overview {
                let img = Rect::from_two_pos(self.to_screen(rect, o.lo), self.to_screen(rect, o.hi));
                painter.image(o.tex.id(), img, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
            }
            // the cut: a line along the plane, as wide as the slice
            let pl = self.plane(cloud);
            let (c, u) = ([pl.origin.x as f32, pl.origin.y as f32], [pl.u.x as f32, pl.u.y as f32]);
            let far = 2000.0;
            let (a, b) = (self.to_screen(rect, [c[0] - u[0] * far, c[1] - u[1] * far]), self.to_screen(rect, [c[0] + u[0] * far, c[1] + u[1] * far]));
            painter.line_segment([a, b], Stroke::new((self.thick_cm / 100.0 * self.scale).max(2.0), p.accent.gamma_multiply(0.7)));
        } else {
            if let (Mode::Terrain, Some(t), Some(o)) = (self.mode, &self.terrain_tex, &self.out) {
                if let Some(ter) = &o.terrain {
                    let img = Rect::from_two_pos(self.to_screen(rect, [ter.lo[0], ter.lo[1] + ter.h as f32 * ter.cell]), self.to_screen(rect, [ter.lo[0] + ter.w as f32 * ter.cell, ter.lo[1]]));
                    painter.image(t.id(), img, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
                }
            }
            if self.show_points && self.mode != Mode::Terrain {
                let dot = if p.dark { Color32::from_rgba_unmultiplied(205, 210, 215, 150) } else { Color32::from_rgba_unmultiplied(40, 45, 50, 140) };
                let step = self.live.len() / MAX_DRAWN + 1;
                let size = (self.thick_cm.min(self.cell_cm) / 100.0 * self.scale * 0.5).clamp(1.2, 3.0);
                let shapes: Vec<Shape> = self
                    .live
                    .iter()
                    .step_by(step)
                    .map(|&q| self.to_screen(rect, q))
                    .filter(|s| rect.contains(*s))
                    .map(|s| Shape::rect_filled(Rect::from_center_size(s, vec2(size, size)), 0.0, dot))
                    .collect();
                painter.extend(shapes);
            }
            if self.show_lines && self.out.is_some() && (self.mode == self.out_mode) {
                let stale = self.stale();
                let o = self.out.as_ref().unwrap();
                for l in &o.lines {
                    let pts: Vec<Pos2> = l.pts.iter().map(|&q| self.to_screen(rect, q)).collect();
                    let (col, w) = if o.terrain.is_some() {
                        if l.index { (Color32::from_rgb(247, 163, 36), 2.2_f32) } else { (Color32::from_rgb(235, 235, 235), 1.0_f32) }
                    } else {
                        (p.accent, 2.2)
                    };
                    let col = if stale { col.gamma_multiply(0.35) } else { col };
                    painter.add(Shape::line(pts, Stroke::new(w, col)));
                }
            }
        }
        // the placed elements where they cross this cut
        if self.mode != Mode::Terrain && !overview_view {
            let pl = self.plane(cloud);
            for (i, m) in self.members.iter().enumerate() {
                let Some((c, a)) = m.crossing(&pl) else { continue };
                let (s, co) = a.sin_cos();
                let mut pts: Vec<Pos2> = m.item.sec.outline().iter().map(|q| self.to_screen(rect, [(c[0] + co * q[0] - s * q[1]) as f32, (c[1] + s * q[0] + co * q[1]) as f32])).collect();
                pts.push(pts[0]);
                let col = if self.selected == Some(i) { Color32::from_rgb(247, 163, 36) } else { Color32::from_rgb(90, 200, 120) };
                let top = pts.iter().fold(pts[0], |a, q| if q.y < a.y { *q } else { a });
                painter.add(Shape::line(pts, Stroke::new(2.0_f32, col)));
                painter.text(top + egui::vec2(0.0, -4.0), egui::Align2::CENTER_BOTTOM, format!("{}  {:.2} m", m.item.name, m.length), egui::FontId::proportional(13.0), col);
            }
            // the chosen size, drawn to scale under the cursor: shows what will be placed and how it compares with the points
            if let (true, false, Some(h)) = (self.place, self.measure, r.hover_pos()) {
                let at = self.to_world(rect, h);
                let cross = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(247, 163, 36, 200));
                painter.line_segment([h - egui::vec2(10.0, 0.0), h + egui::vec2(10.0, 0.0)], cross);
                painter.line_segment([h - egui::vec2(0.0, 10.0), h + egui::vec2(0.0, 10.0)], cross);
                let ghost = match (self.family, self.size) {
                    (Family::Wall, _) | (_, None) => None,
                    (f, Some(i)) => f.items().get(i).cloned(),
                };
                if let Some(it) = ghost {
                    let mut pts: Vec<Pos2> = it.sec.outline().iter().map(|q| self.to_screen(rect, [at[0] + q[0] as f32, at[1] + q[1] as f32])).collect();
                    pts.push(pts[0]);
                    painter.add(Shape::line(pts, Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(247, 163, 36, 200))));
                }
            }
        }
        // measuring
        for (i, q) in self.taken.iter().enumerate() {
            let s = self.to_screen(rect, *q);
            painter.circle(s, 4.0, p.accent, Stroke::new(1.5_f32, Color32::WHITE));
            if i == 1 {
                let a = self.to_screen(rect, self.taken[0]);
                painter.line_segment([a, s], Stroke::new(1.5_f32, p.accent));
                let d = ((self.taken[1][0] - self.taken[0][0]).powi(2) + (self.taken[1][1] - self.taken[0][1]).powi(2)).sqrt();
                painter.text(pos2((a.x + s.x) / 2.0, (a.y + s.y) / 2.0 - 8.0), Align2::CENTER_BOTTOM, format!("{d:.3} m"), bold(13.0), p.text);
            }
        }
        // scale and the position of the pointer
        let len = nice(self.scale.recip() * 90.0);
        let w = len * self.scale;
        let (x1, yb) = (rect.right() - 20.0, rect.bottom() - 18.0);
        painter.rect_filled(Rect::from_min_max(pos2(x1 - w - 10.0, yb - 25.0), pos2(x1 + 10.0, yb + 9.0)), 6.0, p.panel.gamma_multiply(0.85));
        let st = Stroke::new(1.5_f32, p.text);
        painter.line_segment([pos2(x1 - w, yb), pos2(x1, yb)], st);
        for x in [x1 - w, x1] {
            painter.line_segment([pos2(x, yb - 4.0), pos2(x, yb + 4.0)], st);
        }
        painter.text(pos2(x1 - w * 0.5, yb - 5.0), Align2::CENTER_BOTTOM, if len >= 1.0 { format!("{len:.0} m") } else { format!("{:.0} cm", len * 100.0) }, FontId::proportional(12.0), p.text);
        if let Some(m) = r.hover_pos() {
            let q = self.to_world(rect, m);
            let section = self.mode == Mode::Facade && self.show_section;
            let text = if section { tr!(format!("{:.2} m  ·  înălțime {:.2} m", q[0], q[1] as f64 + cloud.origin[2]), format!("{:.2} m  ·  height {:.2} m", q[0], q[1] as f64 + cloud.origin[2])) } else { format!("X {:.2}   Y {:.2}", q[0] as f64 + cloud.origin[0], q[1] as f64 + cloud.origin[1]) };
            painter.text(pos2(rect.left() + 16.0, rect.bottom() - 16.0), Align2::LEFT_BOTTOM, text, FontId::proportional(12.5), p.dim);
        }
        painter.text(pos2(rect.left() + 16.0, rect.top() + 14.0), Align2::LEFT_TOP, tr!("stânga: mută   ·   rotiță: zoom   ·   dublu clic: vezi tot", "left: pan   ·   wheel: zoom   ·   double-click: fit all"), FontId::proportional(12.0), p.dim);
    }
}

fn row(ui: &mut egui::Ui, p: &Palette, name: &str, value: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(name).color(p.dim));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(value));
    });
}

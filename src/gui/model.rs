//! Modelling in the 3D view: pick a catalogue item, click the element in the scan, and the section is lined up on
//! the points across it and stretched along it. The section of the scan at the selected element is shown beside.

use super::render::Solid;
use super::theme::{bold, Palette};
use crate::processing::catalog::{nearest_pipe, Family, Item, Section};
use crate::processing::contour::{slice, Plane};
use crate::processing::fit::{self, Member, Role};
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
    said: String,
    /// the scan cut across the selected element at its middle, in its section's axes
    inset: Option<(usize, Vec<[f32; 2]>)>,
}

impl Default for Modeller {
    fn default() -> Self {
        Modeller { family: Family::Pipe, size: None, dir: Dir::Auto, tol_mm: 10.0, gap_m: 0.5, members: Vec::new(), selected: None, said: String::new(), inset: None }
    }
}

const PIPE: [u8; 3] = [70, 160, 225];
const STEEL: [u8; 3] = [225, 115, 70];
const WALL: [u8; 3] = [200, 200, 210];
const PICKED: [u8; 3] = [250, 195, 50];

/// The plane through `o` across the direction `n`, its v axis as close to up as it can be.
fn across(o: [f64; 3], n: [f64; 3]) -> Plane {
    let n = Vector3::from(n).normalize();
    let up = if n.z.abs() < 0.9 { Vector3::z() } else { Vector3::y() };
    let v = (up - n * up.dot(&n)).normalize();
    Plane { origin: Vector3::from(o), u: v.cross(&n), v, n }
}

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

impl Modeller {
    /// A new scan: what was modelled on the old one does not belong to it.
    pub fn clear(&mut self) {
        *self = Modeller { family: self.family, size: self.size, dir: self.dir, tol_mm: self.tol_mm, gap_m: self.gap_m, ..Default::default() };
    }

    /// Places the chosen catalogue item on the element under `at` (a point of the scan, local coordinates).
    pub fn place(&mut self, cloud: &Cloud, at: [f32; 3]) {
        let at = at.map(|c| c as f64);
        let tol = self.tol_mm as f64 / 1000.0;
        let axis = match (self.dir, self.family) {
            (Dir::X, _) => [1.0, 0.0, 0.0],
            (Dir::Y, _) => [0.0, 1.0, 0.0],
            (Dir::Z, _) | (Dir::Auto, Family::Wall) => [0.0, 0.0, 1.0],
            (Dir::Auto, _) => {
                let near: Vec<[f64; 3]> = cloud.points.iter().map(|p| p.pos.map(|c| c as f64)).filter(|p| (0..3).all(|k| (p[k] - at[k]).abs() < 0.6)).collect();
                match fit::axis_at(&near, at) {
                    Some(a) => a,
                    None => {
                        self.said = tr!("Acolo e o suprafață plană: alege direcția elementului (X, Y sau Z) și dă din nou clic.", "That is a flat surface: choose the element's direction (X, Y or Z) and click again.").into();
                        return;
                    }
                }
            }
        };
        let pl = across(at, axis);
        let pts: Vec<[f64; 2]> = slice(cloud, &pl, 0.025).iter().map(|q| [q[0] as f64, q[1] as f64]).collect();
        let guess = [0.0, 0.0];
        let items = self.family.items();
        let fitted: Option<(Item, fit::Fit)> = match (self.family, self.size) {
            (Family::Wall, _) => fit::wall(&pts, guess, tol),
            (_, Some(i)) => items.get(i).and_then(|it| fit::fit(&it.sec, &pts, guess, tol).map(|f| (it.clone(), f))),
            (Family::Pipe, None) => fit::circle(&pts, guess, 1.0, tol).and_then(|(c, r)| {
                let it = nearest_pipe(2.0 * r).unwrap_or(Item { name: format!("D{:.0}", 2000.0 * r), sec: Section::Circle { d: 2.0 * r } });
                fit::fit(&it.sec, &pts, c, tol).map(|f| (it, f))
            }),
            (f, None) => fit::fit_best(f, &pts, guess, tol),
        };
        let Some((item, f)) = fitted else {
            self.said = tr!("Profilul nu se potrivește pe punctele de acolo. Încearcă altă mărime, altă direcție sau o toleranță mai mare.", "The section does not fit the points there. Try another size, another direction or a larger tolerance.").into();
            return;
        };
        let Some((t0, t1)) = fit::extent(cloud, &pl, &item.sec, f.centre, f.angle, tol, self.gap_m as f64) else {
            self.said = tr!("Profilul nu se continuă de-a lungul norului.", "The section does not continue along the scan.").into();
            return;
        };
        let role = match self.family {
            Family::Pipe => Role::Pipe,
            Family::Wall => Role::Wall,
            _ if axis[2].abs() > 0.9 => Role::Column,
            _ => Role::Beam,
        };
        let m = fit::member(role, item, &f, &pl, t0, t1);
        self.said = m.describe();
        self.members.push(m);
        self.selected = Some(self.members.len() - 1);
        self.inset = None;
    }

    /// The elements as shaded triangles for the 3D view.
    pub fn solids(&self) -> Vec<Solid> {
        let mut out = Vec::new();
        for (i, m) in self.members.iter().enumerate() {
            let rgb = if self.selected == Some(i) {
                PICKED
            } else {
                match m.role {
                    Role::Pipe => PIPE,
                    Role::Wall => WALL,
                    _ => STEEL,
                }
            };
            let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
            let y = a.cross(&x);
            let s = Vector3::from(m.start);
            let o = m.item.sec.outline();
            let at = |q: [f64; 2], t: f64| s + x * q[0] + y * q[1] + a * t;
            let mut put = |p: Vector3<f64>, n: Vector3<f64>| out.push(Solid { pos: [p.x as f32, p.y as f32, p.z as f32], normal: [n.x as f32, n.y as f32, n.z as f32], rgba: [rgb[0], rgb[1], rgb[2], 255] });
            let round = matches!(m.item.sec, Section::Circle { .. });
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
        ui.label(RichText::new(tr!("Modelare din catalog", "Model from the catalogue")).font(bold(15.0)));
        ui.label(RichText::new(tr!("Elementul ales se aliniază pe norul de puncte și se întinde pe lungimea lui.", "The chosen element is lined up on the point cloud and stretched along its length.")).size(12.0).color(p.dim));

        Self::step(ui, p, "1", tr!("Catalog", "Catalogue"));
        let families: Vec<(Family, &str)> = [Family::Pipe].into_iter().chain(Family::STEEL).chain([Family::Wall]).map(|f| (f, f.name())).collect();
        if Self::choice(ui, p, &mut self.family, &families) {
            self.size = None;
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
        if !self.said.is_empty() {
            ui.add_space(6.0);
            egui::Frame::none().fill(p.field).rounding(6.0).inner_margin(8.0).show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(RichText::new(&self.said).size(12.5).color(p.accent));
            });
        }
    }

    /// The right panel: the list of elements and the sheet of the selected one.
    pub fn ui_right(&mut self, ui: &mut egui::Ui, p: &Palette) {
        ui.label(RichText::new(tr!(format!("Elemente · {}", self.members.len()), format!("Elements · {}", self.members.len()))).font(bold(14.5)));
        if self.members.is_empty() {
            ui.label(RichText::new(tr!("Nimic modelat încă.", "Nothing modelled yet.")).size(12.0).color(p.dim));
            return;
        }
        let mut drop = None;
        egui::ScrollArea::vertical().id_salt("members").max_height(220.0).show(ui, |ui| {
            for (i, m) in self.members.iter().enumerate() {
                let on = self.selected == Some(i);
                let (rect, r) = ui.allocate_exact_size(vec2(ui.available_width() - 8.0, 34.0), Sense::click());
                if on || r.hovered() {
                    ui.painter().rect_filled(rect, 4.0, if on { p.accent } else { p.field });
                }
                let ink = if on { p.on_accent } else { p.text };
                let rgb = match m.role {
                    Role::Pipe => PIPE,
                    Role::Wall => WALL,
                    _ => STEEL,
                };
                ui.painter().circle_filled(rect.left_center() + vec2(10.0, 0.0), 4.5, Color32::from_rgb(rgb[0], rgb[1], rgb[2]));
                ui.painter().text(rect.left_top() + vec2(22.0, 3.0), Align2::LEFT_TOP, &m.item.name, bold(13.0), ink);
                ui.painter().text(rect.left_bottom() + vec2(22.0, -3.0), Align2::LEFT_BOTTOM, format!("{:.2} m  ·  ±{:.1} mm", m.length, m.rms * 1000.0), FontId::proportional(11.5), if on { p.on_accent } else { p.dim });
                let bin = Rect::from_center_size(rect.right_center() - vec2(16.0, 0.0), vec2(24.0, 24.0));
                let b = ui.interact(bin, ui.id().with(("drop", i)), Sense::click()).on_hover_text(tr!("Șterge", "Delete"));
                ui.painter().text(bin.center(), Align2::CENTER_CENTER, icon::TRASH, FontId::proportional(15.0), if b.hovered() { p.bad } else { ink });
                if b.clicked() {
                    drop = Some(i);
                } else if r.clicked() {
                    self.selected = Some(i);
                }
            }
        });
        if let Some(i) = drop {
            self.members.remove(i);
            self.selected = None;
            self.inset = None;
        }
        let Some(m) = self.selected.and_then(|i| self.members.get_mut(i)) else { return };
        ui.add_space(10.0);
        ui.separator();
        ui.label(RichText::new(tr!("Element selectat", "Selected element")).font(bold(14.5)));
        egui::Grid::new("sheet").num_columns(2).spacing(vec2(10.0, 7.0)).show(ui, |ui| {
            let dim = |t: &str| RichText::new(t).size(12.5).color(p.dim);
            ui.label(dim(tr!("Tip", "Type")));
            ui.label(match m.role {
                Role::Pipe => tr!("Țeavă", "Pipe"),
                Role::Beam => tr!("Grindă", "Beam"),
                Role::Column => tr!("Stâlp", "Column"),
                Role::Wall => tr!("Perete", "Wall"),
            });
            ui.end_row();
            ui.label(dim(tr!("Profil", "Section")));
            // another size of the same family, centred where the fitted one was
            let family = [Family::Pipe, Family::Ipe, Family::Hea, Family::Heb, Family::Upn, Family::Angle, Family::Wall].into_iter().find(|f| f.items().iter().any(|i| i.name == m.item.name));
            match family {
                Some(f) => {
                    let mut pick = m.item.name.clone();
                    egui::ComboBox::from_id_salt("resize").width(120.0).selected_text(&pick).height(320.0).show_ui(ui, |ui| {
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
    }

    /// The section of the scan at the selected element, drawn in a box in the corner of the 3D view.
    pub fn ui_inset(&mut self, ui: &mut egui::Ui, view: Rect, p: &Palette, cloud: &Cloud) {
        let Some(i) = self.selected.filter(|&i| i < self.members.len()) else { return };
        let m = &self.members[i];
        if self.inset.as_ref().map(|s| s.0) != Some(i) {
            let (x, a) = (Vector3::from(m.xdir), Vector3::from(m.axis));
            let mid = Vector3::from(m.start) + a * (m.length / 2.0);
            let pl = Plane { origin: mid, u: x, v: a.cross(&x), n: a };
            let reach = (0.8 * m.item.sec.diag() + 0.15) as f32;
            let pts = slice(cloud, &pl, 0.025).into_iter().filter(|q| q[0].abs() < reach && q[1].abs() < reach).collect();
            self.inset = Some((i, pts));
        }
        let pts = &self.inset.as_ref().unwrap().1;
        let side = 280.0;
        let frame = Rect::from_min_size(pos2(view.right() - 60.0 - side, view.top() + 14.0), vec2(side, side + 52.0));
        let paint = ui.painter_at(frame);
        paint.rect(frame, 8.0, p.panel.gamma_multiply(0.94), Stroke::new(1.0_f32, p.line));
        paint.text(frame.left_top() + vec2(12.0, 10.0), Align2::LEFT_TOP, tr!(format!("Secțiune · {}", m.item.name), format!("Section · {}", m.item.name)), bold(13.5), p.text);
        paint.text(frame.left_top() + vec2(12.0, 30.0), Align2::LEFT_TOP, tr!(format!("la mijlocul elementului  ·  ±{:.1} mm", m.rms * 1000.0), format!("at the middle of the element  ·  ±{:.1} mm", m.rms * 1000.0)), FontId::proportional(11.5), p.dim);
        let area = Rect::from_min_size(frame.left_top() + vec2(10.0, 50.0), vec2(side - 20.0, side - 8.0));
        let k = area.width() / (1.5 * m.item.sec.diag().max(0.05)) as f32;
        let c = area.center();
        let to = |q: [f64; 2]| c + vec2(q[0] as f32 * k, -(q[1] as f32) * k);
        for q in pts {
            paint.circle_filled(to([q[0] as f64, q[1] as f64]), 1.2, Color32::from_rgb(120, 205, 170));
        }
        let mut line: Vec<Pos2> = m.item.sec.outline().iter().map(|&q| to(q)).collect();
        line.push(line[0]);
        paint.add(Shape::line(line, Stroke::new(2.0_f32, Color32::from_rgb(PICKED[0], PICKED[1], PICKED[2]))));
        let cross = Stroke::new(1.0_f32, p.dim);
        paint.line_segment([c - vec2(6.0, 0.0), c + vec2(6.0, 0.0)], cross);
        paint.line_segment([c - vec2(0.0, 6.0), c + vec2(0.0, 6.0)], cross);
        // scale bar
        let len = super::render::nice(60.0 / k);
        let (x0, y) = (area.left() + 6.0, area.bottom() - 8.0);
        let st = Stroke::new(1.5_f32, p.text);
        paint.line_segment([pos2(x0, y), pos2(x0 + len * k, y)], st);
        let txt = if len >= 1.0 { format!("{len:.0} m") } else { format!("{:.0} cm", len * 100.0) };
        paint.text(pos2(x0 + len * k / 2.0, y - 4.0), Align2::CENTER_BOTTOM, txt, FontId::proportional(11.0), p.text);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

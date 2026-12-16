//! The ribbon: tabs, each with named groups of large buttons for what the program can do.

use super::super::pano::Stereo;
use super::*;
use std::f32::consts::{FRAC_PI_2, FRAC_PI_4};
use crate::processing::catalog::Family;

#[derive(Clone, Copy, PartialEq)]
pub enum Tab {
    Scan,
    View,
    Detect,
    Model,
    Export,
    Pano,
}

impl Tab {
    /// tests: POINTLOOM_TAB=<0..5> picks the tab shown at the start
    pub fn from_env() -> Tab {
        let n = std::env::var("POINTLOOM_TAB").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(0);
        [Tab::Scan, Tab::View, Tab::Detect, Tab::Model, Tab::Export, Tab::Pano][n.min(5)]
    }
}

/// A button with its picture above its name. `on` marks a choice now in effect.
fn big(ui: &mut egui::Ui, p: &Palette, glyph: &str, name: &str, tip: &str, enabled: bool, on: bool) -> bool {
    let colour = if !enabled { p.dim.gamma_multiply(0.55) } else if on { p.on_accent } else { p.text };
    let text = ui.painter().layout_no_wrap(name.to_owned(), FontId::proportional(11.5), colour);
    let size = vec2(text.size().x.max(46.0) + 14.0, 50.0);
    let (r, res) = ui.allocate_exact_size(size, if enabled { Sense::click() } else { Sense::hover() });
    let fill = if on { p.accent } else if enabled && res.hovered() { p.line } else { Color32::TRANSPARENT };
    ui.painter().rect_filled(r, 6.0, fill);
    ui.painter().text(pos2(r.center().x, r.top() + 17.0), Align2::CENTER_CENTER, glyph, FontId::proportional(20.0), colour);
    ui.painter().galley(pos2(r.center().x - text.size().x / 2.0, r.bottom() - 17.0), text, colour);
    let res = if tip.is_empty() { res } else { res.on_hover_text(tip).on_disabled_hover_text(tip) };
    enabled && res.clicked()
}

/// Buttons under one caption, with a line after them.
fn group(ui: &mut egui::Ui, p: &Palette, caption: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing = vec2(2.0, 2.0);
        let width = ui.horizontal(add).response.rect.width();
        let (r, _) = ui.allocate_exact_size(vec2(width, 13.0), Sense::hover());
        ui.painter().text(r.center(), Align2::CENTER_CENTER, caption, FontId::proportional(10.5), p.dim);
    });
    let (r, _) = ui.allocate_exact_size(vec2(13.0, 65.0), Sense::hover());
    ui.painter().vline(r.center().x, r.y_range(), Stroke::new(1.0_f32, p.line));
}

impl App {
    pub(super) fn top_bar(&mut self, ctx: &egui::Context) {
        let p = self.pal();
        egui::TopBottomPanel::top("top").frame(egui::Frame::none().fill(p.bar).inner_margin(egui::Margin::symmetric(14.0, 6.0))).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new(icon::POLYGON).size(21.0).color(p.accent));
                ui.label(RichText::new("Pointloom").font(bold(16.0)));
                ui.add_space(14.0);
                let mut tabs = vec![(Tab::Scan, tr!("Scanare", "Scan")), (Tab::View, tr!("Vizualizare", "View")), (Tab::Detect, tr!("Detecție", "Detection")), (Tab::Model, tr!("Modelare", "Model")), (Tab::Export, tr!("Revit și export", "Revit and export"))];
                if self.pano.count() > 0 {
                    tabs.push((Tab::Pano, tr!("Panorame", "Panoramas")));
                } else if self.tab == Tab::Pano && self.cloud.is_some() {
                    self.tab = Tab::Scan;
                }
                for (tab, name) in tabs {
                    if ui.selectable_label(self.tab == tab, RichText::new(name).size(13.5)).clicked() {
                        self.tab = tab;
                    }
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let i = if self.dark { icon::SUN } else { icon::MOON };
                    if ui.button(i).on_hover_text(tr!("Temă deschisă / închisă", "Light / dark theme")).clicked() {
                        self.dark = !self.dark;
                        self.set_theme(ctx);
                    }
                    let en = crate::i18n::english();
                    if ui.button(if en { "EN" } else { "RO" }).on_hover_text(tr!("Limba: română / engleză", "Language: English / Romanian")).clicked() {
                        crate::i18n::set_english(!en);
                    }
                    ui.add_space(10.0);
                    // Model 3D, Contours, Modelling: the last two share the plan view; right to left here
                    for (mode, name) in [(2, tr!("Modelare", "Modelling")), (1, tr!("Contururi", "Contours")), (0, "Model 3D")] {
                        let now = if self.modelling { 2 } else if self.contours { 1 } else { 0 };
                        let b = egui::Button::new(RichText::new(name).color(if now == mode { p.on_accent } else { p.text })).fill(if now == mode { p.accent } else { p.field });
                        if ui.add(b).clicked() {
                            (self.contours, self.modelling) = (mode == 1, mode == 2);
                            self.pano.open = false;
                        }
                    }
                });
            });
            ui.add_space(3.0);
            egui::ScrollArea::horizontal().show(ui, |ui| {
                ui.horizontal(|ui| match self.tab {
                    Tab::Scan => self.scan_tab(ui, &p),
                    Tab::View => self.view_tab(ui, &p),
                    Tab::Detect => self.detect_tab(ui, &p),
                    Tab::Model => self.model_tab(ui, &p),
                    Tab::Export => self.export_tab(ui, &p),
                    Tab::Pano => self.pano_tab(ui, &p),
                });
            });
        });
    }

    fn scan_tab(&mut self, ui: &mut egui::Ui, p: &Palette) {
        let idle = self.job.is_none();
        group(ui, p, tr!("Scanare", "Scan"), |ui| {
            if big(ui, p, icon::FOLDER_OPEN, tr!("Deschide", "Open"), tr!("LAS, LAZ, E57, RCS, PTS, XYZ, PTX, PLY (Ctrl+O)", "LAS, LAZ, E57, RCS, PTS, XYZ, PTX, PLY (Ctrl+O)"), idle, false) {
                self.open();
            }
        });
        group(ui, p, tr!("Proiect", "Project"), |ui| {
            if big(ui, p, icon::FOLDER, tr!("Deschide proiect", "Open project"), "", idle, false) {
                self.open_project();
            }
            if big(ui, p, icon::FLOPPY_DISK, tr!("Salvează", "Save"), tr!("Lucrul se salvează și singur la fiecare schimbare (Ctrl+S)", "Your work also saves itself on every change (Ctrl+S)"), idle && self.cloud.is_some(), false) {
                self.save_project();
            }
            if let Some((_, n)) = &self.restorable {
                let tip = tr!(format!("{n} elemente din lucrul anterior pe această scanare"), format!("{n} elements of the earlier work on this scan"));
                if big(ui, p, icon::CLOCK_COUNTER_CLOCKWISE, tr!("Recuperează", "Restore"), &tip, idle, false) {
                    self.restore();
                    (self.modelling, self.contours) = (true, false);
                }
            }
        });
    }

    fn view_tab(&mut self, ui: &mut egui::Ui, p: &Palette) {
        let has = self.cloud.is_some();
        group(ui, p, tr!("Vedere", "View"), |ui| {
            if big(ui, p, icon::CORNERS_OUT, tr!("Vezi tot", "Fit all"), "F", has, false) {
                self.scene.cam.fit(self.core[0], self.core[1]);
            }
            for (glyph, name, yaw, pitch) in [(icon::CUBE, tr!("Izometric", "Isometric"), -FRAC_PI_4, 0.6), (icon::ARROW_LINE_DOWN, tr!("De sus", "Top"), 0.0, 1.55), (icon::ARROW_LINE_UP, tr!("Din față", "Front"), 0.0, 0.0), (icon::ARROW_LINE_LEFT, tr!("Din dreapta", "Right"), FRAC_PI_2, 0.0)] {
                if big(ui, p, glyph, name, "", has, false) {
                    (self.scene.cam.yaw, self.scene.cam.pitch) = (yaw, pitch);
                }
            }
            if big(ui, p, icon::PERSPECTIVE, tr!("Perspectivă", "Perspective"), "", has, !self.scene.cam.ortho) {
                self.scene.cam.ortho = !self.scene.cam.ortho;
            }
            if big(ui, p, icon::CUBE_TRANSPARENT, "Section box", tr!("Lucrezi doar în cutie", "Work only inside the box"), has, self.sbox.on) {
                let (lo, hi) = self.model.selected_bounds().filter(|_| self.modelling).unwrap_or((self.core[0], self.core[1]));
                self.sbox.set(!self.sbox.on, lo, hi);
            }
        });
        group(ui, p, tr!("Culoare", "Colour"), |ui| {
            let rgb = self.cloud.as_ref().is_some_and(|c| c.has_rgb);
            for (c, glyph, name) in [(Color::Rgb, icon::PALETTE, "RGB"), (Color::Height, icon::ARROWS_VERTICAL, tr!("Înălțime", "Height")), (Color::Intensity, icon::SUN_DIM, tr!("Intensitate", "Intensity")), (Color::Class, icon::TAG, tr!("Clasificare", "Classes")), (Color::Plain, icon::CIRCLE, tr!("Uniformă", "Uniform"))] {
                if big(ui, p, glyph, name, "", has && (c != Color::Rgb || rgb), self.scene.color == c) {
                    self.scene.color = c;
                }
            }
        });
        group(ui, p, tr!("Straturi", "Layers"), |ui| {
            if big(ui, p, icon::DOTS_NINE, tr!("Puncte", "Points"), "", has, self.scene.points) {
                self.scene.points = !self.scene.points;
            }
            if big(ui, p, icon::POLYGON, tr!("Suprafață", "Surface"), "", self.mesh.is_some(), self.mesh.is_some() && self.scene.mesh) {
                self.scene.mesh = !self.scene.mesh;
            }
            if big(ui, p, icon::GRID_FOUR, tr!("Grilă", "Grid"), "", has, self.scene.grid) {
                self.scene.grid = !self.scene.grid;
            }
            if big(ui, p, icon::SHAPES, tr!("Detectate", "Detected"), tr!("Obiectele detectate, colorate", "The detected objects, coloured"), self.detection.is_some(), self.want_found) {
                self.want_found = !self.want_found;
            }
        });
    }

    fn detect_tab(&mut self, ui: &mut egui::Ui, p: &Palette) {
        let idle = self.job.is_none() && self.cloud.is_some();
        group(ui, p, tr!("Automat", "Automatic"), |ui| {
            if big(ui, p, icon::MAGIC_WAND, tr!("Extrage tot", "Extract all"), tr!("Țevi, pereți, oțel și plăci, una după alta", "Pipes, walls, steel and slabs, one after the other"), idle, false) {
                (self.modelling, self.contours, self.pano.open) = (true, false, false);
                self.extract_all();
            }
            if big(ui, p, icon::CUBE_FOCUS, tr!("Detectează", "Detect"), tr!("Recunoaște pereți, pardoseli, tavane, uși, mobilier și țevi", "Recognises walls, floors, ceilings, doors, furniture and pipes"), idle, false) {
                self.find();
            }
        });
        group(ui, p, tr!("Elemente", "Elements"), |ui| {
            if big(ui, p, icon::PIPE, tr!("Țevi", "Pipes"), tr!("Preia țevile detectate și le potrivește pe puncte", "Takes the detected pipes and fits them on the points"), idle, false) {
                (self.modelling, self.contours, self.pano.open) = (true, false, false);
                self.adopt();
            }
            if big(ui, p, icon::WALL, tr!("Pereți", "Walls"), tr!("Pereți din fețele verticale detectate (detectează întâi)", "Walls from the detected vertical faces (detect first)"), idle && self.detection.is_some(), false) {
                (self.modelling, self.contours, self.pano.open) = (true, false, false);
                if let (Some(d), Some(c)) = (&self.detection, &self.cloud) {
                    let shift = [0, 1, 2].map(|k| d.origin[k] - c.origin[k]);
                    self.model.adopt_walls(&d.objects, shift, d.spacing as f64);
                }
            }
            let family = self.model.family();
            let other = !matches!(family, Family::Pipe | Family::Wall);
            let name: &str = if other { family.name() } else { tr!("Familie", "Family") };
            if big(ui, p, icon::STACK, &name, tr!("Caută în tot norul profilele (sau plăcile) din familia aleasă în fila Modelare", "Looks through the whole scan for the profiles (or slabs) of the family chosen on the Modelling panel"), idle && other, false) {
                (self.modelling, self.contours, self.pano.open) = (true, false, false);
                self.extract_elements();
            }
        });
        group(ui, p, tr!("Suprafață și contur", "Surface and contour"), |ui| {
            if big(ui, p, icon::POLYGON, tr!("Reconstruiește", "Reconstruct"), tr!("Suprafață din puncte", "A surface from the points"), idle, false) {
                (self.modelling, self.contours, self.pano.open) = (false, false, false);
                self.build();
            }
            if big(ui, p, icon::LINE_SEGMENTS, tr!("Contur", "Contour"), tr!("Conturul secțiunii alese în Contururi", "The contour of the section chosen in Contours"), idle && self.contours, false) {
                self.extract();
            }
        });
    }

    fn model_tab(&mut self, ui: &mut egui::Ui, p: &Palette) {
        let idle = self.job.is_none();
        let (one, two, undo) = self.model.picked();
        group(ui, p, tr!("Racorduri", "Fittings"), |ui| {
            if big(ui, p, icon::PLUGS_CONNECTED, tr!("Automat", "Automatic"), tr!("Coturi și teuri unde se întâlnesc țevile", "Elbows and tees where pipes meet"), idle && self.model.pipes() >= 2, false) {
                self.model.auto_join(self.cloud.clone().as_deref());
            }
            if big(ui, p, icon::PLUGS, tr!("Selecția", "Selection"), tr!("Selectează o țeavă, apoi Ctrl+clic pe a doua", "Select one pipe, then Ctrl+click the second"), idle && two, false) {
                self.model.join();
            }
        });
        group(ui, p, tr!("Selecție", "Selection"), |ui| {
            if big(ui, p, icon::SELECTION, tr!("Fereastră", "Window"), "W", self.modelling, self.tool == Tool::Select) {
                self.tool = if self.tool == Tool::Select { Tool::Orbit } else { Tool::Select };
            }
            if big(ui, p, icon::PATH, tr!("Tot traseul", "Whole run"), tr!("Toate țevile legate de cea aleasă", "Every pipe joined to the picked one"), idle && one, false) {
                self.model.pick_run();
            }
            if big(ui, p, icon::TRASH, tr!("Șterge", "Delete"), "Delete", idle && one, false) {
                self.model.delete_picked();
            }
            if big(ui, p, icon::ARROW_COUNTER_CLOCKWISE, tr!("Anulează", "Undo"), "Ctrl+Z", idle && undo, false) {
                self.model.back();
            }
        });
        group(ui, p, tr!("Verificare", "Check"), |ui| {
            if big(ui, p, icon::GIT_DIFF, tr!("Altă familie", "Other family"), tr!("Încearcă HEA, HEB, HEM, IPE, IPN pe grinda sau stâlpul ales", "Tries HEA, HEB, HEM, IPE, IPN on the picked beam or column"), idle && self.model.picked_i_section(), false) {
                if let Some(c) = self.cloud.clone() {
                    self.model.other_family(&c);
                    self.message = self.model.said().to_string();
                }
            }
            if big(ui, p, icon::CROSSHAIR, tr!("Următorul", "Next"), tr!("Următorul element de verificat", "The next element to check"), self.modelling && !self.model.members.is_empty(), false) {
                self.model.next_to_check();
            }
            let on = *self.model.quality_colours();
            if big(ui, p, icon::TRAFFIC_SIGNAL, tr!("Calitate", "Quality"), tr!("Verde bun, galben de verificat, roșu slab", "Green good, amber check, red poor"), !self.model.members.is_empty(), on) {
                *self.model.quality_colours() = !on;
            }
        });
        let has = !self.model.members.is_empty() && self.cloud.is_some();
        group(ui, p, tr!("Precizie (LOA)", "Accuracy (LOA)"), |ui| {
            if big(ui, p, icon::TARGET, tr!("Potrivire fină", "Fine fit"), tr!("Potrivește țevile, pereții și plăcile pe toate punctele lor", "Fits pipes, walls and slabs on all their points"), idle && has, false) {
                if let Some(c) = self.cloud.clone() {
                    self.model.fine_fit(&c);
                    if self.map {
                        self.show_map(true);
                    }
                }
            }
            if big(ui, p, icon::PAINT_BUCKET, tr!("Harta abaterilor", "Deviation map"), tr!("Punctele colorate după distanța până la element", "The points coloured by their distance to the element"), idle && (has || self.map), self.map) {
                self.show_map(!self.map);
            }
            if big(ui, p, icon::TABLE, tr!("Raport", "Report"), tr!("Tabel CSV: abaterea și nivelul LOA pe fiecare element", "A CSV table: deviation and LOA level of each element"), idle && has, false) {
                self.save_report();
            }
        });
        if self.map {
            ui.vertical(|ui| {
                for (c, name) in crate::processing::loa::COLOURS.iter().zip(["≤ 5 mm", "5–15 mm", "15–50 mm"]) {
                    ui.label(RichText::new(format!("■ {name}")).size(11.5).color(Color32::from_rgb(c.1[0], c.1[1], c.1[2])));
                }
                ui.label(RichText::new(tr!("■ fără element", "■ no element")).size(11.5).color(p.dim));
            });
        }
    }

    fn export_tab(&mut self, ui: &mut egui::Ui, p: &Palette) {
        let idle = self.job.is_none();
        let made = idle && !self.model.members.is_empty();
        group(ui, p, "Revit", |ui| {
            let link = self.revit_link.clone();
            let tip = tr!("Deschide Pointloom din butonul din Revit ca să le trimiți direct; în Revit apasă apoi Import", "Start Pointloom from its button in Revit to send directly; then press Import in Revit");
            if big(ui, p, icon::PAPER_PLANE_TILT, tr!("Trimite în Revit", "Send to Revit"), tip, made && link.is_some(), false) {
                if let Some(link) = link {
                    self.message = match self.revit_files(&link) {
                        Ok(_) => tr!(format!("Trimis în Revit: {} elemente. În Revit apasă Pointloom › Importă.", self.model.members.len()), format!("Sent to Revit: {} elements. In Revit press Pointloom › Import.", self.model.members.len())),
                        Err(e) => e,
                    };
                }
            }
            if big(ui, p, icon::FILE_ARROW_DOWN, tr!("Fișier Revit", "Revit file"), tr!("Elemente native, cu scriptul Dynamo alături", "Native elements, with the Dynamo script beside it"), made, false) {
                self.save_revit();
            }
        });
        group(ui, p, "BIM / CAD", |ui| {
            if big(ui, p, icon::BUILDINGS, "IFC", tr!("Elementele modelate și obiectele detectate (Revit, ArchiCAD)", "The modelled elements and the detected objects (Revit, ArchiCAD)"), idle && (made || self.detection.is_some()), false) {
                self.save_ifc();
            }
            if big(ui, p, icon::RULER, "DXF", tr!("Elementele modelate și obiectele detectate, pe straturi", "The modelled elements and the detected objects, on layers"), idle && (made || self.detection.is_some()), false) {
                self.save_dxf();
            }
        });
        group(ui, p, tr!("Suprafața", "The surface"), |ui| {
            for (ext, name, tip) in [("obj", "OBJ", "Blender, 3ds Max, ReCap"), ("ply", "PLY", "MeshLab, CloudCompare"), ("stl", "STL", tr!("Imprimare 3D, CAD", "3D printing, CAD"))] {
                if big(ui, p, icon::EXPORT, name, tip, idle && self.mesh.is_some(), false) {
                    self.save(ext);
                }
            }
        });
    }

    fn pano_tab(&mut self, ui: &mut egui::Ui, p: &Palette) {
        group(ui, p, tr!("Panorama", "Panorama"), |ui| {
            let open = self.pano.open;
            if big(ui, p, icon::GLOBE, if open { tr!("Închide", "Close") } else { tr!("Deschide", "Open") }, tr!("Privește în jur din pozițiile scannerului", "Look around from the scanner's positions"), self.cloud.is_some(), open) {
                self.pano.open = !open;
            }
        });
        group(ui, p, tr!("Clic", "Click"), |ui| {
            use super::super::pano::Tool;
            for (tool, glyph, name, tip) in [
                (Tool::Look, icon::HAND, tr!("Privește", "Look"), tr!("Trage ca să privești în jur", "Drag to look around")),
                (Tool::Measure, icon::RULER, tr!("Măsoară", "Measure"), tr!("Distanța dintre două puncte, din adâncimile scannerului", "The distance between two points, from the scanner's depths")),
                (Tool::Place, icon::CURSOR_CLICK, tr!("Plasează", "Place"), tr!("Pune elementul ales în catalog pe punctul pe care dai clic", "Puts the element chosen in the catalogue on the point you click")),
            ] {
                if big(ui, p, glyph, name, tip, tool == Tool::Look || self.pano.has_depth(), self.pano.tool == tool) {
                    self.pano.tool = tool;
                    self.pano.open = true;
                }
            }
        });
        group(ui, p, tr!("Puncte", "Points"), |ui| {
            let ready = self.job.is_none() && self.pano.has_depth();
            if big(ui, p, icon::EXPORT, "PLY", tr!("Norul de puncte colorat din adâncimile panoramelor", "A coloured point cloud from the panoramas' depths"), ready, false) {
                self.save_pano_points();
            }
        });
        group(ui, p, "Stereo", |ui| {
            let depth = self.pano.has_depth();
            for (mode, glyph, name, tip) in [
                (Stereo::Off, icon::EYE, "2D", ""),
                (Stereo::Anaglyph, icon::EYEGLASSES, tr!("Roșu-cyan", "Red-cyan"), tr!("Pentru ochelari roșu-cyan", "For red-cyan glasses")),
                (Stereo::SideBySide, icon::COLUMNS, tr!("Alăturat", "Side by side"), tr!("Imaginea pentru fiecare ochi, una lângă alta", "A picture for each eye, side by side")),
            ] {
                if big(ui, p, glyph, name, tip, mode == Stereo::Off || depth, self.pano.stereo == mode) {
                    self.pano.stereo = mode;
                    self.pano.open = true;
                }
            }
        });
    }
}

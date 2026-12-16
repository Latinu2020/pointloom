//! Graphite and one accent, in a dark and a light version.
use eframe::egui::{self, Color32, FontData, FontDefinitions, FontFamily, FontId, Rounding, Stroke, TextStyle};

#[derive(Clone, Copy)]
pub struct Palette {
    pub dark: bool,
    pub bar: Color32,
    pub panel: Color32,
    pub field: Color32,
    /// the cards the side panels are grouped in
    pub card: Color32,
    pub line: Color32,
    pub text: Color32,
    pub dim: Color32,
    pub accent: Color32,
    pub on_accent: Color32,
    pub bad: Color32,
    /// bottom and top of the 3D background
    pub sky: [[f32; 3]; 2],
}

pub fn palette(dark: bool) -> Palette {
    let c = |v: u32| Color32::from_rgb((v >> 16) as u8, (v >> 8) as u8, v as u8);
    if dark {
        Palette {
            dark,
            bar: c(0x15181B),
            panel: c(0x1C2024),
            field: c(0x282D33),
            card: c(0x23282D),
            line: c(0x3A4149),
            text: c(0xE4E8EB),
            dim: c(0x8E979F),
            accent: c(0x35B59B),
            on_accent: c(0x06251F),
            bad: c(0xF0776C),
            sky: [[0.165, 0.185, 0.205], [0.075, 0.085, 0.098]],
        }
    } else {
        Palette {
            dark,
            bar: c(0xFFFFFF),
            panel: c(0xF0F2F4),
            field: c(0xE9ECEF),
            card: c(0xFFFFFF),
            line: c(0xD8DDE2),
            text: c(0x1D2429),
            dim: c(0x66717A),
            accent: c(0x0E8570),
            on_accent: c(0xFFFFFF),
            bad: c(0xC0392B),
            sky: [[0.955, 0.960, 0.965], [0.800, 0.835, 0.865]],
        }
    }
}

pub fn fonts(ctx: &egui::Context) {
    let mut f = FontDefinitions::default();
    // the Windows interface font; elsewhere egui's own
    for (name, file) in [("ui", "segoeui.ttf"), ("bold", "seguisb.ttf")] {
        if let Ok(data) = std::fs::read(format!("C:/Windows/Fonts/{file}")) {
            f.font_data.insert(name.into(), FontData::from_owned(data));
        }
    }
    let mut bold = f.families[&FontFamily::Proportional].clone();
    if f.font_data.contains_key("ui") {
        f.families.get_mut(&FontFamily::Proportional).unwrap().insert(0, "ui".into());
    }
    if f.font_data.contains_key("bold") {
        bold.insert(0, "bold".into());
    }
    f.families.insert(FontFamily::Name("bold".into()), bold);
    egui_phosphor::add_to_fonts(&mut f, egui_phosphor::Variant::Regular);
    // the icons in the bold family as well
    f.families.get_mut(&FontFamily::Name("bold".into())).unwrap().insert(1, "phosphor".into());
    ctx.set_fonts(f);
}

/// Opens a card with `text` as its title, closing the one before; the card is drawn under what goes in it once
/// `gap` or `end_card` closes it.
pub fn title(ui: &mut egui::Ui, text: &str) {
    end_card(ui);
    let at = (ui.painter().add(egui::Shape::Noop), ui.cursor().top());
    ui.data_mut(|d| d.insert_temp(egui::Id::new("card"), Some(at)));
    ui.label(egui::RichText::new(text).font(bold(14.5)));
    ui.add_space(1.0);
}

/// Closes the open card, if any.
pub fn end_card(ui: &mut egui::Ui) {
    let Some(Some((shape, top))) = ui.data_mut(|d| d.remove_temp::<Option<(egui::layers::ShapeIdx, f32)>>(egui::Id::new("card"))) else { return };
    let p = palette(ui.visuals().dark_mode);
    let r = ui.max_rect();
    let rect = egui::Rect::from_min_max(egui::pos2(r.left() - 10.0, top - 10.0), egui::pos2(r.right() + 10.0, ui.min_rect().bottom() + 10.0));
    ui.painter().set(shape, egui::epaint::RectShape::new(rect, 8.0, p.card, Stroke::new(1.0_f32, p.line)));
}

/// Closes the open card and leaves room before the next one.
pub fn gap(ui: &mut egui::Ui) {
    end_card(ui);
    ui.add_space(22.0);
}

pub fn bold(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("bold".into()))
}

pub fn apply(ctx: &egui::Context, p: &Palette) {
    let mut v = if p.dark { egui::Visuals::dark() } else { egui::Visuals::light() };
    v.override_text_color = Some(p.text);
    v.panel_fill = p.panel;
    v.window_fill = p.panel;
    v.window_stroke = Stroke::new(1.0_f32, p.line);
    v.window_rounding = Rounding::same(8.0);
    v.menu_rounding = Rounding::same(8.0);
    v.extreme_bg_color = p.field;
    v.faint_bg_color = p.field;
    v.selection.bg_fill = p.accent;
    v.selection.stroke = Stroke::new(1.0_f32, p.on_accent);
    v.slider_trailing_fill = true;
    v.handle_shape = egui::style::HandleShape::Rect { aspect_ratio: 0.45 };
    let w = &mut v.widgets;
    for s in [&mut w.noninteractive, &mut w.inactive, &mut w.hovered, &mut w.active, &mut w.open] {
        s.rounding = Rounding::same(5.0);
        s.expansion = 0.0;
        s.bg_fill = p.field;
        s.weak_bg_fill = p.field;
        s.bg_stroke = Stroke::NONE;
        s.fg_stroke = Stroke::new(1.4_f32, p.text);
    }
    w.noninteractive.bg_stroke = Stroke::new(1.0_f32, p.line);
    w.inactive.bg_stroke = Stroke::new(1.0_f32, p.line);
    w.inactive.bg_fill = p.line;
    w.hovered.weak_bg_fill = p.line;
    w.hovered.bg_stroke = Stroke::new(1.0_f32, p.accent);
    w.active.bg_stroke = Stroke::new(1.0_f32, p.accent);
    ctx.set_visuals(v);
    let mut s = (*ctx.style()).clone();
    s.spacing.item_spacing = egui::vec2(8.0, 5.0);
    s.spacing.button_padding = egui::vec2(10.0, 5.0);
    s.spacing.interact_size.y = 23.0;
    for (t, size) in [(TextStyle::Body, 13.5), (TextStyle::Button, 13.5), (TextStyle::Small, 11.5), (TextStyle::Heading, 17.0)] {
        s.text_styles.insert(t, FontId::proportional(size));
    }
    ctx.set_style(s);
}

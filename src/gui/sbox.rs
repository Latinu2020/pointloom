//! The section box, as in Revit: a box around part of the scan with an arrow on each face. Only the points inside it
//! are drawn, picked and used to fit elements, so nearby clutter stays out of the way.

use eframe::egui::{self, vec2, Color32, Pos2, Shape, Stroke};

#[derive(Default)]
pub struct SectionBox {
    pub on: bool,
    pub lo: [f32; 3],
    pub hi: [f32; 3],
    /// the face being dragged: 2 x axis + (0 low side, 1 high side)
    grab: Option<usize>,
    /// drawn over the 3D view once it is painted
    pub shapes: Vec<Shape>,
}

impl SectionBox {
    /// Turns the box on around `lo`..`hi`, or off.
    pub fn set(&mut self, on: bool, lo: [f32; 3], hi: [f32; 3]) {
        (self.on, self.lo, self.hi, self.grab) = (on, lo, hi, None);
    }

    /// The bounds the renderer clips to: everything when the box is off.
    pub fn clip(&self) -> [[f32; 3]; 2] {
        if self.on {
            [self.lo, self.hi]
        } else {
            [[f32::MIN; 3], [f32::MAX; 3]]
        }
    }

    /// The box edges and face arrows; dragging an arrow moves that face. True while an arrow is held.
    pub fn ui(&mut self, ui: &egui::Ui, r: &egui::Response, proj: &dyn Fn([f64; 3]) -> Option<Pos2>) -> bool {
        self.shapes.clear();
        if !self.on {
            self.grab = None;
            return false;
        }
        let (lo, hi) = (self.lo.map(|c| c as f64), self.hi.map(|c| c as f64));
        let corner = |i: usize| [0, 1, 2].map(|k| if i >> k & 1 == 1 { hi[k] } else { lo[k] });
        let edge = Stroke::new(1.5_f32, Color32::from_rgb(90, 170, 255));
        for i in 0..8usize {
            for k in 0..3 {
                let j = i | 1 << k;
                if j != i {
                    if let (Some(a), Some(b)) = (proj(corner(i)), proj(corner(j))) {
                        self.shapes.push(Shape::line_segment([a, b], edge));
                    }
                }
            }
        }
        let mid = [0, 1, 2].map(|k| (lo[k] + hi[k]) / 2.0);
        // each face: its centre on the screen, the outward direction there and pixels per metre along it
        let faces: Vec<Option<(Pos2, egui::Vec2, egui::Vec2)>> = (0..6)
            .map(|f| {
                let (k, high) = (f / 2, f % 2 == 1);
                let mut c = mid;
                c[k] = if high { hi[k] } else { lo[k] };
                let mut e = c;
                e[k] += if high { 0.1 } else { -0.1 };
                let (a, b) = (proj(c)?, proj(e)?);
                let out = (b - a) / 0.1;
                (out.length() > 2.0).then(|| (a, out.normalized(), out))
            })
            .collect();
        let grip = |f: usize| faces[f].map(|(a, d, _)| a + d * 26.0);
        let press = ui.input(|i| i.pointer.press_origin());
        if r.drag_started_by(egui::PointerButton::Primary) {
            self.grab = press.and_then(|p| (0..6).find(|&f| grip(f).is_some_and(|g| (g - p).length() < 14.0)));
        }
        if let (Some(f), Some((_, _, out))) = (self.grab, self.grab.and_then(|f| faces[f])) {
            // metres the face moves outward
            let t = r.drag_delta().dot(out) / out.length_sq();
            let k = f / 2;
            if f % 2 == 1 {
                self.hi[k] = (self.hi[k] + t).max(self.lo[k] + 0.05);
            } else {
                self.lo[k] = (self.lo[k] - t).min(self.hi[k] - 0.05);
            }
            if !r.dragged() {
                self.grab = None;
            }
        }
        let hover = r.hover_pos();
        for f in 0..6 {
            let Some((a, d, _)) = faces[f] else { continue };
            let g = a + d * 26.0;
            let hot = self.grab == Some(f) || hover.is_some_and(|h| (g - h).length() < 14.0);
            let col = if hot { Color32::from_rgb(140, 200, 255) } else { Color32::from_rgb(40, 120, 235) };
            let side = vec2(-d.y, d.x) * 8.0;
            self.shapes.push(Shape::convex_polygon(vec![g + d * 12.0, g + side, g - side], col, Stroke::new(1.0_f32, Color32::WHITE)));
            self.shapes.push(Shape::convex_polygon(vec![g - d * 12.0, g + side, g - side], col.gamma_multiply(0.6), Stroke::new(1.0_f32, Color32::WHITE)));
        }
        self.grab.is_some()
    }
}

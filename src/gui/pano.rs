//! The panoramas of an InfiPoints project: at each scanner position six square pictures, the faces of a cube, seen
//! from inside it. Drawn as textured triangles, so no shader is needed.

use eframe::egui::{self, pos2, vec2, Color32, Rect, Sense};
use std::path::{Path, PathBuf};

const FACES: [&str; 6] = ["f", "r", "b", "l", "u", "d"];
/// Each face's centre, right and up, in (right, ahead, up) coordinates.
const CUBE: [[[f32; 3]; 3]; 6] = [
    [[0., 1., 0.], [1., 0., 0.], [0., 0., 1.]],
    [[1., 0., 0.], [0., -1., 0.], [0., 0., 1.]],
    [[0., -1., 0.], [-1., 0., 0.], [0., 0., 1.]],
    [[-1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    [[0., 0., 1.], [1., 0., 0.], [0., -1., 0.]],
    [[0., 0., -1.], [1., 0., 0.], [0., 1., 0.]],
];
/// Pieces per side of a face: enough that the straight-sided triangles do not bend the picture.
const N: usize = 16;

#[derive(Default)]
pub struct Pano {
    stations: Vec<PathBuf>,
    at: usize,
    /// loaded faces of station `at`
    faces: Vec<egui::TextureHandle>,
    pub open: bool,
    yaw: f32,
    pitch: f32,
    fov: f32,
}

/// The station folders of the project `scan` belongs to (`<project>/Index/Grid.pts` has `<project>/pano/panos/<n>`).
fn stations(scan: &Path) -> Vec<PathBuf> {
    let Some(panos) = scan.parent().and_then(Path::parent).map(|p| p.join("pano").join("panos")) else { return Vec::new() };
    let mut found: Vec<PathBuf> = std::fs::read_dir(panos).into_iter().flatten().flatten().map(|e| e.path()).filter(|d| FACES.iter().all(|f| d.join(format!("pano_{f}.png")).is_file())).collect();
    found.sort_by_key(|d| d.file_name().and_then(|n| n.to_str()).and_then(|n| n.parse::<u32>().ok()));
    found
}

impl Pano {
    pub fn new(scans: &[PathBuf]) -> Pano {
        Pano { stations: scans.iter().flat_map(|s| stations(s)).collect(), fov: 90.0, ..Default::default() }
    }

    pub fn look(&mut self, angles: &str) {
        let mut v = angles.split(',').filter_map(|a| a.parse().ok());
        (self.yaw, self.pitch) = (v.next().unwrap_or(0.0), v.next().unwrap_or(0.0));
        self.open = !self.stations.is_empty();
    }

    pub fn count(&self) -> usize {
        self.stations.len()
    }

    fn load(&mut self, ctx: &egui::Context) -> Result<(), String> {
        for f in FACES {
            let path = self.stations[self.at].join(format!("pano_{f}.png"));
            let img = image::open(&path).map_err(|e| format!("{}: {e}", path.display()))?.to_rgb8();
            let size = [img.width() as usize, img.height() as usize];
            self.faces.push(ctx.load_texture(format!("pano_{f}"), egui::ColorImage::from_rgb(size, &img), egui::TextureOptions::LINEAR));
        }
        Ok(())
    }

    /// The panorama over the whole of `ui`, with the buttons for the positions. An error message when it cannot be read.
    pub fn show(&mut self, ui: &mut egui::Ui) -> Result<(), String> {
        if self.faces.is_empty() {
            self.load(ui.ctx()).inspect_err(|_| self.open = false)?;
        }
        let (rect, r) = ui.allocate_exact_size(ui.available_size(), Sense::drag());
        // drag to look around, as if pulling the picture; wheel to zoom
        let focal = rect.width() / 2.0 / (self.fov.to_radians() / 2.0).tan();
        self.yaw -= r.drag_delta().x / focal;
        self.pitch = (self.pitch + r.drag_delta().y / focal).clamp(-1.55, 1.55);
        if r.hovered() {
            self.fov = (self.fov - ui.input(|i| i.smooth_scroll_delta.y) * 0.1).clamp(30.0, 110.0);
        }
        let ((sy, cy), (sp, cp)) = (self.yaw.sin_cos(), self.pitch.sin_cos());
        let ahead = [cp * sy, cp * cy, sp];
        let right = [cy, -sy, 0.0];
        let up = [-sp * sy, -sp * cy, cp];
        let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, Color32::BLACK);
        for ([c, u, v], tex) in CUBE.iter().zip(&self.faces) {
            let mut mesh = egui::Mesh::with_texture(tex.id());
            let mut seen = Vec::new();
            for j in 0..=N {
                for i in 0..=N {
                    let (s, t) = (i as f32 / N as f32, j as f32 / N as f32);
                    let p = [0, 1, 2].map(|k| c[k] + u[k] * (2.0 * s - 1.0) + v[k] * (1.0 - 2.0 * t));
                    let z = dot(p, ahead);
                    seen.push(z > 0.1);
                    let z = z.max(0.1);
                    mesh.vertices.push(egui::epaint::Vertex { pos: rect.center() + vec2(dot(p, right), -dot(p, up)) * focal / z, uv: pos2(s, t), color: Color32::WHITE });
                }
            }
            for j in 0..N {
                for i in 0..N {
                    let a = j * (N + 1) + i;
                    for tri in [[a, a + 1, a + N + 1], [a + 1, a + N + 2, a + N + 1]] {
                        if tri.iter().all(|&k| seen[k]) {
                            mesh.indices.extend(tri.map(|k| k as u32));
                        }
                    }
                }
            }
            painter.add(egui::Shape::mesh(mesh));
        }
        let mut go = None;
        ui.allocate_new_ui(egui::UiBuilder::new().max_rect(Rect::from_min_size(rect.min + vec2(12.0, 12.0), vec2(rect.width() - 24.0, 30.0))), |ui| {
            ui.horizontal(|ui| {
                if ui.button(tr!("Închide panorama", "Close panorama")).clicked() {
                    self.open = false;
                }
                for i in 0..self.stations.len() {
                    if ui.selectable_label(i == self.at, tr!(format!("Poziția {}", i + 1), format!("Position {}", i + 1))).clicked() {
                        go = Some(i);
                    }
                }
            });
        });
        if let Some(i) = go.filter(|&i| i != self.at) {
            self.at = i;
            self.faces.clear();
        }
        Ok(())
    }
}

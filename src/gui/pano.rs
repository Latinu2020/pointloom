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
/// Pieces per side in stereo, where each corner also gets its own distance.
const FINE: usize = 80;
/// Half the distance between the eyes (m).
const EYE: f32 = 0.032;
/// Distance (m) given to where the scanner saw nothing.
const FAR: f32 = 60.0;

#[derive(Default, Clone, Copy, PartialEq)]
pub enum Stereo {
    #[default]
    Off,
    /// red-cyan glasses
    Anaglyph,
    /// left and right pictures side by side, for a viewer or a phone headset
    SideBySide,
}

#[derive(Default)]
pub struct Pano {
    stations: Vec<PathBuf>,
    at: usize,
    /// loaded faces of station `at`
    faces: Vec<egui::TextureHandle>,
    pub open: bool,
    pub stereo: Stereo,
    /// distance (m) along each ray for station `at`, per face, on the `FINE` grid; empty when the project has none
    depth: Vec<Vec<f32>>,
    yaw: f32,
    pitch: f32,
    fov: f32,
}

/// Where the pixel at `row`, `col` of a face's picture is in its distance file: InfiPoints stores each face's
/// distances turned or mirrored its own way (found by laying them on the scan of the same project, both stations).
fn stored(face: usize, side: usize, row: usize, col: usize) -> usize {
    let (r, c) = match face {
        0 | 4 => (col, row),
        1 => (row, side - 1 - col),
        3 => (side - 1 - row, col),
        _ => (side - 1 - col, side - 1 - row),
    };
    r * side + c
}

/// A `pano_*.dist` file (a square of f32, the distance along each pixel's ray, 0 where nothing was seen) sampled on
/// the corners of the `FINE` grid, upright as the picture.
fn depths(path: &Path, face: usize) -> Option<Vec<f32>> {
    let data = std::fs::read(path).ok()?;
    let side = ((data.len() / 4) as f64).sqrt() as usize;
    if side == 0 || side * side * 4 != data.len() {
        return None;
    }
    let at = |i: usize| (i * side / FINE).min(side - 1);
    Some(
        (0..=FINE)
            .flat_map(|j| (0..=FINE).map(move |i| stored(face, side, at(j), at(i)) * 4))
            .map(|k| f32::from_le_bytes([data[k], data[k + 1], data[k + 2], data[k + 3]]))
            .map(|d| if d > 0.0 { d.min(FAR) } else { FAR })
            .collect(),
    )
}

/// Writes every station's depth faces as a coloured point cloud (binary PLY), in the scan's coordinates. Each
/// pixel's distance runs along its own ray; pixels where nothing was seen (0) are left out. Returns the points.
pub fn export_ply(stations: &[PathBuf], out: &Path) -> Result<usize, String> {
    let mut data = Vec::new();
    for dir in stations {
        let read = |name: &str| std::fs::read(dir.join(name)).map_err(|e| format!("{}: {e}", dir.join(name).display()));
        let pos = read("pos")?;
        if pos.len() != 24 {
            return Err(format!("{}: pos", dir.display()));
        }
        let at: [f64; 3] = std::array::from_fn(|k| f64::from_le_bytes(std::array::from_fn(|b| pos[k * 8 + b])));
        for (face, (f, [c, u, v])) in FACES.iter().zip(CUBE).enumerate() {
            let path = dir.join(format!("pano_{f}.png"));
            let img = image::open(&path).map_err(|e| format!("{}: {e}", path.display()))?.to_rgb8();
            let dist = read(&format!("pano_{f}.dist"))?;
            let side = img.width() as usize;
            if img.height() as usize != side || dist.len() != side * side * 4 {
                return Err(format!("{}: pano_{f}.dist", dir.display()));
            }
            for (i, rgb) in img.pixels().enumerate() {
                let d = &dist[stored(face, side, i / side, i % side) * 4..];
                let d = f32::from_le_bytes([d[0], d[1], d[2], d[3]]);
                if !(d > 0.0 && d.is_finite()) {
                    continue;
                }
                let (s, t) = (((i % side) as f32 + 0.5) / side as f32, ((i / side) as f32 + 0.5) / side as f32);
                let p = [0, 1, 2].map(|k| c[k] + u[k] * (2.0 * s - 1.0) + v[k] * (1.0 - 2.0 * t));
                let reach = d / p.iter().map(|a| a * a).sum::<f32>().sqrt();
                for k in 0..3 {
                    data.extend_from_slice(&(at[k] + (p[k] * reach) as f64).to_le_bytes());
                }
                data.extend_from_slice(&rgb.0);
            }
        }
    }
    let points = data.len() / 27;
    let head = format!("ply\nformat binary_little_endian 1.0\nelement vertex {points}\nproperty double x\nproperty double y\nproperty double z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n");
    let mut all = head.into_bytes();
    all.append(&mut data);
    std::fs::write(out, all).map_err(|e| format!("{}: {e}", out.display()))?;
    Ok(points)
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
        self.stereo = match v.next() {
            Some(x) if x == 1.0 => Stereo::Anaglyph,
            Some(x) if x == 2.0 => Stereo::SideBySide,
            _ => Stereo::Off,
        };
        self.open = !self.stations.is_empty();
    }

    pub fn stations(&self) -> &[PathBuf] {
        &self.stations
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
        self.depth = FACES.iter().enumerate().filter_map(|(k, f)| depths(&self.stations[self.at].join(format!("pano_{f}.dist")), k)).collect();
        if self.depth.len() != FACES.len() {
            self.depth.clear();
        }
        Ok(())
    }

    pub fn has_depth(&self) -> bool {
        !self.stations.is_empty() && self.stations.iter().all(|d| FACES.iter().all(|f| d.join(format!("pano_{f}.dist")).is_file()))
    }

    /// The six faces seen from `eye` (m to the right of the scanner), into `rect`, coloured through `tint`.
    fn draw(&self, painter: &egui::Painter, rect: Rect, focal: f32, eye: f32, tint: Color32) {
        let ((sy, cy), (sp, cp)) = (self.yaw.sin_cos(), self.pitch.sin_cos());
        let ahead = [cp * sy, cp * cy, sp];
        let right = [cy, -sy, 0.0];
        let up = [-sp * sy, -sp * cy, cp];
        let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        // from the scanner itself the distances do not matter; from an eye beside it they give the depth
        let deep = eye != 0.0 && !self.depth.is_empty();
        let n = if deep { FINE } else { N };
        // no depth buffer: the triangles are painted far to near
        let mut tris: Vec<(f32, usize, [u32; 3])> = Vec::new();
        let mut meshes: Vec<egui::Mesh> = self.faces.iter().map(|t| egui::Mesh::with_texture(t.id())).collect();
        for (face, ([c, u, v], mesh)) in CUBE.iter().zip(&mut meshes).enumerate() {
            let mut far = Vec::with_capacity((n + 1) * (n + 1));
            for j in 0..=n {
                for i in 0..=n {
                    let (s, t) = (i as f32 / n as f32, j as f32 / n as f32);
                    let mut p = [0, 1, 2].map(|k| c[k] + u[k] * (2.0 * s - 1.0) + v[k] * (1.0 - 2.0 * t));
                    if deep {
                        let d = self.depth[face][j * (n + 1) + i] / dot(p, p).sqrt();
                        p = [0, 1, 2].map(|k| p[k] * d - right[k] * eye);
                    }
                    let z = dot(p, ahead);
                    far.push(if z > 0.1 { z } else { f32::NAN });
                    let z = z.max(0.1);
                    mesh.vertices.push(egui::epaint::Vertex { pos: rect.center() + vec2(dot(p, right), -dot(p, up)) * focal / z, uv: pos2(s, t), color: tint });
                }
            }
            for j in 0..n {
                for i in 0..n {
                    let a = j * (n + 1) + i;
                    for tri in [[a, a + 1, a + n + 1], [a + 1, a + n + 2, a + n + 1]] {
                        let z = tri.iter().map(|&k| far[k]).sum::<f32>();
                        // those wholly off one side of the picture cost the same as seen ones: leave them out
                        let at = tri.map(|k| mesh.vertices[k].pos);
                        let off = at.iter().all(|p| p.x < rect.left()) || at.iter().all(|p| p.x > rect.right()) || at.iter().all(|p| p.y < rect.top()) || at.iter().all(|p| p.y > rect.bottom());
                        if !z.is_nan() && !off {
                            tris.push((z, face, tri.map(|k| k as u32)));
                        }
                    }
                }
            }
        }
        if deep {
            tris.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        }
        // one mesh for every run of triangles of the same face
        let mut at = 0;
        while at < tris.len() {
            let face = tris[at].1;
            let run = tris[at..].iter().take_while(|t| t.1 == face).count();
            let source = &meshes[face];
            let mut mesh = egui::Mesh::with_texture(source.texture_id);
            for t in &tris[at..at + run] {
                for k in t.2 {
                    mesh.indices.push(mesh.vertices.len() as u32);
                    mesh.vertices.push(source.vertices[k as usize]);
                }
            }
            painter.add(egui::Shape::mesh(mesh));
            at += run;
        }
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
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, Color32::BLACK);
        match self.stereo {
            Stereo::Off => self.draw(&painter, rect, focal, 0.0, Color32::WHITE),
            Stereo::Anaglyph => {
                // red for the left eye, then green and blue for the right one, added on top
                self.draw(&painter, rect, focal, -EYE, Color32::from_rgb(255, 0, 0));
                self.draw(&painter, rect, focal, EYE, Color32::from_rgba_premultiplied(0, 255, 255, 0));
            }
            Stereo::SideBySide => {
                let half = vec2(rect.width() / 2.0, rect.height());
                for (eye, x) in [(-EYE, 0.0), (EYE, half.x)] {
                    let r = Rect::from_min_size(rect.min + vec2(x, 0.0), half);
                    self.draw(&ui.painter_at(r), r, focal / 2.0, eye, Color32::WHITE);
                }
            }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_face_has_its_own_storage_order() {
        // the pixel in the first row, second column of a 3 x 3 face
        assert_eq!([0, 1, 2, 3, 4, 5].map(|f| stored(f, 3, 0, 1)), [3, 1, 5, 7, 3, 5]);
    }

    #[test]
    fn depth_faces_become_points_around_the_scanner() {
        let dir = std::env::temp_dir().join(format!("pointloom_pano_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let pos: Vec<u8> = [10.0f64, 20.0, 30.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        std::fs::write(dir.join("pos"), pos).unwrap();
        for f in FACES {
            image::RgbImage::new(1, 1).save(dir.join(format!("pano_{f}.png"))).unwrap();
            // only the face ahead saw something, 2 m away
            std::fs::write(dir.join(format!("pano_{f}.dist")), (if f == "f" { 2.0f32 } else { 0.0 }).to_le_bytes()).unwrap();
        }
        let out = dir.join("out.ply");
        assert_eq!(export_ply(&[dir.clone()], &out), Ok(1));
        let data = std::fs::read(&out).unwrap();
        let end = data.windows(11).position(|w| w == b"end_header\n").unwrap() + 11;
        let y = f64::from_le_bytes(data[end + 8..end + 16].try_into().unwrap());
        assert!((y - 22.0).abs() < 1e-9, "{y}");
        std::fs::remove_dir_all(dir).unwrap();
    }
}

//! The window: the scan and the reconstruction on the left, the 3D view in the middle, the display on the right.
use super::render::{nice, turbo, Camera, Color, Renderer, Scene};
use super::theme::{self, bold, end_card, gap, title, Palette};
use super::plan::PlanView;
use crate::processing::{contour, detect, dxf, ifc, export::export, reconstruct, Cloud, Detection, Kind, Mesh, Params, Quality, Surface};
use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Key, RichText, Sense, Stroke};
use egui_phosphor::regular as icon;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// A stage of the chained extraction.
/// What a plain left drag does in the 3D view.
#[derive(Clone, Copy, PartialEq)]
enum Tool {
    Orbit,
    Pan,
    /// a selection window over the modelled elements (Modelling only)
    Select,
}

/// The bar of tabs and buttons above the window.
#[path = "ribbon.rs"]
mod ribbon;

#[derive(Clone, Copy, PartialEq)]
enum Stage {
    Pipes,
    Walls,
    Steel,
    Slabs,
}

enum Done {
    Cloud(Cloud),
    Mesh(Mesh, f32, f32),
    Saved(PathBuf),
    Found(Detection),
    /// elements found in a batch
    Members(Vec<crate::processing::fit::Member>),
    Contours(contour::Output),
}

/// Work on another thread.
struct Job {
    cancel: Arc<AtomicBool>,
    state: Arc<Mutex<(f32, String)>>,
    rx: Receiver<anyhow::Result<Done>>,
}

pub struct App {
    files: Vec<PathBuf>,
    /// started by the Pointloom button in Revit: "Send to Revit" writes this file, its Import button reads it
    revit_link: Option<PathBuf>,
    /// the work last written to `revit_link`, so it is written again only when it changed
    revit_sent: String,
    cloud: Option<Arc<Cloud>>,
    mesh: Option<Arc<Mesh>>,
    /// cell (m) and time (s) of the last reconstruction
    info: (f32, f32),
    params: Params,
    auto_cell: bool,
    job: Option<Job>,
    message: String,
    failed: bool,
    dark: bool,
    scene: Scene,
    cutting: bool,
    plan: PlanView,
    /// the Modelling tab: catalogue elements placed in the 3D view
    modelling: bool,
    model: super::model::Modeller,
    sbox: super::sbox::SectionBox,
    /// a project opened from a file, applied once its scans are loaded
    project: Option<String>,
    /// the modelling tab asked for the detected pipes while the detection was still to run
    adopt_pending: bool,
    /// the slabs were asked for while the detection was still to run
    slabs_pending: bool,
    /// stages of a chained extraction still to run: pipes, steel, walls, slabs (taken from the back); walls come after
    /// steel, or the steel search would skip the profiles standing in them
    chain: Vec<Stage>,
    /// how many elements the chain started with
    chain_from: Option<usize>,
    /// where a selection window (Shift + drag, or the window tool, in Modelling) was started
    window: Option<(egui::Pos2, egui::Pos2)>,
    /// what a left drag does in the 3D view
    tool: Tool,
    /// the window is too narrow: the side panels are hidden so the 3D view keeps some room
    focus_mode: bool,
    /// the work saved by itself the last time this scan was open, and how many elements it has: taken back only on request
    restorable: Option<(String, usize)>,
    /// when the work was last saved by itself, and what was written
    autosaved: (f64, String),
    /// what the renderer holds of the modelled elements
    solids: Vec<super::render::Solid>,
    /// the contour window instead of the 3D view
    contours: bool,
    detection: Option<Detection>,
    /// which kinds of objects go into the DXF
    export_kinds: [bool; Kind::ALL.len()],
    /// the preview shows the detected objects
    want_found: bool,
    /// the scan is shown coloured by its deviation from the elements
    map: bool,
    shown_found: bool,
    /// the box the view is framed on
    core: [[f32; 3]; 2],
    renderer: Arc<Mutex<Renderer>>,
    /// tests: POINTLOOM_SHOT=<file.ppm> saves a picture of the window when it is idle, then closes it
    shot: Option<(PathBuf, u32)>,
    pano: super::pano::Pano,
    /// the ribbon tab shown
    tab: ribbon::Tab,
    frame_ms: Vec<f32>,
    _all: bool,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, files: Vec<PathBuf>, revit_link: Option<PathBuf>) -> Self {
        theme::fonts(&cc.egui_ctx);
        let mut app = App {
            files: Vec::new(),
            revit_link,
            revit_sent: String::new(),
            cloud: None,
            mesh: None,
            info: (0.0, 0.0),
            params: Params::default(),
            auto_cell: true,
            job: None,
            message: tr!("Deschide o scanare LAS, LAZ, E57, RCS…", "Open a LAS, LAZ, E57, RCS… scan").into(),
            failed: false,
            dark: std::env::var_os("POINTLOOM_LIGHT").is_none(),
            scene: Scene {
                cam: Camera { yaw: -0.7, pitch: 0.45, dist: 10.0, target: Default::default(), ortho: false },
                min: [-5.0; 3],
                max: [5.0; 3],
                points: true,
                mesh: true,
                wire: false,
                grid: true,
                color: Color::Height,
                point_size: 2.0,
                share: 1.0,
                cut: [f32::MIN, f32::MAX],
                clip: [[f32::MIN; 3], [f32::MAX; 3]],
                gain: 1.0,
                heights: [0.0, 1.0],
                relief: 1.0,
                sky: [[0.0; 3]; 2],
                ink: [0.0; 3],
            },
            cutting: false,
            plan: PlanView::default(),
            modelling: false,
            model: Default::default(),
            sbox: Default::default(),
            project: None,
            adopt_pending: false,
            slabs_pending: false,
            restorable: None,
            window: None,
            tool: Tool::Orbit,
            focus_mode: false,
            chain: Vec::new(),
            chain_from: None,
            autosaved: (0.0, String::new()),
            solids: Vec::new(),
            contours: false,
            detection: None,
            export_kinds: [true; Kind::ALL.len()],
            want_found: false,
            map: false,
            shown_found: false,
            core: [[-5.0; 3], [5.0; 3]],
            renderer: Default::default(),
            shot: std::env::var_os("POINTLOOM_SHOT").map(|p| (p.into(), 0)),
            pano: Default::default(),
            tab: ribbon::Tab::from_env(),
            frame_ms: Vec::new(),
            // tests: POINTLOOM_ALL=1 loads every point
            _all: std::env::var_os("POINTLOOM_ALL").map(|_| crate::processing::cloud::MAX_POINTS.store(u64::MAX, Ordering::Relaxed)).is_some(),
        };
        app.set_theme(&cc.egui_ctx);
        app.add(files);
        app
    }

    fn pal(&self) -> Palette {
        theme::palette(self.dark)
    }

    fn set_theme(&mut self, ctx: &egui::Context) {
        let p = self.pal();
        theme::apply(ctx, &p);
        self.scene.sky = p.sky;
        self.scene.ink = [p.text.r(), p.text.g(), p.text.b()].map(|c| c as f32 / 255.0);
    }

    // ------------------------------------------------------------ work
    fn run(&mut self, f: impl FnOnce(&AtomicBool, &(dyn Fn(f32, &str) + Sync)) -> anyhow::Result<Done> + Send + 'static) {
        if let Some(j) = &self.job {
            j.cancel.store(true, Ordering::Relaxed);
        }
        let (tx, rx) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new((0.0, tr!("Pornesc", "Starting").to_string())));
        self.job = Some(Job { cancel: cancel.clone(), state: state.clone(), rx });
        self.failed = false;
        std::thread::spawn(move || {
            // a fault in the work is reported, with its cause, instead of ending the work silently
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(&cancel, &|p, m| *state.lock().unwrap_or_else(|e| e.into_inner()) = (p, m.to_string())))).unwrap_or_else(|e| {
                let why = e.downcast_ref::<String>().cloned().or_else(|| e.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
                Err(anyhow::anyhow!("{} {why}", tr!("Eroare internă:", "Internal error:")))
            });
            let _ = tx.send(r);
        });
    }

    fn poll(&mut self) {
        let Some(j) = &self.job else { return };
        let r = match j.rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => Err(anyhow::anyhow!(tr!("Operația s-a oprit neașteptat.", "The operation stopped unexpectedly."))),
        };
        let stopped = j.cancel.load(Ordering::Relaxed);
        self.job = None;
        match r {
            Ok(Done::Cloud(c)) => {
                let c = Arc::new(c);
                self.message = tr!(format!("{} puncte încărcate", thousands(c.total)), format!("{} points loaded", thousands(c.total)));
                self.scene.min = c.min;
                self.scene.max = c.max;
                self.core = c.core;
                self.scene.gain = c.gain;
                self.scene.heights = [c.core[0][2], c.core[1][2]];
                self.cutting = false;
                self.scene.cut = [f32::MIN, f32::MAX];
                self.scene.color = if c.has_rgb { Color::Rgb } else { Color::Height };
                (self.scene.points, self.mesh, self.detection) = (true, None, None);
                (self.want_found, self.shown_found, self.map) = (false, false, false);
                self.renderer.lock().unwrap().set_cloud(c.clone());
                self.model.clear();
                self.model.origin = c.origin;
                self.sbox.set(false, [0.0; 3], [0.0; 3]);
                // the work on this scan: from the project being opened, else from the last time it was open
                // (a project opened from a file is applied; the autosave of an earlier session only when asked for)
                self.restorable = None;
                let saved = self.project.take();
                self.autosaved = (0.0, String::new());
                if saved.is_none() {
                    if let Some(text) = crate::processing::project::autosave_path(&self.files).and_then(|p| std::fs::read_to_string(p).ok()) {
                        if let Ok(pr) = crate::processing::project::load(&text, c.origin) {
                            let n = pr.members.len() + pr.fittings.len();
                            if n > 0 {
                                self.message = tr!(format!("{} · {n} elemente din sesiunea trecută, în Modelare: „Recuperează”", self.message), format!("{} · {n} elements from the last session, in Modelling: “Restore”", self.message));
                                self.restorable = Some((text, n));
                            }
                        }
                    }
                }
                if let Some(text) = saved {
                    match crate::processing::project::load(&text, c.origin) {
                        Ok(pr) if !pr.members.is_empty() || !pr.fittings.is_empty() => {
                            (self.model.members, self.model.fittings) = (pr.members, pr.fittings);
                            self.autosaved.1 = text;
                            self.message = tr!(format!("{} · {} elemente modelate recuperate", self.message, self.model.members.len()), format!("{} · {} modelled elements restored", self.message, self.model.members.len()));
                        }
                        Ok(_) => {}
                        Err(e) => {
                            // an unreadable file must not be overwritten by the next autosave: keep it as .bak
                            if let Some(path) = crate::processing::project::autosave_path(&self.files) {
                                let _ = std::fs::rename(&path, path.with_extension("bak"));
                            }
                            self.message = format!("{e}  ({})", tr!("fișierul a fost păstrat ca .bak", "the file was kept as .bak"));
                        }
                    }
                }
                // tests: POINTLOOM_PICK=x,y,z places the chosen element at that point of the scan
                if let (true, Ok(at)) = (self.shot.is_some(), std::env::var("POINTLOOM_PICK")) {
                    let v: Vec<f32> = at.split(',').filter_map(|s| s.parse().ok()).collect();
                    if v.len() == 3 {
                        let local = [0, 1, 2].map(|k| (v[k] as f64 - c.origin[k]) as f32);
                        self.model.place(&c, local);
                        if let (true, Some((lo, hi))) = (std::env::var_os("POINTLOOM_BOX").is_some(), self.model.selected_bounds()) {
                            self.sbox.set(true, lo, hi);
                        }
                        (self.modelling, self.contours) = (true, false);
                    }
                }
                self.cloud = Some(c);
                self.pano = super::pano::Pano::new(&self.files);
                // tests: POINTLOOM_PANO=<yaw>,<pitch> (radians) opens the first panorama looking that way
                if let (true, Ok(look)) = (self.shot.is_some(), std::env::var("POINTLOOM_PANO")) {
                    self.pano.look(&look);
                }
                self.scene.cam.fit(self.core[0], self.core[1]);
                if self.shot.is_some() && std::env::var_os("POINTLOOM_RESTORE").is_some() {
                    // tests: take back the last session, as the button does; POINTLOOM_MODELLING shows it in Modelling
                    self.restore();
                    self.modelling = std::env::var_os("POINTLOOM_MODELLING").is_some();
                }
                if let (true, Ok(name)) = (self.shot.is_some(), std::env::var("POINTLOOM_EXTRACT")) {
                    // tests: choose a family by name and extract it from the whole scan
                    if let Some(f) = crate::processing::catalog::Family::all().into_iter().find(|f| f.name() == name) {
                        self.model.choose(f);
                    }
                    (self.modelling, self.contours) = (true, false);
                    self.extract_elements();
                } else if self.shot.is_some() && std::env::var_os("POINTLOOM_CHAIN").is_some() {
                    // tests: pipes, steel and slabs in a chain; POINTLOOM_CHAIN_OUT=<file> gets what it made
                    (self.modelling, self.contours) = (true, false);
                    self.extract_all();
                } else if self.shot.is_some() && std::env::var_os("POINTLOOM_ADOPT").is_some() {
                    // tests: detect, take the pipes, join them
                    (self.modelling, self.contours) = (true, false);
                    self.adopt();
                } else if self.shot.is_some() && std::env::var_os("POINTLOOM_MESH").is_some() {
                    self.build();
                } else if self.shot.is_some() && std::env::var_os("POINTLOOM_DETECT").is_some() {
                    self.find();
                } else if let (true, Ok(spec)) = (self.shot.is_some(), std::env::var("POINTLOOM_CUT")) {
                    let c = self.cloud.clone().unwrap();
                    self.plan.preset(&c, &spec);
                    self.contours = true;
                    self.extract();
                }
            }
            Ok(Done::Mesh(m, cell, secs)) => {
                self.message = tr!(format!("Suprafață gata: {} triunghiuri în {secs:.1} s", thousands(m.faces.len() as u64)), format!("Surface ready: {} triangles in {secs:.1} s", thousands(m.faces.len() as u64)));
                self.info = (cell, secs);
                let m = Arc::new(m);
                self.renderer.lock().unwrap().set_mesh(m.clone());
                self.mesh = Some(m);
                (self.scene.mesh, self.scene.points) = (true, false);
                // the shape of a grey scan is easier to read without its grey tones
                if self.scene.color == Color::Rgb && !self.cloud.as_ref().is_some_and(|c| c.colourful) {
                    self.scene.color = Color::Plain;
                }
            }
            Ok(Done::Found(d)) => {
                self.message = tr!(format!("{} obiecte găsite (puncte la {:.1} cm)", d.objects.len(), d.spacing * 100.0), format!("{} objects found (points at {:.1} cm)", d.objects.len(), d.spacing * 100.0));
                self.detection = Some(d);
                if std::mem::take(&mut self.slabs_pending) {
                    self.extract_elements();
                }
                if std::mem::take(&mut self.adopt_pending) {
                    self.adopt();
                    if self.chain_from.is_some() {
                        self.chain_next();
                    }
                    if self.shot.is_some() && std::env::var_os("POINTLOOM_ADOPT").is_some() {
                        self.model.auto_join(self.cloud.clone().as_deref());
                        if let Ok(path) = std::env::var("POINTLOOM_REVIT") {
                            self.message = format!("{:?}", self.revit_files(Path::new(&path)));
                        }
                        self.scene.points = true;
                        self.scene.mesh = false;
                    }
                }
                self.want_found = true;
                self.shown_found = false;
            }
            Ok(Done::Contours(o)) => {
                self.message = if o.terrain.is_some() { tr!(format!("{} curbe de nivel", o.lines.len()), format!("{} contour lines", o.lines.len())) } else { tr!(format!("{} linii de contur", o.lines.len()), format!("{} contour lines", o.lines.len())) };
                self.plan.set_output(o);
                if let (true, Ok(path), Some(c)) = (self.shot.is_some(), std::env::var("POINTLOOM_DXF"), &self.cloud) {
                    self.message = format!("{:?}", dxf::write_polylines(&self.plan.polys(c.origin), Path::new(&path)));
                }
            }
            Ok(Done::Members(found)) => {
                self.model.adopt_members(found);
                self.message = self.model.said().to_string();
                self.chain_next();
            }
            Ok(Done::Saved(p)) => self.message = tr!(format!("Salvat: {}", p.display()), format!("Saved: {}", p.display())),
            Err(_) if stopped => {
                self.stop_chain();
                self.message = tr!("Oprit", "Stopped").into();
            }
            Err(e) => {
                self.stop_chain();
                self.message = format!("{e:#}");
                self.failed = true;
            }
        }
    }

    fn add(&mut self, paths: Vec<PathBuf>) {
        let is_scan = |p: &Path| p.extension().is_some_and(|e| ["las", "laz", "e57", "pts", "xyz", "ptx", "ply", "rcs"].iter().any(|x| e.eq_ignore_ascii_case(x)));
        let before = self.files.len();
        for p in paths.into_iter().filter(|p| is_scan(p)) {
            if !self.files.contains(&p) {
                self.files.push(p);
            }
        }
        if self.files.len() > before {
            self.load();
        }
    }

    fn load(&mut self) {
        let files = self.files.clone();
        self.run(move |cancel, say| Ok(Done::Cloud(Cloud::load(&files, cancel, say)?)));
    }

    fn open(&mut self) {
        if let Some(p) = rfd::FileDialog::new().add_filter(tr!("Scanări (LAS, LAZ, E57, RCS, PTS, XYZ, PTX, PLY)", "Scans (LAS, LAZ, E57, RCS, PTS, XYZ, PTX, PLY)"), &["las", "laz", "e57", "rcs", "pts", "xyz", "ptx", "ply"]).pick_files() {
            self.add(p);
        }
    }

    fn remove(&mut self, i: usize) {
        self.files.remove(i);
        if !self.files.is_empty() {
            return self.load();
        }
        if let Some(j) = self.job.take() {
            j.cancel.store(true, Ordering::Relaxed);
        }
        (self.cloud, self.mesh, self.detection) = (None, None, None);
        (self.want_found, self.shown_found) = (false, false);
        self.message = tr!("Deschide o scanare LAS, LAZ, E57, RCS…", "Open a LAS, LAZ, E57, RCS… scan").into();
    }

    fn build(&mut self) {
        let Some(cloud) = self.cloud.clone() else { return };
        let mut p = self.params.clone();
        if self.auto_cell {
            p.cell = 0.0;
        }
        self.run(move |cancel, say| {
            let t = Instant::now();
            let (m, cell) = reconstruct(&cloud, &p, cancel, say)?;
            Ok(Done::Mesh(m, cell, t.elapsed().as_secs_f32()))
        });
    }

    fn extract(&mut self) {
        let Some(cloud) = self.cloud.clone() else { return };
        let req = self.plan.request(&cloud);
        self.run(move |cancel, say| Ok(Done::Contours(contour::extract(&cloud, &req, cancel, say)?)));
    }

    fn save_contours(&mut self) {
        let Some(c) = &self.cloud else { return };
        let polys = self.plan.polys(c.origin);
        let name = self.files.first().and_then(|f| f.file_stem()).map_or("contur".into(), |s| s.to_string_lossy().into_owned());
        if let Some(p) = rfd::FileDialog::new().add_filter("DXF", &["dxf"]).set_file_name(format!("{name}_contur.dxf")).save_file() {
            self.run(move |_, say| {
                say(0.5, tr!("Scriu desenul", "Writing the drawing"));
                dxf::write_polylines(&polys, &p)?;
                Ok(Done::Saved(p))
            });
        }
    }

    /// The pipes of the automatic detection become modelled pipes; the detection runs first when it has not yet.
    fn adopt(&mut self) {
        let (Some(c), Some(d)) = (&self.cloud, &self.detection) else {
            self.adopt_pending = true;
            return self.find();
        };
        let shift = [0, 1, 2].map(|k| d.origin[k] - c.origin[k]);
        self.model.adopt(c, &d.objects, shift);
        // in a chain this waits for the end, when the steel shows the axes better than the pipes alone
        if self.chain_from.is_none() {
            self.model.align(c);
        }
    }

    /// Takes back the elements saved by themselves the last time this scan was open.
    fn restore(&mut self) {
        let (Some((text, _)), Some(c)) = (self.restorable.take(), self.cloud.as_ref()) else { return };
        match crate::processing::project::load(&text, c.origin) {
            Ok(pr) => {
                (self.model.members, self.model.fittings) = (pr.members, pr.fittings);
                self.autosaved.1 = text;
                self.message = tr!(format!("{} elemente recuperate", self.model.members.len()), format!("{} elements restored", self.model.members.len()));
            }
            Err(e) => self.message = e,
        }
    }

    /// Pipes (with their elbows and tees), then steel, then slabs, one stage after the other in the background.
    fn extract_all(&mut self) {
        if self.cloud.is_none() || self.job.is_some() {
            return;
        }
        self.chain = vec![Stage::Slabs, Stage::Walls, Stage::Steel, Stage::Pipes];
        self.chain_from = Some(self.model.members.len());
        self.chain_next();
    }

    /// Starts the next stage of the chain; at its end says what was made.
    fn chain_next(&mut self) {
        use crate::processing::{catalog::Family, place};
        let Some(stage) = self.chain.pop() else {
            if let Some(from) = self.chain_from.take() {
                // with everything found: onto the building's axes, then the fittings
                if let Some(cloud) = self.cloud.clone() {
                    self.model.fine_fit(&cloud);
                    self.model.align(&cloud);
                }
                self.model.auto_join(self.cloud.clone().as_deref());
                // a last look: nothing twice
                let twice = self.model.clean();
                let n = self.model.members.len().saturating_sub(from);
                let note = if twice > 0 { tr!(format!(" {twice} dubluri scoase."), format!(" {twice} duplicates removed.")) } else { String::new() };
                if let Ok(out) = std::env::var("POINTLOOM_CHAIN_OUT") {
                    let roles: Vec<String> = self.model.members.iter().map(|m| format!("{:?} {} {:.2}", m.role, m.item.name, m.length)).collect();
                    let _ = std::fs::write(out, format!("{n} new, {} fittings\n{}\n", self.model.fittings.len(), roles.join("\n")));
                }
                // tests: POINTLOOM_FINE presses the Fine fit button
                if let (true, Some(c)) = (std::env::var_os("POINTLOOM_FINE").is_some(), self.cloud.clone()) {
                    self.model.fine_fit(&c);
                    eprintln!("{}", self.model.said());
                }
                // tests: POINTLOOM_REPORT=<csv> writes the deviation report, POINTLOOM_MAP shows the map
                if let (Ok(out), Some(text)) = (std::env::var("POINTLOOM_REPORT"), self.loa_report()) {
                    let _ = std::fs::write(out, text);
                }
                // tests: POINTLOOM_EXPORT=<stem> writes <stem>.dxf and <stem>.ifc of everything
                if let (Ok(stem), Some(c)) = (std::env::var("POINTLOOM_EXPORT"), &self.cloud) {
                    let objects = self.detected_for_export();
                    let all: Vec<_> = objects.iter().collect();
                    let a = dxf::write(&all, &self.model.triangles(), c.origin, Path::new(&format!("{stem}.dxf")));
                    let b = ifc::write(&all, &self.model.members, &self.model.fittings, c.origin, Path::new(&format!("{stem}.ifc")));
                    eprintln!("export {:?} {:?} detected {}", a.err(), b.err(), objects.len());
                }
                if std::env::var_os("POINTLOOM_MAP").is_some() {
                    self.show_map(true);
                }
                self.message = tr!(format!("Gata: {n} elemente noi (țevi, oțel, pereți, plăci).{note} Verifică-le și corectează."), format!("Done: {n} new elements (pipes, steel, walls, slabs).{note} Check them and correct.")).into();
            }
            return;
        };
        let Some(cloud) = self.cloud.clone() else { return self.stop_chain() };
        let mut b = self.model.batch();
        match stage {
            Stage::Pipes => {
                if self.detection.is_none() {
                    // the detection runs first; when it is done the pipes are taken and the chain goes on
                    self.adopt_pending = true;
                    return self.find();
                }
                self.adopt();
                self.chain_next();
            }
            Stage::Walls => {
                if let Some(d) = &self.detection {
                    let shift = [0, 1, 2].map(|k| d.origin[k] - cloud.origin[k]);
                    self.model.adopt_walls(&d.objects, shift, d.spacing as f64);
                }
                self.chain_next();
            }
            Stage::Steel => {
                // the family chosen, when it is a steel one; else HEA, the most common
                if matches!(b.family, Family::Pipe | Family::Wall | Family::Slab) {
                    (b.family, b.size) = (Family::Hea, None);
                }
                self.run(move |cancel, say| {
                    let keep = b.keep();
                    let spec = place::Spec { family: b.family, size: b.size, axis: None, tol: b.tol, gap: b.gap, min_cover: 0.3, keep: &keep };
                    Ok(Done::Members(place::steel(&cloud, &spec, &b.existing, cancel, say)))
                });
            }
            Stage::Slabs => self.make_slabs(cloud, b),
        }
    }

    fn stop_chain(&mut self) {
        self.chain.clear();
        self.chain_from = None;
    }

    /// The slabs of the detected floors, in the background (the detection runs first when it has not yet).
    fn make_slabs(&mut self, cloud: Arc<Cloud>, b: super::model::Batch) {
        use crate::processing::{detect::{Kind, Shape}, place};
        let Some(d) = &self.detection else {
            self.slabs_pending = true;
            return self.find();
        };
        let shift = [0, 1, 2].map(|k| d.origin[k] - cloud.origin[k]);
        let at: Vec<[f64; 3]> = d
            .objects
            .iter()
            .filter(|o| o.kind == Kind::Floor)
            .filter_map(|o| if let Shape::Plane { corners } = o.shape { Some(corners) } else { None })
            .map(|c| [0, 1, 2].map(|k| c.iter().map(|q| q[k] as f64).sum::<f64>() / 4.0 + shift[k]))
            .collect();
        self.run(move |cancel, say| {
            say(0.5, tr!("Fac plăcile din pardoseli", "Making slabs from the floors"));
            Ok(Done::Members(place::slabs(&cloud, &at, b.tol, b.thick, &b.existing, &b.keep(), cancel)))
        });
    }

    /// Every steel profile of the chosen family, or the slabs of the detected floors, in the background.
    fn extract_elements(&mut self) {
        use crate::processing::{catalog::Family, place};
        let Some(cloud) = self.cloud.clone() else { return };
        let b = self.model.batch();
        if b.family == Family::Slab {
            return self.make_slabs(cloud, b);
        }
        self.run(move |cancel, say| {
            let keep = b.keep();
            let spec = place::Spec { family: b.family, size: b.size, axis: None, tol: b.tol, gap: b.gap, min_cover: 0.3, keep: &keep };
            Ok(Done::Members(place::steel(&cloud, &spec, &b.existing, cancel, say)))
        });
    }

    fn find(&mut self) {
        let Some(cloud) = self.cloud.clone() else { return };
        let q = self.params.quality;
        let cut = self.sbox.on.then_some((self.sbox.lo, self.sbox.hi));
        self.run(move |cancel, say| {
            let cloud = match cut {
                Some((lo, hi)) => std::sync::Arc::new(cloud.inside(lo, hi)),
                None => cloud,
            };
            Ok(Done::Found(detect(&cloud, q, cancel, say)?))
        });
    }

    /// The detected objects to export with the modelled elements, in the scan's coordinates: of the kinds ticked, less
    /// those already modelled (a modelled pipe, wall or slab stands for the detected one).
    fn detected_for_export(&self) -> Vec<crate::processing::detect::Object> {
        use crate::processing::detect::Shape;
        use crate::processing::fit::Role;
        let (Some(d), Some(c)) = (&self.detection, &self.cloud) else { return Vec::new() };
        let shift = [0, 1, 2].map(|k| (d.origin[k] - c.origin[k]) as f32);
        let move_ = |p: [f32; 3]| [0, 1, 2].map(|k| p[k] + shift[k]);
        let has = |r: Role| self.model.members.iter().any(|m| m.role == r);
        let done = |k: Kind| matches!((k, has(Role::Pipe), has(Role::Wall), has(Role::Slab)), (Kind::Pipe, true, _, _) | (Kind::Wall, _, true, _) | (Kind::Floor, _, _, true));
        d.objects
            .iter()
            .filter(|o| self.export_kinds[o.kind as usize] && !done(o.kind))
            .map(|o| {
                let mut o = o.clone();
                o.shape = match o.shape {
                    Shape::Plane { corners } => Shape::Plane { corners: corners.map(move_) },
                    Shape::Pipe { a, b, r } => Shape::Pipe { a: move_(a), b: move_(b), r },
                };
                o
            })
            .collect()
    }

    fn save_dxf(&mut self) {
        let Some(origin) = self.cloud.as_ref().map(|c| c.origin) else { return };
        let objects = self.detected_for_export();
        let model = self.model.triangles();
        let name = self.files.first().and_then(|f| f.file_stem()).map_or("obiecte".into(), |s| s.to_string_lossy().into_owned());
        if let Some(p) = rfd::FileDialog::new().add_filter("DXF", &["dxf"]).set_file_name(format!("{name}.dxf")).save_file() {
            self.run(move |_, say| {
                say(0.5, tr!("Scriu desenul", "Writing the drawing"));
                dxf::write(&objects.iter().collect::<Vec<_>>(), &model, origin, &p)?;
                Ok(Done::Saved(p))
            });
        }
    }

    /// The project file of the elements modelled.
    fn project(&self, origin: [f64; 3]) -> String {
        let p = crate::processing::project::Project { files: self.files.clone(), members: self.model.members.clone(), fittings: self.model.fittings.clone() };
        crate::processing::project::save(&p, origin)
    }

    /// Writes the work to its autosave file every few seconds when it changed, so nothing is lost.
    fn autosave(&mut self, now: f64) {
        let Some(c) = self.cloud.as_ref().filter(|_| self.job.is_none() && now - self.autosaved.0 > 2.0) else { return };
        self.autosaved.0 = now;
        // nothing modelled while the last session is still on offer: leave its file alone
        if self.restorable.is_some() && self.model.members.is_empty() && self.model.fittings.is_empty() {
            return;
        }
        let text = self.project(c.origin);
        // opened from Revit: the elements go there on every change, Import in Revit takes the latest
        if let Some(link) = self.revit_link.clone().filter(|_| !self.model.members.is_empty() && text != self.revit_sent) {
            match self.revit_files(&link) {
                Ok(_) => self.revit_sent = text.clone(),
                Err(e) => self.message = tr!(format!("Nu s-a putut trimite în Revit: {e}"), format!("Could not send to Revit: {e}")),
            }
        }
        if text == self.autosaved.1 {
            return;
        }
        if let Some(path) = crate::processing::project::autosave_path(&self.files) {
            // new work replaces the old file: keep the old one as .bak when it was never taken back
            if self.restorable.take().is_some() {
                let _ = std::fs::rename(&path, path.with_extension("bak"));
            }
            let ok = path.parent().is_some_and(|d| std::fs::create_dir_all(d).is_ok()) && crate::processing::project::write_whole(&path, &text).is_ok();
            if ok {
                self.autosaved.1 = text;
            } else if !self.message.starts_with(tr!("Nu pot salva", "Cannot save")) {
                self.message = tr!(format!("Nu pot salva lucrul în {}", path.display()), format!("Cannot save the work to {}", path.display()));
            }
        }
    }

    fn save_project(&mut self) {
        let Some(c) = &self.cloud else { return };
        let text = self.project(c.origin);
        if let Some(path) = rfd::FileDialog::new().add_filter(tr!("Proiect Pointloom", "Pointloom project"), &["pointloom"]).set_file_name("proiect.pointloom").save_file() {
            self.message = match std::fs::write(&path, text) {
                Ok(()) => tr!(format!("Proiect salvat: {}", path.display()), format!("Project saved: {}", path.display())),
                Err(e) => e.to_string(),
            };
        }
    }

    fn open_project(&mut self) {
        let Some(path) = rfd::FileDialog::new().add_filter(tr!("Proiect Pointloom", "Pointloom project"), &["pointloom"]).pick_file() else { return };
        let read = std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| crate::processing::project::load(&t, [0.0; 3]).map(|p| (t, p.files)));
        match read {
            Ok((_, files)) if files.is_empty() => self.message = tr!("Proiectul nu are scanări.", "The project has no scans.").into(),
            Ok((text, files)) => {
                self.files = files;
                self.project = Some(text);
                self.load();
            }
            Err(e) => self.message = e,
        }
    }

    /// The modelled pipes, fittings, beams and columns as a file for the Dynamo script, which is written beside it.
    fn revit_files(&self, path: &Path) -> Result<String, String> {
        let c = self.cloud.as_ref().ok_or("no scan")?;
        let (text, notes) = crate::processing::revit::write(&self.model.members, &self.model.fittings, c.origin);
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        // Revit may read it at any moment: it is never seen half written
        crate::processing::project::write_whole(path, &text).map_err(|e| e.to_string())?;
        let script = path.with_file_name("pointloom_to_revit.py");
        std::fs::write(&script, include_str!("../../scripts/pointloom_to_revit.py")).map_err(|e| e.to_string())?;
        // the File Path node of the graph starts on this file (JSON: backslashes doubled); Browse picks another
        let graph = include_str!("../../scripts/pointloom_to_revit.dyn").replace("@@DATA@@", &path.display().to_string().replace('\\', "\\\\").replace('"', ""));
        std::fs::write(path.with_file_name("pointloom_to_revit.dyn"), graph).map_err(|e| e.to_string())?;
        let extra = if notes.is_empty() { String::new() } else { format!(" · {}", notes.join("; ")) };
        Ok(format!("{}{extra}", tr!(format!("Revit: {}, scriptul pointloom_to_revit.py și graficul pointloom_to_revit.dyn salvate", path.display()), format!("Revit: {}, the script pointloom_to_revit.py and the graph pointloom_to_revit.dyn saved", path.display()))))
    }

    fn save_revit(&mut self) {
        let name = self.files.first().and_then(|f| f.file_stem()).map_or("elemente".into(), |s| s.to_string_lossy().into_owned());
        if let Some(p) = rfd::FileDialog::new().add_filter(tr!("Fișier pentru Revit", "File for Revit"), &["txt"]).set_file_name(format!("{name}.revit.txt")).save_file() {
            self.message = self.revit_files(&p).unwrap_or_else(|e| e);
        }
    }

    fn save_ifc(&mut self) {
        let Some(origin) = self.cloud.as_ref().map(|c| c.origin) else { return };
        let objects = self.detected_for_export();
        let members = self.model.members.clone();
        let fittings = self.model.fittings.clone();
        let name = self.files.first().and_then(|f| f.file_stem()).map_or("model".into(), |s| s.to_string_lossy().into_owned());
        if let Some(p) = rfd::FileDialog::new().add_filter("IFC", &["ifc"]).set_file_name(format!("{name}.ifc")).save_file() {
            self.run(move |_, say| {
                say(0.5, tr!("Scriu modelul IFC", "Writing the IFC model"));
                ifc::write(&objects.iter().collect::<Vec<_>>(), &members, &fittings, origin, &p)?;
                Ok(Done::Saved(p))
            });
        }
    }

    /// Shows the detected objects, or the scan, in the preview as the checkbox says.
    fn sync_view(&mut self) {
        if self.want_found == self.shown_found {
            return;
        }
        let (Some(c), Some(d)) = (&self.cloud, &self.detection) else { return };
        self.map = false;
        let mut r = self.renderer.lock().unwrap();
        if self.want_found {
            r.set_cloud(d.cloud.clone());
            (self.scene.color, self.scene.points) = (Color::Class, true);
        } else {
            r.set_cloud(c.clone());
            self.scene.color = if c.colourful { Color::Rgb } else { Color::Height };
        }
        self.shown_found = self.want_found;
    }

    fn show_map(&mut self, on: bool) {
        let Some(c) = self.cloud.clone() else { return };
        let shown = if on { Arc::new(crate::processing::loa::map(&c, &self.model.members)) } else { c.clone() };
        self.renderer.lock().unwrap().set_cloud(shown);
        (self.map, self.want_found, self.shown_found) = (on, false, false);
        (self.scene.color, self.scene.points) = (if on || c.colourful { Color::Rgb } else { Color::Height }, true);
    }

    fn loa_report(&self) -> Option<String> {
        let c = self.cloud.as_ref()?;
        Some(crate::processing::loa::csv(c, &self.model.members, &self.model.batch().keep(), crate::i18n::english()))
    }

    fn save_report(&mut self) {
        let name = self.files.first().and_then(|f| f.file_stem()).map_or("raport".into(), |s| s.to_string_lossy().into_owned());
        if let Some(p) = rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name(format!("{name}-LOA.csv")).save_file() {
            let Some(text) = self.loa_report() else { return };
            self.message = match std::fs::write(&p, text) {
                Ok(()) => tr!(format!("Raport salvat: {}", p.display()), format!("Report saved: {}", p.display())),
                Err(e) => e.to_string(),
            };
        }
    }

    fn save_pano_points(&mut self) {
        let stations = self.pano.stations().to_vec();
        if let Some(p) = rfd::FileDialog::new().add_filter("PLY", &["ply"]).set_file_name("panorama.ply").save_file() {
            self.run(move |_, say| {
                say(0.5, tr!("Scriu punctele din panorame", "Writing the points of the panoramas"));
                super::pano::export_ply(&stations, &p).map_err(anyhow::Error::msg)?;
                Ok(Done::Saved(p))
            });
        }
    }

    fn save(&mut self, ext: &'static str) {
        let Some(mesh) = self.mesh.clone() else { return };
        let name = self.files.first().and_then(|f| f.file_stem()).map_or("model".into(), |s| s.to_string_lossy().into_owned());
        if let Some(p) = rfd::FileDialog::new().add_filter(ext.to_uppercase(), &[ext]).set_file_name(format!("{name}.{ext}")).save_file() {
            self.run(move |_, say| {
                say(0.5, tr!("Scriu fișierul", "Writing the file"));
                export(&mesh, &p)?;
                Ok(Done::Saved(p))
            });
        }
    }

    // ------------------------------------------------------------ panels
    fn status_bar(&mut self, ctx: &egui::Context) {
        let p = self.pal();
        egui::TopBottomPanel::bottom("status").frame(egui::Frame::none().fill(p.bar).inner_margin(egui::Margin::symmetric(14.0, 5.0))).show(ctx, |ui| {
            ui.horizontal(|ui| {
                if self.failed {
                    ui.label(RichText::new(icon::WARNING).color(p.bad));
                }
                ui.label(RichText::new(&self.message).size(12.5).color(if self.failed { p.bad } else { p.dim }));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(if self.tool == Tool::Select { tr!("fereastră: trage un dreptunghi peste elemente   ·   dreapta: mută   ·   rotiță: zoom", "window: drag a rectangle over elements   ·   right: pan   ·   wheel: zoom") } else if self.tool == Tool::Pan { tr!("stânga sau dreapta: mută   ·   rotiță: zoom   ·   O: rotire", "left or right: pan   ·   wheel: zoom   ·   O: orbit") } else { tr!("stânga: rotește   ·   dreapta: mută   ·   rotiță: zoom   ·   dublu clic: vezi tot", "left: rotate   ·   right: pan   ·   wheel: zoom   ·   double-click: fit all") }).size(12.0).color(p.dim));
                });
            });
        });
    }

    fn left(&mut self, ctx: &egui::Context) {
        if self.focus_mode && self.cloud.is_some() {
            return;
        }
        let p = self.pal();
        // drag its edge to make it wider
        egui::SidePanel::left("left").default_width(300.0).width_range(280.0..=560.0).resizable(true).frame(panel(&p)).show(ctx, |ui| {
            // the main button stays at the bottom, always in sight
            egui::TopBottomPanel::bottom("go").frame(egui::Frame::none()).show_separator_line(false).show_inside(ui, |ui| {
                ui.add_space(8.0);
                if let Some(j) = &self.job {
                    let (f, m) = j.state.lock().unwrap_or_else(|e| e.into_inner()).clone();
                    ui.label(RichText::new(m).color(p.dim));
                    ui.add(egui::ProgressBar::new(f).desired_height(6.0).fill(p.accent));
                    if ui.add_sized([ui.available_width(), 38.0], egui::Button::new(tr!(format!("{}  Oprește", icon::STOP), format!("{}  Stop", icon::STOP)))).clicked() {
                        j.cancel.store(true, Ordering::Relaxed);
                    }
                } else if !self.modelling {
                    let ready = self.cloud.is_some();
                    let label = if self.contours { tr!(format!("{}  Extrage conturul", icon::LINE_SEGMENTS), format!("{}  Extract contour", icon::LINE_SEGMENTS)) } else { tr!(format!("{}  Reconstruiește suprafața", icon::POLYGON), format!("{}  Reconstruct surface", icon::POLYGON)) };
                    let text = RichText::new(label).font(bold(14.5)).color(if ready { p.on_accent } else { p.dim });
                    let b = egui::Button::new(text).fill(if ready { p.accent } else { p.field });
                    if ui.add_enabled_ui(ready, |ui| ui.add_sized([ui.available_width(), 42.0], b)).inner.clicked() {
                        if self.contours {
                            self.extract();
                        } else {
                            self.build();
                        }
                    }
                }
            });
            // the cards reach into the panel's margin
            ui.visuals_mut().clip_rect_margin = 12.0;
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(10.0);
                ui.scope(|ui| {
                ui.set_max_width(ui.available_width() - 6.0);
                title(ui, tr!("Scanare", "Scan"));
                let mut gone = None;
                for (i, f) in self.files.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(icon::FILE).color(p.dim));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.add(egui::Button::new(icon::X).frame(false)).on_hover_text(tr!("Scoate din listă", "Remove from list")).clicked() {
                                gone = Some(i);
                            }
                            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                                let name = f.file_name().unwrap_or_default().to_string_lossy().into_owned();
                                ui.add(egui::Label::new(name).truncate()).on_hover_text(f.display().to_string());
                            });
                        });
                    });
                }
                if let Some(i) = gone {
                    self.remove(i);
                }
                if ui.add_sized([ui.available_width(), 30.0], egui::Button::new(tr!(format!("{}  Adaugă fișiere", icon::PLUS), format!("{}  Add files", icon::PLUS)))).clicked() {
                    self.open();
                }
                let n = self.pano.count();
                if n > 0 && self.cloud.is_some() && ui.add_sized([ui.available_width(), 30.0], egui::Button::new(tr!(format!("{}  Panorame ({n})", icon::CUBE), format!("{}  Panoramas ({n})", icon::CUBE)))).on_hover_text(tr!("Pozele din pozițiile scannerului: te uiți în jur ca de acolo.", "The pictures from the scanner's positions: look around as from there.")).clicked() {
                    self.pano.open = true;
                }
                let mut reload = false;
                if let Some(c) = &self.cloud {
                    row(ui, &p, tr!("Puncte", "Points"), &thousands(c.total));
                    if (c.points.len() as u64) < c.total {
                        row(ui, &p, tr!("Folosite", "Used"), &thousands(c.points.len() as u64));
                    }
                    let d: [f32; 3] = std::array::from_fn(|k| c.max[k] - c.min[k]);
                    let max = &crate::processing::cloud::MAX_POINTS;
                    let now = max.load(Ordering::Relaxed);
                    let mut want = now;
                    let name = |n: u64| if n == u64::MAX { tr!("toate punctele", "every point").to_string() } else { format!("{} mil.", n / 1_000_000) };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(tr!("Densitate", "Density")).color(p.dim));
                        egui::ComboBox::from_id_salt("density").selected_text(name(now)).show_ui(ui, |ui| {
                            for n in [8_000_000, 20_000_000, 40_000_000, 80_000_000, u64::MAX] {
                                ui.selectable_value(&mut want, n, name(n));
                            }
                        })
                        .response
                        .on_hover_text(tr!("Câte puncte se încarcă. Mai multe = detalii fine la recunoaștere și modelare, dar mai multă memorie (≈ 20 MB / milion) și calcul mai lent.", "How many points are loaded. More = finer detail for recognition and modelling, but more memory (≈ 20 MB per million) and slower work."));
                    });
                    if want != now {
                        max.store(want, Ordering::Relaxed);
                        reload = true;
                    }
                    row(ui, &p, tr!("Dimensiuni", "Size"), &format!("{:.1} × {:.1} × {:.1} m", d[0], d[1], d[2]));
                    row(ui, &p, tr!("Culoare", "Colour"), if c.colourful { "RGB" } else if c.has_rgb { tr!("tonuri de gri", "greyscale") } else { tr!("fără", "none") });
                }
                if reload && self.job.is_none() {
                    // reloads the scan; the modelled elements come back from the autosave
                    self.autosave(f64::INFINITY);
                    self.load();
                }
                gap(ui);
                if self.modelling {
                    self.model.ui_left(ui, &p);
                    gap(ui);
                    title(ui, tr!("Automat", "Automatic"));
                    if let Some((_, n)) = &self.restorable {
                        let label = tr!(format!("{}  Recuperează lucrul anterior ({n})", icon::CUBE_FOCUS), format!("{}  Restore the earlier work ({n})", icon::CUBE_FOCUS));
                        if ui.add_sized([ui.available_width(), 30.0], egui::Button::new(label)).clicked() {
                            self.restore();
                        }
                    }
                    ui.label(RichText::new(tr!("Țevile găsite de detecție devin țevi din catalog, apoi se racordează singure. Tu verifici și corectezi.", "The pipes the detection found become catalogue pipes, then join themselves. You check and correct.")).size(12.0).color(p.dim));
                    let idle = self.job.is_none() && self.cloud.is_some();
                    if ui.add_enabled_ui(idle, |ui| ui.add_sized([ui.available_width(), 30.0], egui::Button::new(tr!(format!("{}  Preia țevile detectate", icon::CUBE_FOCUS), format!("{}  Take the detected pipes", icon::CUBE_FOCUS))))).inner.clicked() {
                        self.adopt();
                    }
                    ui.label(RichText::new(tr!("Țevi cu racorduri, apoi profile din familia aleasă (HEA dacă nu e una de oțel), apoi plăci. Fiecare etapă ocolește ce e deja modelat.", "Pipes with their fittings, then profiles of the chosen family (HEA when it is not a steel one), then slabs. Each stage leaves alone what is already modelled.")).size(12.0).color(p.dim));
                    if ui.add_enabled_ui(idle, |ui| ui.add_sized([ui.available_width(), 30.0], egui::Button::new(tr!(format!("{}  Extrage tot în lanț", icon::MAGIC_WAND), format!("{}  Extract everything in a chain", icon::MAGIC_WAND))))).inner.clicked() {
                        self.extract_all();
                    }
                    {
                        use crate::processing::catalog::Family;
                        let f = self.model.family();
                        let (label, hint) = match f {
                            Family::Pipe => (None, ""),
                            Family::Wall => (None, ""),
                            Family::Slab => (Some(tr!("Plăci din pardoselile detectate", "Slabs from the detected floors").to_string()), tr!("Fiecare pardoseală găsită devine o placă (grosimea aleasă mai sus, Auto = 20 cm). Conturul e al pardoselii văzute, cu golurile mai mari de 0,5 m².", "Each floor found becomes a slab (the thickness chosen above, Auto = 20 cm). The outline is that of the floor seen, with openings over 0.5 m².")),
                            _ => (Some(format!("{}: {}", tr!("Extrage automat", "Extract automatically"), f.name())), tr!("Caută în tot norul profile din familia aleasă mai sus (mărimea cea mai potrivită din familie, sau cea aleasă). Rulează în fundal; țevile preluate înainte sunt ocolite. Verifică rezultatul: HEA, HEB și IPE de aceeași înălțime diferă doar prin câțiva mm la talpă.", "Looks through the whole scan for profiles of the family chosen above (the best fitting size of the family, or the one chosen). Runs in the background; pipes taken before are left alone. Check the result: HEA, HEB and IPE of one depth differ only a few mm in the flange.")),
                        };
                        if let Some(label) = label {
                            ui.label(RichText::new(hint).size(12.0).color(p.dim));
                            if ui.add_enabled_ui(idle, |ui| ui.add_sized([ui.available_width(), 30.0], egui::Button::new(format!("{}  {label}", icon::MAGIC_WAND)))).inner.clicked() {
                                self.extract_elements();
                            }
                        }
                    }
                    if ui.add_enabled_ui(self.model.pipes() >= 2, |ui| ui.add_sized([ui.available_width(), 30.0], egui::Button::new(tr!(format!("{}  Racordează automat", icon::PLUGS_CONNECTED), format!("{}  Join automatically", icon::PLUGS_CONNECTED))))).inner.clicked() {
                        self.model.auto_join(self.cloud.clone().as_deref());
                    }
                    return;
                }
                if self.contours {
                    if let Some(c) = self.cloud.clone() {
                        self.plan.ui_left(ui, &p, &c);
                    }
                    return;
                }
                title(ui, tr!("Reconstrucție", "Reconstruction"));
                ui.label(RichText::new(tr!("Calitate", "Quality")).color(p.dim));
                segments(ui, &p, &mut self.params.quality, &[(Quality::Fast, tr!("Rapid", "Fast")), (Quality::Normal, "Normal"), (Quality::Fine, tr!("Detaliat", "Detailed"))]);
                ui.label(RichText::new(tr!("Tip de suprafață", "Surface type")).color(p.dim));
                segments(ui, &p, &mut self.params.surface, &[(Surface::Open, tr!("După puncte", "Follow points")), (Surface::Closed, tr!("Solid închis", "Closed solid"))]);
                let what = match self.params.surface {
                    Surface::Open => tr!("Fidel scanării. Rămâne deschis unde nu sunt puncte.", "Faithful to the scan. Stays open where there are no points."),
                    Surface::Closed => tr!("Închide golurile într-un volum. Mai puține detalii.", "Closes the gaps into one volume. Less detail."),
                };
                ui.label(RichText::new(what).size(12.0).color(p.dim));
                ui.add_space(4.0);
                ui.collapsing(tr!("Setări avansate", "Advanced settings"), |ui| {
                    ui.checkbox(&mut self.auto_cell, tr!("Densitate automată", "Automatic density"));
                    ui.add_enabled_ui(!self.auto_cell, |ui| {
                        let mut cm = if self.params.cell > 0.0 { self.params.cell * 100.0 } else { 5.0 };
                        slider(ui, &p, tr!("Distanța între puncte", "Point spacing"), egui::Slider::new(&mut cm, 0.5..=50.0).logarithmic(true).suffix(" cm").max_decimals(1));
                        self.params.cell = cm / 100.0;
                    });
                    slider(ui, &p, tr!("Netezire", "Smoothing"), egui::Slider::new(&mut self.params.smooth, 0..=10));
                    slider(ui, &p, tr!("Umple goluri mici", "Fill small holes"), egui::Slider::new(&mut self.params.fill, 0..=200).suffix(tr!(" muchii", " edges")));
                });
                gap(ui);
                title(ui, tr!("Obiecte", "Objects"));
                ui.label(RichText::new(tr!("Pereți, pardoseli, tavane, uși, mobilier și țevi, recunoscute în scanare.", "Walls, floors, ceilings, doors, furniture and pipes recognised in the scan.")).size(12.0).color(p.dim));
                let busy = self.job.is_some();
                if ui.add_enabled_ui(self.cloud.is_some() && !busy, |ui| ui.add_sized([ui.available_width(), 32.0], egui::Button::new(tr!(format!("{}  Detectează obiecte", icon::CUBE_FOCUS), format!("{}  Detect objects", icon::CUBE_FOCUS))))).inner.clicked() {
                    self.find();
                }
                let mut removed = None;
                if let Some(d) = &self.detection {
                    for k in Kind::ALL {
                        let n = d.objects.iter().filter(|o| o.kind == k).count();
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut self.export_kinds[k as usize], "").on_hover_text(tr!("Intră în DXF", "Goes into the DXF"));
                            let c = kind_color(k);
                            let (r, _) = ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
                            ui.painter().rect_filled(r, 2.0, c);
                            ui.label(format!("{}  ·  {n}", k.name()));
                        });
                    }
                    ui.collapsing(tr!("Lista obiectelor", "Object list"), |ui| {
                        egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                            for (i, o) in d.objects.iter().enumerate() {
                                ui.horizontal(|ui| {
                                    let (r, _) = ui.allocate_exact_size(vec2(8.0, 8.0), Sense::hover());
                                    ui.painter().rect_filled(r, 2.0, kind_color(o.kind));
                                    ui.label(RichText::new(o.describe()).size(12.5));
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        if ui.add(egui::Button::new(icon::X).frame(false)).on_hover_text(tr!("Șterge obiectul", "Delete the object")).clicked() {
                                            removed = Some(i);
                                        }
                                    });
                                });
                            }
                        });
                    });
                }
                if let (Some(i), Some(d)) = (removed, &mut self.detection) {
                    d.remove(i);
                    self.shown_found = false;
                }
                if let Some(m) = &self.mesh {
                    gap(ui);
                    title(ui, tr!("Rezultat", "Result"));
                    row(ui, &p, tr!("Triunghiuri", "Triangles"), &thousands(m.faces.len() as u64));
                    row(ui, &p, tr!("Vârfuri", "Vertices"), &thousands(m.vertices.len() as u64));
                    row(ui, &p, tr!("Detaliu", "Detail"), &format!("{:.1} cm", self.info.0 * 100.0));
                    row(ui, &p, tr!("Timp", "Time"), &format!("{:.1} s", self.info.1));
                }
                });
                end_card(ui);
            });
        });
    }

    fn right(&mut self, ctx: &egui::Context) {
        if self.focus_mode && self.cloud.is_some() {
            return;
        }
        let p = self.pal();
        egui::SidePanel::right("right").default_width(250.0).width_range(230.0..=480.0).resizable(true).frame(panel(&p)).show(ctx, |ui| {
            // the cards reach into the panel's margin
            ui.visuals_mut().clip_rect_margin = 12.0;
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(10.0);
                ui.scope(|ui| {
                // nothing is wider than the panel: a long row would push the buttons out of sight
                ui.set_max_width(ui.available_width());
                ui.spacing_mut().slider_width = 90.0;
                if self.modelling {
                    self.model.ui_right(ui, &p);
                    end_card(ui);
                    ui.add_space(20.0);
                    let b = egui::Button::new(RichText::new(tr!(format!("{}  Exportă IFC", icon::EXPORT), format!("{}  Export IFC", icon::EXPORT))).color(p.on_accent)).fill(p.accent);
                    if ui.add_enabled_ui(self.job.is_none() && !self.model.members.is_empty(), |ui| ui.add_sized([ui.available_width(), 36.0], b)).inner.clicked() {
                        self.save_ifc();
                    }
                    return;
                }
                if self.contours {
                    if self.plan.ui_right(ui, &p) && self.job.is_none() {
                        self.save_contours();
                    }
                    end_card(ui);
                    if self.detection.is_some() {
                        ui.add_space(20.0);
                        let b = egui::Button::new(RichText::new(tr!(format!("{}  Exportă IFC", icon::EXPORT), format!("{}  Export IFC", icon::EXPORT))).color(p.on_accent)).fill(p.accent);
                        if ui.add_enabled_ui(self.job.is_none(), |ui| ui.add_sized([ui.available_width(), 34.0], b)).inner.clicked() {
                            self.save_ifc();
                        }
                    }
                    return;
                }
                title(ui, tr!("Straturi", "Layers"));
                let s = &mut self.scene;
                ui.checkbox(&mut s.points, tr!("Nor de puncte", "Point cloud"));
                if self.mesh.is_some() {
                    ui.checkbox(&mut s.mesh, tr!("Suprafață", "Surface"));
                    ui.add_enabled(s.mesh, egui::Checkbox::new(&mut s.wire, tr!("Muchiile triunghiurilor", "Triangle edges")));
                }
                ui.checkbox(&mut s.grid, tr!("Grilă la sol", "Ground grid"));
                ui.add_enabled(self.detection.is_some(), egui::Checkbox::new(&mut self.want_found, tr!("Obiecte detectate", "Detected objects")));
                gap(ui);
                title(ui, tr!("Culoare", "Colour"));
                let rgb = self.cloud.as_ref().is_some_and(|c| c.has_rgb);
                for (c, name) in [(Color::Rgb, tr!("Din scanare (RGB)", "From the scan (RGB)")), (Color::Height, tr!("Înălțime", "Height")), (Color::Intensity, tr!("Intensitate", "Intensity")), (Color::Class, tr!("Clasificare", "Classification")), (Color::Plain, tr!("Uniformă", "Uniform"))] {
                    ui.add_enabled_ui(c != Color::Rgb || rgb, |ui| ui.radio_value(&mut s.color, c, name));
                }
                gap(ui);
                title(ui, tr!("Aspect", "Appearance"));
                slider(ui, &p, tr!("Mărimea punctelor", "Point size"), egui::Slider::new(&mut s.point_size, 1.0..=8.0).max_decimals(1));
                let mut share = s.share * 100.0;
                slider(ui, &p, tr!("Puncte desenate", "Points drawn"), egui::Slider::new(&mut share, 2.0..=100.0).suffix(" %").max_decimals(0));
                s.share = share / 100.0;
                slider(ui, &p, tr!("Relief", "Relief"), egui::Slider::new(&mut s.relief, 0.0..=2.0).max_decimals(1));
                gap(ui);
                title(ui, tr!("Secțiune orizontală", "Horizontal section"));
                let (lo, hi) = (s.min[2], s.max[2]);
                if ui.checkbox(&mut self.cutting, tr!("Taie pe înălțime", "Cut by height")).changed() {
                    s.cut = if self.cutting { [lo, hi] } else { [f32::MIN, f32::MAX] };
                }
                if self.cutting {
                    let z0 = self.cloud.as_ref().map_or(0.0, |c| c.origin[2]) as f32;
                    let [mut a, mut b] = s.cut.map(|v| v + z0);
                    slider(ui, &p, tr!("De la", "From"), egui::Slider::new(&mut a, lo + z0..=hi + z0).suffix(" m").max_decimals(2));
                    slider(ui, &p, tr!("Până la", "To"), egui::Slider::new(&mut b, lo + z0..=hi + z0).suffix(" m").max_decimals(2));
                    s.cut = [a.min(b) - z0, b - z0];
                }
                });
                end_card(ui);
            });
        });
    }

    fn view(&mut self, ctx: &egui::Context) {
        let p = self.pal();
        egui::CentralPanel::default().frame(egui::Frame::none()).show(ctx, |ui| {
            if self.pano.open && self.cloud.is_some() {
                match self.pano.show(ui) {
                    Err(e) => self.message = e,
                    // an element on the point clicked in the panorama, as a click on the scan would
                    Ok(Some(at)) => {
                        if let Some(c) = self.cloud.clone() {
                            self.model.place(&c, [0, 1, 2].map(|k| (at[k] - c.origin[k]) as f32));
                            self.message = self.model.said().to_string();
                            self.modelling = true;
                        }
                    }
                    Ok(None) => {}
                }
                return;
            }
            let (rect, r) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
            if self.cloud.is_none() {
                return self.empty(ui, rect, &p);
            }
            if self.contours {
                // the contour window takes the whole area itself
                let c = self.cloud.clone().unwrap();
                ui.allocate_new_ui(egui::UiBuilder::new().max_rect(rect), |ui| self.plan.ui_view(ui, &p, &c));
                return;
            }
            // where a point of the scan lands on the screen, for the modelling handles and picks
            let (mvp, _, _) = self.scene.cam.matrix(rect.width() / rect.height().max(1.0), self.scene.min, self.scene.max);
            let proj = move |p: [f64; 3]| {
                let q = mvp * nalgebra::Vector4::new(p[0] as f32, p[1] as f32, p[2] as f32, 1.0);
                (q.w > 0.0).then(|| egui::pos2(rect.left() + (q.x / q.w + 1.0) * 0.5 * rect.width(), rect.top() + (1.0 - q.y / q.w) * 0.5 * rect.height()))
            };
            let held = self.sbox.ui(ui, &r, &proj) || (self.modelling && self.model.ui_handles(ui, &r, &proj));
            self.scene.clip = self.sbox.clip();
            self.model.bounds = self.sbox.on.then_some([self.sbox.lo, self.sbox.hi]);
            if self.modelling {
                self.model.keys(ui.ctx());
            }
            // a window to pick several modelled elements: Shift and drag with the left button
            if self.modelling && !held {
                if r.drag_started_by(egui::PointerButton::Primary) && (self.tool == Tool::Select || ui.input(|i| i.modifiers.shift)) {
                    self.window = ui.input(|i| i.pointer.press_origin()).map(|a| (a, a));
                }
                // the far corner follows the pointer; the last one seen is used when the button is let go
                if let (Some((a, b)), Some(now)) = (&mut self.window, ui.input(|i| i.pointer.latest_pos())) {
                    let _ = a;
                    *b = now;
                }
                if let Some((a, b)) = self.window {
                    let win = egui::Rect::from_two_pos(a, b);
                    ui.painter_at(rect).rect(win, 0.0, p.accent.gamma_multiply(0.15), egui::Stroke::new(1.2_f32, p.accent));
                    if r.drag_stopped() || !ui.input(|i| i.pointer.primary_down()) {
                        self.window = None;
                        self.model.select_window(win, &proj);
                        self.message = self.model.said().to_string();
                    }
                }
            }
            // the element picked in the list, or stepped to with the arrows: the view goes to it
            if let Some((lo, hi)) = self.model.take_focus() {
                self.scene.cam.fit(lo, hi);
            }
            // ---- camera
            let windowing = self.window.is_some();
            // the Select tool only exists in Modelling
            let tool = if self.tool == Tool::Select && !self.modelling { Tool::Orbit } else { self.tool };
            let s = &mut self.scene;
            let d = if held { egui::Vec2::ZERO } else { r.drag_delta() };
            if held || windowing || (tool == Tool::Select && r.dragged_by(egui::PointerButton::Primary)) {
            } else if r.dragged_by(egui::PointerButton::Primary) && !ui.input(|i| i.modifiers.shift) && tool == Tool::Orbit {
                s.cam.yaw -= d.x * 0.008;
                s.cam.pitch = (s.cam.pitch + d.y * 0.008).clamp(-1.55, 1.55);
            } else if r.dragged() {
                let [right, up, _] = s.cam.axes();
                let k = s.cam.pixel(rect.height());
                s.cam.target += (up * d.y - right * d.x) * k;
            }
            if r.hovered() {
                let size = (0..3).map(|k| s.max[k] - s.min[k]).fold(0.01, f32::max);
                let zoom = ui.input(|i| i.smooth_scroll_delta.y);
                s.cam.dist = (s.cam.dist * (-zoom * 0.0022).exp()).clamp(size * 0.002, size * 12.0);
            }
            if r.double_clicked() {
                s.cam.fit(self.core[0], self.core[1]);
            }
            if self.modelling && r.clicked() {
                if let (Some(m), Some(c)) = (r.interact_pointer_pos(), self.cloud.clone()) {
                    // a click on a modelled element selects it; anywhere else places a new one
                    if !self.model.select_at(m, &proj, ui.input(|i| i.modifiers.command)) {
                        if let Some(at) = self.pick(rect, m) {
                            self.model.place(&c, at);
                        }
                    }
                }
            }
            // the modelled elements show in the Modelling tab only; the scan alone is what opens
            // under the deviation map the elements would hide the very points it colours
            let solids = if self.modelling && !self.map { self.model.solids() } else { Vec::new() };
            if solids != self.solids {
                self.renderer.lock().unwrap().set_solids(solids.clone());
                self.solids = solids;
            }
            // ---- 3D
            let (renderer, scene) = (self.renderer.clone(), self.scene.clone());
            ui.painter().add(egui::PaintCallback {
                rect,
                callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |info, painter| {
                    let v = info.viewport_in_pixels();
                    renderer.lock().unwrap().paint(painter, [v.left_px, v.from_bottom_px, v.width_px, v.height_px], &scene);
                })),
            });
            self.overlay(ui, rect, &p);
            ui.painter_at(rect).extend(std::mem::take(&mut self.sbox.shapes));
            if self.modelling {
                if let Some(c) = self.cloud.clone() {
                    self.model.ui_inset(ui, rect, &p, &c);
                }
            }
        });
    }

    /// The scan point under the cursor: of those drawn within 6 px of it, the nearest to the eye.
    fn pick(&self, rect: egui::Rect, at: egui::Pos2) -> Option<[f32; 3]> {
        use rayon::prelude::*;
        let c = self.cloud.as_ref()?;
        let s = &self.scene;
        let (m, _, _) = s.cam.matrix(rect.width() / rect.height().max(1.0), s.min, s.max);
        let clip = s.clip;
        // only the cells whose box can be within 6 px of the cursor; of each, the share of its points that is drawn
        let rows = [0, 1].map(|r| (0..3).map(|k| m[(r, k)].powi(2)).sum::<f32>().sqrt());
        let scale = rect.width().max(rect.height()) * 0.5 * rows[0].max(rows[1]);
        let near = |lo: &[f32; 3], hi: &[f32; 3]| {
            let ctr = [0, 1, 2].map(|k| (lo[k] + hi[k]) * 0.5);
            let rad = (0..3).map(|k| ((hi[k] - lo[k]) * 0.5).powi(2)).sum::<f32>().sqrt();
            let q = m * nalgebra::Vector4::new(ctr[0], ctr[1], ctr[2], 1.0);
            if q.w <= rad.max(1e-3) {
                return true;
            }
            let (x, y) = (rect.left() + (q.x / q.w + 1.0) * 0.5 * rect.width(), rect.top() + (1.0 - q.y / q.w) * 0.5 * rect.height());
            ((x - at.x).powi(2) + (y - at.y).powi(2)).sqrt() <= rad * scale / q.w + 6.0
        };
        c.chunks(near)
            .into_par_iter()
            .flat_map_iter(|ch| ch[..((ch.len() as f32 * s.share).ceil() as usize).min(ch.len())].iter())
            .filter(|p| p.pos[2] >= s.cut[0] && p.pos[2] <= s.cut[1] && (0..3).all(|k| p.pos[k] >= clip[0][k] && p.pos[k] <= clip[1][k]))
            .filter_map(|p| {
                let q = m * nalgebra::Vector4::new(p.pos[0], p.pos[1], p.pos[2], 1.0);
                if q.w <= 0.0 {
                    return None;
                }
                let (x, y) = (rect.left() + (q.x / q.w + 1.0) * 0.5 * rect.width(), rect.top() + (1.0 - q.y / q.w) * 0.5 * rect.height());
                ((x - at.x).powi(2) + (y - at.y).powi(2) < 36.0).then_some((q.z / q.w, p.pos))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, p)| p)
    }

    /// The start screen.
    fn empty(&mut self, ui: &mut egui::Ui, rect: egui::Rect, p: &Palette) {
        ui.painter().rect_filled(rect, 0.0, if p.dark { p.bar } else { p.field });
        ui.allocate_new_ui(egui::UiBuilder::new().max_rect(egui::Rect::from_center_size(rect.center(), vec2(420.0, 230.0))), |ui| {
            ui.vertical_centered(|ui| {
                if self.job.is_some() {
                    ui.add_space(60.0);
                    ui.add(egui::Spinner::new().size(34.0).color(p.accent));
                    ui.add_space(10.0);
                    ui.label(RichText::new(tr!("Se încarcă scanarea…", "Loading the scan…")).size(16.0));
                    return;
                }
                ui.label(RichText::new(icon::CUBE_FOCUS).size(64.0).color(p.accent));
                ui.add_space(6.0);
                ui.label(RichText::new(tr!("Trage aici o scanare LAS, LAZ, E57, RCS…", "Drop a LAS, LAZ, E57, RCS… scan here")).font(bold(18.0)));
                ui.label(RichText::new(tr!("sau mai multe fișiere ale aceluiași obiect", "or several files of the same object")).color(p.dim));
                ui.add_space(10.0);
                let b = egui::Button::new(RichText::new(tr!(format!("{}  Alege fișiere", icon::FOLDER_OPEN), format!("{}  Choose files", icon::FOLDER_OPEN))).color(p.on_accent)).fill(p.accent);
                if ui.add_sized([180.0, 38.0], b).clicked() {
                    self.open();
                }
            });
        });
    }

    /// View buttons, axes, scale and height legend over the 3D view.
    fn overlay(&mut self, ui: &mut egui::Ui, rect: egui::Rect, p: &Palette) {
        use std::f32::consts::{FRAC_PI_2, FRAC_PI_4};
        let cam = &mut self.scene.cam;
        let mut y = rect.top() + 14.0;
        let mut button = |glyph: &str, tip: &str, on: bool, extra: f32| {
            let r = egui::Rect::from_min_size(pos2(rect.right() - 48.0, y), vec2(34.0, 34.0));
            y += 38.0 + extra;
            let res = ui.interact(r, ui.id().with(tip), Sense::click()).on_hover_text(tip);
            let fill = if on { p.accent } else if res.hovered() { p.line } else { p.panel };
            ui.painter().rect(r, 6.0, fill, Stroke::new(1.0_f32, p.line));
            ui.painter().text(r.center(), Align2::CENTER_CENTER, glyph, FontId::proportional(17.0), if on { p.on_accent } else { p.text });
            res.clicked()
        };
        if button(icon::CORNERS_OUT, tr!("Vezi tot (F)", "Fit all (F)"), false, 0.0) {
            cam.fit(self.core[0], self.core[1]);
        }
        // what a left drag does: turn the view, move it, or (Modelling) draw a selection window
        let tool = if self.tool == Tool::Select && !self.modelling { Tool::Orbit } else { self.tool };
        if button(icon::ARROWS_CLOCKWISE, tr!("Rotire: trage cu stânga ca să rotești vederea (O)", "Orbit: drag with the left button to turn the view (O)"), tool == Tool::Orbit, 0.0) {
            self.tool = Tool::Orbit;
        }
        if button(icon::HAND, tr!("Mutare: trage cu stânga ca să muți vederea (P) · și cu clic dreapta", "Pan: drag with the left button to move the view (P) · also with the right button"), tool == Tool::Pan, 0.0) {
            self.tool = Tool::Pan;
        }
        if self.modelling && button(icon::SELECTION, tr!("Fereastră: trage un dreptunghi peste elementele modelate (W) · și Shift + trage", "Window: drag a rectangle over the modelled elements (W) · also Shift + drag"), tool == Tool::Select, 0.0) {
            self.tool = Tool::Select;
        }
        if self.modelling && button(icon::CROSSHAIR, tr!("Vezi elementul ales (Z)", "Zoom to the picked element (Z)"), false, 0.0) {
            if let Some((lo, hi)) = self.model.selected_bounds() {
                cam.fit(lo, hi);
            }
        }

        for (glyph, tip, yaw, pitch) in [
            (icon::CUBE, tr!("Izometric", "Isometric"), -FRAC_PI_4, 0.6),
            (icon::ARROW_LINE_DOWN, tr!("De sus (T)", "Top (T)"), 0.0, 1.55),
            (icon::ARROW_LINE_UP, tr!("Din față", "Front"), 0.0, 0.0),
            (icon::ARROW_LINE_LEFT, tr!("Din dreapta", "Right"), FRAC_PI_2, 0.0),
        ] {
            if button(glyph, tip, false, if tip == tr!("Din dreapta", "Right") { 8.0 } else { 0.0 }) {
                (cam.yaw, cam.pitch) = (yaw, pitch);
            }
        }
        if button(icon::PERSPECTIVE, tr!("Vedere în perspectivă", "Perspective view"), !cam.ortho, 0.0) {
            cam.ortho = !cam.ortho;
        }
        if button(icon::CUBE_TRANSPARENT, tr!("Section box: lucrezi doar în cutie (în jurul elementului selectat, dacă e unul)", "Section box: work only inside the box (around the selected element, if any)"), self.sbox.on, 0.0) {
            let (lo, hi) = match self.model.selected_bounds().filter(|_| self.modelling) {
                Some(b) => b,
                None => (self.core[0], self.core[1]),
            };
            self.sbox.set(!self.sbox.on, lo, hi);
        }

        let paint = ui.painter();
        // axes
        let [right, up, back] = cam.axes();
        let c = pos2(rect.left() + 46.0, rect.bottom() - 46.0);
        let mut axes = [(0, "X", 0xE5584F), (1, "Y", 0x5DB85A), (2, "Z", 0x4C8DE8)];
        axes.sort_by(|a, b| back[a.0].total_cmp(&back[b.0]));
        for (k, name, rgb) in axes {
            let col = Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8);
            let e = c + vec2(right[k], -up[k]) * 28.0;
            paint.line_segment([c, e], Stroke::new(2.0_f32, col));
            paint.circle_filled(e, 7.5, col);
            paint.text(e, Align2::CENTER_CENTER, name, bold(10.5), Color32::WHITE);
        }
        // scale
        let px = cam.pixel(rect.height());
        let len = nice(px * 70.0);
        let w = len / px;
        let (x1, yb) = (rect.right() - 20.0, rect.bottom() - 18.0);
        let st = Stroke::new(1.5_f32, p.text);
        let back = egui::Rect::from_min_max(pos2(x1 - w - 10.0, yb - 25.0), pos2(x1 + 10.0, yb + 9.0));
        paint.rect_filled(back, 6.0, p.panel.gamma_multiply(0.85));
        paint.line_segment([pos2(x1 - w, yb), pos2(x1, yb)], st);
        for x in [x1 - w, x1] {
            paint.line_segment([pos2(x, yb - 4.0), pos2(x, yb + 4.0)], st);
        }
        let txt = if len >= 1.0 { format!("{len:.0} m") } else { format!("{:.0} cm", len * 100.0) };
        paint.text(pos2(x1 - w * 0.5, yb - 5.0), Align2::CENTER_BOTTOM, txt, FontId::proportional(12.0), p.text);
        // height legend
        if self.scene.color == Color::Height {
            let bar = egui::Rect::from_min_size(pos2(rect.left() + 18.0, rect.top() + 18.0), vec2(12.0, 160.0));
            for i in 0..80 {
                let [r, g, b] = turbo(0.94 - 0.88 * i as f32 / 79.0);
                let top = bar.top() + i as f32 * 2.0;
                paint.rect_filled(egui::Rect::from_min_size(pos2(bar.left(), top), vec2(12.0, 2.5)), 0.0, Color32::from_rgb(r, g, b));
            }
            let z0 = self.cloud.as_ref().map_or(0.0, |c| c.origin[2]);
            for (t, z) in [(0.0, self.scene.heights[1]), (0.5, (self.scene.heights[0] + self.scene.heights[1]) * 0.5), (1.0, self.scene.heights[0])] {
                paint.text(pos2(bar.right() + 7.0, bar.top() + t * 160.0), Align2::LEFT_CENTER, format!("{:.1} m", z as f64 + z0), FontId::proportional(12.0), p.text);
            }
        }
    }

    /// Tests: a picture of the window (PPM) when nothing is running any more.
    fn screenshot(&mut self, ctx: &egui::Context) {
        let Some(n) = self.shot.as_ref().map(|s| s.1) else { return };
        // tests: POINTLOOM_FPS=1 prints the mean time of the frames between 30 and 60, and one pick at the middle
        if std::env::var_os("POINTLOOM_FPS").is_some() && n > 30 {
            self.frame_ms.push(ctx.input(|i| i.unstable_dt) * 1000.0);
        }
        if n == 59 && std::env::var_os("POINTLOOM_FPS").is_some() {
            let mean = self.frame_ms.iter().sum::<f32>() / self.frame_ms.len().max(1) as f32;
            let r = ctx.screen_rect();
            let t = std::time::Instant::now();
            let hit = self.pick(r, r.center());
            eprintln!("frame {mean:.1} ms ({:.0} fps), pick {:.1} ms, hit {}", 1000.0 / mean.max(0.001), t.elapsed().as_secs_f32() * 1000.0, hit.is_some());
        }
        let Some((path, frames)) = &mut self.shot else { return };
        let image = ctx.input(|i| i.raw.events.iter().find_map(|e| if let egui::Event::Screenshot { image, .. } = e { Some(image.clone()) } else { None }));
        if let Some(img) = image {
            let mut out = format!("P6 {} {} 255\n", img.size[0], img.size[1]).into_bytes();
            out.extend(img.pixels.iter().flat_map(|c| [c.r(), c.g(), c.b()]));
            let _ = std::fs::write(path, out);
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        *frames = if self.job.is_some() { 0 } else { *frames + 1 };
        if *frames == 30 {
            let set = |n: &str| std::env::var(n).ok();
            if let Some(z) = set("POINTLOOM_ZOOM").and_then(|z| z.parse::<f32>().ok()) {
                self.scene.cam.dist /= z;
            }
            self.scene.wire |= set("POINTLOOM_WIRE").is_some();
            match set("POINTLOOM_COLOR").as_deref() {
                Some("height") => self.scene.color = Color::Height,
                Some("plain") => self.scene.color = Color::Plain,
                _ => {}
            }
        }
        if *frames == 60 {
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot);
        }
        ctx.request_repaint();
    }
}

impl eframe::App for App {
    /// Writes the last changes before the window closes.
    fn on_exit(&mut self, _: Option<&eframe::glow::Context>) {
        self.autosave(f64::INFINITY);
    }

    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        self.poll();
        if self.job.is_some() {
            ctx.request_repaint_after(std::time::Duration::from_millis(60));
        }
        let dropped: Vec<PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().filter_map(|f| f.path.clone()).collect());
        self.add(dropped);
        let (open, save, fit, top) =
            ctx.input(|i| (i.modifiers.command && i.key_pressed(Key::O), i.modifiers.command && i.key_pressed(Key::S), i.key_pressed(Key::F), i.key_pressed(Key::T)));
        // the panels give way only when the window is too narrow for them and a usable view
        self.focus_mode = ctx.screen_rect().width() < 1000.0;
        // one-letter keys for the 3D view, when no field is being typed in
        if self.cloud.is_some() && ctx.memory(|m| m.focused().is_none()) {
            let plain = ctx.input(|i| !i.modifiers.command && !i.modifiers.alt);
            let key = |k: Key| plain && ctx.input(|i| i.key_pressed(k));
            if key(Key::O) {
                self.tool = Tool::Orbit;
            }
            if key(Key::P) {
                self.tool = Tool::Pan;
            }
            if key(Key::W) && self.modelling {
                self.tool = Tool::Select;
            }
            if key(Key::Z) && self.modelling {
                if let Some((lo, hi)) = self.model.selected_bounds() {
                    self.scene.cam.fit(lo, hi);
                }
            }
        }
        if open {
            self.open();
        }
        if save && self.job.is_none() {
            self.save_project();
        }
        self.autosave(ctx.input(|i| i.time));
        // a quiet tick, so the last change is written even when nothing moves
        ctx.request_repaint_after(std::time::Duration::from_secs(3));
        if fit {
            self.scene.cam.fit(self.core[0], self.core[1]);
        }
        if top {
            (self.scene.cam.yaw, self.scene.cam.pitch) = (0.0, 1.55);
        }
        self.top_bar(ctx);
        self.status_bar(ctx);
        self.left(ctx);
        self.right(ctx);
        self.sync_view();
        self.view(ctx);
        self.screenshot(ctx);
    }
}

// ---------------------------------------------------------------- small widgets
/// Same colours as `klass` in the point shader.
const KIND_RGB: [[u8; 3]; 9] = [[222, 102, 82], [69, 140, 217], [140, 190, 235], [84, 158, 77], [170, 95, 200], [196, 140, 80], [230, 200, 90], [150, 120, 100], [247, 163, 36]];
fn kind_color(k: Kind) -> Color32 {
    let [r, g, b] = KIND_RGB[k as usize];
    Color32::from_rgb(r, g, b)
}
fn panel(p: &Palette) -> egui::Frame {
    egui::Frame::none().fill(p.panel).inner_margin(egui::Margin::same(16.0))
}
fn row(ui: &mut egui::Ui, p: &Palette, name: &str, value: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(name).color(p.dim));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(value));
    });
}
fn slider(ui: &mut egui::Ui, p: &Palette, name: &str, s: egui::Slider<'_>) {
    ui.label(RichText::new(name).size(12.5).color(p.dim));
    ui.spacing_mut().slider_width = (ui.available_width() - 86.0).max(60.0);
    ui.add(s);
}
/// One choice out of a few, side by side.
fn segments<T: PartialEq + Copy>(ui: &mut egui::Ui, p: &Palette, value: &mut T, all: &[(T, &str)]) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        let w = (ui.available_width() - 4.0 * (all.len() - 1) as f32) / all.len() as f32;
        for (v, name) in all {
            let on = *value == *v;
            let b = egui::Button::new(RichText::new(*name).color(if on { p.on_accent } else { p.text })).fill(if on { p.accent } else { p.field });
            if ui.add_sized([w, 30.0], b).clicked() {
                *value = *v;
            }
        }
    });
}
/// 4199714 -> "4 199 714"
pub(super) fn thousands(n: u64) -> String {
    let s = n.to_string();
    let mut out = String::new();
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i) % 3 == 0 {
            out.push('\u{a0}');
        }
        out.push(c);
    }
    out
}

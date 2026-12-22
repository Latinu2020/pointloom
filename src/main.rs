#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

#[macro_use]
mod i18n;
mod gui;
mod processing;

use processing::{cloud::Cloud, export::export, reconstruct, Params, Quality, Surface};
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;

fn usage() -> &'static str {
    tr!(
        "Pointloom - scanări LAS / LAZ / E57 -> mesh, obiecte, contururi

  pointloom.exe [fișiere ...]                   deschide interfața
  pointloom.exe --revit <fișier.revit.txt>      pornit de butonul Pointloom din Revit: „Trimite în Revit” scrie acolo
  pointloom.exe mesh <fișiere ...> -o <ieșire.obj|ply|stl> [opțiuni]
  pointloom.exe detect <fișiere ...> -o <ieșire.dxf|ifc>   pereți, planșee, uși, mobilier, țevi ca desen DXF sau model IFC

  --quality rapid|normal|fin    densitatea suprafeței (implicit normal)
  --solid                       solid închis (Poisson)
  --cell <m>                    distanța dintre puncte, în metri (implicit automată)
  --smooth <n>                  netezire 0..10 (implicit 3)",
        "Pointloom - LAS / LAZ / E57 scans -> meshes, objects, contours

  pointloom.exe [files ...]                     open the interface
  pointloom.exe --revit <file.revit.txt>        started by the Pointloom button in Revit: 'Send to Revit' writes there
  pointloom.exe mesh <files ...> -o <output.obj|ply|stl> [options]
  pointloom.exe detect <files ...> -o <output.dxf|ifc>  walls, floors, doors, furniture, pipes as a DXF drawing or an IFC model

  --quality rapid|normal|fin    surface density (default normal)
  --solid                       closed solid (Poisson)
  --cell <m>                    point spacing in metres (default automatic)
  --smooth <n>                  smoothing 0..10 (default 3)"
    )
}

fn cli(args: &[String]) -> anyhow::Result<()> {
    let (mut inputs, mut out, mut p) = (Vec::new(), None, Params::default());
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = || it.next().ok_or_else(|| tr!(anyhow::anyhow!("Lipsește valoarea pentru {a}"), anyhow::anyhow!("Missing value for {a}")));
        match a.as_str() {
            "-o" | "--out" => out = Some(PathBuf::from(value()?)),
            "--quality" => {
                p.quality = match value()?.as_str() {
                    "rapid" => Quality::Fast,
                    "normal" => Quality::Normal,
                    "fin" => Quality::Fine,
                    v => tr!(anyhow::bail!("Calitate necunoscută: {v}"), anyhow::bail!("Unknown quality: {v}")),
                }
            }
            "--solid" => p.surface = Surface::Closed,
            "--cell" => p.cell = value()?.parse()?,
            "--smooth" => p.smooth = value()?.parse::<usize>()?.min(10),
            _ if a.starts_with('-') => anyhow::bail!("{}\n\n{}", tr!(format!("Opțiune necunoscută: {a}"), format!("Unknown option: {a}")), usage()),
            _ => inputs.push(PathBuf::from(a)),
        }
    }
    anyhow::ensure!(!inputs.is_empty(), "{}", usage());
    let out = out.unwrap_or_else(|| inputs[0].with_extension("obj"));
    let never = AtomicBool::new(false);
    let t = std::time::Instant::now();
    let cloud = Cloud::load(&inputs, &never, &|_, _| {})?;
    tr!(println!("{} puncte citite în {:.1} s", cloud.points.len(), t.elapsed().as_secs_f32()), println!("{} points read in {:.1} s", cloud.points.len(), t.elapsed().as_secs_f32()));
    let t = std::time::Instant::now();
    let (mesh, cell) = reconstruct(&cloud, &p, &never, &|f, m| println!("{:3.0}% {m} ({:.1} s)", f * 100.0, t.elapsed().as_secs_f32()))?;
    tr!(println!("{} vârfuri, {} triunghiuri, celula {cell:.3} m, {:.1} s", mesh.vertices.len(), mesh.faces.len(), t.elapsed().as_secs_f32()), println!("{} vertices, {} triangles, cell {cell:.3} m, {:.1} s", mesh.vertices.len(), mesh.faces.len(), t.elapsed().as_secs_f32()));
    export(&mesh, &out)?;
    println!("{}", out.display());
    Ok(())
}

/// `detect <files> -o out.dxf`: walls, floors, roofs and pipes as a DXF drawing.
fn detect_cli(args: &[String]) -> anyhow::Result<()> {
    let out = args.iter().position(|a| a == "-o").and_then(|i| args.get(i + 1)).map(PathBuf::from);
    let inputs: Vec<PathBuf> = args.iter().filter(|a| [".laz", ".las", ".e57", ".pts", ".xyz", ".ptx", ".ply", ".rcs"].iter().any(|x| a.to_lowercase().ends_with(x))).map(PathBuf::from).collect();
    anyhow::ensure!(!inputs.is_empty(), "{}", usage());
    let out = out.unwrap_or_else(|| inputs[0].with_extension("dxf"));
    let never = AtomicBool::new(false);
    let cloud = Cloud::load(&inputs, &never, &|_, _| {})?;
    let t = std::time::Instant::now();
    let quality = match args.iter().position(|a| a == "--quality").and_then(|i| args.get(i + 1)).map(String::as_str) {
        None | Some("normal") => Quality::Normal,
        Some("rapid") => Quality::Fast,
        Some("fin") => Quality::Fine,
        Some(v) => tr!(anyhow::bail!("Calitate necunoscută: {v}"), anyhow::bail!("Unknown quality: {v}")),
    };
    let d = processing::detect(&cloud, quality, &never, &|_, _| {})?;
    tr!(println!("{} obiecte în {:.1} s (puncte la {:.1} cm)", d.objects.len(), t.elapsed().as_secs_f32(), d.spacing * 100.0), println!("{} objects in {:.1} s (points at {:.1} cm)", d.objects.len(), t.elapsed().as_secs_f32(), d.spacing * 100.0));
    for k in processing::Kind::ALL {
        let all: Vec<_> = d.objects.iter().filter(|o| o.kind == k).collect();
        println!("  {}: {}", k.name(), all.len());
        for o in all.iter().take(6) {
            println!("      {}", o.describe());
        }
    }
    let all: Vec<_> = d.objects.iter().collect();
    if out.extension().is_some_and(|e| e.eq_ignore_ascii_case("ifc")) {
        processing::ifc::write(&all, &[], &[], d.origin, &out)?;
    } else {
        processing::dxf::write(&all, &[], d.origin, &out)?;
    }
    println!("{}", out.display());
    Ok(())
}

fn main() {
    i18n::detect();
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("mesh") => {
            if let Err(e) = cli(&args[1..]) {
                eprintln!("{e:#}");
                std::process::exit(1);
            }
            return;
        }
        Some("detect") => {
            if let Err(e) = detect_cli(&args[1..]) {
                eprintln!("{e:#}");
                std::process::exit(1);
            }
            return;
        }
        Some("info") => {
            let files: Vec<PathBuf> = args[1..].iter().map(PathBuf::from).collect();
            match Cloud::load(&files, &AtomicBool::new(false), &|_, _| {}) {
                Ok(c) => {
                    let mut h = [0usize; 256];
                    c.points.iter().for_each(|p| h[p.class as usize] += 1);
                    println!("{} puncte, clase: {:?}", c.points.len(), h.iter().enumerate().filter(|x| *x.1 > 0).collect::<Vec<_>>());
                }
                Err(e) => eprintln!("{e:#}"),
            }
            return;
        }
        Some("-h" | "--help") => return println!("{}", usage()),
        _ => {}
    }
    let mut args = args;
    // started by the Pointloom button in Revit: the file its Import button reads
    let revit = args.iter().position(|a| a == "--revit").filter(|i| i + 1 < args.len()).map(|i| PathBuf::from(args.drain(i..i + 2).nth(1).unwrap_or_default()));
    let files = args.into_iter().map(PathBuf::from).collect();
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default().with_title("Pointloom").with_inner_size([1440.0, 900.0]).with_min_inner_size([980.0, 620.0]),
        ..Default::default()
    };
    if let Err(e) = eframe::run_native("Pointloom", options, Box::new(|cc| Ok(Box::new(gui::App::new(cc, files, revit))))) {
        rfd::MessageDialog::new().set_title("Pointloom").set_description(tr!(format!("Fereastra nu a putut porni: {e}"), format!("The window could not start: {e}"))).show();
    }
}

//! Reconstrucție Poisson (tip MeshLab): rezolvă ecuația Poisson
//! ∇²χ = ∇·V pe o grilă regulată, unde V este câmpul de normale
//! orientate împrăștiat (splatat) din puncte, apoi extrage izosuprafața
//! χ = iso prin marching tetrahedra. Rezultatul e un **solid închis și
//! neted** — suprafața se închide automat peste goluri, ca în
//! „Surface Reconstruction: Screened Poisson" din MeshLab.
//!
//! Rezolvarea e exactă și rapidă: transformarea DST-I separabilă
//! diagonalizează perfect operatorul Laplacian cu centrări Dirichlet
//! (χ = 0 pe granița grilei, care e extinsă cu margine în jurul norului).

use anyhow::Result;
use nalgebra::{Point3, Unit, Vector3};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

/// The closed surface, in the coordinates of the input points.
#[allow(dead_code)]
pub struct Mesh {
    pub vertices: Vec<Point3<f64>>,
    pub faces: Vec<[usize; 3]>,
    pub normals: Vec<Unit<Vector3<f64>>>,
}

struct Grid {
    min: [f64; 3],
    h: f64,
    nx: usize,
    ny: usize,
    nz: usize,
}

impl Grid {
    fn idx(&self, x: usize, y: usize, z: usize) -> usize {
        (x * self.ny + y) * self.nz + z
    }
    fn pos(&self, ix: usize, iy: usize, iz: usize) -> [f64; 3] {
        [
            self.min[0] + ix as f64 * self.h,
            self.min[1] + iy as f64 * self.h,
            self.min[2] + iz as f64 * self.h,
        ]
    }
    fn total(&self) -> usize {
        self.nx * self.ny * self.nz
    }
}

/// Transformare DST-I ortonormală pe o axă, in-place, pe un array plat
/// indexat `(x·my + y)·mz + z`. Matricea e simetrică, deci aceeași
/// transformare e și inversa (proprietatea DST-I ortonormale).
fn dst_axis(data: &mut [f64], dims: [usize; 3], axis: usize) {
    let m = dims[axis];
    if m < 2 {
        return;
    }
    let norm = (2.0 / (m + 1) as f64).sqrt();
    let mut s = vec![0.0f64; m * m];
    for k in 0..m {
        for j in 0..m {
            s[k * m + j] = norm * (std::f64::consts::PI * ((k + 1) * (j + 1)) as f64 / (m + 1) as f64).sin();
        }
    }
    let strides = [dims[1] * dims[2], dims[2], 1];
    let st = strides[axis];
    let others: Vec<usize> = (0..3).filter(|&a| a != axis).collect();
    let mut line = vec![0.0f64; m];
    let mut out = vec![0.0f64; m];
    for a in 0..dims[others[0]] {
        for b in 0..dims[others[1]] {
            let mut coord = [0usize; 3];
            coord[others[0]] = a;
            coord[others[1]] = b;
            let base = coord[0] * strides[0] + coord[1] * strides[1] + coord[2] * strides[2];
            for t in 0..m {
                line[t] = data[base + t * st];
            }
            for k in 0..m {
                let mut sum = 0.0;
                for j in 0..m {
                    sum += s[k * m + j] * line[j];
                }
                out[k] = sum;
            }
            for t in 0..m {
                data[base + t * st] = out[t];
            }
        }
    }
}

/// Eșantionare trilineară a unui câmp pe grilă la poziția `p` (în coordonate lumea).
fn sample(grid: &Grid, field: &[f64], p: [f64; 3]) -> f64 {
    let mut g = [0.0f64; 3];
    let n = [grid.nx, grid.ny, grid.nz];
    for a in 0..3 {
        let v = (p[a] - grid.min[a]) / grid.h;
        g[a] = v.clamp(0.0, (n[a] - 1) as f64 - 1e-6);
    }
    let b = [g[0].floor() as usize, g[1].floor() as usize, g[2].floor() as usize];
    let f = [g[0] - b[0] as f64, g[1] - b[1] as f64, g[2] - b[2] as f64];
    let mut acc = 0.0;
    for dx in 0..2 {
        for dy in 0..2 {
            for dz in 0..2 {
                let w = (if dx == 1 { f[0] } else { 1.0 - f[0] })
                    * (if dy == 1 { f[1] } else { 1.0 - f[1] })
                    * (if dz == 1 { f[2] } else { 1.0 - f[2] });
                acc += w * field[grid.idx(b[0] + dx, b[1] + dy, b[2] + dz)];
            }
        }
    }
    acc
}

fn gradient(grid: &Grid, field: &[f64], p: [f64; 3]) -> Vector3<f64> {
    let e = grid.h * 0.5;
    let mut g = Vector3::zeros();
    for a in 0..3 {
        let mut pp = p;
        let mut pm = p;
        pp[a] += e;
        pm[a] -= e;
        g[a] = (sample(grid, field, pp) - sample(grid, field, pm)) / (2.0 * e);
    }
    g
}

/// Reconstrucție Poisson. `resolution` = numărul de celule pe axa cea mai
/// lungă (ca „grid resolution" din MeshLab; 48–128 practic).
pub fn poisson_mesh(
    points: &[Point3<f64>],
    normals: &[Unit<Vector3<f64>>],
    resolution: usize,
    cancel: &AtomicBool,
    progress: &mut dyn FnMut(f32, &str),
) -> Result<Mesh> {
    if points.len() < 50 || normals.len() != points.len() {
        anyhow::bail!(tr!("Poisson: prea puține puncte sau normale lipsă.", "Poisson: too few points or missing normals."));
    }
    let cancelled = || cancel.load(Ordering::Relaxed);
    if cancelled() {
        anyhow::bail!(tr!("Oprit de utilizator", "Stopped by the user"));
    }

    // --- Grilă cu margine în jurul norului ---
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for p in points {
        let c = [p.x, p.y, p.z];
        for a in 0..3 {
            mn[a] = mn[a].min(c[a]);
            mx[a] = mx[a].max(c[a]);
        }
    }
    let span = [mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]];
    let span_max = span.iter().cloned().fold(0.0f64, f64::max).max(1e-6);
    let pad = span_max * 0.07;
    let mut res = resolution.clamp(24, 160);
    let (grid, h) = loop {
        let padded_max = span_max + 2.0 * pad;
        let h = padded_max / (res - 1).max(1) as f64;
        let n = [
            (((span[0] + 2.0 * pad) / h).ceil() as usize + 1).max(8),
            (((span[1] + 2.0 * pad) / h).ceil() as usize + 1).max(8),
            (((span[2] + 2.0 * pad) / h).ceil() as usize + 1).max(8),
        ];
        let total = n[0] * n[1] * n[2];
        if total <= 4_500_000 || res <= 32 {
            let g = Grid {
                min: [mn[0] - pad, mn[1] - pad, mn[2] - pad],
                h,
                nx: n[0],
                ny: n[1],
                nz: n[2],
            };
            break (g, h);
        }
        res -= 8;
    };
    let total = grid.total();

    // --- Splat normals -> vector field + weights (trilinear) ---
    progress(0.70, tr!("Poisson: împrăștierea normalelor pe grilă...", "Poisson: spreading the normals on the grid..."));
    let mut vx = vec![0.0f64; total];
    let mut vy = vec![0.0f64; total];
    let mut vz = vec![0.0f64; total];
    let mut wt = vec![0.0f64; total];
    let n = [grid.nx, grid.ny, grid.nz];
    for (p, nor) in points.iter().zip(normals.iter()) {
        let c = [p.x, p.y, p.z];
        let mut g = [0.0f64; 3];
        let mut base = [0usize; 3];
        let mut frac = [0.0f64; 3];
        for a in 0..3 {
            let v = ((c[a] - grid.min[a]) / h).clamp(0.0, (n[a] - 2) as f64);
            base[a] = v.floor() as usize;
            frac[a] = v - base[a] as f64;
            g[a] = v;
        }
        let _ = g;
        for dx in 0..2 {
            for dy in 0..2 {
                for dz in 0..2 {
                    let w = (if dx == 1 { frac[0] } else { 1.0 - frac[0] })
                        * (if dy == 1 { frac[1] } else { 1.0 - frac[1] })
                        * (if dz == 1 { frac[2] } else { 1.0 - frac[2] });
                    if w <= 0.0 {
                        continue;
                    }
                    let id = grid.idx(base[0] + dx, base[1] + dy, base[2] + dz);
                    vx[id] += nor.x * w;
                    vy[id] += nor.y * w;
                    vz[id] += nor.z * w;
                    wt[id] += w;
                }
            }
        }
    }
    // Medie ponderată per nod => câmp vectorial V (0 unde nu sunt date).
    for id in 0..total {
        let w = wt[id];
        if w > 1e-9 {
            vx[id] /= w;
            vy[id] /= w;
            vz[id] /= w;
        } else {
            vx[id] = 0.0;
            vy[id] = 0.0;
            vz[id] = 0.0;
        }
    }
    drop(wt);
    if cancelled() {
        anyhow::bail!(tr!("Oprit de utilizator", "Stopped by the user"));
    }

    // --- Divergența și membrul drept (-div V) pentru interior ---
    progress(0.76, tr!("Poisson: rezolvarea ecuației (DST)...", "Poisson: solving the equation (DST)..."));
    let (mx_i, my_i, mz_i) = (grid.nx - 2, grid.ny - 2, grid.nz - 2);
    let mut rhs = vec![0.0f64; mx_i * my_i * mz_i];
    let ridx = |x: usize, y: usize, z: usize| (x * my_i + y) * mz_i + z;
    let inv2h = 1.0 / (2.0 * h);
    for ix in 1..grid.nx - 1 {
        for iy in 1..grid.ny - 1 {
            for iz in 1..grid.nz - 1 {
                let div = (vx[grid.idx(ix + 1, iy, iz)] - vx[grid.idx(ix - 1, iy, iz)])
                    + (vy[grid.idx(ix, iy + 1, iz)] - vy[grid.idx(ix, iy - 1, iz)])
                    + (vz[grid.idx(ix, iy, iz + 1)] - vz[grid.idx(ix, iy, iz - 1)]);
                rhs[ridx(ix - 1, iy - 1, iz - 1)] = -div * inv2h;
            }
        }
    }
    drop(vx);
    drop(vy);
    drop(vz);

    // --- DST-I pe fiecare axă, împărțire la valorile proprii, inversă ---
    let dims = [mx_i, my_i, mz_i];
    for axis in 0..3 {
        dst_axis(&mut rhs, dims, axis);
    }
    let eig = |m: usize, k: usize| -> f64 {
        2.0 - 2.0 * (std::f64::consts::PI * (k + 1) as f64 / (m + 1) as f64).cos()
    };
    let h2 = h * h;
    for kx in 0..mx_i {
        for ky in 0..my_i {
            for kz in 0..mz_i {
                let lam = (eig(mx_i, kx) + eig(my_i, ky) + eig(mz_i, kz)) / h2;
                let id = ridx(kx, ky, kz);
                rhs[id] /= lam;
            }
        }
    }
    for axis in 0..3 {
        dst_axis(&mut rhs, dims, axis);
    }
    if cancelled() {
        anyhow::bail!(tr!("Oprit de utilizator", "Stopped by the user"));
    }

    // χ complet (0 pe graniță = condiții Dirichlet).
    let mut chi = vec![0.0f64; total];
    for ix in 1..grid.nx - 1 {
        for iy in 1..grid.ny - 1 {
            for iz in 1..grid.nz - 1 {
                chi[grid.idx(ix, iy, iz)] = rhs[ridx(ix - 1, iy - 1, iz - 1)];
            }
        }
    }
    drop(rhs);

    // --- Iso: media χ în punctele de intrare (ca în literatura Poisson) ---
    let mut iso_sum = 0.0;
    for p in points {
        iso_sum += sample(&grid, &chi, [p.x, p.y, p.z]);
    }
    let iso = iso_sum / points.len() as f64;
    if !iso.is_finite() {
        anyhow::bail!(tr!("Poisson: soluție numerică invalidă.", "Poisson: invalid numerical solution."));
    }

    progress(0.86, tr!("Poisson: extragerea suprafeței (marching tetrahedra)...", "Poisson: extracting the surface (marching tetrahedra)..."));
    let mesh = extract_iso(&grid, &chi, iso, cancel)?;
    if mesh.vertices.is_empty() || mesh.faces.is_empty() {
        anyhow::bail!(
            tr!("Poisson nu a produs o suprafață — încearcă o rezoluție mai mare sau metoda locală.", "Poisson produced no surface - try a higher resolution or the local method.")
        );
    }
    progress(0.94, tr!("Poisson: normale din gradientul soluției...", "Poisson: normals from the solution gradient..."));
    Ok(mesh)
}

/// Extrage izosuprafața χ = iso prin marching tetrahedra (6 tetrâedri/celula).
fn extract_iso(
    grid: &Grid,
    chi: &[f64],
    iso: f64,
    cancel: &AtomicBool,
) -> Result<Mesh> {
    let val = |ix: usize, iy: usize, iz: usize| chi[grid.idx(ix, iy, iz)] - iso;
    let corners: [(i32, i32, i32); 8] = [
        (0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0),
        (0, 0, 1), (1, 0, 1), (0, 1, 1), (1, 1, 1),
    ];
    let tets: [[usize; 4]; 6] = [
        [0, 1, 3, 7], [0, 3, 2, 7], [0, 2, 6, 7],
        [0, 6, 4, 7], [0, 4, 5, 7], [0, 5, 1, 7],
    ];
    let edges: [(usize, usize); 6] = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];

    let mut vertices: Vec<Point3<f64>> = Vec::new();
    let mut faces: Vec<[usize; 3]> = Vec::new();
    let mut cache: HashMap<(u32, u32), usize> = HashMap::new();

    let node_id = |ix: usize, iy: usize, iz: usize| -> u32 {
        ((ix * grid.ny + iy) * grid.nz + iz) as u32
    };

    let mut cells = 0u64;
    for ix in 0..grid.nx - 1 {
        for iy in 0..grid.ny - 1 {
            for iz in 0..grid.nz - 1 {
                cells += 1;
                if cells & 0xFFFF == 0 && cancel.load(Ordering::Relaxed) {
                    anyhow::bail!(tr!("Oprit de utilizator", "Stopped by the user"));
                }
                // Valori la colțurile celulei; sar peste celulele uniforme.
                let mut cval = [0.0f64; 8];
                let mut any_in = false;
                let mut any_out = false;
                for (ci, &(dx, dy, dz)) in corners.iter().enumerate() {
                    let v = val(ix + dx as usize, iy + dy as usize, iz + dz as usize);
                    cval[ci] = v;
                    if v > 0.0 { any_in = true; } else { any_out = true; }
                }
                if !any_in || !any_out {
                    continue;
                }
                let cpos: [[f64; 3]; 8] = std::array::from_fn(|ci| {
                    let (dx, dy, dz) = corners[ci];
                    grid.pos(ix + dx as usize, iy + dy as usize, iz + dz as usize)
                });

                for tet in &tets {
                    let tv: [f64; 4] = std::array::from_fn(|i| cval[tet[i]]);
                    let inside: [bool; 4] = std::array::from_fn(|i| tv[i] > 0.0);
                    let nin = inside.iter().filter(|&&b| b).count();
                    if nin == 0 || nin == 4 {
                        continue;
                    }
                    // Puncte de intersecție pe muchiile care taie suprafața.
                    let mut pts: Vec<usize> = Vec::with_capacity(4);
                    for &(a, b) in &edges {
                        if inside[a] == inside[b] {
                            continue;
                        }
                        let ca = tet[a];
                        let cb = tet[b];
                        let na = (
                            ix + corners[ca].0 as usize,
                            iy + corners[ca].1 as usize,
                            iz + corners[ca].2 as usize,
                        );
                        let nb = (
                            ix + corners[cb].0 as usize,
                            iy + corners[cb].1 as usize,
                            iz + corners[cb].2 as usize,
                        );
                        let ida = node_id(na.0, na.1, na.2);
                        let idb = node_id(nb.0, nb.1, nb.2);
                        let key = if ida < idb { (ida, idb) } else { (idb, ida) };
                        let vi = *cache.entry(key).or_insert_with(|| {
                            let (va, vb) = (cval[ca], cval[cb]);
                            let t = (va / (va - vb)).clamp(0.0, 1.0);
                            let pa = cpos[ca];
                            let pb = cpos[cb];
                            vertices.push(Point3::new(
                                pa[0] + (pb[0] - pa[0]) * t,
                                pa[1] + (pb[1] - pa[1]) * t,
                                pa[2] + (pb[2] - pa[2]) * t,
                            ));
                            vertices.len() - 1
                        });
                        pts.push(vi);
                    }
                    if pts.len() < 3 {
                        continue;
                    }
                    // Orientare: normala feței spre exterior = direcția
                    // gradientului lui χ (pentru convenția RHS = -div V,
                    // χ crește către exterior; verificat empiric pe sferă).
                    let emit = |tri: [usize; 3], vertices: &Vec<Point3<f64>>, faces: &mut Vec<[usize; 3]>| {
                        let (a, b, c) = (vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]);
                        let n = (b - a).cross(&(c - a));
                        if n.norm_squared() < 1e-20 {
                            return;
                        }
                        let cen = Point3::new(
                            (a.x + b.x + c.x) / 3.0,
                            (a.y + b.y + c.y) / 3.0,
                            (a.z + b.z + c.z) / 3.0,
                        );
                        let g = gradient(grid, chi, [cen.x, cen.y, cen.z]);
                        if n.dot(&g) < 0.0 {
                            faces.push([tri[0], tri[2], tri[1]]);
                        } else {
                            faces.push(tri);
                        }
                    };
                    if pts.len() == 3 {
                        emit([pts[0], pts[1], pts[2]], &vertices, &mut faces);
                    } else {
                        // Patrulater: ordonează după unghi în planul lui.
                        let p3: Vec<Point3<f64>> = pts.iter().map(|&i| vertices[i]).collect();
                        let cen = Point3::new(
                            p3.iter().map(|p| p.x).sum::<f64>() / 4.0,
                            p3.iter().map(|p| p.y).sum::<f64>() / 4.0,
                            p3.iter().map(|p| p.z).sum::<f64>() / 4.0,
                        );
                        let nrm = (p3[1] - cen).cross(&(p3[2] - cen));
                        let u = p3[0] - cen;
                        let un = if u.norm_squared() > 1e-20 { u.normalize() } else { Vector3::x() };
                        let vn = if nrm.norm_squared() > 1e-20 {
                            nrm.normalize().cross(&un)
                        } else {
                            Vector3::y()
                        };
                        let mut idx: Vec<usize> = (0..4).collect();
                        idx.sort_by(|&i, &j| {
                            let (pi, pj) = (p3[i] - cen, p3[j] - cen);
                            let ai = pi.dot(&vn).atan2(pi.dot(&un));
                            let aj = pj.dot(&vn).atan2(pj.dot(&un));
                            ai.partial_cmp(&aj).unwrap_or(std::cmp::Ordering::Equal)
                        });
                        let q: Vec<usize> = idx.iter().map(|&i| pts[i]).collect();
                        emit([q[0], q[1], q[2]], &vertices, &mut faces);
                        emit([q[0], q[2], q[3]], &vertices, &mut faces);
                    }
                }
            }
        }
    }

    // Normale din gradient: n = ∇χ / |∇χ| (spre exterior, vezi nota de la emit).
    let normals: Vec<Unit<Vector3<f64>>> = vertices
        .iter()
        .map(|v| {
            let g = gradient(grid, chi, [v.x, v.y, v.z]);
            if g.norm_squared() > 1e-18 {
                Unit::new_normalize(g)
            } else {
                Unit::new_normalize(Vector3::z())
            }
        })
        .collect();

    Ok(Mesh {
        vertices,
        faces,
        normals,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sphere_points(n: usize, radius: f64) -> (Vec<Point3<f64>>, Vec<Unit<Vector3<f64>>>) {
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        let ga = std::f64::consts::PI * (3.0 - 5.0f64.sqrt());
        for i in 0..n {
            let y = 1.0 - (i as f64 / (n - 1) as f64) * 2.0;
            let r = (1.0 - y * y).max(0.0).sqrt();
            let th = ga * i as f64;
            let dir = Vector3::new(th.cos() * r, y, th.sin() * r);
            pts.push(Point3::new(dir.x * radius, dir.y * radius, dir.z * radius));
            nrms.push(Unit::new_normalize(dir));
        }
        (pts, nrms)
    }

    #[test]
    fn poisson_closes_a_sphere() {
        let (pts, nrms) = sphere_points(1_500, 1.2);
        let cancel = AtomicBool::new(false);
        let mut noop = |_: f32, _: &str| {};
        let mesh = poisson_mesh(&pts, &nrms, 48, &cancel, &mut noop).expect("poisson sphere");
        assert!(mesh.faces.len() > 200, "prea puține fețe: {}", mesh.faces.len());
        assert!(mesh.vertices.len() > 100);
        // Vârfurile trebuie să stea pe sferă (r≈1.2) și normalele spre exterior.
        let mut good = 0usize;
        for (v, n) in mesh.vertices.iter().zip(mesh.normals.iter()) {
            let r = v.coords.norm();
            if (r - 1.2).abs() < 0.3 && v.coords.dot(&**n) > 0.5 * r {
                good += 1;
            }
        }
        {
            let mut radii: Vec<f64> = mesh.vertices.iter().map(|v| v.coords.norm()).collect();
            radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let outw = mesh
                .vertices
                .iter()
                .zip(mesh.normals.iter())
                .filter(|(v, n)| v.coords.dot(&**n) > 0.0)
                .count();
            eprintln!(
                "poisson sphere: verts={} faces={} r_p10={:.3} r_p50={:.3} r_p90={:.3} outward_normals={}/{}",
                mesh.vertices.len(),
                mesh.faces.len(),
                radii[radii.len() / 10],
                radii[radii.len() / 2],
                radii[radii.len() * 9 / 10],
                outw,
                mesh.vertices.len()
            );
        }
        assert!(
            good * 2 > mesh.vertices.len(),
            "doar {good}/{} vârfuri pe sferă cu normale exterioare",
            mesh.vertices.len()
        );
        // Solid închis: aproape nicio muchie de graniță (folosită de o singură față).
        let mut edge_use: HashMap<(usize, usize), usize> = HashMap::new();
        for f in &mesh.faces {
            for k in 0..3 {
                let a = f[k];
                let b = f[(k + 1) % 3];
                *edge_use.entry(if a < b { (a, b) } else { (b, a) }).or_insert(0) += 1;
            }
        }
        let boundary = edge_use.values().filter(|&&c| c == 1).count();
        assert!(
            boundary * 10 < edge_use.len(),
            "suprafața nu e închisă: {boundary}/{} muchii de graniță",
            edge_use.len()
        );
    }
}

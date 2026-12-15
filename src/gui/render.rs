//! The 3D view, drawn by the graphics card: every point and every triangle, with a depth buffer. The scene goes
//! into a texture twice the size of the view (smooth edges), then eye-dome lighting gives it depth.
use crate::processing::cloud::Cell;
use crate::processing::{Cloud, Mesh};
use eframe::egui_glow::Painter;
use eframe::glow::{self, HasContext};
use nalgebra::{Matrix4, Orthographic3, Perspective3, Point3, Vector3};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Color {
    Rgb = 0,
    Height = 1,
    Intensity = 2,
    Class = 3,
    Plain = 4,
}

#[derive(Clone, Copy)]
pub struct Camera {
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub target: Vector3<f32>,
    pub ortho: bool,
}

const FOV: f32 = 0.7;

impl Camera {
    pub fn fit(&mut self, min: [f32; 3], max: [f32; 3]) {
        let (a, b) = (Vector3::from(min), Vector3::from(max));
        self.target = (a + b) * 0.5;
        self.dist = ((b - a).norm() * 0.5).max(0.01) / (FOV * 0.5).sin() * 0.92;
    }
    /// right, up and towards the eye
    pub fn axes(&self) -> [Vector3<f32>; 3] {
        let ((sy, cy), (sp, cp)) = (self.yaw.sin_cos(), self.pitch.sin_cos());
        let back = Vector3::new(sy * cp, -cy * cp, sp);
        let right = Vector3::new(cy, sy, 0.0);
        [right, back.cross(&right), back]
    }
    /// metres per pixel at the target
    pub fn pixel(&self, height: f32) -> f32 {
        2.0 * self.dist * (FOV * 0.5).tan() / height.max(1.0)
    }
    /// view-projection, near, far
    pub fn matrix(&self, aspect: f32, min: [f32; 3], max: [f32; 3]) -> (Matrix4<f32>, f32, f32) {
        let [_, up, back] = self.axes();
        let mid = (Vector3::from(min) + Vector3::from(max)) * 0.5;
        let radius = ((Vector3::from(max) - Vector3::from(min)).norm() * 0.6).max(0.01);
        let eye = self.target + back * self.dist;
        let depth = (eye - mid).dot(&back);
        let view = Matrix4::look_at_rh(&Point3::from(eye), &Point3::from(self.target), &up);
        let far = (depth + radius).max(self.dist * 0.1).max(0.1);
        if self.ortho {
            let h = self.dist * (FOV * 0.5).tan();
            let near = depth - radius;
            (Orthographic3::new(-h * aspect, h * aspect, -h, h, near, far.max(near + 0.1)).to_homogeneous() * view, near, far)
        } else {
            let near = (depth - radius).max(self.dist * 0.02).min(far * 0.5);
            (Perspective3::new(aspect, FOV, near, far).to_homogeneous() * view, near, far)
        }
    }
}

/// The most points drawn in a frame: more than a graphics card draws smoothly, and past what a screen can show.
const BUDGET: f32 = 12.0e6;

/// What to draw of each cell in view: (first point, how many). Cells outside the view, the section box or the height cut
/// are left out; far ones, which fill few pixels, get only a sample of their points (the first ones: the cell is in
/// random order). `height` is the picture's height in pixels, which sets how many points fill a given size.
fn visible(cells: &[Cell], m: &Matrix4<f32>, height: f32, s: &Scene) -> Vec<(i32, i32)> {
    let row = |i: usize| [m[(i, 0)], m[(i, 1)], m[(i, 2)], m[(i, 3)]];
    let [r0, r1, r2, r3] = [row(0), row(1), row(2), row(3)];
    let plus = |a: [f32; 4], b: [f32; 4]| [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]];
    let minus = |a: [f32; 4], b: [f32; 4]| [a[0] - b[0], a[1] - b[1], a[2] - b[2], a[3] - b[3]];
    let planes = [plus(r3, r0), minus(r3, r0), plus(r3, r1), minus(r3, r1), plus(r3, r2), minus(r3, r2)];
    let len = |p: [f32; 4]| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
    let norms = planes.map(len);
    // pixels per metre at a distance of one (perspective) or everywhere (orthographic)
    let per_m = height * 0.5 * len(r0).max(len(r1));
    let dot = |p: [f32; 4], c: [f32; 3]| p[0] * c[0] + p[1] * c[1] + p[2] * c[2] + p[3];
    // the pixels one drawn point covers; points land at random, so three times as many close the gaps between them
    let one = (s.point_size * 2.0).max(1.0).powi(2) / 3.0;
    let mut out: Vec<(i32, f32)> = Vec::new();
    let mut total = 0.0;
    for c in cells {
        if (0..3).any(|k| c.hi[k] < s.clip[0][k] || c.lo[k] > s.clip[1][k]) || c.hi[2] < s.cut[0] || c.lo[2] > s.cut[1] {
            continue;
        }
        let ctr = [0, 1, 2].map(|k| (c.lo[k] + c.hi[k]) * 0.5);
        let rad = (0..3).map(|k| ((c.hi[k] - c.lo[k]) * 0.5).powi(2)).sum::<f32>().sqrt();
        if planes.iter().zip(norms).any(|(p, n)| dot(*p, ctr) < -rad * n) {
            continue;
        }
        let w = dot(r3, ctr);
        let px = if w > rad { rad * per_m / w } else { 1.0e4 };
        let want = std::f32::consts::PI * px * px / one;
        let n = (c.len as f32 * (want / c.len as f32).min(1.0) * s.share).ceil();
        total += n;
        out.push((c.start as i32, n));
    }
    let k = (BUDGET / total.max(1.0)).min(1.0);
    out.into_iter().map(|(first, n)| (first, (n * k).ceil() as i32)).collect()
}

/// What to draw in this frame.
#[derive(Clone)]
pub struct Scene {
    pub cam: Camera,
    pub min: [f32; 3],
    pub max: [f32; 3],
    pub points: bool,
    pub mesh: bool,
    pub wire: bool,
    pub grid: bool,
    pub color: Color,
    pub point_size: f32,
    /// part of the points drawn, 0..1
    pub share: f32,
    /// only between these heights
    pub cut: [f32; 2],
    /// the section box: only what lies inside is drawn
    pub clip: [[f32; 3]; 2],
    pub gain: f32,
    /// heights of the two ends of the colour scale
    pub heights: [f32; 2],
    pub relief: f32,
    pub sky: [[f32; 3]; 2],
    pub ink: [f32; 3],
}

const SCENE_VS: &str = r"#version 330 core
layout(location=0) in vec3 pos;
layout(location=1) in vec3 normal;
layout(location=2) in vec4 rgbi;
layout(location=3) in float cls;
uniform mat4 mvp; uniform float size; uniform int mode; uniform vec2 heights; uniform float gain;
out vec3 vn; out vec3 col; out float z; out vec3 wp;
vec3 ramp(float t){ // the Turbo colour map
  t=clamp(t,0.,1.); vec4 v=vec4(1.,t,t*t,t*t*t); vec2 w=v.zw*v.z;
  return clamp(vec3(
    dot(v,vec4(.13572138,4.6153926,-42.66032258,132.13108234))+dot(w,vec2(-152.94239396,59.28637943)),
    dot(v,vec4(.09140261,2.19418839,4.84296658,-14.18503333))+dot(w,vec2(4.27729857,2.82956604)),
    dot(v,vec4(.1066733,12.64194608,-60.58204836,110.36276771))+dot(w,vec2(-89.90310912,27.34824973))),0.,1.);
}
vec3 klass(int c){
  if(c==2) return vec3(.62,.46,.30); if(c==3) return vec3(.55,.74,.36); if(c==4) return vec3(.33,.62,.30);
  if(c==5) return vec3(.16,.48,.24); if(c==6) return vec3(.87,.40,.32); if(c==10) return vec3(.97,.64,.14); if(c==9) return vec3(.27,.55,.85);
  if(c==64) return vec3(.55,.75,.92); if(c==65) return vec3(.67,.37,.78); if(c==66) return vec3(.77,.55,.31); if(c==67) return vec3(.90,.78,.35); if(c==68) return vec3(.59,.47,.39);
  return vec3(.66,.68,.70);
}
void main(){
  gl_Position=mvp*vec4(pos,1.); gl_PointSize=size; vn=normal; z=pos.z; wp=pos;
  if(mode==0) col=min(rgbi.rgb*gain,1.);
  else if(mode==1) col=ramp(.06+.88*(pos.z-heights.x)/max(heights.y-heights.x,1e-3));
  else if(mode==2) col=vec3(.12+.88*rgbi.a);
  else if(mode==3) col=klass(int(cls+.5));
  else col=vec3(.80,.78,.74);
}";
const SCENE_FS: &str = r"#version 330 core
in vec3 vn; in vec3 col; in float z; in vec3 wp; out vec4 color;
uniform int kind; uniform vec3 eye; uniform vec2 cut; uniform vec4 flatcol; uniform vec3 bmin; uniform vec3 bmax;
void main(){
  if(kind==3){ color=flatcol; return; }
  if(z<cut.x||z>cut.y||any(lessThan(wp,bmin))||any(greaterThan(wp,bmax))) discard;
  if(kind==0){ vec2 d=gl_PointCoord*2.-1.; if(dot(d,d)>1.) discard; color=vec4(col,1.); return; }
  if(kind==2){ color=flatcol; return; }
  vec3 n=normalize(vn); if(dot(n,eye)<0.) n=-n;
  float head=max(dot(n,eye),0.), key=max(dot(n,normalize(vec3(.35,-.45,.8))),0.), sky=.5+.5*n.z;
  color=vec4(col*(.22+.34*head+.42*key+.14*sky),1.);
}";
const QUAD_VS: &str = r"#version 330 core
out vec2 uv; void main(){ uv=vec2((gl_VertexID<<1)&2,gl_VertexID&2); gl_Position=vec4(uv*2.-1.,0.,1.); }";
const QUAD_FS: &str = r"#version 330 core
in vec2 uv; out vec4 color;
uniform sampler2D tcol; uniform sampler2D tdep; uniform vec2 range; uniform bool ortho; uniform float relief;
uniform vec3 sky0; uniform vec3 sky1;
float lin(float d){ return ortho?mix(range.x,range.y,d):range.x*range.y/(range.y-d*(range.y-range.x)); }
void main(){
  vec4 c=texture(tcol,uv); float d=texture(tdep,uv).r;
  vec2 px=1./vec2(textureSize(tdep,0)); float shade=1.;
  if(d<1.){
    float z=log2(max(ortho?lin(d)-range.x+(range.y-range.x)*.5:lin(d),1e-4)), sum=0.;
    for(int i=0;i<16;i++){
      float a=float(i)*.785398+(i>7?.39:0.), r=i>7?5.:2.4; float n=texture(tdep,uv+vec2(cos(a),sin(a))*px*r).r;
      if(n<1.) sum+=max(0.,z-log2(max(ortho?lin(n)-range.x+(range.y-range.x)*.5:lin(n),1e-4)));
    }
    shade=exp(-min(sum/16.,.08)*relief);
  }
  vec3 bg=mix(sky0,sky1,uv.y);
  color=vec4(mix(bg,c.rgb*shade,c.a),1.);
}";

struct Buffers {
    scene: glow::Program,
    quad: glow::Program,
    empty: glow::VertexArray,
    cloud: (glow::VertexArray, glow::Buffer),
    mesh: (glow::VertexArray, glow::Buffer, glow::Buffer),
    solids: (glow::VertexArray, glow::Buffer),
    grid: (glow::VertexArray, glow::Buffer),
    fbo: glow::Framebuffer,
    tex: [glow::Texture; 2],
    size: [i32; 2],
}

#[derive(Default)]
pub struct Renderer {
    gl: Option<Buffers>,
    new_cloud: Option<Arc<Cloud>>,
    new_mesh: Option<Arc<Mesh>>,
    new_grid: Option<Vec<[f32; 3]>>,
    new_solids: Option<Vec<Solid>>,
    points: usize,
    /// the cloud's spatial index, to draw only what is in view and thin out what is far
    cells: Vec<Cell>,
    solid_vertices: usize,
    indices: usize,
    lines: usize,
}

/// The bytes of a slice of plain numbers.
fn bytes<T: Copy>(v: &[T]) -> &[u8] {
    // only used with padding-free types: Pt, MeshVertex, Solid, [f32; 3] and [u32; 3]
    unsafe { std::slice::from_raw_parts(v.as_ptr().cast(), std::mem::size_of_val(v)) }
}

/// A corner of a modelled element: position, normal, colour; three make a triangle.
#[repr(C)]
#[derive(Clone, Copy, PartialEq)]
pub struct Solid {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub rgba: [u8; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct MeshVertex {
    pos: [f32; 3],
    normal: [f32; 3],
    rgbi: [u8; 4],
}

/// The colours of the height scale, as in the shader.
pub fn turbo(t: f32) -> [u8; 3] {
    let f = |c: [f32; 6]| (c.iter().rev().fold(0.0, |a, k| a * t + k).clamp(0.0, 1.0) * 255.0) as u8;
    [
        f([0.13572138, 4.6153926, -42.660323, 132.13108, -152.9424, 59.28638]),
        f([0.09140261, 2.1941884, 4.8429666, -14.185033, 4.2772986, 2.829566]),
        f([0.1066733, 12.641946, -60.582048, 110.36277, -89.90311, 27.34825]),
    ]
}

/// Spacing of the ground grid: 1, 2 or 5 times a power of ten.
pub fn nice(v: f32) -> f32 {
    let p = 10f32.powf(v.max(1e-6).log10().floor());
    [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * p).find(|s| *s >= v * 0.999).unwrap_or(p)
}

impl Renderer {
    pub fn set_cloud(&mut self, c: Arc<Cloud>) {
        let step = nice((c.max[0] - c.min[0]).max(c.max[1] - c.min[1]) / 16.0);
        let lo = [0, 1].map(|k| (c.min[k] / step).floor() as i32 - 2);
        let hi = [0, 1].map(|k| (c.max[k] / step).ceil() as i32 + 2);
        let z = c.min[2];
        let at = |x: i32, y: i32| [x as f32 * step, y as f32 * step, z];
        let mut g = Vec::new();
        for x in lo[0]..=hi[0] {
            g.extend([at(x, lo[1]), at(x, hi[1])]);
        }
        for y in lo[1]..=hi[1] {
            g.extend([at(lo[0], y), at(hi[0], y)]);
        }
        self.new_grid = Some(g);
        self.new_cloud = Some(c);
    }
    pub fn set_mesh(&mut self, m: Arc<Mesh>) {
        self.new_mesh = Some(m);
    }
    pub fn set_solids(&mut self, s: Vec<Solid>) {
        self.new_solids = Some(s);
    }

    /// `vp`: left, bottom, width, height in pixels.
    pub fn paint(&mut self, painter: &Painter, vp: [i32; 4], s: &Scene) {
        let gl = painter.gl().clone();
        let size = [vp[2].max(1), vp[3].max(1)];
        unsafe {
            if self.gl.is_none() {
                self.gl = Some(Buffers::new(&gl));
            }
            self.upload(&gl);
            let b = self.gl.as_mut().unwrap();
            b.resize(&gl, [size[0] * 2, size[1] * 2]);

            // ---- the scene, into the texture
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(b.fbo));
            gl.viewport(0, 0, b.size[0], b.size[1]);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::BLEND);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::FRAMEBUFFER_SRGB);
            gl.enable(glow::DEPTH_TEST);
            gl.enable(glow::PROGRAM_POINT_SIZE);
            gl.depth_mask(true);
            gl.clear_color(0.0, 0.0, 0.0, 0.0);
            gl.clear_depth_f32(1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            let (m, near, far) = s.cam.matrix(size[0] as f32 / size[1] as f32, s.min, s.max);
            let eye = s.cam.axes()[2];
            gl.use_program(Some(b.scene));
            let u = |n: &str| gl.get_uniform_location(b.scene, n);
            gl.uniform_matrix_4_f32_slice(u("mvp").as_ref(), false, m.as_slice());
            gl.uniform_1_f32(u("size").as_ref(), s.point_size * 2.0);
            gl.uniform_2_f32(u("heights").as_ref(), s.heights[0], s.heights[1]);
            gl.uniform_1_f32(u("gain").as_ref(), s.gain);
            gl.uniform_2_f32(u("cut").as_ref(), s.cut[0], s.cut[1]);
            gl.uniform_3_f32_slice(u("bmin").as_ref(), &s.clip[0]);
            gl.uniform_3_f32_slice(u("bmax").as_ref(), &s.clip[1]);
            gl.uniform_3_f32(u("eye").as_ref(), eye.x, eye.y, eye.z);
            gl.uniform_1_i32(u("mode").as_ref(), s.color as i32);
            let kind = u("kind");
            let flat = u("flatcol");
            if s.grid {
                gl.uniform_1_i32(kind.as_ref(), 3);
                let g: [f32; 3] = std::array::from_fn(|k| s.sky[0][k] * 0.91 + s.ink[k] * 0.09);
                gl.uniform_4_f32(flat.as_ref(), g[0], g[1], g[2], 1.0);
                gl.bind_vertex_array(Some(b.grid.0));
                gl.draw_arrays(glow::LINES, 0, self.lines as i32);
            }
            if s.points {
                gl.uniform_1_i32(kind.as_ref(), 0);
                gl.bind_vertex_array(Some(b.cloud.0));
                if self.cells.is_empty() {
                    gl.draw_arrays(glow::POINTS, 0, (self.points as f32 * s.share) as i32);
                } else {
                    for (first, count) in visible(&self.cells, &m, b.size[1] as f32, s) {
                        gl.draw_arrays(glow::POINTS, first, count);
                    }
                }
            }
            if s.mesh && self.indices > 0 {
                gl.bind_vertex_array(Some(b.mesh.0));
                // intensity and class exist only on points
                if matches!(s.color, Color::Intensity | Color::Class) {
                    gl.uniform_1_i32(u("mode").as_ref(), Color::Plain as i32);
                }
                gl.uniform_1_i32(kind.as_ref(), 1);
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(1.0, 1.0);
                gl.draw_elements(glow::TRIANGLES, self.indices as i32, glow::UNSIGNED_INT, 0);
                gl.disable(glow::POLYGON_OFFSET_FILL);
                if s.wire {
                    gl.uniform_1_i32(kind.as_ref(), 2);
                    gl.uniform_4_f32(flat.as_ref(), 0.10, 0.11, 0.13, 1.0);
                    gl.polygon_mode(glow::FRONT_AND_BACK, glow::LINE);
                    gl.draw_elements(glow::TRIANGLES, self.indices as i32, glow::UNSIGNED_INT, 0);
                    gl.polygon_mode(glow::FRONT_AND_BACK, glow::FILL);
                }
            }

            // the modelled elements, in their own colours, pulled a little in front of the scanned surface they sit on
            if self.solid_vertices > 0 {
                gl.uniform_1_i32(u("mode").as_ref(), Color::Rgb as i32);
                gl.uniform_1_f32(u("gain").as_ref(), 1.0);
                gl.uniform_1_i32(kind.as_ref(), 1);
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(-2.0, -2.0);
                gl.bind_vertex_array(Some(b.solids.0));
                gl.draw_arrays(glow::TRIANGLES, 0, self.solid_vertices as i32);
                gl.disable(glow::POLYGON_OFFSET_FILL);
            }

            // ---- the texture, into the window
            gl.bind_framebuffer(glow::FRAMEBUFFER, painter.intermediate_fbo());
            gl.viewport(vp[0], vp[1], vp[2], vp[3]);
            gl.disable(glow::DEPTH_TEST);
            gl.enable(glow::SCISSOR_TEST);
            gl.use_program(Some(b.quad));
            let u = |n: &str| gl.get_uniform_location(b.quad, n);
            for (i, n) in ["tcol", "tdep"].into_iter().enumerate() {
                gl.active_texture(glow::TEXTURE0 + i as u32);
                gl.bind_texture(glow::TEXTURE_2D, Some(b.tex[i]));
                gl.uniform_1_i32(u(n).as_ref(), i as i32);
            }
            gl.uniform_2_f32(u("range").as_ref(), near, far);
            gl.uniform_1_i32(u("ortho").as_ref(), s.cam.ortho as i32);
            gl.uniform_1_f32(u("relief").as_ref(), s.relief * if s.points { 60.0 } else { 18.0 });
            gl.uniform_3_f32_slice(u("sky0").as_ref(), &s.sky[0]);
            gl.uniform_3_f32_slice(u("sky1").as_ref(), &s.sky[1]);
            gl.bind_vertex_array(Some(b.empty));
            gl.draw_arrays(glow::TRIANGLES, 0, 3);
            gl.active_texture(glow::TEXTURE0);
            gl.bind_vertex_array(None);
        }
    }

    unsafe fn upload(&mut self, gl: &glow::Context) {
        let b = self.gl.as_ref().unwrap();
        let fill = |target: u32, buf: glow::Buffer, data: &[u8]| {
            gl.bind_vertex_array(None);
            gl.bind_buffer(target, Some(buf));
            gl.buffer_data_u8_slice(target, data, glow::STATIC_DRAW);
        };
        if let Some(c) = self.new_cloud.take() {
            fill(glow::ARRAY_BUFFER, b.cloud.1, bytes(&c.points));
            self.points = c.points.len();
            self.cells = c.cells.clone();
        }
        if let Some(v) = self.new_solids.take() {
            fill(glow::ARRAY_BUFFER, b.solids.1, bytes(&v));
            self.solid_vertices = v.len();
        }
        if let Some(g) = self.new_grid.take() {
            fill(glow::ARRAY_BUFFER, b.grid.1, bytes(&g));
            self.lines = g.len();
        }
        if let Some(m) = self.new_mesh.take() {
            let v: Vec<MeshVertex> = (0..m.vertices.len())
                .map(|i| {
                    let c = m.colors.get(i).copied().unwrap_or([200, 196, 188]);
                    MeshVertex { pos: m.vertices[i], normal: m.normals[i], rgbi: [c[0], c[1], c[2], 255] }
                })
                .collect();
            fill(glow::ARRAY_BUFFER, b.mesh.1, bytes(&v));
            fill(glow::ELEMENT_ARRAY_BUFFER, b.mesh.2, bytes(&m.faces));
            self.indices = m.faces.len() * 3;
        }
    }
}

impl Buffers {
    unsafe fn new(gl: &glow::Context) -> Self {
        let program = |vs: &str, fs: &str| {
            let p = gl.create_program().expect("program");
            for (kind, src) in [(glow::VERTEX_SHADER, vs), (glow::FRAGMENT_SHADER, fs)] {
                let s = gl.create_shader(kind).expect("shader");
                gl.shader_source(s, src);
                gl.compile_shader(s);
                assert!(gl.get_shader_compile_status(s), "{}", gl.get_shader_info_log(s));
                gl.attach_shader(p, s);
                gl.delete_shader(s);
            }
            gl.link_program(p);
            assert!(gl.get_program_link_status(p), "{}", gl.get_program_info_log(p));
            p
        };
        // (location, count, type, normalised, offset)
        type Attr = (u32, i32, u32, bool, i32);
        let array = |stride: i32, attrs: &[Attr]| {
            let (a, v) = (gl.create_vertex_array().expect("vao"), gl.create_buffer().expect("vbo"));
            gl.bind_vertex_array(Some(a));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(v));
            for &(loc, n, ty, norm, off) in attrs {
                gl.enable_vertex_attrib_array(loc);
                gl.vertex_attrib_pointer_f32(loc, n, ty, norm, stride, off);
            }
            (a, v)
        };
        let (f, u) = (glow::FLOAT, glow::UNSIGNED_BYTE);
        let cloud = array(20, &[(0, 3, f, false, 0), (2, 4, u, true, 12), (3, 1, u, false, 16)]);
        let grid = array(12, &[(0, 3, f, false, 0)]);
        let mesh = array(28, &[(0, 3, f, false, 0), (1, 3, f, false, 12), (2, 4, u, true, 24)]);
        let solids = array(28, &[(0, 3, f, false, 0), (1, 3, f, false, 12), (2, 4, u, true, 24)]);
        let ib = gl.create_buffer().expect("ibo");
        gl.bind_vertex_array(Some(mesh.0));
        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ib));
        gl.bind_vertex_array(None);
        Buffers {
            scene: program(SCENE_VS, SCENE_FS),
            quad: program(QUAD_VS, QUAD_FS),
            empty: gl.create_vertex_array().expect("vao"),
            cloud,
            mesh: (mesh.0, mesh.1, ib),
            solids,
            grid,
            fbo: gl.create_framebuffer().expect("fbo"),
            tex: [gl.create_texture().expect("texture"), gl.create_texture().expect("texture")],
            size: [0, 0],
        }
    }

    unsafe fn resize(&mut self, gl: &glow::Context, size: [i32; 2]) {
        if self.size == size {
            return;
        }
        self.size = size;
        gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.fbo));
        for (i, (inner, format, ty, filter, at)) in [
            (glow::RGBA8, glow::RGBA, glow::UNSIGNED_BYTE, glow::LINEAR, glow::COLOR_ATTACHMENT0),
            (glow::DEPTH_COMPONENT24, glow::DEPTH_COMPONENT, glow::UNSIGNED_INT, glow::NEAREST, glow::DEPTH_ATTACHMENT),
        ]
        .into_iter()
        .enumerate()
        {
            gl.bind_texture(glow::TEXTURE_2D, Some(self.tex[i]));
            gl.tex_image_2d(glow::TEXTURE_2D, 0, inner as i32, size[0], size[1], 0, format, ty, None);
            for (k, v) in [
                (glow::TEXTURE_MIN_FILTER, filter),
                (glow::TEXTURE_MAG_FILTER, filter),
                (glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE),
                (glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE),
            ] {
                gl.tex_parameter_i32(glow::TEXTURE_2D, k, v as i32);
            }
            gl.framebuffer_texture_2d(glow::FRAMEBUFFER, at, glow::TEXTURE_2D, Some(self.tex[i]), 0);
        }
    }
}

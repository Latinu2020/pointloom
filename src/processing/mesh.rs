/// Triangle mesh. Vertices are relative to `origin`, so `f32` is precise enough for geo-referenced scans.
#[derive(Debug, Clone, Default)]
pub struct Mesh {
    pub origin: [f64; 3],
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    /// one colour per vertex, or empty when the scan has none
    pub colors: Vec<[u8; 3]>,
    pub faces: Vec<[u32; 3]>,
}

pub fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

impl Mesh {
    /// Not normalised: its length is twice the area of the face.
    pub fn face_normal(&self, f: &[u32; 3]) -> [f32; 3] {
        let [a, b, c] = f.map(|i| self.vertices[i as usize]);
        cross(sub(b, a), sub(c, a))
    }

    pub fn world(&self, v: [f32; 3]) -> [f64; 3] {
        std::array::from_fn(|k| self.origin[k] + v[k] as f64)
    }

    /// Vertex normals, weighted by the area of the faces around them.
    pub fn compute_normals(&mut self) {
        let mut sum = vec![[0.0f32; 3]; self.vertices.len()];
        for f in &self.faces {
            let n = self.face_normal(f);
            for &i in f {
                for k in 0..3 {
                    sum[i as usize][k] += n[k];
                }
            }
        }
        self.normals = sum
            .into_iter()
            .map(|n| {
                let l = dot(n, n).sqrt();
                if l > 1e-20 { n.map(|c| c / l) } else { [0.0, 0.0, 1.0] }
            })
            .collect();
    }
}

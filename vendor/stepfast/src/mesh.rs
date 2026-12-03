//! Validated, GPU-ready indexed triangle mesh with a double-precision origin.
#![forbid(unsafe_code)]
use serde::Serialize;

/// Uncolored display material, in sRGB RGB and linear alpha.
/// Matches the native bridge's Quantity_ColorRGBA(0.72f, 0.75f, 0.8f, 1.0f),
/// stored as linear RGB and emitted through Quantity_TOC_sRGB. These f32 values
/// were also checked against a stored native box mesh. STEP COLOUR_RGB values
/// already use sRGB and must not pass through this default/conversion path.
pub const DEFAULT_COLOR_SRGB: [f32; 4] = [0.86504203, 0.88082504, 0.9063318, 1.0];

#[derive(Clone, Copy, Debug, Serialize, PartialEq)]
pub struct Bounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
}
impl Bounds {
    pub fn center(self) -> [f64; 3] {
        std::array::from_fn(|i| self.min[i] * 0.5 + self.max[i] * 0.5)
    }
    pub fn diagonal(self) -> f64 {
        (self.max[0] - self.min[0])
            .hypot(self.max[1] - self.min[1])
            .hypot(self.max[2] - self.min[2])
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
}

#[derive(Clone, Debug)]
pub struct Mesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub origin: [f64; 3],
    pub bounds: Bounds,
    /// Maximum local-coordinate f64→f32 conversion displacement, in model units.
    pub max_position_error: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct MeshMetrics {
    pub vertices: usize,
    pub triangles: usize,
    pub bounds: Bounds,
    pub origin: [f64; 3],
    pub surface_area: f64,
    /// Oriented volume; only a physical volume for closed, consistently oriented meshes.
    pub signed_volume: f64,
    pub degenerate_triangles: usize,
    pub zero_normals: usize,
    pub memory_bytes: usize,
    pub max_position_error: f64,
}

#[derive(Debug, Clone)]
pub struct MeshError(pub String);
impl std::fmt::Display for MeshError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for MeshError {}

impl Mesh {
    /// Copies borrowed world-space native output, checking every input before use.
    pub fn from_world(
        positions: &[f64],
        normals: &[f32],
        colors: &[f32],
        indices: &[u32],
    ) -> Result<Self, MeshError> {
        let fail = |s: &str| MeshError(s.to_owned());
        if positions.is_empty()
            || positions.len() % 3 != 0
            || indices.is_empty()
            || indices.len() % 3 != 0
        {
            return Err(fail(
                "mesh requires nonempty XYZ vertices and triangle triples",
            ));
        }
        let n = positions.len() / 3;
        if n > u32::MAX as usize || indices.len() / 3 > u32::MAX as usize {
            return Err(fail("mesh exceeds u32 format limits"));
        }
        if normals.len() != positions.len()
            || colors.len()
                != n.checked_mul(4)
                    .ok_or_else(|| fail("color length overflow"))?
        {
            return Err(fail("normal/color array length does not match positions"));
        }
        if positions.iter().any(|x| !x.is_finite())
            || normals.iter().any(|x| !x.is_finite())
            || colors.iter().any(|x| !x.is_finite())
        {
            return Err(fail("mesh contains nonfinite position, normal, or color"));
        }
        if colors.iter().any(|x| !(0.0..=1.0).contains(x)) {
            return Err(fail("mesh color is outside [0,1]"));
        }
        if indices.iter().any(|&x| x as usize >= n) {
            return Err(fail("mesh index is out of bounds"));
        }
        let mut bounds = Bounds {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        };
        for p in positions.chunks_exact(3) {
            for i in 0..3 {
                bounds.min[i] = bounds.min[i].min(p[i]);
                bounds.max[i] = bounds.max[i].max(p[i]);
            }
        }
        let origin = bounds.center();
        if !bounds.diagonal().is_finite() {
            return Err(fail("mesh extent exceeds finite coordinate range"));
        }
        let mut vertices = Vec::with_capacity(n);
        let mut max_position_error: f64 = 0.0;
        for i in 0..n {
            let position: [f32; 3] =
                std::array::from_fn(|j| (positions[i * 3 + j] - origin[j]) as f32);
            if position.iter().any(|x| !x.is_finite()) {
                return Err(fail("local mesh coordinates exceed f32 range"));
            }
            let error: [f64; 3] = std::array::from_fn(|j| {
                f64::from(position[j]) - (positions[i * 3 + j] - origin[j])
            });
            max_position_error = max_position_error.max(error[0].hypot(error[1]).hypot(error[2]));
            let mut normal: [f32; 3] = normals[i * 3..i * 3 + 3].try_into().expect("fixed slice");
            let length = (normal[0] as f64)
                .hypot(normal[1] as f64)
                .hypot(normal[2] as f64);
            if length > 0.0 {
                for v in &mut normal {
                    *v = (f64::from(*v) / length) as f32;
                }
            }
            vertices.push(Vertex {
                position,
                normal,
                color: colors[i * 4..i * 4 + 4].try_into().expect("fixed slice"),
            });
        }
        // A single origin cannot retain tiny components spread across an enormous
        // assembly. Reject material triangles collapsed by packing; tolerate only
        // already numerically degenerate source triangles such as sphere poles.
        for tri in indices.chunks_exact(3) {
            let packed: [[f64; 3]; 3] =
                std::array::from_fn(|i| vertices[tri[i] as usize].position.map(f64::from));
            if cross(sub(packed[1], packed[0]), sub(packed[2], packed[0])) == [0.0; 3] {
                let world: [[f64; 3]; 3] = std::array::from_fn(|i| {
                    std::array::from_fn(|j| positions[tri[i] as usize * 3 + j])
                });
                let a = sub(world[1], world[0]);
                let b = sub(world[2], world[0]);
                let normal = cross(a, b);
                let edge_scale = dot(a, a).max(dot(b, b));
                if normal[0].hypot(normal[1]).hypot(normal[2]) > edge_scale * 1e-12 {
                    return Err(fail("f32 packing collapses nondegenerate geometry; model needs per-part origins or f64 rendering"));
                }
            }
        }
        Ok(Self {
            vertices,
            indices: indices.to_vec(),
            origin,
            bounds,
            max_position_error,
        })
    }

    /// Validate public fields, so callers cannot export a corrupt manually built mesh.
    pub fn validate(&self) -> Result<(), MeshError> {
        if !self.max_position_error.is_finite() || self.max_position_error < 0.0 {
            return Err(MeshError("invalid position error bound".into()));
        }
        if self.vertices.is_empty() || self.indices.is_empty() || self.indices.len() % 3 != 0 {
            return Err(MeshError("empty or incomplete mesh".into()));
        }
        if self.vertices.len() > u32::MAX as usize || self.indices.len() / 3 > u32::MAX as usize {
            return Err(MeshError("mesh exceeds format limits".into()));
        }
        if self
            .origin
            .iter()
            .chain(self.bounds.min.iter())
            .chain(self.bounds.max.iter())
            .any(|x| !x.is_finite())
        {
            return Err(MeshError("nonfinite mesh bounds/origin".into()));
        }
        if (0..3).any(|i| self.bounds.min[i] > self.bounds.max[i]) {
            return Err(MeshError("inverted mesh bounds".into()));
        }
        for v in &self.vertices {
            if v.position
                .iter()
                .chain(v.normal.iter())
                .chain(v.color.iter())
                .any(|x| !x.is_finite())
                || v.color.iter().any(|x| !(0.0..=1.0).contains(x))
            {
                return Err(MeshError("invalid mesh vertex".into()));
            }
        }
        if self
            .indices
            .iter()
            .any(|&i| i as usize >= self.vertices.len())
        {
            return Err(MeshError("out-of-range triangle index".into()));
        }
        Ok(())
    }

    pub fn metrics(&self) -> Result<MeshMetrics, MeshError> {
        self.validate()?;
        let mut area = CompensatedSum::default();
        let mut volume = CompensatedSum::default();
        let mut degenerate = 0;
        for tri in self.indices.chunks_exact(3) {
            let p: [[f64; 3]; 3] =
                std::array::from_fn(|i| self.vertices[tri[i] as usize].position.map(f64::from));
            let a = sub(p[1], p[0]);
            let b = sub(p[2], p[0]);
            let n = cross(a, b);
            let twice_area = n[0].hypot(n[1]).hypot(n[2]);
            if twice_area == 0.0 {
                degenerate += 1;
            }
            area.add(twice_area * 0.5);
            volume.add(dot(p[0], cross(p[1], p[2])) / 6.0);
        }
        if !area.sum.is_finite() || !volume.sum.is_finite() {
            return Err(MeshError("mesh measurements overflow".into()));
        }
        Ok(MeshMetrics {
            vertices: self.vertices.len(),
            triangles: self.indices.len() / 3,
            bounds: self.bounds,
            origin: self.origin,
            surface_area: area.sum,
            signed_volume: volume.sum,
            degenerate_triangles: degenerate,
            zero_normals: self
                .vertices
                .iter()
                .filter(|v| v.normal == [0.0; 3])
                .count(),
            memory_bytes: self.vertices.len() * std::mem::size_of::<Vertex>()
                + self.indices.len() * 4,
            max_position_error: self.max_position_error,
        })
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[derive(Default)]
struct CompensatedSum {
    sum: f64,
    correction: f64,
}
impl CompensatedSum {
    fn add(&mut self, value: f64) {
        let adjusted = value - self.correction;
        let next = self.sum + adjusted;
        self.correction = (next - self.sum) - adjusted;
        self.sum = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn triangle(offset: f64) -> Mesh {
        Mesh::from_world(
            &[offset, 0., 0., offset + 2., 0., 0., offset, 3., 0.],
            &[0., 0., 1., 0., 0., 1., 0., 0., 1.],
            &[0.5; 12],
            &[0, 1, 2],
        )
        .unwrap()
    }
    #[test]
    fn triangle_area_is_stable_far_from_origin() {
        for o in [0., 1e12] {
            let m = triangle(o);
            assert_eq!(m.metrics().unwrap().surface_area, 3.);
            assert_eq!(m.vertices[0].position[0], -1.);
        }
    }
    #[test]
    fn rejects_invalid_arrays() {
        assert!(Mesh::from_world(&[f64::NAN; 9], &[0.; 9], &[0.; 12], &[0, 1, 2]).is_err());
        assert!(Mesh::from_world(&[0.; 9], &[0.; 9], &[0.; 12], &[0, 1, 3]).is_err());
    }
    #[test]
    fn validates_after_public_mutation() {
        let mut m = triangle(0.);
        m.indices[0] = 99;
        assert!(m.metrics().is_err());
    }
    #[test]
    fn handles_huge_normal_without_overflow() {
        let m = Mesh::from_world(
            &[0., 0., 0., 1., 0., 0., 0., 1., 0.],
            &[f32::MAX; 9],
            &[0.5; 12],
            &[0, 1, 2],
        )
        .unwrap();
        assert!((m.vertices[0].normal[0] - 0.57735026).abs() < 1e-6);
    }
    #[test]
    fn refuses_tiny_parts_spread_beyond_f32_precision() {
        let positions = [
            0.,
            0.,
            0.,
            1.,
            0.,
            0.,
            0.,
            1.,
            0.,
            1e12,
            0.,
            0.,
            1e12 + 1.,
            0.,
            0.,
            1e12,
            1.,
            0.,
        ];
        let error =
            Mesh::from_world(&positions, &[1.; 18], &[0.5; 24], &[0, 1, 2, 3, 4, 5]).unwrap_err();
        assert!(error.0.contains("collapses"));
    }
}

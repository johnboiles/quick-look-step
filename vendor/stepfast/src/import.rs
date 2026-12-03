//! Read the portable Sfmesh representation without repacking local coordinates.
//! The reader consumes exactly the declared frame; callers decide whether a
//! following frame or EOF is expected. Doubles and float vertex bits are retained.
#![forbid(unsafe_code)]
use crate::mesh::{Bounds, Mesh, Vertex};
use std::io::{self, Read};
const MAX_MESH_BYTES: usize = 1024 * 1024 * 1024;
const HEADER_BYTES: usize = 88;
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub max_mesh_bytes: usize,
    pub max_vertices: usize,
    pub max_triangles: usize,
}
impl Default for Limits {
    fn default() -> Self {
        Self {
            max_mesh_bytes: MAX_MESH_BYTES,
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
        }
    }
}
impl Limits {
    fn mesh_bytes(self) -> usize {
        self.max_mesh_bytes.min(MAX_MESH_BYTES)
    }
}
#[derive(Debug)]
pub enum ImportError {
    Io(io::Error),
    Invalid(String),
    Limit(String),
}
impl std::fmt::Display for ImportError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "mesh input I/O: {e}"),
            Self::Invalid(e) => write!(f, "invalid mesh input: {e}"),
            Self::Limit(e) => write!(f, "mesh input limit: {e}"),
        }
    }
}
impl std::error::Error for ImportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}
fn invalid(s: impl Into<String>) -> ImportError {
    ImportError::Invalid(s.into())
}
fn limit(s: impl Into<String>) -> ImportError {
    ImportError::Limit(s.into())
}
pub fn encoded_size(
    vertices: usize,
    triangles: usize,
    limits: Limits,
) -> Result<usize, ImportError> {
    if vertices == 0 || triangles == 0 {
        return Err(invalid("empty mesh counts"));
    }
    if vertices > limits.max_vertices || vertices > u32::MAX as usize {
        return Err(limit("vertex count"));
    }
    if triangles > limits.max_triangles || triangles > u32::MAX as usize {
        return Err(limit("triangle count"));
    }
    let size = vertices
        .checked_mul(40)
        .and_then(|v| triangles.checked_mul(12).and_then(|t| v.checked_add(t)))
        .and_then(|n| n.checked_add(HEADER_BYTES))
        .ok_or_else(|| limit("encoded mesh size overflow"))?;
    if size > limits.mesh_bytes() {
        return Err(limit("mesh bytes"));
    }
    Ok(size)
}

pub fn read_sfmesh(
    input: &mut impl Read,
    file_bytes: u64,
    max_position_error: f64,
    limits: Limits,
) -> Result<Mesh, ImportError> {
    if file_bytes > limits.mesh_bytes() as u64 {
        return Err(limit("mesh bytes"));
    }
    let mut magic = [0; 8];
    read_exact(input, &mut magic)?;
    if &magic != b"STEPMSH1" {
        return Err(invalid("unknown sfmesh magic/version"));
    }
    let vertices = u32_value(input)? as usize;
    let triangles = u32_value(input)? as usize;
    let expected = encoded_size(vertices, triangles, limits)?;
    if file_bytes != expected as u64 {
        return Err(invalid("mesh counts do not match exact file length"));
    }
    let origin = read_f64s(input)?;
    let bounds = Bounds {
        min: read_f64s(input)?,
        max: read_f64s(input)?,
    };
    let mut mesh = Mesh {
        vertices: Vec::with_capacity(vertices),
        indices: Vec::with_capacity(triangles * 3),
        origin,
        bounds,
        max_position_error,
    };
    for _ in 0..vertices {
        mesh.vertices.push(Vertex {
            position: read_f32s(input)?,
            normal: read_f32s(input)?,
            color: read_f32s(input)?,
        });
    }
    for _ in 0..triangles * 3 {
        mesh.indices.push(u32_value(input)?);
    }
    validate_mesh(&mesh)?;
    Ok(mesh)
}
fn read_exact(input: &mut impl Read, bytes: &mut [u8]) -> Result<(), ImportError> {
    input.read_exact(bytes).map_err(|e| {
        if e.kind() == io::ErrorKind::UnexpectedEof {
            invalid("truncated mesh")
        } else {
            ImportError::Io(e)
        }
    })
}
fn u32_value(input: &mut impl Read) -> Result<u32, ImportError> {
    let mut b = [0; 4];
    read_exact(input, &mut b)?;
    Ok(u32::from_le_bytes(b))
}
fn read_f32s<const N: usize>(input: &mut impl Read) -> Result<[f32; N], ImportError> {
    let mut out = [0.; N];
    for x in &mut out {
        *x = f32::from_bits(u32_value(input)?);
    }
    Ok(out)
}
fn read_f64s<const N: usize>(input: &mut impl Read) -> Result<[f64; N], ImportError> {
    let mut out = [0.; N];
    for x in &mut out {
        let mut b = [0; 8];
        read_exact(input, &mut b)?;
        *x = f64::from_le_bytes(b);
    }
    Ok(out)
}

// Validate packed local positions against the original double-precision bounds.
// Never add origin to f32 positions and feed them through from_world: that loses
// sub-ULP local geometry for very large origins and changes the original mesh.
pub fn validate_mesh(mesh: &Mesh) -> Result<(), ImportError> {
    mesh.validate().map_err(|e| invalid(e.to_string()))?;
    if !mesh.bounds.diagonal().is_finite() {
        return Err(invalid("nonfinite bounds extent"));
    }
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut magnitude = 0.0f64;
    for vertex in &mesh.vertices {
        let normal = vertex.normal.map(f64::from);
        let length = normal[0].hypot(normal[1]).hypot(normal[2]);
        if length != 0.0 && (length - 1.0).abs() > 1e-4 {
            return Err(invalid("vertex normal is neither unit length nor zero"));
        }
        for i in 0..3 {
            let x = f64::from(vertex.position[i]);
            min[i] = min[i].min(x);
            max[i] = max[i].max(x);
            magnitude = magnitude.max(x.abs());
        }
    }
    let quantization_bound =
        magnitude * f64::from(f32::EPSILON) * 3.0f64.sqrt() + f64::from(f32::from_bits(1)) * 2.;
    if mesh.max_position_error > quantization_bound {
        return Err(invalid(
            "position error bound exceeds possible f32 quantization",
        ));
    }
    let tolerance = mesh.max_position_error + magnitude * f64::EPSILON * 64. + f64::MIN_POSITIVE;
    for i in 0..3 {
        let declared_min = mesh.bounds.min[i] - mesh.origin[i];
        let declared_max = mesh.bounds.max[i] - mesh.origin[i];
        if !declared_min.is_finite()
            || !declared_max.is_finite()
            || (declared_min - min[i]).abs() > tolerance
            || (declared_max - max[i]).abs() > tolerance
        {
            return Err(invalid(
                "packed positions disagree with declared bounds/origin",
            ));
        }
    }
    Ok(())
}

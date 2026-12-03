//! Native-free meshing for strictly recognized complete analytic primitives.
//!
//! This is intentionally not a general surface mesher. Acceptance requires one
//! represented manifold solid, one closed shell, one outward analytic face,
//! a proved complete natural boundary, and complete consumption of
//! every geometric/topological entity. Trimmed primitives, other surfaces,
//! styles, assemblies, transforms and unknown entity kinds fall back whole-file.
#![forbid(unsafe_code)]

use crate::fast_planar::{connected_representations, length_scale};
pub use crate::fast_planar::{FastMesh, FastPathError};
use crate::mesh::Mesh;
use crate::part21::source::EntitySource;
use crate::part21::{Aggregate, Entity, StepFile, Value};
use std::collections::HashSet;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

type P3 = [f64; 3];

#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Maximum conservative surface-to-mesh distance in millimetres.
    pub linear_deflection: f64,
    /// Maximum analytic-normal variation across any triangle, in radians.
    pub angular_deflection: f64,
    pub max_vertices: usize,
    pub max_triangles: usize,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            linear_deflection: 0.1,
            angular_deflection: 0.3,
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
        }
    }
}

fn unsupported(s: impl Into<String>) -> FastPathError {
    FastPathError::Unsupported(format!("analytic primitive: {}", s.into()))
}
fn invalid(s: impl Into<String>) -> FastPathError {
    FastPathError::Invalid(format!("analytic primitive: {}", s.into()))
}
fn limit(s: impl Into<String>) -> FastPathError {
    FastPathError::Limit(format!("analytic primitive: {}", s.into()))
}

fn geometric_type(name: &str) -> bool {
    matches!(
        name,
        "ADVANCED_BREP_SHAPE_REPRESENTATION"
            | "MANIFOLD_SOLID_BREP"
            | "CLOSED_SHELL"
            | "ADVANCED_FACE"
            | "FACE_BOUND"
            | "VERTEX_LOOP"
            | "VERTEX_POINT"
            | "CARTESIAN_POINT"
            | "DIRECTION"
            | "AXIS2_PLACEMENT_3D"
            | "SPHERICAL_SURFACE"
            | "TOROIDAL_SURFACE"
            | "EDGE_LOOP"
            | "ORIENTED_EDGE"
            | "EDGE_CURVE"
            | "SEAM_CURVE"
            | "CIRCLE"
            | "PCURVE"
            | "DEFINITIONAL_REPRESENTATION"
            | "LINE"
            | "VECTOR"
    )
}
fn context_or_unit_type(name: &str) -> bool {
    matches!(
        name,
        "GEOMETRIC_REPRESENTATION_CONTEXT"
            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"
            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
            | "REPRESENTATION_CONTEXT"
            | "LENGTH_UNIT"
            | "NAMED_UNIT"
            | "SI_UNIT"
            | "PLANE_ANGLE_UNIT"
            | "SOLID_ANGLE_UNIT"
            | "CONVERSION_BASED_UNIT"
            | "LENGTH_MEASURE_WITH_UNIT"
            | "MEASURE_WITH_UNIT"
            | "DIMENSIONAL_EXPONENTS"
            | "UNCERTAINTY_MEASURE_WITH_UNIT"
            | "PARAMETRIC_REPRESENTATION_CONTEXT"
    )
}
fn metadata_type(name: &str) -> bool {
    matches!(
        name,
        "APPLICATION_PROTOCOL_DEFINITION"
            | "APPLICATION_CONTEXT"
            | "SHAPE_DEFINITION_REPRESENTATION"
            | "PRODUCT_DEFINITION_SHAPE"
            | "PRODUCT_DEFINITION"
            | "PRODUCT_DEFINITION_FORMATION"
            | "PRODUCT"
            | "PRODUCT_CONTEXT"
            | "PRODUCT_DEFINITION_CONTEXT"
            | "PRODUCT_RELATED_PRODUCT_CATEGORY"
    )
}

struct Reader<'s, 'a, S: EntitySource<'a>> {
    file: &'s S,
    pub(crate) marker: std::marker::PhantomData<&'a ()>,
    consumed: HashSet<u64>,
    scale: f64,
}
#[derive(Clone, Copy)]
struct Placement {
    origin: P3,
    x: P3,
    z: P3,
    // Engineering error allowance for the normalized Gram-Schmidt frame.
    // Nearly parallel input directions amplify coordinate round-off.
    frame_error: f64,
}
enum Primitive {
    Sphere {
        center: P3,
        radius: f64,
    },
    Torus {
        placement: Placement,
        major: f64,
        minor: f64,
        source_tolerance: f64,
    },
}
impl<'s, 'a, S: EntitySource<'a>> Reader<'s, 'a, S> {
    fn named(&mut self, id: u64, name: &str, count: usize) -> Result<Aggregate<'a>, FastPathError> {
        let entity = self
            .file
            .entity(id)
            .ok_or_else(|| invalid(format!("missing #{id}")))?;
        if entity.type_name() != Some(name) {
            return Err(unsupported(format!("#{id} is not {name}")));
        }
        let p = arity(entity, count)?;
        if !p.get(0).is_some_and(|v| v.as_string().is_some()) {
            return Err(invalid(format!("#{id} lacks string name")));
        }
        self.consumed.insert(id);
        Ok(p)
    }
    fn vector(&mut self, id: u64, name: &str, scale: f64) -> Result<P3, FastPathError> {
        let p = self.named(id, name, 2)?;
        let values = list(p.get(1))?;
        if values.len() != 3 {
            return Err(unsupported(format!("#{id} is not three-dimensional")));
        }
        let mut result = [0.; 3];
        for (i, value) in values.iter().enumerate() {
            result[i] = number(Some(value))? * scale;
            if !result[i].is_finite() {
                return Err(invalid("coordinate overflows after unit conversion"));
            }
        }
        Ok(result)
    }
    fn placement(&mut self, id: u64) -> Result<Placement, FastPathError> {
        let p = self.named(id, "AXIS2_PLACEMENT_3D", 4)?;
        let origin = self.vector(reference(p.get(1))?, "CARTESIAN_POINT", self.scale)?;
        let z = match p.get(2) {
            Some(v) if v.is_omitted() => [0., 0., 1.],
            value => self.vector(reference(value)?, "DIRECTION", 1.)?,
        };
        let z = normalize(z).ok_or_else(|| invalid("zero/invalid placement axis"))?;
        let reference_x = match p.get(3) {
            Some(v) if v.is_omitted() => [1., 0., 0.],
            value => self.vector(reference(value)?, "DIRECTION", 1.)?,
        };
        let reference_x =
            normalize(reference_x).ok_or_else(|| invalid("zero/invalid reference direction"))?;
        let projected = sub(reference_x, mul(z, dot(reference_x, z)));
        let projection_length = length(projected);
        if projection_length < 1e-10 {
            return Err(unsupported("parallel/ambiguous placement directions"));
        }
        let x = normalize(projected).ok_or_else(|| invalid("invalid placement frame"))?;
        Ok(Placement {
            origin,
            x,
            z,
            frame_error: 128. * f64::EPSILON / projection_length,
        })
    }
}

/// Try only canonical full-sphere or complete ring-torus encodings. Unsupported
/// means the caller should use its general backend, never infer a whole primitive
/// from the face type while ignoring its boundary.
pub fn try_mesh(file: &StepFile<'_>, config: Config) -> Result<FastMesh, FastPathError> {
    try_mesh_source(file, config)
}

pub(crate) fn try_mesh_source<'a>(file: &impl EntitySource<'a>, config: Config) -> Result<FastMesh, FastPathError> {
    if !config.linear_deflection.is_finite()
        || config.linear_deflection <= 0.
        || !config.angular_deflection.is_finite()
        || config.angular_deflection <= 0.
        || config.angular_deflection > PI
    {
        return Err(invalid(
            "deflections must be finite and positive, angle <= pi",
        ));
    }
    for entity in file.entities() {
        for component in entity.components() {
            if !(geometric_type(component.name)
                || context_or_unit_type(component.name)
                || metadata_type(component.name))
            {
                return Err(unsupported(format!("entity type {}", component.name)));
            }
            if entity.is_complex() && !context_or_unit_type(component.name) {
                return Err(unsupported("complex geometric or product entity"));
            }
        }
    }
    let roots: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("ADVANCED_BREP_SHAPE_REPRESENTATION"))
        .collect();
    if roots.len() != 1 {
        return Err(unsupported(
            "requires exactly one direct shape representation",
        ));
    }
    file.validate_references()
        .map_err(|e| invalid(e.to_string()))?;
    let context = connected_representations(file, &roots)?;
    let scale = length_scale(file, context)?;
    let definitions: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("SHAPE_DEFINITION_REPRESENTATION"))
        .collect();
    if definitions.len() != 1 || reference(arity(definitions[0], 2)?.get(1))? != roots[0].id {
        return Err(unsupported(
            "shape definition does not uniquely identify the primitive representation",
        ));
    }
    let mut reader = Reader {
        file,
        marker: std::marker::PhantomData,
        consumed: HashSet::new(),
        scale,
    };
    let p = reader.named(roots[0].id, "ADVANCED_BREP_SHAPE_REPRESENTATION", 3)?;
    let items = list(p.get(1))?;
    if items.is_empty() || items.len() > 2 {
        return Err(unsupported(
            "representation requires one solid and optional identity frame",
        ));
    }
    let mut solid = None;
    let mut frame = None;
    for item in items {
        let id = reference(Some(item))?;
        match file.entity(id).and_then(|e| e.type_name()) {
            Some("MANIFOLD_SOLID_BREP") if solid.is_none() => solid = Some(id),
            Some("AXIS2_PLACEMENT_3D") if frame.is_none() => frame = Some(id),
            _ => return Err(unsupported("ambiguous/additional representation item")),
        }
    }
    if let Some(id) = frame {
        let placement = reader.placement(id)?;
        if placement.origin != [0.; 3]
            || length(sub(placement.z, [0., 0., 1.])) > 1e-12
            || length(sub(placement.x, [1., 0., 0.])) > 1e-12
        {
            return Err(unsupported("nonidentity representation frame"));
        }
    }
    let solid_id = solid.ok_or_else(|| unsupported("no manifold solid"))?;
    let p = reader.named(solid_id, "MANIFOLD_SOLID_BREP", 2)?;
    let shell = reference(p.get(1))?;
    let p = reader.named(shell, "CLOSED_SHELL", 2)?;
    let face_id = single_reference(p.get(1), "closed shell must contain exactly one face")?;
    let p = reader.named(face_id, "ADVANCED_FACE", 4)?;
    if p.get(3).and_then(|v| v.as_bool()) != Some(true) {
        return Err(unsupported(
            "primitive face must follow outward surface orientation",
        ));
    }
    let bound_id = single_reference(p.get(1), "primitive face must have one natural bound")?;
    let surface_id = reference(p.get(2))?;
    let p = reader.named(bound_id, "FACE_BOUND", 3)?;
    if p.get(2).and_then(|v| v.as_bool()) != Some(true) {
        return Err(unsupported("primitive bound must be forward"));
    }
    let loop_id = reference(p.get(1))?;
    let primitive = match file.entity(surface_id).and_then(|e| e.type_name()) {
        Some("SPHERICAL_SURFACE") => read_sphere(&mut reader, loop_id, surface_id)?,
        Some("TOROIDAL_SURFACE") => {
            require_radians(file, context)?;
            let uncertainty = length_uncertainty(file, context, scale)?;
            read_torus(&mut reader, loop_id, surface_id, uncertainty)?
        }
        _ => {
            return Err(unsupported(
                "face is not a supported complete analytic surface",
            ))
        }
    };
    for entity in file.entities() {
        if entity.type_name().is_some_and(geometric_type) && !reader.consumed.contains(&entity.id) {
            return Err(unsupported(format!(
                "unconsumed geometric entity #{}",
                entity.id
            )));
        }
    }
    match primitive {
        Primitive::Sphere { center, radius } => sphere_mesh(center, radius, scale, config),
        Primitive::Torus {
            placement,
            major,
            minor,
            source_tolerance,
        } => torus_mesh(placement, major, minor, source_tolerance, scale, config),
    }
}

fn read_sphere<'a>(
    reader: &mut Reader<'_, 'a, impl EntitySource<'a>>,
    loop_id: u64,
    surface_id: u64,
) -> Result<Primitive, FastPathError> {
    let scale = reader.scale;
    let p = reader.named(loop_id, "VERTEX_LOOP", 2)?;
    let vertex_id = reference(p.get(1))?;
    let p = reader.named(vertex_id, "VERTEX_POINT", 2)?;
    let pole = reader.vector(reference(p.get(1))?, "CARTESIAN_POINT", scale)?;
    let p = reader.named(surface_id, "SPHERICAL_SURFACE", 3)?;
    let placement = reader.placement(reference(p.get(1))?)?;
    let radius = number(p.get(2))? * scale;
    if !radius.is_finite() || radius <= 0. {
        return Err(invalid("sphere radius must be finite and positive"));
    }
    let center = placement.origin;
    let pole_vector = sub(pole, center);
    let tolerance =
        (radius * 1e-11 + center.iter().map(|v| v.abs()).fold(0., f64::max) * 2e-15 + 1e-12)
            .min(radius * 1e-6);
    if length(sub(pole_vector, mul(placement.z, radius))) > tolerance
        && length(sub(pole_vector, mul(placement.z, -radius))) > tolerance
    {
        return Err(unsupported(
            "vertex loop is not at either natural sphere pole",
        ));
    }
    Ok(Primitive::Sphere { center, radius })
}

fn length_uncertainty<'a>(file: &impl EntitySource<'a>, context: u64, scale: f64) -> Result<f64, FastPathError> {
    let context = file
        .entity(context)
        .ok_or_else(|| invalid("missing context"))?;
    let Some(uncertainties) = context
        .components()
        .find(|c| c.name == "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT")
    else {
        return Ok(0.);
    };
    let units = context
        .components()
        .find(|c| c.name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        .ok_or_else(|| invalid("missing units"))?;
    let mut length_unit = None;
    for value in list(units.parameters.get(0))? {
        let id = reference(Some(value))?;
        if file
            .entity(id)
            .is_some_and(|e| e.components().any(|c| c.name == "LENGTH_UNIT"))
        {
            length_unit = Some(id);
        }
    }
    let mut result: f64 = 0.;
    for value in list(uncertainties.parameters.get(0))? {
        let entity = file
            .entity(reference(Some(value))?)
            .ok_or_else(|| invalid("missing uncertainty"))?;
        if entity.type_name() != Some("UNCERTAINTY_MEASURE_WITH_UNIT") {
            return Err(unsupported("non-length model uncertainty"));
        }
        let p = arity(entity, 4)?;
        if Some(reference(p.get(1))?) != length_unit {
            return Err(unsupported(
                "model uncertainty uses a different length unit",
            ));
        }
        let value = p
            .get(0)
            .ok_or_else(|| invalid("missing uncertainty value"))?;
        let amount = if let Some(value) = value.as_f64() {
            value
        } else {
            let typed = value
                .as_typed()
                .ok_or_else(|| invalid("invalid uncertainty value"))?;
            if typed.name != "LENGTH_MEASURE" || typed.parameters.len() != 1 {
                return Err(unsupported("non-length model uncertainty"));
            }
            number(typed.parameters.get(0))?
        } * scale;
        if !amount.is_finite() || amount < 0. {
            return Err(invalid("model uncertainty must be finite and nonnegative"));
        }
        result = result.max(amount);
    }
    Ok(result)
}

fn require_radians<'a>(file: &impl EntitySource<'a>, context: u64) -> Result<(), FastPathError> {
    let context = file
        .entity(context)
        .ok_or_else(|| invalid("missing context"))?;
    let units = context
        .components()
        .find(|c| c.name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        .ok_or_else(|| unsupported("torus requires explicit angle units"))?;
    let mut angles = 0;
    for value in list(units.parameters.get(0))? {
        let unit = file
            .entity(reference(Some(value))?)
            .ok_or_else(|| invalid("missing angle unit"))?;
        if !unit.components().any(|c| c.name == "PLANE_ANGLE_UNIT") {
            continue;
        }
        angles += 1;
        let mut seen = HashSet::new();
        for c in unit.components() {
            if !seen.insert(c.name) {
                return Err(invalid("duplicate angle unit component"));
            }
            let valid = match c.name {
                "NAMED_UNIT" => {
                    c.parameters.len() == 1 && c.parameters.get(0).is_some_and(|v| v.is_derived())
                }
                "PLANE_ANGLE_UNIT" => c.parameters.is_empty(),
                "SI_UNIT" => {
                    c.parameters.len() == 2
                        && c.parameters.get(0).is_some_and(|v| v.is_omitted())
                        && c.parameters.get(1).and_then(|v| v.as_enum()) == Some("RADIAN")
                }
                _ => false,
            };
            if !valid {
                return Err(unsupported(
                    "torus requires an unambiguous SI radian angle unit",
                ));
            }
        }
        if seen.len() != 3 {
            return Err(unsupported("incomplete radian angle unit"));
        }
    }
    if angles != 1 {
        return Err(unsupported("torus requires exactly one radian angle unit"));
    }
    Ok(())
}

impl<'s, 'a, S: EntitySource<'a>> Reader<'s, 'a, S> {
    fn vector2(&mut self, id: u64, name: &str) -> Result<[f64; 2], FastPathError> {
        let p = self.named(id, name, 2)?;
        let values = list(p.get(1))?;
        if values.len() != 2 {
            return Err(unsupported("torus pcurve must be two-dimensional"));
        }
        Ok([number(values.get(0))?, number(values.get(1))?])
    }
    fn parametric_context(&mut self, id: u64) -> Result<(), FastPathError> {
        let entity = self
            .file
            .entity(id)
            .ok_or_else(|| invalid("missing parametric context"))?;
        let mut seen = HashSet::new();
        for c in entity.components() {
            if !seen.insert(c.name) {
                return Err(invalid("duplicate parametric context component"));
            }
            let valid = match c.name {
                "GEOMETRIC_REPRESENTATION_CONTEXT" => {
                    c.parameters.len() == 1
                        && c.parameters.get(0).and_then(|v| v.as_i64()) == Some(2)
                }
                "PARAMETRIC_REPRESENTATION_CONTEXT" => c.parameters.is_empty(),
                "REPRESENTATION_CONTEXT" => {
                    c.parameters.len() == 2 && c.parameters.iter().all(|v| v.as_string().is_some())
                }
                _ => false,
            };
            if !valid {
                return Err(unsupported("noncanonical torus parameter context"));
            }
        }
        if seen.len() != 3 {
            return Err(unsupported("incomplete torus parameter context"));
        }
        self.consumed.insert(id);
        Ok(())
    }
    fn pcurve(
        &mut self,
        id: u64,
        surface: u64,
        point: [f64; 2],
        direction: [f64; 2],
    ) -> Result<(), FastPathError> {
        let p = self.named(id, "PCURVE", 3)?;
        if reference(p.get(1))? != surface {
            return Err(unsupported(
                "torus seam pcurve references a different surface",
            ));
        }
        let p = self.named(reference(p.get(2))?, "DEFINITIONAL_REPRESENTATION", 3)?;
        let line = single_reference(p.get(1), "torus pcurve requires one line")?;
        self.parametric_context(reference(p.get(2))?)?;
        let p = self.named(line, "LINE", 3)?;
        let origin = self.vector2(reference(p.get(1))?, "CARTESIAN_POINT")?;
        let p = self.named(reference(p.get(2))?, "VECTOR", 3)?;
        let magnitude = number(p.get(2))?;
        let vector = self.vector2(reference(p.get(1))?, "DIRECTION")?;
        let norm = vector[0].hypot(vector[1]);
        if norm == 0. || !norm.is_finite() || !magnitude.is_finite() || magnitude <= 0. {
            return Err(invalid("invalid torus pcurve direction"));
        }
        for i in 0..2 {
            if (origin[i] - point[i]).abs() > 1e-10
                || (vector[i] / norm * magnitude - direction[i]).abs() > 1e-12
            {
                return Err(unsupported(
                    "torus pcurve does not match the complete [0, 2pi] seam",
                ));
            }
        }
        Ok(())
    }
}

fn read_torus<'a>(
    reader: &mut Reader<'_, 'a, impl EntitySource<'a>>,
    loop_id: u64,
    surface: u64,
    uncertainty: f64,
) -> Result<Primitive, FastPathError> {
    let p = reader.named(surface, "TOROIDAL_SURFACE", 4)?;
    let mut placement = reader.placement(reference(p.get(1))?)?;
    let major = number(p.get(2))? * reader.scale;
    let minor = number(p.get(3))? * reader.scale;
    if !major.is_finite()
        || !minor.is_finite()
        || !(major + minor).is_finite()
        || minor <= 0.
        || major <= minor
    {
        return Err(unsupported(
            "only regular ring tori with major radius > minor radius > 0 are supported",
        ));
    }
    let y = cross(placement.z, placement.x);
    let expected_vertex = add(placement.origin, mul(placement.x, major + minor));
    let tolerance = ((major + minor) * 1e-11
        + placement.origin.iter().map(|v| v.abs()).fold(0., f64::max) * 2e-15
        + 1e-12)
        .max(uncertainty)
        .min(minor.min(major - minor) * 1e-6);
    let p = reader.named(loop_id, "EDGE_LOOP", 2)?;
    let edges = list(p.get(1))?;
    if edges.len() != 4 {
        return Err(unsupported(
            "complete torus requires four oriented seam edges",
        ));
    }
    let mut edge_ids = [0; 4];
    let mut oriented_ids = HashSet::new();
    for (i, value) in edges.iter().enumerate() {
        let id = reference(Some(value))?;
        if !oriented_ids.insert(id) {
            return Err(unsupported("torus loop repeats an oriented-edge record"));
        }
        let p = reader.named(id, "ORIENTED_EDGE", 5)?;
        if !p.get(1).is_some_and(|v| v.is_derived())
            || !p.get(2).is_some_and(|v| v.is_derived())
            || p.get(4).and_then(|v| v.as_bool()) != Some(i >= 2)
        {
            return Err(unsupported("torus seam loop orientation is not canonical"));
        }
        edge_ids[i] = reference(p.get(3))?;
    }
    if edge_ids[0] != edge_ids[2] || edge_ids[1] != edge_ids[3] || edge_ids[0] == edge_ids[1] {
        return Err(unsupported(
            "torus boundary must pair two distinct seams in opposite orientations",
        ));
    }
    let mut common_vertex = None;
    for (seam, &id) in edge_ids[..2].iter().enumerate() {
        let p = reader.named(id, "EDGE_CURVE", 5)?;
        let vertex = reference(p.get(1))?;
        if reference(p.get(2))? != vertex
            || p.get(4).and_then(|v| v.as_bool()) != Some(true)
            || common_vertex.is_some_and(|id| id != vertex)
        {
            return Err(unsupported(
                "torus seam edges must share one closed, forward vertex",
            ));
        }
        common_vertex = Some(vertex);
        let curve = reference(p.get(3))?;
        let p = reader.named(vertex, "VERTEX_POINT", 2)?;
        let point = reader.vector(reference(p.get(1))?, "CARTESIAN_POINT", reader.scale)?;
        if length(sub(point, expected_vertex)) > tolerance {
            return Err(unsupported("torus seam vertex does not match both circles"));
        }
        let p = reader.named(curve, "SEAM_CURVE", 4)?;
        if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
            return Err(unsupported(
                "torus seam master representation is not canonical",
            ));
        }
        let circle = reference(p.get(1))?;
        let pcurves = list(p.get(2))?;
        if pcurves.len() != 2 {
            return Err(unsupported("torus seam requires two associated pcurves"));
        }
        let p = reader.named(circle, "CIRCLE", 3)?;
        let frame = reader.placement(reference(p.get(1))?)?;
        // Source circle frames also participate in the consistency proof.
        placement.frame_error += frame.frame_error;
        let radius = number(p.get(2))? * reader.scale;
        let expected_frame = if seam == 0 {
            placement
        } else {
            Placement {
                origin: add(placement.origin, mul(placement.x, major)),
                x: placement.x,
                z: mul(y, -1.),
                frame_error: placement.frame_error,
            }
        };
        let expected_radius = if seam == 0 { major + minor } else { minor };
        if !radius.is_finite()
            || (radius - expected_radius).abs() > tolerance
            || length(sub(frame.origin, expected_frame.origin)) > tolerance
            || length(sub(frame.x, expected_frame.x)) > 1e-10
            || length(sub(frame.z, expected_frame.z)) > 1e-10
        {
            return Err(unsupported(
                "torus spatial seam circle is inconsistent with its surface",
            ));
        }
        if seam == 0 {
            reader.pcurve(reference(pcurves.get(0))?, surface, [0., TAU], [1., 0.])?;
            reader.pcurve(reference(pcurves.get(1))?, surface, [0., 0.], [1., 0.])?;
        } else {
            reader.pcurve(reference(pcurves.get(0))?, surface, [TAU, 0.], [0., 1.])?;
            reader.pcurve(reference(pcurves.get(1))?, surface, [0., 0.], [0., 1.])?;
        }
    }
    Ok(Primitive::Torus {
        placement,
        major,
        minor,
        source_tolerance: tolerance,
    })
}

fn sphere_mesh(
    center: P3,
    radius: f64,
    scale: f64,
    config: Config,
) -> Result<FastMesh, FastPathError> {
    // Barycentric chord bound: for three unit vertices pairwise <= delta apart,
    // |sum lambda_i v_i|^2 >= 1 - (4/3)sin^2(delta/2), since sum(i<j)lambda_i lambda_j<=1/3.
    // Thus every triangle point is within r*(1-sqrt(1-(4/3)sin²(delta/2))) of the sphere.
    // Each lat-long cell's angular diameter <= d_lat+d_lon. Reserve 1% for
    // floating-point coordinate/normal conversion; check the actual f32 error.
    let coordinate_error =
        8. * f64::EPSILON * (center.iter().map(|v| v.abs()).fold(0., f64::max) + radius);
    if coordinate_error >= config.linear_deflection * 0.01 || coordinate_error >= radius * 1e-4 {
        return Err(unsupported(
            "requested deflection is below world-coordinate precision",
        ));
    }
    let ratio = (config.linear_deflection * 0.99 / radius).min(1.);
    let chord_angle = 2. * (0.75 * ratio * (2. - ratio)).sqrt().asin();
    let cell_angle = (config.angular_deflection * 0.99)
        .min(chord_angle)
        .min(FRAC_PI_2);
    let step = cell_angle * 0.5;
    if !step.is_finite() || step <= 0. {
        return Err(limit("requested accuracy is too fine"));
    }
    let longitudes = (TAU / step).ceil().max(8.);
    let latitudes = (PI / step).ceil().max(4.);
    if longitudes > u32::MAX as f64 || latitudes > u32::MAX as f64 {
        return Err(limit("sphere subdivisions exceed u32"));
    }
    let (longitude_count, latitude_count) = (longitudes as usize, latitudes as usize);
    let ring_vertices = longitude_count
        .checked_mul(latitude_count - 1)
        .ok_or_else(|| limit("sphere subdivision overflow"))?;
    let vertex_count = ring_vertices
        .checked_add(2)
        .ok_or_else(|| limit("vertex count overflow"))?;
    let triangle_count = ring_vertices
        .checked_mul(2)
        .ok_or_else(|| limit("triangle count overflow"))?;
    if vertex_count > config.max_vertices.min(u32::MAX as usize)
        || triangle_count > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(limit(format!(
            "sphere requires {vertex_count} vertices and {triangle_count} triangles"
        )));
    }
    let mut positions = reserve(vertex_count, 3)?;
    let mut normals = reserve(vertex_count, 3)?;
    let mut colors = reserve(vertex_count, 4)?;
    let mut push = |unit: P3| {
        positions.extend((0..3).map(|i| center[i] + radius * unit[i]));
        normals.extend(unit.map(|v| v as f32));
        colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
    };
    push([0., 0., 1.]);
    for latitude in 1..latitude_count {
        let theta = PI * latitude as f64 / latitude_count as f64;
        let (sine, cosine) = theta.sin_cos();
        for longitude in 0..longitude_count {
            let phi = TAU * longitude as f64 / longitude_count as f64;
            let (s, c) = phi.sin_cos();
            push([sine * c, sine * s, cosine]);
        }
    }
    push([0., 0., -1.]);
    let bottom = (vertex_count - 1) as u32;
    let mut indices = reserve(triangle_count, 3)?;
    let ring = |latitude: usize, longitude: usize| {
        (1 + (latitude - 1) * longitude_count + longitude % longitude_count) as u32
    };
    for longitude in 0..longitude_count {
        indices.extend([0, ring(1, longitude), ring(1, longitude + 1)]);
        for latitude in 1..latitude_count - 1 {
            let a = ring(latitude, longitude);
            let b = ring(latitude + 1, longitude);
            let c = ring(latitude + 1, longitude + 1);
            let d = ring(latitude, longitude + 1);
            indices.extend([a, b, c, a, c, d]);
        }
        indices.extend([
            ring(latitude_count - 1, longitude),
            bottom,
            ring(latitude_count - 1, longitude + 1),
        ]);
    }
    let mesh = Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| invalid(e.to_string()))?;
    for triangle in mesh.indices.chunks_exact(3) {
        let a = mesh.vertices[triangle[0] as usize].position.map(f64::from);
        let b = mesh.vertices[triangle[1] as usize].position.map(f64::from);
        let c = mesh.vertices[triangle[2] as usize].position.map(f64::from);
        let ab = sub(b, a);
        let ac = sub(c, a);
        let cross = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        if dot(
            cross,
            mesh.vertices[triangle[0] as usize].normal.map(f64::from),
        ) <= 0.
        {
            return Err(unsupported(
                "coordinate precision collapses or reverses a sphere triangle",
            ));
        }
    }
    let delta = PI / latitude_count as f64 + TAU / longitude_count as f64;
    let chord_term = (4. / 3.) * (0.5 * delta).sin().powi(2);
    let geometric_error = radius * chord_term / (1. + (1. - chord_term).sqrt());
    let error_bound = geometric_error + coordinate_error + mesh.max_position_error;
    let angular_bound = delta + 8. * f32::EPSILON as f64;
    if error_bound > config.linear_deflection || angular_bound > config.angular_deflection {
        return Err(unsupported(
            "requested accuracy cannot be certified after float32 conversion",
        ));
    }
    Ok(FastMesh{mesh,faces:1,solids:1,unit_scale_to_mm:scale,diagnostics:vec![format!(
        "Canonical complete sphere proved from closed-shell/face/pole topology; conservative distance bound {error_bound:.9e} mm, triangle normal-variation bound {angular_bound:.9e} rad; analytic area {:.12e} mm2, volume {:.12e} mm3",
        4.*PI*radius*radius,(4./3.)*PI*radius*radius*radius)]})
}

fn torus_mesh(
    placement: Placement,
    major: f64,
    minor: f64,
    source_tolerance: f64,
    scale: f64,
    config: Config,
) -> Result<FastMesh, FastPathError> {
    // For the torus map T, |T_uu|<=R+r, |T_uv|<=r, |T_vv|=r.
    // Barycentric Taylor expansion cancels first derivatives. Parameter
    // variances are <= du²/4 and dv²/4, and the mixed moment <= du*dv/4.
    // Hence both corresponding surface and chord-triangle points differ by
    // <= ((R+r)du² + 2r*du*dv + r*dv²)/8 over each full parameter triangle.
    // Source curves are matched within their declared (strictly capped) spatial
    // uncertainty and tiny fixed angular tolerances. Reserve those agreements
    // too: two spatial offsets/radius differences, the common vertex, and circle
    // frames/pcurve endpoints. Never claim tighter accuracy than admitted input.
    let source_error = 4. * source_tolerance + 5e-10 * (major + minor);
    let linear_budget = config.linear_deflection * 0.99 - source_error;
    if !linear_budget.is_finite() || linear_budget <= 0. {
        return Err(unsupported(
            "requested torus accuracy is below admitted source uncertainty",
        ));
    }
    let coordinate_error = 16.
        * f64::EPSILON
        * (placement.origin.iter().map(|v| v.abs()).fold(0., f64::max) + major + minor)
        + (major + minor) * placement.frame_error;
    if coordinate_error >= config.linear_deflection * 0.01
        || coordinate_error >= minor.min(major - minor) * 1e-4
    {
        return Err(unsupported(
            "requested torus accuracy is below world-coordinate precision",
        ));
    }
    let angular_budget = config.angular_deflection * 0.99 - 4. * placement.frame_error;
    if angular_budget <= 0. {
        return Err(unsupported(
            "requested torus angular accuracy is below placement-frame precision",
        ));
    }
    let (nu, nv) = torus_subdivisions(major, minor, linear_budget, angular_budget)?;
    let vertex_count = nu
        .checked_mul(nv)
        .ok_or_else(|| limit("torus subdivision overflow"))?;
    let triangle_count = vertex_count
        .checked_mul(2)
        .ok_or_else(|| limit("torus triangle count overflow"))?;
    if vertex_count > config.max_vertices.min(u32::MAX as usize)
        || triangle_count > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(limit(format!(
            "torus requires {vertex_count} vertices and {triangle_count} triangles"
        )));
    }
    let mut positions = reserve(vertex_count, 3)?;
    let mut normals = reserve(vertex_count, 3)?;
    let mut colors = reserve(vertex_count, 4)?;
    let mut indices = reserve(triangle_count, 3)?;
    let mut trig_u = reserve(nu, 1)?;
    let mut trig_v = reserve(nv, 1)?;
    for i in 0..nu {
        trig_u.push((TAU * i as f64 / nu as f64).sin_cos());
    }
    for i in 0..nv {
        trig_v.push((TAU * i as f64 / nv as f64).sin_cos());
    }
    let y = cross(placement.z, placement.x);
    for &(su, cu) in &trig_u {
        let radial = add(mul(placement.x, cu), mul(y, su));
        for &(sv, cv) in &trig_v {
            let normal = add(mul(radial, cv), mul(placement.z, sv));
            let point = add(
                placement.origin,
                add(
                    mul(radial, major + minor * cv),
                    mul(placement.z, minor * sv),
                ),
            );
            positions.extend(point);
            normals.extend(normal.map(|v| v as f32));
            colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
        }
    }
    let vertex = |u: usize, v: usize| ((u % nu) * nv + (v % nv)) as u32;
    for u in 0..nu {
        for v in 0..nv {
            let (a, b, c, d) = (
                vertex(u, v),
                vertex(u + 1, v),
                vertex(u + 1, v + 1),
                vertex(u, v + 1),
            );
            indices.extend([a, b, c, a, c, d]);
        }
    }
    let mesh = Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| invalid(e.to_string()))?;
    for triangle in mesh.indices.chunks_exact(3) {
        let a = mesh.vertices[triangle[0] as usize].position.map(f64::from);
        let b = mesh.vertices[triangle[1] as usize].position.map(f64::from);
        let c = mesh.vertices[triangle[2] as usize].position.map(f64::from);
        if dot(
            cross(sub(b, a), sub(c, a)),
            mesh.vertices[triangle[0] as usize].normal.map(f64::from),
        ) <= 0.
        {
            return Err(unsupported(
                "coordinate precision collapses or reverses a torus triangle",
            ));
        }
    }
    let du = TAU / nu as f64;
    let dv = TAU / nv as f64;
    let geometric_error = ((major + minor) * du * du + 2. * minor * du * dv + minor * dv * dv) / 8.;
    let error_bound = source_error + geometric_error + coordinate_error + mesh.max_position_error;
    let angular_bound = du + dv + 4. * placement.frame_error + 8. * f32::EPSILON as f64;
    if error_bound > config.linear_deflection || angular_bound > config.angular_deflection {
        return Err(unsupported(
            "requested torus accuracy cannot be certified after float32 conversion",
        ));
    }
    Ok(FastMesh{mesh,faces:1,solids:1,unit_scale_to_mm:scale,diagnostics:vec![format!(
        "Canonical complete ring torus proved from paired spatial-circle/parameter-line seam topology (source seam matching tolerance {source_tolerance:.9e} mm, reserved source-consistency allowance {source_error:.9e} mm); periodic grid {nu} x {nv}, conservative distance bound {error_bound:.9e} mm, analytic vertex-normal variation bound {angular_bound:.9e} rad; analytic area {:.12e} mm2, volume {:.12e} mm3",
        4.*PI*PI*major*minor,2.*PI*PI*major*minor*minor)]})
}

fn torus_subdivisions(
    major: f64,
    minor: f64,
    distance: f64,
    angle: f64,
) -> Result<(usize, usize), FastPathError> {
    // For fixed product du*dv, the distance bound is smallest when
    // du/dv=sqrt(r/(R+r)); for a normal-angle-limited grid the best ratio is 1.
    // Try both endpoints and a small logarithmic range between them. Every
    // candidate independently satisfies the same conservative error bounds;
    // only the vertex count decides among them. The equal grid remains a
    // candidate, so this never needs more vertices than the previous scheme.
    let optimal_ratio = (minor / (major + minor)).sqrt().max(1e-8);
    let mut best: Option<(usize, usize, usize)> = None;
    for i in 0..=16 {
        let ratio = optimal_ratio.powf(1. - i as f64 / 16.);
        let curvature = (major + minor) * ratio * ratio + 2. * minor * ratio + minor;
        let dv = (8. * (distance / curvature))
            .sqrt()
            .min(angle / (1. + ratio))
            .min(PI / 4.);
        let du = ratio * dv;
        if !du.is_finite() || !dv.is_finite() || du <= 0. || dv <= 0. {
            continue;
        }
        let u = (TAU / du).ceil().max(8.);
        let v = (TAU / dv).ceil().max(8.);
        if u > u32::MAX as f64 || v > u32::MAX as f64 {
            continue;
        }
        let (u, v) = (u as usize, v as usize);
        let Some(count) = u.checked_mul(v) else {
            continue;
        };
        if best.is_none_or(|previous| count < previous.0) {
            best = Some((count, u, v));
        }
    }
    best.map(|(_, u, v)| (u, v))
        .ok_or_else(|| limit("requested torus subdivisions exceed addressable limits"))
}

fn reserve<T>(count: usize, stride: usize) -> Result<Vec<T>, FastPathError> {
    let size = count
        .checked_mul(stride)
        .ok_or_else(|| limit("array length overflow"))?;
    let mut result = Vec::new();
    result
        .try_reserve_exact(size)
        .map_err(|_| limit("mesh allocation exceeds available memory"))?;
    Ok(result)
}

fn arity(entity: Entity<'_>, count: usize) -> Result<Aggregate<'_>, FastPathError> {
    let p = entity
        .parameters()
        .ok_or_else(|| unsupported("complex topology instance"))?;
    if p.len() != count {
        return Err(invalid(format!(
            "#{} expects {count} parameters",
            entity.id
        )));
    }
    Ok(p)
}
fn reference(value: Option<Value<'_>>) -> Result<u64, FastPathError> {
    value
        .and_then(|v| v.as_reference())
        .ok_or_else(|| invalid("expected entity reference"))
}
fn number(value: Option<Value<'_>>) -> Result<f64, FastPathError> {
    value
        .and_then(|v| v.as_f64())
        .ok_or_else(|| invalid("expected finite number"))
}
fn list(value: Option<Value<'_>>) -> Result<Aggregate<'_>, FastPathError> {
    value
        .and_then(|v| v.as_aggregate())
        .ok_or_else(|| invalid("expected aggregate"))
}
fn single_reference(value: Option<Value<'_>>, message: &str) -> Result<u64, FastPathError> {
    let values = list(value)?;
    if values.len() != 1 {
        return Err(unsupported(message));
    }
    reference(values.get(0))
}
fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn add(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] + b[i])
}
fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn mul(a: P3, s: f64) -> P3 {
    a.map(|v| v * s)
}
fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn length(a: P3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn normalize(a: P3) -> Option<P3> {
    let scale = a.iter().map(|v| v.abs()).fold(0., f64::max);
    if !scale.is_finite() || scale == 0. {
        return None;
    }
    let a = a.map(|v| v / scale);
    let magnitude = length(a);
    Some(a.map(|v| v / magnitude))
}

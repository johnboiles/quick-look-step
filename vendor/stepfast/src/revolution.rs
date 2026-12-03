//! Shared checked STEP record readers and geometry utilities for canonical
//! surfaces of revolution. Topology proofs remain in the individual paths.
#![forbid(unsafe_code)]
use crate::fast_planar::FastPathError;
use crate::part21::source::EntitySource;
use crate::part21::{Aggregate, Entity, Value};
use std::collections::HashSet;

pub(crate) type P3 = [f64; 3];
pub(crate) const AXIS_TOLERANCE: f64 = 1e-10;
pub(crate) const ANGLE_TOLERANCE: f64 = 1e-10;
pub(crate) fn unsupported(s: impl Into<String>) -> FastPathError {
    FastPathError::Unsupported(format!("revolution: {}", s.into()))
}
pub(crate) fn invalid(s: impl Into<String>) -> FastPathError {
    FastPathError::Invalid(format!("revolution: {}", s.into()))
}
pub(crate) fn limit(s: impl Into<String>) -> FastPathError {
    FastPathError::Limit(format!("revolution: {}", s.into()))
}
pub(crate) fn geometric_type(name: &str) -> bool {
    matches!(
        name,
        "ADVANCED_BREP_SHAPE_REPRESENTATION"
            | "MANIFOLD_SOLID_BREP"
            | "CLOSED_SHELL"
            | "ADVANCED_FACE"
            | "FACE_BOUND"
            | "FACE_OUTER_BOUND"
            | "EDGE_LOOP"
            | "ORIENTED_EDGE"
            | "EDGE_CURVE"
            | "VERTEX_POINT"
            | "CARTESIAN_POINT"
            | "DIRECTION"
            | "AXIS2_PLACEMENT_3D"
            | "AXIS2_PLACEMENT_2D"
            | "CYLINDRICAL_SURFACE"
            | "CONICAL_SURFACE"
            | "PLANE"
            | "SURFACE_CURVE"
            | "SEAM_CURVE"
            | "CIRCLE"
            | "LINE"
            | "VECTOR"
            | "PCURVE"
            | "DEFINITIONAL_REPRESENTATION"
    )
}
pub(crate) fn context_type(name: &str) -> bool {
    matches!(
        name,
        "GEOMETRIC_REPRESENTATION_CONTEXT"
            | "REPRESENTATION_CONTEXT"
            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"
            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
            | "PARAMETRIC_REPRESENTATION_CONTEXT"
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
    )
}
pub(crate) fn metadata_type(name: &str) -> bool {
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
#[derive(Clone, Copy)]
pub(crate) struct Frame {
    pub(crate) origin: P3,
    pub(crate) x: P3,
    pub(crate) z: P3,
    pub(crate) frame_error: f64,
}
#[derive(Clone, Copy)]
pub(crate) struct Face {
    pub(crate) surface: u64,
    pub(crate) loop_id: u64,
    pub(crate) forward: bool,
}
pub(crate) struct Reader<'s, 'a, S: EntitySource<'a>> {
    pub(crate) file: &'s S,
    pub(crate) marker: std::marker::PhantomData<&'a ()>,
    pub(crate) consumed: HashSet<u64>,
    pub(crate) scale: f64,
    pub(crate) frame_error: f64,
}
impl<'s, 'a, S: EntitySource<'a>> Reader<'s, 'a, S> {
    pub(crate) fn named(
        &mut self,
        id: u64,
        name: &str,
        count: usize,
    ) -> Result<Aggregate<'a>, FastPathError> {
        let entity = self
            .file
            .entity(id)
            .ok_or_else(|| invalid(format!("missing #{id}")))?;
        if entity.type_name() != Some(name) {
            return Err(unsupported(format!("#{id} is not {name}")));
        }
        let p = arity(entity, count)?;
        if !p.get(0).is_some_and(|v| v.as_string().is_some()) {
            return Err(invalid("missing representation-item name"));
        }
        self.consumed.insert(id);
        Ok(p)
    }
    pub(crate) fn vector<const N: usize>(
        &mut self,
        id: u64,
        name: &str,
        scale: f64,
    ) -> Result<[f64; N], FastPathError> {
        let p = self.named(id, name, 2)?;
        let values = list(p.get(1))?;
        if values.len() != N {
            return Err(unsupported(format!("{name} requires {N} coordinates")));
        }
        let mut out = [0.; N];
        for (i, value) in values.iter().enumerate() {
            out[i] = number(Some(value))? * scale;
            if !out[i].is_finite() {
                return Err(invalid("coordinate overflow after unit conversion"));
            }
        }
        Ok(out)
    }
    pub(crate) fn frame(&mut self, id: u64) -> Result<Frame, FastPathError> {
        let p = self.named(id, "AXIS2_PLACEMENT_3D", 4)?;
        let origin = self.vector(reference(p.get(1))?, "CARTESIAN_POINT", self.scale)?;
        let z = match p.get(2) {
            Some(v) if v.is_omitted() => [0., 0., 1.],
            v => self.vector(reference(v)?, "DIRECTION", 1.)?,
        };
        let x = match p.get(3) {
            Some(v) if v.is_omitted() => [1., 0., 0.],
            v => self.vector(reference(v)?, "DIRECTION", 1.)?,
        };
        let z = normalize(z).ok_or_else(|| invalid("invalid placement axis"))?;
        let x = normalize(x).ok_or_else(|| invalid("invalid placement reference direction"))?;
        let projected = sub(x, mul(z, dot(x, z)));
        let projection_length = length(projected);
        if projection_length < 1e-10 {
            return Err(unsupported("ambiguous placement directions"));
        }
        let x = normalize(projected).ok_or_else(|| invalid("invalid placement frame"))?;
        // Projecting nearly parallel declared axes amplifies floating-point
        // construction error; include that conditioning in each output budget.
        let frame_error = 128. * f64::EPSILON / projection_length;
        self.frame_error += frame_error;
        Ok(Frame {
            origin,
            x,
            z,
            frame_error,
        })
    }
    pub(crate) fn vertex(&mut self, id: u64) -> Result<P3, FastPathError> {
        let p = self.named(id, "VERTEX_POINT", 2)?;
        self.vector(reference(p.get(1))?, "CARTESIAN_POINT", self.scale)
    }
    pub(crate) fn face(&mut self, id: u64) -> Result<Face, FastPathError> {
        let p = self.named(id, "ADVANCED_FACE", 4)?;
        let surface = reference(p.get(2))?;
        let forward = boolean(p.get(3))?;
        let bound = single(p.get(1), "face must contain one bound")?;
        let name = self
            .file
            .entity(bound)
            .and_then(|e| e.type_name())
            .ok_or_else(|| unsupported("complex face bound"))?;
        if !matches!(name, "FACE_BOUND" | "FACE_OUTER_BOUND") {
            return Err(unsupported("unknown face bound"));
        }
        let p = self.named(bound, name, 3)?;
        if !boolean(p.get(2))? {
            return Err(unsupported("bound orientation is not canonical"));
        }
        Ok(Face {
            surface,
            loop_id: reference(p.get(1))?,
            forward,
        })
    }
    pub(crate) fn oriented(&mut self, id: u64) -> Result<(u64, bool), FastPathError> {
        let p = self.named(id, "ORIENTED_EDGE", 5)?;
        if !p.get(1).is_some_and(|v| v.is_derived()) || !p.get(2).is_some_and(|v| v.is_derived()) {
            return Err(unsupported("explicit oriented-edge endpoints"));
        }
        Ok((reference(p.get(3))?, boolean(p.get(4))?))
    }
    pub(crate) fn parametric_context(&mut self, id: u64) -> Result<(), FastPathError> {
        let entity = self
            .file
            .entity(id)
            .ok_or_else(|| invalid("missing parameter context"))?;
        let mut seen = HashSet::new();
        for c in entity.components() {
            if !seen.insert(c.name) {
                return Err(unsupported("repeated parameter-context component"));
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
                return Err(unsupported("noncanonical parameter context"));
            }
        }
        if seen.len() != 3 {
            return Err(unsupported("incomplete parameter context"));
        }
        self.consumed.insert(id);
        Ok(())
    }
    pub(crate) fn pcurve_geometry(&mut self, id: u64, surface: u64) -> Result<u64, FastPathError> {
        let p = self.named(id, "PCURVE", 3)?;
        if reference(p.get(1))? != surface {
            return Err(unsupported("pcurve belongs to another surface"));
        }
        let p = self.named(reference(p.get(2))?, "DEFINITIONAL_REPRESENTATION", 3)?;
        self.parametric_context(reference(p.get(2))?)?;
        single(p.get(1), "pcurve must contain one geometric curve")
    }
    pub(crate) fn line_pcurve(
        &mut self,
        id: u64,
        surface: u64,
        origin: [f64; 2],
        direction: [f64; 2],
        tolerance: f64,
    ) -> Result<(), FastPathError> {
        let curve = self.pcurve_geometry(id, surface)?;
        let p = self.named(curve, "LINE", 3)?;
        let actual: [f64; 2] = self.vector(reference(p.get(1))?, "CARTESIAN_POINT", 1.)?;
        // Revolution parameters are mixed units: radians for u, model length for v.
        if (actual[0] - origin[0]).abs() > ANGLE_TOLERANCE
            || (actual[1] * self.scale - origin[1]).abs() > tolerance
        {
            return Err(unsupported(
                "revolution pcurve does not describe the canonical full rectangle",
            ));
        }
        let p = self.named(reference(p.get(2))?, "VECTOR", 3)?;
        if number(p.get(2))? <= 0. {
            return Err(unsupported("nonforward parameter line"));
        }
        let vector: [f64; 2] = self.vector(reference(p.get(1))?, "DIRECTION", 1.)?;
        let norm = vector[0].hypot(vector[1]);
        if !norm.is_finite()
            || norm == 0.
            || (vector[0] / norm - direction[0]).abs() > AXIS_TOLERANCE
            || (vector[1] / norm - direction[1]).abs() > AXIS_TOLERANCE
        {
            return Err(unsupported("revolution pcurve has a different direction"));
        }
        Ok(())
    }
    pub(crate) fn cap_pcurve(
        &mut self,
        id: u64,
        surface: u64,
        radius: f64,
        tolerance: f64,
    ) -> Result<(), FastPathError> {
        let curve = self.pcurve_geometry(id, surface)?;
        let p = self.named(curve, "CIRCLE", 3)?;
        if (number(p.get(2))? * self.scale - radius).abs() > tolerance {
            return Err(unsupported("cap pcurve radius differs"));
        }
        let p = self.named(reference(p.get(1))?, "AXIS2_PLACEMENT_2D", 3)?;
        let center: [f64; 2] = self.vector(reference(p.get(1))?, "CARTESIAN_POINT", self.scale)?;
        if center[0].hypot(center[1]) > tolerance {
            return Err(unsupported("cap pcurve circle is off center"));
        }
        let x: [f64; 2] = match p.get(2) {
            Some(v) if v.is_omitted() => [1., 0.],
            v => self.vector(reference(v)?, "DIRECTION", 1.)?,
        };
        let norm = x[0].hypot(x[1]);
        if norm == 0.
            || !norm.is_finite()
            || (x[0] / norm - 1.).abs() > AXIS_TOLERANCE
            || (x[1] / norm).abs() > AXIS_TOLERANCE
        {
            return Err(unsupported(
                "cap circle reference direction is not canonical",
            ));
        }
        Ok(())
    }
}

pub(crate) fn reserve<T>(count: usize, stride: usize) -> Result<Vec<T>, FastPathError> {
    let size = count
        .checked_mul(stride)
        .ok_or_else(|| limit("array size overflow"))?;
    let mut out = Vec::new();
    out.try_reserve_exact(size)
        .map_err(|_| limit("mesh allocation exceeds available memory"))?;
    Ok(out)
}
pub(crate) fn arity(entity: Entity<'_>, count: usize) -> Result<Aggregate<'_>, FastPathError> {
    let p = entity
        .parameters()
        .ok_or_else(|| unsupported("complex topology"))?;
    if p.len() != count {
        return Err(unsupported(format!(
            "entity #{} has noncanonical arity",
            entity.id
        )));
    }
    Ok(p)
}
pub(crate) fn reference(v: Option<Value<'_>>) -> Result<u64, FastPathError> {
    v.and_then(|v| v.as_reference())
        .ok_or_else(|| invalid("expected reference"))
}
pub(crate) fn number(v: Option<Value<'_>>) -> Result<f64, FastPathError> {
    v.and_then(|v| v.as_f64())
        .ok_or_else(|| invalid("expected finite number"))
}
pub(crate) fn boolean(v: Option<Value<'_>>) -> Result<bool, FastPathError> {
    v.and_then(|v| v.as_bool())
        .ok_or_else(|| invalid("expected boolean"))
}
pub(crate) fn list(v: Option<Value<'_>>) -> Result<Aggregate<'_>, FastPathError> {
    v.and_then(|v| v.as_aggregate())
        .ok_or_else(|| invalid("expected aggregate"))
}
pub(crate) fn single(v: Option<Value<'_>>, message: &str) -> Result<u64, FastPathError> {
    let a = list(v)?;
    if a.len() != 1 {
        return Err(unsupported(message));
    }
    reference(a.get(0))
}
pub(crate) fn add(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] + b[i])
}
pub(crate) fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}
pub(crate) fn mul(a: P3, b: f64) -> P3 {
    a.map(|x| x * b)
}
pub(crate) fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(crate) fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(crate) fn length(a: P3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
pub(crate) fn normalize(a: P3) -> Option<P3> {
    let max = a.iter().map(|v| v.abs()).fold(0., f64::max);
    if max == 0. || !max.is_finite() {
        return None;
    }
    let a = a.map(|v| v / max);
    Some(a.map(|v| v / length(a)))
}

pub(crate) fn length_uncertainty<'a>(
    file: &impl EntitySource<'a>,
    context: u64,
    scale: f64,
) -> Result<f64, FastPathError> {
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

pub(crate) fn require_radians<'a>(file: &impl EntitySource<'a>, context: u64) -> Result<(), FastPathError> {
    let context = file
        .entity(context)
        .ok_or_else(|| invalid("missing context"))?;
    let units = context
        .components()
        .find(|c| c.name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        .ok_or_else(|| unsupported("revolution requires explicit angle units"))?;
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
                    "revolution requires an unambiguous SI radian angle unit",
                ));
            }
        }
        if seen.len() != 3 {
            return Err(unsupported("incomplete radian angle unit"));
        }
    }
    if angles != 1 {
        return Err(unsupported(
            "revolution requires exactly one radian angle unit",
        ));
    }
    Ok(())
}

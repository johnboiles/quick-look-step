//! Conservative composition of rigid STEP assembly hierarchies.
//!
//! Every product representation, occurrence and surface style is accounted for.
//! Each unique leaf is independently proved by an existing complete geometry
//! recognizer. Unsupported structure or style causes a whole-file fallback.
#![forbid(unsafe_code)]

use crate::part21::source::{EntitySource, ScopedBody};
use crate::fast_planar::{length_scale, FastMesh, FastPathError};
use crate::mesh::Mesh;
use crate::part21::{Aggregate, Entity, Limits, StepFile, Value};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

type P3 = [f64; 3];
type Color = [f32; 4];
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub linear_deflection: f64,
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
    FastPathError::Unsupported(format!("rigid assembly: {}", s.into()))
}
fn limit(s: impl Into<String>) -> FastPathError {
    FastPathError::Limit(format!("rigid assembly: {}", s.into()))
}
fn lookup<'a>(file: &StepFile<'a>, id: u64) -> Result<Entity<'a>, FastPathError> {
    file.entity(id)
        .ok_or_else(|| unsupported(format!("missing reference #{id}")))
}
fn arity(e: Entity<'_>, count: usize) -> Result<Aggregate<'_>, FastPathError> {
    e.parameters()
        .filter(|p| p.len() == count)
        .ok_or_else(|| unsupported(format!("record #{} arity/encoding", e.id)))
}
fn reference(v: Option<Value<'_>>) -> Result<u64, FastPathError> {
    v.and_then(|v| v.as_reference())
        .ok_or_else(|| unsupported("expected reference"))
}
fn number(v: Option<Value<'_>>) -> Result<f64, FastPathError> {
    v.and_then(|v| v.as_f64())
        .ok_or_else(|| unsupported("expected finite number"))
}
fn list(v: Option<Value<'_>>) -> Result<Aggregate<'_>, FastPathError> {
    v.and_then(|v| v.as_aggregate())
        .ok_or_else(|| unsupported("expected aggregate"))
}
fn refs(v: Option<Value<'_>>) -> Result<Vec<u64>, FastPathError> {
    list(v)?.iter().map(|v| reference(Some(v))).collect()
}
fn single(v: Option<Value<'_>>) -> Result<u64, FastPathError> {
    let ids = refs(v)?;
    if ids.len() != 1 {
        return Err(unsupported("expected one member"));
    }
    Ok(ids[0])
}
fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn add(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] + b[i])
}
fn mul(a: P3, x: f64) -> P3 {
    a.map(|v| v * x)
}
fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: P3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn normalized(a: P3) -> Result<P3, FastPathError> {
    let n = norm(a);
    if !n.is_finite() || n == 0. {
        return Err(unsupported("placement direction"));
    }
    Ok(mul(a, 1. / n))
}

#[derive(Clone, Copy)]
struct Frame {
    origin: P3,
    axes: [P3; 3],
    error: f64,
}
impl Frame {
    fn rotate(self, p: P3) -> P3 {
        add(
            add(mul(self.axes[0], p[0]), mul(self.axes[1], p[1])),
            mul(self.axes[2], p[2]),
        )
    }
    fn unrotate(self, p: P3) -> P3 {
        self.axes.map(|a| dot(a, p))
    }
}
struct Reader<'s, 'a> {
    file: &'s StepFile<'a>,
    consumed: HashSet<u64>,
}
impl<'s, 'a> Reader<'s, 'a> {
    fn named(&mut self, id: u64, name: &str, n: usize) -> Result<Aggregate<'a>, FastPathError> {
        let e = lookup(self.file, id)?;
        if e.type_name() != Some(name) {
            return Err(unsupported(format!("#{id} requires {name}")));
        }
        self.consumed.insert(id);
        arity(e, n)
    }
    fn vector(&mut self, id: u64, name: &str) -> Result<P3, FastPathError> {
        let p = self.named(id, name, 2)?;
        let values = list(p.get(1))?;
        if values.len() != 3 {
            return Err(unsupported("3D placement vector required"));
        }
        Ok([
            number(values.get(0))?,
            number(values.get(1))?,
            number(values.get(2))?,
        ])
    }
    fn frame(&mut self, id: u64, scale: f64) -> Result<Frame, FastPathError> {
        let p = self.named(id, "AXIS2_PLACEMENT_3D", 4)?;
        let origin = mul(self.vector(reference(p.get(1))?, "CARTESIAN_POINT")?, scale);
        let z = if p.get(2).is_some_and(|v| v.is_omitted()) {
            [0., 0., 1.]
        } else {
            normalized(self.vector(reference(p.get(2))?, "DIRECTION")?)?
        };
        // Omitted reference direction is accepted only for the unambiguous
        // default axis. Nondefault implicit frame conventions use the kernel.
        let x = if p.get(3).is_some_and(|v| v.is_omitted()) && z == [0., 0., 1.] {
            [1., 0., 0.]
        } else {
            normalized(self.vector(reference(p.get(3))?, "DIRECTION")?)?
        };
        let projected = sub(x, mul(z, dot(x, z)));
        let conditioning = norm(projected);
        if conditioning < 1e-10 || !origin.iter().all(|v| v.is_finite()) {
            return Err(unsupported("ill-conditioned or nonfinite placement"));
        }
        let x = normalized(projected)?;
        let y = normalized(cross(z, x))?;
        Ok(Frame {
            origin,
            axes: [x, y, z],
            error: 128. * f64::EPSILON / conditioning,
        })
    }
    fn rgb(&mut self, id: u64) -> Result<Color, FastPathError> {
        let p = self.named(id, "COLOUR_RGB", 4)?;
        let mut c = [0., 0., 0., 1.];
        for i in 0..3 {
            let v = number(p.get(i + 1))?;
            if !(0.0..=1.0).contains(&v) {
                return Err(unsupported("RGB range"));
            }
            c[i] = v as f32;
        }
        // STEPConstruct::DecodeColor uses Quantity_TOC_sRGB in pinned OCCT.
        Ok(c)
    }
    fn surface(&mut self, id: u64) -> Result<Color, FastPathError> {
        let p = self.named(id, "SURFACE_STYLE_USAGE", 2)?;
        if p.get(0).and_then(|v| v.as_enum()) != Some("BOTH") {
            return Err(unsupported("one-sided surface style"));
        }
        let p = self.named(reference(p.get(1))?, "SURFACE_SIDE_STYLE", 2)?;
        let mut fill = None;
        let mut rendering = None;
        for member in refs(p.get(1))? {
            match lookup(self.file, member)?.type_name() {
                Some("SURFACE_STYLE_FILL_AREA") if fill.is_none() => fill = Some(member),
                Some("SURFACE_STYLE_RENDERING_WITH_PROPERTIES") if rendering.is_none() => {
                    rendering = Some(member)
                }
                _ => {
                    return Err(unsupported(
                        "ambiguous or unsupported surface style members",
                    ))
                }
            }
        }
        let p = self.named(
            fill.ok_or_else(|| unsupported("surface fill absent"))?,
            "SURFACE_STYLE_FILL_AREA",
            1,
        )?;
        let p = self.named(reference(p.get(0))?, "FILL_AREA_STYLE", 2)?;
        let p = self.named(single(p.get(1))?, "FILL_AREA_STYLE_COLOUR", 2)?;
        let mut color = self.rgb(reference(p.get(1))?)?;
        if let Some(rendering) = rendering {
            let p = self.named(rendering, "SURFACE_STYLE_RENDERING_WITH_PROPERTIES", 3)?;
            if p.get(0).and_then(|v| v.as_enum()) != Some("NORMAL_SHADING") {
                return Err(unsupported(
                    "surface rendering method other than normal shading",
                ));
            }
            if self.rgb(reference(p.get(1))?)? != color {
                return Err(unsupported("fill and rendering colors disagree"));
            }
            let p = self.named(single(p.get(2))?, "SURFACE_STYLE_TRANSPARENT", 1)?;
            let transparency = number(p.get(0))?;
            if !(0.0..=1.0).contains(&transparency) {
                return Err(unsupported("surface transparency outside [0,1]"));
            }
            color[3] = (1.0 - transparency) as f32;
        }
        Ok(color)
    }
    fn assignment(&mut self, id: u64) -> Result<(Color, usize), FastPathError> {
        let assignment = self.named(id, "PRESENTATION_STYLE_ASSIGNMENT", 1)?;
        let mut surface = None;
        let mut curves = Vec::new();
        for member in refs(assignment.get(0))? {
            match lookup(self.file, member)?.type_name() {
                Some("SURFACE_STYLE_USAGE") if surface.is_none() => {
                    surface = Some(self.surface(member)?)
                }
                Some("CURVE_STYLE") => curves.push(member),
                _ => return Err(unsupported("presentation style member")),
            }
        }
        let color = surface.ok_or_else(|| unsupported("surface fill color required"))?;
        if curves.len() > 1 {
            return Err(unsupported("ambiguous curve style"));
        }
        for &curve in &curves {
            self.curve(curve, color)?;
        }
        Ok((color, curves.len()))
    }
    fn curve(&mut self, id: u64, expected: Color) -> Result<(), FastPathError> {
        let p = self.named(id, "CURVE_STYLE", 4)?;
        let font = self.named(reference(p.get(1))?, "DRAUGHTING_PRE_DEFINED_CURVE_FONT", 1)?;
        if font
            .get(0)
            .and_then(|v| v.as_string())
            .transpose()
            .ok()
            .flatten()
            .as_deref()
            != Some("continuous")
        {
            return Err(unsupported("noncontinuous curve appearance"));
        }
        let width = p
            .get(2)
            .and_then(|v| v.as_typed())
            .ok_or_else(|| unsupported("curve width encoding"))?;
        if width.name != "POSITIVE_LENGTH_MEASURE"
            || width.parameters.len() != 1
            || number(width.parameters.get(0))? <= 0.
        {
            return Err(unsupported("curve width"));
        }
        // COLOUR_RGB has no opacity; surface alpha does not describe a curve.
        // Recognized curves remain diagnosed as unrendered strokes.
        if self.rgb(reference(p.get(3))?)?[..3] != expected[..3] {
            return Err(unsupported("distinct outline color"));
        }
        Ok(())
    }
}

struct Part {
    definition: u64,
    context: u64,
    frames: Vec<u64>,
    bodies: BTreeMap<u64, Body>,
    closure: HashSet<u64>,
}
struct Body {
    solid: u64,
    // Match StepFile::entities() order without scanning every sibling body.
    closure: Vec<u64>,
    faces: HashSet<u64>,
}
#[derive(Clone, Copy)]
struct LeafJob<'a> {
    solid: u64,
    body: &'a Body,
    colored: Option<&'a BTreeMap<u64, Color>>,
}
#[cfg(not(target_family = "wasm"))]
#[path = "assembly_leaf_parallel.rs"]
mod leaf_parallel;
#[cfg(all(test, not(target_family = "wasm")))]
#[path = "../tests/support/leaf_parallel_valid.rs"]
mod leaf_parallel_valid;

type BodyMeshes = BTreeMap<u64, BTreeMap<u64, FastMesh>>;
struct Node {
    product: u64,
    scale: f64,
    frames: HashMap<u64, Frame>,
}
#[derive(Clone, Copy)]
struct Edge {
    child: u64,
    source: Frame,
    target: Frame,
}
#[derive(Clone, Copy, Default)]
struct Counts {
    instances: usize,
    vertices: usize,
    triangles: usize,
    faces: usize,
}
const MAX_ASSEMBLY_DEPTH: usize = 64;

// Postorder proves a single reachable acyclic hierarchy while visiting a shared
// subtree once. Its height is computed even if reached through several paths.
fn hierarchy_order(
    node: u64,
    graph: &BTreeMap<u64, Vec<Edge>>,
    parts: &BTreeMap<u64, Part>,
    active: &mut HashSet<u64>,
    heights: &mut HashMap<u64, usize>,
    order: &mut Vec<u64>,
    depth: usize,
) -> Result<usize, FastPathError> {
    if depth > MAX_ASSEMBLY_DEPTH {
        return Err(limit("assembly hierarchy exceeds 64 transforms"));
    }
    if let Some(&height) = heights.get(&node) {
        return Ok(height);
    }
    if !active.insert(node) {
        return Err(unsupported("cyclic product assembly"));
    }
    let height = if parts.contains_key(&node) {
        0
    } else {
        let children = graph
            .get(&node)
            .filter(|e| !e.is_empty())
            .ok_or_else(|| unsupported("empty assembly representation"))?;
        let mut height = 0;
        for edge in children {
            height = height.max(
                hierarchy_order(edge.child, graph, parts, active, heights, order, depth + 1)? + 1,
            );
        }
        if height > MAX_ASSEMBLY_DEPTH {
            return Err(limit("assembly hierarchy exceeds 64 transforms"));
        }
        height
    };
    active.remove(&node);
    heights.insert(node, height);
    order.push(node);
    Ok(height)
}
fn hierarchy_counts(
    order: &[u64],
    graph: &BTreeMap<u64, Vec<Edge>>,
    parts: &BTreeMap<u64, Part>,
    meshes: Option<&BodyMeshes>,
    config: Config,
) -> Result<HashMap<u64, Counts>, FastPathError> {
    let mut counts = HashMap::new();
    for &node in order {
        let count = if let Some(part) = parts.get(&node) {
            let mut sum = Counts {
                instances: part.bodies.len(),
                ..Default::default()
            };
            if let Some(meshes) = meshes {
                for m in meshes[&node].values() {
                    sum.vertices = sum
                        .vertices
                        .checked_add(m.mesh.vertices.len())
                        .ok_or_else(|| limit("body vertex count overflow"))?;
                    sum.triangles = sum
                        .triangles
                        .checked_add(m.mesh.indices.len() / 3)
                        .ok_or_else(|| limit("body triangle count overflow"))?;
                    sum.faces = sum
                        .faces
                        .checked_add(m.faces)
                        .ok_or_else(|| limit("body face count overflow"))?;
                }
            }
            sum
        } else {
            let mut sum = Counts::default();
            for edge in &graph[&node] {
                let count: Counts = counts[&edge.child];
                sum.instances = sum
                    .instances
                    .checked_add(count.instances)
                    .ok_or_else(|| limit("instance count overflow"))?;
                sum.vertices = sum
                    .vertices
                    .checked_add(count.vertices)
                    .ok_or_else(|| limit("vertex count overflow"))?;
                sum.triangles = sum
                    .triangles
                    .checked_add(count.triangles)
                    .ok_or_else(|| limit("triangle count overflow"))?;
                sum.faces = sum
                    .faces
                    .checked_add(count.faces)
                    .ok_or_else(|| limit("face count overflow"))?;
            }
            sum
        };
        if count.instances > config.max_vertices
            || count.instances > config.max_triangles
            || count.vertices
                > config
                    .max_vertices
                    .min(u32::MAX as usize)
                    .min(usize::MAX / 4)
            || count.triangles
                > config
                    .max_triangles
                    .min(u32::MAX as usize)
                    .min(usize::MAX / 3)
        {
            return Err(limit("expanded hierarchy exceeds mesh output budget"));
        }
        counts.insert(node, count);
    }
    Ok(counts)
}
fn visit_instances(
    node: u64,
    graph: &BTreeMap<u64, Vec<Edge>>,
    parts: &BTreeMap<u64, Part>,
    path: &mut Vec<Edge>,
    emit: &mut impl FnMut(u64, &[Edge]) -> Result<(), FastPathError>,
) -> Result<(), FastPathError> {
    if parts.contains_key(&node) {
        return emit(node, path);
    }
    for &edge in &graph[&node] {
        path.push(edge);
        visit_instances(edge.child, graph, parts, path, emit)?;
        path.pop();
    }
    Ok(())
}
struct Style {
    target: u64,
    color: Color,
    base: Option<u64>,
    part: u64,
    body: u64,
}

fn closure(file: &StepFile<'_>, start: u64) -> Result<HashSet<u64>, FastPathError> {
    let mut seen = HashSet::new();
    let mut todo = vec![start];
    while let Some(id) = todo.pop() {
        if seen.insert(id) {
            todo.extend(lookup(file, id)?.references().map(|r| r.id));
        }
    }
    Ok(seen)
}

// Follow the actual product definition, context and selected body's complete
// dependencies. The representation itself is re-encoded with this one body and
// the same frames/context; no sibling geometry enters its independent proof.
fn body_closure(
    file: &StepFile<'_>,
    start: u64,
    representation: u64,
    body: u64,
    frames: &[u64],
    context: u64,
) -> Result<HashSet<u64>, FastPathError> {
    let mut seen = HashSet::new();
    let mut todo = vec![start];
    while let Some(id) = todo.pop() {
        if seen.insert(id) {
            if id == start {
                // A proved untransformed wrapper may be the original SDR
                // target. The leaf view uses its one canonical body-bearing
                // representation, retaining the original product definition.
                let p = arity(lookup(file, start)?, 2)?;
                todo.extend([reference(p.get(0))?, representation]);
            } else if id == representation {
                todo.extend(frames.iter().copied());
                todo.extend([body, context]);
            } else {
                todo.extend(lookup(file, id)?.references().map(|r| r.id));
            }
        }
    }
    Ok(seen)
}

/// A simple shape relationship expresses an alternate representation, not an
/// occurrence. Accept one connected component with exactly one body-bearing
/// representation and only identity-frame wrappers in the identical context.
fn leaf_alias(
    reader: &mut Reader<'_, '_>,
    start: u64,
    links: &BTreeMap<u64, Vec<(u64, u64)>>,
) -> Result<u64, FastPathError> {
    if !links.contains_key(&start) {
        return Ok(start);
    }
    let mut todo = vec![start];
    let mut seen = HashSet::new();
    let mut relations = HashSet::new();
    let mut canonical = None;
    let mut context = None;
    while let Some(id) = todo.pop() {
        if !seen.insert(id) {
            continue;
        }
        let entity = lookup(reader.file, id)?;
        let p = arity(entity, 3)?;
        let current_context = reference(p.get(2))?;
        if context.is_some_and(|previous| previous != current_context) {
            return Err(unsupported(
                "untransformed aliases require identical contexts",
            ));
        }
        context = Some(current_context);
        match entity.type_name() {
            Some("ADVANCED_BREP_SHAPE_REPRESENTATION") => {
                if canonical.replace(id).is_some() {
                    return Err(unsupported(
                        "untransformed aliases have multiple body representations",
                    ));
                }
            }
            Some("SHAPE_REPRESENTATION") => {
                let items = refs(p.get(1))?;
                if items.len() > 1 {
                    return Err(unsupported(
                        "alias wrapper requires at most one identity frame",
                    ));
                }
                for frame_id in items {
                    let frame =
                        reader.frame(frame_id, length_scale(reader.file, current_context)?)?;
                    if frame.origin != [0.; 3]
                        || norm(sub(frame.axes[0], [1., 0., 0.])) > 1e-12
                        || norm(sub(frame.axes[2], [0., 0., 1.])) > 1e-12
                    {
                        return Err(unsupported(
                            "untransformed alias wrapper frame is nonidentity",
                        ));
                    }
                    // An identity wrapper frame does not place a body or add
                    // a second leaf item. Account for it here, independently
                    // of the canonical representation's own frame items.
                    reader.consumed.extend(closure(reader.file, frame_id)?);
                }
                reader.consumed.insert(id);
            }
            _ => return Err(unsupported("untransformed alias representation type")),
        }
        for &(relation, other) in links.get(&id).into_iter().flatten() {
            relations.insert(relation);
            todo.push(other);
        }
    }
    reader.consumed.extend(relations);
    canonical.ok_or_else(|| unsupported("alias component has no body representation"))
}

fn definition_closure(
    file: &StepFile<'_>,
    definition: u64,
    representation: u64,
) -> Result<HashSet<u64>, FastPathError> {
    let p = arity(lookup(file, definition)?, 2)?;
    let mut result = closure(file, reference(p.get(0))?)?;
    result.extend(closure(file, representation)?);
    result.insert(definition);
    Ok(result)
}

fn context_dependency(name: &str) -> bool {
    matches!(
        name,
        "GEOMETRIC_REPRESENTATION_CONTEXT"
            | "REPRESENTATION_CONTEXT"
            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"
            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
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

fn context_units(file: &StepFile<'_>, id: u64) -> Result<Vec<u64>, FastPathError> {
    // length_scale validates the exact supported component set and dimension.
    let scale = length_scale(file, id)?;
    crate::revolution::length_uncertainty(file, id, scale)?;
    let entity = lookup(file, id)?;
    let units = entity
        .components()
        .find(|c| c.name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        .ok_or_else(|| unsupported("presentation context has no units"))?;
    let mut ids = refs(units.parameters.get(0))?;
    ids.sort_unstable();
    if ids.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(unsupported("presentation context repeats a unit"));
    }
    for member in closure(file, id)? {
        if lookup(file, member)?
            .components()
            .any(|c| !context_dependency(c.name))
        {
            return Err(unsupported(
                "presentation context includes non-context data",
            ));
        }
    }
    Ok(ids)
}
fn metadata(name: &str) -> bool {
    matches!(
        name,
        "APPLICATION_PROTOCOL_DEFINITION"
            | "APPLICATION_CONTEXT"
            | "PRODUCT_DEFINITION_FORMATION"
            | "PRODUCT"
            | "PRODUCT_CONTEXT"
            | "PRODUCT_DEFINITION_CONTEXT"
            | "PRODUCT_RELATED_PRODUCT_CATEGORY"
    )
}
fn leaf_type(name: &str) -> bool {
    matches!(
        name,
        "ADVANCED_BREP_SHAPE_REPRESENTATION"
            | "MANIFOLD_SOLID_BREP"
            | "CLOSED_SHELL"
            | "ADVANCED_FACE"
            | "FACE_BOUND"
            | "FACE_OUTER_BOUND"
            | "EDGE_LOOP"
            | "POLY_LOOP"
            | "VERTEX_LOOP"
            | "ORIENTED_EDGE"
            | "EDGE_CURVE"
            | "VERTEX_POINT"
            | "CARTESIAN_POINT"
            | "DIRECTION"
            | "AXIS2_PLACEMENT_3D"
            | "AXIS2_PLACEMENT_2D"
            | "PLANE"
            | "SPHERICAL_SURFACE"
            | "TOROIDAL_SURFACE"
            | "CYLINDRICAL_SURFACE"
            | "CONICAL_SURFACE"
            | "SURFACE_CURVE"
            | "SEAM_CURVE"
            | "CIRCLE"
            | "LINE"
            | "VECTOR"
            | "PCURVE"
            | "DEFINITIONAL_REPRESENTATION"
            | "GEOMETRIC_REPRESENTATION_CONTEXT"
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
            | "SHAPE_DEFINITION_REPRESENTATION"
            | "PRODUCT_DEFINITION_SHAPE"
            | "PRODUCT_DEFINITION"
    ) || metadata(name)
}

/// Recognize one complete rigid assembly hierarchy or direct multi-solid part.
/// Every body in each leaf is independently proved. Mapped items, occurrence-specific styles and unsupported leaf geometry
/// require a whole-file fallback. Repeated subtrees retain every occurrence.
pub fn try_mesh(file: &StepFile<'_>, config: Config) -> Result<FastMesh, FastPathError> {
    try_mesh_inner::<true>(file, config, 1)
}

/// Optionally parallelize admitted body batches and final packed-facet checks.
/// Uses at most four workers including the caller, in separate phases. The
/// regular entry point and browser remain serial. Any speculative body error
/// or unavailable thread creation replays that whole batch serially.
#[cfg(not(target_family = "wasm"))]
pub fn try_mesh_with_threads(
    file: &StepFile<'_>,
    config: Config,
    max_threads: u32,
) -> Result<FastMesh, FastPathError> {
    try_mesh_inner::<true>(file, config, max_threads.clamp(1, 4) as usize)
}

fn try_mesh_inner<const BORROWED:bool>(
    file: &StepFile<'_>,
    config: Config,
    max_threads: usize,
) -> Result<FastMesh, FastPathError> {
    if !config.linear_deflection.is_finite()
        || config.linear_deflection <= 0.
        || !config.angular_deflection.is_finite()
        || config.angular_deflection <= 0.
        || config.angular_deflection > PI
    {
        return Err(unsupported(
            "positive finite deflections required, angular <= pi",
        ));
    }
    file.validate_references()
        .map_err(|e| unsupported(e.to_string()))?;
    let mut reader = Reader {
        file,
        consumed: HashSet::new(),
    };
    let mut nodes = BTreeMap::new();
    let mut parts = BTreeMap::new();
    let mut products = HashSet::new();
    let mut product_contexts = BTreeMap::new();
    let mut alias_links: BTreeMap<u64, Vec<(u64, u64)>> = BTreeMap::new();
    for relation in file
        .entities()
        .filter(|e| e.type_name() == Some("SHAPE_REPRESENTATION_RELATIONSHIP"))
    {
        let p = arity(relation, 4)?;
        let a = reference(p.get(2))?;
        let b = reference(p.get(3))?;
        if a == b {
            return Err(unsupported("self-related shape representation"));
        }
        alias_links.entry(a).or_default().push((relation.id, b));
        alias_links.entry(b).or_default().push((relation.id, a));
    }
    for definition in file
        .entities()
        .filter(|e| e.type_name() == Some("SHAPE_DEFINITION_REPRESENTATION"))
    {
        let p = arity(definition, 2)?;
        let original_rep = reference(p.get(1))?;
        let rep = leaf_alias(&mut reader, original_rep, &alias_links)?;
        let pds = reader.named(reference(p.get(0))?, "PRODUCT_DEFINITION_SHAPE", 3)?;
        let product = reference(pds.get(2))?;
        reader.named(product, "PRODUCT_DEFINITION", 4)?;
        reader.consumed.insert(definition.id);
        if !products.insert(product) {
            return Err(unsupported("multiple representations for one product"));
        }
        let entity = lookup(file, rep)?;
        let is_leaf = match entity.type_name() {
            Some("ADVANCED_BREP_SHAPE_REPRESENTATION") => true,
            Some("SHAPE_REPRESENTATION") => false,
            _ => return Err(unsupported("assembly representation type")),
        };
        reader.consumed.insert(rep);
        let p = arity(entity, 3)?;
        let context = reference(p.get(2))?;
        let scale = length_scale(file, context)?;
        product_contexts.insert(product, context);
        let items = refs(p.get(1))?;
        let mut frames = HashMap::new();
        let mut solids = Vec::new();
        let mut seen_items = HashSet::new();
        for &id in &items {
            if !seen_items.insert(id) {
                return Err(unsupported("repeated representation item"));
            }
            match lookup(file, id)?.type_name() {
                Some("AXIS2_PLACEMENT_3D") => {
                    frames.insert(id, reader.frame(id, scale)?);
                }
                Some("MANIFOLD_SOLID_BREP") if is_leaf => solids.push(id),
                _ => {
                    return Err(unsupported(
                        "representation item requires supported solid or rigid frame",
                    ))
                }
            }
        }
        if is_leaf {
            if solids.is_empty() {
                return Err(unsupported("leaf has no solid bodies"));
            }
            let mut set = definition_closure(file, definition.id, rep)?;
            for &id in frames.keys() {
                set.extend(closure(file, id)?);
            }
            for &id in &set {
                if lookup(file, id)?.components().any(|c| !leaf_type(c.name)) {
                    return Err(unsupported("unsupported leaf dependency"));
                }
            }
            let frame_ids: Vec<_> = items
                .iter()
                .copied()
                .filter(|id| frames.contains_key(id))
                .collect();
            let mut bodies = BTreeMap::new();
            for solid in solids {
                let mut closure: Vec<_> =
                    body_closure(file, definition.id, rep, solid, &frame_ids, context)?
                        .into_iter()
                        .collect();
                closure.sort_unstable();
                let faces = closure
                    .iter()
                    .copied()
                    .filter(|&id| {
                        file.entity(id).and_then(|e| e.type_name()) == Some("ADVANCED_FACE")
                    })
                    .collect();
                bodies.insert(
                    solid,
                    Body {
                        solid,
                        closure,
                        faces,
                    },
                );
            }
            parts.insert(
                rep,
                Part {
                    definition: definition.id,
                    context,
                    frames: frame_ids,
                    bodies,
                    closure: set,
                },
            );
        } else {
            // An internal representation contains coordinate frames only. Its
            // unit context closure must not contain another geometric model.
            let set = closure(file, context)?;
            for &id in &set {
                if lookup(file, id)?.components().any(|c| {
                    !matches!(
                        c.name,
                        "GEOMETRIC_REPRESENTATION_CONTEXT"
                            | "REPRESENTATION_CONTEXT"
                            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"
                            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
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
                }) {
                    return Err(unsupported("assembly context dependency"));
                }
            }
            reader.consumed.extend(set);
        }
        if nodes
            .insert(
                rep,
                Node {
                    product,
                    scale,
                    frames,
                },
            )
            .is_some()
        {
            return Err(unsupported("ambiguous representation definition"));
        }
    }
    if parts.is_empty() {
        return Err(unsupported("requires supported leaf products"));
    }
    let mut graph: BTreeMap<u64, Vec<Edge>> = BTreeMap::new();
    let mut children = HashSet::new();
    let mut used_frames: HashMap<u64, HashSet<u64>> = HashMap::new();
    let mut occurrence_records = HashSet::new();
    for e in file
        .entities()
        .filter(|e| e.type_name() == Some("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"))
    {
        reader.consumed.insert(e.id);
        let p = arity(e, 2)?;
        let relation = reference(p.get(0))?;
        let rel = lookup(file, relation)?;
        if !rel.is_complex() {
            return Err(unsupported(
                "requires complex transformed shape relationship",
            ));
        }
        let mut child = None;
        let mut parent = None;
        let mut transform = None;
        let mut sr = false;
        let mut names = HashSet::new();
        for c in rel.components() {
            if !names.insert(c.name) {
                return Err(unsupported("ambiguous relationship component"));
            }
            match c.name {
                "REPRESENTATION_RELATIONSHIP" if c.parameters.len() == 4 => {
                    child = Some(reference(c.parameters.get(2))?);
                    parent = Some(reference(c.parameters.get(3))?);
                }
                "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" if c.parameters.len() == 1 => {
                    transform = Some(reference(c.parameters.get(0))?)
                }
                "SHAPE_REPRESENTATION_RELATIONSHIP" if c.parameters.is_empty() => sr = true,
                _ => return Err(unsupported("transformed relationship encoding")),
            }
        }
        if !sr || names.len() != 3 || !reader.consumed.insert(relation) {
            return Err(unsupported("ambiguous/reused relationship"));
        }
        let child = child.ok_or_else(|| unsupported("relationship child"))?;
        let parent = parent.ok_or_else(|| unsupported("relationship parent"))?;
        let child_node = nodes
            .get(&child)
            .ok_or_else(|| unsupported("undefined child representation"))?;
        let parent_node = nodes
            .get(&parent)
            .ok_or_else(|| unsupported("undefined parent representation"))?;
        if parts.contains_key(&parent) {
            return Err(unsupported("leaf also contains child occurrences"));
        }
        let pds_id = reference(p.get(1))?;
        let pds = reader.named(pds_id, "PRODUCT_DEFINITION_SHAPE", 3)?;
        let nauo_id = reference(pds.get(2))?;
        if !occurrence_records.insert(pds_id) || !occurrence_records.insert(nauo_id) {
            return Err(unsupported("reused occurrence definition"));
        }
        let nauo = reader.named(nauo_id, "NEXT_ASSEMBLY_USAGE_OCCURRENCE", 6)?;
        if reference(nauo.get(3))? != parent_node.product
            || reference(nauo.get(4))? != child_node.product
        {
            return Err(unsupported(
                "product occurrence and representation relationship disagree",
            ));
        }
        let transform = transform.ok_or_else(|| unsupported("relationship transform"))?;
        if !occurrence_records.insert(transform) {
            return Err(unsupported("reused occurrence transform record"));
        }
        let t = reader.named(transform, "ITEM_DEFINED_TRANSFORMATION", 4)?;
        let source = reference(t.get(2))?;
        let target = reference(t.get(3))?;
        let source_frame = *child_node
            .frames
            .get(&source)
            .ok_or_else(|| unsupported("source frame must belong to child representation"))?;
        let target_frame = *parent_node
            .frames
            .get(&target)
            .ok_or_else(|| unsupported("target frame must belong to parent representation"))?;
        // Both origins were normalized using their own representation units.
        graph.entry(parent).or_default().push(Edge {
            child,
            source: source_frame,
            target: target_frame,
        });
        children.insert(child);
        used_frames.entry(child).or_default().insert(source);
        used_frames.entry(parent).or_default().insert(target);
    }
    let roots: Vec<_> = nodes
        .keys()
        .copied()
        .filter(|id| !children.contains(id))
        .collect();
    if roots.len() != 1 {
        return Err(unsupported("requires one complete root representation"));
    }
    let root = roots[0];
    if parts.get(&root).is_some_and(|part| part.bodies.len() < 2) {
        return Err(unsupported(
            "standalone single body uses its direct geometry recognizer",
        ));
    }
    let parent_scale = nodes[&root].scale;
    for (&id, node) in &nodes {
        if !parts.contains_key(&id) || id == root {
            let extra: Vec<_> = node
                .frames
                .iter()
                .filter(|(frame, _)| !used_frames.get(&id).is_some_and(|s| s.contains(frame)))
                .collect();
            if extra.len() > 1 {
                return Err(unsupported("extra assembly representation frames"));
            }
            for (_, f) in extra {
                if f.origin != [0.; 3]
                    || norm(sub(f.axes[0], [1., 0., 0.])) > 1e-12
                    || norm(sub(f.axes[2], [0., 0., 1.])) > 1e-12
                {
                    return Err(unsupported("unused nonidentity assembly frame"));
                }
            }
        }
    }
    let mut order = Vec::new();
    let mut heights = HashMap::new();
    let depth = hierarchy_order(
        root,
        &graph,
        &parts,
        &mut HashSet::new(),
        &mut heights,
        &mut order,
        0,
    )?;
    if order.len() != nodes.len() {
        return Err(unsupported("disconnected assembly representations"));
    }
    let preliminary = hierarchy_counts(&order, &graph, &parts, None, config)?;
    let instance_count = preliminary[&root].instances;
    let mut styles = HashMap::new();
    let mut outline_count = 0usize;
    for presentation in file.entities().filter(|e| {
        e.type_name() == Some("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION")
    }) {
        reader.consumed.insert(presentation.id);
        let p = arity(presentation, 3)?;
        let context = reference(p.get(2))?;
        let mut presentation_units = None;
        let mut compatible_contexts = HashMap::new();
        for id in refs(p.get(1))? {
            let e = lookup(file, id)?;
            let override_style = e.type_name() == Some("OVER_RIDING_STYLED_ITEM");
            let p = reader.named(
                id,
                if override_style {
                    "OVER_RIDING_STYLED_ITEM"
                } else {
                    "STYLED_ITEM"
                },
                if override_style { 4 } else { 3 },
            )?;
            let target = reference(p.get(2))?;
            let mut matching = Vec::new();
            for (&part_id, part) in &parts {
                for (&body_id, body) in &part.bodies {
                    if body.solid != target && !body.faces.contains(&target) {
                        continue;
                    }
                    let compatible = if context == part.context {
                        true
                    } else if let Some(&compatible) = compatible_contexts.get(&part.context) {
                        compatible
                    } else {
                        // Styling does not place or instantiate geometry.
                        // Distinct 3D contexts may share appearance when their
                        // actual unit entity sets agree, without inferred units.
                        if presentation_units.is_none() {
                            presentation_units = Some(context_units(file, context)?);
                        }
                        let compatible = presentation_units.as_ref()
                            == Some(&context_units(file, part.context)?);
                        compatible_contexts.insert(part.context, compatible);
                        if compatible {
                            reader.consumed.extend(closure(file, context)?);
                        }
                        compatible
                    };
                    if compatible {
                        matching.push((part_id, body_id, body));
                    }
                }
            }
            if matching.len() != 1 {
                return Err(unsupported(
                    "surface style must target exactly one leaf solid/face",
                ));
            }
            let (part_id, body_id, body) = matching[0];
            let (color, curves) = reader.assignment(single(p.get(1))?)?;
            if override_style && target == body.solid {
                return Err(unsupported("solid override"));
            }
            outline_count += curves;
            if styles
                .insert(
                    id,
                    Style {
                        target,
                        color,
                        base: if override_style {
                            Some(reference(p.get(3))?)
                        } else {
                            None
                        },
                        part: part_id,
                        body: body_id,
                    },
                )
                .is_some()
            {
                return Err(unsupported("repeated styled item"));
            }
        }
    }
    let mut colors: HashMap<(u64, u64), BTreeMap<u64, Color>> = HashMap::new();
    for style in styles.values() {
        if let Some(base) = style.base {
            let base = styles
                .get(&base)
                .ok_or_else(|| unsupported("override style base"))?;
            if base.base.is_some()
                || base.part != style.part
                || base.body != style.body
                || base.target != style.body
            {
                return Err(unsupported("face override must inherit its solid style"));
            }
        }
        if colors
            .entry((style.part, style.body))
            .or_default()
            .insert(style.target, style.color)
            .is_some()
        {
            return Err(unsupported("conflicting target surface colors"));
        }
    }
    // Writers may retain unused appearance palette definitions. Validate their
    // exact supported graph, but never infer a target or apply an unused style.
    let unused_assignments: HashSet<_> = file
        .entities()
        .filter(|e| {
            e.type_name() == Some("PRESENTATION_STYLE_ASSIGNMENT")
                && !reader.consumed.contains(&e.id)
        })
        .map(|e| e.id)
        .collect();
    if file
        .entities()
        .any(|e| e.references().any(|r| unused_assignments.contains(&r.id)))
    {
        return Err(unsupported("unapplied palette has an unaccounted owner"));
    }
    for &id in &unused_assignments {
        reader.assignment(id)?;
    }
    for part in parts.values() {
        reader.consumed.extend(part.closure.iter().copied());
    }
    let (property_entities, _) = crate::assembly_properties::consume(file, &product_contexts)?;
    reader.consumed.extend(property_entities);
    for e in file.entities() {
        if !reader.consumed.contains(&e.id) && !e.type_name().is_some_and(metadata) {
            return Err(unsupported(format!(
                "unaccounted source entity #{} {:?}",
                e.id,
                e.type_name()
            )));
        }
        // Descriptive product metadata cannot smuggle another geometric graph
        // into the set of accounted assembly entities.
        if e.type_name().is_some_and(metadata) {
            for r in e.references() {
                if !lookup(file, r.id)?.type_name().is_some_and(metadata) {
                    return Err(unsupported("metadata references nonmetadata"));
                }
            }
        }
    }
    let mut meshes = BTreeMap::new();
    let mut unique_face_ids = HashSet::new();
    let mut unique_vertices = 0usize;
    let mut unique_triangles = 0usize;
    let mut diagnostics = Vec::new();
    #[cfg(not(target_family = "wasm"))]
    let mut leaf_parallel_enabled = max_threads > 1;
    for (&id, part) in &parts {
        let mut body_meshes = BTreeMap::new();
        let mut bodies = part.bodies.iter().peekable();
        // Empty iterators allocate no storage on the default/wasm serial path.
        let mut queued_jobs = Vec::<LeafJob<'_>>::new().into_iter();
        let mut queued_meshes = Vec::<FastMesh>::new().into_iter();
        #[cfg(not(target_family = "wasm"))]
        let workers = if leaf_parallel_enabled {
            leaf_parallel::workers(part, max_threads)
        } else {
            1
        };
        loop {
            let (job, queued) = if let Some(job) = queued_jobs.next() {
                (job, true)
            } else if let Some((&solid, body)) = bodies.next() {
                (LeafJob { solid, body, colored: colors.get(&(id, solid)) }, false)
            } else {
                break;
            };
            #[cfg(not(target_family = "wasm"))]
            if !queued && workers > 1 && leaf_parallel_enabled {
                if let Some(mut footprint) = leaf_parallel::footprint(file, job.body) {
                    let mut jobs = Vec::with_capacity(leaf_parallel::MAX_JOBS);
                    jobs.push(job);
                    let maximum = leaf_parallel::MAX_JOBS.min(workers * 4);
                    while jobs.len() < maximum {
                        let Some((&solid, body)) = bodies.peek().copied() else { break; };
                        let Some(next) = leaf_parallel::footprint(file, body) else { break; };
                        let Some(combined) = footprint.checked_add(next) else { break; };
                        footprint = combined;
                        bodies.next();
                        jobs.push(LeafJob { solid, body, colored: colors.get(&(id, solid)) });
                    }
                    if jobs.len() >= leaf_parallel::MIN_JOBS {
                        let remaining = config.max_vertices.checked_sub(unique_vertices)
                            .zip(config.max_triangles.checked_sub(unique_triangles));
                        let meshes = remaining.and_then(|(vertices, triangles)| {
                            leaf_parallel::run::<BORROWED>(file, id, part, &jobs, config,
                                workers, vertices, triangles)
                        });
                        if let Some(meshes) = meshes {
                            queued_meshes = meshes.into_iter();
                        } else {
                            // Workers and every speculative output have been dropped.
                            // Replay this entire batch with the original caps/order;
                            // do not expose a speculative error or reuse a prefix.
                            leaf_parallel_enabled = false;
                        }
                    }
                    queued_jobs = jobs.into_iter();
                    continue;
                }
            }
            let LeafJob { solid, body, colored } = job;
            let mesh = if queued {
                if let Some(mesh) = queued_meshes.next() {
                    mesh
                } else {
                    mesh_body::<BORROWED>(file, id, part, solid, body, colored, config)?
                }
            } else {
                mesh_body::<BORROWED>(file, id, part, solid, body, colored, config)?
            };
            if mesh.solids != 1 || mesh.faces != body.faces.len() {
                return Err(unsupported("leaf coverage differs from source"));
            }
            unique_face_ids.extend(body.faces.iter().copied());
            unique_vertices = unique_vertices
                .checked_add(mesh.mesh.vertices.len())
                .ok_or_else(|| limit("unique vertex count"))?;
            unique_triangles = unique_triangles
                .checked_add(mesh.mesh.indices.len() / 3)
                .ok_or_else(|| limit("unique triangle count"))?;
            if unique_vertices > config.max_vertices || unique_triangles > config.max_triangles {
                return Err(limit("unique parts already exceed expanded output budget"));
            }
            diagnostics.push(format!(
                "leaf representation #{id}, solid #{solid}: {} faces, {} triangles; {}",
                mesh.faces,
                mesh.mesh.indices.len() / 3,
                mesh.diagnostics.join("; ")
            ));
            body_meshes.insert(solid, mesh);
        }
        meshes.insert(id, body_meshes);
    }
    // Repeated subtree totals are memoized per definition, so output caps are
    // checked before allocating expanded arrays or traversing all occurrences.
    let counts = hierarchy_counts(&order, &graph, &parts, Some(&meshes), config)?;
    let count = counts[&root];
    let vertices = count.vertices;
    let triangles = count.triangles;
    let faces = count.faces;
    let mut positions = Vec::with_capacity(vertices * 3);
    let mut normals = Vec::with_capacity(vertices * 3);
    let mut vertex_colors = Vec::with_capacity(vertices * 4);
    let mut indices = Vec::with_capacity(triangles * 3);
    // Keep only one small transform record per occurrence, not an interval
    // reference buffer for every triangle. Child meshes remain available.
    let mut packed_instances = Vec::with_capacity(instance_count);
    let radii: HashMap<_, _> = meshes
        .iter()
        .flat_map(|(&id, bodies)| {
            bodies.iter().map(move |(&solid, mesh)| {
                (
                    (id, solid),
                    mesh.mesh
                        .vertices
                        .iter()
                        .map(|v| norm(v.position.map(f64::from)))
                        .fold(0., f64::max),
                )
            })
        })
        .collect();
    let mut composition_error = 0f64;
    let mut angular_error = 0f64;
    visit_instances(root, &graph, &parts, &mut Vec::new(), &mut |part, path| {
        for (&solid, body_mesh) in &meshes[&part] {
            let mesh = &body_mesh.mesh;
            let radius = radii[&(part, solid)];
            let offset = (positions.len() / 3) as u32;
            // Compose around the leaf's double-precision origin. This avoids making
            // enormous translation coefficients that later cancel each vertex.
            let mut center = mesh.origin;
            let mut axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
            let mut center_error = 0.;
            let mut axis_error = 0.;
            for edge in path.iter().rev() {
                let local = sub(center, edge.source.origin);
                let frame_error = edge.source.error + edge.target.error + 64. * f64::EPSILON;
                let magnitude =
                    norm(center) + norm(edge.source.origin) + norm(edge.target.origin) + radius;
                center_error = (1. + frame_error) * center_error
                    + frame_error * norm(local)
                    + 512. * f64::EPSILON * magnitude;
                axis_error = (1. + frame_error) * axis_error + frame_error + 128. * f64::EPSILON;
                center = add(
                    edge.target.origin,
                    edge.target.rotate(edge.source.unrotate(local)),
                );
                axes = axes.map(|axis| edge.target.rotate(edge.source.unrotate(axis)));
            }
            let placement = Frame {
                origin: center,
                axes,
                error: axis_error,
            };
            for v in &mesh.vertices {
                positions.extend(add(center, placement.rotate(v.position.map(f64::from))));
                let normal = normalized(placement.rotate(v.normal.map(f64::from)))?;
                normals.extend(normal.map(|x| x as f32));
                vertex_colors.extend(v.color);
            }
            packed_instances.push((part, solid, axes, indices.len()));
            indices.extend(mesh.indices.iter().map(|&index| index + offset));
            let error = mesh.max_position_error
                + center_error
                + radius * axis_error
                + 128. * f64::EPSILON * (norm(center) + radius);
            composition_error = composition_error.max(error);
            angular_error = angular_error.max(4. * axis_error + 2e-6);
        }
        Ok(())
    })?;
    let mesh = Mesh::from_world(&positions, &normals, &vertex_colors, &indices)
        .map_err(|e| unsupported(e.to_string()))?;
    let facet_drift = final_facet_drift(&packed_instances, &meshes, &mesh, max_threads)?;
    // A shared normal-cone diameter can gain the packing drift at both ends.
    angular_error = (angular_error + (2. * facet_drift).next_up()).next_up();
    for triangle in mesh.indices.chunks_exact(3) {
        let p: [P3; 3] =
            std::array::from_fn(|i| mesh.vertices[triangle[i] as usize].position.map(f64::from));
        let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        if triangle
            .iter()
            .any(|&i| dot(n, mesh.vertices[i as usize].normal.map(f64::from)) <= 0.)
        {
            return Err(unsupported(
                "composition packing reverses/collapses a triangle",
            ));
        }
    }
    composition_error += mesh.max_position_error;
    if composition_error > config.linear_deflection * 0.25
        || angular_error > config.angular_deflection * 0.25
    {
        return Err(unsupported(format!("composition precision reserve exceeded: {composition_error:e} mm, {angular_error:e} rad")));
    }
    let unique_faces = unique_face_ids.len();
    diagnostics.push(format!("final assembly origin packing: outward-enclosed maximum facet direction change {facet_drift:e} rad; doubled in the angular reserve"));
    diagnostics.insert(0,format!("rigid assembly: {} unique parts, {unique_faces} unique faces, {instance_count} instances, {faces} expanded faces; {} assembly definitions, depth {depth}; child meshing uses 75% of requested tolerances; composition <= {composition_error:e} mm and {angular_error:e} rad",parts.len(),nodes.len()-parts.len()));
    let unique_bodies: usize = parts.values().map(|part| part.bodies.len()).sum();
    if unique_bodies != parts.len() {
        diagnostics.push(format!("multi-solid leaves: {unique_bodies} independently proved bodies across {} leaf representations; every body expands at every occurrence",parts.len()));
    }
    if !unused_assignments.is_empty() {
        diagnostics.push(format!(
            "{} unused surface palette definitions validated; no inferred geometry targets",
            unused_assignments.len()
        ));
    }
    if outline_count > 0 {
        diagnostics.push(format!("{outline_count} continuous curve appearance styles recognized; triangle viewer renders surface fills, no curve strokes"));
    }
    Ok(FastMesh {
        mesh,
        faces,
        solids: instance_count,
        unit_scale_to_mm: parent_scale,
        diagnostics,
    })
}

type PackedInstance = (u64, u64, [P3; 3], usize);
type PartMeshes = BTreeMap<u64, BTreeMap<u64, FastMesh>>;

// The original loop, in original instance/triangle order and with unchanged
// span errors, interval operations and finite maximum reduction.
fn facet_range(
    packed_instances: &[PackedInstance],
    meshes: &PartMeshes,
    mesh: &Mesh,
) -> Result<f64, FastPathError> {
    let mut facet_drift = 0f64;
    for &(part, solid, axes, first_index) in packed_instances {
        let child = &meshes[&part][&solid].mesh;
        let end = first_index
            .checked_add(child.indices.len())
            .ok_or_else(|| limit("composition triangle span overflow"))?;
        let packed = mesh
            .indices
            .get(first_index..end)
            .ok_or_else(|| unsupported("composition triangle span differs from child"))?;
        for (source, target) in child.indices.chunks_exact(3).zip(packed.chunks_exact(3)) {
            let original: [P3; 3] =
                std::array::from_fn(|i| child.vertices[source[i] as usize].position.map(f64::from));
            let final_points: [P3; 3] =
                std::array::from_fn(|i| mesh.vertices[target[i] as usize].position.map(f64::from));
            let reference = crate::composition_precision::reference(original, axes)?;
            facet_drift = facet_drift.max(crate::composition_precision::deviation(
                reference,
                final_points,
            )?);
        }
    }
    Ok(facet_drift)
}

fn final_facet_drift(
    instances: &[PackedInstance],
    meshes: &PartMeshes,
    mesh: &Mesh,
    max_threads: usize,
) -> Result<f64, FastPathError> {
    #[cfg(target_family = "wasm")]
    {
        let _ = max_threads;
        facet_range(instances, meshes, mesh)
    }
    #[cfg(not(target_family = "wasm"))]
    {
        let total = mesh.indices.len() / 3;
        // Fixed measured thresholds: no pool, at most four workers
        // including this caller, and about 4096 triangles per useful worker.
        if max_threads <= 1 || total < 8192 || instances.len() < 2 {
            return facet_range(instances, meshes, mesh);
        }
        let available = std::thread::available_parallelism().map_or(1, |v| v.get());
        let workers = max_threads
            .min(4)
            .min(available)
            .min(instances.len())
            .min(total / 4096);
        if workers < 2 {
            return facet_range(instances, meshes, mesh);
        }
        let mut ranges: [std::ops::Range<usize>; 4] = std::array::from_fn(|_| 0..0);
        let mut start = 0;
        for worker in 1..workers {
            // Existing first_index offsets are cumulative. Keep whole instances
            // and at least one instance per remaining range; no triangle table.
            let target = (total / workers) * worker + (total % workers) * worker / workers;
            let last = instances.len() - (workers - worker);
            let mut end = start + 1;
            while end < last && instances[end].3 / 3 < target {
                end += 1;
            }
            ranges[worker - 1] = start..end;
            start = end;
        }
        ranges[workers - 1] = start..instances.len();
        std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(workers - 1);
            let mut spawn_failed = false;
            for range in &ranges[..workers - 1] {
                let selected = &instances[range.clone()];
                match std::thread::Builder::new()
                    .stack_size(1024 * 1024)
                    .spawn_scoped(scope, move || facet_range(selected, meshes, mesh))
                {
                    Ok(handle) => handles.push(handle),
                    Err(_) => {
                        spawn_failed = true;
                        break;
                    }
                }
            }
            // Catch only to ensure explicit ordered joins finish before a
            // panic resumes. A panic never becomes an accepted partial bound.
            let caller = if spawn_failed {
                Ok(Ok(0.))
            } else {
                std::panic::catch_unwind(|| {
                    facet_range(&instances[ranges[workers - 1].clone()], meshes, mesh)
                })
            };
            let mut maximum = 0f64;
            let mut first_error = None;
            let mut first_panic = None;
            for result in handles
                .into_iter()
                .map(|handle| handle.join())
                .chain(std::iter::once(caller))
            {
                match result {
                    Ok(Ok(value)) => maximum = maximum.max(value),
                    Ok(Err(error)) => {
                        if first_error.is_none() {
                            first_error = Some(error);
                        }
                    }
                    Err(payload) => {
                        if first_panic.is_none() {
                            first_panic = Some(payload);
                        }
                    }
                }
            }
            if let Some(payload) = first_panic {
                std::panic::resume_unwind(payload);
            }
            if spawn_failed {
                // Every successfully spawned worker has been joined. Preserve
                // the serial result if host thread creation is unavailable.
                return facet_range(instances, meshes, mesh);
            }
            if let Some(error) = first_error {
                return Err(error);
            }
            Ok(maximum)
        })
    }
}


// The original one-body operation. Scheduling changes only reject-only output
// quotas during speculation; the original Config is retained for serial replay.
fn mesh_body<const BORROWED: bool>(
    file: &StepFile<'_>,
    id: u64,
    part: &Part,
    solid: u64,
    body: &Body,
    colored: Option<&BTreeMap<u64, Color>>,
    config: Config,
) -> Result<FastMesh, FastPathError> {
            let scoped=if BORROWED {scoped_mesh(file,id,part,body,colored,config)} else {None};
            let mesh=if let Some(result)=scoped {result?} else {
            let (mut data, plain_end) = subset(file, id, part, body, colored)?;
            let mut leaf = StepFile::parse(&data, Limits::default())
                .map_err(|e| unsupported(e.to_string()))?;
            let mesh = match crate::fast_planar::try_mesh(
                &leaf,
                crate::fast_planar::Config {
                    max_vertices: config.max_vertices,
                    max_triangles: config.max_triangles,
                    ..Default::default()
                },
            ) {
                Ok(mesh) => mesh,
                Err(FastPathError::Unsupported(_)) => {
                    if colored.is_some_and(|cs| cs.keys().any(|&target| target != solid)) {
                        return Err(unsupported("per-face colors on curved leaf"));
                    }
                    if colored.is_some() {
                        // The original body records precede every synthesized
                        // style. Reuse those exact bytes for the plain proof,
                        // releasing all borrowed views before truncating them.
                        drop(leaf);
                        data.truncate(plain_end);
                        data.extend(SUBSET_TRAILER);
                        leaf = StepFile::parse(&data, Limits::default())
                            .map_err(|e| unsupported(e.to_string()))?;
                    }
                    // With no styles, this is already the identical plain
                    // source/index, including its reference-validation result.
                    let analytic = crate::fast_analytic::try_mesh(
                        &leaf,
                        crate::fast_analytic::Config {
                            linear_deflection: config.linear_deflection * 0.75,
                            angular_deflection: config.angular_deflection * 0.75,
                            max_vertices: config.max_vertices,
                            max_triangles: config.max_triangles,
                        },
                    );
                    let mut mesh = match analytic {
                        Ok(mesh) => mesh,
                        Err(FastPathError::Unsupported(_)) => {
                            let leaf_config = crate::fast_cylinder::Config {
                                linear_deflection: config.linear_deflection * 0.75,
                                angular_deflection: config.angular_deflection * 0.75,
                                max_vertices: config.max_vertices,
                                max_triangles: config.max_triangles,
                            };
                            match crate::fast_cylinder::try_mesh(&leaf, leaf_config) {
                                Ok(mesh) => mesh,
                                Err(FastPathError::Unsupported(_)) => {
                                    match crate::fast_tube::try_mesh(&leaf, leaf_config) {
                                        Ok(mesh) => mesh,
                                        Err(FastPathError::Unsupported(_)) => {
                                            match crate::fast_cone::try_mesh(&leaf, leaf_config) {
                                                Ok(mesh) => mesh,
                                                Err(FastPathError::Unsupported(_)) => {
                                                    match crate::fast_apex::try_mesh(
                                                        &leaf,
                                                        leaf_config,
                                                    ) {
                                                        Ok(mesh) => mesh,
                                                        Err(FastPathError::Unsupported(_)) => {
                                                            crate::fast_rounded_prism::try_mesh(
                                                                &leaf,
                                                                leaf_config,
                                                            )?
                                                        }
                                                        Err(e) => return Err(e),
                                                    }
                                                }
                                                Err(e) => return Err(e),
                                            }
                                        }
                                        Err(e) => return Err(e),
                                    }
                                }
                                Err(e) => return Err(e),
                            }
                        }
                        Err(e) => return Err(e),
                    };
                    if let Some(color) = colored.and_then(|c| c.get(&solid)) {
                        for v in &mut mesh.mesh.vertices {
                            v.color = *color;
                        }
                    }
                    mesh
                }
                Err(e) => return Err(e),
            };
                mesh
            };
    Ok(mesh)
}

fn mesh_uncolored<'a>(leaf:&impl EntitySource<'a>,config:Config)->Result<FastMesh,FastPathError>{
    match crate::fast_planar::try_mesh_source(leaf,crate::fast_planar::Config{max_vertices:config.max_vertices,max_triangles:config.max_triangles,..Default::default()}) {
        Ok(mesh)=>Ok(mesh),Err(FastPathError::Unsupported(_))=>mesh_curved(leaf,config),Err(e)=>Err(e)
    }
}
fn mesh_curved<'a>(leaf:&impl EntitySource<'a>,config:Config)->Result<FastMesh,FastPathError>{
                    let analytic = crate::fast_analytic::try_mesh_source(
                        leaf,
                        crate::fast_analytic::Config {
                            linear_deflection: config.linear_deflection * 0.75,
                            angular_deflection: config.angular_deflection * 0.75,
                            max_vertices: config.max_vertices,
                            max_triangles: config.max_triangles,
                        },
                    );
                    let mesh = match analytic {
                        Ok(mesh) => mesh,
                        Err(FastPathError::Unsupported(_)) => {
                            let leaf_config = crate::fast_cylinder::Config {
                                linear_deflection: config.linear_deflection * 0.75,
                                angular_deflection: config.angular_deflection * 0.75,
                                max_vertices: config.max_vertices,
                                max_triangles: config.max_triangles,
                            };
                            match crate::fast_cylinder::try_mesh_source(leaf, leaf_config) {
                                Ok(mesh) => mesh,
                                Err(FastPathError::Unsupported(_)) => {
                                    match crate::fast_tube::try_mesh_source(leaf, leaf_config) {
                                        Ok(mesh) => mesh,
                                        Err(FastPathError::Unsupported(_)) => {
                                            match crate::fast_cone::try_mesh_source(leaf, leaf_config) {
                                                Ok(mesh) => mesh,
                                                Err(FastPathError::Unsupported(_)) => {
                                                    match crate::fast_apex::try_mesh_source(
                                                        leaf,
                                                        leaf_config,
                                                    ) {
                                                        Ok(mesh) => mesh,
                                                        Err(FastPathError::Unsupported(_)) => {
                                                            crate::fast_rounded_prism::try_mesh_source(
                                                                leaf,
                                                                leaf_config,
                                                            )?
                                                        }
                                                        Err(e) => return Err(e),
                                                    }
                                                }
                                                Err(e) => return Err(e),
                                            }
                                        }
                                        Err(e) => return Err(e),
                                    }
                                }
                                Err(e) => return Err(e),
                            }
                        }
                        Err(e) => return Err(e),
                    };
    Ok(mesh)
}

fn scoped_mesh(file:&StepFile<'_>,representation:u64,part:&Part,body:&Body,colors:Option<&BTreeMap<u64,Color>>,config:Config)->Option<Result<FastMesh,FastPathError>> {
    let data=subset_overlay(file,representation,part,body,colors)?;
    let overlay=StepFile::parse(&data,Limits::default()).ok()?;
    let styled=ScopedBody::new(file,&body.closure,&overlay,SUBSET_HEADER.len(),SUBSET_TRAILER.len(),true)?;
    let planar=crate::fast_planar::try_mesh_source(&styled,crate::fast_planar::Config{max_vertices:config.max_vertices,max_triangles:config.max_triangles,..Default::default()});
    match planar {
        Ok(mesh)=>Some(Ok(mesh)),
        Err(FastPathError::Unsupported(_))=>{
            if colors.is_some_and(|cs|cs.keys().any(|&target|target!=body.solid)){return Some(Err(unsupported("per-face colors on curved leaf")));}
            let result=if colors.is_some(){
                drop(styled);
                let plain=ScopedBody::new(file,&body.closure,&overlay,SUBSET_HEADER.len(),SUBSET_TRAILER.len(),false)?;
                mesh_curved(&plain,config)
            } else {mesh_curved(&styled,config)};
            Some(result.map(|mut mesh|{
                if let Some(color)=colors.and_then(|c|c.get(&body.solid)){for v in &mut mesh.mesh.vertices{v.color=*color;}}
                mesh
            }))
        }
        Err(e)=>Some(Err(e)),
    }
}

const SUBSET_HEADER: &[u8] = b"ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('assembly leaf'),'2;1');\nFILE_NAME('leaf','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n";
const SUBSET_TRAILER: &[u8] = b"ENDSEC;\nEND-ISO-10303-21;\n";

fn subset_overlay(file:&StepFile<'_>,representation:u64,part:&Part,body:&Body,colors:Option<&BTreeMap<u64,Color>>)->Option<Vec<u8>> {
    let mut data=SUBSET_HEADER.to_vec();
    for &id in &body.closure {
        if id==part.definition {
            let e=lookup(file,id).ok()?;
            let p=arity(e,2).ok()?;
            if reference(p.get(1)).ok()?!=representation {
                let definition=reference(p.get(0)).ok()?;
                data.extend(format!("#{id}=SHAPE_DEFINITION_REPRESENTATION(#{definition},#{representation});\n").bytes());
            }
        } else if id==representation {
            let items=part.frames.iter().chain(std::iter::once(&body.solid)).map(|id|format!("#{id}")).collect::<Vec<_>>().join(",");
            data.extend(format!("#{representation}=ADVANCED_BREP_SHAPE_REPRESENTATION('',({items}),#{});\n",part.context).bytes());
        }
    }
    append_styles(file,colors,&mut data).ok()?;
    data.extend(SUBSET_TRAILER);
    Some(data)
}
#[cfg(test)]
#[path = "../tests/support/body_view_valid.rs"]
mod body_view_valid;

fn subset(
    file: &StepFile<'_>,
    representation: u64,
    part: &Part,
    body: &Body,
    colors: Option<&BTreeMap<u64, Color>>,
) -> Result<(Vec<u8>, usize), FastPathError> {
    let mut data=SUBSET_HEADER.to_vec();
    for &id in &body.closure {
        let e = lookup(file, id)?;
        if e.id == part.definition && reference(arity(e, 2)?.get(1))? != representation {
            let definition = reference(arity(e, 2)?.get(0))?;
            data.extend(
                format!(
                    "#{}=SHAPE_DEFINITION_REPRESENTATION(#{definition},#{representation});",
                    e.id
                )
                .bytes(),
            );
        } else if e.id == representation {
            let items = part
                .frames
                .iter()
                .chain(std::iter::once(&body.solid))
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(",");
            data.extend(
                format!(
                    "#{representation}=ADVANCED_BREP_SHAPE_REPRESENTATION('',({items}),#{});",
                    part.context
                )
                .bytes(),
            );
        } else {
            data.extend(e.raw());
        }
        data.push(b'\n');
    }
    let plain_end = data.len();
    append_styles(file,colors,&mut data)?;
    data.extend(SUBSET_TRAILER);
    Ok((data, plain_end))
}

#[cfg(test)]
#[path = "../tests/support/assembly_subset_valid.rs"]
mod subset_valid;

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn trusted_colored_repeated_box_and_cylinder() {
        let bytes = include_bytes!("../fixtures/generated/assembly_colors.step");
        let file = StepFile::parse(bytes, Limits::default()).unwrap();
        let model = try_mesh(&file, Config::default()).unwrap();
        assert_eq!((model.faces, model.solids), (15, 3));
        let metrics = model.mesh.metrics().unwrap();
        assert_eq!(metrics.degenerate_triangles, 0);
        assert_eq!(metrics.zero_normals, 0);
        let expected_min = [0., 0., -4.];
        let expected_max = [50., 44., 30.];
        for i in 0..3 {
            assert!((metrics.bounds.min[i] - expected_min[i]).abs() < 0.1);
            assert!((metrics.bounds.max[i] - expected_max[i]).abs() < 0.1);
        }
        assert!((metrics.signed_volume / (12000. + 192. * PI) - 1.).abs() < 0.001);
        let mut colors: BTreeMap<[i32; 4], usize> = BTreeMap::new();
        for v in &model.mesh.vertices {
            *colors
                .entry(v.color.map(|x| (x * 1000.).round() as i32))
                .or_default() += 1;
        }
        assert_eq!(colors.len(), 3);
        assert_eq!(colors[&[931, 381, 313, 1000]], 40);
        assert_eq!(colors[&[349, 906, 537, 1000]], 8);
        assert!(colors[&[313, 506, 955, 1000]] > 0);
        assert!(model.diagnostics[0].contains("2 unique parts, 9 unique faces, 3 instances"));
        // Face override is the x=0 face of each box, with outward -X normal.
        for v in &model.mesh.vertices {
            if v.color[1] > 0.9 {
                let p = add(model.mesh.origin, v.position.map(f64::from));
                assert!(p[0].abs() < 1e-6 || (p[0] - 40.).abs() < 1e-6);
                assert!(v.normal[0] < -0.9999);
            }
        }
    }
}

fn append_styles(file:&StepFile<'_>,colors:Option<&BTreeMap<u64,Color>>,data:&mut Vec<u8>)->Result<(),FastPathError>{
    let mut id = file
        .entities()
        .next_back()
        .map(|e| e.id)
        .unwrap_or(0)
        .checked_add(1)
        .ok_or_else(|| limit("style id range"))?;
    if let Some(colors) = colors {
        for (&target, c) in colors {
            let has_alpha = c[3] < 1.0;
            let end = id
                .checked_add(if has_alpha { 10 } else { 8 })
                .ok_or_else(|| limit("style id range"))?;
            let side_members = if has_alpha {
                format!("#{},#{}", id + 4, id + 8)
            } else {
                format!("#{}", id + 4)
            };
            let style=format!("#{id}=STYLED_ITEM('',(#{}),#{target});\n#{}=PRESENTATION_STYLE_ASSIGNMENT((#{}));\n#{}=SURFACE_STYLE_USAGE(.BOTH.,#{});\n#{}=SURFACE_SIDE_STYLE('',({side_members}));\n#{}=SURFACE_STYLE_FILL_AREA(#{});\n#{}=FILL_AREA_STYLE('',(#{}));\n#{}=FILL_AREA_STYLE_COLOUR('',#{});\n#{}=COLOUR_RGB('',{:.17},{:.17},{:.17});\n",id+1,id+1,id+2,id+2,id+3,id+3,id+4,id+5,id+5,id+6,id+6,id+7,id+7,c[0],c[1],c[2]);
            data.extend(style.as_bytes());
            if has_alpha {
                // Re-encode the STEP transparency property, preserving the
                // decoded f32 alpha through the independently checked leaf.
                let properties=format!("#{}=SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,#{},(#{}));\n#{}=SURFACE_STYLE_TRANSPARENT({:.17});\n",id+8,id+7,id+9,id+9,1.0-f64::from(c[3]));
                data.extend(properties.as_bytes());
            }
            id = end;
        }
    }
    Ok(())
}

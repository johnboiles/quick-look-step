//! Conservative, native-free tessellation for complete planar polygonal B-reps.
//!
//! Unsupported models return a whole-file fallback reason. No geometry is
//! silently dropped. This path intentionally excludes assemblies, curved
//! edges/surfaces, assemblies, ambiguous rings, and ambiguous presentation styles.
#![forbid(unsafe_code)]

use crate::mesh::Mesh;
use crate::part21::source::EntitySource;
use crate::part21::{Aggregate, Entity, StepFile, Value};
use std::collections::{HashMap, HashSet};
use std::fmt;

type P3 = [f64; 3];

#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub max_vertices: usize,
    pub max_triangles: usize,
    pub max_face_vertices: usize,
    /// Bound the quadratic simple-polygon checks over the entire model.
    pub max_polygon_tests: usize,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
            max_face_vertices: 1024,
            max_polygon_tests: 2_000_000,
        }
    }
}

#[derive(Debug)]
pub struct FastMesh {
    pub mesh: Mesh,
    pub faces: usize,
    pub solids: usize,
    pub unit_scale_to_mm: f64,
    pub diagnostics: Vec<String>,
}

/// Planar surface coverage, without interpreting a shell as a solid.
#[derive(Debug)]
pub struct SurfaceMesh {
    /// `solids` is always zero. Its mesh signed-volume integral is not a solid
    /// volume; for open sheets it depends on the chosen coordinate origin.
    pub model: FastMesh,
    pub surface_models: usize,
    pub open_shells: usize,
    pub closed_shells: usize,
    /// Unpaired directed polygon boundary segments, counted within each shell.
    pub boundary_edges: usize,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FastPathError {
    Unsupported(String),
    Invalid(String),
    Limit(String),
}
impl fmt::Display for FastPathError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unsupported(s) => write!(f, "planar fast path unsupported: {s}"),
            Self::Invalid(s) => write!(f, "invalid planar B-rep: {s}"),
            Self::Limit(s) => write!(f, "planar fast path limit: {s}"),
        }
    }
}
impl std::error::Error for FastPathError {}
fn unsupported(s: impl Into<String>) -> FastPathError {
    FastPathError::Unsupported(s.into())
}
fn invalid(s: impl Into<String>) -> FastPathError {
    FastPathError::Invalid(s.into())
}
fn limit(s: impl Into<String>) -> FastPathError {
    FastPathError::Limit(s.into())
}

/// Try an exact polygonal mesh. A caller may fall back on Unsupported; Invalid
/// indicates corrupt geometry and Limit indicates a caller-specified resource cap.
pub fn try_mesh(file: &StepFile<'_>, config: Config) -> Result<FastMesh, FastPathError> {
    try_mesh_source(file, config)
}

pub(crate) fn try_mesh_source<'a>(file: &impl EntitySource<'a>, config: Config) -> Result<FastMesh, FastPathError> {
    let histogram = file.type_histogram();
    for name in histogram.keys() {
        if name.contains("TRANSFORMATION")
            || name.contains("ASSEMBLY_USAGE")
            || matches!(
                *name,
                "MAPPED_ITEM"
                    | "REPRESENTATION_MAP"
                    | "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"
                    | "BREP_WITH_VOIDS"
                    | "ORIENTED_CLOSED_SHELL"
                    | "ORIENTED_FACE"
            )
        {
            return Err(unsupported(format!("placement/topology entity {name}")));
        }
        if (name.contains("STYLE") || name.contains("COLOUR") || name.contains("COLOR"))
            && !matches!(
                *name,
                "STYLED_ITEM"
                    | "PRESENTATION_STYLE_ASSIGNMENT"
                    | "SURFACE_STYLE_USAGE"
                    | "SURFACE_SIDE_STYLE"
                    | "SURFACE_STYLE_FILL_AREA"
                    | "SURFACE_STYLE_RENDERING_WITH_PROPERTIES"
                    | "SURFACE_STYLE_TRANSPARENT"
                    | "FILL_AREA_STYLE"
                    | "FILL_AREA_STYLE_COLOUR"
                    | "COLOUR_RGB"
            )
            || name.contains("TEXTURE")
            || name.contains("MATERIAL")
            || name.contains("TESSELLATED")
            || name.contains("TRIANGULATED")
        {
            return Err(unsupported(format!("presentation/geometry entity {name}")));
        }
        if name.ends_with("SHAPE_REPRESENTATION")
            && !matches!(
                *name,
                "ADVANCED_BREP_SHAPE_REPRESENTATION"
                    | "FACETED_BREP_SHAPE_REPRESENTATION"
                    | "SHAPE_REPRESENTATION"
            )
        {
            return Err(unsupported(format!("shape representation {name}")));
        }
    }
    let unsupported_complex_presentation = |name: &str| {
        name.ends_with("SHAPE_REPRESENTATION")
            || name.contains("STYLE")
            || name.contains("COLOUR")
            || name.contains("COLOR")
    };
    // Typical exports repeat many complex parametric contexts. Their distinct
    // names were already recorded by the parser; decode full records only if
    // the original predicate can match, retaining its order and diagnostics.
    if file
        .complex_type_names()
        .iter()
        .copied()
        .any(unsupported_complex_presentation)
    {
        for entity in file.entities().filter(|e| e.is_complex()) {
            if entity
                .components()
                .any(|c| unsupported_complex_presentation(c.name))
            {
                return Err(unsupported(format!(
                    "complex representation/presentation instance #{}",
                    entity.id
                )));
            }
        }
    }
    let roots: Vec<_> = file
        .entities()
        .filter(|e| {
            matches!(
                e.type_name(),
                Some(
                    "ADVANCED_BREP_SHAPE_REPRESENTATION"
                        | "FACETED_BREP_SHAPE_REPRESENTATION"
                        | "SHAPE_REPRESENTATION"
                )
            )
        })
        .collect();
    if roots.is_empty() {
        return Err(unsupported("no direct shape representation"));
    }
    file.validate_references()
        .map_err(|e| invalid(e.to_string()))?;
    let context_id = connected_representations(file, &roots)?;
    let unit_scale = length_scale(file, context_id)?;
    let style_colors = surface_colors(file)?;
    let mut builder = Builder {
        file,
        marker: std::marker::PhantomData,
        config,
        unit_scale,
        positions: Vec::new(),
        normals: Vec::new(),
        colors: Vec::new(),
        indices: Vec::new(),
        faces: HashSet::new(),
        solids: HashSet::new(),
        polygon_tests: 0,
        style_colors,
        vertex_cache: HashMap::new(),
        edge_cache: HashMap::new(),
    };
    for root in &roots {
        let root_args = fields::<3>(*root)?;
        let items = list(root_args.get(1), root.id, "representation items")?;
        if items.is_empty() {
            return Err(invalid(format!("empty representation #{}", root.id)));
        }
        for item in items {
            let id = reference(Some(item), root.id, "representation item")?;
            let entity = lookup(file, id)?;
            match entity.type_name() {
                Some("AXIS2_PLACEMENT_3D") => {
                    builder.axis(id)?;
                }
                Some("MANIFOLD_SOLID_BREP" | "FACETED_BREP") => builder.solid(entity)?,
                Some(name) => return Err(unsupported(format!("representation item #{id} {name}"))),
                None => return Err(unsupported(format!("complex representation item #{id}"))),
            }
        }
    }
    if builder.solids.is_empty() {
        return Err(unsupported("no supported solid"));
    }
    let is_complex_geometry = |name: &str| {
        matches!(
            name,
            "ADVANCED_FACE" | "FACE_SURFACE" | "FACE" | "MANIFOLD_SOLID_BREP" | "FACETED_BREP"
        )
    };
    let may_have_complex_geometry = file
        .complex_type_names()
        .iter()
        .copied()
        .any(is_complex_geometry);
    // Include every source face and solid, not just a convenient subset of roots.
    for entity in file.entities() {
        match entity.type_name() {
            Some("ADVANCED_FACE" | "FACE_SURFACE" | "FACE")
                if !builder.faces.contains(&entity.id) =>
            {
                return Err(unsupported(format!(
                    "face #{} lies outside the supported roots",
                    entity.id
                )))
            }
            Some("MANIFOLD_SOLID_BREP" | "FACETED_BREP")
                if !builder.solids.contains(&entity.id) =>
            {
                return Err(unsupported(format!(
                    "solid #{} lies outside the supported roots",
                    entity.id
                )))
            }
            None if may_have_complex_geometry
                && entity.components().any(|c| is_complex_geometry(c.name)) =>
            {
                return Err(unsupported(format!("complex face/solid #{}", entity.id)))
            }
            _ => {}
        }
    }
    if builder
        .style_colors
        .keys()
        .any(|id| !builder.faces.contains(id) && !builder.solids.contains(id))
    {
        return Err(unsupported("color assignment targets unsupported geometry"));
    }
    let mesh = Mesh::from_world(
        &builder.positions,
        &builder.normals,
        &builder.colors,
        &builder.indices,
    )
    .map_err(|e| invalid(e.to_string()))?;
    let metrics = mesh.metrics().map_err(|e| invalid(e.to_string()))?;
    if metrics.degenerate_triangles != 0 {
        return Err(invalid("precision loss produced degenerate triangles"));
    }
    if metrics.signed_volume <= 0.0 {
        return Err(invalid("closed solid has nonpositive signed volume"));
    }
    Ok(FastMesh { mesh, faces:builder.faces.len(), solids:builder.solids.len(), unit_scale_to_mm:unit_scale, diagnostics:vec![format!("Complete planar polygonal B-rep; all source faces accounted for. {} RGBA surface style assignments transferred.",builder.style_colors.len())] })
}

/// Mesh a direct, complete planar shell-based surface representation.
///
/// This entry point does not relax the closed-solid path. It accepts no solids,
/// assemblies or oriented-shell wrappers, preserves face orientation and uses
/// exactly the same polygon triangulator. Unsupported source kinds fall back
/// for the whole file. Surface shells never imply a physical enclosed volume.
pub fn try_surface_mesh(file: &StepFile<'_>, config: Config) -> Result<SurfaceMesh, FastPathError> {
    if !file
        .type_histogram()
        .contains_key("MANIFOLD_SURFACE_SHAPE_REPRESENTATION")
    {
        return Err(unsupported("no direct manifold surface representation"));
    }
    // Keep this separate proof deliberately narrow. Every geometry/style entity
    // must also be reachable through the supported representation/style graph.
    for entity in file.entities() {
        for component in entity.components() {
            if !surface_entity_type(component.name)
                || entity.is_complex() && !surface_context_type(component.name)
            {
                return Err(unsupported(format!(
                    "planar sheet entity #{} {}",
                    entity.id, component.name
                )));
            }
        }
    }
    let roots: Vec<_> = file
        .entities()
        .filter(|e| {
            matches!(
                e.type_name(),
                Some("MANIFOLD_SURFACE_SHAPE_REPRESENTATION" | "SHAPE_REPRESENTATION")
            )
        })
        .collect();
    if !roots
        .iter()
        .any(|e| e.type_name() == Some("MANIFOLD_SURFACE_SHAPE_REPRESENTATION"))
    {
        return Err(unsupported("no direct manifold surface representation"));
    }
    file.validate_references()
        .map_err(|e| invalid(e.to_string()))?;
    let context = connected_representations(file, &roots)?;
    let unit_scale = length_scale(file, context)?;
    let style_colors = surface_colors_for(file, |name| {
        matches!(name, "ADVANCED_FACE" | "FACE_SURFACE" | "FACE")
    })?;
    let mut builder = Builder {
        file,
        marker: std::marker::PhantomData,
        config,
        unit_scale,
        positions: Vec::new(),
        normals: Vec::new(),
        colors: Vec::new(),
        indices: Vec::new(),
        faces: HashSet::new(),
        solids: HashSet::new(),
        polygon_tests: 0,
        style_colors,
        vertex_cache: HashMap::new(),
        edge_cache: HashMap::new(),
    };
    let mut models = HashSet::new();
    let mut shells = HashSet::new();
    let (mut open_shells, mut closed_shells, mut boundary_edges) = (0usize, 0usize, 0usize);
    for &root in &roots {
        let p = fields::<3>(root)?;
        let items = list(p.get(1), root.id, "surface representation items")?;
        if items.is_empty() {
            return Err(unsupported("empty surface representation"));
        }
        let mut frame = None;
        for item in items {
            let id = reference(Some(item), root.id, "surface item")?;
            let entity = lookup(file, id)?;
            if entity.type_name() == Some("AXIS2_PLACEMENT_3D") {
                if frame.replace(id).is_some() {
                    return Err(unsupported("multiple surface representation frames"));
                }
                let p = named_fields::<4>(entity, "AXIS2_PLACEMENT_3D")?;
                let plane = builder.axis(id)?;
                let x = if p.get(3).is_some_and(|v| v.is_omitted()) {
                    [1., 0., 0.]
                } else {
                    builder.direction(reference(p.get(3), id, "frame reference direction")?)?
                };
                if plane.origin != [0.; 3] || plane.normal != [0., 0., 1.] || x != [1., 0., 0.] {
                    return Err(unsupported("nonidentity surface representation frame"));
                }
                continue;
            }
            let p = named_fields::<2>(entity, "SHELL_BASED_SURFACE_MODEL")?;
            if !models.insert(id) {
                return Err(unsupported("repeated surface model"));
            }
            let boundaries = list(p.get(1), id, "surface model shells")?;
            if boundaries.is_empty() {
                return Err(unsupported("empty surface model"));
            }
            for item in boundaries {
                let shell_id = reference(Some(item), id, "surface shell")?;
                if !shells.insert(shell_id) {
                    return Err(unsupported("shared or repeated surface shell"));
                }
                let shell = lookup(file, shell_id)?;
                let closed = match shell.type_name() {
                    Some("OPEN_SHELL") => {
                        open_shells += 1;
                        false
                    }
                    Some("CLOSED_SHELL") => {
                        closed_shells += 1;
                        true
                    }
                    _ => {
                        return Err(unsupported(format!(
                            "surface shell #{shell_id} has unsupported type"
                        )))
                    }
                };
                boundary_edges = boundary_edges
                    .checked_add(builder.sheet_shell(shell, closed)?)
                    .ok_or_else(|| limit("surface boundary edges"))?;
            }
        }
    }
    if models.is_empty() {
        return Err(unsupported("no shell-based surface model"));
    }
    for entity in file.entities() {
        let present = match entity.type_name() {
            Some("SHELL_BASED_SURFACE_MODEL") => models.contains(&entity.id),
            Some("OPEN_SHELL" | "CLOSED_SHELL") => shells.contains(&entity.id),
            Some("ADVANCED_FACE" | "FACE_SURFACE" | "FACE") => builder.faces.contains(&entity.id),
            _ => true,
        };
        if !present {
            return Err(unsupported(format!(
                "unaccounted surface container/face #{}",
                entity.id
            )));
        }
    }
    if builder
        .style_colors
        .keys()
        .any(|id| !builder.faces.contains(id))
    {
        return Err(unsupported(
            "surface color target is outside the represented sheets",
        ));
    }
    let mut reachable = HashSet::new();
    let mut todo: Vec<_> = roots.iter().map(|e| e.id).collect();
    for entity in file.entities() {
        if entity.type_name() == Some("STYLED_ITEM") {
            todo.push(entity.id);
        }
        if entity.type_name() == Some("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION") {
            let p = fields::<3>(entity)?;
            for item in list(p.get(1), entity.id, "presentation items")? {
                let item = lookup(file, reference(Some(item), entity.id, "presentation item")?)?;
                if item.type_name() != Some("STYLED_ITEM") {
                    return Err(unsupported("surface presentation contains non-style items"));
                }
            }
            todo.push(entity.id);
        }
    }
    while let Some(id) = todo.pop() {
        if reachable.insert(id) {
            todo.extend(lookup(file, id)?.references().map(|r| r.id));
        }
    }
    for entity in file.entities() {
        if entity
            .type_name()
            .is_some_and(surface_geometry_or_style_type)
            && !reachable.contains(&entity.id)
        {
            return Err(unsupported(format!(
                "unaccounted surface geometry/style #{}",
                entity.id
            )));
        }
    }
    let mesh = Mesh::from_world(
        &builder.positions,
        &builder.normals,
        &builder.colors,
        &builder.indices,
    )
    .map_err(|e| invalid(e.to_string()))?;
    let metrics = mesh.metrics().map_err(|e| invalid(e.to_string()))?;
    if metrics.degenerate_triangles != 0 {
        return Err(invalid(
            "surface coordinate packing produced degenerate triangles",
        ));
    }
    let model = FastMesh {
        mesh, faces: builder.faces.len(), solids: 0, unit_scale_to_mm: unit_scale,
        diagnostics: vec![format!("Complete planar surface coverage: {} models, {open_shells} open shells, {closed_shells} closed shells, {boundary_edges} boundary segments; every source shell/face accounted for. Sheet orientation and face RGBA preserved. No solid validity or enclosed volume is claimed.", models.len())],
    };
    Ok(SurfaceMesh {
        model,
        surface_models: models.len(),
        open_shells,
        closed_shells,
        boundary_edges,
    })
}

fn surface_geometry_or_style_type(name: &str) -> bool {
    matches!(
        name,
        "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
            | "SHAPE_REPRESENTATION"
            | "SHELL_BASED_SURFACE_MODEL"
            | "OPEN_SHELL"
            | "CLOSED_SHELL"
            | "ADVANCED_FACE"
            | "FACE_SURFACE"
            | "FACE"
            | "FACE_BOUND"
            | "FACE_OUTER_BOUND"
            | "EDGE_LOOP"
            | "POLY_LOOP"
            | "ORIENTED_EDGE"
            | "EDGE_CURVE"
            | "VERTEX_POINT"
            | "SURFACE_CURVE"
            | "PCURVE"
            | "DEFINITIONAL_REPRESENTATION"
            | "CARTESIAN_POINT"
            | "DIRECTION"
            | "VECTOR"
            | "LINE"
            | "PLANE"
            | "AXIS2_PLACEMENT_3D"
            | "STYLED_ITEM"
            | "PRESENTATION_STYLE_ASSIGNMENT"
            | "SURFACE_STYLE_USAGE"
            | "SURFACE_SIDE_STYLE"
            | "SURFACE_STYLE_FILL_AREA"
            | "FILL_AREA_STYLE"
            | "FILL_AREA_STYLE_COLOUR"
            | "COLOUR_RGB"
            | "SURFACE_STYLE_RENDERING_WITH_PROPERTIES"
            | "SURFACE_STYLE_TRANSPARENT"
            | "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION"
    )
}
fn surface_context_type(name: &str) -> bool {
    matches!(
        name,
        "GEOMETRIC_REPRESENTATION_CONTEXT"
            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"
            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
            | "REPRESENTATION_CONTEXT"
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
fn surface_entity_type(name: &str) -> bool {
    surface_geometry_or_style_type(name)
        || surface_context_type(name)
        || matches!(
            name,
            "SHAPE_REPRESENTATION_RELATIONSHIP"
                | "APPLICATION_PROTOCOL_DEFINITION"
                | "APPLICATION_CONTEXT"
                | "SHAPE_DEFINITION_REPRESENTATION"
                | "PRODUCT_DEFINITION_SHAPE"
                | "PRODUCT_DEFINITION"
                | "PRODUCT_DEFINITION_FORMATION"
                | "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"
                | "PRODUCT"
                | "PRODUCT_CONTEXT"
                | "PRODUCT_DEFINITION_CONTEXT"
                | "PRODUCT_RELATED_PRODUCT_CATEGORY"
        )
}

struct Builder<'f, 'a, S: EntitySource<'a>> {
    file: &'f S,
    marker: std::marker::PhantomData<&'a ()>,
    config: Config,
    unit_scale: f64,
    positions: Vec<f64>,
    normals: Vec<f32>,
    colors: Vec<f32>,
    indices: Vec<u32>,
    faces: HashSet<u64>,
    solids: HashSet<u64>,
    polygon_tests: usize,
    style_colors: HashMap<u64, [f32; 4]>,
    // A solid reuses each closed-shell edge and its endpoints. Memoize only
    // fully checked results, and reset between solids so a large collection of
    // small parts needs no file-sized geometry cache. Source and units are
    // immutable for this Builder; a hit is exactly the same checked value.
    vertex_cache: HashMap<u64, P3>,
    edge_cache: HashMap<u64, (u64, u64)>,
}
struct FaceGeometry {
    rings: Vec<Vec<P3>>,
    vertices: Vec<P3>,
    indices: Vec<usize>,
}
#[derive(Clone, Copy)]
struct Plane {
    origin: P3,
    normal: P3,
}
#[derive(Hash, PartialEq, Eq, Clone, Copy)]
struct EdgeKey([u64; 3], [u64; 3]);
#[derive(Default)]
struct EdgeUse {
    count: usize,
    balance: i32,
}

impl<'f, 'a, S: EntitySource<'a>> Builder<'f, 'a, S> {
    fn sheet_shell(&mut self, shell: Entity<'_>, closed: bool) -> Result<usize, FastPathError> {
        self.vertex_cache.clear();
        self.edge_cache.clear();
        let p = fields::<2>(shell)?;
        let faces = list(p.get(1), shell.id, "surface shell faces")?;
        if faces.is_empty() {
            return Err(unsupported("empty surface shell"));
        }
        let mut edges: HashMap<EdgeKey, EdgeUse> = HashMap::new();
        for face in faces {
            let face = reference(Some(face), shell.id, "surface shell face")?;
            let geometry = self.face(face, crate::mesh::DEFAULT_COLOR_SRGB)?;
            for ring in geometry.rings {
                for i in 0..ring.len() {
                    let (a, b) = (key(ring[i]), key(ring[(i + 1) % ring.len()]));
                    let (edge, sign) = if a < b {
                        (EdgeKey(a, b), 1)
                    } else {
                        (EdgeKey(b, a), -1)
                    };
                    let usage = edges.entry(edge).or_default();
                    usage.count += 1;
                    usage.balance += sign;
                }
            }
        }
        let mut boundary = 0;
        for edge in edges.values() {
            match (edge.count, edge.balance) {
                (1, -1 | 1) => boundary += 1,
                (2, 0) => {},
                _ => return Err(unsupported("surface shell is not consistently oriented and manifold along shared polygon edges")),
            }
        }
        if closed && boundary != 0 {
            return Err(unsupported(
                "closed surface shell has unpaired polygon edges",
            ));
        }
        Ok(boundary)
    }

    fn solid(&mut self, entity: Entity<'_>) -> Result<(), FastPathError> {
        self.vertex_cache.clear();
        self.edge_cache.clear();
        if !self.solids.insert(entity.id) {
            return Err(unsupported(format!(
                "solid #{} instanced more than once",
                entity.id
            )));
        }
        let args = fields::<2>(entity)?;
        let shell = lookup(self.file, reference(args.get(1), entity.id, "outer shell")?)?;
        let args = named_fields::<2>(shell, "CLOSED_SHELL")?;
        let faces = list(args.get(1), shell.id, "shell faces")?;
        if faces.is_empty() {
            return Err(invalid(format!("empty shell #{}", shell.id)));
        }
        let mut edges: HashMap<EdgeKey, EdgeUse> = HashMap::new();
        let mut volume = 0.0;
        let mut volume_origin = None;
        for face in faces {
            let id = reference(Some(face), shell.id, "shell face")?;
            let inherited = self
                .style_colors
                .get(&entity.id)
                .copied()
                .unwrap_or(crate::mesh::DEFAULT_COLOR_SRGB);
            let geometry = self.face(id, inherited)?;
            let origin = *volume_origin.get_or_insert(geometry.vertices[0]);
            for points in &geometry.rings {
                for i in 0..points.len() {
                    let a = key(points[i]);
                    let b = key(points[(i + 1) % points.len()]);
                    if a == b {
                        return Err(invalid(format!("zero-length edge in face #{id}")));
                    }
                    let (edge, sign) = if a < b {
                        (EdgeKey(a, b), 1)
                    } else {
                        (EdgeKey(b, a), -1)
                    };
                    let usage = edges.entry(edge).or_default();
                    usage.count += 1;
                    usage.balance += sign;
                    if usage.count > 2 {
                        return Err(invalid(format!("nonmanifold shell #{}", shell.id)));
                    }
                }
            }
            for triangle in geometry.indices.chunks_exact(3) {
                let [a, b, c] =
                    std::array::from_fn(|i| sub(geometry.vertices[triangle[i]], origin));
                volume += dot(a, cross(b, c)) / 6.;
            }
        }
        if edges.values().any(|e| e.count != 2 || e.balance != 0) {
            return Err(invalid(format!(
                "shell #{} is not closed and consistently oriented",
                shell.id
            )));
        }
        if !volume.is_finite() || volume <= 0.0 {
            return Err(invalid(format!(
                "solid #{} has nonpositive/nonfinite oriented volume",
                entity.id
            )));
        }
        Ok(())
    }

    fn face(&mut self, id: u64, inherited_color: [f32; 4]) -> Result<FaceGeometry, FastPathError> {
        if !self.faces.insert(id) {
            return Err(unsupported(format!(
                "face #{id} shared between solids or repeated"
            )));
        }
        let face = lookup(self.file, id)?;
        let (bounds, plane) = match face.type_name() {
            Some("ADVANCED_FACE" | "FACE_SURFACE") => {
                let args = fields::<4>(face)?;
                let surface = reference(args.get(2), id, "face surface")?;
                let mut plane = self.plane(surface)?;
                if !boolean(args.get(3), id, "face same_sense")? {
                    plane.normal = mul(plane.normal, -1.);
                }
                (args.get(1), Some(plane))
            }
            Some("FACE") => (fields::<2>(face)?.get(1), None),
            Some(name) => return Err(unsupported(format!("face #{id} {name}"))),
            None => return Err(unsupported(format!("complex face #{id}"))),
        };
        let bounds = list(bounds, id, "face bounds")?;
        if bounds.is_empty() {
            return Err(invalid(format!("face #{id} has no bounds")));
        }
        if bounds.len() > self.config.max_face_vertices / 3 {
            return Err(unsupported(format!(
                "face #{id} exceeds the fast path ring/vertex cap"
            )));
        }
        let mut rings = Vec::with_capacity(bounds.len());
        let mut explicit_outer = None;
        let mut vertex_count = 0usize;
        for value in bounds {
            let bound = lookup(self.file, reference(Some(value), id, "face bound")?)?;
            if !matches!(bound.type_name(), Some("FACE_BOUND" | "FACE_OUTER_BOUND")) {
                return Err(unsupported(format!(
                    "bound #{} has unsupported type",
                    bound.id
                )));
            }
            if bound.type_name() == Some("FACE_OUTER_BOUND") {
                if explicit_outer.is_some() {
                    return Err(invalid(format!(
                        "face #{id} declares multiple outer bounds"
                    )));
                }
                explicit_outer = Some(rings.len());
            }
            let p = fields::<3>(bound)?;
            let loop_id = reference(p.get(1), bound.id, "bound loop")?;
            let mut points = self.polygon(loop_id)?;
            if !boolean(p.get(2), bound.id, "bound orientation")? {
                points.reverse();
            }
            if points.len() < 3 {
                return Err(invalid(format!(
                    "face #{id} bound has fewer than three vertices"
                )));
            }
            vertex_count = vertex_count
                .checked_add(points.len())
                .ok_or_else(|| limit("face vertices"))?;
            if vertex_count > self.config.max_face_vertices {
                return Err(unsupported(format!(
                    "face #{id} exceeds {}-vertex fast path cap",
                    self.config.max_face_vertices
                )));
            }
            rings.push(points);
        }
        let all_points: Vec<_> = rings.iter().flatten().copied().collect();
        let tol = tolerance(&all_points);
        let normal = if let Some(plane) = plane {
            if all_points
                .iter()
                .any(|&p| dot(sub(p, plane.origin), plane.normal).abs() > tol)
            {
                return Err(invalid(format!("face #{id} boundary is off its plane")));
            }
            plane.normal
        } else {
            // The outer ring has the largest area in a valid face, even when
            // all bounds use FACE_BOUND and the outer one is not listed first.
            let outer = explicit_outer.unwrap_or_else(|| {
                rings
                    .iter()
                    .enumerate()
                    .max_by(|(_, a), (_, b)| {
                        length(area_vector(a)).total_cmp(&length(area_vector(b)))
                    })
                    .map(|(i, _)| i)
                    .unwrap_or(0)
            });
            normalize(area_vector(&rings[outer]))
                .ok_or_else(|| invalid(format!("face #{id} has no finite area normal")))?
        };
        let geometry = self.triangulate(id, rings, normal, explicit_outer)?;
        let n = geometry.vertices.len();
        let t = geometry.indices.len() / 3;
        if self.positions.len() / 3 + n > self.config.max_vertices
            || self.positions.len() / 3 + n > u32::MAX as usize
        {
            return Err(limit("output vertices"));
        }
        if self.indices.len() / 3 + t > self.config.max_triangles {
            return Err(limit("output triangles"));
        }
        let base = (self.positions.len() / 3) as u32;
        for point in &geometry.vertices {
            self.positions.extend_from_slice(point);
            self.normals.extend(normal.map(|x| x as f32));
            self.colors
                .extend_from_slice(self.style_colors.get(&id).unwrap_or(&inherited_color));
        }
        self.indices
            .extend(geometry.indices.iter().map(|&i| base + i as u32));
        Ok(geometry)
    }

    fn polygon(&mut self, id: u64) -> Result<Vec<P3>, FastPathError> {
        let entity = lookup(self.file, id)?;
        let args = fields::<2>(entity)?;
        let list = list(args.get(1), id, "loop members")?;
        if list.len() > self.config.max_face_vertices {
            return Err(unsupported(format!(
                "loop #{id} exceeds {}-vertex fast path cap",
                self.config.max_face_vertices
            )));
        }
        match entity.type_name() {
            Some("POLY_LOOP") => list
                .iter()
                .map(|v| self.point(reference(Some(v), id, "polygon point")?))
                .collect(),
            Some("EDGE_LOOP") => {
                let mut points = Vec::with_capacity(list.len());
                let mut first = None;
                let mut last = None;
                for member in list {
                    let edge = lookup(self.file, reference(Some(member), id, "oriented edge")?)?;
                    let args = named_fields::<5>(edge, "ORIENTED_EDGE")?;
                    if !args.get(1).is_some_and(|v| v.is_derived())
                        || !args.get(2).is_some_and(|v| v.is_derived())
                    {
                        return Err(invalid(format!(
                            "oriented edge #{} has explicit endpoints",
                            edge.id
                        )));
                    }
                    let curve_id = reference(args.get(3), edge.id, "edge element")?;
                    let (mut start, mut end) = self.edge(curve_id)?;
                    if !boolean(args.get(4), edge.id, "edge orientation")? {
                        std::mem::swap(&mut start, &mut end);
                    }
                    if last.is_some_and(|last| last != start) {
                        return Err(invalid(format!("disconnected edge loop #{id}")));
                    }
                    if first.is_none() {
                        first = Some(start);
                    }
                    last = Some(end);
                    points.push(self.vertex(start)?);
                }
                if first != last {
                    return Err(invalid(format!("open edge loop #{id}")));
                }
                Ok(points)
            }
            Some(name) => Err(unsupported(format!("loop #{id} {name}"))),
            None => Err(unsupported(format!("complex loop #{id}"))),
        }
    }

    fn edge(&mut self, id: u64) -> Result<(u64, u64), FastPathError> {
        if let Some(&endpoints) = self.edge_cache.get(&id) {
            return Ok(endpoints);
        }
        let edge = lookup(self.file, id)?;
        let args = named_fields::<5>(edge, "EDGE_CURVE")?;
        let start = reference(args.get(1), id, "edge start")?;
        let end = reference(args.get(2), id, "edge end")?;
        let a = self.vertex(start)?;
        let b = self.vertex(end)?;
        let mut curve = lookup(self.file, reference(args.get(3), id, "edge geometry")?)?;
        if curve.type_name() == Some("SURFACE_CURVE") {
            let p = fields::<4>(curve)?;
            curve = lookup(self.file, reference(p.get(1), curve.id, "3D curve")?)?;
        }
        let p = named_fields::<3>(curve, "LINE")?;
        let origin = self.point(reference(p.get(1), curve.id, "line origin")?)?;
        let vector = lookup(self.file, reference(p.get(2), curve.id, "line direction")?)?;
        let p = named_fields::<3>(vector, "VECTOR")?;
        let direction = self.direction(reference(p.get(1), vector.id, "vector orientation")?)?;
        let magnitude = number(p.get(2), vector.id, "vector magnitude")?;
        if magnitude <= 0.0 {
            return Err(invalid(format!("nonpositive vector #{}", vector.id)));
        }
        let tol = tolerance(&[a, b]);
        if length(cross(sub(a, origin), direction)) > tol
            || length(cross(sub(b, origin), direction)) > tol
        {
            return Err(invalid(format!("edge #{id} vertices lie off LINE")));
        }
        let extent = dot(sub(b, a), direction);
        if extent.abs() <= tol {
            return Err(invalid(format!("edge #{id} is degenerate")));
        }
        if (extent > 0.0) != boolean(args.get(4), id, "edge same_sense")? {
            return Err(invalid(format!("edge #{id} contradicts curve direction")));
        }
        self.edge_cache.insert(id, (start, end));
        Ok((start, end))
    }

    fn vertex(&mut self, id: u64) -> Result<P3, FastPathError> {
        if let Some(&point) = self.vertex_cache.get(&id) {
            return Ok(point);
        }
        let e = lookup(self.file, id)?;
        let p = named_fields::<2>(e, "VERTEX_POINT")?;
        let point = self.point(reference(p.get(1), id, "vertex geometry")?)?;
        self.vertex_cache.insert(id, point);
        Ok(point)
    }
    fn point(&self, id: u64) -> Result<P3, FastPathError> {
        let e = lookup(self.file, id)?;
        let p = named_fields::<2>(e, "CARTESIAN_POINT")?;
        let a = list(p.get(1), id, "point coordinates")?
            .array::<3>()
            .ok_or_else(|| unsupported(format!("point #{id} is not 3D")))?;
        let mut result = [0.; 3];
        for (i, v) in a.into_iter().enumerate() {
            result[i] = number(Some(v), id, "coordinate")? * self.unit_scale;
        }
        if result.iter().any(|x| !x.is_finite()) {
            return Err(invalid(format!("scaled point #{id} is nonfinite")));
        }
        Ok(result)
    }
    fn direction(&self, id: u64) -> Result<P3, FastPathError> {
        let e = lookup(self.file, id)?;
        let p = named_fields::<2>(e, "DIRECTION")?;
        let a = list(p.get(1), id, "direction ratios")?
            .array::<3>()
            .ok_or_else(|| unsupported(format!("direction #{id} is not 3D")))?;
        let mut result = [0.; 3];
        for (i, v) in a.into_iter().enumerate() {
            result[i] = number(Some(v), id, "direction ratio")?;
        }
        normalize(result).ok_or_else(|| invalid(format!("zero/nonfinite direction #{id}")))
    }
    fn axis(&self, id: u64) -> Result<Plane, FastPathError> {
        let e = lookup(self.file, id)?;
        let p = named_fields::<4>(e, "AXIS2_PLACEMENT_3D")?;
        let origin = self.point(reference(p.get(1), id, "axis location")?)?;
        let normal = if p.get(2).is_some_and(|v| v.is_omitted()) {
            [0., 0., 1.]
        } else {
            self.direction(reference(p.get(2), id, "axis direction")?)?
        };
        if !p.get(3).is_some_and(|v| v.is_omitted()) {
            let x = self.direction(reference(p.get(3), id, "axis reference direction")?)?;
            if length(cross(normal, x)) < 1e-12 {
                return Err(invalid(format!("parallel placement axes #{id}")));
            }
        }
        Ok(Plane { origin, normal })
    }
    fn plane(&self, id: u64) -> Result<Plane, FastPathError> {
        let e = lookup(self.file, id)?;
        let p = named_fields::<2>(e, "PLANE")?;
        self.axis(reference(p.get(1), id, "plane placement")?)
    }

    fn predicate(&mut self) -> Result<(), FastPathError> {
        self.polygon_tests = self
            .polygon_tests
            .checked_add(1)
            .ok_or_else(|| limit("polygon predicate count"))?;
        if self.polygon_tests > self.config.max_polygon_tests {
            return Err(limit("polygon predicate count"));
        }
        Ok(())
    }

    fn triangulate(
        &mut self,
        id: u64,
        mut rings: Vec<Vec<P3>>,
        normal: P3,
        explicit_outer: Option<usize>,
    ) -> Result<FaceGeometry, FastPathError> {
        let all: Vec<_> = rings.iter().flatten().copied().collect();
        let origin = all[0];
        let tol = tolerance(&all);
        let scale = all
            .iter()
            .map(|&p| length(sub(p, origin)))
            .fold(0.0, f64::max);
        if !scale.is_finite() || scale <= tol {
            return Err(invalid(format!("face #{id} has zero/nonfinite extent")));
        }
        if all.iter().any(|&p| dot(sub(p, origin), normal).abs() > tol) {
            return Err(invalid(format!("face #{id} is not planar")));
        }
        let epsilon = tol * scale;
        let u = normalize(sub(rings[0][1], origin))
            .ok_or_else(|| invalid(format!("face #{id} starts with duplicate points")))?;
        let v = normalize(cross(normal, u))
            .ok_or_else(|| invalid(format!("face #{id} has invalid projection basis")))?;
        let project = |p: P3| [dot(sub(p, origin), u), dot(sub(p, origin), v)];
        let mut projected: Vec<Vec<[f64; 2]>> = rings
            .iter()
            .map(|r| r.iter().map(|&p| project(p)).collect())
            .collect();
        let mut outer = None;
        let mut target_twice_area = 0.;
        for (ring_index, p) in projected.iter().enumerate() {
            let area = area2(p);
            if !area.is_finite() || area.abs() <= epsilon {
                return Err(invalid(format!(
                    "face #{id} has a zero/nonfinite area ring"
                )));
            }
            target_twice_area += area;
            if area > 0.0 {
                if outer.is_some() {
                    return Err(unsupported(format!(
                        "face #{id} has multiple outer rings or incorrectly oriented holes"
                    )));
                }
                outer = Some(ring_index);
            }
            for i in 0..p.len() {
                if length(sub(
                    rings[ring_index][i],
                    rings[ring_index][(i + 1) % p.len()],
                )) <= tol
                {
                    return Err(invalid(format!("face #{id} has a degenerate ring edge")));
                }
                for j in i + 1..p.len() {
                    if j == i + 1 || (i == 0 && j == p.len() - 1) {
                        continue;
                    }
                    self.predicate()?;
                    if segments_intersect(
                        p[i],
                        p[(i + 1) % p.len()],
                        p[j],
                        p[(j + 1) % p.len()],
                        epsilon,
                        tol,
                    ) {
                        return Err(invalid(format!("face #{id} has a self-intersecting ring")));
                    }
                }
                let a = p[(i + p.len() - 1) % p.len()];
                let b = p[i];
                let c = p[(i + 1) % p.len()];
                let turn = orient(a, b, c);
                if turn.abs() <= epsilon {
                    let forward = (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]);
                    if forward <= 0.0 {
                        return Err(invalid(format!("face #{id} has a backtracking ring edge")));
                    }
                    if turn != 0.0 {
                        return Err(unsupported(format!(
                            "face #{id} has numerically ambiguous near-collinear vertices"
                        )));
                    }
                }
            }
        }
        let outer = outer.ok_or_else(|| {
            unsupported(format!(
                "face #{id} outer ring contradicts face orientation"
            ))
        })?;
        if explicit_outer.is_some_and(|declared| declared != outer) {
            return Err(invalid(format!(
                "face #{id} declared outer bound is a hole"
            )));
        }
        if !target_twice_area.is_finite() || target_twice_area <= epsilon {
            return Err(invalid(format!("face #{id} holes consume its area")));
        }
        for a in 0..projected.len() {
            for b in a + 1..projected.len() {
                for i in 0..projected[a].len() {
                    for j in 0..projected[b].len() {
                        self.predicate()?;
                        if segments_intersect(
                            projected[a][i],
                            projected[a][(i + 1) % projected[a].len()],
                            projected[b][j],
                            projected[b][(j + 1) % projected[b].len()],
                            epsilon,
                            tol,
                        ) {
                            return Err(invalid(format!("face #{id} rings overlap or touch")));
                        }
                    }
                }
            }
        }
        for h in 0..projected.len() {
            if h != outer {
                if point_location(projected[h][0], &projected[outer], epsilon, tol)
                    != Location::Inside
                {
                    return Err(invalid(format!("face #{id} hole is outside outer ring")));
                }
                for other in 0..projected.len() {
                    if other != outer
                        && other != h
                        && point_location(projected[h][0], &projected[other], epsilon, tol)
                            != Location::Outside
                    {
                        return Err(invalid(format!("face #{id} has nested/overlapping holes")));
                    }
                }
            }
        }
        rings.swap(0, outer);
        projected.swap(0, outer);
        let vertices: Vec<_> = rings.iter().flatten().copied().collect();
        let points: Vec<_> = projected.iter().flatten().copied().collect();
        let coords: Vec<_> = points.iter().flatten().copied().collect();
        let mut holes = Vec::new();
        let mut start = projected[0].len();
        for ring in projected.iter().skip(1) {
            holes.push(start);
            start += ring.len();
        }
        let convex = projected.len() == 1
            && (0..points.len()).all(|i| {
                orient(
                    points[i],
                    points[(i + 1) % points.len()],
                    points[(i + 2) % points.len()],
                ) > epsilon
            });
        let mut indices = if convex {
            (1..points.len() - 1).flat_map(|i| [0, i, i + 1]).collect()
        } else {
            earcutr::earcut(&coords, &holes, 2)
                .map_err(|e| unsupported(format!("face #{id} triangulation failed: {e:?}")))?
        };
        if indices.is_empty()
            || indices.len() % 3 != 0
            || indices.iter().any(|&i| i >= points.len())
        {
            return Err(invalid(format!(
                "face #{id} triangulator returned invalid indices"
            )));
        }
        if !convex {
            indices = self.preserve_collinear_vertices(id, &points, indices)?;
        }
        let mut triangle_twice_area = 0.;
        for tri in indices.chunks_exact_mut(3) {
            let mut area = orient(points[tri[0]], points[tri[1]], points[tri[2]]);
            if !area.is_finite() || area.abs() <= epsilon {
                return Err(unsupported(format!(
                    "face #{id} triangulation has a degenerate or extremely thin triangle"
                )));
            }
            if area < 0.0 {
                tri.swap(1, 2);
                area = -area;
            }
            triangle_twice_area += area;
            let center = [
                (points[tri[0]][0] + points[tri[1]][0] + points[tri[2]][0]) / 3.,
                (points[tri[0]][1] + points[tri[1]][1] + points[tri[2]][1]) / 3.,
            ];
            if point_location(center, &projected[0], epsilon, tol) != Location::Inside
                || projected
                    .iter()
                    .skip(1)
                    .any(|r| point_location(center, r, epsilon, tol) != Location::Outside)
            {
                return Err(invalid(format!(
                    "face #{id} triangulation leaks outside boundary or into hole"
                )));
            }
        }
        if (triangle_twice_area - target_twice_area).abs()
            > epsilon.max(target_twice_area.abs() * 1e-10)
        {
            return Err(invalid(format!(
                "face #{id} triangle area does not match polygon area"
            )));
        }
        // Earcut can remove collinear vertices while joining aligned holes.
        // Equal area alone does not prove that its triangles retain the original
        // boundary or meet edge-for-edge. Require every original directed ring
        // edge exactly once and every internal edge twice in opposite senses.
        let mut boundary = HashMap::new();
        let mut start = 0;
        for ring in &projected {
            for i in 0..ring.len() {
                let (a, b) = (start + i, start + (i + 1) % ring.len());
                boundary.insert((a.min(b), a.max(b)), if a < b { 1 } else { -1 });
            }
            start += ring.len();
        }
        let mut edges: HashMap<(usize, usize), EdgeUse> = HashMap::new();
        for tri in indices.chunks_exact(3) {
            for i in 0..3 {
                let (a, b) = (tri[i], tri[(i + 1) % 3]);
                let usage = edges.entry((a.min(b), a.max(b))).or_default();
                usage.count += 1;
                usage.balance += if a < b { 1 } else { -1 };
            }
        }
        for (edge, usage) in edges {
            let conforming = if let Some(direction) = boundary.remove(&edge) {
                usage.count == 1 && usage.balance == direction
            } else {
                usage.count == 2 && usage.balance == 0
            };
            if !conforming {
                return Err(unsupported(format!(
                    "face #{id} triangulation is not conforming at every boundary/internal edge"
                )));
            }
        }
        if !boundary.is_empty() {
            return Err(unsupported(format!(
                "face #{id} triangulation omitted an original boundary edge"
            )));
        }
        Ok(FaceGeometry {
            rings,
            vertices,
            indices,
        })
    }

    fn preserve_collinear_vertices(
        &mut self,
        id: u64,
        points: &[[f64; 2]],
        indices: Vec<usize>,
    ) -> Result<Vec<usize>, FastPathError> {
        let mut pending: Vec<[usize; 3]> = indices
            .chunks_exact(3)
            .map(|t| [t[0], t[1], t[2]])
            .collect();
        let mut result = Vec::with_capacity(indices.len());
        while let Some(triangle) = pending.pop() {
            let mut split = None;
            'edges: for i in 0..3 {
                let (a, b, c) = (triangle[i], triangle[(i + 1) % 3], triangle[(i + 2) % 3]);
                // The dominant coordinate orders points along this edge without
                // a division. Only exact collinearity is repaired: ambiguous
                // near-collinearity must pass the final conformity check or
                // use the general backend, never move an input vertex.
                let axis = usize::from(
                    (points[b][1] - points[a][1]).abs() > (points[b][0] - points[a][0]).abs(),
                );
                let low = points[a][axis].min(points[b][axis]);
                let high = points[a][axis].max(points[b][axis]);
                for (k, &point) in points.iter().enumerate() {
                    if triangle.contains(&k) {
                        continue;
                    }
                    self.predicate()?;
                    if point[axis] > low
                        && point[axis] < high
                        && orient(points[a], points[b], point) == 0.0
                    {
                        split = Some(([a, k, c], [k, b, c]));
                        break 'edges;
                    }
                }
            }
            if let Some((a, b)) = split {
                pending.extend([a, b]);
                if pending.len() + result.len() / 3 > self.config.max_triangles {
                    return Err(limit(format!("face #{id} conforming triangle count")));
                }
            } else {
                result.extend(triangle);
            }
        }
        Ok(result)
    }
}

// Untransformed representation relationships do not instantiate geometry. Only
// one connected component with the exact same context is accepted; no inferred
// transformations, mixed units, or duplicate solid instances are allowed.
pub(crate) fn connected_representations<'a>(
    file: &impl EntitySource<'a>,
    roots: &[Entity<'_>],
) -> Result<u64, FastPathError> {
    let root_ids: HashSet<_> = roots.iter().map(|e| e.id).collect();
    let mut graph: HashMap<u64, Vec<u64>> = HashMap::new();
    let mut context = None;
    for &root in roots {
        let p = arity(root, 3)?;
        let id = reference(p.get(2), root.id, "representation context")?;
        if context.is_some_and(|c| c != id) {
            return Err(unsupported("shape representations use different contexts"));
        }
        context = Some(id);
    }
    let may_have_complex_relationship = file
        .complex_type_names()
        .contains(&"SHAPE_REPRESENTATION_RELATIONSHIP");
    for e in file.entities() {
        if e.type_name() == Some("SHAPE_REPRESENTATION_RELATIONSHIP") {
            let p = arity(e, 4)?;
            let a = reference(p.get(2), e.id, "related representation")?;
            let b = reference(p.get(3), e.id, "relating representation")?;
            if !root_ids.contains(&a) || !root_ids.contains(&b) {
                return Err(unsupported(
                    "relationship involves unsupported representation",
                ));
            }
            graph.entry(a).or_default().push(b);
            graph.entry(b).or_default().push(a);
        } else if may_have_complex_relationship
            && e.type_name().is_none()
            && e.components()
                .any(|c| c.name == "SHAPE_REPRESENTATION_RELATIONSHIP")
        {
            return Err(unsupported("complex shape representation relationship"));
        }
    }
    let mut seen = HashSet::new();
    let mut todo = vec![roots[0].id];
    while let Some(id) = todo.pop() {
        if seen.insert(id) {
            if let Some(next) = graph.get(&id) {
                todo.extend(next.iter().copied());
            }
        }
    }
    if seen.len() != roots.len() {
        return Err(unsupported("multiple disconnected shape representations"));
    }
    context.ok_or_else(|| unsupported("no representation context"))
}

fn surface_colors<'a>(file: &impl EntitySource<'a>) -> Result<HashMap<u64, [f32; 4]>, FastPathError> {
    surface_colors_for(file, |name| {
        matches!(
            name,
            "MANIFOLD_SOLID_BREP" | "FACETED_BREP" | "ADVANCED_FACE" | "FACE_SURFACE" | "FACE"
        )
    })
}

/// Decode the supported surface RGBA chain for caller-approved target kinds.
/// The caller must additionally prove that every styled target is consumed.
pub(crate) fn surface_colors_for<'a>(
    file: &impl EntitySource<'a>,
    accepts: impl Fn(&str) -> bool,
) -> Result<HashMap<u64, [f32; 4]>, FastPathError> {
    // Visibility policy is evaluated and reported by the native provider.
    // Histograms include complex components as well as simple entity names.
    let types = file.type_histogram();
    if types.contains_key("INVISIBILITY")
        || types.contains_key("CONTEXT_DEPENDENT_INVISIBILITY")
    {
        return Err(unsupported(
            "visibility metadata requires native presentation diagnostics",
        ));
    }
    let mut colors = HashMap::new();
    for e in file.entities() {
        if e.type_name() != Some("STYLED_ITEM") {
            continue;
        }
        let p = arity(e, 3)?;
        let target = reference(p.get(2), e.id, "styled item target")?;
        let target_entity = lookup(file, target)?;
        if !target_entity.type_name().is_some_and(&accepts) {
            return Err(unsupported(format!(
                "color target #{target} is not a supported face or solid"
            )));
        }
        let styles = list(p.get(1), e.id, "item styles")?;
        if styles.len() != 1 {
            return Err(unsupported("multiple or empty item style assignments"));
        }
        let color = color_node(file, reference(styles.get(0), e.id, "item style")?, 0)?;
        if colors.insert(target, color).is_some() {
            return Err(unsupported(format!(
                "multiple color assignments for #{target}"
            )));
        }
    }
    Ok(colors)
}
fn color_node<'a>(file: &impl EntitySource<'a>, id: u64, depth: usize) -> Result<[f32; 4], FastPathError> {
    const CHAIN: [&str; 7] = [
        "PRESENTATION_STYLE_ASSIGNMENT",
        "SURFACE_STYLE_USAGE",
        "SURFACE_SIDE_STYLE",
        "SURFACE_STYLE_FILL_AREA",
        "FILL_AREA_STYLE",
        "FILL_AREA_STYLE_COLOUR",
        "COLOUR_RGB",
    ];
    let expected = CHAIN
        .get(depth)
        .ok_or_else(|| unsupported("cyclic/deep surface style chain"))?;
    let e = lookup(file, id)?;
    if e.type_name() != Some(*expected) {
        return Err(unsupported(format!(
            "style #{id} expected {expected}, found {:?}",
            e.type_name()
        )));
    }

    let next = match e.type_name() {
        Some("COLOUR_RGB") => {
            let p = arity(e, 4)?;
            let mut rgba = [0., 0., 0., 1.];
            for (i, item) in rgba[..3].iter_mut().enumerate() {
                let x = number(p.get(i + 1), id, "RGB component")?;
                if !(0.0..=1.0).contains(&x) {
                    return Err(invalid(format!("RGB color #{id} outside [0,1]")));
                }
                *item = x as f32;
            }
            return Ok(rgba);
        }
        Some("SURFACE_SIDE_STYLE") => {
            let p = arity(e, 2)?;
            let members = list(p.get(1), id, "surface style members")?;
            let mut fill = None;
            let mut rendering = None;
            for member in members.iter() {
                let member = reference(Some(member), id, "surface style member")?;
                match lookup(file, member)?.type_name() {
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
            let mut color = color_node(
                file,
                fill.ok_or_else(|| unsupported("surface fill style absent"))?,
                depth + 1,
            )?;
            if let Some(rendering) = rendering {
                let p = arity(lookup(file, rendering)?, 3)?;
                if p.get(0).and_then(|v| v.as_enum()) != Some("NORMAL_SHADING") {
                    return Err(unsupported(
                        "surface rendering method other than normal shading",
                    ));
                }
                let rendered =
                    color_node(file, reference(p.get(1), rendering, "rendering color")?, 6)?;
                if color != rendered {
                    return Err(unsupported("fill and rendering colors disagree"));
                }
                let properties = list(p.get(2), rendering, "rendering properties")?;
                if properties.len() != 1 {
                    return Err(unsupported(
                        "rendering properties require exactly one transparency value",
                    ));
                }
                let transparency =
                    reference(properties.get(0), rendering, "transparency property")?;
                let entity = lookup(file, transparency)?;
                if entity.type_name() != Some("SURFACE_STYLE_TRANSPARENT") {
                    return Err(unsupported(
                        "surface rendering property other than transparency",
                    ));
                }
                let transparent = number(arity(entity, 1)?.get(0), transparency, "transparency")?;
                if !(0.0..=1.0).contains(&transparent) {
                    return Err(invalid("surface transparency is outside [0,1]"));
                }
                color[3] = (1.0 - transparent) as f32;
            }
            return Ok(color);
        }
        Some("PRESENTATION_STYLE_ASSIGNMENT" | "FILL_AREA_STYLE") => {
            let n = if e.type_name() == Some("PRESENTATION_STYLE_ASSIGNMENT") {
                1
            } else {
                2
            };
            let p = arity(e, n)?;
            let a = list(p.get(n - 1), id, "style members")?;
            if a.len() != 1 {
                return Err(unsupported(format!(
                    "style #{id} has ambiguous/multiple members"
                )));
            }
            reference(a.get(0), id, "style member")?
        }
        Some("SURFACE_STYLE_USAGE") => {
            let p = arity(e, 2)?;
            if p.get(0).and_then(|v| v.as_enum()) != Some("BOTH") {
                return Err(unsupported("surface style applies to only one side"));
            }
            reference(p.get(1), id, "surface side style")?
        }
        Some("SURFACE_STYLE_FILL_AREA") => reference(arity(e, 1)?.get(0), id, "fill area")?,
        Some("FILL_AREA_STYLE_COLOUR") => reference(arity(e, 2)?.get(1), id, "fill color")?,
        Some(name) => return Err(unsupported(format!("surface style #{id} {name}"))),
        None => return Err(unsupported(format!("complex surface style #{id}"))),
    };
    color_node(file, next, depth + 1)
}

pub(crate) fn length_scale<'a>(file: &impl EntitySource<'a>, id: u64) -> Result<f64, FastPathError> {
    let context = lookup(file, id)?;
    let mut dimension = None;
    let mut units = None;
    let mut component_names = HashSet::new();
    for c in context.components() {
        let expected = match c.name {
            "GEOMETRIC_REPRESENTATION_CONTEXT"
            | "GLOBAL_UNIT_ASSIGNED_CONTEXT"
            | "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT" => 1,
            "REPRESENTATION_CONTEXT" => 2,
            _ => {
                return Err(unsupported(format!(
                    "unsupported representation context component {}",
                    c.name
                )))
            }
        };
        if c.parameters.len() != expected {
            return Err(invalid(format!("context #{id} component {} arity", c.name)));
        }
        if !component_names.insert(c.name) {
            return Err(invalid(format!("duplicate context component in #{id}")));
        }
        match c.name {
            "GEOMETRIC_REPRESENTATION_CONTEXT" => {
                dimension = c.parameters.get(0).and_then(|v| v.as_i64());
            }
            "GLOBAL_UNIT_ASSIGNED_CONTEXT" => {
                if units.is_some() {
                    return Err(invalid("duplicate unit assignment"));
                }
                units = Some(list(c.parameters.get(0), id, "context units")?);
            }
            _ => {}
        }
    }
    if dimension != Some(3) {
        return Err(unsupported(format!("context #{id} does not declare 3D")));
    }
    let units =
        units.ok_or_else(|| unsupported(format!("context #{id} has no unit assignment")))?;
    let mut scale = None;
    for value in units {
        let unit = lookup(file, reference(Some(value), id, "context unit")?)?;
        if !unit.components().any(|c| c.name == "LENGTH_UNIT") {
            continue;
        }
        if scale.is_some() {
            return Err(unsupported(
                "multiple length units in representation context",
            ));
        }
        scale = Some(length_unit_scale(file, unit.id, &mut Vec::new())?);
    }
    scale.ok_or_else(|| unsupported("representation context has no explicit length unit"))
}

fn length_unit_scale<'a>(
    file: &impl EntitySource<'a>,
    id: u64,
    stack: &mut Vec<u64>,
) -> Result<f64, FastPathError> {
    if stack.len() >= 16 || stack.contains(&id) {
        return Err(invalid(format!("cyclic/deep length unit #{id}")));
    }
    stack.push(id);
    let unit = lookup(file, id)?;
    let mut components = HashSet::new();
    for c in unit.components() {
        let expected = match c.name {
            "LENGTH_UNIT" => 0,
            "NAMED_UNIT" => 1,
            "SI_UNIT" | "CONVERSION_BASED_UNIT" => 2,
            "CONVERSION_BASED_UNIT_WITH_OFFSET" => {
                return Err(unsupported("offset-based length units"))
            }
            _ => {
                return Err(unsupported(format!(
                    "unsupported length unit component {}",
                    c.name
                )))
            }
        };
        if c.parameters.len() != expected {
            return Err(invalid(format!("unit #{id} component {} arity", c.name)));
        }
        if !components.insert(c.name) {
            return Err(invalid(format!("duplicate unit component in #{id}")));
        }
    }
    if !components.contains("LENGTH_UNIT") {
        return Err(invalid(format!("unit #{id} is not length")));
    }
    if components.contains("CONVERSION_BASED_UNIT_WITH_OFFSET") {
        return Err(unsupported("offset-based length units"));
    }
    if let Some(named_unit) = unit.components().find(|c| c.name == "NAMED_UNIT") {
        if let Some(value) = named_unit.parameters.get(0) {
            if !value.is_derived() {
                let dims = lookup(file, reference(Some(value), id, "unit dimensions")?)?;
                let p = named(dims, "DIMENSIONAL_EXPONENTS", 7)?;
                for (i, v) in p.iter().enumerate() {
                    if number(Some(v), dims.id, "dimension exponent")?
                        != if i == 0 { 1. } else { 0. }
                    {
                        return Err(invalid(format!("unit #{id} has non-length dimensions")));
                    }
                }
            }
        }
    }
    let scale = if let Some(si) = unit.components().find(|c| c.name == "SI_UNIT") {
        if components.contains("CONVERSION_BASED_UNIT") {
            return Err(invalid("length unit mixes SI and conversion definitions"));
        }
        if si.parameters.len() != 2
            || si.parameters.get(1).and_then(|v| v.as_enum()) != Some("METRE")
        {
            return Err(unsupported("length SI unit is not METRE"));
        }
        let prefix = si
            .parameters
            .get(0)
            .ok_or_else(|| invalid("missing SI prefix"))?;
        if prefix.is_omitted() {
            1000.
        } else {
            match prefix.as_enum() {
                Some("EXA") => 1e21,
                Some("PETA") => 1e18,
                Some("TERA") => 1e15,
                Some("GIGA") => 1e12,
                Some("MEGA") => 1e9,
                Some("KILO") => 1e6,
                Some("HECTO") => 1e5,
                Some("DECA") => 1e4,
                Some("DECI") => 1e2,
                Some("CENTI") => 1e1,
                Some("MILLI") => 1.,
                Some("MICRO") => 1e-3,
                Some("NANO") => 1e-6,
                Some("PICO") => 1e-9,
                Some("FEMTO") => 1e-12,
                Some("ATTO") => 1e-15,
                _ => return Err(unsupported("unknown SI length prefix")),
            }
        }
    } else if let Some(conversion) = unit
        .components()
        .find(|c| c.name == "CONVERSION_BASED_UNIT")
    {
        if conversion.parameters.len() != 2 {
            return Err(invalid("conversion unit arity"));
        }
        let measure = lookup(
            file,
            reference(conversion.parameters.get(1), id, "unit conversion factor")?,
        )?;
        let p = if matches!(
            measure.type_name(),
            Some("LENGTH_MEASURE_WITH_UNIT" | "MEASURE_WITH_UNIT")
        ) {
            arity(measure, 2)?
        } else {
            let c = measure
                .components()
                .find(|c| c.name == "MEASURE_WITH_UNIT")
                .ok_or_else(|| unsupported("unsupported unit conversion measure"))?;
            if c.parameters.len() != 2 {
                return Err(invalid("conversion measure arity"));
            }
            c.parameters
        };
        let value = p
            .get(0)
            .ok_or_else(|| invalid("missing conversion factor value"))?;
        let factor = if let Some(value) = value.as_typed() {
            if !matches!(value.name, "LENGTH_MEASURE" | "POSITIVE_LENGTH_MEASURE")
                || value.parameters.len() != 1
            {
                return Err(unsupported("unit conversion factor is not length"));
            }
            number(value.parameters.get(0), measure.id, "conversion value")?
        } else {
            number(Some(value), measure.id, "conversion value")?
        };
        if factor <= 0.0 {
            return Err(invalid("nonpositive length conversion factor"));
        }
        let base = reference(p.get(1), measure.id, "conversion unit")?;
        factor * length_unit_scale(file, base, stack)?
    } else {
        return Err(unsupported(format!(
            "length unit #{id} is neither SI nor conversion-based"
        )));
    };
    stack.pop();
    if !scale.is_finite() || scale <= 0.0 {
        return Err(invalid("length scale is nonfinite or nonpositive"));
    }
    Ok(scale)
}

fn lookup<'a>(file: &impl EntitySource<'a>, id: u64) -> Result<Entity<'a>, FastPathError> {
    file.entity(id)
        .ok_or_else(|| invalid(format!("missing instance #{id}")))
}
// Geometry records have small, schema-fixed arities. Retain the existing
// optional-value access convention while splitting their fields only once.
struct Parameters<'a, const N: usize>([Value<'a>; N]);
impl<'a, const N: usize> Parameters<'a, N> {
    fn get(&self, index: usize) -> Option<Value<'a>> {
        self.0.get(index).copied()
    }
}
fn fields<const N: usize>(e: Entity<'_>) -> Result<Parameters<'_, N>, FastPathError> {
    let p = e
        .parameters()
        .ok_or_else(|| unsupported(format!("complex instance #{}", e.id)))?;
    p.array().map(Parameters).ok_or_else(|| {
        invalid(format!(
            "instance #{} has {} parameters; expected {N}",
            e.id,
            p.len()
        ))
    })
}
fn named_fields<'a, const N: usize>(
    e: Entity<'a>,
    name: &str,
) -> Result<Parameters<'a, N>, FastPathError> {
    if e.type_name() != Some(name) {
        return Err(unsupported(format!(
            "instance #{} is {:?}; expected {name}",
            e.id,
            e.type_name()
        )));
    }
    fields(e)
}
fn arity(e: Entity<'_>, n: usize) -> Result<Aggregate<'_>, FastPathError> {
    let p = e
        .parameters()
        .ok_or_else(|| unsupported(format!("complex instance #{}", e.id)))?;
    if p.len() != n {
        return Err(invalid(format!(
            "instance #{} has {} parameters; expected {n}",
            e.id,
            p.len()
        )));
    }
    Ok(p)
}
fn named<'a>(e: Entity<'a>, name: &str, n: usize) -> Result<Aggregate<'a>, FastPathError> {
    if e.type_name() != Some(name) {
        return Err(unsupported(format!(
            "instance #{} is {:?}; expected {name}",
            e.id,
            e.type_name()
        )));
    }
    arity(e, n)
}
fn reference(v: Option<Value<'_>>, id: u64, field: &str) -> Result<u64, FastPathError> {
    v.and_then(|v| v.as_reference())
        .ok_or_else(|| invalid(format!("#{id} {field} is not a reference")))
}
fn list<'a>(v: Option<Value<'a>>, id: u64, field: &str) -> Result<Aggregate<'a>, FastPathError> {
    v.and_then(|v| v.as_aggregate())
        .ok_or_else(|| invalid(format!("#{id} {field} is not an aggregate")))
}
fn number(v: Option<Value<'_>>, id: u64, field: &str) -> Result<f64, FastPathError> {
    v.and_then(|v| v.as_f64())
        .ok_or_else(|| invalid(format!("#{id} {field} is not a finite number")))
}
fn boolean(v: Option<Value<'_>>, id: u64, field: &str) -> Result<bool, FastPathError> {
    v.and_then(|v| v.as_bool())
        .ok_or_else(|| invalid(format!("#{id} {field} is not a boolean")))
}
fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn mul(a: P3, s: f64) -> P3 {
    a.map(|x| x * s)
}
fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn length(a: P3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn normalize(a: P3) -> Option<P3> {
    let scale = a.iter().map(|x| x.abs()).fold(0.0, f64::max);
    if !scale.is_finite() || scale == 0.0 {
        return None;
    }
    let b = a.map(|x| x / scale);
    let n = length(b);
    Some(b.map(|x| x / n))
}

fn tolerance(points: &[P3]) -> f64 {
    let a = points[0];
    let scale = points
        .iter()
        .map(|&p| length(sub(p, a)))
        .fold(0.0, f64::max);
    1e-7f64.max(scale * 1e-10)
}
fn key(p: P3) -> [u64; 3] {
    p.map(|x| if x == 0. { 0 } else { x.to_bits() })
}
fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn area_vector(points: &[P3]) -> P3 {
    let o = points[0];
    let mut result = [0.; 3];
    for i in 0..points.len() {
        let c = cross(sub(points[i], o), sub(points[(i + 1) % points.len()], o));
        for j in 0..3 {
            result[j] += c[j];
        }
    }
    result
}
fn area2(p: &[[f64; 2]]) -> f64 {
    (0..p.len())
        .map(|i| p[i][0] * p[(i + 1) % p.len()][1] - p[(i + 1) % p.len()][0] * p[i][1])
        .sum()
}
fn within(a: [f64; 2], b: [f64; 2], p: [f64; 2], tol: f64) -> bool {
    (0..2).all(|i| p[i] >= a[i].min(b[i]) - tol && p[i] <= a[i].max(b[i]) + tol)
}
fn segments_intersect(
    a: [f64; 2],
    b: [f64; 2],
    c: [f64; 2],
    d: [f64; 2],
    eps: f64,
    tol: f64,
) -> bool {
    if (0..2)
        .any(|i| a[i].max(b[i]) + tol < c[i].min(d[i]) || c[i].max(d[i]) + tol < a[i].min(b[i]))
    {
        return false;
    }
    let x = orient(a, b, c);
    let y = orient(a, b, d);
    let z = orient(c, d, a);
    let w = orient(c, d, b);
    if [x, y, z, w].iter().any(|v| !v.is_finite()) {
        return true;
    }
    if (x.abs() <= eps && within(a, b, c, tol))
        || (y.abs() <= eps && within(a, b, d, tol))
        || (z.abs() <= eps && within(c, d, a, tol))
        || (w.abs() <= eps && within(c, d, b, tol))
    {
        return true;
    }
    (x > eps && y < -eps || x < -eps && y > eps) && (z > eps && w < -eps || z < -eps && w > eps)
}
#[derive(PartialEq, Eq)]
enum Location {
    Inside,
    Outside,
    Boundary,
}
fn point_location(p: [f64; 2], ring: &[[f64; 2]], eps: f64, tol: f64) -> Location {
    let mut inside = false;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        if orient(a, b, p).abs() <= eps && within(a, b, p, tol) {
            return Location::Boundary;
        }
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
        {
            inside = !inside;
        }
    }
    if inside {
        Location::Inside
    } else {
        Location::Outside
    }
}

#[cfg(test)]
#[path = "../tests/support/presentation_visibility_valid.rs"]
mod presentation_visibility_valid;

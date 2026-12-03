//! Import a complete, narrowly supported authored STEP triangulation.
//! No requested tessellation tolerance is applied or claimed by this module.
#![forbid(unsafe_code)]

use crate::fast_planar::{length_scale, surface_colors_for, FastPathError};
use crate::mesh::{Mesh, DEFAULT_COLOR_SRGB};
use crate::part21::{Aggregate, StepFile, Value};
use crate::revolution::{context_type, metadata_type, Reader};
use serde::Serialize;
use std::collections::{hash_map::Entry, HashMap, HashSet};

#[derive(Clone, Copy, Debug)]
pub struct StoredMeshLimits {
    /// Also bounds unique source coordinate records and local point/normal pairs.
    pub max_vertices: usize,
    pub max_triangles: usize,
}
impl Default for StoredMeshLimits {
    fn default() -> Self {
        Self {
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
        }
    }
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
pub struct StoredCoverage {
    pub authored_triangle_items_total: usize,
    pub authored_triangle_items_imported: usize,
    pub authored_triangles_total: usize,
    pub authored_triangles_imported: usize,
    pub authored_solids: usize,
    pub authored_shells: usize,
    pub authored_surface_sets: usize,
    pub coordinate_lists: usize,
    pub coordinate_points: usize,
    pub point_normal_pairs: usize,
    pub representation_aliases: usize,
    pub surface_style_assignments: usize,
}

#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct StoredQuality {
    pub geometry_source: &'static str,
    pub tessellation_settings_applied: bool,
    pub achieved_linear_deflection_mm: Option<f64>,
    pub achieved_angular_deflection_radians: Option<f64>,
    pub source_accuracy_independently_verified: bool,
    pub items_with_authored_normals: usize,
    pub items_with_generated_flat_normals: usize,
}

#[derive(Debug)]
pub struct StoredMesh {
    pub mesh: Mesh,
    pub coverage: StoredCoverage,
    pub quality: StoredQuality,
    pub unit_scale_to_mm: f64,
    pub diagnostics: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StoredMeshError {
    Unsupported(String),
    Invalid(String),
    Limit(String),
}
impl std::fmt::Display for StoredMeshError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (kind, text) = match self {
            Self::Unsupported(s) => ("unsupported", s),
            Self::Invalid(s) => ("invalid", s),
            Self::Limit(s) => ("limit", s),
        };
        write!(f, "stored mesh {kind}: {text}")
    }
}
impl std::error::Error for StoredMeshError {}
impl From<FastPathError> for StoredMeshError {
    fn from(value: FastPathError) -> Self {
        match value {
            FastPathError::Unsupported(s) => Self::Unsupported(s),
            FastPathError::Invalid(s) => Self::Invalid(s),
            FastPathError::Limit(s) => Self::Limit(s),
        }
    }
}
fn unsupported(s: impl Into<String>) -> StoredMeshError {
    StoredMeshError::Unsupported(s.into())
}
fn invalid(s: impl Into<String>) -> StoredMeshError {
    StoredMeshError::Invalid(s.into())
}
fn limit(s: impl Into<String>) -> StoredMeshError {
    StoredMeshError::Limit(s.into())
}

fn representation(name: &str) -> bool {
    matches!(
        name,
        "SHAPE_REPRESENTATION"
            | "ADVANCED_BREP_SHAPE_REPRESENTATION"
            | "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
            | "TESSELLATED_SHAPE_REPRESENTATION"
    )
}
fn object(name: &str) -> bool {
    matches!(
        name,
        "TESSELLATED_SOLID" | "TESSELLATED_SHELL" | "TRIANGULATED_SURFACE_SET"
    )
}
fn geometry(name: &str) -> bool {
    representation(name)
        || object(name)
        || matches!(
            name,
            "TRIANGULATED_FACE"
                | "COORDINATES_LIST"
                | "AXIS2_PLACEMENT_3D"
                | "CARTESIAN_POINT"
                | "DIRECTION"
        )
}

fn presentation(name: &str) -> bool {
    matches!(
        name,
        "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION"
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
    )
}

/// Preserve all authored triangles of one direct stored-mesh object. A second
/// representation may alias exactly that object under an equivalent context.
/// Other complete, legitimate STEP representations return Unsupported.
pub fn try_mesh(
    file: &StepFile<'_>,
    limits: StoredMeshLimits,
) -> Result<StoredMesh, StoredMeshError> {
    let histogram = file.type_histogram();
    if histogram.get("TRIANGULATED_FACE").copied().unwrap_or(0)
        + histogram
            .get("TRIANGULATED_SURFACE_SET")
            .copied()
            .unwrap_or(0)
        == 0
    {
        return Err(unsupported("no plain authored triangle items"));
    }
    if limits.max_vertices == 0 || limits.max_triangles == 0 {
        return Err(limit("nonzero vertex and triangle caps are required"));
    }
    for entity in file.entities() {
        for c in entity.components() {
            if !(geometry(c.name)
                || presentation(c.name)
                || context_type(c.name)
                || metadata_type(c.name))
            {
                return Err(unsupported(format!("entity type {}", c.name)));
            }
            if entity.is_complex() && !context_type(c.name) {
                return Err(unsupported("complex geometric or product item"));
            }
        }
    }
    file.validate_references()
        .map_err(|e| invalid(e.to_string()))?;
    let style_colors =
        surface_colors_for(file, |name| object(name) || name == "TRIANGULATED_FACE")?;
    // Presentation roots may reference supported styled items only. No additional
    // geometry, mapped occurrence or coordinate presentation is accepted here.
    for entity in file.entities().filter(|e| {
        e.type_name() == Some("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION")
    }) {
        let p = entity
            .parameters()
            .ok_or_else(|| unsupported("complex presentation root"))?;
        if p.len() != 3 {
            return Err(invalid("presentation root arity"));
        }
        let context = reference(p.get(2))?;
        length_scale(file, context)?;
        for value in list(p.get(1))? {
            let item = reference(Some(value))?;
            if file.entity(item).and_then(|e| e.type_name()) != Some("STYLED_ITEM") {
                return Err(unsupported("presentation root contains non-style items"));
            }
        }
    }
    let definitions: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("SHAPE_DEFINITION_REPRESENTATION"))
        .collect();
    if definitions.len() != 1
        || histogram.get("PRODUCT").copied() != Some(1)
        || histogram.get("PRODUCT_DEFINITION").copied() != Some(1)
    {
        return Err(unsupported(
            "requires one direct product and shape definition",
        ));
    }
    let definition = definitions[0]
        .parameters()
        .ok_or_else(|| unsupported("complex shape definition"))?;
    if definition.len() != 2 {
        return Err(invalid("shape definition arity"));
    }
    let primary = reference(definition.get(1))?;
    let roots: Vec<_> = file
        .entities()
        .filter(|e| e.type_name().is_some_and(representation))
        .collect();
    if roots.is_empty() || roots.len() > 2 || !roots.iter().any(|r| r.id == primary) {
        return Err(unsupported(
            "requires a direct representation with at most one mesh alias",
        ));
    }
    let mut reader = Reader {
        file,
        marker: std::marker::PhantomData,
        consumed: HashSet::new(),
        scale: 1.,
        frame_error: 0.,
    };
    let mut root_object = None;
    let mut scale = None;
    for root in &roots {
        let name = root
            .type_name()
            .ok_or_else(|| unsupported("complex representation"))?;
        if root.id != primary && name != "TESSELLATED_SHAPE_REPRESENTATION" {
            return Err(unsupported(
                "additional representation is not a tessellated alias",
            ));
        }
        let p = reader.named(root.id, name, 3)?;
        let context_scale = length_scale(file, reference(p.get(2))?)?;
        if scale.is_some_and(|s| s != context_scale) {
            return Err(unsupported("alias coordinate units differ"));
        }
        scale = Some(context_scale);
        reader.scale = context_scale;
        let mut item = None;
        let mut frame = None;
        for v in list(p.get(1))? {
            let id = reference(Some(v))?;
            match file.entity(id).and_then(|e| e.type_name()) {
                Some(name) if object(name) && item.is_none() => item = Some(id),
                Some("AXIS2_PLACEMENT_3D") if frame.is_none() => frame = Some(id),
                _ => return Err(unsupported("additional representation item")),
            }
        }
        if let Some(id) = frame {
            let f = reader.frame(id)?;
            if f.origin != [0.; 3] || f.x != [1., 0., 0.] || f.z != [0., 0., 1.] {
                return Err(unsupported("nonidentity representation frame"));
            }
        }
        let id = item.ok_or_else(|| unsupported("representation has no stored object"))?;
        if root_object.is_some_and(|other| id != other) {
            return Err(unsupported("representations reference different objects"));
        }
        root_object = Some(id);
    }
    let scale = scale.ok_or_else(|| unsupported("no coordinate context"))?;
    let id = root_object.ok_or_else(|| unsupported("no stored object"))?;
    let kind = file
        .entity(id)
        .and_then(|e| e.type_name())
        .ok_or_else(|| unsupported("unknown object"))?;
    let mut items = Vec::new();
    if kind == "TRIANGULATED_SURFACE_SET" {
        items.push(id);
    } else {
        let p = reader.named(id, kind, 3)?;
        if !p.get(2).is_some_and(|v| v.is_omitted()) {
            return Err(unsupported("stored object also links to exact geometry"));
        }
        let mut seen = HashSet::new();
        for v in list(p.get(1))? {
            let child = reference(Some(v))?;
            if !seen.insert(child)
                || file.entity(child).and_then(|e| e.type_name()) != Some("TRIANGULATED_FACE")
            {
                return Err(unsupported(
                    "container requires unique plain triangulated faces",
                ));
            }
            items.push(child);
        }
    }
    if items.is_empty() {
        return Err(unsupported("empty stored object"));
    }
    let mut coverage = StoredCoverage {
        authored_triangle_items_total: items.len(),
        authored_triangle_items_imported: 0,
        authored_triangles_total: 0,
        authored_triangles_imported: 0,
        authored_solids: usize::from(kind == "TESSELLATED_SOLID"),
        authored_shells: usize::from(kind == "TESSELLATED_SHELL"),
        authored_surface_sets: usize::from(kind == "TRIANGULATED_SURFACE_SET"),
        coordinate_lists: 0,
        coordinate_points: 0,
        point_normal_pairs: 0,
        representation_aliases: roots.len() - 1,
        surface_style_assignments: style_colors.len(),
    };
    let mut quality = StoredQuality {
        geometry_source: "authored_tessellation",
        tessellation_settings_applied: false,
        achieved_linear_deflection_mm: None,
        achieved_angular_deflection_radians: None,
        source_accuracy_independently_verified: false,
        items_with_authored_normals: 0,
        items_with_generated_flat_normals: 0,
    };
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut colors = Vec::new();
    let mut indices = Vec::new();
    let mut coordinate_cache = HashMap::new();
    let inherited_color = style_colors.get(&id).copied().unwrap_or(DEFAULT_COLOR_SRGB);
    for id in items {
        let color = style_colors.get(&id).copied().unwrap_or(inherited_color);
        let surface_set = kind == "TRIANGULATED_SURFACE_SET";
        let p = reader.named(
            id,
            if surface_set {
                "TRIANGULATED_SURFACE_SET"
            } else {
                "TRIANGULATED_FACE"
            },
            if surface_set { 6 } else { 7 },
        )?;
        if !surface_set && !p.get(4).is_some_and(|v| v.is_omitted()) {
            return Err(unsupported("stored face also links to exact geometry"));
        }
        let coord_id = reference(p.get(1))?;
        // Coordinate lists can be shared by many faces. Decode each immutable
        // array once, including its aggregate arity scan, avoiding a
        // face-count × shared-point-count scan. The first visit marks it used.
        let points = match coordinate_cache.entry(coord_id) {
            Entry::Occupied(entry) => entry.into_mut(),
            Entry::Vacant(entry) => {
                let cp = reader.named(coord_id, "COORDINATES_LIST", 3)?;
                let point_count = positive_count(cp.get(1))?;
                let coords = list(cp.get(2))?;
                if point_count != coords.len() {
                    return Err(invalid("coordinate count differs from list"));
                }
                coverage.coordinate_points = capped_add(
                    coverage.coordinate_points,
                    point_count,
                    limits.max_vertices,
                    "source coordinate count",
                )?;
                coverage.coordinate_lists += 1;
                let mut points = Vec::with_capacity(point_count);
                for value in coords {
                    points.push(triple(Some(value), scale)?);
                }
                entry.insert(points)
            }
        };
        let point_count = points.len();
        let pnmax = positive_count(p.get(2))?;
        coverage.point_normal_pairs = capped_add(
            coverage.point_normal_pairs,
            pnmax,
            limits.max_vertices,
            "point/normal pair count",
        )?;
        let source_normals = list(p.get(3))?;
        let normal_count = source_normals.len();
        if normal_count == 0 {
            return Err(unsupported(
                "authored normals are absent; display-normal generation is not yet supported",
            ));
        }
        if normal_count != 1 && normal_count != pnmax {
            return Err(invalid("normals must be uniform or one per local vertex"));
        }
        let mut local_normals = Vec::with_capacity(normal_count);
        for v in source_normals {
            local_normals.push(
                normalize(triple(Some(v), 1.)?)
                    .ok_or_else(|| unsupported("authored normal is not a direction"))?,
            );
        }
        let map = list(p.get(if surface_set { 4 } else { 5 }))?;
        let map_count = map.len();
        if map_count != 0 && map_count != pnmax || map_count == 0 && pnmax != point_count {
            return Err(invalid("pnindex and pnmax counts differ"));
        }
        let mapping: Vec<usize> = if map_count == 0 {
            (0..pnmax).collect()
        } else {
            map.iter()
                .map(|v| index(Some(v), point_count))
                .collect::<Result<_, _>>()?
        };
        let triangles = list(p.get(if surface_set { 5 } else { 6 }))?;
        let triangle_count = triangles.len();
        if triangle_count == 0 {
            return Err(unsupported("empty triangle item"));
        }
        coverage.authored_triangles_total = capped_add(
            coverage.authored_triangles_total,
            triangle_count,
            limits.max_triangles.min(u32::MAX as usize),
            "triangle count",
        )?;
        let output_count = pnmax;
        capped_add(
            positions.len() / 3,
            output_count,
            limits
                .max_vertices
                .min(u32::MAX as usize)
                .min(usize::MAX / 4),
            "output vertices",
        )?;
        let base = positions.len() / 3;
        for (local, &point) in mapping.iter().enumerate() {
            positions.extend(points[point]);
            normals
                .extend(local_normals[if normal_count == 1 { 0 } else { local }].map(|v| v as f32));
            colors.extend(color);
        }
        quality.items_with_authored_normals += 1;
        for value in triangles {
            let values = list(Some(value))?;
            if values.len() != 3 {
                return Err(invalid("triangle must contain three indices"));
            }
            let mut t = [0; 3];
            for (i, v) in values.iter().enumerate() {
                t[i] = index(Some(v), pnmax)?;
            }
            indices.extend(t.map(|i| (base + i) as u32));
        }
        coverage.authored_triangle_items_imported += 1;
        coverage.authored_triangles_imported += triangle_count;
    }
    // Includes containers, loose coordinate records, unused faces and placements.
    // A successful import can never omit another source geometric item.
    for entity in file.entities() {
        if entity.type_name().is_some_and(geometry) && !reader.consumed.contains(&entity.id) {
            return Err(unsupported(format!(
                "unrepresented source geometric item #{}",
                entity.id
            )));
        }
    }
    if style_colors.keys().any(|id| !reader.consumed.contains(id)) {
        return Err(unsupported(
            "color assignment targets unrepresented source geometry",
        ));
    }
    let mesh = Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| invalid(e.to_string()))?;
    let diagnostics = vec!["Authored STEP triangles imported without retessellation; requested linear/angular settings are not applied and achieved source deflection is unknown.".into(),
        "Source solid/shell labels are retained as provenance; importing triangles does not establish exact B-rep properties or solid validity.".into(),
        format!("{} explicit RGBA surface style assignments transferred; face styles override the direct container style.", style_colors.len())];
    Ok(StoredMesh {
        mesh,
        coverage,
        quality,
        unit_scale_to_mm: scale,
        diagnostics,
    })
}

fn reference(v: Option<Value<'_>>) -> Result<u64, StoredMeshError> {
    v.and_then(|v| v.as_reference())
        .ok_or_else(|| invalid("expected reference"))
}
fn list(v: Option<Value<'_>>) -> Result<Aggregate<'_>, StoredMeshError> {
    v.and_then(|v| v.as_aggregate())
        .ok_or_else(|| invalid("expected list"))
}
fn positive_count(v: Option<Value<'_>>) -> Result<usize, StoredMeshError> {
    let n = v
        .and_then(|v| v.as_i64())
        .and_then(|v| usize::try_from(v).ok())
        .ok_or_else(|| invalid("expected positive integer"))?;
    if n == 0 {
        return Err(invalid("expected positive integer"));
    }
    Ok(n)
}
fn index(v: Option<Value<'_>>, count: usize) -> Result<usize, StoredMeshError> {
    let i = positive_count(v)?;
    if i > count {
        return Err(invalid(
            "triangle or coordinate index exceeds declared count",
        ));
    }
    Ok(i - 1)
}
fn capped_add(a: usize, b: usize, cap: usize, what: &str) -> Result<usize, StoredMeshError> {
    a.checked_add(b)
        .filter(|&n| n <= cap)
        .ok_or_else(|| limit(what))
}
fn triple(v: Option<Value<'_>>, scale: f64) -> Result<[f64; 3], StoredMeshError> {
    let p = list(v)?;
    if p.len() != 3 {
        return Err(invalid("expected XYZ triple"));
    }
    let mut out = [0.; 3];
    for (i, v) in p.iter().enumerate() {
        out[i] = v
            .as_f64()
            .ok_or_else(|| invalid("expected finite coordinate"))?
            * scale;
        if !out[i].is_finite() {
            return Err(invalid("coordinate conversion is nonfinite"));
        }
    }
    Ok(out)
}
fn normalize(v: [f64; 3]) -> Option<[f64; 3]> {
    let scale = v.iter().map(|v| v.abs()).fold(0., f64::max);
    if !scale.is_finite() || scale == 0. {
        return None;
    }
    let v = v.map(|v| v / scale);
    let len = v[0].hypot(v[1]).hypot(v[2]);
    Some(v.map(|v| v / len))
}

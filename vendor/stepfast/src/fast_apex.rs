//! Complete capped cones whose periodic side collapses to one true apex.
//! The singular apex uses a separate limiting display normal per angular wedge.
#![forbid(unsafe_code)]
pub use crate::fast_cylinder::Config;
use crate::fast_planar::{connected_representations, length_scale};
pub use crate::fast_planar::{FastMesh, FastPathError};
use crate::mesh::Mesh;
use crate::part21::StepFile;
use crate::part21::source::EntitySource;
use crate::revolution::*;
use std::collections::HashSet;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Recognize a complete two-face capped cone with one true apex; all other
/// source geometry requires a whole-file fallback.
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
    // Necessary prerequisites from the cached index histogram. Accepted
    // topology already implies these counts; every full proof remains below.
    let counts = file.type_histogram();
    if counts.get("ADVANCED_FACE").copied() != Some(2)
        || counts.get("CONICAL_SURFACE").copied() != Some(1)
        || counts.get("PLANE").copied() != Some(1)
    {
        return Err(unsupported(
            "entity counts cannot form a complete apex cone",
        ));
    }
    for entity in file.entities() {
        for c in entity.components() {
            if !(geometric_type(c.name) || context_type(c.name) || metadata_type(c.name)) {
                return Err(unsupported(format!("apex cone entity type {}", c.name)));
            }
            if entity.is_complex() && !context_type(c.name) {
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
            "apex cone requires one direct shape representation",
        ));
    }
    file.validate_references()
        .map_err(|e| invalid(e.to_string()))?;
    let context = connected_representations(file, &roots)?;
    let scale = length_scale(file, context)?;
    require_radians(file, context)?;
    let uncertainty = length_uncertainty(file, context, scale)?;
    let definitions: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("SHAPE_DEFINITION_REPRESENTATION"))
        .collect();
    if definitions.len() != 1 || reference(arity(definitions[0], 2)?.get(1))? != roots[0].id {
        return Err(unsupported("ambiguous apex cone shape definition"));
    }
    let mut r = Reader {
        file,
        marker: std::marker::PhantomData,
        consumed: HashSet::new(),
        scale,
        frame_error: 0.,
    };
    let p = r.named(roots[0].id, "ADVANCED_BREP_SHAPE_REPRESENTATION", 3)?;
    let mut solid = None;
    let mut frame = None;
    for value in list(p.get(1))? {
        let id = reference(Some(value))?;
        match file.entity(id).and_then(|e| e.type_name()) {
            Some("MANIFOLD_SOLID_BREP") if solid.is_none() => solid = Some(id),
            Some("AXIS2_PLACEMENT_3D") if frame.is_none() => frame = Some(id),
            _ => return Err(unsupported("additional apex cone representation item")),
        }
    }
    if let Some(id) = frame {
        let f = r.frame(id)?;
        if f.origin != [0.; 3]
            || length(sub(f.x, [1., 0., 0.])) > 1e-12
            || length(sub(f.z, [0., 0., 1.])) > 1e-12
        {
            return Err(unsupported("nonidentity representation frame"));
        }
    }
    let p = r.named(
        solid.ok_or_else(|| unsupported("no apex cone solid"))?,
        "MANIFOLD_SOLID_BREP",
        2,
    )?;
    let p = r.named(reference(p.get(1))?, "CLOSED_SHELL", 2)?;
    let faces = list(p.get(1))?;
    if faces.len() != 2 {
        return Err(unsupported("apex cone requires exactly a side and one cap"));
    }
    let mut seen_faces = HashSet::new();
    let mut side = None;
    let mut cap = None;
    for value in faces {
        let id = reference(Some(value))?;
        if !seen_faces.insert(id) {
            return Err(unsupported("repeated apex cone face"));
        }
        let face = r.face(id)?;
        match file.entity(face.surface).and_then(|e| e.type_name()) {
            Some("CONICAL_SURFACE") if side.is_none() => side = Some(face),
            Some("PLANE") if cap.is_none() => cap = Some(face),
            _ => return Err(unsupported("shell is not a canonical capped cone")),
        }
    }
    let side = side.ok_or_else(|| unsupported("no conical side"))?;
    let cap = cap.ok_or_else(|| unsupported("no planar cap"))?;
    if !side.forward {
        return Err(unsupported("conical side is not outward"));
    }
    let p = r.named(side.surface, "CONICAL_SURFACE", 4)?;
    let cone = r.frame(reference(p.get(1))?)?;
    let reference_radius = number(p.get(2))? * scale;
    let angle = number(p.get(3))?;
    if !reference_radius.is_finite() || reference_radius < 0. || angle <= 0. || angle >= FRAC_PI_2 {
        return Err(unsupported("requires a regular positive-angle cone"));
    }
    let slope = angle.tan();
    let apex_level = -reference_radius / slope;
    let p = r.named(cap.surface, "PLANE", 2)?;
    let plane = r.frame(reference(p.get(1))?)?;
    let level = dot(sub(plane.origin, cone.origin), cone.z);
    let height = level - apex_level;
    let radius = height * slope;
    if !height.is_finite() || height <= 0. || !radius.is_finite() || radius <= 0. {
        return Err(unsupported("cone cap must lie above its true apex"));
    }
    let magnitude = cone.origin.iter().map(|x| x.abs()).fold(0., f64::max);
    let tolerance = ((radius + height) * 1e-11 + magnitude * 2e-15 + 1e-12)
        .max(uncertainty)
        .min(radius.min(height) * 1e-6);
    let apex = add(cone.origin, mul(cone.z, apex_level));
    let center = add(cone.origin, mul(cone.z, level));
    let direction = if dot(plane.z, cone.z) > 0. { 1. } else { -1. };
    if cap.forward != (direction > 0.)
        || length(sub(plane.origin, center)) > tolerance
        || length(sub(plane.x, cone.x)) > AXIS_TOLERANCE
        || length(sub(plane.z, mul(cone.z, direction))) > AXIS_TOLERANCE
    {
        return Err(unsupported("cap frame/orientation disagrees with cone"));
    }
    // Canonical exports start either at the apex (expanding construction), or
    // at the cap with the cone axis reversed (contracting construction).
    let start_level = if direction > 0. { apex_level } else { level };
    let start_radius = if direction > 0. { 0. } else { radius };
    if start_level.abs() > tolerance || (reference_radius - start_radius).abs() > tolerance {
        return Err(unsupported(
            "cone reference circle is not the canonical starting section",
        ));
    }
    let p = r.named(cap.loop_id, "EDGE_LOOP", 2)?;
    let oriented = single(p.get(1), "cone cap requires one circle")?;
    let (circle_edge, forward) = r.oriented(oriented)?;
    if forward != cap.forward {
        return Err(unsupported("cap circle orientation is not canonical"));
    }
    let p = r.named(circle_edge, "EDGE_CURVE", 5)?;
    let rim_vertex = reference(p.get(1))?;
    if reference(p.get(2))? != rim_vertex || !boolean(p.get(4))? {
        return Err(unsupported("cap boundary must be a full forward circle"));
    }
    let rim_point = add(center, mul(cone.x, radius));
    if length(sub(r.vertex(rim_vertex)?, rim_point)) > tolerance {
        return Err(unsupported("rim vertex is not at the canonical seam"));
    }
    let p = r.named(reference(p.get(3))?, "SURFACE_CURVE", 4)?;
    if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
        return Err(unsupported("noncanonical rim master representation"));
    }
    let circle = reference(p.get(1))?;
    let associated = list(p.get(2))?;
    if associated.len() != 2 {
        return Err(unsupported("rim needs side and cap pcurves"));
    }
    let p = r.named(circle, "CIRCLE", 3)?;
    let f = r.frame(reference(p.get(1))?)?;
    if (number(p.get(2))? * scale - radius).abs() > tolerance
        || length(sub(f.origin, center)) > tolerance
        || length(sub(f.x, cone.x)) > AXIS_TOLERANCE
        || length(sub(f.z, mul(cone.z, direction))) > AXIS_TOLERANCE
    {
        return Err(unsupported("spatial circle disagrees with conical cap"));
    }
    r.line_pcurve(
        reference(associated.get(0))?,
        side.surface,
        [0., level],
        [direction, 0.],
        tolerance,
    )?;
    r.cap_pcurve(
        reference(associated.get(1))?,
        cap.surface,
        radius,
        tolerance,
    )?;

    // At the singular apex the fourth edge of the usual periodic rectangle
    // collapses to a point. Its remaining boundary is one circle and opposite
    // uses of the same generator seam, at u=0 and u=+/-2*pi.
    let p = r.named(side.loop_id, "EDGE_LOOP", 2)?;
    let values = list(p.get(1))?;
    if values.len() != 3 {
        return Err(unsupported(
            "cone side requires a circle and paired apex seam",
        ));
    }
    let mut oriented_ids = HashSet::new();
    let mut loop_edges = Vec::new();
    let mut seam = None;
    for value in values {
        let id = reference(Some(value))?;
        if !oriented_ids.insert(id) {
            return Err(unsupported("repeated side oriented-edge record"));
        }
        let edge = r.oriented(id)?;
        if edge.0 != circle_edge {
            if seam.is_some_and(|s| s != edge.0) {
                return Err(unsupported("side has more than one seam"));
            }
            seam = Some(edge.0);
        }
        loop_edges.push(edge);
    }
    let seam = seam.ok_or_else(|| unsupported("no apex seam"))?;
    let expected = [
        (circle_edge, direction < 0.),
        (seam, direction < 0.),
        (seam, direction > 0.),
    ];
    if !(0..3).any(|start| (0..3).all(|i| loop_edges[(start + i) % 3] == expected[i])) {
        return Err(unsupported(
            "side is not the complete oriented cone boundary",
        ));
    }
    let p = r.named(seam, "EDGE_CURVE", 5)?;
    let start = reference(p.get(1))?;
    let end = reference(p.get(2))?;
    let apex_vertex = if direction > 0. { start } else { end };
    if start == end
        || (if direction > 0. { end } else { start }) != rim_vertex
        || !boolean(p.get(4))?
        || length(sub(r.vertex(apex_vertex)?, apex)) > tolerance
    {
        return Err(unsupported("seam does not join the rim to the true apex"));
    }
    let p = r.named(reference(p.get(3))?, "SEAM_CURVE", 4)?;
    if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
        return Err(unsupported("noncanonical seam master representation"));
    }
    let associated = list(p.get(2))?;
    if associated.len() != 2 {
        return Err(unsupported("seam needs paired periodic pcurves"));
    }
    let p = r.named(reference(p.get(1))?, "LINE", 3)?;
    let origin: P3 = r.vector(reference(p.get(1))?, "CARTESIAN_POINT", scale)?;
    let expected_origin = if direction > 0. { apex } else { rim_point };
    if length(sub(origin, expected_origin)) > tolerance {
        return Err(unsupported("seam origin differs from its starting vertex"));
    }
    let p = r.named(reference(p.get(2))?, "VECTOR", 3)?;
    if number(p.get(2))? <= 0. {
        return Err(unsupported("nonforward seam vector"));
    }
    let vector: P3 = r.vector(reference(p.get(1))?, "DIRECTION", 1.)?;
    let vector = normalize(vector).ok_or_else(|| invalid("invalid seam direction"))?;
    let expected = normalize(mul(add(cone.z, mul(cone.x, slope)), direction))
        .ok_or_else(|| invalid("nonfinite cone generator"))?;
    if length(sub(vector, expected)) > AXIS_TOLERANCE {
        return Err(unsupported(
            "spatial seam does not follow the cone generator",
        ));
    }
    r.line_pcurve(
        reference(associated.get(0))?,
        side.surface,
        [direction * TAU, start_level],
        [0., direction],
        tolerance,
    )?;
    r.line_pcurve(
        reference(associated.get(1))?,
        side.surface,
        [0., start_level],
        [0., direction],
        tolerance,
    )?;
    for entity in file.entities() {
        if entity.type_name().is_some_and(geometric_type) && !r.consumed.contains(&entity.id) {
            return Err(unsupported(format!(
                "unconsumed apex cone geometry #{}",
                entity.id
            )));
        }
    }
    let source_error = 4. * tolerance * (1. + slope)
        + 8. * AXIS_TOLERANCE * (radius + height)
        + 2. * ANGLE_TOLERANCE * radius;
    apex_mesh(
        Frame {
            origin: apex,
            frame_error: r.frame_error,
            ..cone
        },
        radius,
        height,
        angle,
        scale,
        source_error,
        config,
    )
}

fn apex_mesh(
    frame: Frame,
    radius: f64,
    height: f64,
    angle: f64,
    scale: f64,
    source_error: f64,
    config: Config,
) -> Result<FastMesh, FastPathError> {
    let coordinate_error = 32.
        * f64::EPSILON
        * (frame.origin.iter().map(|x| x.abs()).fold(0., f64::max) + radius + height)
        + frame.frame_error * (radius + height);
    let budget = config.linear_deflection * 0.9 - source_error - coordinate_error;
    if budget <= 0. || coordinate_error >= radius.min(height) * 1e-4 {
        return Err(unsupported(
            "apex cone accuracy is below source/coordinate precision",
        ));
    }
    let step = (8. * budget / radius)
        .sqrt()
        .min(config.angular_deflection * 0.99 - 4. * frame.frame_error)
        .min(PI / 4.);
    if !step.is_finite() || step <= 0. {
        return Err(limit("requested apex cone subdivisions are too fine"));
    }
    let count = (TAU / step).ceil().max(8.);
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(limit("apex cone subdivisions exceed u32"));
    }
    let n = count as usize;
    let vertex_count = n
        .checked_mul(3)
        .and_then(|n| n.checked_add(1))
        .ok_or_else(|| limit("cone vertex count"))?;
    let triangle_count = n
        .checked_mul(2)
        .ok_or_else(|| limit("cone triangle count"))?;
    if vertex_count > config.max_vertices.min(u32::MAX as usize)
        || triangle_count > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(limit(format!(
            "apex cone requires {vertex_count} vertices and {triangle_count} triangles"
        )));
    }
    let mut positions = reserve::<f64>(vertex_count, 3)?;
    let mut normals = reserve::<f32>(vertex_count, 3)?;
    let mut colors = reserve::<f32>(vertex_count, 4)?;
    let mut indices = reserve::<u32>(triangle_count, 3)?;
    let y = cross(frame.z, frame.x);
    let center = add(frame.origin, mul(frame.z, height));
    let radial = |u: f64| {
        let (s, c) = u.sin_cos();
        add(mul(frame.x, c), mul(y, s))
    };
    let (sine, cosine) = angle.sin_cos();
    let side_normal = |radial| sub(mul(radial, cosine), mul(frame.z, sine));
    let mut rim = reserve::<P3>(n, 1)?;
    for i in 0..n {
        let direction = radial(TAU * i as f64 / n as f64);
        let point = add(center, mul(direction, radius));
        rim.push(point);
        positions.extend(point);
        normals.extend(side_normal(direction).map(|v| v as f32));
        colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
    }
    // One geometric apex, with a separate display normal for each angular
    // wedge. No unique analytic normal exists at that singular surface point.
    for i in 0..n {
        positions.extend(frame.origin);
        normals.extend(side_normal(radial(TAU * (i as f64 + 0.5) / n as f64)).map(|v| v as f32));
        colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
    }
    for &point in &rim {
        positions.extend(point);
        normals.extend(frame.z.map(|v| v as f32));
        colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
    }
    positions.extend(center);
    normals.extend(frame.z.map(|v| v as f32));
    colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
    for i in 0..n {
        let next = (i + 1) % n;
        indices.extend([(n + i) as u32, next as u32, i as u32]);
        indices.extend([(3 * n) as u32, (2 * n + i) as u32, (2 * n + next) as u32]);
    }
    let mesh = Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| invalid(e.to_string()))?;
    for triangle in mesh.indices.chunks_exact(3) {
        let p: [P3; 3] =
            std::array::from_fn(|i| mesh.vertices[triangle[i] as usize].position.map(f64::from));
        let normal = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        if triangle
            .iter()
            .any(|&i| dot(normal, mesh.vertices[i as usize].normal.map(f64::from)) <= 0.)
        {
            return Err(unsupported(
                "coordinate precision collapses or reverses a cone triangle",
            ));
        }
    }
    let delta = TAU / n as f64;
    let sagitta = 2. * radius * (delta * 0.25).sin().powi(2);
    let distance_bound = sagitta + source_error + coordinate_error + mesh.max_position_error;
    let angular_bound =
        delta + 8. * f32::EPSILON as f64 + 4. * AXIS_TOLERANCE + 4. * frame.frame_error;
    if distance_bound > config.linear_deflection || angular_bound > config.angular_deflection {
        return Err(unsupported(
            "apex cone accuracy cannot be certified after packing",
        ));
    }
    let area = PI * radius * (radius + radius.hypot(height));
    let volume = PI * radius * radius * height / 3.;
    Ok(FastMesh { mesh, faces:2, solids:1, unit_scale_to_mm:scale, diagnostics:vec![format!("Canonical complete capped cone proved from shared full circle and paired seam meeting the true apex; {n} rim samples; conservative distance bound {distance_bound:.9e} mm including source allowance {source_error:.9e} mm; within-wedge normal variation bound {angular_bound:.9e} rad away from the singular apex. Apex display normals use the limiting cone normal at each wedge midpoint; no unique analytic apex normal is claimed. Analytic area {area:.12e} mm2, volume {volume:.12e} mm3")] })
}

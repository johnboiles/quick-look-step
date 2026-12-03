//! Native-free complete conical-frustum meshing with a canonical topology proof.
//! Apex cones intentionally fall back until their singular topology is proved.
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

/// Accept one complete nondegenerate conical frustum, otherwise fall back as a
/// whole file. Both widening and narrowing source-axis conventions are handled.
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
    if counts.get("ADVANCED_FACE").copied() != Some(3)
        || counts.get("CONICAL_SURFACE").copied() != Some(1)
        || counts.get("PLANE").copied() != Some(2)
    {
        return Err(unsupported(
            "entity counts cannot form a complete conical frustum",
        ));
    }
    for entity in file.entities() {
        for c in entity.components() {
            if !(geometric_type(c.name) || context_type(c.name) || metadata_type(c.name)) {
                return Err(unsupported(format!("frustum entity type {}", c.name)));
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
            "frustum requires one direct shape representation",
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
        return Err(unsupported("ambiguous frustum shape definition"));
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
            _ => return Err(unsupported("additional frustum representation item")),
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
        solid.ok_or_else(|| unsupported("no frustum solid"))?,
        "MANIFOLD_SOLID_BREP",
        2,
    )?;
    let p = r.named(reference(p.get(1))?, "CLOSED_SHELL", 2)?;
    let faces = list(p.get(1))?;
    if faces.len() != 3 {
        return Err(unsupported("frustum requires one conical side and two nondegenerate caps; apex cones use the general backend"));
    }
    let mut face_ids = HashSet::new();
    let mut side = None;
    let mut caps = Vec::new();
    for value in faces {
        let id = reference(Some(value))?;
        if !face_ids.insert(id) {
            return Err(unsupported("repeated frustum face"));
        }
        let face = r.face(id)?;
        match file.entity(face.surface).and_then(|e| e.type_name()) {
            Some("CONICAL_SURFACE") if side.is_none() => side = Some(face),
            Some("PLANE") => caps.push(face),
            _ => return Err(unsupported("shell is not a canonical conical frustum")),
        }
    }
    if caps.len() != 2 {
        return Err(unsupported("frustum requires two planar caps"));
    }
    let side = side.ok_or_else(|| unsupported("no conical side"))?;
    if !side.forward {
        return Err(unsupported("conical face is not outward"));
    }
    let p = r.named(side.surface, "CONICAL_SURFACE", 4)?;
    let cone = r.frame(reference(p.get(1))?)?;
    let reference_radius = number(p.get(2))? * scale;
    let angle = number(p.get(3))?;
    if reference_radius < 0. || !reference_radius.is_finite() || angle <= 0. || angle >= FRAC_PI_2 {
        return Err(unsupported("requires a regular positive-angle cone"));
    }
    let slope = angle.tan();
    let mut cap_data = Vec::new();
    for face in caps {
        let p = r.named(face.surface, "PLANE", 2)?;
        let plane = r.frame(reference(p.get(1))?)?;
        let level = dot(sub(plane.origin, cone.origin), cone.z);
        if !level.is_finite() {
            return Err(invalid("nonfinite frustum height"));
        }
        cap_data.push((level, face, plane));
    }
    cap_data.sort_by(|a, b| a.0.total_cmp(&b.0));
    let lower = cap_data[0].0;
    let upper = cap_data[1].0;
    let height = upper - lower;
    let radii = [
        reference_radius + lower * slope,
        reference_radius + upper * slope,
    ];
    if !height.is_finite() || height <= 0. || radii.iter().any(|r| !r.is_finite() || *r <= 0.) {
        return Err(unsupported(
            "nondegenerate frustum needs two positive radii and a positive height",
        ));
    }
    let maximum_radius = radii[0].max(radii[1]);
    let minimum_feature = radii[0].min(radii[1]).min(height);
    let magnitude = cone.origin.iter().map(|x| x.abs()).fold(0., f64::max);
    let tolerance = ((maximum_radius + height) * 1e-11 + magnitude * 2e-15 + 1e-12)
        .max(uncertainty)
        .min(minimum_feature * 1e-6);
    let centers = [
        add(cone.origin, mul(cone.z, lower)),
        add(cone.origin, mul(cone.z, upper)),
    ];
    // STEP enforces positive cone semi-angle. OCCT reverses the surface axis
    // and u direction when the source construction narrows toward its top.
    let direction = if dot(cap_data[0].2.z, cone.z) > 0. {
        1.
    } else {
        -1.
    };
    for (i, &(_, face, plane)) in cap_data.iter().enumerate() {
        if face.forward != ((i == 1) == (direction > 0.))
            || length(sub(plane.origin, centers[i])) > tolerance
            || length(sub(plane.x, cone.x)) > AXIS_TOLERANCE
            || length(sub(plane.z, mul(cone.z, direction))) > AXIS_TOLERANCE
        {
            return Err(unsupported(
                "cap frames/orientations do not match the complete frustum",
            ));
        }
    }
    let mut circle_edges = [0; 2];
    let mut vertices = [0; 2];
    for (i, &(_, face, _)) in cap_data.iter().enumerate() {
        let p = r.named(face.loop_id, "EDGE_LOOP", 2)?;
        let oriented = single(p.get(1), "frustum cap needs exactly one circular boundary")?;
        let (edge, forward) = r.oriented(oriented)?;
        if forward != face.forward {
            return Err(unsupported("cap circle orientation is not canonical"));
        }
        circle_edges[i] = edge;
        let p = r.named(edge, "EDGE_CURVE", 5)?;
        vertices[i] = reference(p.get(1))?;
        if reference(p.get(2))? != vertices[i] || !boolean(p.get(4))? {
            return Err(unsupported("cap edge is not a full forward circle"));
        }
        let expected_point = add(centers[i], mul(cone.x, radii[i]));
        if length(sub(r.vertex(vertices[i])?, expected_point)) > tolerance {
            return Err(unsupported("cap vertex is not at the frustum seam"));
        }
        let p = r.named(reference(p.get(3))?, "SURFACE_CURVE", 4)?;
        if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
            return Err(unsupported(
                "frustum ring master representation is not canonical",
            ));
        }
        let circle = reference(p.get(1))?;
        let associated = list(p.get(2))?;
        if associated.len() != 2 {
            return Err(unsupported("frustum ring requires side and cap pcurves"));
        }
        let p = r.named(circle, "CIRCLE", 3)?;
        let f = r.frame(reference(p.get(1))?)?;
        if (number(p.get(2))? * scale - radii[i]).abs() > tolerance
            || length(sub(f.origin, centers[i])) > tolerance
            || length(sub(f.x, cone.x)) > AXIS_TOLERANCE
            || length(sub(f.z, mul(cone.z, direction))) > AXIS_TOLERANCE
        {
            return Err(unsupported("spatial ring disagrees with conical surface"));
        }
        r.line_pcurve(
            reference(associated.get(0))?,
            side.surface,
            [0., if i == 0 { lower } else { upper }],
            [direction, 0.],
            tolerance,
        )?;
        r.cap_pcurve(
            reference(associated.get(1))?,
            face.surface,
            radii[i],
            tolerance,
        )?;
    }
    if circle_edges[0] == circle_edges[1] || vertices[0] == vertices[1] {
        return Err(unsupported("frustum caps are not distinct"));
    }
    let p = r.named(side.loop_id, "EDGE_LOOP", 2)?;
    let values = list(p.get(1))?;
    if values.len() != 4 {
        return Err(unsupported(
            "conical side requires two ring edges and paired seam",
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
        if !circle_edges.contains(&edge.0) {
            if seam.is_some_and(|s| s != edge.0) {
                return Err(unsupported("side contains more than one seam"));
            }
            seam = Some(edge.0);
        }
        loop_edges.push(edge);
    }
    let seam = seam.ok_or_else(|| unsupported("no periodic seam"))?;
    let expected = [
        (circle_edges[1], direction < 0.),
        (seam, direction < 0.),
        (circle_edges[0], direction > 0.),
        (seam, direction > 0.),
    ];
    if !(0..4).any(|start| (0..4).all(|i| loop_edges[(start + i) % 4] == expected[i])) {
        return Err(unsupported(
            "side boundary is not the complete oriented periodic rectangle",
        ));
    }
    let start = if direction > 0. { 0 } else { 1 };
    let end = 1 - start;
    if cap_data[start].0.abs() > tolerance || (reference_radius - radii[start]).abs() > tolerance {
        return Err(unsupported(
            "cone reference circle must coincide with its canonical starting cap",
        ));
    }
    let p = r.named(seam, "EDGE_CURVE", 5)?;
    if reference(p.get(1))? != vertices[start]
        || reference(p.get(2))? != vertices[end]
        || !boolean(p.get(4))?
    {
        return Err(unsupported("seam endpoints do not join both frustum rings"));
    }
    let p = r.named(reference(p.get(3))?, "SEAM_CURVE", 4)?;
    if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
        return Err(unsupported(
            "frustum seam master representation is not canonical",
        ));
    }
    let associated = list(p.get(2))?;
    if associated.len() != 2 {
        return Err(unsupported("frustum seam requires paired pcurves"));
    }
    let p = r.named(reference(p.get(1))?, "LINE", 3)?;
    let origin: P3 = r.vector(reference(p.get(1))?, "CARTESIAN_POINT", scale)?;
    if length(sub(origin, add(centers[start], mul(cone.x, radii[start])))) > tolerance {
        return Err(unsupported("seam origin is not the canonical ring point"));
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
        return Err(unsupported("spatial seam does not follow cone generator"));
    }
    let level = if start == 0 { lower } else { upper };
    r.line_pcurve(
        reference(associated.get(0))?,
        side.surface,
        [direction * TAU, level],
        [0., direction],
        tolerance,
    )?;
    r.line_pcurve(
        reference(associated.get(1))?,
        side.surface,
        [0., level],
        [0., direction],
        tolerance,
    )?;
    for entity in file.entities() {
        if entity.type_name().is_some_and(geometric_type) && !r.consumed.contains(&entity.id) {
            return Err(unsupported(format!("unconsumed geometry #{}", entity.id)));
        }
    }
    // v discrepancies shift both height and radius by tan(angle)*dv.
    let source_error = 4. * tolerance * (1. + slope)
        + 8. * AXIS_TOLERANCE * (maximum_radius + height)
        + 2. * ANGLE_TOLERANCE * maximum_radius;
    frustum_mesh(
        Frame {
            origin: centers[0],
            frame_error: r.frame_error,
            ..cone
        },
        radii,
        height,
        angle,
        scale,
        source_error,
        config,
    )
}

fn frustum_mesh(
    frame: Frame,
    radii: [f64; 2],
    height: f64,
    angle: f64,
    scale: f64,
    source_error: f64,
    config: Config,
) -> Result<FastMesh, FastPathError> {
    let maximum_radius = radii[0].max(radii[1]);
    let minimum_feature = radii[0].min(radii[1]).min(height);
    let coordinate_error = 32.
        * f64::EPSILON
        * (frame.origin.iter().map(|x| x.abs()).fold(0., f64::max) + maximum_radius + height)
        + frame.frame_error * (maximum_radius + height);
    let budget = config.linear_deflection * 0.9 - source_error - coordinate_error;
    if budget <= 0. || coordinate_error >= minimum_feature * 1e-4 {
        return Err(unsupported(
            "frustum accuracy is below source/coordinate precision",
        ));
    }
    let step = (8. * (budget / maximum_radius))
        .sqrt()
        .min(config.angular_deflection * 0.99 - 4. * frame.frame_error)
        .min(PI / 4.);
    if !step.is_finite() || step <= 0. {
        return Err(limit("requested frustum subdivisions are too fine"));
    }
    let count = (TAU / step).ceil().max(8.);
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(limit("frustum subdivisions exceed u32"));
    }
    let n = count as usize;
    let vertex_count = n
        .checked_mul(4)
        .and_then(|n| n.checked_add(2))
        .ok_or_else(|| limit("frustum vertex count overflow"))?;
    let triangle_count = n
        .checked_mul(4)
        .ok_or_else(|| limit("frustum triangle count overflow"))?;
    if vertex_count > config.max_vertices.min(u32::MAX as usize)
        || triangle_count > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(limit(format!(
            "frustum requires {vertex_count} vertices and {triangle_count} triangles"
        )));
    }
    let mut points = reserve::<P3>(2 * n, 1)?;
    let mut radial = reserve::<P3>(n, 1)?;
    let y = cross(frame.z, frame.x);
    for i in 0..n {
        let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
        radial.push(add(mul(frame.x, c), mul(y, s)));
    }
    for (ring, &radius) in radii.iter().enumerate() {
        for &normal in &radial {
            points.push(add(
                add(frame.origin, mul(frame.z, height * ring as f64)),
                mul(normal, radius),
            ));
        }
    }
    let mut positions = reserve::<f64>(vertex_count, 3)?;
    let mut normals = reserve::<f32>(vertex_count, 3)?;
    let mut colors = reserve::<f32>(vertex_count, 4)?;
    let mut indices = reserve::<u32>(triangle_count, 3)?;
    let (sine, cosine) = angle.sin_cos();
    for ring in 0..4 {
        for i in 0..n {
            positions.extend(points[(ring % 2) * n + i]);
            let normal = if ring < 2 {
                sub(mul(radial[i], cosine), mul(frame.z, sine))
            } else if ring == 2 {
                mul(frame.z, -1.)
            } else {
                frame.z
            };
            normals.extend(normal.map(|v| v as f32));
            colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
        }
    }
    for (point, normal) in [
        (frame.origin, mul(frame.z, -1.)),
        (add(frame.origin, mul(frame.z, height)), frame.z),
    ] {
        positions.extend(point);
        normals.extend(normal.map(|v| v as f32));
        colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
    }
    let center_bottom = (4 * n) as u32;
    let center_top = center_bottom + 1;
    for i in 0..n {
        let next = (i + 1) % n;
        let (a, b, c, d) = (i as u32, next as u32, (n + next) as u32, (n + i) as u32);
        indices.extend([a, b, c, a, c, d]);
        indices.extend([center_bottom, (2 * n + next) as u32, (2 * n + i) as u32]);
        indices.extend([center_top, (3 * n + i) as u32, (3 * n + next) as u32]);
    }
    let mesh = Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| invalid(e.to_string()))?;
    for triangle in mesh.indices.chunks_exact(3) {
        let p: [P3; 3] =
            std::array::from_fn(|i| mesh.vertices[triangle[i] as usize].position.map(f64::from));
        if dot(
            cross(sub(p[1], p[0]), sub(p[2], p[0])),
            mesh.vertices[triangle[0] as usize].normal.map(f64::from),
        ) <= 0.
        {
            return Err(unsupported(
                "coordinate precision collapses or reverses a frustum triangle",
            ));
        }
    }
    let delta = TAU / n as f64;
    let sagitta = 2. * maximum_radius * (delta * 0.25).sin().powi(2);
    let distance_bound = sagitta + source_error + coordinate_error + mesh.max_position_error;
    let angular_bound =
        delta + 8. * f32::EPSILON as f64 + 4. * AXIS_TOLERANCE + 4. * frame.frame_error;
    if distance_bound > config.linear_deflection || angular_bound > config.angular_deflection {
        return Err(unsupported(
            "frustum accuracy cannot be certified after packing",
        ));
    }
    let slant = height.hypot(radii[1] - radii[0]);
    let area = PI * ((radii[0] + radii[1]) * slant + radii[0] * radii[0] + radii[1] * radii[1]);
    let volume =
        PI * height / 3. * (radii[0] * radii[0] + radii[0] * radii[1] + radii[1] * radii[1]);
    Ok(FastMesh{mesh,faces:3,solids:1,unit_scale_to_mm:scale,diagnostics:vec![format!("Canonical complete conical frustum proved from shared circular caps and paired periodic seam; {n} shared rim samples with sharp cap normals; conservative distance bound {distance_bound:.9e} mm including source allowance {source_error:.9e} mm, within-face analytic-normal variation bound {angular_bound:.9e} rad; analytic area {area:.12e} mm2, volume {volume:.12e} mm3")]})
}

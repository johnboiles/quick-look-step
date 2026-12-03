//! Complete coaxial cylindrical tubes with conforming annular caps.
//! Topology and periodic trims are proved for both walls before meshing.
#![forbid(unsafe_code)]
pub use crate::fast_cylinder::Config;
use crate::fast_planar::{connected_representations, length_scale};
pub use crate::fast_planar::{FastMesh, FastPathError};
use crate::mesh::Mesh;
use crate::part21::StepFile;
use crate::part21::source::EntitySource;
use crate::revolution::*;
use std::collections::HashSet;
use std::f64::consts::{PI, TAU};

/// Recognize a complete four-face hollow cylinder; all other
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
    if counts.get("ADVANCED_FACE").copied() != Some(4)
        || counts.get("CYLINDRICAL_SURFACE").copied() != Some(2)
        || counts.get("PLANE").copied() != Some(2)
    {
        return Err(unsupported(
            "entity counts cannot form a complete cylindrical tube",
        ));
    }
    for entity in file.entities() {
        for c in entity.components() {
            if !(geometric_type(c.name) || context_type(c.name) || metadata_type(c.name)) {
                return Err(unsupported(format!("tube entity type {}", c.name)));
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
        return Err(unsupported("tube requires one direct shape representation"));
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
        return Err(unsupported("ambiguous tube shape definition"));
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
            _ => return Err(unsupported("additional tube representation item")),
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
        solid.ok_or_else(|| unsupported("no tube solid"))?,
        "MANIFOLD_SOLID_BREP",
        2,
    )?;
    let p = r.named(reference(p.get(1))?, "CLOSED_SHELL", 2)?;
    let faces = list(p.get(1))?;
    if faces.len() != 4 {
        return Err(unsupported(
            "tube requires two cylinder walls and two annular caps",
        ));
    }
    let mut seen = HashSet::new();
    let mut sides = Vec::new();
    let mut caps = Vec::new();
    for value in faces {
        let id = reference(Some(value))?;
        if !seen.insert(id) {
            return Err(unsupported("repeated tube face"));
        }
        let face = read_face(&mut r, id)?;
        match file.entity(face.surface).and_then(|e| e.type_name()) {
            Some("CYLINDRICAL_SURFACE") => {
                let p = r.named(face.surface, "CYLINDRICAL_SURFACE", 3)?;
                let frame = r.frame(reference(p.get(1))?)?;
                let radius = number(p.get(2))? * scale;
                if !radius.is_finite() || radius <= 0. {
                    return Err(unsupported("tube wall needs positive radius"));
                }
                sides.push((radius, face, frame));
            }
            Some("PLANE") => caps.push(face),
            _ => return Err(unsupported("shell is not a cylindrical tube")),
        }
    }
    if sides.len() != 2 || caps.len() != 2 {
        return Err(unsupported(
            "tube requires exactly two walls and two planes",
        ));
    }
    sides.sort_by(|a, b| b.0.total_cmp(&a.0));
    let outer = sides[0].0;
    let inner = sides[1].0;
    let thickness = outer - inner;
    if thickness <= 0. || !sides[0].1.forward || sides[1].1.forward {
        return Err(unsupported(
            "outer wall must point outward and distinct inner wall inward",
        ));
    }
    let frame = sides[0].2;
    let mut cap_data = Vec::new();
    for cap in caps {
        let p = r.named(cap.surface, "PLANE", 2)?;
        let plane = r.frame(reference(p.get(1))?)?;
        let level = dot(sub(plane.origin, frame.origin), frame.z);
        if !level.is_finite() {
            return Err(unsupported("nonfinite tube cap level"));
        }
        cap_data.push((level, cap, plane));
    }
    cap_data.sort_by(|a, b| a.0.total_cmp(&b.0));
    let height = cap_data[1].0 - cap_data[0].0;
    if !height.is_finite() || height <= 0. {
        return Err(unsupported("tube needs two distinct caps"));
    }
    let feature = inner.min(height).min(thickness);
    let magnitude = sides
        .iter()
        .flat_map(|s| s.2.origin)
        .map(f64::abs)
        .fold(0., f64::max);
    let tolerance = ((outer + height) * 1e-11 + magnitude * 2e-15 + 1e-12)
        .max(uncertainty)
        .min(feature * 1e-6);
    let centers = [
        add(frame.origin, mul(frame.z, cap_data[0].0)),
        add(frame.origin, mul(frame.z, cap_data[1].0)),
    ];
    for (i, (_, cap, plane)) in cap_data.iter().enumerate() {
        if cap.forward != (i == 1)
            || cap.bounds.len() != 2
            || length(sub(plane.origin, centers[i])) > tolerance
            || length(sub(plane.x, frame.x)) > AXIS_TOLERANCE
            || length(sub(plane.z, frame.z)) > AXIS_TOLERANCE
        {
            return Err(unsupported("annular cap frames/orientations disagree"));
        }
    }
    let mut ring_edges = [[0; 2]; 2];
    let mut used_edges = HashSet::new();
    for (j, (radius, side, axis)) in sides.iter().enumerate() {
        let offset = sub(axis.origin, frame.origin);
        if length(cross(offset, frame.z)) > tolerance
            || length(sub(axis.x, frame.x)) > AXIS_TOLERANCE
            || length(sub(axis.z, frame.z)) > AXIS_TOLERANCE
        {
            return Err(unsupported(
                "tube walls are not coaxial with matching periodic phase",
            ));
        }
        let levels = centers.map(|center| dot(sub(center, axis.origin), axis.z));
        for i in 0..2 {
            if length(sub(centers[i], add(axis.origin, mul(axis.z, levels[i])))) > tolerance {
                return Err(unsupported("cap centers do not lie on both cylinder axes"));
            }
        }
        let (edges, seam) = prove_side(
            &mut r, side, *axis, *radius, levels, centers, &cap_data, tolerance,
        )?;
        for edge in [edges[0], edges[1], seam] {
            if !used_edges.insert(edge) {
                return Err(unsupported("tube walls reuse geometric edge records"));
            }
        }
        ring_edges[j] = edges;
    }
    for (i, (_, cap, _)) in cap_data.iter().enumerate() {
        let mut rings = HashSet::new();
        for bound in &cap.bounds {
            let p = r.named(bound.loop_id, "EDGE_LOOP", 2)?;
            let oriented = single(p.get(1), "annular bound must be one full circle")?;
            let (edge, forward) = r.oriented(oriented)?;
            let j = if edge == ring_edges[0][i] {
                0
            } else if edge == ring_edges[1][i] {
                1
            } else {
                return Err(unsupported("cap circle does not share a proved wall rim"));
            };
            if !rings.insert(j)
                || (bound.outer && j != 0)
                || (forward == bound.forward) != ((i == 1) == (j == 0))
            {
                return Err(unsupported(
                    "annular cap loops have inconsistent outer/inner orientations",
                ));
            }
        }
        if rings.len() != 2 {
            return Err(unsupported(
                "annular cap needs distinct inner and outer rings",
            ));
        }
    }
    for entity in file.entities() {
        if entity.type_name().is_some_and(geometric_type) && !r.consumed.contains(&entity.id) {
            return Err(unsupported(format!(
                "unconsumed tube geometry #{}",
                entity.id
            )));
        }
    }
    // A cylinder's reference section can lie outside the retained tube. Include
    // arithmetic at those source origins, as well as the output coordinates.
    let source_error = 8. * tolerance
        + 8. * AXIS_TOLERANCE * (outer + height)
        + 2. * ANGLE_TOLERANCE * outer
        + 64. * f64::EPSILON * (magnitude + outer + height);
    tube_mesh(
        Frame {
            origin: centers[0],
            frame_error: r.frame_error,
            ..frame
        },
        [outer, inner],
        height,
        scale,
        source_error,
        config,
    )
}

struct Bound {
    loop_id: u64,
    forward: bool,
    outer: bool,
}
struct TubeFace {
    surface: u64,
    forward: bool,
    bounds: Vec<Bound>,
}
fn read_face<'a>(r: &mut Reader<'_, 'a, impl EntitySource<'a>>, id: u64) -> Result<TubeFace, FastPathError> {
    let p = r.named(id, "ADVANCED_FACE", 4)?;
    let surface = reference(p.get(2))?;
    let forward = boolean(p.get(3))?;
    let values = list(p.get(1))?;
    if values.is_empty() || values.len() > 2 {
        return Err(unsupported("tube face needs one or two bounds"));
    }
    let mut bounds = Vec::new();
    let mut seen = HashSet::new();
    for value in values {
        let id = reference(Some(value))?;
        if !seen.insert(id) {
            return Err(unsupported("repeated tube face bound"));
        }
        let name = r
            .file
            .entity(id)
            .and_then(|e| e.type_name())
            .ok_or_else(|| unsupported("complex bound"))?;
        if !matches!(name, "FACE_BOUND" | "FACE_OUTER_BOUND") {
            return Err(unsupported("nonstandard tube bound"));
        }
        let p = r.named(id, name, 3)?;
        bounds.push(Bound {
            loop_id: reference(p.get(1))?,
            forward: boolean(p.get(2))?,
            outer: name == "FACE_OUTER_BOUND",
        });
    }
    Ok(TubeFace {
        surface,
        forward,
        bounds,
    })
}

fn prove_side<'a>(
    r: &mut Reader<'_, 'a, impl EntitySource<'a>>,
    side: &TubeFace,
    axis: Frame,
    radius: f64,
    levels: [f64; 2],
    centers: [P3; 2],
    caps: &[(f64, TubeFace, Frame)],
    tolerance: f64,
) -> Result<([u64; 2], u64), FastPathError> {
    // Inner walls use the same surface parametrization but reverse the face and
    // its loop. Alternative encodings decline rather than changing this proof.
    if side.bounds.len() != 1 || side.bounds[0].forward != side.forward {
        return Err(unsupported("tube wall bound orientation is not canonical"));
    }
    let p = r.named(side.bounds[0].loop_id, "EDGE_LOOP", 2)?;
    let values = list(p.get(1))?;
    if values.len() != 4 {
        return Err(unsupported("wall needs two circular edges and paired seam"));
    }
    let mut oriented = Vec::new();
    let mut seen = HashSet::new();
    for value in values {
        let id = reference(Some(value))?;
        if !seen.insert(id) {
            return Err(unsupported("repeated wall oriented edge"));
        }
        oriented.push(r.oriented(id)?);
    }
    let mut rectangle = None;
    for start in 0..4 {
        let e: [(u64, bool); 4] = std::array::from_fn(|i| oriented[(i + start) % 4]);
        if !e[0].1
            && !e[1].1
            && e[2].1
            && e[3].1
            && e[1].0 == e[3].0
            && e[0].0 != e[2].0
            && e[0].0 != e[1].0
            && e[2].0 != e[1].0
        {
            rectangle = Some(e);
            break;
        }
    }
    let e = rectangle
        .ok_or_else(|| unsupported("wall is not a complete oriented periodic rectangle"))?;
    let edges = [e[2].0, e[0].0];
    let seam = e[1].0;
    let mut vertices = [0; 2];
    for i in 0..2 {
        let p = r.named(edges[i], "EDGE_CURVE", 5)?;
        let vertex = reference(p.get(1))?;
        if vertex != reference(p.get(2))? || !boolean(p.get(4))? {
            return Err(unsupported("tube rim is not a closed forward circle"));
        }
        vertices[i] = vertex;
        if length(sub(r.vertex(vertex)?, add(centers[i], mul(axis.x, radius)))) > tolerance {
            return Err(unsupported("rim vertex differs from tube seam"));
        }
        let p = r.named(reference(p.get(3))?, "SURFACE_CURVE", 4)?;
        if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
            return Err(unsupported("rim master representation"));
        }
        let circle = reference(p.get(1))?;
        let associated = list(p.get(2))?;
        if associated.len() != 2 {
            return Err(unsupported("rim requires cap and wall pcurves"));
        }
        let p = r.named(circle, "CIRCLE", 3)?;
        let f = r.frame(reference(p.get(1))?)?;
        if (number(p.get(2))? * r.scale - radius).abs() > tolerance
            || length(sub(f.origin, centers[i])) > tolerance
            || length(sub(f.x, axis.x)) > AXIS_TOLERANCE
            || length(sub(f.z, axis.z)) > AXIS_TOLERANCE
        {
            return Err(unsupported(
                "spatial rim circle disagrees with coaxial tube",
            ));
        }
        let mut wall = false;
        let mut cap = false;
        for value in associated {
            let id = reference(Some(value))?;
            let p = r.named(id, "PCURVE", 3)?;
            let surface = reference(p.get(1))?;
            if surface == side.surface && !wall {
                r.line_pcurve(id, side.surface, [0., levels[i]], [1., 0.], tolerance)?;
                wall = true;
            } else if surface == caps[i].1.surface && !cap {
                r.cap_pcurve(id, caps[i].1.surface, radius, tolerance)?;
                cap = true;
            } else {
                return Err(unsupported(
                    "rim pcurves do not name its adjacent wall and cap",
                ));
            }
        }
        if !wall || !cap {
            return Err(unsupported("incomplete rim surface associations"));
        }
    }
    if vertices[0] == vertices[1] {
        return Err(unsupported("tube rings share a vertex"));
    }
    let p = r.named(seam, "EDGE_CURVE", 5)?;
    if reference(p.get(1))? != vertices[0]
        || reference(p.get(2))? != vertices[1]
        || !boolean(p.get(4))?
    {
        return Err(unsupported("wall seam does not join bottom to top"));
    }
    let p = r.named(reference(p.get(3))?, "SEAM_CURVE", 4)?;
    if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
        return Err(unsupported("seam master representation"));
    }
    let associated = list(p.get(2))?;
    if associated.len() != 2 {
        return Err(unsupported("seam needs both periodic pcurves"));
    }
    let p = r.named(reference(p.get(1))?, "LINE", 3)?;
    let origin: P3 = r.vector(reference(p.get(1))?, "CARTESIAN_POINT", r.scale)?;
    if length(sub(origin, add(axis.origin, mul(axis.x, radius)))) > tolerance {
        return Err(unsupported(
            "seam line must start at its surface reference section",
        ));
    }
    let p = r.named(reference(p.get(2))?, "VECTOR", 3)?;
    if number(p.get(2))? <= 0. {
        return Err(unsupported("seam vector must point forward"));
    }
    let direction: P3 = r.vector(reference(p.get(1))?, "DIRECTION", 1.)?;
    let direction = normalize(direction).ok_or_else(|| invalid("seam vector has no direction"))?;
    if length(sub(direction, axis.z)) > AXIS_TOLERANCE {
        return Err(unsupported("wall seam not parallel to cylinder axis"));
    }
    r.line_pcurve(
        reference(associated.get(0))?,
        side.surface,
        [TAU, 0.],
        [0., 1.],
        tolerance,
    )?;
    r.line_pcurve(
        reference(associated.get(1))?,
        side.surface,
        [0., 0.],
        [0., 1.],
        tolerance,
    )?;
    Ok((edges, seam))
}

fn tube_mesh(
    frame: Frame,
    radii: [f64; 2],
    height: f64,
    scale: f64,
    source_error: f64,
    config: Config,
) -> Result<FastMesh, FastPathError> {
    let [outer, inner] = radii;
    let thickness = outer - inner;
    let feature = inner.min(height).min(thickness);
    let coordinate_error = 32.
        * f64::EPSILON
        * (frame.origin.iter().map(|x| x.abs()).fold(0., f64::max) + outer + height)
        + frame.frame_error * (outer + height);
    let budget = config.linear_deflection * 0.9 - source_error - coordinate_error;
    if budget <= 0. || coordinate_error >= feature * 1e-4 {
        return Err(unsupported(
            "tube accuracy below source/coordinate precision",
        ));
    }
    let step = (8. * budget / outer)
        .sqrt()
        .min(config.angular_deflection * 0.99 - 4. * frame.frame_error)
        .min(PI / 4.);
    if !step.is_finite() || step <= 0. {
        return Err(limit("requested tube subdivisions too fine"));
    }
    let count = (TAU / step).ceil().max(8.);
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(limit("tube subdivisions exceed u32"));
    }
    let n = count as usize;
    let count = n.checked_mul(8).ok_or_else(|| limit("tube mesh count"))?;
    if count > config.max_vertices.min(u32::MAX as usize)
        || count > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(limit(format!(
            "tube requires {count} vertices and triangles"
        )));
    }
    let mut positions = reserve::<f64>(count, 3)?;
    let mut normals = reserve::<f32>(count, 3)?;
    let mut colors = reserve::<f32>(count, 4)?;
    let mut indices = reserve::<u32>(count, 3)?;
    let y = cross(frame.z, frame.x);
    let mut radial = reserve::<P3>(n, 1)?;
    for i in 0..n {
        let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
        radial.push(add(mul(frame.x, c), mul(y, s)));
    }
    let mut points = reserve::<P3>(4 * n, 1)?;
    for &radius in &radii {
        for level in 0..2 {
            for &direction in &radial {
                points.push(add(
                    add(frame.origin, mul(frame.z, height * level as f64)),
                    mul(direction, radius),
                ));
            }
        }
    }
    for ring in 0..8 {
        for i in 0..n {
            positions.extend(points[(ring % 4) * n + i]);
            let normal = if ring < 4 {
                mul(radial[i], if ring < 2 { 1. } else { -1. })
            } else {
                mul(frame.z, if ring % 2 == 0 { -1. } else { 1. })
            };
            normals.extend(normal.map(|v| v as f32));
            colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
        }
    }
    for i in 0..n {
        let next = (i + 1) % n;
        let (a, b, c, d) = (i as u32, next as u32, (n + next) as u32, (n + i) as u32);
        indices.extend([a, b, c, a, c, d]);
        let offset = (2 * n) as u32;
        indices.extend([
            a + offset,
            c + offset,
            b + offset,
            a + offset,
            d + offset,
            c + offset,
        ]);
        let (o, on, inn, innext) = (
            (4 * n + i) as u32,
            (4 * n + next) as u32,
            (6 * n + i) as u32,
            (6 * n + next) as u32,
        );
        indices.extend([o, innext, on, o, inn, innext]);
        let offset = n as u32;
        indices.extend([
            o + offset,
            on + offset,
            innext + offset,
            o + offset,
            innext + offset,
            inn + offset,
        ]);
    }
    let mesh = Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| invalid(e.to_string()))?;
    for tri in mesh.indices.chunks_exact(3) {
        let p: [P3; 3] =
            std::array::from_fn(|i| mesh.vertices[tri[i] as usize].position.map(f64::from));
        let normal = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        if tri
            .iter()
            .any(|&i| dot(normal, mesh.vertices[i as usize].normal.map(f64::from)) <= 0.)
        {
            return Err(unsupported(
                "coordinate precision collapses or reverses a tube triangle",
            ));
        }
    }
    let precision = source_error + coordinate_error + mesh.max_position_error;
    if precision >= feature * 0.125 {
        return Err(unsupported(
            "tube wall thickness or height below precision reserve",
        ));
    }
    let delta = TAU / n as f64;
    let sagitta = 2. * outer * (delta * 0.25).sin().powi(2);
    let distance_bound = sagitta + precision;
    let angular_bound =
        delta + 8. * f32::EPSILON as f64 + 4. * AXIS_TOLERANCE + 4. * frame.frame_error;
    if distance_bound > config.linear_deflection || angular_bound > config.angular_deflection {
        return Err(unsupported(
            "tube accuracy cannot be certified after packing",
        ));
    }
    let area = 2. * PI * ((outer + inner) * height + outer * outer - inner * inner);
    let volume = PI * (outer * outer - inner * inner) * height;
    Ok(FastMesh{mesh,faces:4,solids:1,unit_scale_to_mm:scale,diagnostics:vec![format!("Canonical complete coaxial tube proved from two periodic walls and shared annular cap rims; {n} common angular samples, conforming cap wedges and inward inner normals; conservative distance bound {distance_bound:.9e} mm including source allowance {source_error:.9e} mm; within-face normal variation bound {angular_bound:.9e} rad; analytic area {area:.12e} mm2, volume {volume:.12e} mm3")]})
}

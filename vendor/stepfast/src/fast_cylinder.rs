//! Native-free meshing for a strictly recognized complete capped cylinder.
//!
//! The recognizer proves the side's periodic rectangle, both circular caps and
//! shared edge topology. All other encodings use a whole-file fallback. Rim
//! positions are sampled once and reused on caps and side; GPU vertices are
//! duplicated at the rims to retain the actual discontinuity in surface normals.
#![forbid(unsafe_code)]

use crate::fast_planar::{connected_representations, length_scale};
pub use crate::fast_planar::{FastMesh, FastPathError};
use crate::mesh::Mesh;
use crate::part21::StepFile;
use crate::part21::source::EntitySource;
use crate::revolution::*;
use std::collections::HashSet;
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub linear_deflection: f64,
    /// Analytic-normal variation within a triangle; hard cap rims stay sharp.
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
/// A complete cylinder has one side, two caps, and all source geometry consumed.
/// Unsupported encodings require a whole-file general-backend fallback.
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
        || counts.get("CYLINDRICAL_SURFACE").copied() != Some(1)
        || counts.get("PLANE").copied() != Some(2)
    {
        return Err(unsupported(
            "entity counts cannot form a complete capped cylinder",
        ));
    }
    for entity in file.entities() {
        for c in entity.components() {
            if !(geometric_type(c.name) || context_type(c.name) || metadata_type(c.name)) {
                return Err(unsupported(format!("entity type {}", c.name)));
            }
            if entity.is_complex() && !context_type(c.name) {
                return Err(unsupported("complex geometry or product encoding"));
            }
        }
    }
    let roots: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("ADVANCED_BREP_SHAPE_REPRESENTATION"))
        .collect();
    if roots.len() != 1 {
        return Err(unsupported("requires one direct shape representation"));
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
        return Err(unsupported("ambiguous shape definition"));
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
            _ => return Err(unsupported("additional representation item")),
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
        solid.ok_or_else(|| unsupported("no manifold solid"))?,
        "MANIFOLD_SOLID_BREP",
        2,
    )?;
    let p = r.named(reference(p.get(1))?, "CLOSED_SHELL", 2)?;
    let faces = list(p.get(1))?;
    if faces.len() != 3 {
        return Err(unsupported("complete capped cylinder requires three faces"));
    }
    let mut seen = HashSet::new();
    let mut side = None;
    let mut caps = Vec::new();
    for value in faces {
        let id = reference(Some(value))?;
        if !seen.insert(id) {
            return Err(unsupported("repeated shell face"));
        }
        let face = r.face(id)?;
        match file.entity(face.surface).and_then(|e| e.type_name()) {
            Some("CYLINDRICAL_SURFACE") if side.is_none() => side = Some(face),
            Some("PLANE") => caps.push(face),
            _ => return Err(unsupported("shell is not one cylinder and two planes")),
        }
    }
    if caps.len() != 2 {
        return Err(unsupported("requires two planar caps"));
    }
    let side = side.ok_or_else(|| unsupported("no cylindrical side"))?;
    if !side.forward {
        return Err(unsupported("cylinder side is not outward"));
    }
    let p = r.named(side.surface, "CYLINDRICAL_SURFACE", 3)?;
    let cylinder = r.frame(reference(p.get(1))?)?;
    let radius = number(p.get(2))? * scale;
    if !radius.is_finite() || radius <= 0. {
        return Err(invalid("cylinder radius is not positive finite length"));
    }
    let mut cap_data = Vec::new();
    for face in caps {
        let p = r.named(face.surface, "PLANE", 2)?;
        let plane = r.frame(reference(p.get(1))?)?;
        let level = dot(sub(plane.origin, cylinder.origin), cylinder.z);
        if !level.is_finite() {
            return Err(invalid("nonfinite cap height"));
        }
        cap_data.push((level, face, plane));
    }
    cap_data.sort_by(|a, b| a.0.total_cmp(&b.0));
    let lower = cap_data[0].0;
    let upper = cap_data[1].0;
    let height = upper - lower;
    if !height.is_finite() || height <= 0. {
        return Err(unsupported("cylinder requires distinct ordered caps"));
    }
    let magnitude = cylinder.origin.iter().map(|x| x.abs()).fold(0., f64::max);
    let tolerance = ((radius + height) * 1e-11 + magnitude * 2e-15 + 1e-12)
        .max(uncertainty)
        .min(radius.min(height) * 1e-6);
    let bottom = add(cylinder.origin, mul(cylinder.z, lower));
    let top = add(cylinder.origin, mul(cylinder.z, upper));
    // A separate spatial/topological proof accepts complete direct 3D curves.
    // The established PCurve proof below is unchanged when any such curve exists.
    if ["PCURVE", "SURFACE_CURVE", "SEAM_CURVE"]
        .iter()
        .all(|name| counts.get(*name).copied().unwrap_or(0) == 0)
    {
        return direct_curve_cylinder(
            &mut r, side, &cap_data, cylinder, radius, height, bottom, top, tolerance, config,
        );
    }
    for (i, &(_, face, plane)) in cap_data.iter().enumerate() {
        let expected = if i == 0 { bottom } else { top };
        if face.forward != (i == 1)
            || length(sub(plane.origin, expected)) > tolerance
            || length(sub(plane.x, cylinder.x)) > AXIS_TOLERANCE
            || length(sub(plane.z, cylinder.z)) > AXIS_TOLERANCE
        {
            return Err(unsupported(
                "cap placement/orientation differs from canonical cylinder",
            ));
        }
    }
    let p = r.named(side.loop_id, "EDGE_LOOP", 2)?;
    let values = list(p.get(1))?;
    if values.len() != 4 {
        return Err(unsupported("side loop needs two circles and two seam uses"));
    }
    let mut loop_edges = Vec::new();
    let mut oriented_ids = HashSet::new();
    for value in values {
        let id = reference(Some(value))?;
        if !oriented_ids.insert(id) {
            return Err(unsupported("repeated oriented-edge record"));
        }
        loop_edges.push(r.oriented(id)?);
    }
    // Accept cyclic permutations of the same canonical oriented rectangle.
    let mut canonical = None;
    for start in 0..4 {
        let e: [(u64, bool); 4] = std::array::from_fn(|i| loop_edges[(i + start) % 4]);
        if e[0].1
            || e[1].1
            || !e[2].1
            || !e[3].1
            || e[1].0 != e[3].0
            || e[0].0 == e[2].0
            || e[0].0 == e[1].0
            || e[2].0 == e[1].0
        {
            continue;
        }
        let p = r
            .file
            .entity(e[0].0)
            .and_then(|v| v.parameters())
            .ok_or_else(|| unsupported("complex side edge"))?;
        if reference(p.get(1))? == reference(p.get(2))? {
            canonical = Some(e);
            break;
        }
    }
    let edges =
        canonical.ok_or_else(|| unsupported("side edges do not form a periodic rectangle"))?;
    let mut vertices = [0; 2];
    for (i, &(_, face, _)) in cap_data.iter().enumerate() {
        let expected_edge = if i == 0 { edges[2].0 } else { edges[0].0 };
        let p = r.named(face.loop_id, "EDGE_LOOP", 2)?;
        let oriented = single(p.get(1), "cap must use exactly one circular edge")?;
        let (edge, forward) = r.oriented(oriented)?;
        if edge != expected_edge || forward != (i == 1) {
            return Err(unsupported(
                "caps do not share oppositely oriented side circles",
            ));
        }
        let p = r.named(edge, "EDGE_CURVE", 5)?;
        let vertex = reference(p.get(1))?;
        if vertex != reference(p.get(2))? || !boolean(p.get(4))? {
            return Err(unsupported("cap circle is not a closed forward edge"));
        }
        vertices[i] = vertex;
        let center = if i == 0 { bottom } else { top };
        let expected_point = add(center, mul(cylinder.x, radius));
        if length(sub(r.vertex(vertex)?, expected_point)) > tolerance {
            return Err(unsupported("circle endpoint does not match cylinder seam"));
        }
        let p = r.named(reference(p.get(3))?, "SURFACE_CURVE", 4)?;
        if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
            return Err(unsupported(
                "cap circle master representation is not canonical",
            ));
        }
        let circle = reference(p.get(1))?;
        let associated = list(p.get(2))?;
        if associated.len() != 2 {
            return Err(unsupported("cap edge requires side and cap pcurves"));
        }
        let p = r.named(circle, "CIRCLE", 3)?;
        let f = r.frame(reference(p.get(1))?)?;
        if (number(p.get(2))? * scale - radius).abs() > tolerance
            || length(sub(f.origin, center)) > tolerance
            || length(sub(f.x, cylinder.x)) > AXIS_TOLERANCE
            || length(sub(f.z, cylinder.z)) > AXIS_TOLERANCE
        {
            return Err(unsupported("spatial cap circle disagrees with cylinder"));
        }
        r.line_pcurve(
            reference(associated.get(0))?,
            side.surface,
            [0., if i == 0 { lower } else { upper }],
            [1., 0.],
            tolerance,
        )?;
        r.cap_pcurve(
            reference(associated.get(1))?,
            face.surface,
            radius,
            tolerance,
        )?;
    }
    if vertices[0] == vertices[1] {
        return Err(unsupported("caps share one vertex"));
    }
    let p = r.named(edges[1].0, "EDGE_CURVE", 5)?;
    if reference(p.get(1))? != vertices[0]
        || reference(p.get(2))? != vertices[1]
        || !boolean(p.get(4))?
    {
        return Err(unsupported("seam does not join bottom to top"));
    }
    let p = r.named(reference(p.get(3))?, "SEAM_CURVE", 4)?;
    if p.get(3).and_then(|v| v.as_enum()) != Some("PCURVE_S1") {
        return Err(unsupported("seam master representation is not canonical"));
    }
    let associated = list(p.get(2))?;
    if associated.len() != 2 {
        return Err(unsupported("seam must have two periodic pcurves"));
    }
    let p = r.named(reference(p.get(1))?, "LINE", 3)?;
    let line_origin: P3 = r.vector(reference(p.get(1))?, "CARTESIAN_POINT", scale)?;
    if length(sub(line_origin, add(bottom, mul(cylinder.x, radius)))) > tolerance {
        return Err(unsupported(
            "spatial seam line is not at canonical bottom point",
        ));
    }
    let p = r.named(reference(p.get(2))?, "VECTOR", 3)?;
    if number(p.get(2))? <= 0. {
        return Err(unsupported("seam line has nonforward magnitude"));
    }
    let direction: P3 = r.vector(reference(p.get(1))?, "DIRECTION", 1.)?;
    let direction = normalize(direction).ok_or_else(|| invalid("invalid seam line direction"))?;
    if length(sub(direction, cylinder.z)) > AXIS_TOLERANCE {
        return Err(unsupported("spatial seam is not parallel to cylinder axis"));
    }
    r.line_pcurve(
        reference(associated.get(0))?,
        side.surface,
        [TAU, lower],
        [0., 1.],
        tolerance,
    )?;
    r.line_pcurve(
        reference(associated.get(1))?,
        side.surface,
        [0., lower],
        [0., 1.],
        tolerance,
    )?;
    for entity in file.entities() {
        if entity.type_name().is_some_and(geometric_type) && !r.consumed.contains(&entity.id) {
            return Err(unsupported(format!("unconsumed geometry #{}", entity.id)));
        }
    }
    // Reserve all admitted source seam/frame discrepancies in the final budget.
    let source_error =
        4. * tolerance + 8. * AXIS_TOLERANCE * (radius + height) + 2. * ANGLE_TOLERANCE * radius;
    cylinder_mesh(
        Frame {
            origin: bottom,
            frame_error: r.frame_error,
            ..cylinder
        },
        radius,
        height,
        scale,
        source_error,
        config,
    )
}

#[derive(Clone, Copy)]
struct SpatialEdge {
    id: u64,
    start: u64,
    end: u64,
    curve: u64,
    same_sense: bool,
}

fn spatial_edge<'a>(r: &mut Reader<'_, 'a, impl EntitySource<'a>>, id: u64) -> Result<SpatialEdge, FastPathError> {
    let p = r.named(id, "EDGE_CURVE", 5)?;
    Ok(SpatialEdge {
        id,
        start: reference(p.get(1))?,
        end: reference(p.get(2))?,
        curve: reference(p.get(3))?,
        same_sense: boolean(p.get(4))?,
    })
}

fn sign(forward: bool) -> f64 {
    if forward {
        1.
    } else {
        -1.
    }
}

/// Prove a complete spatial cylinder without relying on missing parameter curves.
/// Every cap is one closed circle; the side joins those same circles with two
/// opposite uses of one generator. Its oriented 3D boundaries must agree with
/// the outward analytic surface normals, not merely form a closed vertex chain.
fn direct_curve_cylinder<'a>(
    r: &mut Reader<'_, 'a, impl EntitySource<'a>>,
    side: Face,
    caps: &[(f64, Face, Frame)],
    cylinder: Frame,
    radius: f64,
    height: f64,
    bottom: P3,
    top: P3,
    tolerance: f64,
    config: Config,
) -> Result<FastMesh, FastPathError> {
    let counts = r.file.type_histogram();
    if counts.get("EDGE_CURVE").copied() != Some(3)
        || counts.get("CIRCLE").copied() != Some(2)
        || counts.get("LINE").copied() != Some(1)
    {
        return Err(unsupported(
            "direct cylinder requires exactly two circles and one generator",
        ));
    }
    let mut rings = Vec::new();
    let mut seam_points = Vec::new();
    let mut oriented_ids = HashSet::new();
    for (i, &(_, face, plane)) in caps.iter().enumerate() {
        let center = if i == 0 { bottom } else { top };
        let outward = if i == 0 { -1. } else { 1. };
        if length(sub(plane.origin, center)) > tolerance
            || length(sub(
                mul(plane.z, sign(face.forward)),
                mul(cylinder.z, outward),
            )) > AXIS_TOLERANCE
        {
            return Err(unsupported("direct cap plane is not centered and outward"));
        }
        let p = r.named(face.loop_id, "EDGE_LOOP", 2)?;
        let oriented = single(p.get(1), "direct cap must use one closed circle")?;
        if !oriented_ids.insert(oriented) {
            return Err(unsupported("direct caps reuse an oriented edge"));
        }
        let (edge_id, traversal) = r.oriented(oriented)?;
        let edge = spatial_edge(r, edge_id)?;
        if edge.start != edge.end {
            return Err(unsupported("direct cap circle must be a closed edge"));
        }
        let p = r.named(edge.curve, "CIRCLE", 3)?;
        let circle = r.frame(reference(p.get(1))?)?;
        let circle_radius = number(p.get(2))? * r.scale;
        if !circle_radius.is_finite()
            || (circle_radius - radius).abs() > tolerance
            || length(sub(circle.origin, center)) > tolerance
        {
            return Err(unsupported(
                "direct cap circle differs from cylinder radius/center",
            ));
        }
        let axis_sign = if dot(circle.z, cylinder.z) >= 0. {
            1.
        } else {
            -1.
        };
        if length(sub(circle.z, mul(cylinder.z, axis_sign))) > AXIS_TOLERANCE
            || sign(traversal) * sign(edge.same_sense) * axis_sign != outward
        {
            return Err(unsupported("direct cap circle traversal is not outward"));
        }
        let vertex = r.vertex(edge.start)?;
        let radial = sub(vertex, center);
        if dot(radial, cylinder.z).abs() > tolerance || (length(radial) - radius).abs() > tolerance
        {
            return Err(unsupported(
                "direct circle endpoint is not on the cylinder rim",
            ));
        }
        rings.push((edge, axis_sign));
        seam_points.push(vertex);
    }
    if rings[0].0.id == rings[1].0.id || rings[0].0.start == rings[1].0.start {
        return Err(unsupported(
            "direct caps require distinct circles and vertices",
        ));
    }
    if length(sub(
        sub(seam_points[1], seam_points[0]),
        mul(cylinder.z, height),
    )) > 2. * tolerance
    {
        return Err(unsupported(
            "direct cap endpoints have different cylinder phases",
        ));
    }
    let p = r.named(side.loop_id, "EDGE_LOOP", 2)?;
    let values = list(p.get(1))?;
    if values.len() != 4 {
        return Err(unsupported(
            "direct side requires two circles and two generator uses",
        ));
    }
    let mut uses = Vec::new();
    let mut ring_uses = [0; 2];
    let mut generator = None;
    let mut generator_directions = Vec::new();
    for value in values {
        let oriented = reference(Some(value))?;
        if !oriented_ids.insert(oriented) {
            return Err(unsupported("direct faces reuse an oriented-edge record"));
        }
        let (id, traversal) = r.oriented(oriented)?;
        let edge = spatial_edge(r, id)?;
        if let Some(i) = rings.iter().position(|(ring, _)| ring.id == id) {
            ring_uses[i] += 1;
            let expected = if i == 0 { 1. } else { -1. };
            if sign(traversal) * sign(edge.same_sense) * rings[i].1 != expected {
                return Err(unsupported(
                    "direct side circle orientation differs from its outward surface",
                ));
            }
        } else {
            if generator.is_some_and(|old| old != id) {
                return Err(unsupported("direct side contains different generators"));
            }
            generator = Some(id);
            generator_directions.push(traversal);
        }
        uses.push(if traversal {
            (edge.start, edge.end)
        } else {
            (edge.end, edge.start)
        });
    }
    if ring_uses != [1, 1]
        || generator_directions.len() != 2
        || generator_directions[0] == generator_directions[1]
        || (0..4).any(|i| uses[i].1 != uses[(i + 1) % 4].0)
    {
        return Err(unsupported(
            "direct side is not an oriented periodic rectangle",
        ));
    }
    let edge = spatial_edge(
        r,
        generator.ok_or_else(|| unsupported("no direct cylinder generator"))?,
    )?;
    let upward = if edge.start == rings[0].0.start && edge.end == rings[1].0.start {
        true
    } else if edge.start == rings[1].0.start && edge.end == rings[0].0.start {
        false
    } else {
        return Err(unsupported(
            "direct generator does not join the two cap vertices",
        ));
    };
    let p = r.named(edge.curve, "LINE", 3)?;
    let origin: P3 = r.vector(reference(p.get(1))?, "CARTESIAN_POINT", r.scale)?;
    let p = r.named(reference(p.get(2))?, "VECTOR", 3)?;
    if number(p.get(2))? <= 0. {
        return Err(unsupported("direct generator magnitude must be positive"));
    }
    let direction: P3 = r.vector(reference(p.get(1))?, "DIRECTION", 1.)?;
    let direction =
        normalize(direction).ok_or_else(|| invalid("invalid direct generator direction"))?;
    let expected = mul(cylinder.z, sign(upward) * sign(edge.same_sense));
    let offset = sub(origin, seam_points[0]);
    let level = dot(offset, cylinder.z);
    if length(sub(direction, expected)) > AXIS_TOLERANCE
        || level < -tolerance
        || level > height + tolerance
        || length(sub(offset, mul(cylinder.z, level))) > tolerance
    {
        return Err(unsupported(
            "direct line does not describe the shared cylinder generator",
        ));
    }
    for entity in r.file.entities() {
        if entity.type_name().is_some_and(geometric_type) && !r.consumed.contains(&entity.id) {
            return Err(unsupported(format!(
                "unconsumed direct cylinder geometry #{}",
                entity.id
            )));
        }
    }
    // Circle phase and plane reference-x axes do not change these complete
    // analytic surfaces. Tessellation keeps the cylinder's well-conditioned
    // declared frame; the proved generator may lie at any azimuth on it.
    let source_error = 8. * tolerance + 16. * AXIS_TOLERANCE * (radius + height);
    let mut loaded = cylinder_mesh(
        Frame {
            origin: bottom,
            frame_error: r.frame_error,
            ..cylinder
        },
        radius,
        height,
        r.scale,
        source_error,
        config,
    )?;
    let facet_bound = direct_packed_facet_bound(&loaded.mesh, cylinder, r.frame_error)?;
    if facet_bound > config.angular_deflection {
        return Err(unsupported(
            "direct cylinder packed facets exceed the requested angular budget",
        ));
    }
    loaded.diagnostics.insert(0, "Complete cylinder proved from two direct closed CIRCLE cap edges and two opposite uses of one shared LINE generator; cap axes, face senses, rim traversal and generator incidence checked in 3D; no PCurve assumption.".into());
    loaded.diagnostics.push(format!("Actual packed facet/vertex/analytic normal cone diameter bound {facet_bound:.9e} rad; outward interval cross/dot orientation and cone arithmetic includes the complete sector normal field."));
    Ok(loaded)
}

// Outward arithmetic for the exact exported f32 positions/normals. The source
// recognizer's separate geometric/conditioning reserves remain explicit.
#[derive(Clone, Copy)]
struct Interval {
    lo: f64,
    hi: f64,
}
impl Interval {
    fn exact(x: f64) -> Self {
        Self { lo: x, hi: x }
    }
    fn whole() -> Self {
        Self {
            lo: f64::NEG_INFINITY,
            hi: f64::INFINITY,
        }
    }
    fn finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi
    }
    fn add(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::whole();
        }
        Self {
            lo: (self.lo + b.lo).next_down(),
            hi: (self.hi + b.hi).next_up(),
        }
    }
    fn sub(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::whole();
        }
        Self {
            lo: (self.lo - b.hi).next_down(),
            hi: (self.hi - b.lo).next_up(),
        }
    }
    fn mul(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::whole();
        }
        let values = [
            self.lo * b.lo,
            self.lo * b.hi,
            self.hi * b.lo,
            self.hi * b.hi,
        ];
        if values.iter().any(|v| !v.is_finite()) {
            return Self::whole();
        }
        Self {
            lo: values.into_iter().fold(f64::INFINITY, f64::min).next_down(),
            hi: values
                .into_iter()
                .fold(f64::NEG_INFINITY, f64::max)
                .next_up(),
        }
    }
    fn square(self) -> Self {
        if !self.finite() {
            return Self::whole();
        }
        let low = if self.lo <= 0. && self.hi >= 0. {
            0.
        } else {
            self.lo.abs().min(self.hi.abs())
        };
        let high = self.lo.abs().max(self.hi.abs());
        Self {
            lo: (low * low).next_down().max(0.),
            hi: (high * high).next_up(),
        }
    }
    fn sqrt(self) -> Self {
        if !self.finite() || self.hi < 0. {
            return Self::whole();
        }
        Self {
            lo: self.lo.max(0.).sqrt().next_down().max(0.),
            hi: self.hi.sqrt().next_up(),
        }
    }
    fn div_positive(self, b: Self) -> Self {
        if !b.finite() || b.lo <= 0. {
            return Self::whole();
        }
        self.mul(Self {
            lo: (1. / b.hi).next_down(),
            hi: (1. / b.lo).next_up(),
        })
    }
}
type IV = [Interval; 3];
fn iexact(p: P3) -> IV {
    p.map(Interval::exact)
}
fn isub(a: IV, b: IV) -> IV {
    std::array::from_fn(|i| a[i].sub(b[i]))
}
fn idot(a: IV, b: IV) -> Interval {
    (0..3).fold(Interval::exact(0.), |s, i| s.add(a[i].mul(b[i])))
}
fn icross(a: IV, b: IV) -> IV {
    [
        a[1].mul(b[2]).sub(a[2].mul(b[1])),
        a[2].mul(b[0]).sub(a[0].mul(b[2])),
        a[0].mul(b[1]).sub(a[1].mul(b[0])),
    ]
}
fn inorm(a: IV) -> Interval {
    a.into_iter()
        .fold(Interval::exact(0.), |s, a| s.add(a.square()))
        .sqrt()
}

fn direct_packed_direction_bound(target: IV, direction: IV) -> Result<f64, FastPathError> {
    let d = idot(target, direction);
    if !d.finite() || d.lo <= 0. {
        return Err(unsupported(
            "direct packed cylinder facet/normal orientation cannot be interval-certified",
        ));
    }
    // Positive dot confines the angle below pi/2; atan(t) <= t avoids
    // assuming correctly rounded transcendental angle evaluation.
    let beta = inorm(icross(target, direction)).div_positive(Interval::exact(d.lo));
    if !beta.finite() {
        return Err(unsupported(
            "direct cylinder packed normal cone is nonfinite",
        ));
    }
    Ok(beta.hi)
}

fn direct_packed_facet_bound(
    mesh: &Mesh,
    frame: Frame,
    frame_error: f64,
) -> Result<f64, FastPathError> {
    let sectors = mesh.indices.len() / 12;
    let delta = TAU / sectors as f64;
    let delta_interval = Interval {
        lo: TAU.next_down(),
        hi: TAU.next_up(),
    }
    .div_positive(Interval::exact(sectors as f64));
    let y = cross(frame.z, frame.x);
    let source_angle = Interval::exact(8. * AXIS_TOLERANCE)
        .add(Interval::exact(8. * frame_error))
        .hi;
    let center_error = Interval::exact(source_angle)
        .add(Interval::exact(256. * f64::EPSILON))
        .hi;
    let mut maximum: f64 = 0.;
    let mut cached_target = None;
    let mut normal_bounds: [Option<([u32; 3], f64)>; 3] = [None; 3];
    for (index, triangle) in mesh.indices.chunks_exact(3).enumerate() {
        let points: [IV; 3] = std::array::from_fn(|i| {
            iexact(mesh.vertices[triangle[i] as usize].position.map(f64::from))
        });
        // Exported local f32 coordinates are exact; the common origin cancels.
        let facet = icross(isub(points[1], points[0]), isub(points[2], points[0]));
        let side = index % 4 < 2;
        let target = if side {
            let (s, c) = (delta * (index / 4) as f64 + delta * 0.5).sin_cos();
            add(mul(frame.x, c), mul(y, s))
        } else {
            mul(frame.z, if index % 4 == 2 { -1. } else { 1. })
        };
        // center_error is fixed within this call. Exact target bits therefore
        // identify the same interval inputs, preserving signed zero as well.
        let target_bits = target.map(f64::to_bits);
        if cached_target != Some(target_bits) {
            cached_target = Some(target_bits);
            normal_bounds.fill(None);
        }
        let target = target.map(|c| {
            Interval::exact(c).add(Interval {
                lo: -center_error,
                hi: center_error,
            })
        });
        let analytic_half = if side {
            delta_interval.mul(Interval::exact(0.5))
        } else {
            Interval::exact(0.)
        };
        let mut half = analytic_half.add(Interval::exact(source_angle)).hi;
        // Every facet remains checked first. Reuse only successful identical
        // vertex-normal inputs; full-cache misses are computed normally.
        half = half.max(direct_packed_direction_bound(target, facet)?);
        for &i in triangle {
            let normal = mesh.vertices[i as usize].normal;
            let bits = normal.map(f32::to_bits);
            let bound = match normal_bounds.iter().flatten().find(|(key, _)| *key == bits) {
                Some((_, bound)) => *bound,
                None => {
                    let bound =
                        direct_packed_direction_bound(target, iexact(normal.map(f64::from)))?;
                    if let Some(slot) = normal_bounds.iter_mut().find(|slot| slot.is_none()) {
                        *slot = Some((bits, bound));
                    }
                    bound
                }
            };
            half = half.max(bound);
        }
        // All analytic normals, packed vertex normals and the actual facet
        // direction lie in this common cone, so its diameter bounds each pair.
        maximum = maximum.max(Interval::exact(half).mul(Interval::exact(2.)).hi);
    }
    Ok(maximum)
}

fn cylinder_mesh(
    frame: Frame,
    radius: f64,
    height: f64,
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
            "requested cylinder accuracy is below source/coordinate precision",
        ));
    }
    // r*delta²/8 bounds the circular sagitta without cancellation near zero.
    let step = (8. * (budget / radius))
        .sqrt()
        .min(config.angular_deflection * 0.99 - 4. * frame.frame_error)
        .min(PI / 4.);
    if !step.is_finite() || step <= 0. {
        return Err(limit("requested cylinder subdivisions are too fine"));
    }
    let count = (TAU / step).ceil().max(8.);
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(limit("cylinder subdivisions exceed u32"));
    }
    let n = count as usize;
    let vertex_count = n
        .checked_mul(4)
        .and_then(|n| n.checked_add(2))
        .ok_or_else(|| limit("vertex count overflow"))?;
    let triangle_count = n
        .checked_mul(4)
        .ok_or_else(|| limit("triangle count overflow"))?;
    if vertex_count > config.max_vertices.min(u32::MAX as usize)
        || triangle_count > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(limit(format!(
            "cylinder requires {vertex_count} vertices and {triangle_count} triangles"
        )));
    }
    let mut points = reserve::<P3>(2 * n, 1)?;
    let mut radial = reserve::<P3>(n, 1)?;
    let y = cross(frame.z, frame.x);
    for i in 0..n {
        let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
        let normal = add(mul(frame.x, c), mul(y, s));
        radial.push(normal);
        points.push(add(frame.origin, mul(normal, radius)));
    }
    for i in 0..n {
        points.push(add(points[i], mul(frame.z, height)));
    }
    let mut positions = reserve::<f64>(vertex_count, 3)?;
    let mut normals = reserve::<f32>(vertex_count, 3)?;
    let mut colors = reserve::<f32>(vertex_count, 4)?;
    let mut indices = reserve::<u32>(triangle_count, 3)?;
    for ring in 0..4 {
        for i in 0..n {
            positions.extend(points[(ring % 2) * n + i]);
            let normal = if ring < 2 {
                radial[i]
            } else if ring == 2 {
                mul(frame.z, -1.)
            } else {
                frame.z
            };
            normals.extend(normal.map(|x| x as f32));
            colors.extend(crate::mesh::DEFAULT_COLOR_SRGB);
        }
    }
    for (point, normal) in [
        (frame.origin, mul(frame.z, -1.)),
        (add(frame.origin, mul(frame.z, height)), frame.z),
    ] {
        positions.extend(point);
        normals.extend(normal.map(|x| x as f32));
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
        let a = mesh.vertices[triangle[0] as usize].position.map(f64::from);
        let b = mesh.vertices[triangle[1] as usize].position.map(f64::from);
        let c = mesh.vertices[triangle[2] as usize].position.map(f64::from);
        if dot(
            cross(sub(b, a), sub(c, a)),
            mesh.vertices[triangle[0] as usize].normal.map(f64::from),
        ) <= 0.
        {
            return Err(unsupported(
                "coordinate precision collapses/reverses a cylinder triangle",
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
            "cylinder error budget cannot be certified after packing",
        ));
    }
    Ok(FastMesh{mesh,faces:3,solids:1,unit_scale_to_mm:scale,diagnostics:vec![format!("Canonical complete capped cylinder proved from shared circles and paired periodic seam; {n} shared rim samples, split GPU vertices retain sharp cap normals; conservative distance bound {distance_bound:.9e} mm including source agreement allowance {source_error:.9e} mm, within-face analytic-normal variation bound {angular_bound:.9e} rad; analytic area {:.12e} mm2, volume {:.12e} mm3",TAU*radius*(radius+height),PI*radius*radius*height)]})
}

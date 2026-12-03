//! Complete direct-3D rounded-rectangle prisms. No arbitrary trimmed surfaces.
#![forbid(unsafe_code)]
pub use crate::fast_cylinder::Config;
use crate::fast_planar::{
    connected_representations, length_scale, surface_colors_for, FastMesh, FastPathError,
};
use crate::mesh::{Mesh, DEFAULT_COLOR_SRGB};
use crate::part21::StepFile;
use crate::part21::source::EntitySource;
use crate::revolution::{self as rev, *};
use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, PI};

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
fn iadd(a: IV, b: IV) -> IV {
    std::array::from_fn(|i| a[i].add(b[i]))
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
fn packed_direction_bound(center: IV, direction: IV) -> Result<f64, FastPathError> {
    let d = idot(center, direction);
    if !d.finite() || d.lo <= 0. {
        return Err(no(
            "packed triangle/normal outward orientation is not interval-certified",
        ));
    }
    // Positive dot confines the angle below pi/2. atan(t)<=t avoids
    // an unspecified transcendental rounding assumption.
    let beta = inorm(icross(center, direction)).div_positive(Interval::exact(d.lo));
    if !beta.finite() {
        return Err(no("packed direction interval is nonfinite"));
    }
    Ok(beta.hi)
}

fn no(s: impl Into<String>) -> FastPathError {
    FastPathError::Unsupported(format!("rounded prism: {}", s.into()))
}
fn style_type(n: &str) -> bool {
    matches!(
        n,
        "STYLED_ITEM"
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
fn geometry(n: &str) -> bool {
    matches!(
        n,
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
            | "CYLINDRICAL_SURFACE"
            | "PLANE"
            | "CIRCLE"
            | "LINE"
            | "VECTOR"
    )
}
#[derive(Clone)]
struct Edge {
    vertices: [u64; 2],
    points: [P3; 2],
    same: bool,
    curve: Curve,
}
#[derive(Clone)]
enum Curve {
    Line { origin: P3, direction: P3 },
    Circle { frame: Frame, radius: f64 },
}
struct Face {
    id: u64,
    frame: Frame,
    radius: Option<f64>,
    forward: bool,
    edges: Vec<(u64, bool)>,
}
struct Proof {
    origin: P3,
    x: P3,
    y: P3,
    z: P3,
    a: f64,
    b: f64,
    radius: f64,
    depth: f64,
    faces: [u64; 10],
    colors: HashMap<u64, [f32; 4]>,
    base_color: [f32; 4],
    scale: f64,
    source_error: f64,
    source_angle: f64,
    frame_error: f64,
}
fn entity<'a>(file: &impl EntitySource<'a>, id: u64) -> Result<crate::part21::Entity<'a>, FastPathError> {
    file.entity(id).ok_or_else(|| no("missing source record"))
}
fn cyclic_equal(a: &[(u64, bool)], b: &[(u64, bool)]) -> bool {
    a.len() == b.len() && (0..a.len()).any(|k| (0..a.len()).all(|i| a[(i + k) % a.len()] == b[i]))
}
fn parse_edge<'a>(r: &mut Reader<'_, 'a, impl EntitySource<'a>>, id: u64) -> Result<Edge, FastPathError> {
    let p = r.named(id, "EDGE_CURVE", 5)?;
    let vertices = [reference(p.get(1))?, reference(p.get(2))?];
    if vertices[0] == vertices[1] {
        return Err(no("rounded boundaries require distinct endpoints"));
    }
    let points = [r.vertex(vertices[0])?, r.vertex(vertices[1])?];
    let same = boolean(p.get(4))?;
    let cid = reference(p.get(3))?;
    let curve = match entity(r.file, cid)?.type_name() {
        Some("LINE") => {
            let p = r.named(cid, "LINE", 3)?;
            let origin = r.vector(reference(p.get(1))?, "CARTESIAN_POINT", r.scale)?;
            let p = r.named(reference(p.get(2))?, "VECTOR", 3)?;
            if number(p.get(2))? <= 0. {
                return Err(no("line vector magnitude"));
            }
            let direction = normalize(r.vector(reference(p.get(1))?, "DIRECTION", 1.)?)
                .ok_or_else(|| no("line direction"))?;
            Curve::Line { origin, direction }
        }
        Some("CIRCLE") => {
            let p = r.named(cid, "CIRCLE", 3)?;
            let frame = r.frame(reference(p.get(1))?)?;
            let radius = number(p.get(2))? * r.scale;
            if !radius.is_finite() || radius <= 0. {
                return Err(no("circle radius"));
            }
            Curve::Circle { frame, radius }
        }
        _ => return Err(no("requires direct LINE and CIRCLE edges")),
    };
    Ok(Edge {
        vertices,
        points,
        same,
        curve,
    })
}
fn parse_face<'a>(
    r: &mut Reader<'_, 'a, impl EntitySource<'a>>,
    id: u64,
    edges: &mut HashMap<u64, Edge>,
    oriented: &mut HashSet<u64>,
) -> Result<Face, FastPathError> {
    let p = r.named(id, "ADVANCED_FACE", 4)?;
    let surface = reference(p.get(2))?;
    let forward = boolean(p.get(3))?;
    let bound = single(p.get(1), "rounded face needs exactly one outer bound")?;
    let name = entity(r.file, bound)?
        .type_name()
        .ok_or_else(|| no("complex bound"))?;
    if !matches!(name, "FACE_OUTER_BOUND" | "FACE_BOUND") {
        return Err(no("outer edge bound required"));
    }
    let p = r.named(bound, name, 3)?;
    let loop_id = reference(p.get(1))?;
    let bound_forward = boolean(p.get(2))?;
    let p = r.named(loop_id, "EDGE_LOOP", 2)?;
    let mut uses = Vec::new();
    for v in list(p.get(1))? {
        let oe = reference(Some(v))?;
        if !oriented.insert(oe) {
            return Err(no("repeated oriented edge record"));
        }
        let (eid, dir) = r.oriented(oe)?;
        if !edges.contains_key(&eid) {
            edges.insert(eid, parse_edge(r, eid)?);
        }
        uses.push((eid, dir));
    }
    if !bound_forward {
        uses.reverse();
        for (_, d) in &mut uses {
            *d = !*d;
        }
    }
    if !matches!(uses.len(), 4 | 8) {
        return Err(no("rounded face needs four or eight edges"));
    }
    for i in 0..uses.len() {
        let (eid, d) = uses[i];
        let (next, nd) = uses[(i + 1) % uses.len()];
        if edges[&eid].vertices[if d { 1 } else { 0 }]
            != edges[&next].vertices[if nd { 0 } else { 1 }]
        {
            return Err(no("face edge cycle is not connected"));
        }
    }
    let (frame, radius) = match entity(r.file, surface)?.type_name() {
        Some("PLANE") => {
            let p = r.named(surface, "PLANE", 2)?;
            (r.frame(reference(p.get(1))?)?, None)
        }
        Some("CYLINDRICAL_SURFACE") => {
            let p = r.named(surface, "CYLINDRICAL_SURFACE", 3)?;
            let radius = number(p.get(2))? * r.scale;
            (r.frame(reference(p.get(1))?)?, Some(radius))
        }
        _ => return Err(no("rounded prism requires planes/cylinders")),
    };
    Ok(Face {
        id,
        frame,
        radius,
        forward,
        edges: uses,
    })
}
fn appearance<'a>(
    file: &impl EntitySource<'a>,
    context: u64,
    targets: &HashSet<u64>,
) -> Result<HashMap<u64, [f32; 4]>, FastPathError> {
    let colors = surface_colors_for(file, |n| {
        matches!(n, "MANIFOLD_SOLID_BREP" | "ADVANCED_FACE")
    })?;
    if colors.keys().any(|id| !targets.contains(id)) {
        return Err(no("surface color targets another body"));
    }
    let mut seen = HashSet::new();
    let mut pending = Vec::new();
    for e in file.entities() {
        if e.type_name() == Some("STYLED_ITEM") {
            pending.push(e.id);
        } else if e.type_name() == Some("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION") {
            let p = arity(e, 3)?;
            if reference(p.get(2))? != context {
                return Err(no("presentation context differs from shape"));
            }
            seen.insert(e.id);
            for v in list(p.get(1))? {
                let id = reference(Some(v))?;
                if entity(file, id)?.type_name() != Some("STYLED_ITEM") {
                    return Err(no("presentation item is not a surface style"));
                }
                pending.push(id);
            }
        }
    }
    while let Some(id) = pending.pop() {
        if !seen.insert(id) {
            continue;
        }
        let e = entity(file, id)?;
        if !e.type_name().is_some_and(style_type) {
            return Err(no("appearance dependency is not a supported style"));
        }
        for r in e.references() {
            if !targets.contains(&r.id) {
                pending.push(r.id);
            }
        }
    }
    if file
        .entities()
        .any(|e| e.type_name().is_some_and(style_type) && !seen.contains(&e.id))
    {
        return Err(no("unaccounted appearance"));
    }
    Ok(colors)
}
fn prove<'a>(file: &impl EntitySource<'a>) -> Result<Proof, FastPathError> {
    let counts = file.type_histogram();
    if counts.get("ADVANCED_FACE") != Some(&10)
        || counts.get("CYLINDRICAL_SURFACE") != Some(&4)
        || counts.get("PLANE") != Some(&6)
    {
        return Err(no(
            "requires exactly ten faces: four cylinders and six planes",
        ));
    }
    for e in file.entities() {
        for c in e.components() {
            if !(geometry(c.name)
                || context_type(c.name)
                || metadata_type(c.name)
                || style_type(c.name))
            {
                return Err(no(format!("unsupported source type {}", c.name)));
            }
            if e.is_complex() && !context_type(c.name) {
                return Err(no("complex geometric/product encoding"));
            }
        }
    }
    file.validate_references().map_err(|e| no(e.to_string()))?;
    let roots: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("ADVANCED_BREP_SHAPE_REPRESENTATION"))
        .collect();
    if roots.len() != 1 {
        return Err(no("requires one direct representation"));
    }
    let context = connected_representations(file, &roots)?;
    let scale = length_scale(file, context)?;
    require_radians(file, context)?;
    let definitions: Vec<_> = file
        .entities()
        .filter(|e| e.type_name() == Some("SHAPE_DEFINITION_REPRESENTATION"))
        .collect();
    if definitions.len() != 1 || reference(arity(definitions[0], 2)?.get(1))? != roots[0].id {
        return Err(no("requires direct shape definition"));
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
    let mut placement = None;
    for v in list(p.get(1))? {
        let id = reference(Some(v))?;
        match entity(file, id)?.type_name() {
            Some("MANIFOLD_SOLID_BREP") if solid.is_none() => solid = Some(id),
            Some("AXIS2_PLACEMENT_3D") if placement.is_none() => placement = Some(id),
            _ => return Err(no("additional representation item")),
        }
    }
    if let Some(id) = placement {
        let f = r.frame(id)?;
        if f.origin != [0.; 3]
            || length(sub(f.x, [1., 0., 0.])) > 1e-12
            || length(sub(f.z, [0., 0., 1.])) > 1e-12
        {
            return Err(no("nonidentity representation frame"));
        }
    }
    let solid = solid.ok_or_else(|| no("missing solid"))?;
    let p = r.named(solid, "MANIFOLD_SOLID_BREP", 2)?;
    let p = r.named(reference(p.get(1))?, "CLOSED_SHELL", 2)?;
    let ids = list(p.get(1))?;
    if ids.len() != 10 {
        return Err(no("shell must list every ten faces"));
    }
    let mut edges = HashMap::new();
    let mut oriented = HashSet::new();
    let mut faces = Vec::new();
    let mut face_ids = HashSet::new();
    for v in ids {
        let id = reference(Some(v))?;
        if !face_ids.insert(id) {
            return Err(no("repeated shell face"));
        }
        faces.push(parse_face(&mut r, id, &mut edges, &mut oriented)?);
    }
    if edges.len() != 24 {
        return Err(no("requires exactly24 shared edges"));
    }
    let mut uses: HashMap<u64, Vec<bool>> = HashMap::new();
    for f in &faces {
        for &(e, d) in &f.edges {
            uses.entry(e).or_default().push(d);
        }
    }
    if uses.values().any(|v| v.len() != 2 || v[0] == v[1]) {
        return Err(no(
            "closed faces must use every edge twice in opposite directions",
        ));
    }
    let cylinders: Vec<_> = faces.iter().filter(|f| f.radius.is_some()).collect();
    if cylinders.len() != 4 || cylinders.iter().any(|f| !f.forward) {
        return Err(no("requires four outward cylindrical sides"));
    }
    let z = cylinders[0].frame.z;
    let base = cylinders[0].frame.origin;
    let radius = cylinders[0].radius.unwrap();
    if !radius.is_finite() || radius <= 0. {
        return Err(no("positive cylinder radius required"));
    }
    let caps: Vec<_> = faces
        .iter()
        .filter(|f| f.radius.is_none() && dot(f.frame.z, z).abs() > 1. - 1e-12)
        .collect();
    if caps.len() != 2 {
        return Err(no("requires two transverse cap planes"));
    }
    let mut caps = [caps[0], caps[1]];
    caps.sort_by(|a, b| {
        dot(sub(a.frame.origin, base), z).total_cmp(&dot(sub(b.frame.origin, base), z))
    });
    let lower = dot(sub(caps[0].frame.origin, base), z);
    let upper = dot(sub(caps[1].frame.origin, base), z);
    let depth = upper - lower;
    let first_line = caps[0]
        .edges
        .iter()
        .find_map(|(id, _)| matches!(edges[id].curve, Curve::Line { .. }).then_some(&edges[id]))
        .ok_or_else(|| no("cap needs straight edges"))?;
    let x = normalize(sub(first_line.points[1], first_line.points[0]))
        .ok_or_else(|| no("zero cap line"))?;
    let y = normalize(cross(z, x)).ok_or_else(|| no("cap line parallel to extrusion"))?;
    let x = normalize(cross(y, z)).ok_or_else(|| no("rounded frame"))?;
    let projected: Vec<_> = cylinders
        .iter()
        .map(|f| {
            [
                dot(sub(f.frame.origin, base), x),
                dot(sub(f.frame.origin, base), y),
            ]
        })
        .collect();
    let u0 = projected.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    let u1 = projected
        .iter()
        .map(|p| p[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let v0 = projected.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let v1 = projected
        .iter()
        .map(|p| p[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let a = (u1 - u0) * 0.5;
    let b = (v1 - v0) * 0.5;
    let feature = radius.min(depth).min(a).min(b);
    let extent = radius + a + b + depth;
    if !feature.is_finite() || feature <= 0. || !extent.is_finite() {
        return Err(no(
            "rounded rectangle has nonpositive straight span/radius/depth",
        ));
    }
    let magnitude = edges
        .values()
        .flat_map(|e| e.points)
        .chain(faces.iter().map(|f| f.frame.origin))
        .chain(edges.values().map(|e| match e.curve {
            Curve::Line { origin, .. } => origin,
            Curve::Circle { frame, .. } => frame.origin,
        }))
        .flatten()
        .map(f64::abs)
        .fold(0., f64::max);
    let tolerance = feature * 1e-10 + 512. * f64::EPSILON * (magnitude + extent + 1.);
    if tolerance > feature * 1e-5 {
        return Err(no("source precision is small relative to a feature"));
    }
    let angle_tolerance = 1e-10 + r.frame_error * 4.;
    let origin = add(
        base,
        add(mul(x, u0 + a), add(mul(y, v0 + b), mul(z, lower))),
    );
    let local = |p: P3| {
        let v = sub(p, origin);
        [dot(v, x), dot(v, y), dot(v, z)]
    };
    let world = |p: P3| add(origin, add(mul(x, p[0]), add(mul(y, p[1]), mul(z, p[2]))));
    let corners = [[a, b], [-a, b], [-a, -b], [a, -b]];
    let rim = [
        [a + radius, b],
        [a, b + radius],
        [-a, b + radius],
        [-a - radius, b],
        [-a - radius, -b],
        [-a, -b - radius],
        [a, -b - radius],
        [a + radius, -b],
    ];
    let mut slots = HashMap::new();
    let mut slot_ids = [None; 16];
    for e in edges.values() {
        for i in 0..2 {
            let id = e.vertices[i];
            let matches: Vec<_> = (0..16)
                .filter(|&s| {
                    length(sub(
                        e.points[i],
                        world([rim[s % 8][0], rim[s % 8][1], if s < 8 { 0. } else { depth }]),
                    )) <= tolerance
                })
                .collect();
            if matches.len() != 1 {
                return Err(no("source vertex is not one distinct rounded rim endpoint"));
            }
            let s = matches[0];
            if slots.insert(id, s).is_some_and(|old| old != s)
                || slot_ids[s].is_some_and(|old| old != id)
            {
                return Err(no("rim vertex identity is ambiguous"));
            }
            slot_ids[s] = Some(id);
        }
    }
    if slots.len() != 16 || slot_ids.iter().any(Option::is_none) {
        return Err(no("requires all16 distinct rim vertices"));
    }
    // Canonical edges0..7 lower rim,8..15 upper rim,16..23 vertical.
    let canonical: Vec<(usize, usize)> = (0..24)
        .map(|i| {
            if i < 16 {
                let level = i / 8 * 8;
                let j = i % 8;
                (level + j, level + (j + 1) % 8)
            } else {
                (i - 16, i - 8)
            }
        })
        .collect();
    let mut edge_map = HashMap::new();
    let mut key_ids = [None; 24];
    for (&id, e) in &edges {
        let (p, q) = (slots[&e.vertices[0]], slots[&e.vertices[1]]);
        let candidates: Vec<_> = canonical
            .iter()
            .enumerate()
            .filter_map(|(i, &(u, v))| ((p == u && q == v) || (p == v && q == u)).then_some(i))
            .collect();
        if candidates.len() != 1 {
            return Err(no("edge does not connect adjacent rounded endpoints"));
        }
        let key = candidates[0];
        if key_ids[key].replace(id).is_some() {
            return Err(no("two source edges represent one prism boundary"));
        }
        edge_map.insert(id, (key, p == canonical[key].0));
        match (&e.curve, key < 16 && key % 2 == 0) {
            (Curve::Circle { frame, radius: cr }, true) => {
                let corner = key % 8 / 2;
                let center = world([
                    corners[corner][0],
                    corners[corner][1],
                    if key < 8 { 0. } else { depth },
                ]);
                let u = sub(e.points[0], frame.origin);
                let v = sub(e.points[1], frame.origin);
                let sign = if e.same { 1. } else { -1. };
                if (*cr - radius).abs() > tolerance
                    || length(sub(frame.origin, center)) > tolerance
                    || length(cross(frame.z, z)) > angle_tolerance
                    || dot(cross(u, v), frame.z) * sign <= 0.
                    || dot(u, v).abs() > 4. * radius * tolerance
                    || dot(u, frame.z).abs() > tolerance
                    || dot(v, frame.z).abs() > tolerance
                {
                    return Err(no(
                        "circle does not encode the required outward quarter arc",
                    ));
                }
            }
            (
                Curve::Line {
                    origin: lo,
                    direction,
                },
                false,
            ) => {
                let delta = sub(e.points[1], e.points[0]);
                if length(cross(sub(e.points[0], *lo), *direction)) > tolerance
                    || length(cross(sub(e.points[1], *lo), *direction)) > tolerance
                    || dot(delta, *direction) * (if e.same { 1. } else { -1. }) <= 0.
                {
                    return Err(no("line geometry disagrees with oriented source endpoints"));
                }
            }
            _ => return Err(no("rounded arc/straight edge type mismatch")),
        }
    }
    if key_ids.iter().any(Option::is_none) {
        return Err(no("incomplete prism edge coverage"));
    }
    let key_ids = key_ids.map(Option::unwrap);
    let expected_loop = |vertices: &[usize]| -> Vec<(u64, bool)> {
        (0..vertices.len())
            .map(|i| {
                let (p, q) = (vertices[i], vertices[(i + 1) % vertices.len()]);
                let key = canonical
                    .iter()
                    .position(|&(u, v)| (p == u && q == v) || (p == v && q == u))
                    .unwrap();
                let eid = key_ids[key];
                (eid, slots[&edges[&eid].vertices[0]] == p)
            })
            .collect()
    };
    let mut face_slots = [None; 10];
    for f in &faces {
        let slot = if let Some(fr) = f.radius {
            let c = local(f.frame.origin);
            let matches: Vec<_> = corners
                .iter()
                .enumerate()
                .filter_map(|(k, p)| ((c[0] - p[0]).hypot(c[1] - p[1]) <= tolerance).then_some(k))
                .collect();
            if matches.len() != 1
                || (fr - radius).abs() > tolerance
                || length(cross(f.frame.z, z)) > angle_tolerance
            {
                return Err(no("cylinder is not one corner of the common rectangle"));
            }
            let corner = corners[matches[0]];
            // Validate the cylinder axis at both retained cap planes, rather
            // than extrapolating a small axis-angle tolerance from an arbitrary
            // reference section outside the solid.
            for level in [0., depth] {
                let t = (level - c[2]) / dot(f.frame.z, z);
                let actual = add(f.frame.origin, mul(f.frame.z, t));
                let expected = world([corner[0], corner[1], level]);
                if length(sub(actual, expected)) > tolerance {
                    return Err(no("cylinder axis misses a retained cap center"));
                }
            }
            2 + 2 * matches[0]
        } else if f.id == caps[0].id {
            0
        } else if f.id == caps[1].id {
            1
        } else {
            let n = mul(f.frame.z, if f.forward { 1. } else { -1. });
            let expected = [y, mul(x, -1.), mul(y, -1.), x];
            let matches: Vec<_> = expected
                .iter()
                .enumerate()
                .filter_map(|(k, &v)| (length(sub(v, n)) <= angle_tolerance).then_some(k))
                .collect();
            if matches.len() != 1 {
                return Err(no("plane is not one outward straight wall"));
            }
            3 + 2 * matches[0]
        };
        if face_slots[slot].replace(f.id).is_some() {
            return Err(no("duplicate canonical face"));
        }
        let verts = if slot == 0 {
            (0..8).rev().collect::<Vec<_>>()
        } else if slot == 1 {
            (8..16).collect()
        } else {
            let i = slot - 2;
            vec![i, (i + 1) % 8, (i + 1) % 8 + 8, i + 8]
        };
        if !cyclic_equal(&f.edges, &expected_loop(&verts)) {
            return Err(no(
                "face loop does not describe the complete outward canonical face",
            ));
        }
        if f.radius.is_none() {
            let expected = if slot == 0 {
                mul(z, -1.)
            } else if slot == 1 {
                z
            } else {
                [y, mul(x, -1.), mul(y, -1.), x][(slot - 3) / 2]
            };
            let n = mul(f.frame.z, if f.forward { 1. } else { -1. });
            if length(sub(n, expected)) > angle_tolerance {
                return Err(no("plane face orientation"));
            }
            for &v in &verts {
                let p = world([rim[v % 8][0], rim[v % 8][1], if v < 8 { 0. } else { depth }]);
                if dot(sub(p, f.frame.origin), f.frame.z).abs() > tolerance {
                    return Err(no("plane does not contain its complete boundary"));
                }
            }
        }
    }
    if face_slots.iter().any(Option::is_none) {
        return Err(no("not every cap/straight/cylindrical side is present"));
    }
    for e in file.entities() {
        if e.type_name().is_some_and(geometry) && !r.consumed.contains(&e.id) {
            return Err(no(format!("unconsumed geometry #{}", e.id)));
        }
    }
    let mut targets = face_ids;
    targets.insert(solid);
    let colors = appearance(file, context, &targets)?;
    let base_color = colors.get(&solid).copied().unwrap_or(DEFAULT_COLOR_SRGB);
    Ok(Proof {
        origin,
        x,
        y,
        z,
        a,
        b,
        radius,
        depth,
        faces: face_slots.map(Option::unwrap),
        colors,
        base_color,
        scale,
        source_error: 64. * tolerance + 8. * angle_tolerance * extent,
        source_angle: 64. * tolerance / feature + 8. * angle_tolerance,
        frame_error: r.frame_error,
    })
}

/// Prove all ten faces and twenty-four shared direct-3D edges before meshing.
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
        return Err(no(
            "positive finite deflections, angular at most pi required",
        ));
    }
    let proof = prove(file)?;
    mesh(proof, config)
}
fn mesh(p: Proof, config: Config) -> Result<FastMesh, FastPathError> {
    let extent = p.a + p.b + p.radius + p.depth;
    let coordinate_error =
        256. * f64::EPSILON * (length(p.origin) + extent + 1.) + 8. * p.frame_error * extent;
    let allowance = p.source_error + coordinate_error;
    let budget = config.linear_deflection * 0.8 - allowance;
    let angular_budget = config.angular_deflection * 0.8 - 2. * p.source_angle;
    if budget <= 0. || angular_budget <= 0. {
        return Err(no("requested accuracy below source/frame precision"));
    }
    let step = (8. * budget / p.radius)
        .sqrt()
        .min(angular_budget)
        .min(FRAC_PI_2 / 2.);
    let count = (FRAC_PI_2 / step).ceil().max(2.);
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(rev::limit("rounded subdivisions"));
    }
    let n = count as usize;
    let boundary = n
        .checked_mul(4)
        .and_then(|v| v.checked_add(4))
        .ok_or_else(|| rev::limit("rounded rim count"))?;
    let vc = boundary
        .checked_mul(6)
        .and_then(|v| v.checked_add(2))
        .ok_or_else(|| rev::limit("rounded vertex count"))?;
    let tc = boundary
        .checked_mul(4)
        .ok_or_else(|| rev::limit("rounded triangle count"))?;
    if vc > config.max_vertices.min(u32::MAX as usize)
        || tc > config.max_triangles.min(u32::MAX as usize)
    {
        return Err(rev::limit(format!(
            "rounded prism requires {vc} vertices/{tc} triangles"
        )));
    }
    let world = |v: P3| {
        add(
            p.origin,
            add(mul(p.x, v[0]), add(mul(p.y, v[1]), mul(p.z, v[2]))),
        )
    };
    let corners = [[p.a, p.b], [-p.a, p.b], [-p.a, -p.b], [p.a, -p.b]];
    let endpoints = [
        [p.a + p.radius, p.b],
        [p.a, p.b + p.radius],
        [-p.a, p.b + p.radius],
        [-p.a - p.radius, p.b],
        [-p.a - p.radius, -p.b],
        [-p.a, -p.b - p.radius],
        [p.a, -p.b - p.radius],
        [p.a + p.radius, -p.b],
    ];
    let mut ring = Vec::with_capacity(boundary);
    let mut segments = Vec::with_capacity(boundary);
    for k in 0..4 {
        for j in 0..=n {
            let (xy, radial) = if j == 0 {
                let xy = endpoints[2 * k];
                (
                    xy,
                    [
                        (xy[0] - corners[k][0]) / p.radius,
                        (xy[1] - corners[k][1]) / p.radius,
                    ],
                )
            } else if j == n {
                let xy = endpoints[2 * k + 1];
                (
                    xy,
                    [
                        (xy[0] - corners[k][0]) / p.radius,
                        (xy[1] - corners[k][1]) / p.radius,
                    ],
                )
            } else {
                let theta = (k as f64 + j as f64 / n as f64) * FRAC_PI_2;
                let (s, c) = theta.sin_cos();
                (
                    [corners[k][0] + p.radius * c, corners[k][1] + p.radius * s],
                    [c, s],
                )
            };
            ring.push((
                world([xy[0], xy[1], 0.]),
                world([xy[0], xy[1], p.depth]),
                add(mul(p.x, radial[0]), mul(p.y, radial[1])),
            ));
            segments.push(if j < n { 2 + 2 * k } else { 3 + 2 * k });
        }
    }
    let mut positions = reserve::<f64>(vc, 3)?;
    let mut normals = reserve::<f32>(vc, 3)?;
    let mut colors = reserve::<f32>(vc, 4)?;
    let mut indices = reserve::<u32>(tc, 3)?;
    let mut cones = Vec::with_capacity(tc);
    let delta = FRAC_PI_2 / n as f64;
    for i in 0..boundary {
        let next = (i + 1) % boundary;
        let slot = segments[i];
        let curved = slot % 2 == 0;
        let expected = if curved {
            normalize(add(ring[i].2, ring[next].2)).ok_or_else(|| no("radial normal"))?
        } else {
            [p.y, mul(p.x, -1.), mul(p.y, -1.), p.x][(slot - 3) / 2]
        };
        let color = p
            .colors
            .get(&p.faces[slot])
            .copied()
            .unwrap_or(p.base_color);
        let start = (positions.len() / 3) as u32;
        for (point, normal) in [
            (ring[i].0, if curved { ring[i].2 } else { expected }),
            (ring[next].0, if curved { ring[next].2 } else { expected }),
            (ring[next].1, if curved { ring[next].2 } else { expected }),
            (ring[i].1, if curved { ring[i].2 } else { expected }),
        ] {
            positions.extend(point);
            normals.extend(normal.map(|x| x as f32));
            colors.extend(color);
        }
        indices.extend([start, start + 1, start + 2, start, start + 2, start + 3]);
        cones.extend([(expected, if curved { delta * 0.5 } else { 0. }); 2]);
    }
    for cap in 0..2 {
        let normal = mul(p.z, if cap == 0 { -1. } else { 1. });
        let color = p.colors.get(&p.faces[cap]).copied().unwrap_or(p.base_color);
        let start = (positions.len() / 3) as u32;
        for &(a, b, _) in &ring {
            positions.extend(if cap == 0 { a } else { b });
            normals.extend(normal.map(|v| v as f32));
            colors.extend(color);
        }
        let center = (positions.len() / 3) as u32;
        positions.extend(world([0., 0., if cap == 0 { 0. } else { p.depth }]));
        normals.extend(normal.map(|v| v as f32));
        colors.extend(color);
        for i in 0..boundary {
            let a = start + i as u32;
            let b = start + ((i + 1) % boundary) as u32;
            indices.extend(if cap == 0 {
                [center, b, a]
            } else {
                [center, a, b]
            });
            cones.push((normal, 0.));
        }
    }
    let mesh =
        Mesh::from_world(&positions, &normals, &colors, &indices).map_err(|e| no(e.to_string()))?;
    let delta_interval = Interval {
        lo: FRAC_PI_2.next_down(),
        hi: FRAC_PI_2.next_up(),
    }
    .div_positive(Interval::exact(n as f64));
    let mut angle_bound = 0f64;
    let center_error = Interval::exact(p.source_angle)
        .add(Interval::exact(256. * f64::EPSILON))
        .hi;
    let mut cached_center = None;
    let mut normal_bounds: [Option<([u32; 3], f64)>; 4] = [None; 4];
    for (tri, (center, analytic_half)) in mesh.indices.chunks_exact(3).zip(cones) {
        // center_error is fixed for this mesh. Exact center bits therefore
        // identify the same interval; signed zero remains distinct.
        let center_bits = center.map(f64::to_bits);
        if cached_center != Some(center_bits) {
            cached_center = Some(center_bits);
            normal_bounds.fill(None);
        }
        let center = center.map(|c| {
            Interval::exact(c).add(Interval {
                lo: -center_error,
                hi: center_error,
            })
        });
        let points: [IV; 3] =
            std::array::from_fn(|i| iexact(mesh.vertices[tri[i] as usize].position.map(f64::from)));
        // Local f32 values are exact real coordinates; common origin cancels.
        let facet = icross(isub(points[1], points[0]), isub(points[2], points[0]));
        let analytic_half = if analytic_half > 0. {
            delta_interval.mul(Interval::exact(0.5))
        } else {
            Interval::exact(0.)
        };
        let mut half = analytic_half.add(Interval::exact(p.source_angle)).hi;
        // Every actual facet is checked first, even when its vertex normals
        // repeat. Only successful identical-input normal bounds are reused.
        half = half.max(packed_direction_bound(center, facet)?);
        for &i in tri {
            let normal = mesh.vertices[i as usize].normal;
            let bits = normal.map(f32::to_bits);
            let bound = match normal_bounds.iter().flatten().find(|(key, _)| *key == bits) {
                Some((_, bound)) => *bound,
                None => {
                    let bound = packed_direction_bound(center, iexact(normal.map(f64::from)))?;
                    if let Some(slot) = normal_bounds.iter_mut().find(|slot| slot.is_none()) {
                        *slot = Some((bits, bound));
                    }
                    bound
                }
            };
            half = half.max(bound);
        }
        angle_bound = angle_bound.max(Interval::exact(half).mul(Interval::exact(2.)).hi);
    }
    let mut packing_error = 0f64;
    for (source, vertex) in positions.chunks_exact(3).zip(&mesh.vertices) {
        let source = iexact([source[0], source[1], source[2]]);
        let exported = iadd(iexact(mesh.origin), iexact(vertex.position.map(f64::from)));
        packing_error = packing_error.max(inorm(isub(source, exported)).hi);
    }
    let distance = Interval::exact(p.radius)
        .mul(delta_interval.square())
        .div_positive(Interval::exact(8.))
        .add(Interval::exact(p.source_error))
        .add(Interval::exact(coordinate_error))
        .add(Interval::exact(packing_error))
        .hi;
    if !distance.is_finite() || !angle_bound.is_finite() {
        return Err(no("rounded quality enclosure is nonfinite"));
    }
    if distance > config.linear_deflection || angle_bound > config.angular_deflection {
        return Err(no(
            "actual packed facet/position exceeds reserved quality budget",
        ));
    }
    let width = 2. * (p.a + p.radius);
    let height = 2. * (p.b + p.radius);
    let area = width * height - (4. - PI) * p.radius * p.radius;
    let perimeter = 2. * (width + height - 4. * p.radius) + 2. * PI * p.radius;
    Ok(FastMesh{mesh,faces:10,solids:1,unit_scale_to_mm:p.scale,diagnostics:vec![format!("Complete rounded-rectangle prism: all10faces/24edges proved from direct3D curves; {n} subdivisions per quarter arc; conservative distance bound {distance:.12e} mm, within-cell analytic/packed-vertex/facet normal diameter {angle_bound:.12e} rad; source allowance {:.12e} mm; analytic area {:.12e} mm2, volume {:.12e} mm3",p.source_error,2.*area+perimeter*p.depth,area*p.depth)]})
}

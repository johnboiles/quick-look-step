//! Complete natural bicubic sheets with conservative interval bounds.
//! Rational sheets require positive weights and a constant boundary weight ring.
//! No interior knots, arbitrary trims, assemblies or partial coverage.
#![forbid(unsafe_code)]
pub use crate::fast_analytic::Config;
use crate::fast_planar::{
    connected_representations, length_scale, surface_colors_for, FastMesh, FastPathError,
};
use crate::mesh::{Mesh, DEFAULT_COLOR_SRGB};
use crate::part21::{Aggregate, StepFile, Value};
use std::collections::HashSet;
type P3 = [f64; 3];
type Net = [[P3; 4]; 4];
type V3 = [Interval; 3];
type INet = [[V3; 4]; 4];
type Weights = [[f64; 4]; 4];
type WNet = [[Interval; 4]; 4];
const MAX_DEPTH: usize = 10;

#[derive(Debug)]
pub struct BezierMesh {
    pub model: FastMesh,
    pub rational: bool,
    pub surface_models: usize,
    pub open_shells: usize,
    pub closed_shells: usize,
    pub source_boundary_edges: usize,
    pub tessellated_boundary_segments: usize,
    pub cells_per_axis: usize,
    /// Whole-patch same-parameter distance bound including coordinate packing.
    pub distance_bound_mm: f64,
    /// Diameter bound for analytic normals, packed vertex normals and actual
    /// packed triangle facet normals within each parameter cell.
    pub normal_diameter_bound_rad: f64,
}
fn unsupported(s: impl Into<String>) -> FastPathError {
    FastPathError::Unsupported(format!("bicubic sheet: {}", s.into()))
}
fn invalid(s: impl Into<String>) -> FastPathError {
    FastPathError::Invalid(format!("bicubic sheet: {}", s.into()))
}
fn limit(s: impl Into<String>) -> FastPathError {
    FastPathError::Limit(format!("bicubic sheet: {}", s.into()))
}
fn reference(v: Option<Value<'_>>) -> Result<u64, FastPathError> {
    v.and_then(|v| v.as_reference())
        .ok_or_else(|| invalid("expected reference"))
}
fn list(v: Option<Value<'_>>) -> Result<Aggregate<'_>, FastPathError> {
    v.and_then(|v| v.as_aggregate())
        .ok_or_else(|| invalid("expected aggregate"))
}
fn number(v: Option<Value<'_>>) -> Result<f64, FastPathError> {
    v.and_then(|v| v.as_f64())
        .ok_or_else(|| invalid("expected finite number"))
}
fn boolean(v: Option<Value<'_>>) -> Result<bool, FastPathError> {
    v.and_then(|v| v.as_bool())
        .ok_or_else(|| invalid("expected boolean"))
}
fn one(v: Option<Value<'_>>) -> Result<u64, FastPathError> {
    let a = list(v)?
        .array::<1>()
        .ok_or_else(|| unsupported("expected exactly one item"))?;
    reference(Some(a[0]))
}
fn geometric(name: &str) -> bool {
    matches!(
        name,
        "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
            | "SHAPE_REPRESENTATION"
            | "SHELL_BASED_SURFACE_MODEL"
            | "OPEN_SHELL"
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
            | "SURFACE_CURVE"
            | "B_SPLINE_CURVE_WITH_KNOTS"
            | "B_SPLINE_SURFACE_WITH_KNOTS"
            | "PCURVE"
            | "DEFINITIONAL_REPRESENTATION"
            | "LINE"
            | "VECTOR"
    )
}
fn appearance(name: &str) -> bool {
    matches!(
        name,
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
            | "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION"
    )
}
fn rational_surface(e: crate::part21::Entity<'_>) -> bool {
    e.is_complex()
        && e.components()
            .any(|c| c.name == "RATIONAL_B_SPLINE_SURFACE")
}
fn rational_component(name: &str) -> bool {
    matches!(
        name,
        "BOUNDED_SURFACE"
            | "B_SPLINE_SURFACE"
            | "B_SPLINE_SURFACE_WITH_KNOTS"
            | "GEOMETRIC_REPRESENTATION_ITEM"
            | "RATIONAL_B_SPLINE_SURFACE"
            | "REPRESENTATION_ITEM"
            | "SURFACE"
    )
}
struct Reader<'s, 'a> {
    file: &'s StepFile<'a>,
    consumed: HashSet<u64>,
}
impl<'a> Reader<'_, 'a> {
    fn named<const N: usize>(
        &mut self,
        id: u64,
        name: &str,
    ) -> Result<[Value<'a>; N], FastPathError> {
        let e = self
            .file
            .entity(id)
            .ok_or_else(|| invalid(format!("missing #{id}")))?;
        if e.type_name() != Some(name) {
            return Err(unsupported(format!("#{id} requires {name}")));
        }
        let p = e
            .parameters()
            .and_then(|p| p.array())
            .ok_or_else(|| unsupported(format!("#{id} unexpected arity")))?;
        if N > 0 && !p[0].as_string().is_some() {
            return Err(invalid(format!("#{id} name is not a string")));
        }
        self.consumed.insert(id);
        Ok(p)
    }
    fn vector<const N: usize>(&mut self, id: u64, name: &str) -> Result<[f64; N], FastPathError> {
        let p = self.named::<2>(id, name)?;
        let a = list(Some(p[1]))?
            .array::<N>()
            .ok_or_else(|| unsupported("coordinate dimension"))?;
        let mut out = [0.; N];
        for (i, v) in a.into_iter().enumerate() {
            out[i] = number(Some(v))?;
        }
        Ok(out)
    }
    fn point(&mut self, id: u64) -> Result<P3, FastPathError> {
        self.vector(id, "CARTESIAN_POINT")
    }
    fn vertex(&mut self, id: u64) -> Result<P3, FastPathError> {
        let p = self.named::<2>(id, "VERTEX_POINT")?;
        self.point(reference(Some(p[1]))?)
    }
    fn identity_axis(&mut self, id: u64) -> Result<(), FastPathError> {
        let p = self.named::<4>(id, "AXIS2_PLACEMENT_3D")?;
        if self.point(reference(Some(p[1]))?)? != [0.; 3] {
            return Err(unsupported("nonidentity representation frame"));
        }
        for (v, expected) in [(p[2], [0., 0., 1.]), (p[3], [1., 0., 0.])] {
            if !v.is_omitted() && self.vector::<3>(reference(Some(v))?, "DIRECTION")? != expected {
                return Err(unsupported("nonidentity representation directions"));
            }
        }
        Ok(())
    }
    fn parametric_context(&mut self, id: u64) -> Result<(), FastPathError> {
        let e = self
            .file
            .entity(id)
            .ok_or_else(|| invalid("missing PCURVE context"))?;
        let mut names = HashSet::new();
        for c in e.components() {
            if !names.insert(c.name) {
                return Err(unsupported("repeated parametric context component"));
            }
            match c.name {
                "GEOMETRIC_REPRESENTATION_CONTEXT" => {
                    let p = c
                        .parameters
                        .array::<1>()
                        .ok_or_else(|| unsupported("parametric dimension arity"))?;
                    if number(Some(p[0]))? != 2. {
                        return Err(unsupported("PCURVE context is not 2D"));
                    }
                }
                "PARAMETRIC_REPRESENTATION_CONTEXT" => {
                    if !c.parameters.is_empty() {
                        return Err(unsupported("parametric context arity"));
                    }
                }
                "REPRESENTATION_CONTEXT" => {
                    let p = c
                        .parameters
                        .array::<2>()
                        .ok_or_else(|| unsupported("parametric context names"))?;
                    if p.iter().any(|v| v.as_string().is_none()) {
                        return Err(unsupported("parametric context names"));
                    }
                }
                _ => return Err(unsupported("PCURVE context carries unsupported components")),
            }
        }
        if names.len() != 3 {
            return Err(unsupported("incomplete PCURVE context"));
        }
        self.consumed.insert(id);
        Ok(())
    }
    fn pcurve(
        &mut self,
        id: u64,
        surface: u64,
        start: [f64; 2],
        direction: [f64; 2],
    ) -> Result<(), FastPathError> {
        let p = self.named::<3>(id, "PCURVE")?;
        if reference(Some(p[1]))? != surface {
            return Err(unsupported("boundary PCURVE refers to another surface"));
        }
        let d = self.named::<3>(reference(Some(p[2]))?, "DEFINITIONAL_REPRESENTATION")?;
        self.parametric_context(reference(Some(d[2]))?)?;
        let l = self.named::<3>(one(Some(d[1]))?, "LINE")?;
        if self.vector::<2>(reference(Some(l[1]))?, "CARTESIAN_POINT")? != start {
            return Err(unsupported("PCURVE does not begin at natural corner"));
        }
        let v = self.named::<3>(reference(Some(l[2]))?, "VECTOR")?;
        if number(Some(v[2]))? != 1.
            || self.vector::<2>(reference(Some(v[1]))?, "DIRECTION")? != direction
        {
            return Err(unsupported("PCURVE is not canonical natural boundary"));
        }
        Ok(())
    }
    fn spline_curve(&mut self, id: u64) -> Result<[P3; 4], FastPathError> {
        let p = self.named::<9>(id, "B_SPLINE_CURVE_WITH_KNOTS")?;
        if number(Some(p[1]))? != 3.
            || p[3].as_enum() != Some("UNSPECIFIED")
            || boolean(Some(p[4]))?
            || boolean(Some(p[5]))?
        {
            return Err(unsupported(
                "boundary is not an open cubic polynomial curve",
            ));
        }
        clamped(p[6], p[7])?;
        if !matches!(
            p[8].as_enum(),
            Some("PIECEWISE_BEZIER_KNOTS" | "UNSPECIFIED" | "QUASI_UNIFORM_KNOTS")
        ) {
            return Err(unsupported("unsupported boundary knot type"));
        }
        let ids = list(Some(p[2]))?
            .array::<4>()
            .ok_or_else(|| unsupported("boundary requires four controls"))?;
        let mut out = [[0.; 3]; 4];
        for (i, v) in ids.into_iter().enumerate() {
            out[i] = self.point(reference(Some(v))?)?
        }
        Ok(out)
    }
    fn polynomial_patch(&mut self, id: u64) -> Result<Net, FastPathError> {
        let p = self.named::<13>(id, "B_SPLINE_SURFACE_WITH_KNOTS")?;
        if number(Some(p[1]))? != 3.
            || number(Some(p[2]))? != 3.
            || p[4].as_enum() != Some("UNSPECIFIED")
            || boolean(Some(p[5]))?
            || boolean(Some(p[6]))?
            || boolean(Some(p[7]))?
        {
            return Err(unsupported(
                "surface is not an open polynomial bicubic patch",
            ));
        }
        clamped(p[8], p[10])?;
        clamped(p[9], p[11])?;
        if !matches!(
            p[12].as_enum(),
            Some("PIECEWISE_BEZIER_KNOTS" | "UNSPECIFIED" | "QUASI_UNIFORM_KNOTS")
        ) {
            return Err(unsupported("unsupported surface knot type"));
        }
        let rows = list(Some(p[3]))?
            .array::<4>()
            .ok_or_else(|| unsupported("surface requires four control rows"))?;
        let mut net = [[[0.; 3]; 4]; 4];
        for (i, row) in rows.into_iter().enumerate() {
            let ids = list(Some(row))?
                .array::<4>()
                .ok_or_else(|| unsupported("surface requires four control columns"))?;
            for (j, v) in ids.into_iter().enumerate() {
                net[i][j] = self.point(reference(Some(v))?)?
            }
        }
        Ok(net)
    }
    fn patch(&mut self, id: u64) -> Result<(Net, Option<Weights>), FastPathError> {
        let e = self
            .file
            .entity(id)
            .ok_or_else(|| invalid("missing surface"))?;
        if !rational_surface(e) {
            return self.polynomial_patch(id).map(|net| (net, None));
        }
        let components: Vec<_> = e.components().collect();
        let names: HashSet<_> = components.iter().map(|c| c.name).collect();
        if components.len() != 7
            || names.len() != 7
            || names.iter().any(|name| !rational_component(name))
        {
            return Err(unsupported("rational surface component set"));
        }
        let parameters = |name: &str| {
            components
                .iter()
                .find(|c| c.name == name)
                .unwrap()
                .parameters
        };
        for name in [
            "BOUNDED_SURFACE",
            "GEOMETRIC_REPRESENTATION_ITEM",
            "SURFACE",
        ] {
            if !parameters(name).is_empty() {
                return Err(unsupported("rational marker component arity"));
            }
        }
        let name = parameters("REPRESENTATION_ITEM")
            .array::<1>()
            .ok_or_else(|| unsupported("rational representation-item arity"))?;
        if name[0].as_string().is_none() {
            return Err(invalid("rational surface name"));
        }
        let p = parameters("B_SPLINE_SURFACE")
            .array::<7>()
            .ok_or_else(|| unsupported("rational surface arity"))?;
        if number(Some(p[0]))? != 3.
            || number(Some(p[1]))? != 3.
            || p[3].as_enum() != Some("UNSPECIFIED")
            || boolean(Some(p[4]))?
            || boolean(Some(p[5]))?
            || boolean(Some(p[6]))?
        {
            return Err(unsupported("rational surface is not an open bicubic patch"));
        }
        let k = parameters("B_SPLINE_SURFACE_WITH_KNOTS")
            .array::<5>()
            .ok_or_else(|| unsupported("rational knot arity"))?;
        clamped(k[0], k[2])?;
        clamped(k[1], k[3])?;
        if !matches!(
            k[4].as_enum(),
            Some("PIECEWISE_BEZIER_KNOTS" | "UNSPECIFIED" | "QUASI_UNIFORM_KNOTS")
        ) {
            return Err(unsupported("rational knot type"));
        }
        let rows = list(Some(p[2]))?
            .array::<4>()
            .ok_or_else(|| unsupported("rational control rows"))?;
        let mut net = [[[0.; 3]; 4]; 4];
        for (i, row) in rows.into_iter().enumerate() {
            let points = list(Some(row))?
                .array::<4>()
                .ok_or_else(|| unsupported("rational control columns"))?;
            for (j, point) in points.into_iter().enumerate() {
                net[i][j] = self.point(reference(Some(point))?)?;
            }
        }
        let w = parameters("RATIONAL_B_SPLINE_SURFACE")
            .array::<1>()
            .ok_or_else(|| unsupported("rational weights arity"))?;
        let rows = list(Some(w[0]))?
            .array::<4>()
            .ok_or_else(|| unsupported("rational weight rows"))?;
        let mut weights = [[0.; 4]; 4];
        for (i, row) in rows.into_iter().enumerate() {
            let values = list(Some(row))?
                .array::<4>()
                .ok_or_else(|| unsupported("rational weight columns"))?;
            for (j, value) in values.into_iter().enumerate() {
                weights[i][j] = number(Some(value))?;
                if weights[i][j] <= 0. {
                    return Err(unsupported("rational weights must be positive"));
                }
            }
        }
        for i in 0..4 {
            for j in 0..4 {
                if (i == 0 || i == 3 || j == 0 || j == 3) && weights[i][j] != weights[0][0] {
                    return Err(unsupported(
                        "rational boundary weights are not one constant ring",
                    ));
                }
            }
        }
        self.consumed.insert(id);
        Ok((net, Some(weights)))
    }
    fn boundary(&mut self, face: u64, surface: u64, net: &Net) -> Result<bool, FastPathError> {
        let f = self.named::<4>(face, "ADVANCED_FACE")?;
        if reference(Some(f[2]))? != surface {
            return Err(unsupported("face surface mismatch"));
        }
        let forward = boolean(Some(f[3]))?;
        let bound = one(Some(f[1]))?;
        let kind = self
            .file
            .entity(bound)
            .and_then(|e| e.type_name())
            .ok_or_else(|| unsupported("complex face bound"))?;
        if !matches!(kind, "FACE_BOUND" | "FACE_OUTER_BOUND") {
            return Err(unsupported("unsupported face bound"));
        }
        let b = self.named::<3>(bound, kind)?;
        let bound_forward = boolean(Some(b[2]))?;
        let l = self.named::<2>(reference(Some(b[1]))?, "EDGE_LOOP")?;
        let members = list(Some(l[1]))?
            .array::<4>()
            .ok_or_else(|| unsupported("natural rectangle requires four edges"))?;
        let rows = [
            net[0],
            net[3],
            std::array::from_fn(|i| net[i][0]),
            std::array::from_fn(|i| net[i][3]),
        ];
        let starts = [[0., 0.], [1., 0.], [0., 0.], [0., 1.]];
        let ends = [[0., 1.], [1., 1.], [1., 0.], [1., 1.]];
        let mut used = HashSet::new();
        let mut edges = HashSet::new();
        let mut vertices = HashSet::new();
        let mut cycle = Vec::new();
        for oe in members {
            let p = self.named::<5>(reference(Some(oe))?, "ORIENTED_EDGE")?;
            if !p[1].is_derived() || !p[2].is_derived() {
                return Err(unsupported("explicit oriented-edge endpoints"));
            }
            let edge_id = reference(Some(p[3]))?;
            if !edges.insert(edge_id) {
                return Err(unsupported("repeated natural boundary edge"));
            }
            let orient = boolean(Some(p[4]))?;
            let e = self.named::<5>(edge_id, "EDGE_CURVE")?;
            let a_id = reference(Some(e[1]))?;
            let b_id = reference(Some(e[2]))?;
            vertices.insert(a_id);
            vertices.insert(b_id);
            let a = self.vertex(a_id)?;
            let b = self.vertex(b_id)?;
            let same = boolean(Some(e[4]))?;
            let s = self.named::<4>(reference(Some(e[3]))?, "SURFACE_CURVE")?;
            if s[3].as_enum() != Some("PCURVE_S1") {
                return Err(unsupported(
                    "boundary master representation is not its PCURVE",
                ));
            }
            let curve = self.spline_curve(reference(Some(s[1]))?)?;
            let candidates: Vec<_> = rows
                .iter()
                .enumerate()
                .flat_map(|(i, row)| {
                    [
                        (i, false, *row),
                        (i, true, std::array::from_fn(|j| row[3 - j])),
                    ]
                })
                .filter(|(_, _, r)| *r == curve)
                .collect();
            if candidates.len() != 1 {
                return Err(unsupported(
                    "boundary control net does not uniquely equal a natural surface row/column",
                ));
            }
            let (side, reverse, _) = candidates[0];
            if !used.insert(side) {
                return Err(unsupported("natural side repeated"));
            }
            let (mut uv_a, mut uv_b) = (starts[side], ends[side]);
            if reverse {
                std::mem::swap(&mut uv_a, &mut uv_b)
            }
            self.pcurve(
                one(Some(s[2]))?,
                surface,
                uv_a,
                std::array::from_fn(|i| uv_b[i] - uv_a[i]),
            )?;
            if (a, b)
                != if same {
                    (curve[0], curve[3])
                } else {
                    (curve[3], curve[0])
                }
            {
                return Err(unsupported(
                    "edge vertices do not exactly match curve endpoints",
                ));
            }
            // A strictly monotone projection along the chord gives unique
            // endpoint parameters on this complete polynomial boundary curve.
            let chord = vsub(exact(curve[3]), exact(curve[0]));
            for pair in curve.windows(2) {
                if dot_i(vsub(exact(pair[1]), exact(pair[0])), chord).lo <= 0. {
                    return Err(unsupported(
                        "boundary endpoint parameterization is not proved monotone",
                    ));
                }
            }
            if !same {
                std::mem::swap(&mut uv_a, &mut uv_b)
            }
            let (mut from, mut to) = (a_id, b_id);
            if !orient {
                std::mem::swap(&mut from, &mut to);
                std::mem::swap(&mut uv_a, &mut uv_b)
            }
            cycle.push((from, to, uv_a, uv_b));
        }
        if used.len() != 4 || vertices.len() != 4 {
            return Err(unsupported("natural boundary has unexpected vertices"));
        }
        let mut twice_area = 0.;
        for i in 0..4 {
            let edge = cycle[i];
            let next = cycle[(i + 1) % 4];
            if edge.1 != next.0 || edge.3 != next.2 {
                return Err(unsupported("natural boundary is not one connected cycle"));
            }
            twice_area += edge.2[0] * edge.3[1] - edge.2[1] * edge.3[0];
        }
        if !bound_forward {
            twice_area = -twice_area
        }
        if twice_area != if forward { 2. } else { -2. } {
            return Err(unsupported(
                "face and parameter-boundary orientations disagree",
            ));
        }
        Ok(forward)
    }
}
fn clamped(mults: Value<'_>, knots: Value<'_>) -> Result<(), FastPathError> {
    let m = list(Some(mults))?
        .array::<2>()
        .ok_or_else(|| unsupported("interior knots"))?;
    let k = list(Some(knots))?
        .array::<2>()
        .ok_or_else(|| unsupported("interior knots"))?;
    if number(Some(m[0]))? != 4.
        || number(Some(m[1]))? != 4.
        || number(Some(k[0]))? != 0.
        || number(Some(k[1]))? != 1.
    {
        return Err(unsupported("requires clamped cubic [0,1] natural domain"));
    }
    Ok(())
}

/// A closed interval; every arithmetic endpoint is expanded outward by one ULP.
/// Nonfinite enclosures fail acceptance, rather than becoming a quality claim.
#[derive(Clone, Copy, Debug)]
struct Interval {
    lo: f64,
    hi: f64,
}
impl Interval {
    fn exact(x: f64) -> Self {
        Self { lo: x, hi: x }
    }
    fn parsed(x: f64) -> Self {
        Self {
            lo: x.next_down(),
            hi: x.next_up(),
        }
    }
    fn whole() -> Self {
        Self {
            lo: f64::NEG_INFINITY,
            hi: f64::INFINITY,
        }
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
        let p = [
            self.lo * b.lo,
            self.lo * b.hi,
            self.hi * b.lo,
            self.hi * b.hi,
        ];
        if p.iter().any(|x| !x.is_finite()) {
            return Self::whole();
        }
        Self {
            lo: p.into_iter().fold(f64::INFINITY, f64::min).next_down(),
            hi: p.into_iter().fold(f64::NEG_INFINITY, f64::max).next_up(),
        }
    }
    fn div_positive(self, b: Self) -> Self {
        if b.lo <= 0. || !b.finite() {
            return Self {
                lo: f64::NEG_INFINITY,
                hi: f64::INFINITY,
            };
        }
        self.mul(Self {
            lo: (1. / b.hi).next_down(),
            hi: (1. / b.lo).next_up(),
        })
    }
    fn scale(self, x: f64) -> Self {
        self.mul(Self::exact(x))
    }
    fn sqrt(self) -> Self {
        if !self.finite() {
            return Self::whole();
        }
        Self {
            lo: self.lo.max(0.).sqrt().next_down().max(0.),
            hi: self.hi.max(0.).sqrt().next_up(),
        }
    }
    fn square(self) -> Self {
        if !self.finite() {
            return Self::whole();
        }
        let max = self.lo.abs().max(self.hi.abs());
        let min = if self.lo <= 0. && self.hi >= 0. {
            0.
        } else {
            self.lo.abs().min(self.hi.abs())
        };
        Self {
            lo: (min * min).next_down().max(0.),
            hi: (max * max).next_up(),
        }
    }
    fn union(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::whole();
        }
        Self {
            lo: self.lo.min(b.lo),
            hi: self.hi.max(b.hi),
        }
    }
    fn midpoint(self) -> f64 {
        self.lo * 0.5 + self.hi * 0.5
    }
    fn finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi
    }
}
fn exact(p: P3) -> V3 {
    p.map(Interval::exact)
}
fn vadd(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i].add(b[i]))
}
fn vsub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i].sub(b[i]))
}
fn vmul(a: V3, s: Interval) -> V3 {
    a.map(|x| x.mul(s))
}
fn norm_i(a: V3) -> Interval {
    a.into_iter()
        .fold(Interval::exact(0.), |s, x| s.add(x.square()))
        .sqrt()
}
fn dot_i(a: V3, b: V3) -> Interval {
    (0..3).fold(Interval::exact(0.), |s, i| s.add(a[i].mul(b[i])))
}
fn cross_i(a: V3, b: V3) -> V3 {
    [
        a[1].mul(b[2]).sub(a[2].mul(b[1])),
        a[2].mul(b[0]).sub(a[0].mul(b[2])),
        a[0].mul(b[1]).sub(a[1].mul(b[0])),
    ]
}
fn lerp(a: V3, b: V3, t: Interval) -> V3 {
    vadd(vmul(a, Interval::exact(1.).sub(t)), vmul(b, t))
}
fn eval_curve<const N: usize>(mut points: [V3; N], t: Interval) -> V3 {
    for k in (1..N).rev() {
        for i in 0..k {
            points[i] = lerp(points[i], points[i + 1], t)
        }
    }
    points[0]
}
fn evaluate(net: &INet, u: f64, v: f64) -> V3 {
    eval_curve(
        std::array::from_fn::<_, 4, _>(|i| eval_curve(net[i], Interval::exact(v))),
        Interval::exact(u),
    )
}
fn derivative_at(net: &INet, u: f64, v: f64) -> (V3, V3) {
    let du = std::array::from_fn::<_, 3, _>(|i| {
        eval_curve(
            std::array::from_fn::<_, 4, _>(|j| {
                vmul(vsub(net[i + 1][j], net[i][j]), Interval::exact(3.))
            }),
            Interval::exact(v),
        )
    });
    let dv = std::array::from_fn::<_, 4, _>(|i| {
        eval_curve(
            std::array::from_fn::<_, 3, _>(|j| {
                vmul(vsub(net[i][j + 1], net[i][j]), Interval::exact(3.))
            }),
            Interval::exact(v),
        )
    });
    (
        eval_curve(du, Interval::exact(u)),
        eval_curve(dv, Interval::exact(u)),
    )
}
fn split_curve(points: [V3; 4]) -> ([V3; 4], [V3; 4]) {
    let a = lerp(points[0], points[1], Interval::exact(0.5));
    let b = lerp(points[1], points[2], Interval::exact(0.5));
    let c = lerp(points[2], points[3], Interval::exact(0.5));
    let d = lerp(a, b, Interval::exact(0.5));
    let e = lerp(b, c, Interval::exact(0.5));
    let f = lerp(d, e, Interval::exact(0.5));
    ([points[0], a, d, f], [f, e, c, points[3]])
}
fn split(net: &INet) -> [INet; 4] {
    let mut left = *net;
    let mut right = *net;
    for j in 0..4 {
        let (a, b) = split_curve(std::array::from_fn(|i| net[i][j]));
        for i in 0..4 {
            left[i][j] = a[i];
            right[i][j] = b[i]
        }
    }
    let mut out = [left, left, right, right];
    for i in 0..4 {
        let (a, b) = split_curve(left[i]);
        out[0][i] = a;
        out[1][i] = b;
        let (a, b) = split_curve(right[i]);
        out[2][i] = a;
        out[3][i] = b;
    }
    out
}
fn unit_interval(file: &StepFile<'_>, id: u64, depth: usize) -> Result<Interval, FastPathError> {
    if depth > 16 {
        return Err(unsupported("length unit depth"));
    }
    let e = file.entity(id).ok_or_else(|| invalid("unit reference"))?;
    if let Some(si) = e.components().find(|c| c.name == "SI_UNIT") {
        let p = si
            .parameters
            .array::<2>()
            .ok_or_else(|| invalid("SI arity"))?;
        let s = if p[0].is_omitted() {
            1000.
        } else {
            match p[0].as_enum() {
                Some("EXA") => 1e21,
                Some("PETA") => 1e18,
                Some("TERA") => 1e15,
                Some("GIGA") => 1e12,
                Some("MEGA") => 1e9,
                Some("KILO") => 1e6,
                Some("HECTO") => 1e5,
                Some("DECA") => 1e4,
                Some("DECI") => 1e2,
                Some("CENTI") => 10.,
                Some("MILLI") => 1.,
                Some("MICRO") => 1e-3,
                Some("NANO") => 1e-6,
                Some("PICO") => 1e-9,
                Some("FEMTO") => 1e-12,
                Some("ATTO") => 1e-15,
                _ => return Err(unsupported("length prefix")),
            }
        };
        return Ok(Interval::parsed(s));
    }
    let c = e
        .components()
        .find(|c| c.name == "CONVERSION_BASED_UNIT")
        .ok_or_else(|| unsupported("length unit enclosure"))?;
    let factor = file
        .entity(reference(c.parameters.get(1))?)
        .ok_or_else(|| invalid("conversion factor"))?;
    let p = if matches!(
        factor.type_name(),
        Some("LENGTH_MEASURE_WITH_UNIT" | "MEASURE_WITH_UNIT")
    ) {
        factor.parameters().unwrap()
    } else {
        factor
            .components()
            .find(|c| c.name == "MEASURE_WITH_UNIT")
            .ok_or_else(|| unsupported("conversion measure"))?
            .parameters
    };
    let v = p.get(0).ok_or_else(|| invalid("conversion value"))?;
    let x = if let Some(typed) = v.as_typed() {
        number(typed.parameters.get(0))?
    } else {
        number(Some(v))?
    };
    Ok(Interval::parsed(x).mul(unit_interval(file, reference(p.get(1))?, depth + 1)?))
}
fn scale_interval(file: &StepFile<'_>, context: u64) -> Result<Interval, FastPathError> {
    let e = file.entity(context).ok_or_else(|| invalid("context"))?;
    let units = e
        .components()
        .find(|c| c.name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        .ok_or_else(|| unsupported("unit context"))?;
    for v in list(units.parameters.get(0))? {
        let id = reference(Some(v))?;
        if file
            .entity(id)
            .unwrap()
            .components()
            .any(|c| c.name == "LENGTH_UNIT")
        {
            let scale = unit_interval(file, id, 0)?;
            if scale.lo > 0. && scale.finite() {
                return Ok(scale);
            }
        }
    }
    Err(unsupported("finite positive unit enclosure"))
}
fn normalized(a: P3) -> Option<P3> {
    let m = a.into_iter().map(f64::abs).fold(0., f64::max);
    if !m.is_finite() || m == 0. {
        return None;
    }
    let b = a.map(|x| x / m);
    let n = b[0].hypot(b[1]).hypot(b[2]);
    Some(b.map(|x| x / n))
}
fn grid(net: &INet, n: usize, forward: bool, color: [f32; 4]) -> Result<Mesh, FastPathError> {
    let mut positions = Vec::with_capacity((n + 1) * (n + 1) * 3);
    let mut normals = Vec::with_capacity(positions.capacity());
    let mut colors = Vec::with_capacity((n + 1) * (n + 1) * 4);
    let mut indices = Vec::with_capacity(6 * n * n);
    for i in 0..=n {
        for j in 0..=n {
            let u = i as f64 / n as f64;
            let v = j as f64 / n as f64;
            let p = evaluate(net, u, v);
            if p.iter().any(|x| !x.finite()) {
                return Err(unsupported("coordinate evaluation cannot be enclosed"));
            }
            positions.extend(p.map(Interval::midpoint));
            let (a, b) = derivative_at(net, u, v);
            let cross = cross_i(a, b);
            if cross.iter().any(|x| !x.finite()) {
                return Err(unsupported("normal evaluation cannot be enclosed"));
            }
            let normal = normalized(cross.map(Interval::midpoint))
                .ok_or_else(|| unsupported("surface has unproved regular normal"))?;
            normals.extend(normal.map(|x| if forward { x as f32 } else { -x as f32 }));
            colors.extend(color);
        }
    }
    for i in 0..n {
        for j in 0..n {
            let a = (i * (n + 1) + j) as u32;
            let b = ((i + 1) * (n + 1) + j) as u32;
            let c = b + 1;
            let d = a + 1;
            let triangles = if forward {
                [a, b, c, a, c, d]
            } else {
                [a, c, b, a, d, c]
            };
            indices.extend(triangles);
        }
    }
    Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| unsupported(e.to_string()))
}
fn packed_point(mesh: &Mesh, index: usize) -> V3 {
    std::array::from_fn(|i| {
        Interval::exact(mesh.origin[i])
            .add(Interval::exact(f64::from(mesh.vertices[index].position[i])))
    })
}
fn cell_bounds(
    net: &INet,
    mesh: &Mesh,
    n: usize,
    i: usize,
    j: usize,
    forward: bool,
) -> Option<(f64, f64)> {
    let ids = [
        i * (n + 1) + j,
        (i + 1) * (n + 1) + j,
        i * (n + 1) + j + 1,
        (i + 1) * (n + 1) + j + 1,
    ];
    let [p00, p30, p03, p33] = ids.map(|id| packed_point(mesh, id));
    let mut deviation = 0f64;
    for u in 0..4 {
        for v in 0..4 {
            let a = Interval::exact(u as f64).div_positive(Interval::exact(3.));
            let b = Interval::exact(v as f64).div_positive(Interval::exact(3.));
            let q = lerp(lerp(p00, p30, a), lerp(p03, p33, a), b);
            deviation = deviation.max(norm_i(vsub(net[u][v], q)).hi);
        }
    }
    let twist = norm_i(vadd(vsub(p00, p03), vsub(p33, p30))).scale(0.25);
    let distance = Interval::exact(deviation).add(twist).hi;
    let mut du = vmul(vsub(net[1][0], net[0][0]), Interval::exact(3.));
    let mut dv = vmul(vsub(net[0][1], net[0][0]), Interval::exact(3.));
    for a in 0..3 {
        for b in 0..4 {
            let x = vmul(vsub(net[a + 1][b], net[a][b]), Interval::exact(3.));
            for k in 0..3 {
                du[k] = du[k].union(x[k]);
            }
        }
    }
    for a in 0..4 {
        for b in 0..3 {
            let x = vmul(vsub(net[a][b + 1], net[a][b]), Interval::exact(3.));
            for k in 0..3 {
                dv[k] = dv[k].union(x[k]);
            }
        }
    }
    let diameter = packed_normal_bound(cross_i(du, dv), mesh, ids, forward)?;
    distance.is_finite().then_some((distance, diameter))
}
fn packed_normal_bound(mut cross: V3, mesh: &Mesh, ids: [usize; 4], forward: bool) -> Option<f64> {
    if !forward {
        cross = vmul(cross, Interval::exact(-1.));
    }
    if cross.iter().any(|x| !x.finite()) {
        return None;
    }
    let center = exact(cross.map(Interval::midpoint));
    let length = norm_i(center);
    if length.lo <= 0. {
        return None;
    }
    let radius = norm_i(vsub(cross, center));
    let q = radius.div_positive(Interval::exact(length.lo));
    if !q.finite() || q.hi >= 1. {
        return None;
    }
    let denominator = Interval::exact(1.).sub(q.square());
    if denominator.lo <= 0. {
        return None;
    }
    let half = q.div_positive(denominator.sqrt()).hi;
    packed_diameter(center, half, mesh, ids, forward)
}
fn packed_diameter(
    center: V3,
    mut half: f64,
    mesh: &Mesh,
    ids: [usize; 4],
    forward: bool,
) -> Option<f64> {
    for id in ids {
        let normal = exact(mesh.vertices[id].normal.map(f64::from));
        let dot = dot_i(center, normal);
        if dot.lo <= 0. {
            return None;
        }
        let beta = norm_i(cross_i(center, normal)).div_positive(Interval::exact(dot.lo));
        half = half.max(beta.hi);
    }
    // Test actual f32 triangle positions in the same cone. Translation cancels
    // exactly in real arithmetic, so local coordinates avoid cancellation from
    // a large model origin without changing the exported facet directions.
    let points = ids.map(|id| exact(mesh.vertices[id].position.map(f64::from)));
    for tri in [[0, 1, 3], [0, 3, 2]] {
        let mut facet = cross_i(
            vsub(points[tri[1]], points[tri[0]]),
            vsub(points[tri[2]], points[tri[0]]),
        );
        if !forward {
            facet = vmul(facet, Interval::exact(-1.));
        }
        let dot = dot_i(center, facet);
        if dot.lo <= 0. {
            return None;
        }
        let beta = norm_i(cross_i(center, facet)).div_positive(Interval::exact(dot.lo));
        half = half.max(beta.hi);
    }
    let diameter = Interval::exact(half).scale(2.).hi;
    diameter.is_finite().then_some(diameter)
}
fn certify(
    net: &INet,
    depth: usize,
    mesh: &Mesh,
    n: usize,
    i: usize,
    j: usize,
    forward: bool,
    config: Config,
) -> Option<(f64, f64)> {
    if depth == 0 {
        let b = cell_bounds(net, mesh, n, i, j, forward)?;
        return (b.0 <= config.linear_deflection && b.1 <= config.angular_deflection).then_some(b);
    }
    let sub = split(net);
    let stride = 1usize << (depth - 1);
    let offsets = [(0, 0), (0, stride), (stride, 0), (stride, stride)];
    let mut max = (0f64, 0f64);
    for (k, (di, dj)) in offsets.into_iter().enumerate() {
        let b = certify(&sub[k], depth - 1, mesh, n, i + di, j + dj, forward, config)?;
        max.0 = max.0.max(b.0);
        max.1 = max.1.max(b.1);
    }
    Some(max)
}

// Homogeneous data uses one fixed local origin, before multiplication by W.
// This preserves the rational surface while avoiding translation cancellation.
#[derive(Clone, Copy)]
struct RationalNet {
    a: INet,
    w: WNet,
    origin: P3,
    normal: [[V3; 9]; 9],
}
fn binomial(n: usize, k: usize) -> usize {
    let k = k.min(n - k);
    (0..k).fold(1, |a, i| a * (n - i) / (i + 1))
}
fn product_factor(m: usize, n: usize, i: usize, j: usize) -> Interval {
    Interval::exact((binomial(m, i) * binomial(n, j)) as f64)
        .div_positive(Interval::exact(binomial(m + n, i + j) as f64))
}
fn cross_controls<
    const AU: usize,
    const AV: usize,
    const BU: usize,
    const BV: usize,
    const OU: usize,
    const OV: usize,
>(
    a: &[[V3; AV]; AU],
    b: &[[V3; BV]; BU],
) -> [[V3; OV]; OU] {
    std::array::from_fn(|k| {
        std::array::from_fn(|l| {
            let mut sum = exact([0.; 3]);
            for i in 0..AU {
                for j in 0..AV {
                    if k < i || l < j || k - i >= BU || l - j >= BV {
                        continue;
                    }
                    let (p, q) = (k - i, l - j);
                    let factor = product_factor(AU - 1, BU - 1, i, p).mul(product_factor(
                        AV - 1,
                        BV - 1,
                        j,
                        q,
                    ));
                    sum = vadd(sum, vmul(cross_i(a[i][j], b[p][q]), factor));
                }
            }
            sum
        })
    })
}
fn weighted_controls<
    const WU: usize,
    const WV: usize,
    const AU: usize,
    const AV: usize,
    const OU: usize,
    const OV: usize,
>(
    w: &[[Interval; WV]; WU],
    a: &[[V3; AV]; AU],
) -> [[V3; OV]; OU] {
    std::array::from_fn(|k| {
        std::array::from_fn(|l| {
            let mut sum = exact([0.; 3]);
            for i in 0..WU {
                for j in 0..WV {
                    if k < i || l < j || k - i >= AU || l - j >= AV {
                        continue;
                    }
                    let (p, q) = (k - i, l - j);
                    let factor = product_factor(WU - 1, AU - 1, i, p).mul(product_factor(
                        WV - 1,
                        AV - 1,
                        j,
                        q,
                    ));
                    sum = vadd(sum, vmul(a[p][q], w[i][j].mul(factor)));
                }
            }
            sum
        })
    })
}
fn normal_controls(a: &INet, w: &WNet) -> [[V3; 9]; 9] {
    let au: [[V3; 4]; 3] = std::array::from_fn(|i| {
        std::array::from_fn(|j| vmul(vsub(a[i + 1][j], a[i][j]), Interval::exact(3.)))
    });
    let av: [[V3; 3]; 4] = std::array::from_fn(|i| {
        std::array::from_fn(|j| vmul(vsub(a[i][j + 1], a[i][j]), Interval::exact(3.)))
    });
    let wu: [[Interval; 4]; 3] =
        std::array::from_fn(|i| std::array::from_fn(|j| w[i + 1][j].sub(w[i][j]).scale(3.)));
    let wv: [[Interval; 3]; 4] =
        std::array::from_fn(|i| std::array::from_fn(|j| w[i][j + 1].sub(w[i][j]).scale(3.)));
    let uv: [[V3; 6]; 6] = cross_controls(&au, &av);
    let va: [[V3; 6]; 7] = cross_controls(&av, a);
    let au_cross: [[V3; 7]; 6] = cross_controls(a, &au);
    let first: [[V3; 9]; 9] = weighted_controls(w, &uv);
    let second: [[V3; 9]; 9] = weighted_controls(&wu, &va);
    let third: [[V3; 9]; 9] = weighted_controls(&wv, &au_cross);
    // N = W(Au x Av) + Wu(Av x A) + Wv(A x Au), degree(8,8).
    // R_u x R_v = N/W^3; positive W preserves direction and regularity.
    std::array::from_fn(|i| {
        std::array::from_fn(|j| vadd(vadd(first[i][j], second[i][j]), third[i][j]))
    })
}
fn coefficient_normal_bound(
    net: &[[V3; 9]; 9],
    mesh: &Mesh,
    ids: [usize; 4],
    forward: bool,
) -> Option<f64> {
    let mut hull = net[0][0];
    for coefficient in net.iter().flatten() {
        for k in 0..3 {
            hull[k] = hull[k].union(coefficient[k]);
        }
    }
    if hull.iter().any(|x| !x.finite()) {
        return None;
    }
    let mut center = exact(hull.map(Interval::midpoint));
    if !forward {
        center = vmul(center, Interval::exact(-1.));
    }
    if norm_i(center).lo <= 0. {
        return None;
    }
    let mut half = 0f64;
    // Every coefficient interval must lie in the same open cone. Positive
    // Bernstein combinations preserve both its positive axial projection and
    // transverse/axial bound, without penalizing parallel magnitude changes.
    for &coefficient in net.iter().flatten() {
        let vector = if forward {
            coefficient
        } else {
            vmul(coefficient, Interval::exact(-1.))
        };
        let dot = dot_i(center, vector);
        if dot.lo <= 0. {
            return None;
        }
        let angle = norm_i(cross_i(center, vector)).div_positive(Interval::exact(dot.lo));
        if !angle.finite() {
            return None;
        }
        half = half.max(angle.hi);
    }
    packed_diameter(center, half, mesh, ids, forward)
}
fn split_vector_curve<const N: usize>(mut points: [V3; N]) -> ([V3; N], [V3; N]) {
    let mut left = points;
    let mut right = points;
    for level in 1..N {
        for i in 0..N - level {
            points[i] = lerp(points[i], points[i + 1], Interval::exact(0.5));
        }
        left[level] = points[0];
        right[N - level - 1] = points[N - level - 1];
    }
    (left, right)
}
fn split_vector_net<const U: usize, const V: usize>(net: &[[V3; V]; U]) -> [[[V3; V]; U]; 4] {
    let mut left = *net;
    let mut right = *net;
    for j in 0..V {
        let (a, b) = split_vector_curve(std::array::from_fn::<_, U, _>(|i| net[i][j]));
        for i in 0..U {
            left[i][j] = a[i];
            right[i][j] = b[i];
        }
    }
    let mut out = [left, left, right, right];
    for i in 0..U {
        let (a, b) = split_vector_curve(left[i]);
        out[0][i] = a;
        out[1][i] = b;
        let (a, b) = split_vector_curve(right[i]);
        out[2][i] = a;
        out[3][i] = b;
    }
    out
}
fn scalar_lerp(a: Interval, b: Interval, t: Interval) -> Interval {
    a.mul(Interval::exact(1.).sub(t)).add(b.mul(t))
}
fn scalar_curve<const N: usize>(mut p: [Interval; N], t: Interval) -> Interval {
    for k in (1..N).rev() {
        for i in 0..k {
            p[i] = scalar_lerp(p[i], p[i + 1], t);
        }
    }
    p[0]
}
fn scalar_split(p: [Interval; 4]) -> ([Interval; 4], [Interval; 4]) {
    let t = Interval::exact(0.5);
    let a = scalar_lerp(p[0], p[1], t);
    let b = scalar_lerp(p[1], p[2], t);
    let c = scalar_lerp(p[2], p[3], t);
    let d = scalar_lerp(a, b, t);
    let e = scalar_lerp(b, c, t);
    let f = scalar_lerp(d, e, t);
    ([p[0], a, d, f], [f, e, c, p[3]])
}
impl RationalNet {
    fn new(controls: &INet, weights: Weights) -> Result<Self, FastPathError> {
        let origin = std::array::from_fn(|k| {
            let lo = controls
                .iter()
                .flatten()
                .map(|p| p[k].lo)
                .fold(f64::INFINITY, f64::min);
            let hi = controls
                .iter()
                .flatten()
                .map(|p| p[k].hi)
                .fold(f64::NEG_INFINITY, f64::max);
            lo * 0.5 + hi * 0.5
        });
        // A common exact power of two leaves A/W and derivative directions
        // unchanged. Clamp to normal factors; unusable weight ranges decline.
        let largest = weights.into_iter().flatten().fold(0f64, f64::max);
        let exponent = ((largest.to_bits() >> 52) & 0x7ff) as i32 - 1023;
        let shift = (-exponent).clamp(-1022, 1023);
        let factor = f64::from_bits(((shift + 1023) as u64) << 52);
        let w = weights.map(|row| row.map(|x| Interval::parsed(x).scale(factor)));
        if w.iter().flatten().any(|x| !x.finite() || x.lo <= 0.) {
            return Err(unsupported("positive rational weights cannot be enclosed"));
        }
        let a = std::array::from_fn(|i| {
            std::array::from_fn(|j| vmul(vsub(controls[i][j], exact(origin)), w[i][j]))
        });
        if a.iter().flatten().flatten().any(|x| !x.finite()) {
            return Err(unsupported("homogeneous control net cannot be enclosed"));
        }
        let normal = normal_controls(&a, &w);
        if normal.iter().flatten().flatten().any(|x| !x.finite()) {
            return Err(unsupported("rational normal polynomial cannot be enclosed"));
        }
        Ok(Self {
            a,
            w,
            origin,
            normal,
        })
    }
    fn split(&self) -> [Self; 4] {
        let numerator = split(&self.a);
        let normal = split_vector_net(&self.normal);
        let mut left = self.w;
        let mut right = self.w;
        for j in 0..4 {
            let (a, b) = scalar_split(std::array::from_fn(|i| self.w[i][j]));
            for i in 0..4 {
                left[i][j] = a[i];
                right[i][j] = b[i];
            }
        }
        let mut weights = [left, left, right, right];
        for i in 0..4 {
            let (a, b) = scalar_split(left[i]);
            weights[0][i] = a;
            weights[1][i] = b;
            let (a, b) = scalar_split(right[i]);
            weights[2][i] = a;
            weights[3][i] = b;
        }
        std::array::from_fn(|k| Self {
            a: numerator[k],
            w: weights[k],
            origin: self.origin,
            normal: normal[k],
        })
    }
    fn evaluate(&self, u: f64, v: f64) -> Option<(V3, V3)> {
        let tu = Interval::exact(u);
        let tv = Interval::exact(v);
        let w = scalar_curve(
            std::array::from_fn::<_, 4, _>(|i| scalar_curve(self.w[i], tv)),
            tu,
        );
        if !w.finite() || w.lo <= 0. {
            return None;
        }
        let wu = scalar_curve(
            std::array::from_fn::<_, 3, _>(|i| {
                scalar_curve(
                    std::array::from_fn::<_, 4, _>(|j| {
                        self.w[i + 1][j].sub(self.w[i][j]).scale(3.)
                    }),
                    tv,
                )
            }),
            tu,
        );
        let wv = scalar_curve(
            std::array::from_fn::<_, 4, _>(|i| {
                scalar_curve(
                    std::array::from_fn::<_, 3, _>(|j| {
                        self.w[i][j + 1].sub(self.w[i][j]).scale(3.)
                    }),
                    tv,
                )
            }),
            tu,
        );
        let a = evaluate(&self.a, u, v);
        let (au, av) = derivative_at(&self.a, u, v);
        let du = vsub(vmul(au, w), vmul(a, wu));
        let dv = vsub(vmul(av, w), vmul(a, wv));
        let point = vadd(a.map(|x| x.div_positive(w)), exact(self.origin));
        let normal = cross_i(du, dv);
        (point.iter().chain(normal.iter()).all(|x| x.finite())).then_some((point, normal))
    }
}
fn rational_grid(
    net: &RationalNet,
    n: usize,
    forward: bool,
    color: [f32; 4],
) -> Result<Mesh, FastPathError> {
    let mut positions = Vec::with_capacity((n + 1) * (n + 1) * 3);
    let mut normals = Vec::with_capacity(positions.capacity());
    let mut colors = Vec::with_capacity((n + 1) * (n + 1) * 4);
    let mut indices = Vec::with_capacity(6 * n * n);
    for i in 0..=n {
        for j in 0..=n {
            let (point, cross) = net
                .evaluate(i as f64 / n as f64, j as f64 / n as f64)
                .ok_or_else(|| unsupported("rational evaluation cannot be enclosed"))?;
            positions.extend(point.map(Interval::midpoint));
            let normal = normalized(cross.map(Interval::midpoint))
                .ok_or_else(|| unsupported("rational surface has unproved regular normal"))?;
            normals.extend(normal.map(|x| if forward { x as f32 } else { -x as f32 }));
            colors.extend(color);
        }
    }
    for i in 0..n {
        for j in 0..n {
            let a = (i * (n + 1) + j) as u32;
            let b = ((i + 1) * (n + 1) + j) as u32;
            let c = b + 1;
            let d = a + 1;
            indices.extend(if forward {
                [a, b, c, a, c, d]
            } else {
                [a, c, b, a, d, c]
            });
        }
    }
    Mesh::from_world(&positions, &normals, &colors, &indices)
        .map_err(|e| unsupported(e.to_string()))
}
fn rational_cell_bounds(
    net: &RationalNet,
    mesh: &Mesh,
    n: usize,
    i: usize,
    j: usize,
    forward: bool,
) -> Option<(f64, f64)> {
    let ids = [
        i * (n + 1) + j,
        (i + 1) * (n + 1) + j,
        i * (n + 1) + j + 1,
        (i + 1) * (n + 1) + j + 1,
    ];
    let local = ids.map(|id| {
        std::array::from_fn(|k| {
            Interval::exact(mesh.origin[k])
                .sub(Interval::exact(net.origin[k]))
                .add(Interval::exact(f64::from(mesh.vertices[id].position[k])))
        })
    });
    let [p00, p10, p01, p11] = local;
    let corners = [[p00, p01], [p10, p11]];
    let mut weight = net.w[0][0];
    for a in 0..4 {
        for b in 0..4 {
            weight = weight.union(net.w[a][b]);
        }
    }
    if !weight.finite() || weight.lo <= 0. {
        return None;
    }
    // Degree-(4,4) coefficients of A-WQ. Multiplication of degree3 by
    // degree1 has exactly dyadic product/elevation factors at this degree.
    let mut deviation = 0f64;
    for k in 0..5 {
        for l in 0..5 {
            let mut residual = exact([0.; 3]);
            for a in 0..2 {
                for b in 0..2 {
                    if k < a || l < b || k - a >= 4 || l - b >= 4 {
                        continue;
                    }
                    let x = if a == 0 {
                        (4 - k) as f64 / 4.
                    } else {
                        k as f64 / 4.
                    };
                    let y = if b == 0 {
                        (4 - l) as f64 / 4.
                    } else {
                        l as f64 / 4.
                    };
                    let term = vsub(
                        net.a[k - a][l - b],
                        vmul(corners[a][b], net.w[k - a][l - b]),
                    );
                    residual = vadd(residual, vmul(term, Interval::exact(x * y)));
                }
            }
            deviation = deviation.max(norm_i(residual).hi);
        }
    }
    let twist = norm_i(vadd(vsub(p00, p01), vsub(p11, p10))).scale(0.25);
    let distance = Interval::exact(deviation)
        .div_positive(Interval::exact(weight.lo))
        .add(twist)
        .hi;
    let diameter = coefficient_normal_bound(&net.normal, mesh, ids, forward)?;
    distance.is_finite().then_some((distance, diameter))
}
fn rational_certify(
    net: &RationalNet,
    depth: usize,
    mesh: &Mesh,
    n: usize,
    i: usize,
    j: usize,
    forward: bool,
    config: Config,
) -> Option<(f64, f64)> {
    if depth == 0 {
        let b = rational_cell_bounds(net, mesh, n, i, j, forward)?;
        return (b.0 <= config.linear_deflection && b.1 <= config.angular_deflection).then_some(b);
    }
    let sub = net.split();
    let stride = 1usize << (depth - 1);
    let mut max = (0f64, 0f64);
    for (k, (di, dj)) in [(0, 0), (0, stride), (stride, 0), (stride, stride)]
        .into_iter()
        .enumerate()
    {
        let b = rational_certify(&sub[k], depth - 1, mesh, n, i + di, j + dj, forward, config)?;
        max.0 = max.0.max(b.0);
        max.1 = max.1.max(b.1);
    }
    Some(max)
}

pub fn try_mesh(file: &StepFile<'_>, config: Config) -> Result<BezierMesh, FastPathError> {
    if !file
        .type_histogram()
        .contains_key("B_SPLINE_SURFACE_WITH_KNOTS")
        || !file
            .type_histogram()
            .contains_key("MANIFOLD_SURFACE_SHAPE_REPRESENTATION")
    {
        return Err(unsupported("no natural bicubic sheet representation"));
    }
    if !config.linear_deflection.is_finite()
        || config.linear_deflection <= 0.
        || !config.angular_deflection.is_finite()
        || config.angular_deflection <= 0.
    {
        return Err(invalid("quality must be finite and positive"));
    }
    for e in file.entities() {
        if rational_surface(e) {
            if e.components().any(|c| !rational_component(c.name)) {
                return Err(unsupported("unrecognized rational surface component"));
            }
            continue;
        }
        for c in e.components() {
            if !(geometric(c.name)
                || appearance(c.name)
                || crate::revolution::context_type(c.name)
                || crate::revolution::metadata_type(c.name)
                || c.name == "SHAPE_REPRESENTATION_RELATIONSHIP")
                || e.is_complex() && !crate::revolution::context_type(c.name)
            {
                return Err(unsupported(format!(
                    "entity #{} {} outside polynomial sheet scope",
                    e.id, c.name
                )));
            }
        }
    }
    file.validate_references()
        .map_err(|e| invalid(e.to_string()))?;
    let roots: Vec<_> = file
        .entities()
        .filter(|e| {
            matches!(
                e.type_name(),
                Some("MANIFOLD_SURFACE_SHAPE_REPRESENTATION" | "SHAPE_REPRESENTATION")
            )
        })
        .collect();
    if roots
        .iter()
        .filter(|e| e.type_name() == Some("MANIFOLD_SURFACE_SHAPE_REPRESENTATION"))
        .count()
        != 1
    {
        return Err(unsupported("requires one surface representation"));
    }
    let context = connected_representations(file, &roots)?;
    let scale = length_scale(file, context)?;
    let scale_bounds = scale_interval(file, context)?;
    let mut reader = Reader {
        file,
        consumed: HashSet::new(),
    };
    let mut model_id = None;
    for root in &roots {
        let p = reader.named::<3>(root.id, root.type_name().unwrap())?;
        let mut axes = 0;
        for item in list(Some(p[1]))? {
            let id = reference(Some(item))?;
            match file.entity(id).unwrap().type_name() {
                Some("AXIS2_PLACEMENT_3D") => {
                    axes += 1;
                    if axes > 1 {
                        return Err(unsupported("multiple representation axes"));
                    }
                    reader.identity_axis(id)?;
                }
                Some("SHELL_BASED_SURFACE_MODEL")
                    if root.type_name() == Some("MANIFOLD_SURFACE_SHAPE_REPRESENTATION")
                        && model_id.is_none() =>
                {
                    model_id = Some(id)
                }
                _ => return Err(unsupported("unexpected/repeated representation geometry")),
            }
        }
    }
    let p = reader.named::<2>(
        model_id.ok_or_else(|| unsupported("missing surface model"))?,
        "SHELL_BASED_SURFACE_MODEL",
    )?;
    let s = reader.named::<2>(one(Some(p[1]))?, "OPEN_SHELL")?;
    let face = one(Some(s[1]))?;
    let f = reader.named::<4>(face, "ADVANCED_FACE")?;
    let surface = reference(Some(f[2]))?;
    let (net, weights) = reader.patch(surface)?;
    let forward = reader.boundary(face, surface, &net)?;
    let colors = surface_colors_for(file, |name| name == "ADVANCED_FACE")?;
    if colors.keys().any(|&id| id != face) {
        return Err(unsupported("style targets another face"));
    }
    let color = colors.get(&face).copied().unwrap_or(DEFAULT_COLOR_SRGB);
    let mut reachable = HashSet::new();
    let mut todo = Vec::new();
    for e in file.entities() {
        if rational_surface(e) && !reader.consumed.contains(&e.id) {
            return Err(unsupported(format!(
                "unaccounted rational geometry #{}",
                e.id
            )));
        }
        if e.type_name() == Some("STYLED_ITEM") {
            todo.push(e.id)
        }
        if e.type_name() == Some("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION") {
            let p = reader.named::<3>(
                e.id,
                "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION",
            )?;
            for v in list(Some(p[1]))? {
                if file.entity(reference(Some(v))?).unwrap().type_name() != Some("STYLED_ITEM") {
                    return Err(unsupported("presentation has non-style geometry"));
                }
            }
            todo.push(e.id);
        }
    }
    while let Some(id) = todo.pop() {
        if reachable.insert(id) {
            todo.extend(file.entity(id).unwrap().references().map(|r| r.id));
        }
    }
    for e in file.entities() {
        if let Some(name) = e.type_name() {
            if geometric(name) && !reader.consumed.contains(&e.id)
                || appearance(name) && !reachable.contains(&e.id)
            {
                return Err(unsupported(format!(
                    "unaccounted geometry/appearance #{}",
                    e.id
                )));
            }
        }
    }
    let controls: INet =
        net.map(|row| row.map(|point| point.map(|x| Interval::parsed(x).mul(scale_bounds))));
    if controls.iter().flatten().flatten().any(|x| !x.finite()) {
        return Err(unsupported("scaled control net cannot be enclosed"));
    }
    let rational = weights
        .map(|weights| RationalNet::new(&controls, weights))
        .transpose()?;
    for depth in 0..=MAX_DEPTH {
        let n = 1usize << depth;
        let vertices = (n + 1)
            .checked_mul(n + 1)
            .ok_or_else(|| limit("grid vertices"))?;
        let triangles = n
            .checked_mul(n)
            .and_then(|n| n.checked_mul(2))
            .ok_or_else(|| limit("grid triangles"))?;
        if vertices > config.max_vertices
            || triangles > config.max_triangles
            || vertices > u32::MAX as usize
            || triangles > u32::MAX as usize
        {
            return Err(limit("quality refinement exceeds output caps"));
        }
        let mesh = if let Some(net) = &rational {
            rational_grid(net, n, forward, color)?
        } else {
            grid(&controls, n, forward, color)?
        };
        let bounds = if let Some(net) = &rational {
            rational_certify(net, depth, &mesh, n, 0, 0, forward, config)
        } else {
            certify(&controls, depth, &mesh, n, 0, 0, forward, config)
        };
        if let Some((distance, normal)) = bounds {
            let metrics = mesh.metrics().map_err(|e| invalid(e.to_string()))?;
            if metrics.degenerate_triangles != 0 {
                return Err(unsupported("packed surface triangles are degenerate"));
            }
            let winding_ok = mesh.indices.chunks_exact(3).all(|t| {
                let p: [V3; 3] = std::array::from_fn(|i| {
                    exact(mesh.vertices[t[i] as usize].position.map(f64::from))
                });
                let cross = cross_i(vsub(p[1], p[0]), vsub(p[2], p[0]));
                t.iter().all(|&i| {
                    dot_i(
                        cross,
                        exact(mesh.vertices[i as usize].normal.map(f64::from)),
                    )
                    .lo > 0.
                })
            });
            if !winding_ok {
                continue;
            }
            let form = if rational.is_some() {
                "positive rational"
            } else {
                "polynomial"
            };
            let model=FastMesh{mesh,faces:1,solids:0,unit_scale_to_mm:scale,diagnostics:vec![format!("Complete {form} bicubic natural sheet: one face/open shell, four source boundary curves, {} tessellated boundary segments. Global same-parameter distance bound {distance:.9} mm; analytic/packed-vertex/facet per-cell normal diameter bound {normal:.9} rad. No solid volume, arbitrary trimming, rational boundary curve or global self-intersection claim.",4*n)]};
            return Ok(BezierMesh {
                model,
                rational: rational.is_some(),
                surface_models: 1,
                open_shells: 1,
                closed_shells: 0,
                source_boundary_edges: 4,
                tessellated_boundary_segments: 4 * n,
                cells_per_axis: n,
                distance_bound_mm: distance,
                normal_diameter_bound_rad: normal,
            });
        }
    }
    Err(unsupported(
        "regular normal/quality bounds not established within dyadic refinement depth",
    ))
}

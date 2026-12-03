//! Final assembly packing angle relative to already proved child triangles.
//! Translations cancel from child edges. The caller separately bounds the
//! departure of the represented placement axes from the intended rigid frame.
#![forbid(unsafe_code)]
use crate::fast_planar::FastPathError;
type P3 = [f64; 3];
// Outward arithmetic encloses exact represented inputs and every operation.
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

// Positive scaling preserves direction and keeps area cross/dot operations
// near unit magnitude. Division endpoints are independently rounded outward.
fn rescale(area: IV) -> Result<IV, FastPathError> {
    if area.iter().any(|v| !v.finite()) {
        return Err(failure());
    }
    let scale = area
        .iter()
        .map(|v| v.lo.abs().max(v.hi.abs()))
        .fold(0f64, f64::max);
    if !scale.is_finite() || scale <= 0. {
        return Err(failure());
    }
    let out = area.map(|v| Interval {
        lo: (v.lo / scale).next_down(),
        hi: (v.hi / scale).next_up(),
    });
    if out.iter().any(|v| !v.finite()) {
        return Err(failure());
    }
    Ok(out)
}

#[derive(Clone, Copy)]
pub(crate) struct Reference(IV);

fn failure() -> FastPathError {
    FastPathError::Unsupported(
        "rigid assembly: final packed facet direction cannot be enclosed".into(),
    )
}

pub(crate) fn reference(points: [P3; 3], axes: [P3; 3]) -> Result<Reference, FastPathError> {
    if points
        .iter()
        .flatten()
        .chain(axes.iter().flatten())
        .any(|x| !x.is_finite())
    {
        return Err(failure());
    }
    let rotate = |v: IV| -> IV {
        std::array::from_fn(|i| {
            (0..3).fold(Interval::exact(0.), |sum, j| {
                sum.add(Interval::exact(axes[j][i]).mul(v[j]))
            })
        })
    };
    let points = points.map(iexact);
    let a = rotate(isub(points[1], points[0]));
    let b = rotate(isub(points[2], points[0]));
    Ok(Reference(rescale(icross(a, b))?))
}

/// A radian upper bound, using atan(t) <= t for a strictly positive dot.
/// No normalization or trigonometric rounding is needed in the interval proof.
pub(crate) fn deviation(reference: Reference, points: [P3; 3]) -> Result<f64, FastPathError> {
    if points.iter().flatten().any(|x| !x.is_finite()) {
        return Err(failure());
    }
    let points = points.map(iexact);
    let area = rescale(icross(
        isub(points[1], points[0]),
        isub(points[2], points[0]),
    ))?;
    let dot = idot(reference.0, area);
    if !dot.finite() || dot.lo <= 0. {
        return Err(failure());
    }
    let angle = inorm(icross(reference.0, area)).div_positive(dot).hi;
    if !angle.is_finite() || angle < 0. {
        return Err(failure());
    }
    Ok(angle)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cross(a: P3, b: P3) -> P3 {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }
    fn sub(a: P3, b: P3) -> P3 {
        std::array::from_fn(|i| a[i] - b[i])
    }
    fn rotate(a: P3, axes: [P3; 3]) -> P3 {
        std::array::from_fn(|i| (0..3).map(|j| axes[j][i] * a[j]).sum())
    }
    fn norm(a: P3) -> f64 {
        a[0].hypot(a[1]).hypot(a[2])
    }
    #[test]
    fn represented_identity_triangle_keeps_its_facet_direction() {
        let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let points = [[0.25, 0.5, 0.75], [5.5, 0.5, 0.75], [0.25, 3.75, 1.]];
        let bound = deviation(reference(points, axes).unwrap(), points).unwrap();
        assert!(bound < 1e-12);
    }
    #[test]
    fn ordinary_rotated_shallow_facet_encloses_its_final_packing_angle() {
        let (s, c) = 0.37f64.sin_cos();
        let axes = [[c, s, 0.], [-s, c, 0.], [0., 0., 1.]];
        let points = [[4.2, 0., 0.], [4.185, 0.36, 0.], [4.185, 0.36, 0.12]]
            .map(|p: [f64; 3]| p.map(|x| (x as f32) as f64));
        let final_points = points.map(|p| {
            let p = rotate(p, axes);
            std::array::from_fn(|i| ((p[i] + [2.5, -44.7, 13.][i]) as f32) as f64)
        });
        let bound = deviation(reference(points, axes).unwrap(), final_points).unwrap();
        let a = cross(
            rotate(sub(points[1], points[0]), axes),
            rotate(sub(points[2], points[0]), axes),
        );
        let b = cross(
            sub(final_points[1], final_points[0]),
            sub(final_points[2], final_points[0]),
        );
        let dot = (0..3).map(|i| a[i] * b[i]).sum::<f64>();
        let measured = norm(cross(a, b)).atan2(dot);
        assert!(measured <= bound, "{measured:e} <= {bound:e}");
        assert!(bound < 1e-4);
    }
}

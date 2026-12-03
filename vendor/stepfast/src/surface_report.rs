//! Shared CLI/browser reporting for certified non-solid surface geometry.
#![forbid(unsafe_code)]
use crate::fast_bezier::BezierMesh;
use serde_json::{json, Value};

pub fn bezier(report: &mut Value, loaded: &BezierMesh) {
    let source = if loaded.rational {
        "positive_rational_bicubic_brep"
    } else {
        "polynomial_bicubic_brep"
    };
    report["bezier_path"] = json!({
        "status":"supported", "unit_scale_to_mm":loaded.model.unit_scale_to_mm,
        "cells_per_axis":loaded.cells_per_axis,
        "rational":loaded.rational,
    });
    report["geometry"] = json!({
        "kind":"bicubic_surface", "solid_volume_mm3":null,
        "signed_volume_is_solid_volume":false,
        "note":"One complete natural bicubic sheet. The signed-volume field is an oriented triangle integral, not an established physical solid volume. Global self-intersection is not certified.",
    });
    report["coverage"] = json!({
        "faces_total":loaded.model.faces, "faces_meshed":loaded.model.faces,
        "faces_failed":0, "translation_errors":0, "solids":0,
        "surface_models":loaded.surface_models, "open_shells":loaded.open_shells,
        "closed_shells":loaded.closed_shells,
        "source_boundary_edges":loaded.source_boundary_edges,
        "tessellated_boundary_segments":loaded.tessellated_boundary_segments,
        "note":"Every source surface, shell, face, natural boundary curve and supported style is accounted for. Rational patches require positive weights and a constant boundary weight ring. Rational boundary curves, interior knots, arbitrary trims and assemblies require another backend.",
    });
    report["quality"] = json!({
        "geometry_source":source, "tessellation_settings_applied":true,
        "distance_bound_mm":loaded.distance_bound_mm,
        "normal_diameter_bound_radians":loaded.normal_diameter_bound_rad,
        "normal_bound_scope":"per_parameter_cell",
        "normal_bound_covers":["analytic_surface", "packed_vertex_directions", "packed_triangle_facets"],
        "method":"Outward-rounded interval enclosures on dyadically restricted control nets, compared with the exported packed mesh.",
    });
    report["properties_computed"] = json!(false);
}

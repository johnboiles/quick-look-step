//! Saved-state FCStd import with a portable archive reader and optional OCCT geometry.
//! No Python process, FreeCAD runtime, archive extraction, or document execution.
#![forbid(unsafe_code)]

pub use crate::fcstd_archive::{Archive, Scene, Thumbnail};
#[cfg(feature = "occt")]
use serde_json::json;
use serde_json::Value;
use std::io::{Read, Seek};
#[cfg(feature = "occt")]
use std::path::Path;

#[derive(Debug)]
pub struct Error {
    pub message: String,
    pub report: Value,
}
impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FCStd: {}", self.message)
    }
}
impl std::error::Error for Error {}

/// Extract an optional saved PNG without loading OCCT. Freshness is unverified.
pub fn saved_thumbnail<R: Read + Seek>(reader: R) -> Result<Option<Thumbnail>, String> {
    Archive::open(reader)?.thumbnail()
}

#[cfg(feature = "occt")]
pub struct Imported {
    pub mesh: crate::mesh::Mesh,
    pub report: Value,
}

/// Tessellate saved visible BREP members sequentially with explicit coverage.
/// Source omissions/appearance limitations return a usable partial model; an
/// empty or failed conversion returns an Error retaining the structured report.
#[cfg(feature = "occt")]
pub fn read<R: Read + Seek>(
    reader: R,
    source: &Path,
    config: crate::occt::Config,
) -> Result<Imported, Error> {
    let name = source.file_name().unwrap_or_default().to_string_lossy();
    let mut report = json!({"format":"FCStd", "source":name, "name":name, "filename":name,
        "status":"failed", "geometry_status":"failed", "units":"mm", "warnings":[],
        "geometry_warnings":[], "diagnostics":[], "objects":[], "timings_ms":{},
        "objects_loaded":0,"objects_failed":0,"properties_computed":false});
    match enabled::read_inner(reader, source, config, &mut report) {
        Ok(mesh) => Ok(Imported { mesh, report }),
        Err(message) => {
            report["status"] = json!("failed");
            report["geometry_status"] = json!("failed");
            report["coverage"]["complete"] = json!(false);
            report["error"] = json!(message);
            Err(Error { message, report })
        }
    }
}

#[cfg(feature = "occt")]
mod enabled {
    use super::*;
    use crate::{
        fcstd_archive::Object,
        mesh::{Mesh, DEFAULT_COLOR_SRGB},
        occt::{self, Config, Stats},
    };
    use std::time::Instant;
    fn validate_object(object: &Object) -> Result<(), String> {
        let m = &object.transform;
        if m.iter().any(|x| !x.is_finite())
            || m[12..15].iter().any(|x| x.abs() > 1e-9)
            || (m[15] - 1.0).abs() > 1e-9
        {
            return Err("placement must be a finite affine matrix".into());
        }
        for row in 0..3 {
            for other in 0..3 {
                let dot: f64 = (0..3).map(|j| m[row * 4 + j] * m[other * 4 + j]).sum();
                let expected = if row == other { 1.0 } else { 0.0 };
                if (dot - expected).abs() > 1e-6 {
                    return Err("only rigid ancestor placements are supported".into());
                }
            }
        }
        let determinant = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8])
            + m[2] * (m[4] * m[9] - m[5] * m[8]);
        if (determinant - 1.0).abs() > 1e-6 {
            return Err("reflected ancestor placements are unsupported".into());
        }
        if object
            .color
            .is_some_and(|c| c.iter().any(|x| !x.is_finite() || !(0.0..=1.0).contains(x)))
        {
            return Err("color must contain finite RGBA values in [0,1]".into());
        }
        Ok(())
    }

    fn sum_stats(sum: &mut Stats, value: &Stats) {
        sum.read_ms += value.read_ms;
        sum.transfer_ms += value.transfer_ms;
        sum.mesh_ms += value.mesh_ms;
        sum.extract_ms += value.extract_ms;
        sum.properties_ms += value.properties_ms;
        sum.entities += value.entities;
        sum.roots_total += value.roots_total;
        sum.roots_transferred += value.roots_transferred;
        sum.shapes += value.shapes;
        sum.solids += value.solids;
        sum.faces_total += value.faces_total;
        sum.faces_unique += value.faces_unique;
        sum.faces_meshed += value.faces_meshed;
        sum.faces_failed += value.faces_failed;
        sum.load_warnings += value.load_warnings;
        sum.load_errors += value.load_errors;
        sum.transfer_warnings += value.transfer_warnings;
        sum.transfer_errors += value.transfer_errors;
        sum.diagnostic_count += value.diagnostic_count;
        sum.status = sum.status.max(value.status);
    }

    pub(super) fn read_inner<R: Read + Seek>(
        reader: R,
        source: &Path,
        mut config: Config,
        report: &mut Value,
    ) -> Result<Mesh, String> {
        let start = Instant::now();
        config.validate()?;
        config.max_vertices = config.max_vertices.min(2_000_000);
        config.max_triangles = config.max_triangles.min(3_000_000);
        if config.compute_properties != 0 {
            return Err(
                "exact document properties are unavailable for FCStd saved-state previews".into(),
            );
        }
        let mut archive = Archive::open(reader)?;
        report["archive_bytes"] = json!(archive.archive_bytes());
        let scene = archive.scene()?;
        let mut geometry_partial = !scene.geometry_warnings.is_empty();
        let appearance_complete = scene.appearance_warnings.is_empty();
        report["appearance"] =
            json!({"complete":appearance_complete,"warnings":scene.appearance_warnings});
        report["selected_objects"] = json!(scene.objects);
        report["skipped"] = json!(scene.skipped);
        let mut geometry_warnings = scene.geometry_warnings;
        let mut warnings = scene.warnings;
        let mut diagnostics = Vec::<String>::new();
        let mut objects = Vec::<Value>::new();
        let mut native = Stats::default();
        let mut positions = Vec::<f64>::new();
        let mut normals = Vec::<f32>::new();
        let mut colors = Vec::<f32>::new();
        let mut indices = Vec::<u32>::new();
        let mut loaded_count = 0;
        let mut failed_count = 0;
        let mut source_position_error = 0.0_f64;
        let mut copy_ms = 0.0;
        report["settings"] = json!(config);
        report["backend"] = json!(occt::version());
        report["objects_total"] = json!(scene.objects.len());
        for object in scene.objects {
            let mut item = json!({"name":object.name,"label":object.label,"status":"failed"});
            let result = (|| {
                validate_object(&object)?;
                let remaining_vertices = config.max_vertices as usize - positions.len() / 3;
                let remaining_triangles = config.max_triangles as usize - indices.len() / 3;
                if remaining_vertices == 0 || remaining_triangles == 0 {
                    return Err("combined preview mesh limit reached".into());
                }
                let bytes = archive.read_brep(&object.member)?;
                let label = source.with_file_name(format!(
                    "{}#{}",
                    source.file_name().unwrap_or_default().to_string_lossy(),
                    object.name
                ));
                let mut object_config = config;
                object_config.max_vertices = remaining_vertices as u64;
                object_config.max_triangles = remaining_triangles as u64;
                let loaded = match occt::load_brep_bytes(&bytes, &label, object_config) {
                    Ok(loaded) => loaded,
                    Err(error) => {
                        if let Some(stats) = error.stats {
                            sum_stats(&mut native, &stats);
                            item["native"] = json!(stats);
                        }
                        diagnostics.extend(
                            error
                                .diagnostics
                                .iter()
                                .map(|d| format!("{}: {d}", object.name)),
                        );
                        item["diagnostics"] = json!(error.diagnostics);
                        return Err(error.message);
                    }
                };
                drop(bytes);
                sum_stats(&mut native, &loaded.stats);
                item["native"] = json!(loaded.stats);
                item["diagnostics"] = json!(loaded.diagnostics);
                diagnostics.extend(
                    loaded
                        .diagnostics
                        .iter()
                        .map(|d| format!("{}: {d}", object.name)),
                );
                let mesh = loaded.mesh;
                if mesh.vertices.len() > remaining_vertices
                    || mesh.indices.len() / 3 > remaining_triangles
                {
                    return Err("object exceeds remaining combined preview mesh limit".into());
                }
                let object_partial = loaded.stats.status != 0
                    || loaded.stats.faces_failed > 0
                    || loaded.stats.load_errors > 0
                    || loaded.stats.transfer_errors > 0;
                if object_partial {
                    geometry_partial = true;
                    let message = format!(
                        "{}: native tessellation reports partial geometry",
                        object.name
                    );
                    warnings.push(message.clone());
                    geometry_warnings.push(message);
                }
                let base = (positions.len() / 3) as u32;
                let color = object.color.unwrap_or(DEFAULT_COLOR_SRGB);
                let m = object.transform;
                for vertex in &mesh.vertices {
                    let p: [f64; 3] =
                        std::array::from_fn(|i| mesh.origin[i] + f64::from(vertex.position[i]));
                    let transformed: [f64; 3] = std::array::from_fn(|row| {
                        m[row * 4] * p[0]
                            + m[row * 4 + 1] * p[1]
                            + m[row * 4 + 2] * p[2]
                            + m[row * 4 + 3]
                    });
                    if transformed.iter().any(|x| !x.is_finite()) {
                        positions.truncate(base as usize * 3);
                        normals.truncate(base as usize * 3);
                        colors.truncate(base as usize * 4);
                        return Err("placement produces nonfinite world coordinates".into());
                    }
                    for row in 0..3 {
                        positions.push(transformed[row]);
                        normals.push(
                            (m[row * 4] * f64::from(vertex.normal[0])
                                + m[row * 4 + 1] * f64::from(vertex.normal[1])
                                + m[row * 4 + 2] * f64::from(vertex.normal[2]))
                                as f32,
                        );
                    }
                    colors.extend_from_slice(&color);
                }
                indices.extend(mesh.indices.iter().map(|index| base + index));
                source_position_error = source_position_error.max(mesh.max_position_error);
                copy_ms += loaded.copy_ms;
                if object.color.is_some() {
                    native.colored_vertices += mesh.vertices.len() as u64;
                }
                item["status"] = json!(if object_partial {
                    "partial"
                } else {
                    "complete"
                });
                item["vertices"] = json!(mesh.vertices.len());
                item["triangles"] = json!(mesh.indices.len() / 3);
                Ok::<(), String>(())
            })();
            match result {
                Ok(()) => loaded_count += 1,
                Err(error) => {
                    geometry_partial = true;
                    failed_count += 1;
                    let message = format!("{}: {error}", object.name);
                    warnings.push(message.clone());
                    geometry_warnings.push(message);
                    item["error"] = json!(error);
                }
            }
            objects.push(item);
        }

        report["archive_bytes_read"] = json!(archive.read_bytes());
        report["objects"] = json!(objects);
        report["objects_loaded"] = json!(loaded_count);
        report["objects_failed"] = json!(failed_count);
        report["warnings"] = json!(warnings);
        report["geometry_warnings"] = json!(geometry_warnings);
        report["diagnostics"] = json!(diagnostics);
        report["native"] = json!(native);
        if indices.is_empty() {
            return Err("no selected FCStd object produced triangle geometry".into());
        }
        let mut mesh =
            Mesh::from_world(&positions, &normals, &colors, &indices).map_err(|e| e.to_string())?;
        drop((positions, normals, colors, indices));
        // Native meshes were already packed around individual origins. Include
        // their first conversion error when reporting the merged packing error.
        mesh.max_position_error += source_position_error;
        if mesh.max_position_error > config.linear_deflection {
            return Err(format!(
                "merged position error {} mm exceeds requested deflection {} mm",
                mesh.max_position_error, config.linear_deflection
            ));
        }
        let metrics = mesh.metrics().map_err(|e| e.to_string())?;
        native.vertices = metrics.vertices as u64;
        native.triangles = metrics.triangles as u64;
        native.bbox_min = metrics.bounds.min;
        native.bbox_max = metrics.bounds.max;
        // Native status describes actual native calls, not source omissions or
        // appearance fidelity. Preserve its failure severity and diagnostics.
        report["native"] = json!(native);
        report["mesh"] = json!(metrics);
        report["vertices"] = json!(metrics.vertices);
        report["triangles"] = json!(metrics.triangles);
        report["bounds"] = json!(metrics.bounds);
        report["geometry_status"] = json!(if geometry_partial {
            "partial"
        } else {
            "complete"
        });
        report["status"] = json!(if geometry_partial || !appearance_complete {
            "partial"
        } else {
            "complete"
        });
        report["properties_computed"] = json!(false);
        report["coverage"] = json!({
            "complete":!geometry_partial, "objects_total":report["objects_total"],
            "objects_loaded":loaded_count, "objects_failed":failed_count,
            "faces_total":native.faces_total, "faces_meshed":native.faces_meshed,
            "faces_failed":native.faces_failed,
            "translation_errors":native.load_errors + native.transfer_errors,
            "note":"FCStd saved-state preview of the archive adapter's selected visible objects. Face counts describe attempted saved BREP imports; skipped or unsupported document objects may have unknown face counts. No document recomputation, parametric evaluation, or saved-thumbnail geometry is performed. Coordinates and tessellation deflection are in millimetres."
        });
        report["timings_ms"]["mesh_copy"] = json!(copy_ms);
        report["timings_ms"]["load_to_validated_mesh"] =
            json!(start.elapsed().as_secs_f64() * 1000.0);
        Ok(mesh)
    }
}

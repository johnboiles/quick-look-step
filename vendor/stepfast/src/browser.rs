//! Portable browser conversion for the same conservative Rust geometry paths.
//! OCCT is intentionally absent from this build. Unsupported valid CAD remains
//! an explicit request to use the native converter.
#![forbid(unsafe_code)]
use crate::{
    fast_analytic, fast_planar,
    mesh::Mesh,
    part21::{Limits, StepFile},
};
use serde_json::{json, Value};
use wasm_bindgen::prelude::*;

pub struct Prepared {
    pub mesh: Mesh,
    pub report: Value,
}

/// This ordinary Rust API is also usable by native callers and geometry tests.
/// Browser timing is measured by the host using performance.now, because the
/// wasm32-unknown-unknown standard library has no wall clock implementation.
pub fn convert(bytes: &[u8], linear: f64, angular: f64) -> Result<Prepared, String> {
    if !linear.is_finite()
        || linear <= 0.
        || !angular.is_finite()
        || !(0. ..=std::f64::consts::PI).contains(&angular)
        || angular == 0.
    {
        return Err(
            "Choose finite positive mesh tolerances; angle must be at most pi radians".into(),
        );
    }
    let indexed = StepFile::parse(
        bytes,
        Limits {
            max_file_bytes: 64 * 1024 * 1024,
            ..Default::default()
        },
    )
    .map_err(|e| e.to_string())?;
    indexed.validate_references().map_err(|e| e.to_string())?;
    let mut report = json!({"tool":"stepfast-browser","version":env!("CARGO_PKG_VERSION"),"build":env!("STEPFAST_BUILD_FINGERPRINT"),"status":"complete","bytes":bytes.len(),"units":"mm","entities":indexed.stats().entity_count,"entity_types":indexed.type_histogram(),"settings":{"linear_deflection":linear,"angular_deflection":angular},"presentation":{"vertex_colors":true,"image_textures_supported":false},"properties_computed":false});
    match crate::stored_mesh::try_mesh(
        &indexed,
        crate::stored_mesh::StoredMeshLimits {
            max_vertices: 2_000_000,
            max_triangles: 3_000_000,
        },
    ) {
        Ok(loaded) => {
            let metrics = loaded.mesh.metrics().map_err(|e| e.to_string())?;
            report["backend"] = json!("Rust stored mesh (WebAssembly)");
            report["quality"] = json!(loaded.quality);
            report["quality"]["output_position_error_mm"] = json!(metrics.max_position_error);
            report["coverage"] = json!(loaded.coverage);
            report["coverage"]["complete"] = json!(true);
            report["coverage"]["note"] = json!("Every supported source mesh item and authored triangle is imported; source tessellation accuracy is unknown and requested deflections are not applied.");
            report["fast_path"] = json!({"status":"supported","kind":"authored tessellation","unit_scale_to_mm":loaded.unit_scale_to_mm});
            report["mesh"] = json!(metrics);
            report["diagnostics"] = json!(loaded.diagnostics);
            return Ok(Prepared {
                mesh: loaded.mesh,
                report,
            });
        }
        Err(crate::stored_mesh::StoredMeshError::Unsupported(reason)) => {
            report["stored_path"] = json!({"status":"unsupported","reason":reason});
        }
        Err(error) => return Err(error.to_string()),
    }
    match fast_planar::try_surface_mesh(
        &indexed,
        fast_planar::Config {
            max_vertices: 2_000_000,
            max_triangles: 3_000_000,
            ..Default::default()
        },
    ) {
        Ok(loaded) => {
            let metrics = loaded.model.mesh.metrics().map_err(|e| e.to_string())?;
            if metrics.max_position_error > linear {
                return Err(
                    "Mesh coordinate packing exceeds the selected distance tolerance".into(),
                );
            }
            report["backend"] = json!("Rust planar surface (WebAssembly)");
            report["surface_path"] =
                json!({"status":"supported","unit_scale_to_mm":loaded.model.unit_scale_to_mm});
            report["geometry"] = json!({"kind":"planar_surface","solid_volume_mm3":null,"signed_volume_is_solid_volume":false,"note":"The mesh signed-volume field is an oriented triangle integral, not an established physical solid volume."});
            report["coverage"] = json!({"faces_total":loaded.model.faces,"faces_meshed":loaded.model.faces,"faces_failed":0,"translation_errors":0,"solids":0,"surface_models":loaded.surface_models,"open_shells":loaded.open_shells,"closed_shells":loaded.closed_shells,"boundary_edges":loaded.boundary_edges,"note":"Every source surface model, shell and face is accounted for. Closed shell labels do not establish solid validity or physical volume."});
            report["mesh"] = json!(metrics);
            report["diagnostics"] = json!(loaded.model.diagnostics);
            return Ok(Prepared {
                mesh: loaded.model.mesh,
                report,
            });
        }
        Err(fast_planar::FastPathError::Unsupported(reason)) => {
            report["surface_path"] = json!({"status":"unsupported","reason":reason});
        }
        Err(error) => return Err(error.to_string()),
    }
    match crate::fast_bezier::try_mesh(
        &indexed,
        crate::fast_bezier::Config {
            linear_deflection: linear,
            angular_deflection: angular,
            max_vertices: 2_000_000,
            max_triangles: 3_000_000,
        },
    ) {
        Ok(loaded) => {
            report["backend"] = json!("Rust bicubic surface (WebAssembly)");
            crate::surface_report::bezier(&mut report, &loaded);
            report["mesh"] = json!(loaded.model.mesh.metrics().map_err(|e| e.to_string())?);
            report["diagnostics"] = json!(loaded.model.diagnostics);
            return Ok(Prepared {
                mesh: loaded.model.mesh,
                report,
            });
        }
        Err(fast_planar::FastPathError::Unsupported(reason)) => {
            report["bezier_path"] = json!({"status":"unsupported","reason":reason});
        }
        Err(error) => return Err(error.to_string()),
    }
    let (loaded, backend) = supported_mesh(&indexed, linear, angular)?;
    let metrics = loaded.mesh.metrics().map_err(|e| e.to_string())?;
    if metrics.max_position_error > linear {
        return Err("Mesh coordinate packing exceeds the selected distance tolerance".into());
    }
    report["backend"] = json!(backend);
    report["coverage"] = json!({"faces_total":loaded.faces,"faces_meshed":loaded.faces,"faces_failed":0,"translation_errors":0,"note":"Every source face/solid is accounted for by the selected conservative Rust path."});
    report["fast_path"] = json!({"status":"supported","unit_scale_to_mm":loaded.unit_scale_to_mm,"solids":loaded.solids});
    report["mesh"] = json!(metrics);
    report["diagnostics"] = json!(loaded.diagnostics);
    Ok(Prepared {
        mesh: loaded.mesh,
        report,
    })
}

fn supported_mesh(
    indexed: &StepFile<'_>,
    linear: f64,
    angular: f64,
) -> Result<(fast_planar::FastMesh, &'static str), String> {
    let mut reasons = Vec::new();
    macro_rules! attempt {
        ($path:expr, $name:literal) => {
            match $path {
                Ok(mesh) => return Ok((mesh, concat!($name, " (WebAssembly)"))),
                Err(fast_planar::FastPathError::Unsupported(reason)) => {
                    reasons.push(format!("{}: {reason}", $name))
                }
                Err(error) => return Err(error.to_string()),
            }
        };
    }
    attempt!(
        fast_planar::try_mesh(
            indexed,
            fast_planar::Config {
                max_vertices: 2_000_000,
                max_triangles: 3_000_000,
                ..Default::default()
            }
        ),
        "Rust planar"
    );
    attempt!(
        fast_analytic::try_mesh(
            indexed,
            fast_analytic::Config {
                linear_deflection: linear,
                angular_deflection: angular,
                max_vertices: 2_000_000,
                max_triangles: 3_000_000,
            }
        ),
        "Rust analytic"
    );
    let revolution = crate::fast_cylinder::Config {
        linear_deflection: linear,
        angular_deflection: angular,
        max_vertices: 2_000_000,
        max_triangles: 3_000_000,
    };
    attempt!(
        crate::fast_cylinder::try_mesh(indexed, revolution),
        "Rust cylinder"
    );
    attempt!(crate::fast_tube::try_mesh(indexed, revolution), "Rust tube");
    attempt!(
        crate::fast_cone::try_mesh(indexed, revolution),
        "Rust frustum"
    );
    attempt!(
        crate::fast_apex::try_mesh(indexed, revolution),
        "Rust apex cone"
    );
    attempt!(
        crate::fast_rounded_prism::try_mesh(indexed, revolution),
        "Rust rounded prism"
    );
    attempt!(
        crate::assembly::try_mesh(
            indexed,
            crate::assembly::Config {
                linear_deflection: linear,
                angular_deflection: angular,
                max_vertices: 2_000_000,
                max_triangles: 3_000_000,
            }
        ),
        "Rust assembly"
    );
    Err(format!(
        "This STEP file needs the native converter. Browser paths: {}",
        reasons.join("; ")
    ))
}

/// Return STWEB002 + u32 little-endian JSON byte count + JSON, zero-padded to
/// an eight-byte boundary, followed by unchanged STEPMSH1 bytes. The aligned
/// payload permits typed views over the transferred buffer without copying it.
#[wasm_bindgen]
pub fn mesh_step(bytes: &[u8], linear: f64, angular: f64) -> Result<Vec<u8>, JsValue> {
    encode(convert(bytes, linear, angular).map_err(|e| JsValue::from_str(&e))?)
        .map_err(|e| JsValue::from_str(&e))
}
pub fn encode(prepared: Prepared) -> Result<Vec<u8>, String> {
    let metadata = serde_json::to_vec(&prepared.report).map_err(|e| e.to_string())?;
    let count = u32::try_from(metadata.len()).map_err(|_| "browser report is too large")?;
    let mesh_size = crate::import::encoded_size(
        prepared.mesh.vertices.len(),
        prepared.mesh.indices.len() / 3,
        crate::import::Limits::default(),
    )
    .map_err(|e| e.to_string())?;
    let mesh_offset = 12usize
        .checked_add(metadata.len())
        .and_then(|n| n.checked_add(7))
        .map(|n| n & !7)
        .ok_or("browser frame size overflow")?;
    let frame_size = mesh_offset
        .checked_add(mesh_size)
        .ok_or("browser frame size overflow")?;
    let mut bytes = Vec::with_capacity(frame_size);
    bytes.extend_from_slice(b"STWEB002");
    bytes.extend_from_slice(&count.to_le_bytes());
    bytes.extend_from_slice(&metadata);
    bytes.resize(mesh_offset, 0);
    crate::export::write_sfmesh(&prepared.mesh, &mut bytes).map_err(|e| e.to_string())?;
    Ok(bytes)
}
#[wasm_bindgen]
pub fn browser_version() -> String {
    format!(
        "STEPfast {} / {}",
        env!("CARGO_PKG_VERSION"),
        env!("STEPFAST_BUILD_FINGERPRINT")
    )
}

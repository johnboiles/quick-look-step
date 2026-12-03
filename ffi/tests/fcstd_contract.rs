//! Ordinary authored FCStd files through the owned C boundary. Provider tests
//! are explicit opt-in; they never discover or load an installed FreeCAD.
use std::{
    ffi::{CStr, CString},
    mem::MaybeUninit,
    path::{Path, PathBuf},
};
use stepfast_ffi::*;

struct Snapshot {
    view: QLSFView,
    vertices: Vec<QLSFVertex>,
    indices: Vec<u32>,
    error: String,
    diagnostics: String,
    metadata: serde_json::Value,
}

fn fixture(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../vendor/stepfast/fixtures/fcstd-preview")
        .join(name)
}

fn capture(path: &Path, with_provider: bool, config: QLSFConfig) -> Snapshot {
    let path = CString::new(path.to_str().unwrap()).unwrap();
    let provider = with_provider.then(|| {
        let selected = std::env::var("QUICKISH_FCSTD_TEST_PROVIDER")
            .expect("set QUICKISH_FCSTD_TEST_PROVIDER to the explicit BREP-capable provider");
        assert!(Path::new(&selected).is_absolute());
        CString::new(selected).unwrap()
    });
    let model = unsafe {
        qlsf_load_file(
            path.as_ptr(),
            provider.as_ref().map_or(std::ptr::null(), |p| p.as_ptr()),
            &config,
        )
    };
    assert!(!model.is_null());
    let mut output = MaybeUninit::<QLSFView>::uninit();
    assert_eq!(unsafe { qlsf_get_view(model, output.as_mut_ptr()) }, 1);
    let view = unsafe { output.assume_init() };
    let error = unsafe { CStr::from_ptr(view.error) }
        .to_str()
        .unwrap()
        .to_owned();
    let diagnostics = unsafe { CStr::from_ptr(view.diagnostics) }
        .to_str()
        .unwrap()
        .to_owned();
    let metadata_pointer = unsafe { qlsf_metadata_json(model) };
    assert!(!metadata_pointer.is_null());
    assert_eq!(metadata_pointer, unsafe { qlsf_metadata_json(model) });
    let metadata: serde_json::Value = serde_json::from_str(
        unsafe { CStr::from_ptr(metadata_pointer) }
            .to_str()
            .unwrap(),
    )
    .unwrap();
    let (vertices, indices) = if view.status <= 1 {
        assert!(view.vertex_count > 0 && view.index_count > 0);
        assert!(!view.vertices.is_null() && !view.indices.is_null());
        assert_eq!(view.index_count % 3, 0);
        (
            unsafe { std::slice::from_raw_parts(view.vertices, view.vertex_count as usize) }
                .to_vec(),
            unsafe { std::slice::from_raw_parts(view.indices, view.index_count as usize) }.to_vec(),
        )
    } else {
        assert_eq!(view.status, 2);
        assert_eq!((view.vertex_count, view.index_count), (0, 0));
        assert!(view.vertices.is_null() && view.indices.is_null());
        (Vec::new(), Vec::new())
    };
    unsafe {
        qlsf_free(model);
    }
    // Only copied values are examined after releasing the owner.
    assert!(indices
        .iter()
        .all(|index| (*index as usize) < vertices.len()));
    Snapshot {
        view,
        vertices,
        indices,
        error,
        diagnostics,
        metadata,
    }
}

fn configured() -> QLSFConfig {
    QLSFConfig {
        max_threads: 1,
        ..Default::default()
    }
}

fn bounds(result: &Snapshot, min: [f64; 3], max: [f64; 3]) {
    for (actual, expected) in result
        .view
        .bounds_min
        .iter()
        .chain(&result.view.bounds_max)
        .zip(min.iter().chain(&max))
    {
        assert!((actual - expected).abs() < 1e-5, "{actual} != {expected}");
    }
}

fn imported(name: &str, status: u32, geometry: &str, appearance_complete: bool) -> Snapshot {
    let result = capture(&fixture(name), true, configured());
    assert_eq!(result.view.status, status, "{}", result.error);
    assert_eq!(result.metadata["geometry_status"], geometry);
    assert_eq!(
        result.metadata["appearance"]["complete"],
        appearance_complete
    );
    assert_eq!(
        result.metadata["status"],
        if status == 0 { "complete" } else { "partial" }
    );
    assert_eq!(
        result.view.faces_total,
        result.metadata["coverage"]["faces_total"].as_u64().unwrap()
    );
    assert_eq!(
        result.view.faces_meshed,
        result.metadata["coverage"]["faces_meshed"]
            .as_u64()
            .unwrap()
    );
    for warning in result.metadata["warnings"].as_array().unwrap() {
        assert!(result.diagnostics.contains(warning.as_str().unwrap()));
    }
    if status == 1 {
        assert!(!result.error.is_empty());
        assert!(result.error.contains("partial-preview support"));
    }
    result
}

#[test]
fn missing_explicit_provider_is_an_owned_error() {
    assert!(unsafe { qlsf_metadata_json(std::ptr::null()) }.is_null());
    let result = capture(&fixture("placed-box.FCStd"), false, configured());
    assert_eq!(result.view.status, 2);
    assert_eq!(result.metadata["geometry_status"], "failed");
    assert!(result.error.contains("explicit bundled native provider"));
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn complete_saved_box_preserves_bounds_color_and_owner() {
    let result = imported("placed-box.FCStd", 0, "complete", true);
    assert_eq!((result.view.faces_total, result.view.faces_meshed), (6, 6));
    assert_eq!(result.view.solids, 1);
    assert_eq!(result.indices.len(), 36);
    bounds(&result, [80., 200., 300.], [100., 210., 330.]);
    assert!(result
        .vertices
        .iter()
        .all(|v| v.color == [0.2, 0.6, 0.8, 0.75]));
    assert!(result.error.is_empty());
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn appearance_only_partial_does_not_claim_missing_geometry() {
    let result = imported("nested-parts.FCStd", 1, "complete", false);
    assert_eq!(result.metadata["coverage"]["complete"], true);
    assert!(result.error.contains("geometry is complete"));
    bounds(&result, [89., 1., 3.], [92., 3., 7.]);
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn source_geometry_omission_remains_partial_with_complete_imported_faces() {
    let result = imported("mixed-link.FCStd", 1, "partial", true);
    assert_eq!(result.view.faces_total, result.view.faces_meshed);
    assert_eq!(result.metadata["coverage"]["complete"], false);
    assert_eq!(result.metadata["native"]["status"], 0);
    assert!(result.error.contains("geometry is incomplete"));
    assert!(result.metadata["geometry_warnings"]
        .to_string()
        .contains("LocalLink"));
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn failed_native_point_retains_box_and_failure_report() {
    let result = imported("box-and-point.FCStd", 1, "partial", true);
    assert_eq!(result.metadata["coverage"]["objects_failed"], 1);
    assert_ne!(result.metadata["native"]["status"], 0);
    assert!(result.metadata["objects"]
        .to_string()
        .contains("VisiblePoint"));
    assert_eq!(result.indices.len(), 36);
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn unsupported_link_only_document_has_no_usable_arrays() {
    let result = capture(&fixture("local-link.FCStd"), true, configured());
    assert_eq!(result.view.status, 2);
    assert!(!result.error.is_empty());
    assert!(result.metadata.to_string().contains("LocalLink"));
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn uppercase_extension_selects_fcstd() {
    let directory = std::env::temp_dir().join(format!("quickish-fcstd-ffi-{}", std::process::id()));
    std::fs::create_dir(&directory).unwrap();
    let copied = directory.join("box.FCSTD");
    std::fs::copy(fixture("placed-box.FCStd"), &copied).unwrap();
    let result = capture(&copied, true, configured());
    std::fs::remove_file(copied).unwrap();
    std::fs::remove_dir(directory).unwrap();
    assert_eq!(result.view.status, 0, "{}", result.error);
    assert_eq!(result.indices.len(), 36);
}

#[test]
#[ignore = "requires QUICKISH_FCSTD_TEST_PROVIDER; run with --include-ignored"]
fn ordinary_box_respects_requested_output_limit() {
    let config = QLSFConfig {
        max_vertices: 1,
        ..configured()
    };
    let result = capture(&fixture("placed-box.FCStd"), true, config);
    assert_eq!(result.view.status, 2);
    assert!(!result.error.is_empty());
    assert_ne!(result.metadata, serde_json::json!({}));
}

#[test]
fn ordinary_archive_respects_requested_file_limit() {
    let config = QLSFConfig {
        max_file_bytes: 1,
        ..configured()
    };
    let result = capture(&fixture("placed-box.FCStd"), false, config);
    assert_eq!(result.view.status, 2);
    assert!(result.error.contains("byte limit"));
}

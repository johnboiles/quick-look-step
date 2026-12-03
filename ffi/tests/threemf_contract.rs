//! Ordinary authored 3MF packages through the public owned C boundary.
use std::{
    ffi::{CStr, CString},
    fs::File,
    mem::MaybeUninit,
    path::Path,
};
use stepfast_ffi::*;

fn check(name: &str, triangles: u64, bounds: [[f64; 3]; 2]) {
    let source = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../vendor/stepfast/fixtures/threemf")
        .join(name);
    let expected =
        stepfast::threemf::read(File::open(&source).unwrap(), Default::default()).unwrap();
    let path = CString::new(source.to_str().unwrap()).unwrap();
    let config = QLSFConfig {
        max_threads: 1,
        ..Default::default()
    };
    // No native provider is supplied: 3MF is independent of OCCT.
    let model = unsafe { qlsf_load_file(path.as_ptr(), std::ptr::null(), &config) };
    assert!(!model.is_null());
    let mut out = MaybeUninit::<QLSFView>::uninit();
    assert_eq!(unsafe { qlsf_get_view(model, out.as_mut_ptr()) }, 1);
    let view = unsafe { out.assume_init() };
    assert_eq!(
        view.status,
        0,
        "{}",
        unsafe { CStr::from_ptr(view.error) }.to_str().unwrap()
    );
    assert_eq!(
        (view.faces_total, view.faces_meshed, view.solids),
        (0, 0, 0)
    );
    assert_eq!(view.index_count, triangles * 3);
    assert_eq!(view.vertex_count, triangles * 3);
    assert_eq!([view.bounds_min, view.bounds_max], bounds);
    let backend = unsafe { CStr::from_ptr(view.backend) }
        .to_str()
        .unwrap()
        .to_owned();
    let diagnostics = unsafe { CStr::from_ptr(view.diagnostics) }
        .to_str()
        .unwrap()
        .to_owned();
    let vertices =
        unsafe { std::slice::from_raw_parts(view.vertices, view.vertex_count as usize) }.to_vec();
    let indices =
        unsafe { std::slice::from_raw_parts(view.indices, view.index_count as usize) }.to_vec();
    unsafe { qlsf_free(model) };
    // All owner-backed values have been copied before destruction.
    assert_eq!(backend, "Rust 3MF mesh");
    assert_eq!(indices, expected.mesh.indices);
    assert_eq!(view.origin, expected.mesh.origin);
    for (actual, expected) in vertices.iter().zip(&expected.mesh.vertices) {
        assert_eq!(actual.position, expected.position);
        assert_eq!(actual.normal, expected.normal);
        assert_eq!(actual.color, expected.color);
    }
    for warning in &expected.report.warnings {
        assert!(diagnostics.contains(warning));
    }
    assert!(diagnostics.contains("all supported build-reachable instances included"));
    assert!(diagnostics.contains("Source accuracy unknown; requested deflections not applied"));
    assert!(diagnostics.contains(&format!(
        "{} mesh instances",
        expected.report.mesh_instances
    )));
    assert!(diagnostics.contains("f32 packing displacement:"));
}

#[test]
fn assembly_preserves_instances_units_colors_and_owned_buffers() {
    check("colored-assembly.3mf", 108, [[0., 0., 0.], [40., 46., 15.]]);
}

#[test]
fn gradient_preserves_corner_colors_and_owned_buffers() {
    check(
        "gradient-tetrahedron.3mf",
        4,
        [[0., 0., 0.], [20., 20., 30.]],
    );
}

#[test]
fn valid_required_beam_extension_returns_explicit_error_without_partial_mesh() {
    let source = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../vendor/stepfast/fixtures/threemf/required-beam-lattice.3mf");
    let path = CString::new(source.to_str().unwrap()).unwrap();
    let model = unsafe { qlsf_load_file(path.as_ptr(), std::ptr::null(), std::ptr::null()) };
    assert!(!model.is_null());
    let mut out = MaybeUninit::<QLSFView>::uninit();
    assert_eq!(unsafe { qlsf_get_view(model, out.as_mut_ptr()) }, 1);
    let view = unsafe { out.assume_init() };
    let error = unsafe { CStr::from_ptr(view.error) }
        .to_str()
        .unwrap()
        .to_owned();
    assert_eq!(view.status, 2);
    assert_eq!((view.vertex_count, view.index_count), (0, 0));
    assert!(view.vertices.is_null() && view.indices.is_null());
    unsafe { qlsf_free(model) };
    assert!(error.contains("unsupported required extension"), "{error}");
}

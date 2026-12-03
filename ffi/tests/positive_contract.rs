//! Ordinary valid-model checks only; all buffers obey the documented C contract.
use std::{
    ffi::{CStr, CString},
    mem::{size_of, MaybeUninit},
    path::Path,
};
use stepfast_ffi::*;
#[test]
fn valid_box_owner_and_c_layout() {
    assert_eq!(qlsf_abi_version(), 1);
    assert_eq!(size_of::<QLSFVertex>(), 40);
    assert_eq!(size_of::<QLSFConfig>(), 48);
    assert_eq!(size_of::<QLSFView>(), 160);
    let source = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../vendor/stepfast/fixtures/generated/box.step");
    let path = CString::new(source.to_str().unwrap()).unwrap();
    let config = QLSFConfig {
        max_threads: 1,
        ..Default::default()
    };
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
        (6, 6, 1)
    );
    assert_eq!(view.index_count, 36);
    assert_eq!(
        unsafe { CStr::from_ptr(view.backend) }.to_str().unwrap(),
        "Rust planar"
    );
    let vertices =
        unsafe { std::slice::from_raw_parts(view.vertices, view.vertex_count as usize) }.to_vec();
    let indices =
        unsafe { std::slice::from_raw_parts(view.indices, view.index_count as usize) }.to_vec();
    let mut second = MaybeUninit::<QLSFView>::uninit();
    assert_eq!(unsafe { qlsf_get_view(model, second.as_mut_ptr()) }, 1);
    assert_eq!(unsafe { second.assume_init() }.vertices, view.vertices);
    unsafe {
        qlsf_free(model);
    }
    assert_eq!(vertices.len(), 24);
    assert_eq!(indices.len(), 36);
    assert!(vertices
        .iter()
        .all(|v| v.color == stepfast::mesh::DEFAULT_COLOR_SRGB));
    assert!(indices.iter().all(|i| (*i as usize) < vertices.len()));
}

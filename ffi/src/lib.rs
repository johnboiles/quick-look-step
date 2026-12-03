//! Owned QuickLook C boundary for the pinned STEPfast core.
//! No geometry arrays transfer allocator ownership across this boundary.
#![deny(unsafe_op_in_unsafe_fn)]
use std::{
    ffi::{c_char, CStr, CString},
    fs::File,
    io::{self, Read, Seek, SeekFrom},
    panic::{catch_unwind, AssertUnwindSafe},
    path::Path,
    ptr,
};
use stepfast::{
    fast_planar::{FastMesh, FastPathError},
    mesh::Mesh,
    part21::{Limits, StepFile},
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct QLSFConfig {
    pub linear_deflection: f64,
    pub angular_deflection: f64,
    pub max_file_bytes: u64,
    pub max_vertices: u64,
    pub max_triangles: u64,
    pub max_threads: u32,
    pub reserved: u32,
}
impl Default for QLSFConfig {
    fn default() -> Self {
        Self {
            linear_deflection: 0.1,
            angular_deflection: 0.3,
            max_file_bytes: 256 * 1024 * 1024,
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
            max_threads: 4,
            reserved: 0,
        }
    }
}
impl QLSFConfig {
    fn validate(self) -> Result<Self, String> {
        if !self.linear_deflection.is_finite()
            || self.linear_deflection <= 0.
            || !self.angular_deflection.is_finite()
            || self.angular_deflection <= 0.
            || self.angular_deflection > std::f64::consts::PI
            || !(1..=4).contains(&self.max_threads)
            || self.reserved != 0
            || !(1..=1024 * 1024 * 1024).contains(&self.max_file_bytes)
            || !(1..=u32::MAX as u64).contains(&self.max_vertices)
            || !(1..=u32::MAX as u64).contains(&self.max_triangles)
        {
            return Err("invalid STEPfast tolerance, limit or worker configuration".into());
        }
        usize::try_from(self.max_file_bytes).map_err(|_| "file limit exceeds address space")?;
        usize::try_from(self.max_vertices).map_err(|_| "vertex limit exceeds address space")?;
        usize::try_from(self.max_triangles).map_err(|_| "triangle limit exceeds address space")?;
        Ok(self)
    }
}
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct QLSFVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
}
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct QLSFView {
    pub vertices: *const QLSFVertex,
    pub indices: *const u32,
    pub vertex_count: u64,
    pub index_count: u64,
    pub origin: [f64; 3],
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
    pub faces_total: u64,
    pub faces_meshed: u64,
    pub solids: u64,
    pub backend: *const c_char,
    pub diagnostics: *const c_char,
    pub error: *const c_char,
    pub status: u32,
    pub reserved: u32,
}

pub struct QLSFModel {
    vertices: Vec<QLSFVertex>,
    indices: Vec<u32>,
    origin: [f64; 3],
    bounds_min: [f64; 3],
    bounds_max: [f64; 3],
    faces: u64,
    faces_meshed: u64,
    solids: u64,
    backend: CString,
    diagnostics: CString,
    error: CString,
    metadata: CString,
    status: u32,
}
fn ctext(text: impl AsRef<str>) -> CString {
    CString::new(text.as_ref().replace('\0', "\\0")).expect("NUL bytes replaced")
}
impl QLSFModel {
    fn failed(error: String) -> Self {
        Self {
            vertices: Vec::new(),
            indices: Vec::new(),
            origin: [0.; 3],
            bounds_min: [0.; 3],
            bounds_max: [0.; 3],
            faces: 0,
            faces_meshed: 0,
            solids: 0,
            backend: ctext("STEPfast"),
            diagnostics: ctext(""),
            error: ctext(error),
            metadata: ctext("{}"),
            status: 2,
        }
    }
    fn view(&self) -> QLSFView {
        QLSFView {
            vertices: if self.vertices.is_empty() {
                ptr::null()
            } else {
                self.vertices.as_ptr()
            },
            indices: if self.indices.is_empty() {
                ptr::null()
            } else {
                self.indices.as_ptr()
            },
            vertex_count: self.vertices.len() as u64,
            index_count: self.indices.len() as u64,
            origin: self.origin,
            bounds_min: self.bounds_min,
            bounds_max: self.bounds_max,
            faces_total: self.faces,
            faces_meshed: self.faces_meshed,
            solids: self.solids,
            backend: self.backend.as_ptr(),
            diagnostics: self.diagnostics.as_ptr(),
            error: self.error.as_ptr(),
            status: self.status,
            reserved: 0,
        }
    }
}
struct Converted {
    mesh: Mesh,
    backend: String,
    diagnostics: Vec<String>,
    faces: usize,
    solids: usize,
    authored: bool,
}
impl Converted {
    fn fast(model: FastMesh, backend: &str) -> Self {
        Self {
            mesh: model.mesh,
            backend: backend.into(),
            diagnostics: model.diagnostics,
            faces: model.faces,
            solids: model.solids,
            authored: false,
        }
    }
    fn finish(mut self, config: QLSFConfig) -> Result<QLSFModel, String> {
        let metrics = self.mesh.metrics().map_err(|e| e.to_string())?;
        if self.mesh.vertices.len() as u64 > config.max_vertices
            || (self.mesh.indices.len() / 3) as u64 > config.max_triangles
        {
            return Err("output mesh exceeds configured limits".into());
        }
        if !self.authored && metrics.max_position_error > config.linear_deflection {
            return Err(format!(
                "f32 position error {} mm exceeds requested deflection {} mm",
                metrics.max_position_error, config.linear_deflection
            ));
        }
        if metrics.degenerate_triangles > 0 {
            let note = format!(
                "{} zero-area triangles in tessellation",
                metrics.degenerate_triangles
            );
            if !self.diagnostics.contains(&note) {
                self.diagnostics.push(note);
            }
        }
        if metrics.zero_normals > 0 {
            let note = format!(
                "{} zero vertex normals in tessellation",
                metrics.zero_normals
            );
            if !self.diagnostics.contains(&note) {
                self.diagnostics.push(note);
            }
        }
        let vertices = self
            .mesh
            .vertices
            .into_iter()
            .map(|v| QLSFVertex {
                position: v.position,
                normal: v.normal,
                color: v.color,
            })
            .collect();
        Ok(QLSFModel {
            vertices,
            indices: self.mesh.indices,
            origin: self.mesh.origin,
            bounds_min: metrics.bounds.min,
            bounds_max: metrics.bounds.max,
            faces: self.faces as u64,
            faces_meshed: self.faces as u64,
            solids: self.solids as u64,
            backend: ctext(self.backend),
            diagnostics: ctext(self.diagnostics.join("\n")),
            error: ctext(""),
            metadata: ctext("{}"),
            status: 0,
        })
    }
}

fn convert(
    bytes: &[u8],
    path: &Path,
    native_enabled: bool,
    config: QLSFConfig,
) -> Result<Converted, String> {
    let indexed = StepFile::parse(
        bytes,
        Limits {
            max_file_bytes: config.max_file_bytes as usize,
            ..Default::default()
        },
    )
    .map_err(|e| e.to_string())?;
    indexed.validate_references().map_err(|e| e.to_string())?;
    let max_vertices = config.max_vertices as usize;
    let max_triangles = config.max_triangles as usize;
    let mut unsupported = Vec::new();
    match stepfast::stored_mesh::try_mesh(
        &indexed,
        stepfast::stored_mesh::StoredMeshLimits {
            max_vertices,
            max_triangles,
        },
    ) {
        Ok(model) => {
            let mut diagnostics = model.diagnostics;
            diagnostics.push(format!("Authored tessellation: {} source items, {} triangles; source accuracy unknown, requested deflections not applied.",
                                      model.coverage.authored_triangle_items_total, model.coverage.authored_triangles_total));
            return Ok(Converted {
                mesh: model.mesh,
                backend: "Rust stored mesh".into(),
                diagnostics,
                faces: 0,
                solids: model.coverage.authored_solids,
                authored: true,
            });
        }
        Err(stepfast::stored_mesh::StoredMeshError::Unsupported(reason)) => {
            unsupported.push(reason)
        }
        Err(error) => return Err(error.to_string()),
    }
    let planar = stepfast::fast_planar::Config {
        max_vertices,
        max_triangles,
        ..Default::default()
    };
    macro_rules! attempt {
        ($backend:literal, $value:expr) => {
            match $value {
                Ok(model) => return Ok(Converted::fast(model, $backend)),
                Err(FastPathError::Unsupported(reason)) => unsupported.push(reason),
                Err(error) => return Err(error.to_string()),
            }
        };
    }
    // Preserve the pinned CLI's complete-geometry path ordering.
    attempt!(
        "Rust planar",
        stepfast::fast_planar::try_mesh(&indexed, planar)
    );
    attempt!(
        "Rust planar surface",
        stepfast::fast_planar::try_surface_mesh(&indexed, planar).map(|s| s.model)
    );
    attempt!(
        "Rust bicubic surface",
        stepfast::fast_bezier::try_mesh(
            &indexed,
            stepfast::fast_bezier::Config {
                linear_deflection: config.linear_deflection,
                angular_deflection: config.angular_deflection,
                max_vertices,
                max_triangles,
            }
        )
        .map(|s| s.model)
    );
    attempt!(
        "Rust analytic",
        stepfast::fast_analytic::try_mesh(
            &indexed,
            stepfast::fast_analytic::Config {
                linear_deflection: config.linear_deflection,
                angular_deflection: config.angular_deflection,
                max_vertices,
                max_triangles,
            }
        )
    );
    let revolution = stepfast::fast_cylinder::Config {
        linear_deflection: config.linear_deflection,
        angular_deflection: config.angular_deflection,
        max_vertices,
        max_triangles,
    };
    attempt!(
        "Rust cylinder",
        stepfast::fast_cylinder::try_mesh(&indexed, revolution)
    );
    attempt!(
        "Rust tube",
        stepfast::fast_tube::try_mesh(&indexed, revolution)
    );
    attempt!(
        "Rust frustum",
        stepfast::fast_cone::try_mesh(&indexed, revolution)
    );
    attempt!(
        "Rust apex cone",
        stepfast::fast_apex::try_mesh(&indexed, revolution)
    );
    attempt!(
        "Rust rounded prism",
        stepfast::fast_rounded_prism::try_mesh(&indexed, revolution)
    );
    attempt!(
        "Rust assembly",
        stepfast::assembly::try_mesh_with_threads(
            &indexed,
            stepfast::assembly::Config {
                linear_deflection: config.linear_deflection,
                angular_deflection: config.angular_deflection,
                max_vertices,
                max_triangles,
            },
            config.max_threads
        )
    );
    if !native_enabled {
        return Err(format!(
            "Complete Rust geometry unavailable; native bundle provider required. {}",
            unsupported.join("; ")
        ));
    }
    let has_images = indexed
        .type_histogram()
        .keys()
        .any(|name| name.contains("TEXTURE") || name.contains("IMAGE"));
    drop(indexed);
    let mut native = stepfast::occt::Config::default();
    native.linear_deflection = config.linear_deflection;
    native.angular_deflection = config.angular_deflection;
    native.max_vertices = config.max_vertices;
    native.max_triangles = config.max_triangles;
    native.parallel = u32::from(config.max_threads > 1);
    native.max_threads = config.max_threads;
    native.compute_properties = 0;
    let loaded = stepfast::occt::load_bytes(bytes, path, native)
        .map_err(|e| format!("{}\n{}", e.message, e.diagnostics.join("\n")))?;
    let stats = loaded.stats;
    if stats.status != 0
        || stats.faces_failed != 0
        || stats.load_errors != 0
        || stats.transfer_errors != 0
        || stats.faces_total != stats.faces_meshed
        || stats.roots_total != stats.roots_transferred
    {
        return Err(format!(
            "Native import is incomplete; preview withheld (faces {}/{}, roots {}/{}).\n{}",
            stats.faces_meshed,
            stats.faces_total,
            stats.roots_transferred,
            stats.roots_total,
            loaded.diagnostics.join("\n")
        ));
    }
    let mut diagnostics = loaded.diagnostics;
    if has_images {
        diagnostics
            .push("STEP image/texture entities detected; image textures are not rendered".into());
    }
    Ok(Converted {
        mesh: loaded.mesh,
        backend: stepfast::occt::version(),
        diagnostics,
        faces: stats.faces_total as usize,
        solids: stats.solids as usize,
        authored: false,
    })
}

/// Exposes only the file extent already checked against QLSFConfig. ZIP readers
/// need seeking, so Read::take alone cannot enforce this archive input limit.
struct ArchiveInput {
    file: File,
    length: u64,
    position: u64,
}
impl Read for ArchiveInput {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        let count = bytes.len().min((self.length - self.position) as usize);
        let read = self.file.read(&mut bytes[..count])?;
        self.position += read as u64;
        Ok(read)
    }
}
impl Seek for ArchiveInput {
    fn seek(&mut self, from: SeekFrom) -> io::Result<u64> {
        let position = match from {
            SeekFrom::Start(position) => Some(position),
            SeekFrom::Current(offset) => self.position.checked_add_signed(offset),
            SeekFrom::End(offset) => self.length.checked_add_signed(offset),
        }
        .filter(|position| *position <= self.length)
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "archive seek exceeds checked input extent",
            )
        })?;
        self.file.seek(SeekFrom::Start(position))?;
        self.position = position;
        Ok(position)
    }
}

fn fcstd_diagnostics(report: &serde_json::Value) -> Vec<String> {
    let mut diagnostics = Vec::new();
    for key in ["warnings", "diagnostics"] {
        for value in report[key].as_array().into_iter().flatten() {
            if let Some(message) = value.as_str() {
                if !diagnostics.iter().any(|existing| existing == message) {
                    diagnostics.push(message.to_owned());
                }
            }
        }
    }
    diagnostics
}

fn fcstd_failed(message: String, report: serde_json::Value) -> QLSFModel {
    let mut model = QLSFModel::failed(message);
    model.backend = ctext("Rust FCStd saved state + OCCT");
    model.diagnostics = ctext(fcstd_diagnostics(&report).join("\n"));
    model.metadata = ctext(report.to_string());
    model
}

fn load_fcstd(
    file: File,
    length: u64,
    path: &Path,
    bridge: Option<&str>,
    config: QLSFConfig,
) -> QLSFModel {
    // A missing explicit provider never falls back to a developer's installed
    // FreeCAD or a process environment override at this C boundary.
    let selected = bridge
        .ok_or_else(|| {
            "FCStd saved BREP preview requires an explicit bundled native provider".to_owned()
        })
        .and_then(|bridge| stepfast::occt::configure_bridge_path(Path::new(bridge)));
    if let Err(message) = selected {
        return fcstd_failed(
            message.clone(),
            serde_json::json!({
                "format": "FCStd", "status": "failed", "geometry_status": "failed",
                "warnings": [message], "geometry_warnings": [message],
                "error": message,
            }),
        );
    }
    let mut native = stepfast::occt::Config::default();
    native.linear_deflection = config.linear_deflection;
    native.angular_deflection = config.angular_deflection;
    native.max_vertices = config.max_vertices;
    native.max_triangles = config.max_triangles;
    native.parallel = u32::from(config.max_threads > 1);
    native.max_threads = config.max_threads;
    native.compute_properties = 0;
    let imported = match stepfast::fcstd::read(
        ArchiveInput {
            file,
            length,
            position: 0,
        },
        path,
        native,
    ) {
        Ok(imported) => imported,
        Err(error) => return fcstd_failed(error.message, error.report),
    };
    let mut report = imported.report;
    let complete = report["status"] == "complete"
        && report["geometry_status"] == "complete"
        && report["appearance"]["complete"] == true;
    if imported.mesh.vertices.is_empty()
        || imported.mesh.indices.is_empty()
        || !matches!(
            report["geometry_status"].as_str(),
            Some("complete" | "partial")
        )
    {
        let message = "FCStd import returned no usable triangle preview".to_owned();
        report["ffi_error"] = serde_json::Value::String(message.clone());
        return fcstd_failed(message, report);
    }
    let faces_total = report["coverage"]["faces_total"].as_u64().unwrap_or(0);
    let faces_meshed = report["coverage"]["faces_meshed"].as_u64().unwrap_or(0);
    let solids = report["native"]["solids"].as_u64().unwrap_or(0);
    let converted = Converted {
        mesh: imported.mesh,
        backend: "Rust FCStd saved state + OCCT".into(),
        diagnostics: fcstd_diagnostics(&report),
        faces: faces_total as usize,
        solids: solids as usize,
        authored: false,
    };
    match converted.finish(config) {
        Ok(mut model) => {
            model.faces_meshed = faces_meshed;
            model.status = u32::from(!complete);
            if !complete {
                let reason = if report["geometry_status"] == "complete" {
                    "FCStd appearance is approximate; geometry is complete."
                } else {
                    "FCStd geometry is incomplete."
                };
                model.error = ctext(format!("{reason} A viewer with explicit partial-preview support is required; inspect qlsf_metadata_json for details."));
            }
            model.metadata = ctext(report.to_string());
            model
        }
        Err(message) => {
            report["ffi_error"] = serde_json::Value::String(message.clone());
            fcstd_failed(message, report)
        }
    }
}

fn load(path: &str, bridge: Option<&str>, config: QLSFConfig) -> Result<QLSFModel, String> {
    let config = config.validate()?;
    let path = Path::new(path);
    let mut file = File::open(path).map_err(|e| e.to_string())?;
    let metadata = file.metadata().map_err(|e| e.to_string())?;
    if !metadata.is_file() {
        return Err("input must be a regular file".into());
    }
    if metadata.len() > config.max_file_bytes {
        return Err("input exceeds configured byte limit".into());
    }
    if path
        .extension()
        .and_then(|s| s.to_str())
        .is_some_and(|s| s.eq_ignore_ascii_case("fcstd"))
    {
        return Ok(load_fcstd(file, metadata.len(), path, bridge, config));
    }
    if path
        .extension()
        .and_then(|s| s.to_str())
        .is_some_and(|s| s.eq_ignore_ascii_case("3mf"))
    {
        let imported = stepfast::threemf::read(
            file,
            stepfast::threemf::Limits {
                max_package_bytes: config.max_file_bytes as usize,
                max_model_bytes: config.max_file_bytes as usize,
                max_vertices: config.max_vertices as usize,
                max_triangles: config.max_triangles as usize,
            },
        )
        .map_err(|e| e.to_string())?;
        let report = imported.report;
        let mut diagnostics = report.warnings;
        diagnostics.push(format!("Authored 3MF tessellation: {} source objects, {} source triangles, {} build items, {} mesh instances, {} output triangles; all supported build-reachable instances included. Source units: {} ({} mm per unit). Source accuracy unknown; requested deflections not applied. f32 packing displacement: {} mm.",
            report.source_objects, report.source_triangles, report.build_items, report.mesh_instances,
            report.output_triangles, report.unit, report.unit_scale_mm, imported.mesh.max_position_error));
        return Converted {
            mesh: imported.mesh,
            backend: "Rust 3MF mesh".into(),
            diagnostics,
            // The ABI reports B-rep faces and solids, not mesh/instance counts.
            faces: 0,
            solids: 0,
            authored: true,
        }
        .finish(config);
    }
    if let Some(bridge) = bridge {
        stepfast::occt::configure_bridge_path(Path::new(bridge))?;
    }
    let mut bytes = Vec::with_capacity(metadata.len() as usize);
    Read::by_ref(&mut file)
        .take(config.max_file_bytes + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > config.max_file_bytes {
        return Err("input grew beyond configured byte limit".into());
    }
    convert(&bytes, path, bridge.is_some(), config)?.finish(config)
}

#[no_mangle]
pub extern "C" fn qlsf_abi_version() -> u32 {
    1
}

/// SAFETY: a non-null output must point to writable, aligned QLSFConfig storage.
#[no_mangle]
pub unsafe extern "C" fn qlsf_default_config(output: *mut QLSFConfig) -> i32 {
    catch_unwind(AssertUnwindSafe(|| {
        if output.is_null() {
            return 0;
        }
        // SAFETY: caller's storage contract, with a checked non-null pointer.
        unsafe {
            output.write(QLSFConfig::default());
        }
        1
    }))
    .unwrap_or(0)
}

/// SAFETY: strings/config obey the documented header lifetime/alignment contract.
#[no_mangle]
pub unsafe extern "C" fn qlsf_load_file(
    path: *const c_char,
    bridge: *const c_char,
    config: *const QLSFConfig,
) -> *mut QLSFModel {
    catch_unwind(AssertUnwindSafe(|| {
        let result = (|| {
            if path.is_null() {
                return Err("null model file path".into());
            }
            // SAFETY: checked non-null; caller provides valid NUL-terminated strings.
            let path = unsafe { CStr::from_ptr(path) }
                .to_str()
                .map_err(|_| "model path must be UTF-8")?;
            let bridge = if bridge.is_null() {
                None
            } else {
                Some(
                    unsafe { CStr::from_ptr(bridge) }
                        .to_str()
                        .map_err(|_| "provider path must be UTF-8")?,
                )
            };
            // SAFETY: non-null config is valid/aligned for a copied QLSFConfig.
            let config = if config.is_null() {
                QLSFConfig::default()
            } else {
                unsafe { config.read() }
            };
            load(path, bridge, config)
        })();
        Box::into_raw(Box::new(result.unwrap_or_else(QLSFModel::failed)))
    }))
    .unwrap_or(ptr::null_mut())
}

/// SAFETY: model is a live handle; output is valid writable QLSFView storage.
#[no_mangle]
pub unsafe extern "C" fn qlsf_get_view(model: *const QLSFModel, output: *mut QLSFView) -> i32 {
    catch_unwind(AssertUnwindSafe(|| {
        if model.is_null() || output.is_null() {
            return 0;
        }
        // SAFETY: caller owns a live immutable model and a writable output slot.
        unsafe {
            output.write((&*model).view());
        }
        1
    }))
    .unwrap_or(0)
}

/// SAFETY: a non-null model is a live immutable handle. The JSON string is
/// borrowed until qlsf_free, exactly like the strings returned by qlsf_get_view.
#[no_mangle]
pub unsafe extern "C" fn qlsf_metadata_json(model: *const QLSFModel) -> *const c_char {
    catch_unwind(AssertUnwindSafe(|| {
        if model.is_null() {
            return ptr::null();
        }
        // SAFETY: the caller supplies a live handle and does not free it during access.
        unsafe { (&*model).metadata.as_ptr() }
    }))
    .unwrap_or(ptr::null())
}

/// SAFETY: model is null or exactly one still-owned handle from qlsf_load_file.
#[no_mangle]
pub unsafe extern "C" fn qlsf_free(model: *mut QLSFModel) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !model.is_null() {
            // SAFETY: recover the original Box allocation once; Vec capacities
            // remain inside it and are never inferred from the public counts.
            unsafe {
                drop(Box::from_raw(model));
            }
        }
    }));
}

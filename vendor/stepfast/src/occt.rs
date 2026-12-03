//! Audited native boundary. OCCT owns all returned pointers; Rust copies their
//! contents while a single RAII owner is alive. No cross-allocator deallocation.
use crate::mesh::Mesh;
use serde::Serialize;
use std::{
    ffi::{c_char, c_void, CStr, CString},
    path::Path,
    sync::{Mutex, OnceLock},
};

static OCCT_LOCK: Mutex<()> = Mutex::new(());

#[repr(C)]
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Config {
    pub linear_deflection: f64,
    pub angular_deflection: f64,
    pub max_vertices: u64,
    pub max_triangles: u64,
    pub parallel: u32,
    pub max_threads: u32,
    pub compute_properties: u32,
    reserved: u32,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            linear_deflection: 0.1,
            angular_deflection: 0.3,
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
            parallel: 0,
            max_threads: 4,
            compute_properties: 0,
            reserved: 0,
        }
    }
}
impl Config {
    pub fn validate(&self) -> Result<(), String> {
        if !self.linear_deflection.is_finite() || self.linear_deflection <= 0.0 {
            return Err("linear deflection must be finite and positive".into());
        }
        if !self.angular_deflection.is_finite()
            || !(0.0..=std::f64::consts::PI).contains(&self.angular_deflection)
            || self.angular_deflection == 0.0
        {
            return Err("angular deflection must be in (0,pi] radians".into());
        }
        if self.max_vertices == 0
            || self.max_vertices > u32::MAX as u64
            || self.max_triangles == 0
            || self.max_triangles > u32::MAX as u64
        {
            return Err("mesh caps must be in 1..=u32::MAX".into());
        }
        if self.parallel > 1 || self.compute_properties > 1 || !(1..=64).contains(&self.max_threads)
        {
            return Err("invalid native configuration flags/thread cap".into());
        }
        Ok(())
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct Stats {
    pub read_ms: f64,
    pub transfer_ms: f64,
    pub mesh_ms: f64,
    pub extract_ms: f64,
    pub properties_ms: f64,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub surface_area: f64,
    pub volume: f64,
    pub entities: u64,
    pub roots_total: u64,
    pub roots_transferred: u64,
    pub shapes: u64,
    pub solids: u64,
    pub faces_total: u64,
    pub faces_unique: u64,
    pub faces_meshed: u64,
    pub faces_failed: u64,
    pub vertices: u64,
    pub triangles: u64,
    pub colored_vertices: u64,
    pub load_warnings: u64,
    pub load_errors: u64,
    pub transfer_warnings: u64,
    pub transfer_errors: u64,
    pub diagnostic_count: u64,
    pub status: u32,
    reserved: u32,
}
#[repr(C)]
struct Data {
    positions: *const f64,
    normals: *const f32,
    colors: *const f32,
    indices: *const u32,
    diagnostics: *const c_char,
    stats: Stats,
}

type LoadMemoryFn =
    unsafe extern "C" fn(*const u8, u64, *const c_char, *const Config) -> *mut c_void;

struct Api {
    // Symbols remain valid because the library lives for the process lifetime.
    _library: libloading::Library,
    load_memory: LoadMemoryFn,
    // Additive capability: old ABI v2 providers remain valid for STEP imports.
    load_brep_memory: Option<LoadMemoryFn>,
    get_data: unsafe extern "C" fn(*const c_void, *mut Data) -> i32,
    free: unsafe extern "C" fn(*mut c_void),
    version: unsafe extern "C" fn() -> *const c_char,
}
static API: OnceLock<Result<Api, String>> = OnceLock::new();
// QuickLook chooses one trusted bundle provider without mutating process-wide
// environment. The same guard covers explicit selection and first lazy loading.
static SELECTED_BRIDGE: OnceLock<std::path::PathBuf> = OnceLock::new();
static BRIDGE_SELECTION_LOCK: Mutex<()> = Mutex::new(());

/// Fix the first absolute provider path for this process. Equivalent canonical
/// paths may be selected again; a different subsequent provider is rejected.
/// This selects the file without loading its code or altering the environment.
pub fn configure_bridge_path(path: &Path) -> Result<(), String> {
    if !path.is_absolute() {
        return Err("native bundle provider path must be absolute".into());
    }
    let canonical = path
        .canonicalize()
        .map_err(|e| format!("cannot resolve native bundle provider: {e}"))?;
    if !canonical.is_file() {
        return Err("native bundle provider must be a regular file".into());
    }
    let _guard = BRIDGE_SELECTION_LOCK
        .lock()
        .map_err(|_| "native provider selection lock poisoned")?;
    if let Some(selected) = SELECTED_BRIDGE.get() {
        return if *selected == canonical {
            Ok(())
        } else {
            Err("a different native provider was already selected for this process".into())
        };
    }
    SELECTED_BRIDGE
        .set(canonical)
        .map_err(|_| "native provider selection changed unexpectedly".to_owned())
}

fn selected_bridge_path() -> Result<std::path::PathBuf, String> {
    let _guard = BRIDGE_SELECTION_LOCK
        .lock()
        .map_err(|_| "native provider selection lock poisoned")?;
    if let Some(selected) = SELECTED_BRIDGE.get() {
        return Ok(selected.clone());
    }
    let path = bridge_path()?
        .canonicalize()
        .map_err(|e| format!("cannot resolve native provider: {e}"))?;
    SELECTED_BRIDGE
        .set(path.clone())
        .map_err(|_| "native provider selection changed unexpectedly".to_owned())?;
    Ok(path)
}
/// Locate the selected provider without loading it. Used for packaging identity
/// and explicit content-cache attribution as well as the lazy loader.
pub fn bridge_path() -> Result<std::path::PathBuf, String> {
    if let Some(selected) = SELECTED_BRIDGE.get() {
        return Ok(selected.clone());
    }
    Ok(
        if let Some(path) = std::env::var_os("STEPFAST_OCCT_BRIDGE") {
            let path = std::path::PathBuf::from(path);
            if !path.is_absolute() {
                return Err("STEPFAST_OCCT_BRIDGE must be an absolute path".into());
            }
            path
        } else {
            let filename = if cfg!(target_os = "macos") {
                "libstepfast_occt.dylib"
            } else {
                "libstepfast_occt.so"
            };
            let sibling = std::env::current_exe()
                .ok()
                .and_then(|p| p.parent().map(|d| d.join(filename)));
            sibling
                .filter(|p| p.is_file())
                .unwrap_or_else(|| env!("STEPFAST_BUILT_BRIDGE").into())
        },
    )
}
fn api() -> Result<&'static Api, LoadError> {
    API.get_or_init(|| {
        let path = selected_bridge_path()?;
        // SAFETY: only an explicit absolute override, executable sibling, or the
        // build-generated pinned path is loaded; never the current directory.
        // Native constructors belong to this project's trusted OCCT bridge.
        let library = unsafe { libloading::Library::new(&path) }
            .map_err(|e| format!("cannot load native bridge {}: {e}", path.display()))?;
        // SAFETY: each symbol has the exact C signature in native/stepfast.h.
        // Probe simple scalar functions before accepting layout-sensitive calls.
        unsafe {
            let abi = library
                .get::<unsafe extern "C" fn() -> u32>(b"sf_abi_version\0")
                .map_err(|e| e.to_string())?;
            let config_size = library
                .get::<unsafe extern "C" fn() -> u64>(b"sf_config_size\0")
                .map_err(|e| e.to_string())?;
            let stats_size = library
                .get::<unsafe extern "C" fn() -> u64>(b"sf_stats_size\0")
                .map_err(|e| e.to_string())?;
            if abi() != 2
                || config_size() != std::mem::size_of::<Config>() as u64
                || stats_size() != std::mem::size_of::<Stats>() as u64
            {
                return Err("native bridge ABI mismatch; rebuild/copy the matching bridge".into());
            }
            let load_memory = *library
                .get(b"sf_load_memory\0")
                .map_err(|e| e.to_string())?;
            let load_brep_memory = library
                .get::<LoadMemoryFn>(b"sf_load_brep_memory\0")
                .ok()
                .map(|symbol| *symbol);
            let get_data = *library.get(b"sf_get_data\0").map_err(|e| e.to_string())?;
            let free = *library.get(b"sf_free\0").map_err(|e| e.to_string())?;
            let version = *library
                .get(b"sf_backend_version\0")
                .map_err(|e| e.to_string())?;
            Ok(Api {
                _library: library,
                load_memory,
                load_brep_memory,
                get_data,
                free,
                version,
            })
        }
    })
    .as_ref()
    .map_err(|e| LoadError::from(e.clone()))
}

struct Owner {
    raw: *mut c_void,
    api: &'static Api,
}
impl Drop for Owner {
    fn drop(&mut self) {
        // SAFETY: constructed only from non-null sf_load; this is the single
        // owning handle, and all borrowed slices have expired before drop.
        unsafe { (self.api.free)(self.raw) };
    }
}

#[derive(Debug)]
pub struct Loaded {
    pub mesh: Mesh,
    pub stats: Stats,
    pub diagnostics: Vec<String>,
    pub copy_ms: f64,
}
#[derive(Debug)]
pub struct LoadError {
    pub message: String,
    pub stats: Option<Stats>,
    pub diagnostics: Vec<String>,
}
impl std::fmt::Display for LoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}
impl std::error::Error for LoadError {}
impl From<String> for LoadError {
    fn from(message: String) -> Self {
        Self {
            message,
            stats: None,
            diagnostics: Vec::new(),
        }
    }
}

pub fn version() -> String {
    let api = match api() {
        Ok(a) => a,
        Err(e) => return format!("OCCT unavailable: {e}"),
    };
    // SAFETY: backend returns a static NUL-terminated string valid indefinitely.
    let ptr = unsafe { (api.version)() };
    if ptr.is_null() {
        return "OCCT (unknown version)".into();
    }
    unsafe { CStr::from_ptr(ptr) }
        .to_string_lossy()
        .into_owned()
}

/// Import exactly the immutable bytes that passed Rust preflight. The label is
/// used in diagnostics; the backend cannot replace these bytes by reopening it.
pub fn load_bytes(bytes: &[u8], path: &Path, config: Config) -> Result<Loaded, LoadError> {
    load_native_bytes(bytes, path, config, false)
}

/// Load a saved ASCII OCCT BREP result without FreeCAD or feature recomputation.
/// Coordinates and deflection are millimetres; saved topology locations and
/// orientations are preserved. Document visibility and presentation belong to
/// the caller. Providers without the additive BREP capability return an error.
pub fn load_brep_bytes(bytes: &[u8], label: &Path, config: Config) -> Result<Loaded, LoadError> {
    load_native_bytes(bytes, label, config, true)
}

fn load_native_bytes(
    bytes: &[u8],
    path: &Path,
    config: Config,
    brep: bool,
) -> Result<Loaded, LoadError> {
    config.validate()?;
    if bytes.is_empty() || bytes.len() > 1024 * 1024 * 1024 {
        return Err("native input must be in 1 byte..=1 GiB".to_owned().into());
    }
    let api = api()?;
    let load_memory = if brep {
        api.load_brep_memory.ok_or_else(|| {
            LoadError::from(
                "OCCT provider cannot load saved BREP: optional sf_load_brep_memory symbol is unavailable; rebuild/copy a provider with BREP support"
                    .to_owned(),
            )
        })?
    } else {
        api.load_memory
    };
    #[cfg(unix)]
    let path_bytes = {
        use std::os::unix::ffi::OsStrExt;
        path.as_os_str().as_bytes()
    };
    #[cfg(not(unix))]
    let path_bytes = path
        .to_str()
        .ok_or_else(|| LoadError::from("non-UTF8 path unsupported on this platform".to_owned()))?
        .as_bytes();
    let path =
        CString::new(path_bytes).map_err(|_| LoadError::from("path contains NUL".to_owned()))?;
    let _lock = OCCT_LOCK
        .lock()
        .map_err(|_| LoadError::from("native kernel lock poisoned by prior panic".to_owned()))?;
    // SAFETY: config is ABI-compatible, both pointers live throughout the call;
    // native code catches exceptions. The owner encapsulates all allocations.
    let ptr = unsafe { load_memory(bytes.as_ptr(), bytes.len() as u64, path.as_ptr(), &config) };
    if ptr.is_null() {
        return Err("native model allocation failed".to_owned().into());
    }
    let owner = Owner { raw: ptr, api };
    let mut data = Data {
        positions: std::ptr::null(),
        normals: std::ptr::null(),
        colors: std::ptr::null(),
        indices: std::ptr::null(),
        diagnostics: std::ptr::null(),
        stats: Stats::default(),
    };
    // SAFETY: owner is live and out_data is initialized writable ABI storage.
    if unsafe { (api.get_data)(owner.raw, &mut data) } == 0 {
        return Err("native output unavailable".to_owned().into());
    }
    let diagnostics = if data.diagnostics.is_null() {
        Vec::new()
    } else {
        // SAFETY: native contract provides a NUL-terminated string owned by owner.
        unsafe { CStr::from_ptr(data.diagnostics) }
            .to_string_lossy()
            .lines()
            .map(str::to_owned)
            .collect()
    };
    let stats = data.stats;
    let err = |message: String| LoadError {
        message,
        stats: Some(stats),
        diagnostics: diagnostics.clone(),
    };
    if stats.status > 1 {
        return Err(err("OCCT import/mesh failed; see diagnostics".into()));
    }
    if stats.vertices == 0 || stats.triangles == 0 {
        return Err(err("kernel produced no triangle geometry".into()));
    }
    if stats.vertices > config.max_vertices
        || stats.triangles > config.max_triangles
        || stats.vertices > u32::MAX as u64
    {
        return Err(err("kernel output exceeds configured limits".into()));
    }
    let nv = usize::try_from(stats.vertices)
        .map_err(|_| err("vertex count cannot fit address space".into()))?;
    let nt = usize::try_from(stats.triangles)
        .map_err(|_| err("triangle count cannot fit address space".into()))?;
    // Safety limits cover both multiplication and Rust slice isize::MAX bound.
    let checked_len = |n: usize, k: usize, item: usize| -> Result<usize, LoadError> {
        let len = n
            .checked_mul(k)
            .ok_or_else(|| err("array length overflow".into()))?;
        if len > isize::MAX as usize / item {
            return Err(err("array exceeds slice size limit".into()));
        }
        Ok(len)
    };
    let p = checked_len(nv, 3, 8)?;
    let c = checked_len(nv, 4, 4)?;
    let t = checked_len(nt, 3, 4)?;
    if data.positions.is_null()
        || data.normals.is_null()
        || data.colors.is_null()
        || data.indices.is_null()
    {
        return Err(err("kernel returned null mesh array".into()));
    }
    let begin = std::time::Instant::now();
    // SAFETY: native/stepfast.cpp vectors have the lengths in stats; sf_get_data
    // lends them without mutation until sf_free. The owner and global lock are
    // live throughout these copies; types/alignment agree with the C header.
    let mesh = unsafe {
        Mesh::from_world(
            std::slice::from_raw_parts(data.positions, p),
            std::slice::from_raw_parts(data.normals, p),
            std::slice::from_raw_parts(data.colors, c),
            std::slice::from_raw_parts(data.indices, t),
        )
    }
    .map_err(|e| err(e.to_string()))?;
    Ok(Loaded {
        mesh,
        stats,
        diagnostics,
        copy_ms: begin.elapsed().as_secs_f64() * 1000.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn config_rejects_bad_tolerances() {
        let mut c = Config::default();
        c.linear_deflection = f64::NAN;
        assert!(c.validate().is_err());
        c.linear_deflection = 0.1;
        c.angular_deflection = 0.;
        assert!(c.validate().is_err());
    }
}

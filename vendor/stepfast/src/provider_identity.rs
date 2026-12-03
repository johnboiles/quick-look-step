//! Content identity for the build's known native provider and resource inputs.
//! This performs file reads, not a kernel load, so an explicit mesh-cache hit
//! need not pay the dynamic loader cost. Caches are optional performance data.
#![forbid(unsafe_code)]
use serde::Deserialize;
use std::{
    collections::BTreeSet,
    fs,
    io::Read,
    path::{Path, PathBuf},
};

#[derive(Deserialize)]
struct Manifest {
    version: u32,
    files: Option<Vec<Record>>,
    unavailable: Option<String>,
}
#[derive(Deserialize)]
struct Record {
    path: PathBuf,
    bridge: bool,
    hash: String,
}
pub struct Identity {
    pub hash: String,
    pub files: usize,
    pub bytes: u64,
}

fn digest(path: &Path) -> Result<(blake3::Hash, u64), String> {
    let mut file = fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut hash = blake3::Hasher::new();
    let mut buffer = [0u8; 65536];
    let mut bytes = 0;
    loop {
        let n = file.read(&mut buffer).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        hash.update(&buffer[..n]);
        bytes += n as u64;
    }
    Ok((hash.finalize(), bytes))
}
fn resources(path: &Path, paths: &mut BTreeSet<PathBuf>, depth: usize) -> Result<(), String> {
    if depth > 8 {
        return Err("native resource directory nesting exceeds inventory depth".into());
    }
    let canonical = path.canonicalize().map_err(|e| e.to_string())?;
    if canonical.is_file() {
        paths.insert(canonical);
        return Ok(());
    }
    for entry in fs::read_dir(&canonical).map_err(|e| e.to_string())? {
        let p = entry.map_err(|e| e.to_string())?.path();
        if p.is_file() {
            paths.insert(p.canonicalize().map_err(|e| e.to_string())?);
        } else if p.is_dir() {
            resources(&p, paths, depth + 1)?;
        }
        if paths.len() > 4096 {
            return Err("native resource inventory exceeds 4096 files".into());
        }
    }
    Ok(())
}

pub fn native() -> Result<Identity, String> {
    // These loader overrides can change the recorded dependency resolution.
    for name in [
        "DYLD_LIBRARY_PATH",
        "DYLD_FALLBACK_LIBRARY_PATH",
        "DYLD_INSERT_LIBRARIES",
        "LD_LIBRARY_PATH",
        "LD_PRELOAD",
    ] {
        if std::env::var_os(name).is_some() {
            return Err(format!(
                "native cache disabled while {name} overrides dependency resolution"
            ));
        }
    }
    let manifest: Manifest = serde_json::from_str(include_str!(concat!(
        env!("OUT_DIR"),
        "/native-cache-manifest.json"
    )))
    .map_err(|e| e.to_string())?;
    if manifest.version != 1 {
        return Err("native dependency manifest version unavailable".into());
    }
    let records = manifest.files.ok_or_else(|| {
        manifest
            .unavailable
            .unwrap_or_else(|| "native dependency inventory unavailable".into())
    })?;
    let bridge = crate::occt::bridge_path()?;
    let mut hash = blake3::Hasher::new();
    hash.update(b"STEPfast native provider identity v1\0");
    let mut identity = Identity {
        hash: String::new(),
        files: 0,
        bytes: 0,
    };
    for record in records {
        let path = if record.bridge { &bridge } else { &record.path };
        let (actual, bytes) = digest(path)?;
        if actual.to_hex().as_str() != record.hash {
            return Err(format!(
                "native provider changed since build ({}); rebuild to enable its cache",
                path.display()
            ));
        }
        hash.update(record.hash.as_bytes());
        identity.files += 1;
        identity.bytes += bytes;
    }
    let mut env: Vec<_> = std::env::vars_os()
        .filter(|(k, _)| k.to_string_lossy().starts_with("CSF_"))
        .collect();
    env.sort();
    let mut resource_paths = BTreeSet::new();
    for (key, value) in env {
        hash.update(key.to_string_lossy().as_bytes());
        hash.update(value.to_string_lossy().as_bytes());
        let path = PathBuf::from(value);
        if path.exists() {
            resources(&path, &mut resource_paths, 0)?;
        }
    }
    // OCCT's default resource basename can be resolved relative to the working
    // directory when no CSF path was supplied. Include any present files.
    for name in [
        "STEP",
        "IGES",
        "XCAF",
        "Standard",
        "StandardLite",
        "Plugin",
        "Units.dat",
    ] {
        let path = Path::new(name);
        if path.is_file() {
            resources(path, &mut resource_paths, 0)?;
        }
    }
    let mut resource_bytes = 0;
    for path in resource_paths {
        let (actual, bytes) = digest(&path)?;
        resource_bytes += bytes;
        if resource_bytes > 64 * 1024 * 1024 {
            return Err("native resource inventory exceeds 64MiB".into());
        }
        hash.update(path.to_string_lossy().as_bytes());
        hash.update(actual.as_bytes());
        identity.files += 1;
        identity.bytes += bytes;
    }
    identity.hash = hash.finalize().to_hex().to_string();
    Ok(identity)
}

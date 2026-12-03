//! Explicit content-addressed cache for complete validated meshes.
//!
//! Cache keys depend on source bytes, settings and a build fingerprint, never on
//! source filenames. Metadata is published last and hashes the complete binary.
//! Corruption is an explicit error; callers may report it and recompute. Hashes
//! provide content integrity, not authentication against deliberate cache edits.
#![forbid(unsafe_code)]

use crate::atomic_output::AtomicOutput;
use crate::export::write_sfmesh;
use crate::import::{self, ImportError};
use crate::mesh::Mesh;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};

const DOMAIN: &[u8] = b"STEPfast-complete-mesh-cache-v1\0";
const MAX_MESH_BYTES: usize = 512 * 1024 * 1024;
const MAX_METADATA_BYTES: usize = 1024 * 1024;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CacheKey {
    key: String,
    source_hash: String,
    settings_hash: String,
    build_hash: String,
}
impl CacheKey {
    pub fn new(source: &[u8], settings_fingerprint: &[u8], build_fingerprint: &str) -> Self {
        let source_hash = blake3::hash(source);
        let settings_hash = blake3::hash(settings_fingerprint);
        let build_hash = blake3::hash(build_fingerprint.as_bytes());
        let mut hasher = blake3::Hasher::new();
        hasher.update(DOMAIN);
        for hash in [source_hash, settings_hash, build_hash] {
            hasher.update(hash.as_bytes());
        }
        Self {
            key: hasher.finalize().to_hex().to_string(),
            source_hash: source_hash.to_hex().to_string(),
            settings_hash: settings_hash.to_hex().to_string(),
            build_hash: build_hash.to_hex().to_string(),
        }
    }
    pub fn as_str(&self) -> &str {
        &self.key
    }
    pub fn source_hash(&self) -> &str {
        &self.source_hash
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub max_mesh_bytes: usize,
    pub max_metadata_bytes: usize,
    pub max_vertices: usize,
    pub max_triangles: usize,
}
impl Default for Limits {
    fn default() -> Self {
        Self {
            max_mesh_bytes: MAX_MESH_BYTES,
            max_metadata_bytes: MAX_METADATA_BYTES,
            max_vertices: 8_000_000,
            max_triangles: 12_000_000,
        }
    }
}
impl Limits {
    fn mesh_bytes(self) -> usize {
        self.max_mesh_bytes.min(MAX_MESH_BYTES)
    }
    fn import_limits(self) -> import::Limits {
        import::Limits {
            max_mesh_bytes: self.mesh_bytes(),
            max_vertices: self.max_vertices,
            max_triangles: self.max_triangles,
        }
    }
    fn metadata_bytes(self) -> usize {
        self.max_metadata_bytes.min(MAX_METADATA_BYTES)
    }
}

#[derive(Debug)]
pub struct CacheHit {
    pub mesh: Mesh,
    pub report: Value,
}

#[derive(Debug)]
pub enum CacheError {
    Io(io::Error),
    Corrupt(String),
    Refused(String),
    Limit(String),
}
impl std::fmt::Display for CacheError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "cache I/O: {e}"),
            Self::Corrupt(e) => write!(f, "cache corruption: {e}"),
            Self::Refused(e) => write!(f, "cache refused: {e}"),
            Self::Limit(e) => write!(f, "cache limit: {e}"),
        }
    }
}
impl std::error::Error for CacheError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}
impl From<io::Error> for CacheError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}
fn corrupt(s: impl Into<String>) -> CacheError {
    CacheError::Corrupt(s.into())
}
fn refused(s: impl Into<String>) -> CacheError {
    CacheError::Refused(s.into())
}
fn limit(s: impl Into<String>) -> CacheError {
    CacheError::Limit(s.into())
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Metadata {
    version: u32,
    key: String,
    source_hash: String,
    settings_hash: String,
    build_hash: String,
    status: String,
    mesh_hash: String,
    mesh_bytes: u64,
    max_position_error: f64,
    report: Value,
}
fn paths(directory: &Path, key: &CacheKey) -> (PathBuf, PathBuf) {
    (
        directory.join(format!("{}.sfmesh", key.key)),
        directory.join(format!("{}.json", key.key)),
    )
}

/// None means the entry does not exist. Malformed, stale, oversized, partial or
/// unreadable entries return an explicit error and are never returned as a hit.
pub fn lookup(
    directory: &Path,
    key: &CacheKey,
    limits: Limits,
) -> Result<Option<CacheHit>, CacheError> {
    let (mesh_path, metadata_path) = paths(directory, key);
    let Some(mut metadata_file) = open_regular(&metadata_path)? else {
        return Ok(None);
    };
    let metadata_size = metadata_file.metadata()?.len();
    if metadata_size > limits.metadata_bytes() as u64 {
        return Err(limit("metadata bytes"));
    }
    let mut bytes = Vec::with_capacity(metadata_size as usize);
    Read::by_ref(&mut metadata_file)
        .take(limits.metadata_bytes() as u64 + 1)
        .read_to_end(&mut bytes)?;
    if bytes.len() > limits.metadata_bytes() {
        return Err(limit("metadata grew beyond byte limit"));
    }
    let metadata: Metadata = serde_json::from_slice(&bytes)
        .map_err(|e| corrupt(format!("invalid metadata JSON: {e}")))?;
    if metadata.version != 1
        || metadata.key != key.key
        || metadata.source_hash != key.source_hash
        || metadata.settings_hash != key.settings_hash
        || metadata.build_hash != key.build_hash
    {
        return Err(corrupt(
            "metadata version/source/settings/build key mismatch",
        ));
    }
    if metadata.status != "complete" {
        return Err(corrupt("cached status is not complete"));
    }
    complete_report(&metadata.report).map_err(|e| corrupt(e.to_string()))?;
    if metadata.mesh_bytes > limits.mesh_bytes() as u64 {
        return Err(limit("mesh bytes"));
    }
    let file = open_regular(&mesh_path)?
        .ok_or_else(|| corrupt("metadata exists but mesh file is missing"))?;
    let actual_size = file.metadata()?.len();
    if actual_size != metadata.mesh_bytes {
        return Err(corrupt("mesh byte length does not match metadata"));
    }
    let mut input = BufReader::with_capacity(
        64 * 1024,
        HashingReader {
            inner: file,
            hasher: blake3::Hasher::new(),
            bytes: 0,
        },
    );
    let mesh = import::read_sfmesh(
        &mut input,
        actual_size,
        metadata.max_position_error,
        limits.import_limits(),
    )
    .map_err(import_error)?;
    let mut trailing = [0u8; 1];
    if input.read(&mut trailing)? != 0 {
        return Err(corrupt("mesh has trailing bytes"));
    }
    let input = input.into_inner();
    if input.bytes != metadata.mesh_bytes
        || input.hasher.finalize().to_hex().as_str() != metadata.mesh_hash
    {
        return Err(corrupt("mesh BLAKE3 hash mismatch"));
    }
    Ok(Some(CacheHit {
        mesh,
        report: metadata.report,
    }))
}

/// Store only a report whose top-level status is exactly "complete". Known
/// partial/failed coverage flags also reject storage, even if status is wrong.
/// The mesh is published first, metadata last. A concurrent/interrupted writer
/// can cause a temporary miss/corruption error, never a mismatched cache hit.
pub fn store(
    directory: &Path,
    key: &CacheKey,
    mesh: &Mesh,
    report: &Value,
    limits: Limits,
) -> Result<(), CacheError> {
    complete_report(report)?;
    let size = import::encoded_size(
        mesh.vertices.len(),
        mesh.indices.len() / 3,
        limits.import_limits(),
    )
    .map_err(import_error)?;
    import::validate_mesh(mesh).map_err(import_error)?;
    // Check metadata's size before creating or replacing any cache entry.
    bounded_json(report, limits.metadata_bytes())?;
    let mut metadata = Metadata {
        version: 1,
        key: key.key.clone(),
        source_hash: key.source_hash.clone(),
        settings_hash: key.settings_hash.clone(),
        build_hash: key.build_hash.clone(),
        status: "complete".into(),
        mesh_hash: "0".repeat(64),
        mesh_bytes: size as u64,
        max_position_error: mesh.max_position_error,
        report: report.clone(),
    };
    bounded_json(&metadata, limits.metadata_bytes())?;
    fs::create_dir_all(directory)?;
    let (mesh_path, metadata_path) = paths(directory, key);
    reject_symlink(&mesh_path)?;
    reject_symlink(&metadata_path)?;
    let atomic = AtomicOutput::new(&mesh_path)?;
    let mut writer = BufWriter::with_capacity(
        64 * 1024,
        HashingWriter {
            inner: atomic,
            hasher: blake3::Hasher::new(),
            bytes: 0,
        },
    );
    write_sfmesh(mesh, &mut writer)?;
    writer.flush()?;
    let writer = writer
        .into_inner()
        .map_err(|e| CacheError::Io(e.into_error()))?;
    if writer.bytes != size as u64 {
        return Err(corrupt("internal encoded length mismatch"));
    }
    metadata.mesh_hash = writer.hasher.finalize().to_hex().to_string();
    writer.inner.finish()?;
    let data = bounded_json(&metadata, limits.metadata_bytes())?;
    let mut output = AtomicOutput::new(&metadata_path)?;
    output.write_all(&data)?;
    output.finish()?;
    Ok(())
}

fn bounded_json(value: &impl Serialize, cap: usize) -> Result<Vec<u8>, CacheError> {
    struct Buffer {
        bytes: Vec<u8>,
        cap: usize,
        exceeded: bool,
    }
    impl Write for Buffer {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            if data.len() > self.cap.saturating_sub(self.bytes.len()) {
                self.exceeded = true;
                return Err(io::Error::other("metadata byte limit"));
            }
            self.bytes.extend_from_slice(data);
            Ok(data.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let mut buffer = Buffer {
        bytes: Vec::with_capacity(cap.min(8192)),
        cap,
        exceeded: false,
    };
    let result = serde_json::to_writer(&mut buffer, value);
    if buffer.exceeded {
        return Err(limit("metadata bytes"));
    }
    result.map_err(|e| refused(format!("metadata serialization: {e}")))?;
    Ok(buffer.bytes)
}

fn complete_report(report: &Value) -> Result<(), CacheError> {
    if !report.is_object() || report.get("status").and_then(Value::as_str) != Some("complete") {
        return Err(refused("only complete reports may be cached"));
    }
    for path in [
        "/coverage/faces_failed",
        "/coverage/translation_errors",
        "/native/status",
        "/native/faces_failed",
        "/native/load_errors",
        "/native/transfer_errors",
    ] {
        if let Some(value) = report.pointer(path) {
            if value.as_u64() != Some(0) {
                return Err(refused(format!("nonzero/invalid failure flag {path}")));
            }
        }
    }
    for (total, done) in [
        ("/coverage/faces_total", "/coverage/faces_meshed"),
        ("/native/faces_total", "/native/faces_meshed"),
        ("/native/roots_total", "/native/roots_transferred"),
    ] {
        if report.pointer(total).is_some() || report.pointer(done).is_some() {
            match (
                report.pointer(total).and_then(Value::as_u64),
                report.pointer(done).and_then(Value::as_u64),
            ) {
                (Some(a), Some(b)) if a == b => {}
                _ => {
                    return Err(refused(format!(
                        "incomplete/invalid coverage {total}/{done}"
                    )))
                }
            }
        }
    }
    if report.get("error").is_some_and(|e| !e.is_null()) {
        return Err(refused("report contains an error"));
    }
    Ok(())
}

fn import_error(error: ImportError) -> CacheError {
    match error {
        ImportError::Io(e) => CacheError::Io(e),
        ImportError::Invalid(e) => CacheError::Corrupt(e),
        ImportError::Limit(e) => CacheError::Limit(e),
    }
}

fn reject_symlink(path: &Path) -> Result<(), CacheError> {
    match fs::symlink_metadata(path) {
        Ok(m) if m.file_type().is_symlink() => Err(refused("cache entry is a symlink")),
        Ok(m) if !m.is_file() => Err(refused("cache entry is not a regular file")),
        Ok(_) => Ok(()),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}
fn open_regular(path: &Path) -> Result<Option<File>, CacheError> {
    let before = match fs::symlink_metadata(path) {
        Ok(m) => m,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e.into()),
    };
    if before.file_type().is_symlink() || !before.is_file() {
        return Err(refused("cache entry is not a regular non-symlink file"));
    }
    let file = File::open(path)?;
    let opened = file.metadata()?;
    if !opened.is_file() {
        return Err(refused("opened cache entry is not a regular file"));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if before.dev() != opened.dev() || before.ino() != opened.ino() {
            return Err(refused("cache entry changed identity while opening"));
        }
    }
    Ok(Some(file))
}
struct HashingWriter<W> {
    inner: W,
    hasher: blake3::Hasher,
    bytes: u64,
}
impl<W: Write> Write for HashingWriter<W> {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let n = self.inner.write(data)?;
        self.hasher.update(&data[..n]);
        self.bytes += n as u64;
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}
struct HashingReader<R> {
    inner: R,
    hasher: blake3::Hasher,
    bytes: u64,
}
impl<R: Read> Read for HashingReader<R> {
    fn read(&mut self, data: &mut [u8]) -> io::Result<usize> {
        let n = self.inner.read(data)?;
        self.hasher.update(&data[..n]);
        self.bytes += n as u64;
        Ok(n)
    }
}

//! Atomic local output publication and path identity checks.
//!
//! Data is written to an exclusively created sibling, then synced and renamed.
//! An existing output is untouched until `finish` succeeds. A destination
//! symlink is replaced, never followed for writing. Callers should still reject
//! destinations that alias an input or another output using `same_file`.
#![forbid(unsafe_code)]

use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

static NEXT_TEMP: AtomicU64 = AtomicU64::new(0);

/// Compare filesystem identity, following symlinks and recognizing hard links.
/// For a missing leaf, compare its canonical parent and filename instead.
/// Parents must exist; other filesystem errors are propagated, not treated as
/// proof that paths differ.
pub fn same_file(a: &Path, b: &Path) -> io::Result<bool> {
    if a == b {
        return Ok(true);
    }
    let a_meta = metadata_if_present(a)?;
    let b_meta = metadata_if_present(b)?;
    #[cfg(unix)]
    if let (Some(a), Some(b)) = (&a_meta, &b_meta) {
        use std::os::unix::fs::MetadataExt;
        if a.dev() == b.dev() && a.ino() == b.ino() {
            return Ok(true);
        }
    }
    // Standard Rust exposes no portable file ID. On non-Unix platforms this
    // fallback recognizes symlink/path aliases, but not distinct hard links.
    #[cfg(not(unix))]
    let _ = (a_meta, b_meta);
    Ok(resolved_leaf(a)? == resolved_leaf(b)?)
}

fn metadata_if_present(path: &Path) -> io::Result<Option<fs::Metadata>> {
    match fs::metadata(path) {
        Ok(metadata) => Ok(Some(metadata)),
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error),
    }
}

fn parent(path: &Path) -> &Path {
    path.parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."))
}

fn resolved_leaf(path: &Path) -> io::Result<PathBuf> {
    match path.canonicalize() {
        Ok(resolved) => Ok(resolved),
        Err(error) if error.kind() == io::ErrorKind::NotFound => {
            let name = path.file_name().ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidInput, "output needs a filename")
            })?;
            Ok(parent(path).canonicalize()?.join(name))
        }
        Err(error) => Err(error),
    }
}

pub struct AtomicOutput {
    destination: PathBuf,
    temporary: Option<PathBuf>,
    file: Option<File>,
}

impl AtomicOutput {
    /// Create a private sibling using `create_new`, which does not follow an
    /// existing symlink or reuse another writer's temporary file.
    pub fn new(destination: impl AsRef<Path>) -> io::Result<Self> {
        let destination = destination.as_ref();
        let name = destination.file_name().ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, "output needs a filename")
        })?;
        let directory = parent(destination).canonicalize()?;
        let destination = directory.join(name);
        match fs::symlink_metadata(&destination) {
            Ok(metadata) if !(metadata.is_file() || metadata.file_type().is_symlink()) => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "output must be a regular file or symlink",
                ));
            }
            Ok(_) => {}
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => return Err(error),
        }
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or_default();
        for _ in 0..128 {
            let sequence = NEXT_TEMP.fetch_add(1, Ordering::Relaxed);
            let temporary = directory.join(format!(
                ".stepfast-output-{}-{stamp}-{sequence}.tmp",
                std::process::id()
            ));
            let mut options = OpenOptions::new();
            options.write(true).create_new(true);
            #[cfg(unix)]
            {
                use std::os::unix::fs::OpenOptionsExt;
                options.mode(0o600);
            }
            match options.open(&temporary) {
                Ok(file) => {
                    return Ok(Self {
                        destination,
                        temporary: Some(temporary),
                        file: Some(file),
                    });
                }
                Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(error) => return Err(error),
            }
        }
        Err(io::Error::new(
            io::ErrorKind::AlreadyExists,
            "could not allocate an exclusive temporary output",
        ))
    }

    /// Publish the completed file. A failed write should be followed by dropping
    /// the writer, not calling `finish`. Syncing the parent directory is omitted;
    /// atomic publication is guaranteed, full power-loss durability is not.
    pub fn finish(mut self) -> io::Result<()> {
        let mut file = self
            .file
            .take()
            .ok_or_else(|| io::Error::new(io::ErrorKind::BrokenPipe, "output is already closed"))?;
        file.flush()?;
        file.sync_all()?;
        // Close before rename for platforms that do not permit renaming open files.
        drop(file);
        let temporary = self.temporary.as_ref().ok_or_else(|| {
            io::Error::new(io::ErrorKind::BrokenPipe, "output is already published")
        })?;
        fs::rename(temporary, &self.destination)?;
        self.temporary = None;
        Ok(())
    }
}

impl Write for AtomicOutput {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.file
            .as_mut()
            .ok_or_else(|| io::Error::new(io::ErrorKind::BrokenPipe, "output is closed"))?
            .write(bytes)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.file
            .as_mut()
            .ok_or_else(|| io::Error::new(io::ErrorKind::BrokenPipe, "output is closed"))?
            .flush()
    }
}

impl Drop for AtomicOutput {
    fn drop(&mut self) {
        self.file.take();
        if let Some(temporary) = self.temporary.take() {
            let _ = fs::remove_file(temporary);
        }
    }
}

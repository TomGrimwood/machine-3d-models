//! The specs the program carries: `machines/*.toml`, `tools.toml` and
//! `packs.toml` as they were when it was built.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};

include!(concat!(env!("OUT_DIR"), "/specs.rs"));

/// Write them under `dir`, laid out as in the checkout; the machines' folder.
///
/// # Errors
/// A file cannot be written.
pub fn write(dir: &Path) -> Result<PathBuf> {
    for (name, text) in FILES {
        let path = dir.join(name);
        std::fs::create_dir_all(path.parent().context("a spec's folder")?)?;
        std::fs::write(&path, text).with_context(|| format!("write {}", path.display()))?;
    }
    Ok(dir.join("machines"))
}

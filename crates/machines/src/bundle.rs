//! The asset bundle: every mod's archive (a ZIP or a RAR, of files or of
//! ZIPs), FS's shared wheels, and the few files the app loads as they are.
//! Nothing else in it is read.

use std::fs::{self, File};
use std::io::{self, Cursor, Read, Seek};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use rayon::prelude::*;
use zip::ZipArchive;

use crate::packs::Pack;

/// Everything in a bundle sits under this.
const PREFIX: &str = "asset-packs/assets/";
const PACKS: &str = "fs_packs/";
const SHARED: &str = "original/fs25_shared/";
/// What the app loads straight from the bundle.
const KEPT: [&str; 7] = ["world.xml", "scene_look.xml", "small-site.cal", "wear/", "fs_masks/", "thumbs/", "designs/"];

/// Where a bundle was unpacked.
#[derive(Clone, Debug)]
pub struct Unpacked {
    /// One folder per mod.
    pub mods: PathBuf,
    /// Stands in for FS's `$data`.
    pub shared: PathBuf,
    /// What it put into the assets as the app loads it, from them.
    pub kept: Vec<PathBuf>,
}

fn write(entry: &mut impl Read, path: &Path) -> Result<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir).with_context(|| format!("create {}", dir.display()))?;
    }
    let _ = fs::remove_file(path);
    let mut file = File::create(path).with_context(|| format!("create {}", path.display()))?;
    io::copy(entry, &mut file).with_context(|| format!("write {}", path.display()))?;
    Ok(())
}

/// Every file of a mod zip into `dir`, refusing paths that leave it.
///
/// A file the archive holds damaged (a download with a hole in it) is left
/// out and named, as the game loads a mod without a texture it cannot read;
/// the rest is unpacked.
pub(crate) fn extract<R: Read + Seek>(archive: &mut ZipArchive<R>, dir: &Path) -> Result<()> {
    let mut damaged = Vec::new();
    for i in 0..archive.len() {
        let name = archive.name_for_index(i).unwrap_or("?").to_owned();
        let mut entry = match archive.by_index(i) {
            Ok(entry) => entry,
            Err(e) => {
                damaged.push(format!("{name} ({e})"));
                continue;
            }
        };
        let Some(relative) = entry.enclosed_name() else { continue };
        if !entry.is_dir() {
            let path = dir.join(relative);
            if let Err(e) = write(&mut entry, &path) {
                let _ = fs::remove_file(&path);
                damaged.push(format!("{name} ({e:#})"));
            }
        }
    }
    if !damaged.is_empty() {
        eprintln!("{}: damaged in its archive, left out: {}", dir.display(), damaged.join(", "));
    }
    Ok(())
}

/// The archive types a pack may be shipped as, whatever `packs.toml` calls it.
const ARCHIVES: [&str; 2] = ["zip", "rar"];

/// Whether `file` is the pack `packs.toml` names `pack`: the same name, as a
/// ZIP or a RAR.
fn is_pack(pack: &str, file: &str) -> bool {
    let (pack, file) = (Path::new(pack), Path::new(file));
    pack.file_stem() == file.file_stem()
        && file.extension().is_some_and(|x| ARCHIVES.iter().any(|a| x.eq_ignore_ascii_case(a)))
}

/// Every pack in `packs` not yet in `mods`, from the first folder in `extra`
/// that holds its archive (a mod the bundle does not carry: a ZIP or a RAR,
/// of files or of ZIPs, unpacked as `machines new` does).
///
/// # Errors
/// A pack is in none of them, or its archive will not open.
pub fn add_extra(mods: &Path, extra: &[PathBuf], packs: &[Pack]) -> Result<()> {
    let mut missing = Vec::new();
    for pack in packs {
        let dir = mods.join(&pack.folder);
        if dir.exists() {
            continue;
        }
        let named = |ext: &str| Path::new(&pack.file).with_extension(ext);
        let Some(archive) = extra
            .iter()
            .flat_map(|e| ARCHIVES.iter().map(move |ext| e.join(named(ext))))
            .find(|p| p.exists())
        else {
            missing.push(pack.file.as_str());
            continue;
        };
        let work = mods.join(".extra");
        let opened = crate::scaffold::unpack(&archive, &work)?;
        fs::rename(&opened, &dir).with_context(|| format!("move {} to {}", opened.display(), dir.display()))?;
    }
    let _ = fs::remove_dir_all(mods.join(".extra"));
    anyhow::ensure!(
        missing.is_empty(),
        "mod archives in neither the bundle nor {}: {} (give the folder that holds them with --packs)",
        extra.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", "),
        missing.join(", ")
    );
    Ok(())
}

/// Unpack `bundle`: the mods and shared files into `work`, what the app loads
/// as it is into `out`.
///
/// # Errors
/// The bundle is unreadable, or a file cannot be written.
pub fn unpack(bundle: &Path, work: &Path, out: &Path, packs: &[Pack]) -> Result<Unpacked> {
    let mut unpacked = Unpacked { mods: work.join("mods"), shared: work.join("shared"), kept: Vec::new() };
    let file = File::open(bundle).with_context(|| format!("open {}", bundle.display()))?;
    let mut archive = ZipArchive::new(file).with_context(|| format!("read {}", bundle.display()))?;
    let mut mods: Vec<(PathBuf, String, Vec<u8>)> = Vec::new();
    for i in 0..archive.len() {
        let mut entry = archive.by_index(i)?;
        if entry.is_dir() {
            continue;
        }
        let name = entry.name().to_owned();
        if name.contains("..") {
            continue;
        }
        let Some(relative) = name.strip_prefix(PREFIX) else { continue };
        if let Some(pack) = relative.strip_prefix(PACKS) {
            if let Some(known) = packs.iter().find(|p| is_pack(&p.file, pack)) {
                let mut bytes = Vec::with_capacity(usize::try_from(entry.size()).unwrap_or(0));
                entry.read_to_end(&mut bytes)?;
                mods.push((unpacked.mods.join(&known.folder), pack.to_owned(), bytes));
            }
        } else if let Some(shared) = relative.strip_prefix(SHARED) {
            write(&mut entry, &unpacked.shared.join(shared))?;
        } else if KEPT.iter().any(|k| relative == *k || (k.ends_with('/') && relative.starts_with(k))) {
            write(&mut entry, &out.join(relative))?;
            unpacked.kept.push(PathBuf::from(relative));
        }
    }
    mods.into_par_iter().try_for_each(|(dir, pack, bytes)| {
        if Path::new(&pack).extension().is_some_and(|x| x.eq_ignore_ascii_case("rar")) {
            // `unrar` reads a file, not bytes.
            let held = work.join(".packs").join(&pack);
            write(&mut Cursor::new(bytes), &held)?;
            crate::scaffold::open_archive(&held, &dir)?;
            let _ = fs::remove_file(&held);
        } else {
            let mut archive = ZipArchive::new(Cursor::new(bytes)).with_context(|| format!("read the mod for {}", dir.display()))?;
            extract(&mut archive, &dir)?;
        }
        // A pack of mods: the archives inside it, each beside itself.
        crate::scaffold::open_inner(&dir)
    })?;
    let _ = fs::remove_dir_all(work.join(".packs"));
    Ok(unpacked)
}

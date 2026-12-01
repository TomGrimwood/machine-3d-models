//! The lock: a hash of every model the build writes, kept beside the specs
//! (`machines/models.lock`), so a build says which machines and tools a
//! change altered. A change to the importer or a class rule made for one
//! machine shows at once on every other: a model that was not meant to move
//! is a regression, found without driving anything.
//!
//! The build is deterministic (the same mods, specs and code write the same
//! bytes), so the hash is of the file as written. It never fails a build and
//! changes nothing the build writes: `--relock` keeps this build's hashes.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result};

/// The lock's file, beside the specs.
pub const FILE: &str = "models.lock";

/// FNV-1a over a file's bytes, as 16 hex digits: enough to say a file
/// changed, with nothing to install.
fn hash(bytes: &[u8]) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in bytes {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{h:016x}")
}

/// Every model in `out`, hashed: each of `machines` (`<name>.xml`; the
/// catalogue lists only those that take tools) and each machine's and tool's
/// `file` the catalogue names.
fn built(out: &Path, machines: &[String]) -> Result<BTreeMap<String, String>> {
    let catalog = out.join("fs/catalog.toml");
    let text = std::fs::read_to_string(&catalog).with_context(|| format!("read {}", catalog.display()))?;
    let named = text.lines().filter_map(|l| l.trim().strip_prefix("file = \"").and_then(|f| f.strip_suffix('"'))).map(str::to_owned);
    let mut models = BTreeMap::new();
    for file in machines.iter().map(|m| format!("{m}.xml")).chain(named) {
        if let Ok(bytes) = std::fs::read(out.join(&file)) {
            models.insert(file, hash(&bytes));
        }
    }
    Ok(models)
}

/// What a build of `machines` did to the locked models: the lines to say
/// after it.
/// `partial`: only some machines were built, so a model the catalogue no
/// longer names is not called removed. With `relock` the lock is rewritten
/// from this build (a partial one keeps the other entries).
///
/// # Errors
/// The catalogue or the lock cannot be read or written.
pub fn check(out: &Path, specs: &Path, machines: &[String], partial: bool, relock: bool) -> Result<Vec<String>> {
    let path = specs.join(FILE);
    let now = built(out, machines)?;
    let was: BTreeMap<String, String> = match std::fs::read_to_string(&path) {
        Ok(text) => toml::from_str(&text).with_context(|| format!("parse {}", path.display()))?,
        // No lock (a scratch folder of specs): nothing to compare.
        Err(_) if !relock => return Ok(Vec::new()),
        Err(_) => BTreeMap::new(),
    };
    let changed: Vec<&str> = now.iter().filter(|(f, h)| was.get(*f).is_some_and(|w| w != *h)).map(|(f, _)| f.as_str()).collect();
    let added: Vec<&str> = now.keys().filter(|f| !was.contains_key(*f)).map(String::as_str).collect();
    let removed: Vec<&str> = if partial { Vec::new() } else { was.keys().filter(|f| !now.contains_key(*f)).map(String::as_str).collect() };
    let mut lines = Vec::new();
    if changed.is_empty() && added.is_empty() && removed.is_empty() {
        lines.push(format!("models: {} as locked", now.len()));
        return Ok(lines);
    }
    for (what, files) in [("changed", &changed), ("new", &added), ("gone", &removed)] {
        if !files.is_empty() {
            lines.push(format!("models {what} ({}): {}", files.len(), files.join(", ")));
        }
    }
    if relock {
        let mut keep = if partial { was.clone() } else { BTreeMap::new() };
        keep.extend(now);
        let text = keep.iter().fold(String::new(), |mut t, (f, h)| {
            t.push_str(&format!("\"{f}\" = \"{h}\"\n"));
            t
        });
        std::fs::write(&path, text).with_context(|| format!("write {}", path.display()))?;
        lines.push(format!("locked: {} models in {}", keep.len(), path.display()));
    } else {
        lines.push(format!(
            "meant? build again with --relock and commit {}. Not meant? A change for one machine moved another: that is a regression.",
            path.display()
        ));
    }
    Ok(lines)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_changed_model_is_named_and_a_relock_keeps_it() {
        let dir = std::env::temp_dir().join(format!("machines-lock-{}", std::process::id()));
        let (out, specs) = (dir.join("out"), dir.join("specs"));
        std::fs::create_dir_all(out.join("fs")).unwrap();
        std::fs::create_dir_all(&specs).unwrap();
        std::fs::write(out.join("fs/catalog.toml"), "[[machines]]\nfile = \"a.xml\"\n[[tools]]\nfile = \"fs/b.xml\"\n").unwrap();
        std::fs::write(out.join("a.xml"), "one").unwrap();
        std::fs::write(out.join("fs/b.xml"), "two").unwrap();
        std::fs::write(out.join("c.xml"), "three").unwrap();
        let machines = ["a".to_owned(), "c".to_owned()];
        // No lock: nothing said; a relock writes it.
        assert!(check(&out, &specs, &machines, false, false).unwrap().is_empty());
        assert!(check(&out, &specs, &machines, false, true).unwrap().last().unwrap().starts_with("locked: 3"));
        assert_eq!(check(&out, &specs, &machines, false, false).unwrap(), ["models: 3 as locked"]);
        std::fs::write(out.join("a.xml"), "moved").unwrap();
        let said = check(&out, &specs, &machines, false, false).unwrap();
        assert_eq!(said[0], "models changed (1): a.xml");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

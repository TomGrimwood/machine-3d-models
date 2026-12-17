//! The mods (`packs.toml`): what each is, where it is downloaded from, and
//! what it gives.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};

use crate::Machine;
use crate::tool::Tools;

/// One mod.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pack {
    /// Its table's name.
    #[serde(skip)]
    pub id: String,
    /// The folder its files are read from: the id, if not stated.
    #[serde(default)]
    pub folder: String,
    pub title: String,
    pub author: String,
    /// The game it is for, `FS25`.
    pub game: String,
    /// The archive, as it is downloaded.
    pub file: String,
    pub url: Option<String>,
    pub size_mb: u32,
    /// It is several mods, each in a folder of its own: any of them works
    /// alone, as a download by itself too.
    #[serde(default)]
    pub parts: bool,
    /// Anything the person downloading it has to know.
    pub note: Option<String>,
}

/// A machine or a tool a mod gives.
#[derive(Clone, Debug, Serialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum Given {
    Machine { name: String },
    Tool { name: String, label: String },
}

/// Read `packs.toml`.
///
/// # Errors
/// Unreadable or malformed.
pub fn load(path: &Path) -> Result<Vec<Pack>> {
    let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
    let packs: BTreeMap<String, Pack> = toml::from_str(&text).with_context(|| format!("parse {}", path.display()))?;
    Ok(packs
        .into_iter()
        .map(|(id, mut pack)| {
            if pack.folder.is_empty() {
                pack.folder.clone_from(&id);
            }
            pack.id = id;
            pack
        })
        .collect())
}

impl Pack {
    /// Whether a spec's `source` is in this mod.
    #[must_use]
    pub fn holds(&self, source: &Path) -> bool {
        source.starts_with(&self.folder)
    }

    /// What is built from it. A machine that is a tool (the grader blade) is
    /// listed as one.
    #[must_use]
    pub fn gives(&self, machines: &[Machine], tools: &Tools) -> Vec<Given> {
        let machines = machines.iter().filter(|m| self.holds(&m.source)).map(|m| match &m.label {
            Some(label) => Given::Tool { name: m.name.clone(), label: label.clone() },
            None => Given::Machine { name: m.name.clone() },
        });
        let tools = tools.tool.iter().filter(|(_, t)| self.holds(Path::new(&t.source)));
        machines.chain(tools.map(|(id, t)| Given::Tool { name: id.clone(), label: t.label.clone().unwrap_or_else(|| id.clone()) })).collect()
    }
}

/// Every mod as JSON, for a program that shows them.
#[must_use]
pub fn json(packs: &[Pack], machines: &[Machine], tools: &Tools) -> serde_json::Value {
    packs
        .iter()
        .map(|p| {
            serde_json::json!({
                "id": p.id, "title": p.title, "author": p.author, "game": p.game, "file": p.file,
                "url": p.url, "size_mb": p.size_mb, "note": p.note, "gives": p.gives(machines, tools),
            })
        })
        .collect()
}

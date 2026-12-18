//! What a simulator reads to hang tools on machines: `assets/fs/catalog.toml`
//! (what each machine offers, what each tool takes and offers) and
//! `assets/fs/dig_tools.toml` (each bucket's digging geometry).

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result};
use i3d_to_mjcf::math::Frame;
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};

use crate::measure::Measured;
use crate::picture::Carried;
use crate::tool::{Port, ToolRow};

/// One machine variant.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MachineRow {
    pub stem: String,
    /// The machine it is a variant of; the default variant has `stem == base`.
    pub base: String,
    pub file: String,
    /// The FS coupler configuration's name, when it offers several.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coupler: Option<String>,
    pub pack: String,
    /// Rotation, in a mount's own frame, onto the canonical attacher frame.
    pub frame: [f64; 4],
    pub mounts: Vec<Port>,
    /// It takes only its own pack's tools: a dozer's attacher types are its
    /// mod's own conventions (the D7's ripper hangs on `telehandler`, its
    /// blade's rake on `wheelLoader`), not an excavator coupler's.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub own_tools: bool,
}

/// `assets/fs/catalog.toml`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Catalog {
    #[serde(default)]
    pub machines: Vec<MachineRow>,
    #[serde(default)]
    pub tools: Vec<ToolRow>,
}

impl Catalog {
    /// The frame `pack`'s tools are written in, as a rotation onto the
    /// canonical attacher frame: that of the pack's machine (the machine of
    /// the very folder first), a tool's raw input being its machine's raw
    /// mount; none for a pack with no machine, whose tools are canonical.
    #[must_use]
    pub fn pack_frame(&self, pack: &str) -> [f64; 4] {
        let own = self.machines.iter().find(|m| m.pack == pack);
        own.or_else(|| self.machines.iter().find(|m| in_pack(pack, &m.pack))).map_or([1.0, 0.0, 0.0, 0.0], |m| m.frame)
    }

    /// The bucket machine `stem` is pictured with: the first of its own
    /// pack's that hangs on one of its mounts. A machine whose mod brings no
    /// bucket is pictured as it is, with none.
    #[must_use]
    pub fn own_bucket(&self, stem: &str) -> Option<Carried> {
        let machine = self.machines.iter().find(|m| m.stem == stem)?;
        let mut own = self.tools.iter().filter(|t| t.bucket.is_some() && in_pack(&t.pack, &machine.pack));
        let (tool, mount, input) =
            own.find_map(|t| machine.mounts.iter().find_map(|m| Some((t, m, t.inputs.iter().find(|i| m.accepts(i))?))))?;
        Some(Carried {
            model: tool.file.clone(),
            root: tool.root.clone(),
            mount: mount.site.clone(),
            input: input.site.clone(),
            mount_frame: machine.frame,
            input_frame: self.pack_frame(&tool.pack),
        })
    }
}

/// The rotation, in `mount`'s frame, onto the canonical attacher frame: X to
/// the machine's right, Z toward the tool's tip. Each axis snaps to the
/// nearest signed local axis: a relabelling, never a tilt.
#[must_use]
pub fn mount_frame_fix(mount: Frame, tip: DVec3) -> [f64; 4] {
    let snap = |direction: DVec3| {
        let local = mount.local_dir(direction);
        let i = (0..3).max_by(|&a, &b| local[a].abs().total_cmp(&local[b].abs())).unwrap_or(0);
        let mut out = DVec3::ZERO;
        out[i] = local[i].signum();
        out
    };
    let x = snap(DVec3::NEG_Y);
    let z = snap(tip - mount.pos);
    let q = DQuat::from_mat3(&DMat3::from_cols(x, z.cross(x), z)).normalize();
    let q = if q.w < 0.0 { -q } else { q };
    [q.w, q.x, q.y, q.z].map(|c| (c * 1e6).round() / 1e6)
}

/// A pack's id from the mod's folder.
#[must_use]
pub fn pack_id(source: &Path) -> String {
    let folder = source.components().next().map_or_else(String::new, |c| c.as_os_str().to_string_lossy().into_owned());
    folder.replace(' ', "_").to_lowercase()
}

/// A tool of pack `tool` belongs to a machine whose own mod is `machine`:
/// the same folder, or the tool's pack holds the machine's folder (the L90's
/// bucket is `volvo_l90`'s, its machine `volvo_l90/vehicles/volvo/l90`).
/// Sibling folders of one pack (the Cat dozers') are not each other's.
#[must_use]
pub fn in_pack(tool: &str, machine: &str) -> bool {
    machine == tool || machine.strip_prefix(tool).is_some_and(|rest| rest.starts_with('/'))
}

/// A mod's id from its own folder within its pack: what a machine taking only
/// its own tools matches. A pack of several machines (the Cat dozers' D4, D7
/// and D11, each in its own folder) offered the D7's ripper on the D4.
#[must_use]
pub fn mod_id(source: &Path) -> String {
    let folder = source.parent().map_or_else(String::new, |p| p.to_string_lossy().into_owned());
    folder.replace(' ', "_").replace('\\', "/").to_lowercase()
}

/// Write `machines` and `tools` into the catalog under `out`, and `dig` into
/// the dig tools: over what is there for a `partial` build, afresh for a whole one.
/// The catalog as written.
///
/// # Errors
/// A file cannot be read or written.
pub fn write(
    out: &Path,
    partial: bool,
    machines: Vec<MachineRow>,
    tools: Vec<ToolRow>,
    dig: BTreeMap<String, Measured>,
) -> Result<Catalog> {
    let dir = out.join("fs");
    std::fs::create_dir_all(&dir).with_context(|| format!("create {}", dir.display()))?;
    let path = dir.join("catalog.toml");
    let mut catalog: Catalog = match std::fs::read_to_string(&path) {
        Ok(text) if partial => toml::from_str(&text).with_context(|| format!("parse {}", path.display()))?,
        _ => Catalog::default(),
    };
    catalog.machines.retain(|m| !machines.iter().any(|n| n.stem == m.stem));
    catalog.machines.extend(machines);
    catalog.machines.sort_by(|a, b| a.stem.cmp(&b.stem));
    catalog.tools.retain(|t| !tools.iter().any(|n| n.id == t.id));
    catalog.tools.extend(tools);
    catalog.tools.sort_by(|a, b| a.id.cmp(&b.id));
    for t in &mut catalog.tools {
        t.own = catalog.machines.iter().any(|m| m.own_tools && in_pack(&t.pack, &m.pack));
    }
    let _ = std::fs::remove_file(&path);
    std::fs::write(&path, toml::to_string(&catalog)?).with_context(|| format!("write {}", path.display()))?;

    let path = dir.join("dig_tools.toml");
    let mut all: BTreeMap<String, Measured> = match std::fs::read_to_string(&path) {
        Ok(text) if partial => toml::from_str(&text).with_context(|| format!("parse {}", path.display()))?,
        _ => BTreeMap::new(),
    };
    all.extend(dig);
    let _ = std::fs::remove_file(&path);
    std::fs::write(&path, toml::to_string(&all)?).with_context(|| format!("write {}", path.display()))?;
    Ok(catalog)
}

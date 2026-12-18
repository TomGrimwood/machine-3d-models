//! One build: machines and tools from unpacked mods into an assets folder,
//! with the catalog a simulator reads.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result};
use rayon::prelude::*;

use crate::tool::{self, Tools};
use crate::picture::{self, Picture, Stand};
use crate::{Machine, catalog, decimate, parts};

/// What to build, from where, into where.
pub struct Job<'a> {
    /// One folder a mod.
    pub mods: &'a Path,
    /// What stands in for FS's `$data`.
    pub data: &'a [PathBuf],
    pub out: &'a Path,
    pub machines: &'a [Machine],
    /// The tools to build, of `tools`.
    pub chosen: &'a [&'a str],
    pub tools: &'a Tools,
    /// Add to the catalog that is there.
    pub partial: bool,
}

/// What came of it.
pub struct Outcome {
    /// A line each built.
    pub built: Vec<String>,
    /// Name and why, each that was not.
    pub failed: Vec<(String, anyhow::Error)>,
    /// What [`draw`] is to picture: every machine and tool built.
    pub pictures: Vec<Picture>,
}

impl Job<'_> {
    /// Build them all; one that fails leaves the others.
    ///
    /// # Errors
    /// What they share cannot be written.
    pub fn run(&self) -> Result<Outcome> {
        let (mods, data, out) = (self.mods, self.data, self.out);
        std::fs::create_dir_all(out).with_context(|| format!("create {}", out.display()))?;
        parts::track_shoe(mods, out)?;
        let machines: Vec<_> = self.machines.par_iter().map(|m| (m, m.build(mods, data, out))).collect();
        let tools: Vec<_> = self
            .chosen
            .par_iter()
            .filter_map(|id| Some((*id, self.tools.tool.get(*id)?)))
            .map(|(id, spec)| {
                let style = self.tools.pack.get(&spec.pack).cloned().unwrap_or_default();
                (id, tool::build(id, spec, &style, mods, data, out))
            })
            .collect();
        let mut outcome = Outcome { built: Vec::new(), failed: Vec::new(), pictures: Vec::new() };
        let (mut tool_rows, mut machine_rows, mut dig) = (Vec::new(), Vec::new(), BTreeMap::new());
        let (mut drawn_machines, mut drawn_tools) = (Vec::new(), Vec::new());
        for (id, result) in tools {
            match result {
                Ok((d, row, measured)) => {
                    outcome.built.push(format!(
                        "{:<36} {:>3} bodies {:>3} meshes {:>8} -> {:>7} tris  {}{}",
                        id,
                        d.bodies,
                        d.meshes,
                        d.full_triangles,
                        d.triangles,
                        row.joints.join("+"),
                        measured.as_ref().map_or_else(String::new, |m| format!(" struck {:.3} m3", m.struck_m3)),
                    ));
                    drawn_tools.push((row.id.clone(), row.pack.clone(), row.file.clone()));
                    tool_rows.push(row);
                    dig.extend(measured.map(|m| (id.to_owned(), m)));
                }
                Err(e) => outcome.failed.push((id.to_owned(), e)),
            }
        }
        for (machine, result) in machines {
            match result {
                Ok(d) => {
                    outcome.built.push(format!(
                        "{:<30} {:>3} bodies {:>3} meshes {:>8} -> {:>7} tris",
                        d.name, d.bodies, d.meshes, d.full_triangles, d.triangles
                    ));
                    match &d.tool_row {
                        Some(tool) => drawn_tools.push((tool.id.clone(), tool.pack.clone(), tool.file.clone())),
                        // A variant is shown as the machine it is one of.
                        None if machine.base.is_some() => {}
                        None => drawn_machines.push((d.name.clone(), machine.picture.clone().unwrap_or_else(|| machine.name.clone()))),
                    }
                    machine_rows.extend(d.row);
                    tool_rows.extend(d.tool_row);
                }
                Err(e) => outcome.failed.push((machine.name.clone(), e)),
            }
        }
        let catalog = catalog::write(out, self.partial, machine_rows, tool_rows, dig)?;
        // A machine with its own pack's bucket, a tool stood as its pack's
        // machine carries it.
        let machines = drawn_machines.iter().map(|(stem, name)| Picture::machine(&format!("{stem}.xml"), name, catalog.own_bucket(stem)));
        let tools = drawn_tools.iter().map(|(id, pack, file)| Picture::tool(file, id, Stand::Tool(catalog.pack_frame(pack))));
        outcome.pictures = machines.chain(tools).collect();
        Ok(outcome)
    }
}

/// Cut the drawn meshes of every model in `out` that the build wrote whole,
/// and say what it came to.
///
/// # Errors
/// A mesh cannot be read or written.
pub fn cut(out: &Path, machines: &[String]) -> Result<String> {
    let began = Instant::now();
    let models = decimate::models_in(out, machines)?;
    let records = decimate::drawn_meshes(out, &models)?;
    let (before, after) = records.iter().fold((0, 0), |(b, a), r| (b + r.before, a + r.after));
    Ok(format!(
        "cut {} drawn meshes, {before} -> {after} triangles, in {:.1} s",
        records.len(),
        began.elapsed().as_secs_f64()
    ))
}

/// Draw the pictures of what a build wrote ([`Outcome::pictures`]), from its
/// drawn meshes as they stand: after [`cut`], so as they are shown. What it
/// came to.
#[must_use]
pub fn draw(out: &Path, pictures: &[Picture]) -> String {
    let began = Instant::now();
    let drawn = picture::draw(out, pictures);
    format!("drew {drawn} of {} pictures in {:.1} s", pictures.len(), began.elapsed().as_secs_f64())
}

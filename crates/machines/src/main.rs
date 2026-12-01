//! `machines --bundle <zip> -o <assets> [name ...]`, or from unpacked mods with
//! `--mods <dir> --data <dir>`.

use std::path::PathBuf;
use std::process::ExitCode;

use anyhow::{Context, Result, bail};
use machines::Machine;
use machines::tool::{self, Tools};
use rayon::prelude::*;

const USAGE: &str =
    "usage: machines (--bundle <zip> [--packs DIR]... | --mods <unpacked mods> [--data DIR]...) -o <assets> [--machines DIR] [--relock] [name ...]\n\
     --packs: a folder of mod archives (ZIP or RAR) packs.toml names that the bundle does not carry\n\
     --relock: keep this build's models as machines/models.lock (a build says which models a change moved)\n\
     machines inspect <mod>: what a mod states and what of it we do not read; machines new <mod> ...: start a\n\
     machine's spec; machines doctor ...: examine a built machine; machines cut <assets>: cut its whole drawn meshes\n\
     MACHINES_UNCUT=1: full_detail/ left whole (every triangle of the mods), for comparing with the cut";

fn run() -> Result<bool> {
    let mut root = PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines"));
    let given: Vec<String> = std::env::args().skip(1).collect();
    match given.first().map(String::as_str) {
        Some("doctor") => return machines::doctor::cli(&given[1..], &root),
        Some("new") => return machines::scaffold::cli(&given[1..], &root),
        Some("inspect") => return machines::inspect::cli(&given[1..]),
        Some("cut") => {
            let out = PathBuf::from(given.get(1).context(USAGE)?);
            let names: Vec<String> = Machine::load_all(&root)?.into_iter().map(|m| m.name).collect();
            cut(&out, &names)?;
            return Ok(true);
        }
        _ => {}
    }
    let (mut bundle, mut mods, mut out, mut data, mut names) = (None, None, None, Vec::new(), Vec::new());
    let mut extra = Vec::new();
    let mut relock = false;
    let mut args = given.into_iter();
    while let Some(arg) = args.next() {
        let mut value = |flag: &str| args.next().with_context(|| format!("{flag} needs a value"));
        match arg.as_str() {
            "--bundle" => bundle = Some(PathBuf::from(value("--bundle")?)),
            "--mods" => mods = Some(PathBuf::from(value("--mods")?)),
            "-o" | "--out" => out = Some(PathBuf::from(value("--out")?)),
            "--packs" => extra.push(PathBuf::from(value("--packs")?)),
            "--data" => data.push(PathBuf::from(value("--data")?)),
            "--machines" => root = PathBuf::from(value("--machines")?),
            "--relock" => relock = true,
            "-h" | "--help" => bail!(USAGE),
            other if other.starts_with('-') => bail!("unknown option {other}\n{USAGE}"),
            other => names.push(other.to_owned()),
        }
    }
    let out = out.context(USAGE)?;
    std::fs::create_dir_all(&out).with_context(|| format!("create {}", out.display()))?;
    let work = out.join(".unpacked");
    let mods = match bundle {
        Some(zip) => {
            let _ = std::fs::remove_dir_all(&work);
            let text = std::fs::read_to_string(root.join("../packs.toml")).context("read packs.toml")?;
            let packs = toml::from_str(&text).context("parse packs.toml")?;
            let unpacked = machines::bundle::unpack(&zip, &work, &out, &packs)?;
            machines::bundle::add_extra(&unpacked.mods, &extra, &packs)?;
            data.push(unpacked.shared);
            unpacked.mods
        }
        None => mods.context(USAGE)?,
    };
    machines::parts::track_shoe(&mods, &out)?;
    let mut all = Machine::load_all(&root)?;
    if !names.is_empty() {
        all.retain(|m| names.contains(&m.name));
    }
    let results: Vec<_> = all.par_iter().map(|m| (m, m.build(&mods, &data, &out))).collect();
    let tools = Tools::load(&root.join("../tools.toml"))?;
    let chosen: Vec<_> = tools.tool.iter().filter(|(id, _)| names.is_empty() || names.contains(id)).collect();
    let built: Vec<_> = chosen
        .par_iter()
        .map(|(id, spec)| {
            let style = tools.pack.get(&spec.pack).cloned().unwrap_or_default();
            ((*id).clone(), tool::build(id, spec, &style, &mods, &data, &out))
        })
        .collect();
    let mut ok = true;
    let (mut tool_rows, mut dig) = (Vec::new(), std::collections::BTreeMap::new());
    let mut machine_rows = Vec::new();
    for (id, result) in built {
        match result {
            Ok((d, row, measured)) => {
                println!(
                    "{:<36} {:>3} bodies {:>3} meshes {:>8} -> {:>7} tris  {}{}",
                    id,
                    d.bodies,
                    d.meshes,
                    d.full_triangles,
                    d.triangles,
                    row.joints.join("+"),
                    measured.as_ref().map_or_else(String::new, |m| format!(" struck {:.3} m3", m.struck_m3)),
                );
                tool_rows.push(row);
                if let Some(m) = measured {
                    dig.insert(id, m);
                }
            }
            Err(e) => {
                ok = false;
                eprintln!("FAILED {id}: {e:#}");
            }
        }
    }
    for (machine, result) in results {
        match result {
            Ok(d) => {
                println!(
                    "{:<30} {:>3} bodies {:>3} meshes {:>8} -> {:>7} tris",
                    d.name, d.bodies, d.meshes, d.full_triangles, d.triangles
                );
                machine_rows.extend(d.row);
                tool_rows.extend(d.tool_row);
            }
            Err(e) => {
                ok = false;
                eprintln!("FAILED {}: {e:#}", machine.name);
            }
        }
    }
    machines::catalog::write(&out, !names.is_empty(), machine_rows, tool_rows, dig)?;
    let _ = std::fs::remove_dir_all(&work);
    if std::env::var_os(machines::decimate::UNCUT_VAR).is_none() {
        let every: Vec<String> = Machine::load_all(&root)?.into_iter().map(|m| m.name).collect();
        cut(&out, &every)?;
    }
    // The doctor's static checks on every machine built, said and written
    // beside it. They do not fail the build: the doctor is a checker, the
    // assets are written either way; the last line names the red ones.
    let mut red = Vec::new();
    for machine in &all {
        let path = out.join(format!("{}.xml", machine.name));
        if !path.exists() || machines::doctor::provenance::Provenance::beside(&path).is_none() {
            continue;
        }
        let exam = machines::doctor::Exam::of(&path, None)?;
        let dir = out.join("doctor").join(exam.stem());
        machines::doctor::report::write(&exam, &dir)?;
        let green = machines::doctor::verdict(&exam, &out)?;
        if !green {
            red.push(exam.stem());
            print!("{}", machines::doctor::report::summary(&exam, &dir));
        }
    }
    if !red.is_empty() {
        println!("red, every asset written: {}", red.join(", "));
    }
    // Which models this build moved against the lock: said, never failed on.
    let built: Vec<String> = all.iter().map(|m| m.name.clone()).collect();
    for line in machines::lock::check(&out, &root, &built, !names.is_empty(), relock)? {
        println!("{line}");
    }
    Ok(ok)
}

/// The drawn meshes of every model in `out` cut, those the build wrote whole.
fn cut(out: &std::path::Path, machines: &[String]) -> Result<()> {
    let began = std::time::Instant::now();
    let models = machines::decimate::models_in(out, machines)?;
    let records = machines::decimate::drawn_meshes(out, &models)?;
    let (before, after) = records.iter().fold((0, 0), |(b, a), r| (b + r.before, a + r.after));
    println!(
        "cut {} drawn meshes, {before} -> {after} triangles, in {:.1} s",
        records.len(),
        began.elapsed().as_secs_f64()
    );
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("{e:#}");
            ExitCode::FAILURE
        }
    }
}

//! `machines --bundle <zip> -o <assets> [name ...]`, or from unpacked mods with
//! `--mods <dir> --data <dir>`.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use anyhow::{Context, Result, bail};
use machines::Machine;
use machines::assets::{Job, cut, draw};
use machines::tool::Tools;

const USAGE: &str =
    "usage: machines (--bundle <zip> [--packs DIR]... | --mods <unpacked mods> [--data DIR]...) -o <assets> [--machines DIR] [--relock] [name ...]\n\
     --packs: a folder of mod archives (ZIP or RAR) packs.toml names that the bundle does not carry\n\
     --relock: keep this build's models as machines/models.lock (a build says which models a change moved)\n\
     machines mods [--json]: the mods to download and what each gives; machines import <downloads> -o <dir>:\n\
     convert those in a folder, each into a folder of its own\n\
     machines inspect <mod>: what a mod states and what of it we do not read; machines new <mod> ...: start a\n\
     machine's spec; machines doctor ...: examine a built machine; machines cut <assets>: cut its whole drawn meshes;\n\
     machines picture <model.xml> <png> [--tool]: draw a built model's picture again (--tool: as a machine carries it), alone\n\
     MACHINES_UNCUT=1: full_detail/ left whole (every triangle of the mods), for comparing with the cut";

fn run() -> Result<bool> {
    let mut root = PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines"));
    let given: Vec<String> = std::env::args().skip(1).collect();
    match given.first().map(String::as_str) {
        Some("doctor") => return machines::doctor::cli(&given[1..], &root),
        Some("new") => return machines::scaffold::cli(&given[1..], &root),
        Some("mods") => return machines::import::list(&given[1..]),
        Some("import") => return machines::import::cli(&given[1..]),
        Some("inspect") => return machines::inspect::cli(&given[1..]),
        Some("picture") => {
            use machines::picture::{Picture, Stand};
            let (xml, png, stand) = match &given[1..] {
                [xml, png] => (xml, png, Stand::Machine),
                [xml, png, tool] if tool == "--tool" => (xml, png, Stand::Tool([1.0, 0.0, 0.0, 0.0])),
                _ => bail!(USAGE),
            };
            let began = std::time::Instant::now();
            Picture { model: xml.clone(), png: png.clone(), stand, carries: None }.write(Path::new(""))?;
            println!("{png} in {:.0} ms", began.elapsed().as_secs_f64() * 1000.0);
            return Ok(true);
        }
        Some("cut") => {
            let out = PathBuf::from(given.get(1).context(USAGE)?);
            let names: Vec<String> = Machine::load_all(&root)?.into_iter().map(|m| m.name).collect();
            println!("{}", cut(&out, &names)?);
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
    let mut brought = Vec::new();
    let mods = match bundle {
        Some(zip) => {
            let _ = std::fs::remove_dir_all(&work);
            let packs = machines::packs::load(&root.join("../packs.toml"))?;
            let unpacked = machines::bundle::unpack(&zip, &work, &out, &packs)?;
            machines::bundle::add_extra(&unpacked.mods, &extra, &packs)?;
            data.push(unpacked.shared);
            brought = unpacked.kept;
            unpacked.mods
        }
        None => mods.context(USAGE)?,
    };
    let mut all = Machine::load_all(&root)?;
    if !names.is_empty() {
        all.retain(|m| names.contains(&m.name));
    }
    let tools = Tools::load(&root.join("../tools.toml"))?;
    let chosen: Vec<&str> = tools.tool.keys().filter(|id| names.is_empty() || names.contains(id)).map(String::as_str).collect();
    let outcome =
        Job { mods: &mods, data: &data, out: &out, machines: &all, chosen: &chosen, tools: &tools, partial: !names.is_empty() }.run()?;
    for line in &outcome.built {
        println!("{line}");
    }
    for (name, e) in &outcome.failed {
        eprintln!("FAILED {name}: {e:#}");
    }
    let _ = std::fs::remove_dir_all(&work);
    if std::env::var_os(machines::decimate::UNCUT_VAR).is_none() {
        let every: Vec<String> = Machine::load_all(&root)?.into_iter().map(|m| m.name).collect();
        println!("{}", cut(&out, &every)?);
    }
    // A picture the bundle brings is the one shown.
    let pictures: Vec<_> = outcome.pictures.iter().filter(|p| !brought.iter().any(|b| *b == Path::new(&p.png))).cloned().collect();
    println!("{}", draw(&out, &pictures));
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
    Ok(outcome.failed.is_empty())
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

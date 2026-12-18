//! `machines import <downloads> -o <dir>`: the mods in a folder of downloads,
//! each converted into a folder of its own, with nothing else needed.
//!
//! It looks at every archive there, knows a mod by what is in it (or by its
//! name, where it cannot be read), converts what is new or changed, and
//! removes what is no longer among the downloads. A mod is built aside and
//! moved into place whole, so `<dir>/<id>/` is complete or not there; inside
//! it is an assets folder like any build's. `download.json` there says what
//! it was made from.
//!
//! It tells its caller how it goes on standard output, a JSON object a line:
//! `mod`, `file`, `state` (`waiting`, `converting`, `ready`, `failed`,
//! `removed`, or `unknown` for an archive that is none of our mods) and
//! `why`, and `{"done":true}` at the end.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::time::UNIX_EPOCH;

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use serde_json::json;

use crate::assets::{Job, cut, draw};
use crate::packs::{self, Pack};
use crate::tool::Tools;
use crate::{Machine, scaffold, specs, wheels};

/// What a mod's folder was made from.
const STAMP: &str = "download.json";
/// What each archive was found to be, so it is opened once.
const SEEN: &str = ".seen.json";
const WORK: &str = ".work";

/// An archive as it stands on the disk: another size or time is another file.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
struct Download {
    file: String,
    size: u64,
    /// When it was written, s since 1970.
    time: u64,
}

#[derive(Debug, PartialEq, Eq, Serialize, Deserialize)]
struct Stamp {
    recipe: String,
    /// Without their names: a renamed download is the same one.
    from: Vec<(u64, u64)>,
    /// What of the mod did not build.
    why: Option<String>,
}

#[derive(Default, Serialize, Deserialize)]
struct Seen {
    recipe: String,
    files: Vec<(Download, Option<String>)>,
}

/// The mods and what is built from each.
struct Recipes {
    packs: Vec<Pack>,
    machines: Vec<Machine>,
    tools: Tools,
}

impl Recipes {
    fn read(dir: &Path) -> Result<Self> {
        let root = specs::write(dir)?;
        Ok(Self {
            packs: packs::load(&dir.join("packs.toml"))?,
            machines: Machine::load_all(&root)?,
            tools: Tools::load(&dir.join("tools.toml"))?,
        })
    }

    /// The files in `pack` something is built from, within its folder.
    fn sources(&self, pack: &Pack) -> BTreeSet<PathBuf> {
        let machines = self.machines.iter().map(|m| m.source.as_path());
        let tools = self.tools.tool.values().map(|t| Path::new(&t.source));
        machines.chain(tools).filter_map(|s| s.strip_prefix(&pack.folder).ok()).map(Path::to_path_buf).collect()
    }
}

/// What an archive holds of a mod: the folder, within it, that the mod's
/// files are read from, and where that goes in the mod's own.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Place {
    from: PathBuf,
    to: PathBuf,
}

/// Where `sources` lie among `files`: each place that holds at least half of
/// them, so a mod that has one file named like ours is not taken for it.
fn places(sources: &BTreeSet<PathBuf>, parts: bool, files: &[PathBuf]) -> Vec<Place> {
    let mut groups: BTreeMap<PathBuf, Vec<PathBuf>> = BTreeMap::new();
    for source in sources {
        let part = if parts { source.components().next().map(|c| PathBuf::from(c.as_os_str())) } else { None };
        let to = part.unwrap_or_default();
        let rest = source.strip_prefix(&to).unwrap_or(source).to_path_buf();
        groups.entry(to).or_default().push(rest);
    }
    let mut found = Vec::new();
    for (to, wanted) in groups {
        let mut roots: BTreeMap<PathBuf, usize> = BTreeMap::new();
        for rest in &wanted {
            for file in files.iter().filter(|f| f.ends_with(rest)) {
                let root: PathBuf = file.components().take(file.components().count() - rest.components().count()).collect();
                *roots.entry(root).or_default() += 1;
            }
        }
        // The most of it; of equals the one nearest the top.
        let best = roots.into_iter().max_by_key(|(root, n)| (*n, std::cmp::Reverse(root.components().count())));
        if let Some((from, n)) = best
            && 2 * n >= wanted.len()
        {
            found.push(Place { from, to });
        }
    }
    found
}

fn is_archive(path: &Path) -> bool {
    path.extension().is_some_and(|x| x.eq_ignore_ascii_case("zip") || x.eq_ignore_ascii_case("rar"))
}

/// The files in a ZIP, with those of the ZIPs inside it as they unpack:
/// `None` where it cannot be read.
fn listing<R: std::io::Read + std::io::Seek>(archive: R, inner: bool) -> Option<Vec<PathBuf>> {
    use std::io::Read;
    let mut zip = zip::ZipArchive::new(archive).ok()?;
    let mut files: Vec<PathBuf> = zip.file_names().map(|n| PathBuf::from(n.replace('\\', "/"))).collect();
    let packed: Vec<PathBuf> = files.iter().filter(|f| inner && is_archive(f)).cloned().collect();
    for path in packed {
        let mut bytes = Vec::new();
        let name = path.to_string_lossy();
        if zip.by_name(&name).is_ok_and(|mut e| e.read_to_end(&mut bytes).is_ok())
            && let Some(held) = listing(std::io::Cursor::new(bytes), false)
        {
            files.extend(held.into_iter().map(|f| path.with_extension("").join(f)));
        }
    }
    Some(files)
}

/// Every file under `dir`, from it.
fn files_in(dir: &Path) -> Vec<PathBuf> {
    let (mut files, mut stack) = (Vec::new(), vec![dir.to_path_buf()]);
    while let Some(d) = stack.pop() {
        for path in fs::read_dir(&d).into_iter().flatten().flatten().map(|e| e.path()) {
            if path.is_dir() {
                stack.push(path);
            } else if let Ok(file) = path.strip_prefix(dir) {
                files.push(file.to_path_buf());
            }
        }
    }
    files
}

/// Whether `file` is named as the mod's download is, or a browser's second
/// copy of it (`EWR170E (1).zip`).
fn named(pack: &Pack, file: &str) -> bool {
    let stem = |f: &str| {
        let stem = Path::new(f).file_stem().unwrap_or_default().to_string_lossy().to_lowercase();
        let copy = stem.rsplit_once('(').filter(|(_, n)| n.strip_suffix(')').is_some_and(|n| n.parse::<u32>().is_ok()));
        copy.map_or_else(|| stem.clone(), |(first, _)| first.trim_end().to_owned())
    };
    stem(&pack.file) == stem(file)
}

/// The mod an archive is.
fn recognise(recipes: &Recipes, path: &Path, file: &str) -> Option<String> {
    let files = fs::File::open(path).ok().and_then(|f| listing(std::io::BufReader::new(f), true));
    let held = files.and_then(|files| {
        recipes.packs.iter().find(|p| !places(&recipes.sources(p), p.parts, &files).is_empty())
    });
    held.or_else(|| recipes.packs.iter().find(|p| named(p, file))).map(|p| p.id.clone())
}

/// The archives in `dir`.
fn downloads(dir: &Path) -> Result<Vec<Download>> {
    let entries = fs::read_dir(dir).with_context(|| format!("read {}", dir.display()))?;
    let mut found: Vec<Download> = entries
        .flatten()
        .filter(|e| is_archive(&e.path()))
        .filter_map(|e| {
            let about = fs::metadata(e.path()).ok().filter(|m| m.is_file() && m.len() > 0)?;
            let time = about.modified().ok()?.duration_since(UNIX_EPOCH).ok()?.as_secs();
            Some(Download { file: e.file_name().to_string_lossy().into_owned(), size: about.len(), time })
        })
        .collect();
    found.sort();
    Ok(found)
}

fn read_json<T: serde::de::DeserializeOwned>(path: &Path) -> Option<T> {
    serde_json::from_slice(&fs::read(path).ok()?).ok()
}

fn say(id: Option<&str>, file: &str, state: &str, why: Option<&str>) {
    println!("{}", json!({ "mod": id, "file": file, "state": state, "why": why }));
}

/// Convert one mod from its downloads, into `work/assets`. What of it did not
/// build, if the rest did.
fn convert(recipes: &Recipes, pack: &Pack, from: &[PathBuf], data: &Path, work: &Path) -> Result<Option<String>> {
    let (mods, out) = (work.join("mods"), work.join("assets"));
    let home = mods.join(&pack.folder);
    let sources = recipes.sources(pack);
    for (i, archive) in from.iter().enumerate() {
        let opened = work.join(format!("opened{i}"));
        if !archive.extension().is_some_and(|x| x.eq_ignore_ascii_case("rar")) {
            let whole = zip::ZipArchive::new(fs::File::open(archive)?).is_ok();
            anyhow::ensure!(whole, "the download is broken or cut short: download it again");
        }
        scaffold::open_archive(archive, &opened)?;
        scaffold::open_inner(&opened)?;
        let places = places(&sources, pack.parts, &files_in(&opened));
        anyhow::ensure!(!places.is_empty(), "not the version of {} this program knows ({} by {}, {} MB)", pack.title, pack.file, pack.author, pack.size_mb);
        for place in places {
            let to = home.join(&place.to);
            let _ = fs::remove_dir_all(&to);
            fs::create_dir_all(to.parent().context("a mod's folder")?)?;
            fs::rename(opened.join(&place.from), to.components().collect::<PathBuf>())
                .with_context(|| format!("move {}", place.from.display()))?;
        }
    }
    let here = |source: &Path| pack.holds(source) && (!pack.parts || mods.join(source).exists());
    let machines: Vec<Machine> = recipes.machines.iter().filter(|m| here(&m.source)).cloned().collect();
    let chosen: Vec<&str> = recipes.tools.tool.iter().filter(|(_, t)| here(Path::new(&t.source))).map(|(id, _)| id.as_str()).collect();
    let data = [data.to_path_buf()];
    let job = Job { mods: &mods, data: &data, out: &out, machines: &machines, chosen: &chosen, tools: &recipes.tools, partial: false };
    let mut outcome = job.run()?;
    if outcome.built.is_empty() {
        let (_, why) = outcome.failed.swap_remove(0);
        return Err(why);
    }
    let names: Vec<String> = machines.into_iter().map(|m| m.name).collect();
    cut(&out, &names)?;
    let _ = draw(&out, &outcome.pictures);
    let left: Vec<String> = outcome.failed.iter().map(|(name, why)| format!("{name} ({why:#})")).collect();
    Ok((!left.is_empty()).then(|| format!("left out: {}", left.join(", "))))
}

/// Bring `out` to what `from` holds.
///
/// # Errors
/// A folder cannot be read or written. A mod that will not convert is said,
/// and the others go on.
pub fn import(from: &Path, out: &Path) -> Result<()> {
    fs::create_dir_all(out).with_context(|| format!("create {}", out.display()))?;
    let found = downloads(from)?;
    // One at a time: a second program waits, then finds nothing to do.
    let lock = fs::File::create(out.join(".lock"))?;
    lock.lock().context("wait for another import")?;
    let work = out.join(WORK);
    let _ = fs::remove_dir_all(&work);
    let recipes = Recipes::read(&work.join("specs"))?;

    let mut seen: Seen = read_json(&out.join(SEEN)).unwrap_or_default();
    if seen.recipe != specs::RECIPE {
        seen.files.clear();
    }
    let mut now = Seen { recipe: specs::RECIPE.to_owned(), files: Vec::new() };
    let mut mods: BTreeMap<String, Vec<Download>> = BTreeMap::new();
    for download in found {
        let known = seen.files.iter().find(|(d, _)| *d == download).map(|(_, id)| id.clone());
        let id = known.unwrap_or_else(|| recognise(&recipes, &from.join(&download.file), &download.file));
        match &id {
            Some(id) => mods.entry(id.clone()).or_default().push(download.clone()),
            None => say(None, &download.file, "unknown", None),
        }
        now.files.push((download, id));
    }
    fs::write(out.join(SEEN), serde_json::to_vec(&now)?)?;

    for entry in fs::read_dir(out)?.flatten().filter(|e| e.path().join(STAMP).exists()) {
        let id = entry.file_name().to_string_lossy().into_owned();
        if !mods.contains_key(&id) {
            match fs::remove_dir_all(entry.path()) {
                Ok(()) => say(Some(&id), "", "removed", None),
                Err(e) => say(Some(&id), "", "failed", Some(&format!("could not be removed: {e}"))),
            }
        }
    }

    let mut waiting = Vec::new();
    for pack in &recipes.packs {
        let Some(mut held) = mods.remove(&pack.id) else { continue };
        held.sort_by_key(|d| d.time);
        // Two downloads of one mod: the newer. The parts of a pack add up.
        if !pack.parts {
            held.drain(..held.len() - 1);
        }
        let file = held.iter().map(|d| d.file.as_str()).collect::<Vec<_>>().join(", ");
        let from_now: Vec<(u64, u64)> = held.iter().map(|d| (d.size, d.time)).collect();
        let stamp: Option<Stamp> = read_json(&out.join(&pack.id).join(STAMP));
        match stamp.filter(|s| s.recipe == specs::RECIPE && s.from == from_now) {
            Some(stamp) => say(Some(&pack.id), &file, "ready", stamp.why.as_deref()),
            None => {
                say(Some(&pack.id), &file, "waiting", None);
                waiting.push((pack, held, file, from_now));
            }
        }
    }
    if !waiting.is_empty() {
        wheels::write(&work.join("data"))?;
    }
    // The smallest first, so something shows soonest.
    waiting.sort_by_key(|(_, held, ..)| held.iter().map(|d| d.size).sum::<u64>());
    for (pack, held, file, from_now) in waiting {
        say(Some(&pack.id), &file, "converting", None);
        let aside = work.join(&pack.id);
        let archives: Vec<PathBuf> = held.iter().map(|d| from.join(&d.file)).collect();
        let converted = catch_unwind(AssertUnwindSafe(|| convert(&recipes, pack, &archives, &work.join("data"), &aside)))
            .unwrap_or_else(|_| bail!("the mod is not as this program knows it"))
            .and_then(|why| {
                let stamp = Stamp { recipe: specs::RECIPE.to_owned(), from: from_now, why };
                let built = aside.join("assets");
                fs::write(built.join(STAMP), serde_json::to_vec_pretty(&stamp)?)?;
                let home = out.join(&pack.id);
                if home.exists() {
                    fs::remove_dir_all(&home).with_context(|| format!("replace {}", home.display()))?;
                }
                fs::rename(&built, &home).with_context(|| format!("move into {}", home.display()))?;
                Ok(stamp.why)
            });
        match converted {
            Ok(why) => say(Some(&pack.id), &file, "ready", why.as_deref()),
            Err(e) => say(Some(&pack.id), &file, "failed", Some(&format!("{e:#}"))),
        }
        let _ = fs::remove_dir_all(&aside);
    }
    let _ = fs::remove_dir_all(&work);
    println!("{}", json!({ "done": true }));
    Ok(())
}

/// `machines import <downloads> -o <dir>`.
///
/// # Errors
/// Bad arguments, or what [`import`] meets.
pub fn cli(args: &[String]) -> Result<bool> {
    match args {
        [from, flag, out] if flag == "-o" || flag == "--out" => import(Path::new(from), Path::new(out))?,
        _ => bail!("usage: machines import <folder of downloaded mods> -o <folder>"),
    }
    Ok(true)
}

/// `machines mods [--json]`: the mods this program knows.
///
/// # Errors
/// The specs it carries cannot be read.
pub fn list(args: &[String]) -> Result<bool> {
    let dir = std::env::temp_dir().join(format!("machines-{}", std::process::id()));
    let recipes = Recipes::read(&dir);
    let _ = fs::remove_dir_all(&dir);
    let Recipes { packs, machines, tools } = recipes?;
    if args.first().is_some_and(|a| a == "--json") {
        println!("{}", packs::json(&packs, &machines, &tools));
        return Ok(true);
    }
    for p in &packs {
        println!("{} ({}, {}), {} MB\n  {}\n  {}", p.title, p.game, p.author, p.size_mb, p.file, p.url.as_deref().unwrap_or("no link known"));
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn paths(names: &[&str]) -> Vec<PathBuf> {
        names.iter().map(PathBuf::from).collect()
    }

    #[test]
    fn a_mod_is_known_by_what_is_in_it() {
        let sources: BTreeSet<PathBuf> = paths(&["xml/335P.xml", "xml/Bucket.xml"]).into_iter().collect();
        let place = |from: &str| vec![Place { from: from.into(), to: PathBuf::new() }];
        assert_eq!(places(&sources, false, &paths(&["xml/335P.xml", "xml/Bucket.xml"])), place(""));
        assert_eq!(places(&sources, false, &paths(&["a/b/xml/335P.xml", "a/b/xml/Bucket.xml"])), place("a/b"));
        assert!(places(&sources, false, &paths(&["335P.xml", "other/Bucket.xml"])).is_empty());
    }

    #[test]
    fn one_mod_of_a_pack_is_known_alone() {
        let sources: BTreeSet<PathBuf> = paths(&["D4/Catd4.xml", "D7/Catd7.xml", "D7/d7Ripper.xml"]).into_iter().collect();
        let found = places(&sources, true, &paths(&["Catd4.xml", "modDesc.xml"]));
        assert_eq!(found, [Place { from: PathBuf::new(), to: "D4".into() }]);
    }
}

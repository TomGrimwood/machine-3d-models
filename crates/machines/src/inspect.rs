//! `machines inspect <mod archive | folder>`: what a mod states, before
//! anything is built from it. For each vehicle XML, the store items it
//! bundles, and section by section (components, wheels, crawlers, attacher
//! joints, moving tools, the motor, the blade or bucket) every key the mod
//! sets that neither the importer nor this crate mentions, with one of its
//! values and what the game says the key means.
//!
//! The meanings come from the game's documented Lua, read where it is checked
//! out (`$FS25_LUADOC`, else `~/code/FS25-Community-LUADOC`): its
//! `schema:register(type, key, "meaning")` lines. It is GIANTS' code, so it
//! is read as it stands and nothing of it is kept here. Without it the keys
//! are listed with no meanings.
//!
//! "Not read" is a search of our source for the key's name, not a trace of
//! the build: a key mentioned for another purpose counts as read.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};

/// The sections of a vehicle XML that decide how the machine is built and
/// moves. The rest (sounds, lights, dashboards, paint, cameras, effects) is
/// counted and not listed.
const PHYSICAL: [&str; 20] = [
    "storeData",
    "base",
    "components",
    "joints",
    "wheels",
    "crawlers",
    "attacherJoints",
    "attachable",
    "cylindered",
    "motorized",
    "drivable",
    "articulatedAxis",
    "leveler",
    "bulldozer",
    "shovel",
    "ripper",
    "workAreas",
    "foldable",
    "animations",
    "suspensions",
];

/// Elements inside those sections that are sound, shop or screen, by a
/// piece of their name: their keys are left out unless a section is asked for.
const NOT_PHYSICAL: [&str; 14] = ["sound", "schema", "shop", "control", "dashboard", "effect", "light", "icon", "combination", "hud", "camera", "hose", "objectchange", "exhaust"];

/// One key a section sets.
#[derive(Default)]
struct Key {
    count: usize,
    element: String,
    example: String,
}

/// What the game says each key means, by the key's name: the documented
/// Lua's `schema:register` lines, each with the page it is on.
struct Meanings(BTreeMap<String, Vec<(String, String)>>);

impl Meanings {
    fn folder() -> PathBuf {
        std::env::var_os("FS25_LUADOC").map_or_else(
            || PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join("code/FS25-Community-LUADOC"),
            PathBuf::from,
        )
    }

    fn load() -> Self {
        let mut found = BTreeMap::<String, Vec<(String, String)>>::new();
        let mut stack = vec![Self::folder().join("docs/script")];
        while let Some(dir) = stack.pop() {
            for entry in std::fs::read_dir(&dir).into_iter().flatten().flatten() {
                let path = entry.path();
                if path.is_dir() {
                    stack.push(path);
                    continue;
                }
                if path.extension().is_none_or(|x| x != "md") {
                    continue;
                }
                let page = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                let Ok(text) = std::fs::read_to_string(&path) else { continue };
                for line in text.lines().filter(|l| l.contains("schema:register(")) {
                    // The quoted pieces in order: the key's (the last one
                    // with a `#`), then its meaning.
                    let quoted: Vec<&str> = line.split('"').skip(1).step_by(2).collect();
                    let Some(at) = quoted.iter().rposition(|q| q.contains('#')) else { continue };
                    let key = quoted[at].rsplit('#').next().unwrap_or_default();
                    let meaning = quoted.get(at + 1).copied().unwrap_or_default();
                    if !key.is_empty() && !meaning.is_empty() {
                        found.entry(key.to_owned()).or_default().push((page.clone(), meaning.to_owned()));
                    }
                }
            }
        }
        Self(found)
    }

    /// The meaning of `key` in `section`: from the page named for the
    /// section where there is one (`wheels` is `Wheels`, `WheelPhysics`).
    fn of(&self, section: &str, key: &str) -> Option<(&str, &str)> {
        let all = self.0.get(key)?;
        let stem = section.trim_end_matches('s').to_lowercase();
        let near = all.iter().find(|(page, _)| page.to_lowercase().starts_with(&stem));
        near.or_else(|| all.first()).map(|(page, meaning)| (page.as_str(), meaning.as_str()))
    }
}

/// Our own source, searched for a key's name: this crate's, and the
/// importer's as cargo checked it out for the locked revision.
struct Source(String);

impl Source {
    fn load() -> Self {
        let crate_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
        let mut dirs = vec![crate_dir.join("src")];
        let lock = std::fs::read_to_string(crate_dir.join("../../Cargo.lock")).unwrap_or_default();
        let rev = lock.lines().find_map(|l| l.split("i3d-to-mjcf.git").nth(1)?.split('#').nth(1)).map(|r| r.trim_end_matches('"').chars().take(7).collect::<String>());
        let home = std::env::var_os("CARGO_HOME").map_or_else(|| PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".cargo"), PathBuf::from);
        if let Some(rev) = rev {
            for checkout in std::fs::read_dir(home.join("git/checkouts")).into_iter().flatten().flatten() {
                if checkout.file_name().to_string_lossy().starts_with("i3d-to-mjcf-") {
                    dirs.push(checkout.path().join(&rev).join("src"));
                }
            }
        }
        let mut text = String::new();
        while let Some(dir) = dirs.pop() {
            for entry in std::fs::read_dir(&dir).into_iter().flatten().flatten() {
                let path = entry.path();
                if path.is_dir() {
                    dirs.push(path);
                } else if path.extension().is_some_and(|x| x == "rs") && path.file_name().is_some_and(|n| n != "inspect.rs") {
                    text.push_str(&std::fs::read_to_string(&path).unwrap_or_default());
                }
            }
        }
        Self(text)
    }

    fn mentions(&self, key: &str) -> bool {
        [format!("\"{key}\""), format!("#{key}\""), format!("@{key}"), format!(".{key}\"")].iter().any(|p| self.0.contains(p))
    }
}

/// Every vehicle XML under `folder`, by path.
fn vehicles(folder: &Path) -> Vec<PathBuf> {
    let (mut found, mut stack) = (Vec::new(), vec![folder.to_path_buf()]);
    while let Some(dir) = stack.pop() {
        for entry in std::fs::read_dir(&dir).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                stack.push(path);
            } else if path.extension().is_some_and(|x| x.eq_ignore_ascii_case("xml")) {
                let is_vehicle = std::fs::read_to_string(&path).is_ok_and(|t| roxmltree::Document::parse(&t).is_ok_and(|d| d.root_element().has_tag_name("vehicle")));
                if is_vehicle {
                    found.push(path);
                }
            }
        }
    }
    found.sort();
    found
}

fn short(value: &str) -> String {
    let value = value.split_whitespace().collect::<Vec<_>>().join(" ");
    if value.chars().count() > 28 { format!("{}...", value.chars().take(25).collect::<String>()) } else { value }
}

/// The keys each section of a vehicle XML sets, by section: sound, shop
/// and screen elements left out unless `whole`.
fn sections<'a>(root: roxmltree::Node<'a, 'a>, whole: bool) -> Vec<(&'a str, BTreeMap<String, Key>)> {
    let mut found = Vec::new();
    for section in root.children().filter(roxmltree::Node::is_element) {
        let mut keys = BTreeMap::<String, Key>::new();
        for node in section.descendants().filter(roxmltree::Node::is_element) {
            let element = node.tag_name().name().to_lowercase();
            if !whole && NOT_PHYSICAL.iter().any(|n| element.contains(n)) {
                continue;
            }
            for attribute in node.attributes() {
                let key = keys.entry(attribute.name().to_owned()).or_default();
                key.count += 1;
                if key.example.is_empty() {
                    key.example = short(attribute.value());
                    node.tag_name().name().clone_into(&mut key.element);
                }
            }
        }
        found.push((section.tag_name().name(), keys));
    }
    found
}

/// What to say of the mod.
enum Ask<'a> {
    /// A line a vehicle XML: its type, what it bundles, each physical
    /// section's keys and how many of them we do not read.
    Overview,
    /// One section's keys, each with a value and the game's meaning.
    Section(&'a str),
    /// One key: where the mod sets it and every meaning the game gives it.
    Key(&'a str),
}

/// One vehicle XML's lines.
fn vehicle(path: &Path, folder: &Path, meanings: &Meanings, source: &Source, all: bool, ask: &Ask) -> Result<String> {
    let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    let root = doc.root_element();
    let mut out = String::new();
    let name = path.strip_prefix(folder).unwrap_or(path).display().to_string();
    match ask {
        Ask::Overview => {
            let _ = write!(out, "  {name} ({})", root.attribute("type").unwrap_or("?"));
            // A store item that brings other items of the mod with it.
            let bundled: Vec<&str> = root
                .descendants()
                .filter(|n| n.has_tag_name("bundleElement"))
                .filter_map(|e| e.children().find(|c| c.has_tag_name("xmlFilename")).and_then(|f| f.text()))
                .map(str::trim)
                .collect();
            if !bundled.is_empty() {
                let _ = write!(out, "  BUNDLES {}: {}", bundled.len(), bundled.join(", "));
            }
            let _ = writeln!(out);
            let counted: Vec<String> = sections(root, false)
                .iter()
                .filter(|(tag, keys)| PHYSICAL.contains(tag) && !keys.is_empty())
                .map(|(tag, keys)| format!("{tag} {}/{}", keys.len(), keys.keys().filter(|k| !source.mentions(k)).count()))
                .collect();
            if !counted.is_empty() {
                let _ = writeln!(out, "      {}", counted.join("  "));
            }
        }
        Ask::Section(wanted) => {
            for (tag, keys) in sections(root, true).iter().filter(|(tag, _)| tag == wanted) {
                let _ = writeln!(out, "  {name} <{tag}>: {} keys", keys.len());
                for (key, set) in keys {
                    let read = source.mentions(key);
                    if read && !all {
                        continue;
                    }
                    let meaning = meanings.of(tag, key).map_or_else(String::new, |(page, m)| format!("  {page}: {m}"));
                    let _ = writeln!(out, "    {}{key} x{} <{}> = {}{meaning}", if read { "  " } else { "- " }, set.count, set.element, set.example);
                }
            }
        }
        Ask::Key(wanted) => {
            for node in root.descendants().filter(|n| n.attribute(*wanted).is_some()).take(6) {
                let _ = writeln!(out, "  {name} <{}> {wanted} = {}", node.tag_name().name(), short(node.attribute(*wanted).unwrap_or_default()));
            }
        }
    }
    Ok(out)
}

/// `machines inspect <mod archive | folder> [--section NAME [--all]] [--key NAME]`.
///
/// # Errors
/// The mod cannot be read.
pub fn cli(args: &[String]) -> Result<bool> {
    const USAGE: &str = "usage: machines inspect <mod archive | folder> [--section NAME [--all]] [--key NAME]\n  \
        alone: a line a vehicle XML: its type, the items it BUNDLES, and each section as keys/keys our source never mentions\n  \
        --section NAME: that section's keys we do not read (--all: every key), a value of each and what the game says it means\n  \
        --key NAME: where the mod sets a key and every meaning the game's Lua gives it";
    let (mut target, mut all, mut ask) = (None, false, Ask::Overview);
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--all" => all = true,
            "--section" => ask = Ask::Section(it.next().context(USAGE)?),
            "--key" => ask = Ask::Key(it.next().context(USAGE)?),
            "-h" | "--help" => anyhow::bail!(USAGE),
            other => target = Some(PathBuf::from(other)),
        }
    }
    let target = target.context(USAGE)?;
    let work = std::env::temp_dir().join(format!("machines-inspect-{}", std::process::id()));
    let folder = crate::scaffold::unpack(&target, &work)?;
    let meanings = Meanings::load();
    let source = Source::load();
    let found = vehicles(&folder);
    let lua = Meanings::folder();
    println!(
        "{}: {} vehicle XMLs; what a key means: {}",
        target.display(),
        found.len(),
        if meanings.0.is_empty() { format!("no {} here (set FS25_LUADOC)", lua.display()) } else { format!("{}/docs/script (--key NAME, --section NAME)", lua.display()) }
    );
    if let Ask::Key(key) = ask {
        for (page, meaning) in meanings.0.get(key).into_iter().flatten() {
            println!("  {page}.md: {meaning}");
        }
    }
    for path in &found {
        print!("{}", vehicle(path, &folder, &meanings, &source, all, &ask)?);
    }
    if matches!(ask, Ask::Overview) {
        println!("  (section keys/not read by us; `- key` in --section NAME is one our source never mentions)");
    }
    let _ = std::fs::remove_dir_all(&work);
    Ok(true)
}

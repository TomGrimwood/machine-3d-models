//! `machines new <mod zip or folder> --bundle <zip> [--name NAME] [-o DIR]`:
//! a starter spec from a mod. It reads the mod, works out the class from what
//! the mod states (crawlers or wheels, an articulation, a tipper, a blade on
//! three nested tools, the attacher's joint type), starts from the stock
//! machine of that class, keeps its class figures and drops its node names,
//! marks every line it could not fill with the published figure that goes
//! there, builds the machine and runs the doctor on it.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use i3d_to_mjcf::vehicle::Motion;
use i3d_to_mjcf::{Options, StartPose, assemble};

use crate::Machine;

/// What a scaffold made.
pub struct Made {
    pub spec: PathBuf,
    pub mjcf: PathBuf,
}

/// The stock machine each class starts from.
fn template(class: &str, tracked: bool) -> &'static str {
    match (class, tracked) {
        ("loader", true) => "ctl_jd335p",
        ("loader", false) => "ssl_jd334p",
        ("dozer", _) => "dozer_d71",
        ("wheel_loader", _) => "wheel_loader_l90",
        ("crawler_loader", _) => "loader_lr636",
        ("grader", _) => "grader_gd655",
        ("truck", _) => "truck_fh16",
        ("hauler", _) => "hauler_hm460",
        ("excavator", true) => "volvo_ecr145",
        _ => "volvo_ewr170",
    }
}

/// A vehicle XML that drives itself, under `dir`.
fn vehicles(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut stack = vec![dir.to_path_buf()];
    while let Some(d) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&d) else { continue };
        for e in entries.flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
            } else if p.extension().is_some_and(|x| x == "xml") {
                let text = std::fs::read_to_string(&p).unwrap_or_default();
                if text.contains("<vehicle") && text.contains("<motorized") && (text.contains("<wheels") || text.contains("<crawler")) {
                    out.push(p);
                }
            }
        }
    }
    out.sort();
    out
}

/// A tool in the mod that hangs on `joint` (an `<inputAttacherJoint>` of its
/// type): its XML under `mods`, and its attacher node.
fn tool_for(folder: &Path, mods: &Path, joint: &str) -> Option<(String, String)> {
    let mut stack = vec![folder.to_path_buf()];
    while let Some(d) = stack.pop() {
        for e in std::fs::read_dir(&d).ok()?.flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
                continue;
            }
            if p.extension().is_none_or(|x| x != "xml") {
                continue;
            }
            let text = std::fs::read_to_string(&p).unwrap_or_default();
            let doc = roxmltree::Document::parse(&text).ok()?;
            let input = doc.descendants().find(|n| n.has_tag_name("inputAttacherJoint") && n.attribute("jointType").is_some_and(|t| t.eq_ignore_ascii_case(joint)));
            if let (Some(i), Ok(rel)) = (input, p.strip_prefix(mods)) {
                return Some((rel.display().to_string(), i.attribute("node")?.to_owned()));
            }
        }
    }
    None
}

/// The class the mod's statements make it, and whether it runs on tracks.
fn class_of(v: &i3d_to_mjcf::vehicle::Vehicle) -> (&'static str, bool, String) {
    let parts = compose(v);
    let class = match (&parts.gear, &parts.tool) {
        (Gear::Articulated, Tool::Tipper) => "hauler",
        (_, Tool::Tipper) => "truck",
        (Gear::Articulated, Tool::LoaderArm(_) | Tool::FrontLoader) => "wheel_loader",
        (Gear::Tracks, Tool::FrontLoader) => "crawler_loader",
        (_, Tool::FrontLoader) => "loader",
        (Gear::Articulated, _) => "grader",
        (_, Tool::SwingArm) => "excavator",
        (Gear::Tracks, Tool::Blade(_) | Tool::AttachedBlade(_)) => "dozer",
        (_, Tool::LoaderArm(_)) => "loader",
        _ => "excavator",
    };
    (class, parts.gear == Gear::Tracks, parts.describe())
}

/// What carries a machine.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Gear {
    Tracks,
    Articulated,
    Tyres,
}

/// What a machine works with.
#[derive(Clone, Debug)]
pub enum Tool {
    Tipper,
    /// An arm on a slewing house.
    SwingArm,
    /// A blade on the machine's own tools, outermost first.
    Blade(Vec<String>),
    /// A blade hung on an attacher, by the attacher's node.
    AttachedBlade(String),
    /// A loader arm, by its attacher's joint type.
    LoaderArm(String),
    /// A loader arm on tools of its own the operator works as FS's front
    /// loader (`AXIS_FRONTLOADER_*`): its own, or bundled in by its store
    /// file.
    FrontLoader,
    Unknown,
}

/// A machine as the mod builds it: running gear and tool told apart, and
/// what hangs at its back.
#[derive(Clone, Debug)]
pub struct Parts {
    pub gear: Gear,
    pub tool: Tool,
    pub rear: Vec<String>,
}

impl Parts {
    #[must_use]
    pub fn describe(&self) -> String {
        let gear = match self.gear {
            Gear::Tracks => "tracks",
            Gear::Articulated => "an articulated frame on tyres",
            Gear::Tyres => "tyres",
        };
        let tool = match &self.tool {
            Tool::Tipper => "a tipping body".to_owned(),
            Tool::SwingArm => "an arm on a slewing house".to_owned(),
            Tool::Blade(t) => format!("a blade on its own {} tool{} ({})", t.len(), if t.len() == 1 { "" } else { "s" }, t.join(" > ")),
            Tool::AttachedBlade(a) => format!("a blade hung on its attacher `{a}`"),
            Tool::LoaderArm(j) => format!("a loader arm (a `{j}` attacher)"),
            Tool::FrontLoader => "a loader arm on its own tools".to_owned(),
            Tool::Unknown => "no tool it could tell".to_owned(),
        };
        let rear = if self.rear.is_empty() { String::new() } else { format!("; at its back: {}", self.rear.join(", ")) };
        format!("{gear} and {tool}{rear}")
    }
}

/// Tell a machine's running gear and tool apart from what its mod states.
#[must_use]
pub fn compose(v: &i3d_to_mjcf::vehicle::Vehicle) -> Parts {
    let tracked = v.wheels.iter().any(|w| w.physics.tire_type.as_deref() == Some("crawler") || w.physics.crawler.is_some()) || !v.crawlers.is_empty();
    let gear = if tracked {
        Gear::Tracks
    } else if v.articulation.is_some() {
        Gear::Articulated
    } else {
        Gear::Tyres
    };
    let named = |s: &str, words: &[&str]| words.iter().any(|w| s.to_lowercase().contains(w));
    let rear: Vec<String> = v
        .tools
        .iter()
        .map(|t| t.node.clone())
        .chain(v.attachers.iter().map(|a| a.node.clone()))
        .filter(|n| named(n, &["ripper", "winch", "rear"]))
        .collect();
    // FS's rotation axis 1 (y) is up: a tool turning about it is a swing, by
    // its name or by the stick that works it (a crane's arm).
    let swings = v.tools.iter().any(|t| {
        matches!(t.motion, Some(Motion::Rotation { axis: 1, .. }))
            && (named(&t.node, &["swing", "slew", "rotat", "cabin", "upper"]) || t.control.as_deref() == Some("AXIS_CRANE_ARM"))
    });
    let blade: Vec<String> = v
        .tools
        .iter()
        .filter(|t| matches!(t.motion, Some(Motion::Rotation { .. })) && !named(&t.node, &["ripper", "winch"]))
        .filter(|t| named(&t.node, &["blade", "dozer", "moldboard"]))
        .map(|t| t.node.clone())
        .collect();
    let attached = v.attachers.iter().find(|a| named(&a.node, &["blade", "dozer"]) || named(&a.joint_type, &["dozer"]));
    let loader = v.attachers.iter().find(|a| named(&a.joint_type, &["skidsteer", "wheelloader", "frontloader", "attachablefrontloader"]) && !named(&a.node, &["rake", "ripper", "winch", "rear"]));
    let tool = if v.tip_animation.is_some() {
        Tool::Tipper
    } else if swings {
        Tool::SwingArm
    } else if !blade.is_empty() {
        Tool::Blade(blade)
    } else if v.tools.iter().any(|t| t.control.as_deref().is_some_and(|c| c.starts_with("AXIS_FRONTLOADER"))) {
        Tool::FrontLoader
    } else if let Some(a) = attached {
        Tool::AttachedBlade(a.node.clone())
    } else if let Some(a) = loader {
        Tool::LoaderArm(a.joint_type.clone())
    } else if v.attachers.iter().any(|a| named(&a.joint_type, &["excavator", "hex"])) {
        Tool::SwingArm
    } else {
        Tool::Unknown
    };
    Parts { gear, tool, rear }
}

/// Keys of the template that name its own mod's nodes or files: dropped.
const NODES: [&str; 10] = ["hidden", "carrier", "claim", "force_visible", "keep_whole", "configs", "collision", "fixed_tools", "steering_wheel", "gnss"];
/// Keys in a class table that name its own mod's nodes: dropped, the rule
/// finds them.
const TABLE_NODES: [&str; 10] = [
    "undercarriage",
    "main_body",
    "moldboard",
    "edge_skip",
    "claim",
    "track_drag",
    "track_damping",
    "rollers_spin",
    // The chain is sized by the rule from the machine itself, never copied.
    "shoe_pitch",
    "shoe_thickness",
];
/// Tables that are its own art, masts or tool: dropped.
const TABLES: [&str; 10] = ["paint", "mast", "mast_cable", "display", "imu", "measure", "arm", "loader.bucket", "wheel_loader.bucket", "gnss"];

/// The starter spec's text.
#[allow(clippy::too_many_arguments, reason = "one call, every input named")]
fn starter(template_text: &str, template_name: &str, class: &str, source: &str, name: &str, loaded: &i3d_to_mjcf::Loaded, store: &str, tool: Option<(String, String)>) -> String {
    let v = &loaded.vehicle;
    let mut out = String::new();
    let _ = writeln!(out, "# {name}: scaffolded by `machines new` from {source}.");
    let _ = writeln!(out, "# Class `{class}`; class figures start as the {template_name}'s (marked FROM). Lines marked TODO want the");
    let _ = writeln!(out, "# maker's published figure. Everything else is read off the mod.");
    let _ = writeln!(out, "class = \"{class}\"\nmodel = \"{name}\"\nsource = \"{source}\"\nart = \"{name}\"");
    let mut skipping = false;
    let mut in_table = String::new();
    // The template's weight against this one's: its parts' masses scale by it.
    let template_mass = template_text
        .parse::<toml::Table>()
        .ok()
        .and_then(|t| t.get("published")?.get("mass")?.as_float());
    let own: f64 = v.components.iter().map(|c| c.mass).sum();
    let scale_by = template_mass.map_or(f64::NAN, |t| own / t);
    for line in template_text.lines() {
        let t = line.trim();
        if t.starts_with('#') || t.is_empty() {
            continue;
        }
        if t.starts_with('[') {
            in_table = t.trim_matches(|c| c == '[' || c == ']').to_owned();
            skipping = TABLES.iter().any(|x| in_table == *x || in_table.starts_with(&format!("{x}."))) || in_table == "published";
            if !skipping {
                let _ = writeln!(out, "\n{t}");
            }
            continue;
        }
        let key = t.split('=').next().unwrap_or("").trim();
        if skipping || (in_table.is_empty() && (["class", "model", "source", "bundle", "art"].contains(&key) || NODES.contains(&key))) || TABLE_NODES.contains(&key) {
            continue;
        }
        if in_table.is_empty() && key == "body_color" {
            let own = crate::store::text_of(&v.path).ok().and_then(|text| {
                let doc = roxmltree::Document::parse(&text).ok()?;
                crate::cab::colours(&doc).into_iter().next()
            });
            let _ = match own {
                Some((name, c)) => {
                    let [r, g, b] = c.map(crate::paint::srgb);
                    writeln!(out, "body_color = [{r:.3}, {g:.3}, {b:.3}, 1.0]  # the mod's {name}, as sRGB: TODO against the maker's photographs")
                }
                None => writeln!(out, "{t}"),
            };
            continue;
        }
        // A part's mass is the template's scaled to this machine's weight.
        let weighed = key.ends_with("_mass") || ["track_kv", "track_armature", "frame_damping"].contains(&key) || in_table.ends_with("ram_mass") || in_table.ends_with("part_mass") || in_table.ends_with(".mass");
        if weighed
            && let Some(v) = t.split('=').nth(1).and_then(|v| v.trim().parse::<f64>().ok())
            && scale_by.is_finite()
        {
            let _ = writeln!(out, "{key} = {:.1}  # FROM {template_name}, ×{scale_by:.2} for its weight", v * scale_by);
            continue;
        }
        let _ = writeln!(out, "{t}  # FROM {template_name}");
    }
    // The mod's own tool for its attacher: the bucket the class rule finds
    // the edge with.
    if let Some((file, node)) = tool.filter(|_| class == "loader" || class == "wheel_loader") {
        let _ = writeln!(out, "\n[{class}.bucket]\nsource = \"{file}\"\nattacher = \"{node}\"\nroot = \"0>\"");
    }
    // The published figures: what the mod's store text says, marked.
    let find = |word: &str| -> Option<f64> {
        let at = store.to_lowercase().find(word)?;
        store[at + word.len()..].split(|c: char| !(c.is_ascii_digit() || c == '.')).find(|s| !s.is_empty())?.parse().ok()
    };
    let _ = writeln!(out, "\n# What the maker publishes, in its units: from the spec sheet, not the game.\n[published]");
    let mass: f64 = v.components.iter().map(|c| c.mass).sum();
    let _ = writeln!(out, "mass = {mass:.0}  # TODO kg, operating weight (the mod's components weigh {mass:.0})");
    let speed = v.motor.as_ref().and_then(|m| m.max_forward).or_else(|| find("max. speed:"));
    let _ = writeln!(out, "top_speed = {:.1}  # TODO km/h top forward (the mod's maxForwardSpeed: a game figure)", speed.unwrap_or(10.0));
    let hp = v.motor.as_ref().and_then(|m| m.hp).or_else(|| find("power:"));
    if let Some(hp) = hp {
        let _ = writeln!(out, "power = {:.0}  # TODO kW (the mod's {hp:.0} hp; at the tyres, three quarters of it, on a tyred machine)", hp * 0.7457 * if class == "loader" || class == "dozer" || class == "excavator" { 1.0 } else { 0.75 });
    } else {
        let _ = writeln!(out, "# power = TODO kW");
    }
    let _ = writeln!(out, "pump = 90.0  # TODO l/min, the working hydraulics' standard flow");
    let _ = writeln!(out, "rimpull = {:.0}  # TODO kN at the tyres (0.6 of its weight to start)", 0.6 * mass * 9.81 / 1000.0);
    // The rest its class's checks judge it by: blanks, the doctor's
    // estimate written beside each once it has looked ([`estimate_blanks`]).
    let written = ["mass", "top_speed", "power", "pump", "rimpull"];
    for (figure, unit, by) in crate::published::required(class).iter().filter(|(f, _, _)| !written.contains(f)) {
        let _ = writeln!(out, "# {figure} = ?  # REQUIRED {unit}, for {by}");
    }
    out
}

/// The spec's blank `# <figure> = ?  # REQUIRED ...` lines with the doctor's
/// estimate of each beside them, off the machine as built.
fn estimate_blanks(spec: &Path, exam: &crate::doctor::Exam) -> Result<()> {
    let ctx = crate::doctor::checks::Ctx { model: &exam.model, gear: &exam.gear, prov: exam.prov.as_ref() };
    let estimates = crate::doctor::judge::estimates(&ctx);
    let text = std::fs::read_to_string(spec)?;
    let mut out = String::new();
    for line in text.lines() {
        let blank = line.strip_prefix("# ").and_then(|l| l.split_once(" = ?  # REQUIRED")).map(|(f, _)| f);
        match blank.and_then(|f| estimates.iter().find(|(e, _)| *e == f)) {
            Some((_, e)) if !line.contains("the doctor's estimate") => {
                let _ = writeln!(out, "{line}; the doctor's estimate: {e}");
            }
            _ => {
                let _ = writeln!(out, "{line}");
            }
        }
    }
    std::fs::write(spec, out)?;
    Ok(())
}

/// Make the spec, build it, examine it: the first vehicle of the mod.
///
/// # Errors
/// The mod cannot be read, or the build fails.
pub fn new(mod_path: &Path, work: &Path, data: &[PathBuf], root: &Path) -> Result<Made> {
    let mods = work.join("mods");
    let folder = unpack(mod_path, &mods)?;
    let found = vehicles(&folder);
    let vehicle = found.first().with_context(|| format!("{}: no vehicle XML that drives itself", mod_path.display()))?;
    new_vehicle(vehicle, &folder, work, data, root, None)
}

/// A mod's files into `mods/<its stem>`: a folder is linked, a ZIP or RAR
/// unpacked, and any archive inside it unpacked beside itself (a pack of
/// mods ships as a RAR of ZIPs). Returns the mod's folder.
///
/// # Errors
/// The archive cannot be read, or a RAR with no `unrar` to open it.
pub fn unpack(mod_path: &Path, mods: &Path) -> Result<PathBuf> {
    let stem = mod_path.file_stem().context("a mod's name")?.to_string_lossy().to_lowercase();
    let folder = mods.join(&stem);
    std::fs::create_dir_all(mods)?;
    if mod_path.is_dir() {
        if !folder.exists() {
            #[cfg(unix)]
            std::os::unix::fs::symlink(std::fs::canonicalize(mod_path)?, &folder)?;
        }
    } else if !folder.exists() {
        // A mod that will not open leaves no folder to be taken for one.
        open_archive(mod_path, &folder).inspect_err(|_| {
            let _ = std::fs::remove_dir_all(&folder);
        })?;
    }
    open_inner(&folder)?;
    Ok(folder)
}

/// Every archive inside `folder` unpacked beside itself, by its stem, two
/// levels down: a pack of mods ships as an archive of ZIPs.
///
/// # Errors
/// An archive inside cannot be read.
pub(crate) fn open_inner(folder: &Path) -> Result<()> {
    for _ in 0..2 {
        let mut inner = Vec::new();
        let mut stack = vec![folder.to_path_buf()];
        while let Some(d) = stack.pop() {
            for e in std::fs::read_dir(&d).into_iter().flatten().flatten() {
                let p = e.path();
                if p.is_dir() {
                    stack.push(p);
                } else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("zip") || x.eq_ignore_ascii_case("rar")) {
                    inner.push(p);
                }
            }
        }
        for a in inner {
            let dir = a.with_extension("");
            if !dir.exists() {
                open_archive(&a, &dir)?;
            }
        }
    }
    Ok(())
}

/// A ZIP's or a RAR's files into `into`.
///
/// # Errors
/// The archive cannot be read, or a RAR with no program here to open it.
pub(crate) fn open_archive(archive: &Path, into: &Path) -> Result<()> {
    let ext = archive.extension().map(|x| x.to_string_lossy().to_lowercase()).unwrap_or_default();
    std::fs::create_dir_all(into)?;
    if ext == "rar" {
        // Windows' own `tar` reads a RAR; elsewhere one of the others may be there.
        let opened = [("unrar", &["x", "-o+", "-inul"][..]), ("7z", &["x", "-y"]), ("bsdtar", &["-xf"]), ("tar", &["-xf"])].iter().any(|(program, args)| {
            std::process::Command::new(program)
                .args(*args)
                .arg(std::path::absolute(archive).unwrap_or_else(|_| archive.to_path_buf()))
                .current_dir(into)
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .status()
                .is_ok_and(|s| s.success())
        });
        anyhow::ensure!(opened, "{} is a RAR and nothing here opens it: install unrar or 7-Zip, or unpack it yourself and use the ZIP files in it", archive.file_name().unwrap_or_default().to_string_lossy());
        return Ok(());
    }
    let file = std::fs::File::open(archive).with_context(|| format!("open {}", archive.display()))?;
    let mut zip = zip::ZipArchive::new(file).with_context(|| format!("{}: not a ZIP", archive.display()))?;
    crate::bundle::extract(&mut zip, into)
}

/// The store file beside `vehicle` that bundles it first with the most items
/// of their own, if any does.
fn bundling(vehicle: &Path) -> Option<PathBuf> {
    let dir = vehicle.parent()?;
    let mut found: Vec<(usize, PathBuf)> = std::fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "xml"))
        .filter_map(|p| {
            let b = crate::store::Bundle::read(&p).ok()??;
            let first = b.elements.first()?.canonicalize().ok()?;
            (first == vehicle.canonicalize().ok()?).then_some((b.elements.len(), p))
        })
        .collect();
    found.sort();
    found.pop().map(|(_, p)| p)
}

/// The spec for one vehicle of a mod, built and examined.
///
/// # Errors
/// The vehicle cannot be read, or its build fails.
pub fn new_vehicle(vehicle: &Path, folder: &Path, work: &Path, data: &[PathBuf], root: &Path, name: Option<&str>) -> Result<Made> {
    let mods = work.join("mods");
    let source = vehicle.strip_prefix(&mods).unwrap_or(vehicle).display().to_string();
    let stem = vehicle.file_stem().context("a vehicle's name")?.to_string_lossy().to_lowercase();
    let name = name.map_or_else(|| stem.trim_start_matches("fs25_").trim_start_matches("fs22_").replace([' ', '.'], "_"), str::to_owned);
    let options = Options { pose: StartPose::Authored, data_dirs: data.to_vec(), ..Options::default() };
    // A store item that bundles it with items of their own (a blade, an
    // arm): the class is the whole's.
    let bundle = bundling(vehicle);
    let loaded = match &bundle {
        Some(b) => crate::store::assemble_item(b, &options, &[]),
        None => assemble(vehicle, &options, &()),
    }
    .with_context(|| format!("read {}", vehicle.display()))?;
    let (class, tracked, why) = class_of(&loaded.vehicle);
    let like = template(class, tracked);
    let template_text = std::fs::read_to_string(root.join(format!("{like}.toml")))?;
    let store = std::fs::read_to_string(vehicle.parent().unwrap_or(folder).join("modDesc.xml")).or_else(|_| std::fs::read_to_string(folder.join("modDesc.xml"))).unwrap_or_default();
    let joint = loaded.vehicle.attachers.first().map(|a| a.joint_type.clone()).unwrap_or_default();
    let tool = tool_for(vehicle.parent().unwrap_or(folder), &mods, &joint);
    let mut text = starter(&template_text, like, class, &source, &name, &loaded, &store, tool);
    if let Some(b) = &bundle {
        let line = format!("source = \"{source}\"\n");
        let with = format!("{line}bundle = \"{}\"\n", b.strip_prefix(&mods).unwrap_or(b).display());
        text = text.replacen(&line, &with, 1);
    }
    let specs = work.join("machines");
    std::fs::create_dir_all(&specs)?;
    let spec = specs.join(format!("{name}.toml"));
    std::fs::write(&spec, &text)?;
    println!("{name}: {why}: class {class}, from {like}; spec {}", spec.display());
    let todo = text.lines().filter(|l| l.contains("TODO")).count();
    let from = text.lines().filter(|l| l.contains("# FROM")).count();
    println!("  {} lines: {todo} TODO (published figures), {from} FROM {like} (class figures to check)", text.lines().filter(|l| !l.trim_start().starts_with('#') && !l.trim().is_empty()).count());
    let machine = Machine::load(&spec)?;
    let out = work.join("assets");
    machine.build(&mods, data, &out).with_context(|| format!("build {name}: the {class} rule could not rig this mod"))?;
    Ok(Made { spec, mjcf: out.join(format!("{name}.xml")) })
}

/// `machines new <mod zip, rar or folder> [--bundle <zip>] [--name NAME] [--vehicle FILE] [-o DIR]`.
/// A pack of several vehicles is scaffolded one spec a vehicle.
///
/// # Errors
/// Bad arguments or an unreadable mod.
pub fn cli(args: &[String], root: &Path) -> Result<bool> {
    let (mut target, mut bundle, mut out, mut name, mut only) = (None, None, None, None, None);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--bundle" => bundle = Some(PathBuf::from(it.next().context("--bundle ZIP")?)),
            "-o" | "--out" => out = Some(PathBuf::from(it.next().context("-o DIR")?)),
            "--name" => name = Some(it.next().context("--name NAME")?.clone()),
            "--vehicle" => only = Some(it.next().context("--vehicle FILE")?.clone()),
            other if !other.starts_with('-') => target = Some(PathBuf::from(other)),
            other => bail!("unknown option {other}"),
        }
    }
    let target = target.context("machines new <mod zip, rar or folder> [--bundle <zip>] [--name NAME] [--vehicle FILE] [-o DIR]")?;
    let work = out.unwrap_or_else(|| PathBuf::from("out/new"));
    std::fs::create_dir_all(&work)?;
    // FS's shared data (wheels, lamps) from the bundle, unpacked once.
    let mut data = Vec::new();
    let shared = work.join(".bundle/shared");
    if shared.exists() {
        data.push(shared);
    } else if let Some(zip) = bundle {
        let packs = crate::packs::load(&root.join("../packs.toml"))?;
        let unpacked = crate::bundle::unpack(&zip, &work.join(".bundle"), &work.join("assets"), &packs)?;
        // The shoe every belt wears, cut from a stock belt; then the stock
        // mods are not needed beside a new one: only the shared data.
        crate::parts::track_shoe(&unpacked.mods, &work.join("assets"))?;
        let _ = std::fs::remove_dir_all(&unpacked.mods);
        data.push(unpacked.shared);
    }
    let folder = unpack(&target, &work.join("mods"))?;
    let mut found = vehicles(&folder);
    if let Some(v) = &only {
        found.retain(|p| p.to_string_lossy().contains(v.as_str()));
    }
    anyhow::ensure!(!found.is_empty(), "{}: no vehicle XML that drives itself", target.display());
    if found.len() > 1 {
        println!("{} vehicles in {}: {}", found.len(), target.display(), found.iter().map(|p| p.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default()).collect::<Vec<_>>().join(", "));
    }
    let mut green = 0;
    for v in &found {
        let made = match new_vehicle(v, &folder, &work, &data, root, if found.len() == 1 { name.as_deref() } else { None }) {
            Ok(m) => m,
            Err(e) => {
                println!("  STOP {}: {e:#}", v.display());
                continue;
            }
        };
        let exam = crate::doctor::Exam::of(&made.mjcf, None)?;
        estimate_blanks(&made.spec, &exam)?;
        let dir = work.join("doctor").join(exam.stem());
        crate::doctor::report::write(&exam, &dir)?;
        print!("{}", crate::doctor::report::summary(&exam, &dir));
        green += usize::from(!exam.findings.iter().any(|f| f.level == crate::doctor::Level::Fail));
    }
    println!("{green} of {} green; next: fill the TODO and REQUIRED lines in {}/machines from the spec sheets (`unpublished = [..]` for one no sheet gives), check the FROM lines, then\n  machines --mods {} -o <assets> --machines {}/machines", found.len(), work.display(), work.join("mods").display(), work.display());
    Ok(green == found.len())
}

//! The machine doctor: reads any MJCF (a built machine by name, a bare file,
//! or a mod it first builds), tells its parts apart by rule, runs the checks
//! and says what is wrong, where it came from and where to fix it.
//!
//! ```text
//! machines doctor [tree|wheels|mass|drive|steer|contact|render|names|all] <name | file.xml | mod.zip | mod folder>
//!                 [--assets DIR] [--out DIR] [--driven DIR] [--json] [--all]
//! machines doctor explain <check id>
//! ```
//!
//! Each subcommand answers one question in under a screen; `all` prints a
//! dozen lines (what is wrong, worst first, and the subcommand that shows it)
//! and writes `report.md`, `report.json` and `outline.svg` under
//! `<out>/<file stem>/`. A finding is one line: the check, the part (as the
//! MJCF names it), measured, expected, and what to fix where.

pub mod checks;
pub mod fit;
pub mod gear;
pub mod judge;
pub mod model;
pub mod provenance;
pub mod report;
pub mod sheets;

use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use serde::Serialize;

use self::checks::{CHECKS, Ctx};
use self::gear::Gear;
use self::model::Model;
use self::provenance::Provenance;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Level {
    Fail,
    Warn,
    Ok,
}

#[derive(Clone, Debug, Serialize, serde::Deserialize)]
pub struct Finding {
    pub check: String,
    pub part: String,
    pub measured: String,
    pub expected: String,
    pub level: Level,
    pub fix: String,
}

/// The subcommands and the checks each runs, by id prefix.
pub const TOPICS: &[(&str, &[&str], &str)] = &[
    ("tree", &[], "the kinematic tree, one line a body, with each body's role"),
    ("wheels", &["wheels.", "tracks.", "axle."], "running gear: sizes against the drawn tyres and the mod, the ground line, pairs, tracks"),
    ("mass", &["mass."], "weight, centre of mass, tipping, densities, inertia, timescales"),
    ("drive", &["drive."], "top speed, pull, power limits, brakes, drive-line drag"),
    ("steer", &["steer."], "Ackermann, turning radius, locks, articulation"),
    ("contact", &["contact."], "friction, shapes near the ground, the names the rig and soil bind"),
    ("render", &["render."], "meshes against their shapes, missing or mirrored art"),
    ("names", &["names.", "blade."], "the interface earth-sim binds by name, and the blade functions published"),
    ("cab", &["cab."], "the cab against the mod: mirrors, levers and pedals that move, parts only its script adds, its paint"),
    ("tools", &["ripper."], "a ripper hung at the machine's mount: its reach against the published"),
    ("range", &["figure."], "the spec sheet's figures measured on the machine as built, against `[published]` (the MJCF's own, and earth-sim's sheets)"),
    ("published", &["published."], "the figures its class's checks judge it by, stated"),
    ("sized", &["sized."], "each value a rule sized for a requirement, recomputed from the MJCF"),
    ("fit", &["fit.", "render.boxes", "render.twice", "render.floating"], "its tools and parts: from its own pack, as wide as it, boxes in their art, nothing drawn twice or floating"),
];

/// Symptoms and the subcommand to look with first.
pub const SYMPTOMS: &[(&str, &str)] = &[
    ("pulls to one side", "wheels (pairs), contact (friction), drive (ratios)"),
    ("bounces or jitters at rest", "wheels (plane), mass (timescale, ratio), contact (hull)"),
    ("will not climb or push", "drive (force, losses), mass (com)"),
    ("wheels spin", "drive (force), contact (friction), wheels (axle)"),
    ("looks sunk or floats", "wheels (drawn), render"),
    ("tips or rocks", "mass (com), wheels (plane, axle)"),
    ("turns badly", "steer, drive (ratios)"),
];

/// A machine read and examined.
pub struct Exam {
    pub model: Model,
    pub gear: Gear,
    pub prov: Option<Provenance>,
    pub findings: Vec<Finding>,
    /// The driven checks and the sheets' figures, from earth-sim.
    pub driven: Vec<Finding>,
    pub sheets: Option<sheets::Sheets>,
}

impl Exam {
    /// # Errors
    /// The MJCF cannot be read.
    pub fn of(path: &Path, driven: Option<&Path>) -> Result<Self> {
        let model = Model::load(path)?;
        let gear = Gear::of(&model);
        let prov = Provenance::beside(path);
        let ctx = Ctx { model: &model, gear: &gear, prov: prov.as_ref() };
        let mut findings: Vec<Finding> = CHECKS.iter().flat_map(|c| (c.run)(&ctx)).collect();
        findings.sort_by_key(|f| f.level);
        let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        let mut found = driven.map(|d| report::read_driven(&d.join(&stem).join("driven.json"))).unwrap_or_default();
        let sheets = driven.and_then(|d| sheets::Sheets::read(&d.join(&stem)));
        let published: Vec<(String, f64)> = model
            .numerics
            .iter()
            .filter_map(|(k, v)| Some((k.strip_prefix("published.")?.to_owned(), *v.first()?)))
            .collect();
        if let Some(s) = &sheets {
            let machine = prov.as_ref().map_or_else(|| stem.clone(), |p| p.machine.clone());
            found.extend(sheets::findings(s, &published, &machine));
        }
        Ok(Self { model, gear, prov, findings, driven: found, sheets })
    }

    /// Its file's stem: what earth-sim and the reports call it.
    #[must_use]
    pub fn stem(&self) -> String {
        self.model.path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default()
    }

    fn topic(&self, prefixes: &[&str], all: bool) -> Vec<&Finding> {
        self.findings
            .iter()
            .chain(&self.driven)
            .filter(|f| prefixes.iter().any(|p| f.check.starts_with(p)))
            .filter(|f| all || f.level != Level::Ok)
            .collect()
    }
}

/// The static doctor's verdict written into the build's provenance
/// (`provenance/<stem>.json`: `doctor.green`, `doctor.fails`, beside
/// `build.commit`), for earth-sim to gate its picker by. Whether it is green.
///
/// # Errors
/// The provenance cannot be written.
pub fn verdict(exam: &Exam, out: &Path) -> Result<bool> {
    let fails: Vec<String> = exam
        .findings
        .iter()
        .filter(|f| f.level == Level::Fail)
        .map(|f| format!("{} {}: {} (want {}): {}", f.check, f.part, f.measured, f.expected, f.fix))
        .collect();
    let green = fails.is_empty();
    if let Some(mut p) = exam.prov.clone() {
        p.doctor = Some(provenance::Verdict { green, fails });
        p.write(out, &exam.stem())?;
    }
    Ok(green)
}

/// Where `target` names an MJCF: a file, a built machine's name, or a mod
/// (built first, into a scratch folder, from a scaffolded spec).
fn resolve(target: &str, assets: &Path, root: &Path, bundle_data: &[PathBuf]) -> Result<PathBuf> {
    let p = PathBuf::from(target);
    if p.extension().is_some_and(|e| e == "xml") && p.exists() {
        return Ok(p);
    }
    if p.exists() && (p.is_dir() || p.extension().is_some_and(|e| e == "zip" || e == "rar")) {
        let scratch = std::env::temp_dir().join(format!("machine-doctor-{}", std::process::id()));
        let made = crate::scaffold::new(&p, &scratch, bundle_data, root)?;
        return Ok(made.mjcf);
    }
    for name in [format!("{target}.xml"), target.to_owned()] {
        let at = assets.join(&name);
        if at.exists() {
            return Ok(at);
        }
    }
    // A spec's name whose file is named otherwise.
    if let Ok(spec) = crate::Machine::load(&root.join(format!("{target}.toml"))) {
        let at = assets.join(format!("{}.xml", spec.name));
        if at.exists() {
            return Ok(at);
        }
    }
    bail!("no machine `{target}`: give an MJCF file, a built machine's name under {} (--assets), or a mod's zip or folder", assets.display())
}

/// The command line: `machines doctor ...`.
///
/// # Errors
/// Bad arguments, or a file that cannot be read.
pub fn cli(args: &[String], root: &Path) -> Result<bool> {
    let mut words = Vec::new();
    let (mut assets, mut out, mut driven, mut json, mut all, mut data) = (None, None, None, false, false, Vec::new());
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--assets" => assets = Some(PathBuf::from(it.next().context("--assets DIR")?)),
            "--out" => out = Some(PathBuf::from(it.next().context("--out DIR")?)),
            "--driven" => driven = Some(PathBuf::from(it.next().context("--driven DIR")?)),
            "--data" => data.push(PathBuf::from(it.next().context("--data DIR")?)),
            "--json" => json = true,
            "--all" => all = true,
            other => words.push(other.to_owned()),
        }
    }
    let assets = assets.or_else(|| std::env::var_os("EARTH_SIM_ASSETS").map(PathBuf::from)).unwrap_or_else(|| PathBuf::from("assets"));
    let out = out.unwrap_or_else(|| PathBuf::from("out/doctor"));
    let topics: Vec<&str> = TOPICS.iter().map(|t| t.0).chain(["all", "explain", "fix"]).collect();
    let (sub, targets) = match words.first() {
        Some(w) if topics.contains(&w.as_str()) => (w.clone(), words[1..].to_vec()),
        _ => ("all".to_owned(), words.clone()),
    };
    if sub == "explain" {
        let id = targets.first().context("explain <check id>")?;
        let c = checks::explain(id).with_context(|| format!("no check `{id}`"))?;
        println!("{}\n  {}\n  past fault: {}", c.id, c.explain, c.past);
        return Ok(true);
    }
    let targets = if targets.is_empty() {
        // Every machine built in the folder.
        let mut v: Vec<String> = std::fs::read_dir(&assets)
            .with_context(|| format!("read {}", assets.display()))?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|e| e == "xml") && Provenance::beside(p).is_some())
            .map(|p| p.display().to_string())
            .collect();
        v.sort();
        v
    } else {
        targets
    };
    let mut green = true;
    for target in &targets {
        let path = resolve(target, &assets, root, &data)?;
        let exam = Exam::of(&path, driven.as_deref())?;
        green &= !exam.findings.iter().chain(&exam.driven).any(|f| f.level == Level::Fail);
        match sub.as_str() {
            "tree" => {
                if json {
                    println!("{}", serde_json::to_string(&report::tree_json(&exam))?);
                } else {
                    print!("{}", gear::tree(&exam.model, &exam.gear));
                }
            }
            "all" => {
                let dir = out.join(exam.stem());
                report::write(&exam, &dir)?;
                if json {
                    println!("{}", serde_json::to_string(&report::json(&exam))?);
                } else {
                    print!("{}", report::summary(&exam, &dir));
                }
            }
            "fix" => print!("{}", report::fixes(&exam)),
            topic => {
                let prefixes = TOPICS.iter().find(|t| t.0 == topic).map(|t| t.1).unwrap_or_default();
                // A sheet's figures are read whole: what matches as well.
                let found = exam.topic(prefixes, all || topic == "range");
                if topic == "render"
                    && let Some(s) = &exam.sheets
                {
                    for (file, title, caption) in &s.images {
                        println!("{:<44} {title}: {caption}", s.dir.join(file).display());
                    }
                }
                if topic == "range" && exam.sheets.is_none() {
                    println!("{}: no sheets; run earth-sim's `cargo xtask machines --out DIR`, then give --driven DIR", exam.stem());
                }
                if json {
                    println!("{}", serde_json::to_string(&found)?);
                } else {
                    print!("{}", report::table(&exam.stem(), &found));
                }
            }
        }
    }
    Ok(green)
}

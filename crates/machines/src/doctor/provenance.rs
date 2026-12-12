//! Where a built machine's numbers came from: what its mod states, what its
//! spec adds (each line marked as a published figure, a figure no mod states,
//! a correction of the mod, or a line working round a misread), and which
//! rules fired on what. Written beside the MJCF by the build
//! (`provenance/<file stem>.json`), read by the doctor.

use std::path::Path;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};

/// One rule's decision: what it set, on what, from what.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Note {
    pub rule: String,
    pub part: String,
    pub set: String,
    pub from: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct WheelFact {
    pub repr: String,
    pub drive: Option<String>,
    pub radius: Option<f64>,
    pub width: Option<f64>,
    pub mass_kg: Option<f64>,
    pub rest_load_t: Option<f64>,
    pub susp_travel: Option<f64>,
    pub spring: Option<f64>,
    pub damper: Option<f64>,
    pub friction_scale: Option<f64>,
    pub tire_type: Option<String>,
    pub steers: bool,
    pub crawler: Option<usize>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ModFacts {
    pub vehicle: String,
    pub name: String,
    pub wheels: Vec<WheelFact>,
    pub crawlers: Vec<String>,
    pub motor: Option<String>,
    pub hp: Option<f64>,
    pub max_forward_kmh: Option<f64>,
    pub max_backward_kmh: Option<f64>,
    pub gears_kmh: Vec<f64>,
    pub gear_ratios: Vec<f64>,
    pub articulation: Option<String>,
    /// Component joints that give: `node rot ±deg`.
    pub joints: Vec<String>,
    pub components_kg: Vec<f64>,
    pub differentials: usize,
    pub attachers: Vec<String>,
    /// What was looked for and not found.
    pub missing: Vec<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SpecLine {
    pub key: String,
    pub value: String,
    pub kind: String,
    pub note: String,
    /// Its line in the spec is marked `TODO`: a scaffold's estimate, not
    /// yet the maker's figure.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub todo: bool,
}

/// What a rule sized a value no one states for: the quantity, the want, and
/// where it came from. The doctor recomputes each from the built MJCF
/// (`sized.<kind>`): a rule that sizes by physics says what for, and the
/// doctor checks it got there.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Requirement {
    /// What it is, and so how the doctor recomputes it: `edge` (a lift's
    /// rams at relief, the force at the blade's edge over the machine's
    /// weight), `torque` (a function's rams at relief, the torque about its
    /// hinge over the weight, m), `creep` (a track servo's creep down a
    /// `given`-degree slope, m/s, at most), `pull` (the drive's most pull
    /// at the ground past `given` N m of drag a sprocket, N), `pivot` (each
    /// belt's speed counter-rotating, m/s), `hull_com` (the hull's centre of
    /// mass over the ground line, m, at most).
    pub kind: String,
    pub rule: String,
    /// The ram (`ram.<name>`), actuator or body it is on.
    pub part: String,
    /// The function it serves (`lift`, `angle`, `tilt`), where one.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub function: String,
    pub want: f64,
    #[serde(default)]
    pub given: f64,
    pub unit: String,
    /// Why that want, in a line.
    pub why: String,
    /// What to change where, when the built machine misses it.
    pub fix: String,
}

/// The build that wrote it: machine-3d-models' commit and whether its tree
/// had changes the commit does not hold.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Build {
    pub commit: String,
    pub dirty: bool,
}

/// The static doctor's verdict on the machine as built: `green` when no
/// check failed, each failure one line. earth-sim's picker and acceptance
/// read `doctor.green` and `build.commit`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Verdict {
    pub green: bool,
    pub fails: Vec<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Provenance {
    pub machine: String,
    pub class: String,
    pub source: String,
    #[serde(rename = "mod")]
    pub facts: ModFacts,
    pub spec: Vec<SpecLine>,
    pub rules: Vec<Note>,
    #[serde(default)]
    pub requirements: Vec<Requirement>,
    /// What the build left undone in the cab ([`crate::cab`]).
    #[serde(default)]
    pub gaps: Vec<super::Finding>,
    #[serde(default)]
    pub build: Build,
    /// Written after the doctor has examined the build.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub doctor: Option<Verdict>,
}

impl Provenance {
    /// The file beside an MJCF, if the build wrote one.
    #[must_use]
    pub fn beside(mjcf: &Path) -> Option<Self> {
        let stem = mjcf.file_stem()?.to_string_lossy();
        let path = mjcf.parent()?.join("provenance").join(format!("{stem}.json"));
        serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()
    }

    /// # Errors
    /// The file cannot be written.
    pub fn write(&self, out: &Path, stem: &str) -> Result<()> {
        let dir = out.join("provenance");
        std::fs::create_dir_all(&dir).with_context(|| format!("create {}", dir.display()))?;
        let path = dir.join(format!("{stem}.json"));
        let _ = std::fs::remove_file(&path);
        std::fs::write(&path, serde_json::to_string_pretty(self)? + "\n").with_context(|| format!("write {}", path.display()))
    }

    /// The width the mod's crawler wheels state, if it has tracks.
    #[must_use]
    pub fn mod_crawler_width(&self) -> Option<f64> {
        self.facts.wheels.iter().filter(|w| w.crawler.is_some() || w.tire_type.as_deref() == Some("crawler")).find_map(|w| w.width)
    }

    #[must_use]
    pub const fn mod_hp(&self) -> Option<f64> {
        self.facts.hp
    }

    /// The spec line `key` (`published.mass`), if stated.
    #[must_use]
    pub fn line(&self, key: &str) -> Option<&SpecLine> {
        self.spec.iter().find(|l| l.key == key)
    }

    /// The rules' notes on `part`.
    pub fn notes_on<'a>(&'a self, part: &'a str) -> impl Iterator<Item = &'a Note> {
        self.rules.iter().filter(move |n| n.part == part || part.starts_with(&format!("{}_", n.part)))
    }
}

/// What the mod states, off the loaded vehicle.
#[must_use]
pub fn facts(loaded: &i3d_to_mjcf::Loaded) -> ModFacts {
    let v = &loaded.vehicle;
    let mut f = ModFacts {
        vehicle: v.path.display().to_string(),
        name: v.name.clone(),
        wheels: v
            .wheels
            .iter()
            .map(|w| WheelFact {
                repr: w.repr.clone(),
                drive: w.drive.clone(),
                radius: w.radius,
                width: w.width,
                mass_kg: w.mass,
                rest_load_t: w.physics.rest_load,
                susp_travel: w.physics.susp_travel,
                spring: w.physics.spring,
                damper: w.physics.damper,
                friction_scale: w.physics.friction_scale,
                tire_type: w.physics.tire_type.clone(),
                steers: w.steer_rate != 0.0,
                crawler: w.physics.crawler,
            })
            .collect(),
        crawlers: v.crawlers.iter().map(|c| format!("{} {} wheels [{}]", c.link, if c.left { "left" } else { "right" }, c.wheel_nodes.join(" "))).collect(),
        motor: v.motor.as_ref().and_then(|m| m.name.clone()),
        hp: v.motor.as_ref().and_then(|m| m.hp),
        max_forward_kmh: v.motor.as_ref().and_then(|m| m.max_forward),
        max_backward_kmh: v.motor.as_ref().and_then(|m| m.max_backward),
        gears_kmh: v.motor.as_ref().map(|m| m.forward.clone()).unwrap_or_default(),
        gear_ratios: v.motor.as_ref().map(|m| m.forward_ratios.clone()).unwrap_or_default(),
        articulation: v.articulation.map(|a| format!("component joint {} ±{:.0}°", a.joint + 1, a.range[1].to_degrees())),
        joints: v
            .joints
            .iter()
            .filter(|j| j.rot_limit.max_element() > 1e-4)
            .map(|j| format!("{} rot {:.1} {:.1} {:.1}°", j.node, j.rot_limit.x.to_degrees(), j.rot_limit.y.to_degrees(), j.rot_limit.z.to_degrees()))
            .collect(),
        components_kg: v.components.iter().map(|c| c.mass).collect(),
        differentials: v.differentials.len(),
        attachers: v.attachers.iter().map(|a| format!("{} {}", a.joint_type, a.node)).collect(),
        missing: Vec::new(),
    };
    if f.wheels.iter().all(|w| w.radius.is_none()) {
        f.missing.push("no wheel states a radius (`<physics radius>`, a tyre file or `dimensions`)".into());
    }
    if f.hp.is_none() && v.motorized {
        f.missing.push("no `motorConfiguration hp`".into());
    }
    if f.gears_kmh.is_empty() && f.gear_ratios.is_empty() && v.motorized {
        f.missing.push("no gears (`forwardGear`)".into());
    }
    f
}

/// How each kind of spec line is read: the kind and why, by key.
const KINDS: &[(&str, &str, &str)] = &[
    ("published.", "published", "the maker's figure"),
    ("transmission.", "not in the mod", "the maker's gears; FS's are game tuning"),
    ("tyre_radius", "works round a misread", "a wheel radius the importer should read off the mod"),
    ("track.radius", "works round a misread", "the mod's crawler wheels state `<physics radius>`"),
    ("track.shoe_width", "works round a misread", "the mod's crawler wheels state `<physics width>`"),
    ("track.left", "works round a misread", "the mod's `<crawler wheelNodes>` names them"),
    ("track.right", "works round a misread", "the mod's `<crawler wheelNodes>` names them"),
    ("dozer.shoe_width", "works round a misread", "the mod's crawler wheels state `<physics width>`"),
    ("loader.tracks.shoe_width", "works round a misread", "the mod's crawler wheels state `<physics width>`"),
    ("dozer.frame_swing", "not in the mod", "a pivoting undercarriage: only with its published travel"),
    ("axle.", "not in the mod", "an axle's mass and travel where the mod hangs it on springs"),
    ("arm.", "corrects the mod", "a link's mass, or the mod's wrong end stops"),
    ("ram_pivot.", "corrects the mod", "the mod's ram swing"),
    ("ram_speed.", "corrects the mod", "a ram's speed over the mod's"),
    ("force_visible", "works round a misread", "nodes the mod names by a name the i3d does not carry"),
    ("origin_shift", "corrects the mod", "where the machine stands"),
    ("carrier_com_x", "corrects the mod", "the carrier's centre of mass over its mesh box's"),
    ("tyre.", "not in the mod", "a made tyre where the mod brings none"),
    ("paint.", "setup", "how it looks"),
    ("hidden", "setup", "nodes left undrawn"),
    ("body_color", "setup", "how it looks"),
    ("mast", "setup", "where a mast stands"),
    ("display", "setup", "where the cab display sits"),
    ("gnss", "setup", "antenna sites"),
    ("configs.", "setup", "which of the mod's configurations"),
];

/// Every leaf of a spec, marked.
#[must_use]
pub fn spec_lines(text: &str, facts: &ModFacts) -> Vec<SpecLine> {
    let Ok(value) = text.parse::<toml::Table>() else { return Vec::new() };
    let todo = todo_keys(text);
    let mut out = Vec::new();
    let mut walk: Vec<(String, toml::Value)> = value.into_iter().collect();
    while let Some((key, v)) = walk.pop() {
        match v {
            toml::Value::Table(t) => walk.extend(t.into_iter().map(|(k, v)| (format!("{key}.{k}"), v))),
            v => {
                let (mut kind, mut note) = KINDS
                    .iter()
                    .find(|(p, _, _)| key.starts_with(p) || key.ends_with(p.trim_end_matches('.')))
                    .map_or(("not in the mod", "a figure the class rule needs"), |(_, k, n)| (*k, *n));
                if matches!(key.as_str(), "class" | "model" | "source" | "art" | "label" | "base" | "detail" | "weld" | "keep_whole" | "carrier") {
                    (kind, note) = ("setup", "what to build from");
                }
                if key == "tyre_radius" && facts.wheels.iter().all(|w| w.radius.is_none()) {
                    (kind, note) = ("not in the mod", "the mod states no wheel radius (the drawn tyre's is measured where none is given)");
                }
                let mut s = v.to_string();
                if s.len() > 60 {
                    s = format!("{}…", &s[..s.char_indices().nth(57).map_or(s.len(), |(i, _)| i)]);
                }
                let todo = todo.contains(&key);
                out.push(SpecLine { key, value: s, kind: kind.into(), note: note.into(), todo });
            }
        }
    }
    out.sort_by(|a, b| a.key.cmp(&b.key));
    out
}

/// The keys (`table.key`) whose line in a spec's text is marked `TODO`.
fn todo_keys(text: &str) -> Vec<String> {
    let mut table = String::new();
    let mut out = Vec::new();
    for line in text.lines() {
        let t = line.trim();
        if t.starts_with('[') {
            table = t.trim_matches(|c| c == '[' || c == ']').trim().to_owned();
            continue;
        }
        let Some((key, rest)) = t.split_once('=') else { continue };
        if t.starts_with('#') || !rest.split_once('#').is_some_and(|(_, c)| c.contains("TODO")) {
            continue;
        }
        let key = key.trim();
        out.push(if table.is_empty() { key.to_owned() } else { format!("{table}.{key}") });
    }
    out
}

#[cfg(test)]
mod tests {
    #[test]
    fn todo_marks_a_line_by_its_comment_only() {
        let text = "mass = 1  # TODO kg\n# gauge = ?  # REQUIRED m\n[published]\nmass = 2  # TODO kg\npump = 3  # l/min\n[dozer]\nnote = \"TODO\"\n";
        assert_eq!(super::todo_keys(text), ["mass", "published.mass"]);
    }
}

/// machine-3d-models' commit at `dir`, and whether its tree is dirty.
#[must_use]
pub fn build_of(dir: &Path) -> Build {
    let git = |args: &[&str]| std::process::Command::new("git").arg("-C").arg(dir).args(args).output().ok().filter(|o| o.status.success()).map(|o| String::from_utf8_lossy(&o.stdout).trim().to_owned());
    Build {
        commit: git(&["rev-parse", "--short=12", "HEAD"]).unwrap_or_default(),
        dirty: git(&["status", "--porcelain", "--untracked-files=no", "--", "."]).is_some_and(|s| !s.is_empty()),
    }
}

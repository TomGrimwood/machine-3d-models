//! What the doctor prints and writes: a dozen-line summary, one topic's
//! table, and the whole report as Markdown, JSON and an outline drawing.

use std::fmt::Write as _;
use std::path::Path;

use anyhow::{Context, Result};
use serde_json::{Value, json};

use super::gear::{Role, axis_word};
use super::model::JointKind;
use super::{Exam, Finding, Level, TOPICS};

/// The order a driver feels faults in: what stands and rolls first.
const FEEL: &[&str] = &[
    "wheels.plane", "wheels.level", "wheels.drawn", "wheels.found", "tracks.frames", "axle.", "rest.", "drive.speed", "drive.force",
    "drive.once", "drive.power", "drive.brakes", "drive.losses", "drive.ratios", "tracks.", "steer.", "mass.com", "contact.", "wheels.",
    "mass.", "render.", "names.",
];

/// The spec keys each check's numbers come from, for its diagnosis.
const SPEC_KEYS: &[(&str, &[&str])] = &[
    ("tracks.frames", &["frame_swing", "frame_damping"]),
    ("tracks.shoes", &["shoe_width"]),
    ("wheels.", &["radius", "tyre", "half_width"]),
    ("axle.", &["axle"]),
    ("drive.speed", &["top_speed", "transmission.forward"]),
    ("drive.power", &["published.power"]),
    ("drive.force", &["rimpull"]),
    ("drive.losses", &["track_drag", "track_damping"]),
    ("mass.", &["mass"]),
];

fn feel(f: &Finding) -> usize {
    FEEL.iter().position(|p| f.check.starts_with(p)).unwrap_or(FEEL.len())
}

/// Failures, then warnings, each in the order a driver feels them.
fn worst(exam: &Exam) -> Vec<&Finding> {
    let mut v: Vec<&Finding> = exam.findings.iter().chain(&exam.driven).filter(|f| f.level != Level::Ok).collect();
    v.sort_by_key(|f| (f.level, feel(f)));
    v
}

fn topic_of(check: &str) -> &'static str {
    TOPICS.iter().find(|t| t.1.iter().any(|p| check.starts_with(p))).map_or("all", |t| t.0)
}

/// One topic's findings as an aligned table.
#[must_use]
pub fn table(stem: &str, found: &[&Finding]) -> String {
    let mut out = String::new();
    if found.is_empty() {
        let _ = writeln!(out, "{stem}: nothing wrong (--all lists what passed)");
        return out;
    }
    let _ = writeln!(out, "{stem}\n{:<4} {:<17} {:<28} {:<34} {:<26} fix", "", "check", "part", "measured", "expected");
    for f in found {
        let level = match f.level {
            Level::Fail => "FAIL",
            Level::Warn => "warn",
            Level::Ok => "ok",
        };
        let _ = writeln!(out, "{level:<4} {:<17} {:<28} {:<34} {:<26} {}", f.check, f.part, f.measured, f.expected, f.fix);
    }
    out
}

/// A dozen lines: green, or the worst things wrong and where to look.
#[must_use]
pub fn summary(exam: &Exam, dir: &Path) -> String {
    let w = worst(exam);
    let fails: Vec<&&Finding> = w.iter().filter(|f| f.level == Level::Fail).collect();
    let warns = w.len() - fails.len();
    let mut out = String::new();
    let kind = if exam.gear.tracked { "tracked" } else { "tyred" };
    let (mass, _) = exam.model.mass_of(&exam.model.machine());
    // One line a thing to do: the failures of one check are one job, its
    // parts named together, said once with the first one's figure and fix.
    let mut jobs: Vec<(&str, Vec<&Finding>)> = Vec::new();
    for f in &fails {
        match jobs.iter_mut().find(|(check, _)| *check == f.check) {
            Some((_, of)) => of.push(f),
            None => jobs.push((&f.check, vec![f])),
        }
    }
    let verdict = if fails.is_empty() {
        "GREEN".to_owned()
    } else {
        format!("RED, {} to do", jobs.len())
    };
    let _ = writeln!(out, "{} ({kind}, {} ground shapes, {mass:.0} kg): {verdict}, {warns} warn", exam.stem(), exam.gear.wheels.len());
    for (n, (check, of)) in jobs.iter().enumerate() {
        let first = of[0];
        if of.len() == 1 {
            let _ = writeln!(out, "  {}. {check} {}: {} (want {}). {}", n + 1, first.part, first.measured, first.expected, first.fix);
        } else {
            let parts: Vec<&str> = of.iter().map(|f| f.part.as_str()).collect();
            let _ = writeln!(out, "  {}. {check}, {} of them: {}. {}", n + 1, of.len(), parts.join(", "), first.fix);
        }
    }
    if fails.is_empty() {
        for f in w.iter().take(3) {
            let _ = writeln!(out, "  warn {:<16} {:<24} {} (want {})  -> doctor {}", f.check, f.part, f.measured, f.expected, topic_of(&f.check));
        }
    }
    let _ = writeln!(out, "  report: {}", dir.join("report.md").display());
    out
}

/// The tree as JSON: one object a body.
#[must_use]
pub fn tree_json(exam: &Exam) -> Value {
    let m = &exam.model;
    let bodies: Vec<Value> = m
        .bodies
        .iter()
        .enumerate()
        .filter(|(_, b)| !b.mocap)
        .map(|(i, b)| {
            let joints: Vec<Value> = m.joints_of(i).map(|j| json!({"name": j.name, "type": format!("{:?}", j.kind).to_lowercase(), "axis": axis_word(j.axis), "range": j.range})).collect();
            json!({"body": b.name, "parent": b.parent.map(|p| m.bodies[p].name.clone()), "joints": joints, "kg": (b.mass * 10.0).round() / 10.0, "role": exam.gear.roles[i].word()})
        })
        .collect();
    json!({"machine": exam.stem(), "bodies": bodies, "mocaps": m.bodies.iter().filter(|b| b.mocap).count()})
}

/// The whole examination as JSON.
#[must_use]
pub fn json(exam: &Exam) -> Value {
    let wheels: Vec<Value> = exam
        .gear
        .wheels
        .iter()
        .map(|w| {
            json!({"body": exam.model.bodies[w.body].name, "geom": exam.model.geoms[w.geom].name, "radius": w.radius, "width": w.width,
                   "centre": [w.centre.x, w.centre.y, w.centre.z], "low": w.low, "side": if w.side > 0.0 { "left" } else { "right" }})
        })
        .collect();
    json!({
        "machine": exam.stem(),
        "tracked": exam.gear.tracked,
        "ground": exam.gear.ground,
        "wheels": wheels,
        "findings": exam.findings,
        "driven": exam.driven,
        "provenance": exam.prov,
    })
}

/// The edits it would make to a spec for the mechanical fixes: listed, not
/// made.
#[must_use]
pub fn fixes(exam: &Exam) -> String {
    let mut out = String::new();
    let spec = exam.prov.as_ref().map_or_else(|| "its spec".to_owned(), |p| format!("machines/{}.toml", p.machine));
    for f in worst(exam) {
        match f.check.as_str() {
            "tracks.frames" => {
                let _ = writeln!(out, "{spec}: delete `frame_swing` and `frame_damping` under [dozer] (rigid frames)");
            }
            "mass.total" if f.level == Level::Warn => {
                let _ = writeln!(out, "{spec}: add `mass = <kg>` under [published] (the spec sheet's operating weight)");
            }
            "drive.speed" if f.level == Level::Warn => {
                let _ = writeln!(out, "{spec}: add `top_speed = <km/h>` under [published]");
            }
            "tracks.shoes" => {
                let _ = writeln!(out, "{spec}: delete `shoe_width` (the mod's crawler wheels' width is read) unless it is the maker's figure");
            }
            "wheels.drawn" if exam.prov.as_ref().is_some_and(|p| p.spec.iter().any(|s| s.key == "tyre_radius")) => {
                // The measured drawn radius is the expected figure's number.
                let drawn = f.expected.split_whitespace().find_map(|w| w.parse::<f64>().ok());
                if let Some(r) = drawn {
                    let _ = writeln!(out, "{spec}: `tyre_radius = {r:.3}` (the drawn tyre's), or delete it where the mod states a radius");
                }
            }
            "drive.power" => {
                let hp = exam.prov.as_ref().and_then(|p| p.facts.hp);
                if let Some(hp) = hp {
                    let _ = writeln!(out, "{spec}: `power = {:.0}` under [published] (three quarters of the mod's {hp:.0} hp at the tyres), unless the maker's engine figure is known: then three quarters of that", 0.75 * hp * 0.7457);
                }
            }
            "drive.losses" => {
                let _ = writeln!(out, "{spec}: lower `track_damping` to a sixth of `track_drag` over the top speed's sprocket rate (the loader and excavator rules' share)");
            }
            "names.stale" => {
                let _ = writeln!(out, "rebuild with machine-3d-models past `Drop the anchor weld the rig turned off`: the weld is gone at its source");
            }
            c if c.starts_with("figure.") && exam.prov.as_ref().is_some_and(|p| p.spec.iter().any(|s| s.key == format!("published.{}", &c[7..]))) => {
                let _ = writeln!(out, "{spec}: check `published.{}` against the spec sheet; if it stands, the build is off: {}", &c[7..], f.fix);
            }
            _ => {}
        }
    }
    if out.is_empty() {
        out.push_str("nothing mechanical to fix\n");
    }
    out
}

/// A driven check file from earth-sim's doctor, if there is one.
#[must_use]
pub fn read_driven(path: &Path) -> Vec<Finding> {
    let Ok(text) = std::fs::read_to_string(path) else { return Vec::new() };
    let Ok(v) = serde_json::from_str::<Value>(&text) else { return Vec::new() };
    let checks = v.get("checks").and_then(Value::as_array).cloned().unwrap_or_default();
    checks
        .iter()
        .map(|c| {
            let s = |k: &str| c.get(k).map_or_else(String::new, |v| v.as_str().map_or_else(|| v.to_string(), str::to_owned));
            let unit = s("unit");
            Finding {
                check: s("id"),
                part: s("part"),
                measured: format!("{} {unit}", s("measured")).trim().to_owned(),
                expected: s("limit"),
                level: if c.get("pass").and_then(Value::as_bool).unwrap_or(false) { Level::Ok } else { Level::Fail },
                fix: s("fix"),
            }
        })
        .collect()
}

fn md_table(out: &mut String, head: &[&str], rows: impl IntoIterator<Item = Vec<String>>) {
    let _ = writeln!(out, "| {} |", head.join(" | "));
    let _ = writeln!(out, "|{}|", head.iter().map(|_| "---").collect::<Vec<_>>().join("|"));
    for r in rows {
        let _ = writeln!(out, "| {} |", r.iter().map(|c| c.replace('|', "/")).collect::<Vec<_>>().join(" | "));
    }
    out.push('\n');
}

fn opt(v: Option<f64>, digits: usize) -> String {
    v.map_or_else(|| "-".into(), |v| format!("{v:.digits$}"))
}

/// The report as Markdown: the steps from mod to checks, and the diagnosis.
#[must_use]
pub fn markdown(exam: &Exam, dir: &Path) -> String {
    let m = &exam.model;
    let mut out = String::new();
    let w = worst(exam);
    let fails = w.iter().filter(|f| f.level == Level::Fail).count();
    let _ = writeln!(out, "# {}: {}\n", exam.stem(), if fails == 0 { "green" } else { "red" });
    let _ = writeln!(out, "`{}`. {} ground shapes ({}), {} bodies, {} joints, {} actuators.\n", m.path.display(), exam.gear.wheels.len(), if exam.gear.tracked { "tracked" } else { "tyred" }, m.bodies.len(), m.joints.len(), m.actuators.len());

    let _ = writeln!(out, "## Diagnosis\n");
    if w.is_empty() {
        out.push_str("Nothing wrong.\n\n");
    }
    for f in &w {
        let level = if f.level == Level::Fail { "**FAIL**" } else { "warn" };
        let _ = writeln!(out, "- {level} `{}` {}: {} (expected {}). {}", f.check, f.part, f.measured, f.expected, f.fix);
        if let Some(p) = &exam.prov {
            for n in p.notes_on(&f.part).take(3) {
                let _ = writeln!(out, "  - from the `{}` rule: {} ({})", n.rule, n.set, n.from);
            }
            let keys = SPEC_KEYS.iter().find(|(c, _)| f.check.starts_with(c)).map_or(&[][..], |(_, k)| *k);
            for s in p.spec.iter().filter(|s| keys.iter().any(|k| s.key.contains(k))) {
                let _ = writeln!(out, "  - spec line `{} = {}`: {} ({})", s.key, s.value, s.kind, s.note);
            }
            if f.check.starts_with("drive.power") {
                let _ = writeln!(out, "  - the mod's engine: `motorConfiguration hp=\"{}\"`", opt(p.facts.hp, 0));
            }
        }
    }
    out.push('\n');

    let _ = writeln!(out, "## 1. What the mod states\n");
    match &exam.prov {
        None => out.push_str("No provenance: a bare MJCF. The checks below run on the model alone.\n\n"),
        Some(p) => {
            let f = &p.facts;
            let _ = writeln!(out, "`{}` ({}), class `{}`.\n", f.vehicle, f.name, p.class);
            md_table(&mut out, &["wheel (repr)", "drive node", "r m", "w m", "kg", "rest t", "travel m", "spring", "damper", "grip ×", "type"], f.wheels.iter().map(|w| {
                vec![w.repr.clone(), w.drive.clone().unwrap_or_default(), opt(w.radius, 3), opt(w.width, 3), opt(w.mass_kg, 0), opt(w.rest_load_t, 2), opt(w.susp_travel, 2), opt(w.spring, 0), opt(w.damper, 0), opt(w.friction_scale, 1), w.tire_type.clone().unwrap_or_default()]
            }));
            let gears = if f.gears_kmh.is_empty() { format!("ratios {:?}", f.gear_ratios) } else { format!("{:?} km/h", f.gears_kmh) };
            let _ = writeln!(out, "- motor: {} {} hp, top {} / {} km/h, gears {gears}", f.motor.clone().unwrap_or_default(), opt(f.hp, 0), opt(f.max_forward_kmh, 0), opt(f.max_backward_kmh, 0));
            let _ = writeln!(out, "- crawlers: {}", if f.crawlers.is_empty() { "none".into() } else { f.crawlers.join("; ") });
            let _ = writeln!(out, "- articulation: {}", f.articulation.clone().unwrap_or_else(|| "none".into()));
            let _ = writeln!(out, "- component joints that give: {}", if f.joints.is_empty() { "none".into() } else { f.joints.join("; ") });
            let _ = writeln!(out, "- components: {} kg; differentials: {}", f.components_kg.iter().map(|k| format!("{k:.0}")).collect::<Vec<_>>().join(" + "), f.differentials);
            let _ = writeln!(out, "- attachers: {}", f.attachers.join("; "));
            for miss in &f.missing {
                let _ = writeln!(out, "- not found: {miss}");
            }
            out.push('\n');
            let _ = writeln!(out, "## 2. What the spec adds\n\n`machines/{}.toml`, running-gear and drive lines (paint, masts and the like left out):\n", p.machine);
            md_table(&mut out, &["line", "value", "kind", "why"], p.spec.iter().filter(|s| s.kind != "setup").map(|s| vec![format!("`{}`", s.key), s.value.clone(), s.kind.clone(), s.note.clone()]));
            let _ = writeln!(out, "## 3. Rules that fired\n");
            md_table(&mut out, &["rule", "part", "set", "from"], p.rules.iter().map(|n| vec![n.rule.clone(), n.part.clone(), n.set.clone(), n.from.clone()]));
        }
    }

    let _ = writeln!(out, "## 4. What was built\n\nRunning gear, told apart by rule (a round shape spinning on a hinge that reaches the ground). Ground line z = {:.3} m.\n", exam.gear.ground);
    md_table(&mut out, &["body", "shape", "r m", "w m", "centre x y z", "low m", "side", "spins on"], exam.gear.wheels.iter().map(|w| {
        let g = &m.geoms[w.geom];
        vec![
            m.bodies[w.body].name.clone(),
            g.name.clone().unwrap_or_default(),
            format!("{:.3}", w.radius),
            format!("{:.3}", w.width),
            format!("{:.2} {:+.2} {:.2}", w.centre.x, w.centre.y, w.centre.z),
            format!("{:+.3}", w.low - exam.gear.ground),
            if w.side > 0.0 { "left".into() } else { "right".into() },
            w.spin.map_or_else(|| "-".into(), |j| m.joints[j].name.clone()),
        ]
    }));
    let _ = writeln!(out, "Joints that move the running gear:\n");
    md_table(&mut out, &["body", "role", "joint", "type axis", "range", "damping", "armature", "friction"], m.joints.iter().filter(|j| matches!(exam.gear.roles[j.body], Role::Steer | Role::Axle | Role::Articulation | Role::Suspension | Role::TrackFrame)).map(|j| {
        vec![
            m.bodies[j.body].name.clone(),
            exam.gear.roles[j.body].word().into(),
            j.name.clone(),
            format!("{} {}", if j.kind == JointKind::Hinge { "hinge" } else { "slide" }, axis_word(j.axis)),
            j.range.map_or_else(|| "free".into(), |r| if j.kind == JointKind::Hinge { format!("{:.1}..{:.1}°", r[0].to_degrees(), r[1].to_degrees()) } else { format!("{:.3}..{:.3} m", r[0], r[1]) }),
            format!("{:.0}", j.damping),
            format!("{:.0}", j.armature),
            format!("{:.0}", j.frictionloss),
        ]
    }));
    let _ = writeln!(out, "Drive and brake actuators:\n");
    md_table(&mut out, &["actuator", "on", "ctrlrange", "forcerange"], m.actuators.iter().filter(|a| a.name.starts_with("brake.") || ["function.drive", "function.track_left", "function.track_right", "function.steer", "function.articulate"].contains(&a.name.as_str())).map(|a| {
        vec![a.name.clone(), a.joint.clone().or_else(|| a.tendon.clone()).unwrap_or_default(), a.ctrlrange.map_or_else(|| "-".into(), |r| format!("{:.4} {:.4}", r[0], r[1])), a.forcerange.map_or_else(|| "-".into(), |r| format!("{:.0} {:.0}", r[0], r[1]))]
    }));
    let _ = writeln!(out, "Figures for earth-sim (`<custom>`): {}\n", m.numerics.iter().map(|(k, v)| format!("`{k}` {}", v.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(" "))).collect::<Vec<_>>().join(", "));
    let _ = writeln!(out, "![outline](outline.svg)\n");
    let _ = writeln!(out, "Tree:\n\n```text\n{}```\n", super::gear::tree(m, &exam.gear));

    let _ = writeln!(out, "## 5. Checks\n");
    for (stage, list) in [("static", &exam.findings), ("driven (earth-sim, rigid ground)", &exam.driven)] {
        if list.is_empty() {
            let _ = writeln!(out, "{stage}: not run.\n");
            continue;
        }
        let _ = writeln!(out, "{stage}:\n");
        md_table(&mut out, &["", "check", "part", "measured", "expected"], list.iter().map(|f| {
            vec![match f.level { Level::Fail => "FAIL".into(), Level::Warn => "warn".into(), Level::Ok => "ok".into() }, format!("`{}`", f.check), f.part.clone(), f.measured.clone(), f.expected.clone()]
        }));
    }
    if let Some(s) = &exam.sheets {
        let _ = writeln!(out, "## 6. Sheets\n\nThe machine as built with {}, drawn and measured as a maker's sheet: each picture's caption says what to look for.\n", s.tool);
        for (file, title, caption) in &s.images {
            let path = if s.dir == dir { file.clone() } else { s.dir.join(file).display().to_string() };
            let _ = writeln!(out, "### {title}\n\n{caption}\n\n![{title}]({path})\n");
        }
    }
    out
}

/// A side view and a plan of the running gear as built: wheels or rollers,
/// their contacts, the centre of mass and the ground line.
#[must_use]
pub fn outline(exam: &Exam) -> String {
    let m = &exam.model;
    let (mass, com) = m.mass_of(&m.machine());
    let _ = mass;
    let xs: Vec<f64> = exam.gear.wheels.iter().flat_map(|w| [w.centre.x - w.radius, w.centre.x + w.radius]).chain([com.x]).collect();
    let (x0, x1) = (xs.iter().copied().fold(f64::INFINITY, f64::min) - 0.5, xs.iter().copied().fold(f64::NEG_INFINITY, f64::max) + 0.5);
    let scale = 600.0 / (x1 - x0).max(1.0);
    let px = |x: f64| (x - x0) * scale;
    let ground = exam.gear.ground;
    let top_h = exam.gear.wheels.iter().map(|w| w.centre.z + w.radius).fold(com.z, f64::max) + 0.3;
    let side_h = (top_h - ground + 0.3) * scale;
    let ys: Vec<f64> = exam.gear.wheels.iter().map(|w| w.centre.y.abs() + w.width).collect();
    let half = ys.iter().copied().fold(1.0, f64::max) + 0.3;
    let plan_h = 2.0 * half * scale;
    let h = side_h + plan_h + 40.0;
    let mut s = format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"620\" height=\"{h:.0}\" viewBox=\"-10 -10 620 {h:.0}\" font-family=\"monospace\" font-size=\"10\">\n");
    let sz = |z: f64| side_h - (z - ground + 0.15) * scale;
    let _ = writeln!(s, "<text x=\"0\" y=\"0\">{} side (x forward to the right)</text>", exam.stem());
    let _ = writeln!(s, "<line x1=\"0\" x2=\"600\" y1=\"{0:.1}\" y2=\"{0:.1}\" stroke=\"#888\"/>", sz(ground));
    for w in &exam.gear.wheels {
        let colour = if (w.low - ground).abs() < 0.015 { "#2a6" } else { "#d33" };
        let _ = writeln!(s, "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"{:.1}\" fill=\"none\" stroke=\"{colour}\" opacity=\"0.7\"/>", px(w.centre.x), sz(w.centre.z), w.radius * scale);
        let _ = writeln!(s, "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"2\" fill=\"{colour}\"/>", px(w.centre.x), sz(w.low));
    }
    let _ = writeln!(s, "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"5\" fill=\"#36c\"/><text x=\"{:.1}\" y=\"{:.1}\">CoM</text>", px(com.x), sz(com.z), px(com.x) + 7.0, sz(com.z));
    let py = |y: f64| side_h + 30.0 + (half - y) * scale;
    let _ = writeln!(s, "<text x=\"0\" y=\"{:.1}\">plan (left up)</text>", side_h + 20.0);
    for w in &exam.gear.wheels {
        let colour = if (w.low - ground).abs() < 0.015 { "#2a6" } else { "#d33" };
        let _ = writeln!(s, "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"none\" stroke=\"{colour}\"/>", px(w.centre.x - w.radius), py(w.centre.y + w.width / 2.0), 2.0 * w.radius * scale, w.width * scale);
    }
    let _ = writeln!(s, "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"5\" fill=\"#36c\"/>", px(com.x), py(com.y));
    s.push_str("</svg>\n");
    s
}

/// `report.md`, `report.json` and `outline.svg` under `dir`.
///
/// # Errors
/// A file cannot be written.
pub fn write(exam: &Exam, dir: &Path) -> Result<()> {
    std::fs::create_dir_all(dir).with_context(|| format!("create {}", dir.display()))?;
    std::fs::write(dir.join("report.md"), markdown(exam, dir))?;
    std::fs::write(dir.join("report.json"), serde_json::to_string_pretty(&json(exam))? + "\n")?;
    std::fs::write(dir.join("outline.svg"), outline(exam))?;
    Ok(())
}

//! earth-sim's sheets (`cargo xtask machines`: `<dir>/<stem>/sheets.json`):
//! the figures a maker's spec sheet states, measured on the machine as
//! built with its tool fitted, set against the spec's `[published]`; the
//! pictures listed for the report.

use std::path::{Path, PathBuf};

use serde_json::Value;

use super::{Finding, Level};

/// The sheets of one machine, read.
#[derive(Clone, Debug, Default)]
pub struct Sheets {
    pub dir: PathBuf,
    pub tool: String,
    /// id, label, built, unit.
    pub figures: Vec<(String, String, f64, String)>,
    /// file (PNG where made), title, caption.
    pub images: Vec<(String, String, String)>,
    pub data: Value,
}

impl Sheets {
    #[must_use]
    pub fn read(dir: &Path) -> Option<Self> {
        let v: Value = serde_json::from_str(&std::fs::read_to_string(dir.join("sheets.json")).ok()?).ok()?;
        let s = |x: &Value, k: &str| x.get(k).and_then(Value::as_str).unwrap_or("").to_owned();
        Some(Self {
            dir: dir.to_path_buf(),
            tool: s(&v, "tool"),
            figures: v["figures"]
                .as_array()?
                .iter()
                .filter_map(|f| Some((s(f, "id"), s(f, "label"), f.get("value")?.as_f64()?, s(f, "unit"))))
                .collect(),
            images: v["images"]
                .as_array()?
                .iter()
                .map(|i| (i.get("png").and_then(Value::as_str).map_or_else(|| s(i, "file"), str::to_owned), s(i, "title"), s(i, "caption")))
                .collect(),
            data: v["data"].clone(),
        })
    }
}

/// How far a built figure may stray from the published one, by its unit:
/// past it, the figure fails.
#[must_use]
pub fn tolerance(unit: &str, published: f64) -> f64 {
    match unit {
        "m" => (0.04 * published.abs()).max(0.10),
        "deg" => 2.0,
        "kg" | "m3" | "kPa" => 0.10 * published.abs(),
        _ => 0.0,
    }
}

/// [`tolerance`] for figure `id`, widened where the measure itself is
/// looser than its unit's: a blade's width off its edge sites (each about
/// 5 cm in from its end, so 0.1 m more), a track's length on the ground
/// (makers measure a low drive idler to sprocket, an elevated sprocket
/// idler to idler: 8%).
#[must_use]
pub fn tolerance_of(id: &str, unit: &str, published: f64) -> f64 {
    match id {
        "blade_width" => tolerance(unit, published) + 0.1,
        "track_on_ground" => tolerance(unit, published).max(0.08 * published.abs()),
        _ => tolerance(unit, published),
    }
}

/// Where a figure's number comes from, for its diagnosis.
pub fn cause(id: &str) -> &'static str {
    match id {
        "dig_depth" | "reach_ground" | "cut_height" | "dump_height" | "min_dump_height" | "depth_2440" | "wall_depth" => {
            "the arm's ranges (the mod's `<movingTool>` rotMin/rotMax, or the spec's [arm.<link>] range), its pins (the i3d's link lengths), or a bucket other than the maker's (compare bucket_tip_radius); the maker's boom and stick must be the mod's"
        }
        "bucket_tip_radius" | "bucket_capacity" => "the fitted tool is not the maker's bucket (tools.toml)",
        "hinge_pin_height" | "dump_clearance" | "dump_reach" | "loader_dig_depth" | "rollback_ground" | "rollback_top" | "dump_angle_top" => {
            "the lift and tilt rams' strokes (the loader rule's solve) or the arm's pins in the i3d"
        }
        "tipping_load" | "tipping_load_turn" | "rated_capacity" | "lift_capacity" => {
            "the machine's mass and its centre (the class rule's weighing, `[published] mass`) or the rams' forces (relief and bores)"
        }
        "blade_lift" | "blade_drop" | "blade_tilt" | "blade_angle" | "grader_lift" | "grader_cut" | "bank_angle" | "side_shift" | "shoulder_reach" | "blade_pitch_range" | "circle_rotation" => {
            "the blade's ram strokes or joint ranges (the class rule's limits from the spec's max_lift, max_drop, max_tilt, max_angle, or the mod's tools)"
        }
        "tip_angle" | "raised_height" | "rear_clearance" => "the body's tip range and pivot (the truck rule)",
        "gauge" | "wheelbase" | "track_on_ground" => "where the class rule places the wheels or tracks (the mod's wheel nodes, or the spec's track_y)",
        "turn_radius" | "clearance_radius" => "the steer or articulation lock (the mod's `articulatedAxis`, the steer rule's lock) or the wheelbase",
        _ => "the drawn meshes or the class rule's placement",
    }
}

/// One finding a figure, judged: past its tolerance it fails, naming the
/// rule its number comes from and the spec line it is judged by
/// (`machines/<machine>.toml [published] <id>`); one for each picture's
/// marked outlier.
#[must_use]
pub fn findings(sheets: &Sheets, published: &[(String, f64)], machine: &str) -> Vec<Finding> {
    let mut out = Vec::new();
    for (id, label, built, unit) in &sheets.figures {
        if id == "self_contacts" {
            out.push(Finding {
                check: "contact.self".into(),
                part: "machine".into(),
                measured: format!("{built:.0} contacts between its own shapes"),
                expected: "none, as built".into(),
                level: if *built > 0.0 { Level::Fail } else { Level::Ok },
                fix: "two of its own collision shapes touch as built: a hull box over a wheel, a tool through its arm (sheets.json data.self_contacts names them)".into(),
            });
            continue;
        }
        let Some((_, want)) = published.iter().find(|(k, _)| k == id) else { continue };
        let tol = tolerance_of(id, unit, *want);
        let off = built - want;
        let level = if off.abs() <= tol { Level::Ok } else { Level::Fail };
        let fmt = |v: f64| match unit.as_str() {
            "m" => format!("{:.0} mm", v * 1000.0),
            "deg" => format!("{v:.1}°"),
            "kg" => format!("{v:.0} kg"),
            u => format!("{v:.3} {u}"),
        };
        out.push(Finding {
            check: format!("figure.{id}"),
            part: label.clone(),
            measured: format!("{} ({}{})", fmt(*built), if off >= 0.0 { "+" } else { "" }, fmt(off)),
            expected: format!("published {} ±{}", fmt(*want), fmt(tol)),
            level,
            fix: if level == Level::Ok { String::new() } else { format!("off the maker's figure: {}; or the figure in machines/{machine}.toml [published] {id}", cause(id)) },
        });
    }
    if let Some(list) = sheets.data.get("render_findings").and_then(Value::as_array) {
        for f in list {
            let s = |k: &str| f.get(k).and_then(Value::as_str).unwrap_or("").to_owned();
            out.push(Finding {
                check: format!("render.{}", s("picture").trim_start_matches("render_")),
                part: s("part"),
                measured: s("what"),
                expected: "in line with its fellows".into(),
                level: Level::Warn,
                fix: format!("ringed in {}.png", s("picture")),
            });
        }
    }
    out
}

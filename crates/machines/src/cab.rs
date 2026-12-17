//! What a mod draws or adds in its cab that the build left standing still or
//! out: mirrors that show nothing, levers and pedals nothing moves, parts
//! only the mod's own script links in, paint copied in the game's linear
//! light. Each is looked for as the machine is built and kept with its
//! provenance; the doctor says it (`machines doctor cab <name>`).

use std::collections::{BTreeMap, HashSet};
use std::path::Path;

use anyhow::{Context, Result};
use i3d_to_mjcf::fittings::Fittings;
use i3d_to_mjcf::i3d::NodeId;

use crate::doctor::{Finding, Level};
use crate::forge::Forge;
use crate::paint::srgb;

/// What a lever's, a joystick's or a pedal's node is called.
const LEVERS: [&str; 4] = ["joystick", "pedal", "lever", "hebel"];
/// A colour this near another is that colour.
const SAME: f64 = 0.004;

/// What the build of `f` left undone in the cab, `fittings` its mirrors.
///
/// # Errors
/// The vehicle file cannot be read.
pub fn gaps(f: &Forge, fittings: &Fittings) -> Result<Vec<Finding>> {
    let path = &f.loaded.vehicle.path;
    let text = crate::store::text_of(path)?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    let found = [mirrors(fittings), levers(f), parts(f, &doc), paint(f, &doc)];
    Ok(found.into_iter().flatten().collect())
}

fn warn(check: &str, part: &str, measured: String, expected: &str, fix: String) -> Finding {
    Finding { check: check.to_owned(), part: part.to_owned(), measured, expected: expected.to_owned(), level: Level::Warn, fix }
}

fn mirrors(fittings: &Fittings) -> Option<Finding> {
    (fittings.eye.is_some() && fittings.mirrors.is_empty()).then(|| {
        warn(
            "cab.mirrors",
            "mirrors",
            "no glass found".to_owned(),
            "a glass each side",
            "name the nodes that draw them in the spec's `mirrors`; a mod that draws none has earth-sim's own (`fittings/table.rs`)".to_owned(),
        )
    })
}

/// The drawn levers no motion turns.
fn levers(f: &Forge) -> Option<Finding> {
    let scene = &f.loaded.scene;
    let moved: HashSet<NodeId> = crate::excavator::levers(f).into_iter().map(|(n, _)| n).collect();
    let visible = scene.visibility();
    let above = |id: NodeId| std::iter::successors(Some(id), |&n| scene.node(n).parent);
    // A lever that moves takes what is below it, and stands in its console.
    let spoken: HashSet<NodeId> = moved.iter().flat_map(|&n| above(n)).collect();
    let mut still: Vec<&str> = Vec::new();
    for (k, node) in scene.nodes.iter().enumerate() {
        let id = NodeId(u32::try_from(k).ok()?);
        let named = LEVERS.iter().any(|l| node.name.to_lowercase().contains(l));
        let drawn = visible[k] && node.shape.is_some() && !node.non_renderable;
        if named && drawn && !spoken.contains(&id) && !above(id).any(|n| moved.contains(&n)) && !still.contains(&node.name.as_str()) {
            still.push(&node.name);
        }
    }
    if still.is_empty() && !moved.is_empty() {
        return None;
    }
    let measured = if still.is_empty() { "none moves".to_owned() } else { format!("{} still: {}", still.len(), listed(&still)) };
    Some(warn(
        "cab.levers",
        "levers",
        measured,
        "each turned by its input",
        "a lever moves by the mod's `<dashboard>` on its node (`excavator::levers`), or by a script read in `shown.rs`".to_owned(),
    ))
}

/// The mod's own i3ds its vehicle file names and the build never opened.
fn parts(f: &Forge, doc: &roxmltree::Document) -> Option<Finding> {
    let v = &f.loaded.vehicle;
    let name = |p: &str| Path::new(&p.replace('\\', "/")).file_name().map(|n| n.to_string_lossy().to_lowercase());
    let mut opened: HashSet<String> = v.grafts.iter().filter_map(|g| name(&g.file)).collect();
    opened.extend(f.loaded.scene.references.values().filter_map(|r| name(&r.file)));
    opened.extend(name(&v.i3d.to_string_lossy()));
    let mut left: BTreeMap<String, HashSet<String>> = BTreeMap::new();
    for el in doc.descendants().filter(roxmltree::Node::is_element) {
        for a in el.attributes().filter(|a| a.value().to_lowercase().ends_with(".i3d") && !a.value().starts_with('$')) {
            let Some(file) = name(a.value()).filter(|n| !opened.contains(n)) else { continue };
            if !v.mod_root.join(a.value().replace('\\', "/")).is_file() {
                continue;
            }
            // The vehicle's own element it stands in says who adds it.
            let by = el.ancestors().filter(roxmltree::Node::is_element).nth(el.ancestors().filter(roxmltree::Node::is_element).count().saturating_sub(2));
            left.entry(by.unwrap_or(el).tag_name().name().to_owned()).or_default().insert(file);
        }
    }
    if left.is_empty() {
        return None;
    }
    let names: Vec<&str> = left.keys().map(String::as_str).collect();
    let count: usize = left.values().map(HashSet::len).sum();
    Some(warn(
        "cab.parts",
        "added parts",
        format!("{count} not read, under {}", listed(&names)),
        "every part the machine shows",
        "look at each element in the vehicle file: one the machine is seen with is read in `shown.rs` as a graft, the rest (a mod's own screens, stickers) is let be".to_owned(),
    ))
}

/// The mod's colour this paint was copied from as it stands, if it was.
fn paint(f: &Forge, doc: &roxmltree::Document) -> Option<Finding> {
    let body = f.machine.body_color;
    let near = |c: [f64; 3]| c.iter().zip(body).all(|(a, b)| (a - b).abs() < SAME);
    let (name, raw) = colours(doc).into_iter().find(|(_, c)| near(*c) && !near(c.map(srgb)))?;
    let [r, g, b] = raw.map(srgb);
    Some(warn(
        "cab.paint",
        "body_color",
        format!("the mod's {name} in linear light"),
        "sRGB",
        format!("body_color = [{r:.3}, {g:.3}, {b:.3}, 1.0], then against the maker's photographs"),
    ))
}

/// The body colours a mod offers, the first the one it is sold in: name and
/// linear channels.
pub fn colours(doc: &roxmltree::Document) -> Vec<(String, [f64; 3])> {
    doc.descendants()
        .filter(|e| e.has_tag_name("baseColorConfiguration") || e.has_tag_name("baseMaterialConfiguration"))
        .filter_map(|e| {
            let c: Vec<f64> = e.attribute("color")?.split_whitespace().map_while(|v| v.parse().ok()).collect();
            let c = [*c.first()?, *c.get(1)?, *c.get(2)?];
            Some((e.attribute("name").unwrap_or("colour").to_owned(), c))
        })
        .collect()
}

/// The first few of `names`, and how many more.
fn listed(names: &[&str]) -> String {
    const MOST: usize = 8;
    let shown = names.iter().take(MOST).copied().collect::<Vec<_>>().join(", ");
    if names.len() > MOST { format!("{shown} and {} more", names.len() - MOST) } else { shown }
}

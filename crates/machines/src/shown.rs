//! What FS shows of a vehicle as it loads it, where its i3d draws more.
//!
//! An animation FS resets on loading (`resetOnStart`, the default) is set to
//! its end and played back to its start time (`startAnimTime`, 0), so each
//! node one of its parts shows or hides is left as its earliest part there
//! says (GIANTS' `AnimatedVehicle:onPostLoad`). A node shown only further
//! on is shown by a control the simulator does not have: the D11's
//! `BladeTimbers`, transport timbers under its push arms that an
//! interactive control adds, drawn into the ground under its blade.

use std::path::Path;

use anyhow::{Context, Result};
use glam::DVec3;
use i3d_to_mjcf::mechanism::{Drive, Mechanism};
use i3d_to_mjcf::vehicle::{Dashboard, Graft};
use i3d_to_mjcf::{Loaded, Options, Patch, Scene, Vehicle, assemble};

/// A part that sets a node's visibility: its start and end, s, and whether
/// it shows the node.
type Span = (f64, f64, bool);

/// A vehicle assembled as `i3d_to_mjcf::assemble` does, with what FS hides
/// as it loads it hidden ([`hidden_on_load`]).
///
/// # Errors
/// A file is missing or malformed.
pub fn assemble_loaded(path: &Path, options: &Options) -> Result<Loaded> {
    let mut loaded = assemble(path, options, &pedals_on_load(path)?)?;
    for reference in hidden_on_load(path)? {
        if let Some(id) = loaded.vehicle.node(&loaded.scene, &reference) {
            loaded.scene.node_mut(id).visible = false;
        }
    }
    move_on_load(path, options, &mut loaded)?;
    Ok(loaded)
}

/// Travel pedals a mod's own script links into the cab, and what turns them.
#[derive(Default)]
struct Pedals {
    grafts: Vec<Graft>,
    dashboards: Vec<Dashboard>,
}

impl Patch for Pedals {
    fn vehicle(&self, vehicle: &mut Vehicle) {
        vehicle.grafts.extend(self.grafts.iter().cloned());
        vehicle.dashboards.extend(self.dashboards.iter().cloned());
    }
}

/// The travel pedals the mod's own script adds (the ZX300's `zx300Pedals`):
/// an element of the vehicle with the `filename` of their i3d, and for each
/// `<pedal>` the `pivot` its node `pedal` goes under, the `base` its node
/// `base` does, and the track it works, toe down forward. They become what
/// FS's own elements state, a linked part and a dashboard each.
///
/// # Errors
/// A file cannot be read, or the pedals' i3d lacks the nodes.
fn pedals_on_load(path: &Path) -> Result<Pedals> {
    let text = crate::store::text_of(path)?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    let mut out = Pedals::default();
    for script in doc.root_element().children().filter(|e| e.children().any(|c| c.has_tag_name("pedal"))) {
        let Some(file) = script.attribute("filename") else { continue };
        let art = Scene::load(&path.parent().unwrap_or(Path::new(".")).join(file))?;
        let turn = |a: &str| script.attribute(a).and_then(|v| v.trim().parse::<f64>().ok()).unwrap_or(0.0);
        for pedal in script.children().filter(|c| c.has_tag_name("pedal")) {
            for (part, link) in [("pedal", "pivot"), ("base", "base")] {
                let Some(link) = pedal.attribute(link) else { continue };
                out.grafts.push(Graft {
                    file: file.to_owned(),
                    path: index_of(&art, part).with_context(|| format!("{file} has no node `{part}`"))?,
                    link: link.to_owned(),
                    translation: DVec3::ZERO,
                    rotation: Some(DVec3::ZERO),
                    scale: None,
                    hide: Vec::new(),
                    reveal: false,
                });
            }
            let Some(pivot) = pedal.attribute("pivot") else { continue };
            let right = pedal.attribute("side") == Some("right");
            out.dashboards.push(Dashboard {
                node: pivot.to_owned(),
                value: if right { "combinedPedalRight" } else { "combinedPedalLeft" }.to_owned(),
                axis: None,
                rot_axis: Some(0),
                min_rot: vec![-turn("backwardAngle")],
                max_rot: vec![turn("forwardAngle")],
            });
        }
    }
    Ok(out)
}

/// The index path of the first node called `name` in `scene`.
fn index_of(scene: &Scene, name: &str) -> Option<String> {
    let mut stack: Vec<_> = scene.roots.iter().enumerate().map(|(k, &id)| (id, k.to_string())).collect();
    while let Some((id, path)) = stack.pop() {
        let node = scene.node(id);
        if node.name == name {
            return Some(path);
        }
        stack.extend(node.children.iter().enumerate().map(|(k, &c)| (c, format!("{path}|{k}"))));
    }
    None
}

/// The scene with what the mod's own script moves as it loads moved: a
/// longer arm a mod draws whole but whose i3d keeps the short arm's pins
/// (the ZX300's `zx300ArmExtension`). Its XML states it as an element of the
/// vehicle with an `offset`, the nodes it `<move>`s by it in their parents'
/// frames, the ones it `<scale>`s, and the wheel configuration it goes with.
/// The rams are then aimed at their moved eyes, each rod keeping what it
/// stood off its eye before the move: the script stretches its art to suit.
///
/// # Errors
/// The file cannot be read, or the script names a node the i3d lacks.
fn move_on_load(path: &Path, options: &Options, loaded: &mut Loaded) -> Result<()> {
    let text = crate::store::text_of(path)?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    let vec3 = |e: roxmltree::Node, a: &str| -> Option<DVec3> {
        let v: Vec<f64> = e.attribute(a)?.split_whitespace().map(str::parse).collect::<Result<_, _>>().ok()?;
        <[f64; 3]>::try_from(v).ok().map(DVec3::from_array)
    };
    // FS's configurations count from 1, the first the one it loads.
    let wheels = options.configs.get("wheel").copied().unwrap_or(1);
    let before = Mechanism::new(&loaded.vehicle, &loaded.scene);
    let mut moved = false;
    for script in doc.root_element().children().filter(|e| e.children().any(|c| c.has_tag_name("move"))) {
        let Some(offset) = vec3(script, "offset") else { continue };
        if script.attribute("wheelConfigIndex").is_some_and(|i| i.trim().parse() != Ok(wheels)) {
            continue;
        }
        for change in script.children().filter(roxmltree::Node::is_element) {
            let Some(name) = change.attribute("name") else { continue };
            // A name the i3d does not have is let be, as the script lets it.
            let Some(id) = loaded.scene.nodes.iter().position(|n| n.name == name) else { continue };
            let node = &mut loaded.scene.nodes[id];
            match change.tag_name().name() {
                "move" => node.translation += offset,
                "scale" => node.scale = vec3(change, "scale").with_context(|| format!("{}: `{name}` is scaled by nothing", path.display()))?,
                _ => continue,
            }
            moved = true;
        }
    }
    if moved {
        let drawn = loaded.scene.worlds();
        let mut mechanism = Mechanism::new(&loaded.vehicle, &loaded.scene);
        for (now, was) in mechanism.drives.iter_mut().zip(&before.drives) {
            if let (Drive::Aim { rods: now, .. }, Drive::Aim { rods: was, .. }) = (now, was) {
                now.iter_mut().zip(was).for_each(|(n, w)| n.offset = w.offset);
            }
        }
        let mut pose = mechanism.pose();
        mechanism.solve_all(&vec![0.0; mechanism.dofs.len()], &mut pose);
        crate::pose::place(loaded, &drawn, &pose.world);
    }
    Ok(())
}

/// The nodes the vehicle file at `path` animates hidden at its animations'
/// start: each as its node reference.
///
/// # Errors
/// The file cannot be read or parsed.
pub fn hidden_on_load(path: &Path) -> Result<Vec<String>> {
    let text = crate::store::text_of(path)?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    let number = |e: roxmltree::Node, a: &str| e.attribute(a).and_then(|v| v.trim().parse::<f64>().ok());
    let mut out = Vec::new();
    for animation in doc.descendants().filter(|n| n.has_tag_name("animation") && n.parent().is_some_and(|p| p.has_tag_name("animations"))) {
        if animation.attribute("resetOnStart") == Some("false") {
            continue;
        }
        let parts: Vec<_> = animation.children().filter(|c| c.has_tag_name("part")).collect();
        let duration = parts.iter().filter_map(|p| number(*p, "endTime")).fold(0.0, f64::max);
        let start = number(animation, "startAnimTime").unwrap_or(0.0) * duration;
        let mut nodes: Vec<(&str, Vec<Span>)> = Vec::new();
        for part in &parts {
            let shown = match (part.attribute("visibility"), number(*part, "startVisibility")) {
                (Some(v), _) => v == "true",
                (None, Some(v)) => v >= 0.5,
                (None, None) => continue,
            };
            let Some(node) = part.attribute("node") else { continue };
            let span = (number(*part, "startTime").unwrap_or(0.0), number(*part, "endTime").unwrap_or(0.0), shown);
            match nodes.iter_mut().find(|(n, _)| *n == node) {
                Some((_, spans)) => spans.push(span),
                None => nodes.push((node, vec![span])),
            }
        }
        for (node, spans) in nodes {
            // Played back to its start, the last part it passes is the
            // earliest that ends after the start; with none, set to its
            // end, the latest.
            let earliest = spans.iter().filter(|s| s.1 > start).min_by(|a, b| a.0.total_cmp(&b.0));
            let left = earliest.or_else(|| spans.iter().max_by(|a, b| a.0.total_cmp(&b.0)));
            if left.is_some_and(|s| !s.2) {
                out.push(node.to_owned());
            }
        }
    }
    Ok(out)
}

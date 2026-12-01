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
use i3d_to_mjcf::{Loaded, Options, assemble};

/// A part that sets a node's visibility: its start and end, s, and whether
/// it shows the node.
type Span = (f64, f64, bool);

/// A vehicle assembled as `i3d_to_mjcf::assemble` does, with what FS hides
/// as it loads it hidden ([`hidden_on_load`]).
///
/// # Errors
/// A file is missing or malformed.
pub fn assemble_loaded(path: &Path, options: &Options) -> Result<Loaded> {
    let mut loaded = assemble(path, options, &())?;
    for reference in hidden_on_load(path)? {
        if let Some(id) = loaded.vehicle.node(&loaded.scene, &reference) {
            loaded.scene.node_mut(id).visible = false;
        }
    }
    Ok(loaded)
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

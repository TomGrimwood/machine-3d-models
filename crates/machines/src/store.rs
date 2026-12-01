//! A store item that bundles separate items (`<storeData><bundleElements>`):
//! the Cat D11's tractor, ROPS, ripper and blade, the Liebherr LR636's
//! tractor, arm and bucket. FS loads each element and attaches them as the
//! store file's `<attacherInfo>` says: element `bundleElement1`'s input
//! `inputAttacherJointIndex` on element `bundleElement0`'s attacher
//! `attacherJointIndex`, all 1-based.
//!
//! Built here as one vehicle, so the class rules read it as they read a
//! one-piece mod. Each item's art is grafted on the node of the attacher it
//! hangs from, placed so its input's frame is the attacher's (FS lays an
//! input's joint node on its attacher's); the items' moving tools, parts,
//! animations, folds, shovels and free attachers join the first element's
//! vehicle, their nodes by index path into the merged scene; and both sides'
//! `objectChange`s for an occupied joint are applied as FS applies them on
//! attach (its `Active` values; a zero scale hides). An item's components
//! ride the attacher's: an item hard-attached is part of what it hangs on.
//! An item the catalog builds as a tool of its own (the LR636's bucket) is
//! left to it: its attacher stays a mount, where the simulator hangs it.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use glam::{DAffine3, DMat3, DVec3, EulerRot};
use i3d_to_mjcf::i3d::{NodeId, Scene};
use i3d_to_mjcf::vehicle::{Motion, Vehicle};
use i3d_to_mjcf::{Loaded, Options};

use crate::shown::assemble_loaded as assemble;

/// One `<attach>`: 0-based element, attacher and input indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attach {
    pub holder: usize,
    pub item: usize,
    pub attacher: usize,
    pub input: usize,
}

/// A store file's bundle: its elements' XMLs, and how they attach.
#[derive(Clone, Debug)]
pub struct Bundle {
    pub elements: Vec<PathBuf>,
    pub attaches: Vec<Attach>,
}

/// FS's XML as its own parser takes it: no byte-order mark, no comments
/// (FS tolerates `--` inside them, a strict parser does not).
fn clean(bytes: &[u8]) -> String {
    let text = String::from_utf8_lossy(bytes);
    let mut rest = text.trim_start_matches('\u{feff}');
    let mut out = String::with_capacity(rest.len());
    while let Some(start) = rest.find("<!--") {
        out.push_str(&rest[..start]);
        match rest[start + 4..].find("-->") {
            Some(end) => rest = &rest[start + 4 + end + 3..],
            None => return out,
        }
    }
    out.push_str(rest);
    out
}

pub(crate) fn text_of(path: &Path) -> Result<String> {
    Ok(clean(&std::fs::read(path).with_context(|| format!("read {}", path.display()))?))
}

impl Bundle {
    /// The bundle a store file states, or `None` for a file that bundles
    /// nothing (a vehicle of its own).
    ///
    /// # Errors
    /// Unreadable, not XML, or an element or index it names is not there.
    pub fn read(path: &Path) -> Result<Option<Self>> {
        let text = text_of(path)?;
        let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
        let Some(list) = doc.descendants().find(|n| n.has_tag_name("bundleElements")) else { return Ok(None) };
        let here = path.parent().unwrap_or(Path::new("."));
        let elements: Vec<PathBuf> = list
            .children()
            .filter(|n| n.has_tag_name("bundleElement"))
            .filter_map(|e| e.children().find(|c| c.has_tag_name("xmlFilename")).and_then(|f| f.text()))
            .map(|f| here.join(f.trim()))
            .collect();
        if elements.len() < 2 {
            return Ok(None);
        }
        let index = |a: roxmltree::Node, name: &str| -> Result<usize> {
            a.attribute(name)
                .and_then(|v| v.trim().parse::<usize>().ok())
                .and_then(|v| v.checked_sub(1))
                .with_context(|| format!("{}: an <attach> states no 1-based `{name}`", path.display()))
        };
        let mut attaches = Vec::new();
        for a in doc.descendants().filter(|n| n.has_tag_name("attach") && n.ancestors().any(|p| p.has_tag_name("attacherInfo"))) {
            let at = Attach {
                holder: index(a, "bundleElement0")?,
                item: index(a, "bundleElement1")?,
                attacher: index(a, "attacherJointIndex")?,
                input: index(a, "inputAttacherJointIndex")?,
            };
            if at.holder >= elements.len() || at.item >= elements.len() || at.item == 0 || at.holder == at.item {
                bail!("{}: an <attach> joins elements {} and {} of {}", path.display(), at.holder + 1, at.item + 1, elements.len());
            }
            attaches.push(at);
        }
        Ok(Some(Self { elements, attaches }))
    }
}

/// One attacher's or input's `<objectChange>`s, as attaching sets them.
#[derive(Clone, Debug, Default)]
struct Change {
    node: String,
    visible: Option<bool>,
    translation: Option<DVec3>,
    rotation: Option<DVec3>,
    /// A zero scale: FS shrinks a part away (an item's own collision).
    vanish: bool,
}

/// An attacher or input as its XML states it, in the vehicle's order:
/// the plain list's, then its configurations' (all of them: a bundle
/// names its joints by index over the file).
#[derive(Clone, Debug, Default)]
struct Joint {
    changes: Vec<Change>,
    /// 0-based attachers whose use takes this one out of use (FS's
    /// `disabledByAttacherJoints`).
    disabled_by: Vec<usize>,
}

fn joints(path: &Path, tag: &str) -> Result<Vec<Joint>> {
    let text = text_of(path)?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    let vec3 = |e: roxmltree::Node, a: &str| {
        let v: Vec<f64> = e.attribute(a)?.split_whitespace().filter_map(|t| t.parse().ok()).collect();
        (v.len() == 3).then(|| DVec3::new(v[0], v[1], v[2]))
    };
    let group = format!("{tag}s");
    let mut out = Vec::new();
    for block in doc.descendants().filter(|n| n.has_tag_name(group.as_str())) {
        for joint in block.descendants().filter(|n| n.has_tag_name(tag)) {
            let changes = joint
                .children()
                .filter(|c| c.has_tag_name("objectChange"))
                .filter_map(|c| {
                    Some(Change {
                        node: c.attribute("node")?.to_owned(),
                        visible: c.attribute("visibilityActive").map(|v| v == "true"),
                        translation: vec3(c, "translationActive"),
                        rotation: vec3(c, "rotationActive"),
                        vanish: vec3(c, "scaleActive").is_some_and(|s| s.abs().max_element() < 1e-6),
                    })
                })
                .collect();
            let disabled_by = joint
                .attribute("disabledByAttacherJoints")
                .unwrap_or("")
                .split_whitespace()
                .filter_map(|t| t.parse::<usize>().ok()?.checked_sub(1))
                .collect();
            out.push(Joint { changes, disabled_by });
        }
    }
    Ok(out)
}

/// One element as loaded on its own, and where its nodes went in the
/// merged scene.
struct Element {
    vehicle: Vehicle,
    scene: Scene,
    /// Its shapes, its own and those its assembly grafted on, until it is
    /// grafted itself.
    shapes: i3d_to_mjcf::Shapes,
    /// Its node → the merged scene's; the first element's are its own.
    to_merged: Option<Vec<NodeId>>,
    attachers: Vec<Joint>,
    inputs: Vec<Joint>,
}

impl Element {
    /// A node reference of this element's, as a merged scene's node.
    fn resolve(&self, merged: &Loaded, reference: &str) -> Option<NodeId> {
        match &self.to_merged {
            None => merged.vehicle.node(&merged.scene, reference),
            Some(map) => self.vehicle.node(&self.scene, reference).map(|id| map[id.index()]),
        }
    }
}

/// A vehicle as its store file builds it: a bundle's elements attached into
/// one vehicle, else the vehicle itself.
///
/// # Errors
/// A file is missing or malformed, or a bundle names a joint its element
/// does not have.
/// `tools` are the i3ds the catalog builds tools from: an item drawn from
/// one is left out.
pub fn assemble_item(path: &Path, options: &Options, tools: &[PathBuf]) -> Result<Loaded> {
    match Bundle::read(path)? {
        Some(bundle) => assemble_bundle(path, &bundle, options, tools),
        None => assemble(path, options),
    }
}

fn assemble_bundle(path: &Path, bundle: &Bundle, options: &Options, tools: &[PathBuf]) -> Result<Loaded> {
    let mut merged = assemble(&bundle.elements[0], options).with_context(|| format!("assemble {}", bundle.elements[0].display()))?;
    // The first element's nodes by their own unique names, which the items'
    // nodes may share: kept to them by mapping once they would not be.
    let names: HashMap<String, NodeId> = {
        let mut count: HashMap<&str, (usize, NodeId)> = HashMap::new();
        for (i, n) in merged.scene.nodes.iter().enumerate() {
            let e = count.entry(n.name.as_str()).or_insert((0, NodeId(i as u32)));
            e.0 += 1;
        }
        count.into_iter().filter(|(_, (k, _))| *k == 1).map(|(n, (_, id))| (n.to_owned(), id)).collect()
    };
    let item_options = Options { configs: HashMap::new(), ..options.clone() };
    let mut elements: Vec<Element> = Vec::new();
    for (k, file) in bundle.elements.iter().enumerate() {
        let l = if k == 0 {
            Loaded { vehicle: merged.vehicle.clone(), scene: merged.scene.clone(), shapes: i3d_to_mjcf::Shapes::default() }
        } else {
            assemble(file, &item_options).with_context(|| format!("assemble {}", file.display()))?
        };
        elements.push(Element { vehicle: l.vehicle, scene: l.scene, shapes: l.shapes, to_merged: None, attachers: joints(file, "attacherJoint")?, inputs: joints(file, "inputAttacherJoint")? });
    }
    let same = |a: &Path, b: &Path| a.canonicalize().ok().is_some_and(|a| b.canonicalize().ok() == Some(a));
    let mut left: HashSet<usize> = (1..elements.len()).filter(|&k| tools.iter().any(|t| same(&elements[k].vehicle.i3d, t))).collect();
    let mut occupied: HashSet<(usize, usize)> = HashSet::new();
    // Attachers the catalog hangs an item on: in use, so they take others
    // out of use, but kept, a mount for it.
    let mut hung: HashSet<(usize, usize)> = HashSet::new();
    for at in &bundle.attaches {
        if left.contains(&at.item) || left.contains(&at.holder) {
            // The catalog hangs it there: its attacher is taken all the same.
            if !left.contains(&at.holder) {
                hung.insert((at.holder, at.attacher));
                let changes = elements[at.holder].attachers.get(at.attacher).map(|j| j.changes.clone()).unwrap_or_default();
                apply(&mut merged, &elements[at.holder], &changes);
            }
            left.insert(at.item);
            continue;
        }
        if elements[at.holder].to_merged.is_none() && at.holder != 0 {
            bail!("{}: element {} attaches to element {} before that is attached", path.display(), at.item + 1, at.holder + 1);
        }
        let holder = &elements[at.holder];
        let joint = holder
            .vehicle
            .attachers
            .get(at.attacher)
            .with_context(|| format!("{}: element {} has no attacher {}", path.display(), at.holder + 1, at.attacher + 1))?;
        let link = holder
            .resolve(&merged, &joint.node)
            .with_context(|| format!("{}: element {}'s attacher node `{}`", path.display(), at.holder + 1, joint.node))?;
        let item = &elements[at.item];
        let input = item
            .vehicle
            .inputs
            .get(at.input)
            .with_context(|| format!("{}: element {} has no input {}", path.display(), at.item + 1, at.input + 1))?;
        let input_node = item
            .vehicle
            .node(&item.scene, &input.node)
            .with_context(|| format!("{}: element {}'s input node `{}`", path.display(), at.item + 1, input.node))?;
        let shapes = std::mem::take(&mut elements[at.item].shapes);
        let map = graft_item(&mut merged, &elements[at.item].scene, shapes, input_node, link);
        elements[at.item].to_merged = Some(map);
        occupied.insert((at.holder, at.attacher));
        // Both sides' changes on attach.
        let holder_changes = elements[at.holder].attachers.get(at.attacher).map(|j| j.changes.clone()).unwrap_or_default();
        let input_changes = elements[at.item].inputs.get(at.input).map(|j| j.changes.clone()).unwrap_or_default();
        for (side, changes) in [(at.holder, holder_changes), (at.item, input_changes)] {
            apply(&mut merged, &elements[side], &changes);
        }
    }
    // What attaching took out of use: the occupied attachers, and those an
    // attacher in use disables (each lists what disables it: the LR636's
    // skid steer coupler is out while its own bucket's is in use).
    let mut closed = occupied.clone();
    for (e, element) in elements.iter().enumerate() {
        for (k, j) in element.attachers.iter().enumerate() {
            if j.disabled_by.iter().any(|&by| by != k && (occupied.contains(&(e, by)) || hung.contains(&(e, by)))) {
                closed.insert((e, k));
            }
        }
    }
    for at in &hung {
        closed.remove(at);
    }
    let first_attachers = elements[0].vehicle.attachers.clone();
    merged.vehicle.attachers = first_attachers.into_iter().enumerate().filter(|(i, _)| !closed.contains(&(0, *i))).map(|(_, a)| a).collect();
    for k in 1..elements.len() {
        if elements[k].to_merged.is_none() {
            continue;
        }
        merge_vehicle(&mut merged, &elements[k], k, &closed);
    }
    for (name, id) in names {
        let shared = merged.scene.nodes.iter().filter(|n| n.name == name).count() > 1;
        if shared && !merged.vehicle.mappings.contains_key(&name) {
            let path = merged.scene.path_of(id);
            merged.vehicle.mappings.insert(name, path);
        }
    }
    Ok(merged)
}

/// An element's `objectChange`s for a taken joint, on the merged scene.
fn apply(merged: &mut Loaded, element: &Element, changes: &[Change]) {
    for c in changes {
        let Some(id) = element.resolve(merged, &c.node) else { continue };
        let node = merged.scene.node_mut(id);
        if let Some(v) = c.visible {
            node.visible = v;
        }
        if let Some(t) = c.translation {
            node.translation = t;
        }
        if let Some(r) = c.rotation {
            node.rotation = r;
        }
        if c.vanish {
            hide_below(&mut merged.scene, id);
        }
    }
}

/// Graft an item's whole scene under `link`, its input's frame on the
/// link's; its node ids into the merged scene's.
fn graft_item(merged: &mut Loaded, item: &Scene, shapes: i3d_to_mjcf::Shapes, input: NodeId, link: NodeId) -> Vec<NodeId> {
    let ids = merged.scene.import(item, &mut merged.shapes, shapes);
    let worlds = item.worlds();
    let into_input = worlds[input.index()].inverse();
    let mut map = vec![NodeId(u32::MAX); item.nodes.len()];
    for &root in &item.roots {
        let top = merged.scene.graft(item, root, link, &ids);
        let local = into_input * worlds[root.index()];
        let (translation, rotation, scale) = decompose(local);
        let node = merged.scene.node_mut(top);
        node.translation = translation;
        node.rotation = rotation;
        node.scale = scale;
        pair(item, root, &merged.scene, top, &mut map);
    }
    map
}

/// Walk an item's subtree and its copy together.
fn pair(item: &Scene, from: NodeId, merged: &Scene, to: NodeId, map: &mut [NodeId]) {
    map[from.index()] = to;
    for (&a, &b) in item.node(from).children.iter().zip(&merged.node(to).children) {
        pair(item, a, merged, b, map);
    }
}

/// An affine as a node's translation, Euler degrees (FS's, Z Y X) and
/// scale.
fn decompose(a: DAffine3) -> (DVec3, DVec3, DVec3) {
    let m = a.matrix3;
    let scale = DVec3::new(m.x_axis.length(), m.y_axis.length(), m.z_axis.length());
    let r = DMat3::from_cols(m.x_axis / scale.x, m.y_axis / scale.y, m.z_axis / scale.z);
    let (z, y, x) = r.to_euler(EulerRot::ZYX);
    (a.translation, DVec3::new(x, y, z) * (180.0 / std::f64::consts::PI), scale)
}

/// A node and all below it neither drawn nor colliding.
fn hide_below(scene: &mut Scene, id: NodeId) {
    let mut stack = vec![id];
    while let Some(n) = stack.pop() {
        let node = scene.node_mut(n);
        node.visible = false;
        node.collides = false;
        stack.extend(node.children.iter().copied());
    }
}

/// An item's tools, parts, animations, folds, shovel and free attachers
/// into the merged vehicle, every node by its index path there.
fn merge_vehicle(merged: &mut Loaded, item: &Element, k: usize, closed: &HashSet<(usize, usize)>) {
    let scene = &merged.scene;
    let path = |r: &str| item.resolve_path(scene, r);
    let v = &item.vehicle;
    // Animation names stay unique: an item's that the vehicle has is
    // renamed `<name>.<element>`.
    let rename: HashMap<String, String> = v
        .animations
        .keys()
        .map(|n| {
            let taken = merged.vehicle.animations.contains_key(n);
            (n.clone(), if taken { format!("{n}.{}", k + 1) } else { n.clone() })
        })
        .collect();
    let animated = |n: &String| rename.get(n).cloned().unwrap_or_else(|| n.clone());
    let mut tools = Vec::new();
    for t in &v.tools {
        let Some(node) = path(&t.node) else { continue };
        let mut t = t.clone();
        t.node = node;
        t.delayed = t.delayed.as_deref().and_then(path);
        t.dependents = t.dependents.iter().filter_map(|(n, s)| Some((path(n)?, *s))).collect();
        // Its components ride what it hangs on.
        t.component_joints.clear();
        if let Some(Motion::Animation(name)) = &t.motion {
            t.motion = Some(Motion::Animation(animated(name)));
        }
        tools.push(t);
    }
    let mut parts = Vec::new();
    for p in &v.parts {
        let Some(node) = path(&p.node) else { continue };
        let mut p = p.clone();
        p.node = node;
        p.reference_point = p.reference_point.as_deref().and_then(path);
        p.reference_frame = p.reference_frame.as_deref().and_then(path);
        p.local_reference = p.local_reference.as_deref().and_then(path);
        p.rods = p.rods.into_iter().filter_map(|mut r| {
            r.node = path(&r.node)?;
            Some(r)
        }).collect();
        parts.push(p);
    }
    let mut animations = HashMap::new();
    for (name, a) in &v.animations {
        let mut a = a.clone();
        a.parts = a.parts.into_iter().filter_map(|mut p| {
            p.node = path(&p.node)?;
            Some(p)
        }).collect();
        animations.insert(animated(name), a);
    }
    let attachers: Vec<_> = v
        .attachers
        .iter()
        .enumerate()
        .filter(|(i, _)| !closed.contains(&(k, *i)))
        .filter_map(|(_, a)| {
            let mut a = a.clone();
            a.node = path(&a.node)?;
            Some(a)
        })
        .collect();
    let hidden: Vec<String> = v.hidden.iter().filter_map(|h| path(h)).collect();
    let shovel: Vec<String> = v.shovel_nodes.iter().filter_map(|n| path(n)).collect();
    let fill = v.fill_volume.as_deref().and_then(path);
    let hoses: Vec<_> = v
        .hoses
        .iter()
        .filter_map(|h| {
            let mut h = h.clone();
            h.node = path(&h.node)?;
            h.target = path(&h.target)?;
            Some(h)
        })
        .collect();
    let into = &mut merged.vehicle;
    into.tools.extend(tools);
    into.parts.extend(parts);
    into.animations.extend(animations);
    into.folding.extend(v.folding.iter().map(animated));
    into.subsoiler |= v.subsoiler;
    into.has_shovel |= v.has_shovel;
    into.shovel_nodes.extend(shovel);
    if into.fill_volume.is_none() {
        into.fill_volume = fill;
    }
    into.attachers.extend(attachers);
    into.hidden.extend(hidden);
    into.hoses.extend(hoses);
}

impl Element {
    /// A node reference of this element's as an index path into the merged
    /// scene.
    fn resolve_path(&self, merged: &Scene, reference: &str) -> Option<String> {
        let map = self.to_merged.as_ref()?;
        let id = self.vehicle.node(&self.scene, reference)?;
        let to = *map.get(id.index())?;
        (to.0 != u32::MAX).then(|| merged.path_of(to))
    }
}

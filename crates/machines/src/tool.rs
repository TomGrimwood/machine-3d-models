//! One FS tool as its own MJCF component, rooted at the frame FS snaps it by.
//!
//! The root body sits at the tool's first `<inputAttacherJoint>`; its other
//! inputs are `input_<type>` sites, its attachers `mount_<type>` sites. Bodies
//! are FS components hinged where a `<movingTool>` or `<animation>` turns their
//! joint, and tools inside one component that carry an output or the shovel.
//! A function with end stops carrying the output is `tilt`, an endless one
//! `rotator`, any other `grab`. A subsoiler's fold animation (a ripper's
//! frame and shanks) is `ripper_lift`, its shanks `ripper.shank_<n>` boxes.
//! A tool with a `<leveler>` and no `<shovel>` is a blade: the body that
//! turns its moldboard is `blade`, with every other blade's edge sites and
//! soil plates.
//! Everything but `machines/tools.toml`'s few corrections is read from the
//! tool's own files.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::{Frame, z_up};
use i3d_to_mjcf::vehicle::{ComponentJoint, Motion, MovingTool};
use i3d_to_mjcf::{Options, StartPose};
use glam::DVec3;
use serde::{Deserialize, Serialize};

use crate::Machine;
use crate::el::El;
use crate::excavator::{Hinge, hinge_joint, limited, site, type_slug};
use crate::forge::{Built, Forge, Inertial, Placed, along, mass_box, quat, v3};
use crate::measure::{self, Measured, Sites};
use crate::plates;
use crate::tips::{self, Tip};

/// Names a simulator resolves: a component keeps them plain.
pub const CONTRACT: [&str; 25] = [
    "tilt",
    "rotator",
    "head_rotator",
    "grab",
    "function.coupler_tilt",
    "function.rotator",
    "function.head_rotator",
    "function.grab",
    "tool_tip_j",
    "tool_tip_z",
    "tool_tip_j_l",
    "tool_tip_j_r",
    "attachment_j",
    "blade_lift",
    "blade_tilt",
    "blade_angle",
    "blade_shift",
    "function.blade_lift",
    "function.blade_tilt",
    "function.blade_angle",
    "function.blade_shift",
    "ripper_lift",
    "ripper_tilt",
    "function.ripper_lift",
    "function.ripper_tilt",
];

/// Whether a simulator resolves `name` as it is: the contract's names, the
/// mounts, a ripper's shanks and figures (`ripper.*`), and a blade's soil
/// plates (`soil.plate.<n>`).
#[must_use]
pub fn plain(name: &str) -> bool {
    CONTRACT.contains(&name) || name.starts_with("mount.") || name.starts_with("ripper.") || name.starts_with(plates::SITE)
}

/// Nodes no tool draws.
const SKIP: [&str; 9] = [
    "collisionShovel",
    "fillUnit",
    "effectNodeRot",
    "grainNorm",
    "smokeNorm",
    "emitterShape",
    "lod1",
    "mudMesh",
    "exactFillRootNode",
];
/// Site group for mounts, inputs and fallbacks: data, not something to draw.
const HIDDEN: u32 = 5;
/// Same attacher type within this distance on one body is one mount.
const MOUNT_MERGE: f64 = 0.02;
/// A follower part pivoting within this of a body's joint rides that body.
const FOLLOWER_PIVOT: f64 = 0.05;
/// Points this near a blade's lowest are its cutting edge's, m.
const EDGE_BAND: f64 = 0.015;
/// Fallback J/Z for a chain ending at a bare output.
const FALLBACK_HEEL: f64 = 0.3;
const FALLBACK_HALF_WIDTH: f64 = 0.35;
const TILT: Hinge = Hinge(4000.0, 40.0, Some(8000.0));
const ROTATOR: Hinge = Hinge(2500.0, 30.0, Some(12000.0));
const TILT_HALF: DVec3 = DVec3::new(0.25, 0.3, 0.25);
/// A ripper frame's pins: its rams' oil holds it, not their drag.
const RIPPER: Hinge = Hinge(20_000.0, 50.0, Some(2000.0));
/// Points this near a shank's lowest are its tip's, m; shanks further apart
/// across than this are two.
const SHANK_TIP_BAND: f64 = 0.25;
const SHANK_GAP: f64 = 0.15;
/// A shank's length where nothing beside it says where its beam starts, m.
const SHANK_LENGTH: f64 = 1.0;
/// What a ripper's rams press and pry with where its maker publishes
/// neither: this many of its own weights at the tip.
const RIPPER_PRESS_WEIGHTS: f64 = 10.0;
/// How far a ripper's oil column lets the frame give against its rams at
/// their limit, rad.
const RIPPER_GIVE: f64 = 0.01;
const ROTATOR_HALF: DVec3 = DVec3::new(0.3, 0.35, 0.3);

/// Paint for every tool in one pack.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PackStyle {
    /// What the FS colour-picker yellow folds onto; none keeps the pack's own.
    pub body_color: Option<[f64; 4]>,
    /// FS material name → colour.
    #[serde(default)]
    pub colors: BTreeMap<String, [f64; 4]>,
}

/// What one tool's files do not state, or state wrongly.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolSpec {
    pub pack: String,
    /// The vehicle XML, under the folder of unpacked mods.
    pub source: PathBuf,
    pub label: Option<String>,
    /// Real total mass, kg: FS component masses scale to it.
    pub mass: Option<f64>,
    /// Pin-probed edge and heel, over the mesh's estimate.
    pub tip: Option<Tip>,
    /// FS axis (1, 2, 3) over the mod's wrong tilt axis.
    pub tilt_axis: Option<usize>,
    /// False for a shovel that moves soil some other way (a crusher).
    pub digs: Option<bool>,
    /// A ripper's published figures.
    pub published: Option<RipperFigures>,
    /// Degrees, over the end stops a mod's fold animation turns its frame
    /// between (`startRot`, `endRot` of its outermost part): an FS ripper
    /// works by its work area, and its shanks may never reach the ground
    /// (`machines doctor` `ripper.reach`). Its nested parts keep their share.
    pub lift_range: Option<[f64; 2]>,
}

/// What a ripper's maker publishes, in its units: the doctor sets the build
/// against them (`ripper.reach`), and its rams press and pry with them.
#[derive(Clone, Copy, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RipperFigures {
    /// How far the tip goes under the ground at full lower, m.
    pub penetration: Option<f64>,
    /// How far the tip clears the ground at full raise, m.
    pub clearance: Option<f64>,
    /// The force at the tip pressing it in, and prying out, kN.
    pub penetration_force: Option<f64>,
    pub pryout_force: Option<f64>,
}

/// `machines/tools.toml`: the tools shipped.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tools {
    #[serde(default)]
    pub pack: BTreeMap<String, PackStyle>,
    pub tool: BTreeMap<String, ToolSpec>,
}

impl Tools {
    /// Read the list.
    ///
    /// # Errors
    /// Unreadable or malformed.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
        toml::from_str(&text).with_context(|| format!("parse {}", path.display()))
    }
}

/// An attach point, as the catalog lists it.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Port {
    #[serde(rename = "type")]
    pub joint_type: String,
    pub sub_types: Vec<String>,
    pub site: String,
    pub tips: bool,
}

impl Port {
    /// Whether a tool whose input is `input` can hang here.
    #[must_use]
    pub fn accepts(&self, input: &Self) -> bool {
        self.joint_type == input.joint_type
            && (self.sub_types.is_empty() || input.sub_types.is_empty() || self.sub_types.iter().any(|s| input.sub_types.contains(s)))
    }
}

/// How a bucket's J and Z were found.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BucketRow {
    pub source: String,
    pub width: f64,
}

/// One tool in the catalog.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ToolRow {
    pub id: String,
    pub pack: String,
    pub label: String,
    pub file: String,
    pub root: String,
    pub inputs: Vec<Port>,
    pub outputs: Vec<Port>,
    pub joints: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bucket: Option<BucketRow>,
    /// It cuts soil with a moldboard: its `blade` body has the `edge_*` sites
    /// and the `soil.plate.<n>` boxes.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub blade: bool,
    /// Taken only by machines of its own pack: a tool of a machine that
    /// takes only its own (a dozer's ripper, a loader's bucket), never
    /// offered to another machine by its joint type alone.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub own: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    Tilt,
    Rotator,
    Grab,
    /// A subsoiler's frame, worked by its fold animation.
    Ripper,
}

impl Kind {
    const fn name(self) -> &'static str {
        match self {
            Self::Tilt => "tilt",
            Self::Rotator => "rotator",
            Self::Grab => "grab",
            Self::Ripper => "ripper_lift",
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Rotation {
    axis: usize,
    min: Option<f64>,
    max: Option<f64>,
    start: f64,
    speed: f64,
    /// `-1` turns it about its axis reversed, so `+` raises.
    sign: f64,
}

impl Rotation {
    fn of(tool: &MovingTool) -> Option<Self> {
        match tool.motion {
            Some(Motion::Rotation { axis, min, max, start, speed }) => {
                Some(Self { axis, min, max, start: start.unwrap_or(0.0), speed, sign: 1.0 })
            }
            _ => None,
        }
    }

    /// End stops about the pose it is drawn in, ordered.
    fn limits(&self) -> Option<[f64; 2]> {
        let (a, b) = (self.min? - self.start, self.max? - self.start);
        Some([a.min(b), a.max(b)])
    }

    fn unit(&self) -> DVec3 {
        z_up([DVec3::X, DVec3::Y, DVec3::Z][self.axis]) * self.sign
    }

    /// The same turn about its axis reversed: its stops and rest negated.
    fn reversed(self) -> Self {
        Self { min: self.min.map(|m| -m), max: self.max.map(|m| -m), start: -self.start, sign: -self.sign, ..self }
    }

    /// The signed end of its range farther from rest.
    fn sweep(&self) -> f64 {
        let [lo, hi] = self.limits().unwrap_or([0.0, 0.0]);
        if hi.abs() >= lo.abs() { hi } else { lo }
    }
}

/// A joint of the tool.
#[derive(Clone, Debug)]
struct Joint {
    kind: Kind,
    /// Where the child body's frame sits.
    node: NodeId,
    rotation: Rotation,
    /// The node whose frame `rotation.axis` is in.
    driven: NodeId,
    /// Subtrees whose geometry rides this joint.
    starts: Vec<NodeId>,
    parent_hint: NodeId,
    /// Joints sharing a key move together as one function.
    group: String,
    /// FS component mass this joint's body carries, kg.
    mass: Option<f64>,
    /// Follower rate against the group's first joint, where FS states it.
    ratio: Option<f64>,
}

/// A body being built.
struct Link {
    body: usize,
    joint: Option<usize>,
    pieces: Vec<Placed>,
    mass: Option<f64>,
    parent: Option<usize>,
}

struct Build<'f, 'a> {
    f: &'f mut Forge<'a>,
    joints: Vec<Joint>,
    links: Vec<Link>,
    /// Node → the link its subtree rides.
    home: HashMap<NodeId, usize>,
    targets: Vec<NodeId>,
    /// A ripper's shank tips, world, as built ([`Build::shanks`]).
    tips: Vec<DVec3>,
}

fn root_of(f: &Forge, mut n: NodeId) -> NodeId {
    while let Some(p) = f.loaded.scene.node(n).parent {
        n = p;
    }
    n
}

fn depth(f: &Forge, mut n: NodeId) -> usize {
    let mut d = 0;
    while let Some(p) = f.loaded.scene.node(n).parent {
        n = p;
        d += 1;
    }
    d
}

fn under(f: &Forge, n: NodeId, ancestor: NodeId) -> bool {
    f.loaded.scene.is_under(n, ancestor)
}

fn label_of(id: &str, spec: &ToolSpec, store: &str) -> String {
    if let Some(label) = &spec.label {
        return label.clone();
    }
    if !store.is_empty() && !store.starts_with("$l10n") {
        return store.to_owned();
    }
    let stem = spec.source.file_stem().map_or_else(|| id.to_owned(), |s| s.to_string_lossy().into_owned());
    let mut words = String::new();
    let mut last_lower = false;
    for c in stem.chars() {
        if c == '_' {
            words.push(' ');
            last_lower = false;
        } else {
            if c.is_uppercase() && last_lower {
                words.push(' ');
            }
            words.extend(c.to_lowercase());
            last_lower = c.is_lowercase() || c.is_ascii_digit();
        }
    }
    let mut chars = words.chars();
    chars.next().map_or_else(String::new, |c| c.to_uppercase().chain(chars).collect())
}

/// Build one tool into the `assets/` tree at `out`.
///
/// # Errors
/// A source is missing or malformed, or the output cannot be written.
pub fn build(
    id: &str,
    spec: &ToolSpec,
    style: &PackStyle,
    mods: &Path,
    data: &[PathBuf],
    out: &Path,
) -> Result<(Built, ToolRow, Option<Measured>)> {
    let slug = id.strip_prefix(&format!("{}_", spec.pack)).unwrap_or(id);
    let mut machine = Machine {
        name: id.to_owned(),
        class: "tool".to_owned(),
        model: id.to_owned(),
        source: spec.source.clone(),
        art: format!("fs/{}/{slug}", spec.pack),
        hidden: SKIP.iter().map(|s| (*s).to_owned()).collect(),
        body_color: style.body_color.unwrap_or([0.2, 0.2, 0.2, 1.0]),
        keep_yellow: style.body_color.is_none(),
        file: Some(PathBuf::from(format!("fs/{}/{slug}.xml", spec.pack))),
        namespace: Some(format!("{id}_")),
        ..Machine::default()
    };
    machine.paint.colors.clone_from(&style.colors);
    let options = Options { pose: StartPose::Authored, data_dirs: data.to_vec(), ..Options::default() };
    let mut loaded = crate::shown::assemble_loaded(&mods.join(&spec.source), &options).with_context(|| format!("assemble {id}"))?;
    if let Some(mass) = spec.mass {
        let total: f64 = loaded.vehicle.components.iter().map(|c| c.mass).sum();
        if total > 0.0 {
            for c in &mut loaded.vehicle.components {
                c.mass *= mass / total;
            }
        }
    }
    // A ripper starts raised to carry, as a machine's own does.
    let drawn = crate::ripper::carry_fold(&mut loaded, spec.lift_range);
    let mut forge = Forge::new(&machine, &loaded, mods, data, out)?;
    if let Some(drawn) = &drawn {
        forge.set_drawn(drawn);
    }
    let label = label_of(id, spec, &loaded.vehicle.name);
    let leveler = if loaded.vehicle.has_shovel { None } else { leveler_node(&mods.join(&spec.source))? };
    let (inputs, outputs, joints, bucket, sites) = rig(&mut forge, id, spec, leveler.as_deref())?;
    let loader = inputs.iter().any(|p| p.joint_type == "skidSteer");
    let dig = sites.filter(|_| spec.digs != Some(false)).and_then(|(body, sites)| {
        let name = format!("{id}_{}", forge.bodies[body].name);
        let tris: Vec<[DVec3; 3]> = forge.bodies[body]
            .art
            .values()
            .flat_map(|mesh| {
                mesh.faces.iter().map(|face| face.map(|v| mesh.positions[v as usize]).map(|p| DVec3::from(p.map(f64::from))))
            })
            .collect();
        measure::measure(&name, &tris, sites, loader)
    });
    let built = forge.finish()?;
    Ok((
        built,
        ToolRow {
            id: id.to_owned(),
            pack: spec.pack.clone(),
            label,
            file: format!("fs/{}/{slug}.xml", spec.pack),
            root: format!("{id}_root"),
            inputs,
            outputs,
            joints,
            bucket,
            blade: leveler.is_some(),
            own: false,
        },
        dig,
    ))
}

type Rigged = (Vec<Port>, Vec<Port>, Vec<String>, Option<BucketRow>, Option<(usize, Sites)>);

/// The node the mod's `<leveler>` pushes soil from, on its moldboard. A
/// bucket levels too, and has a `<shovel>` as well.
fn leveler_node(path: &Path) -> Result<Option<String>> {
    let text = crate::store::text_of(path)?;
    let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
    Ok(doc.descendants().find(|n| n.has_tag_name("levelerNode")).and_then(|n| n.attribute("node")).map(str::to_owned))
}

fn rig(f: &mut Forge, id: &str, spec: &ToolSpec, leveler: Option<&str>) -> Result<Rigged> {
    let v = &f.loaded.vehicle;
    let inputs: Vec<(usize, NodeId)> =
        v.inputs.iter().enumerate().filter_map(|(i, j)| f.node(&j.node).ok().map(|n| (i, n))).collect();
    let &(_, input) = inputs.first().with_context(|| format!("{id}: no input attacher resolves"))?;
    let input_world = f.frame(input);
    let mut targets: Vec<NodeId> = v.attachers.iter().filter_map(|j| f.node(&j.node).ok()).collect();
    targets.extend(v.shovel_nodes.iter().filter_map(|n| f.node(n).ok()));

    let root = f.add_body("root", None, input_world);
    let mut b = Build {
        f,
        joints: Vec::new(),
        links: vec![Link { body: root, joint: None, pieces: Vec::new(), mass: None, parent: None }],
        home: HashMap::new(),
        targets,
        tips: Vec::new(),
    };
    let (mut joints, welds) = b.component_joints(input)?;
    let actors: Vec<NodeId> = joints.iter().map(|j| j.driven).collect();
    joints.extend(b.tool_joints(input, &actors, spec)?);
    // One grab function: a second has no control to work it.
    let grab = joints.iter().find(|j| j.kind == Kind::Grab).map(|j| j.group.clone());
    joints.retain(|j| j.kind != Kind::Grab || Some(&j.group) == grab.as_ref());
    if b.f.loaded.vehicle.subsoiler && grab.is_none() {
        joints.extend(b.fold_joints(input, spec.lift_range));
        if let Some([lo, hi]) = spec.lift_range {
            b.f.note("ripper", "ripper_lift", format!("{lo}..{hi} deg"), "the spec's `lift_range`, over the mod's fold stops");
        }
    }
    b.joints = joints;
    let names = b.joint_names();

    let input_root = root_of(b.f, input);
    for (i, name) in names.iter().enumerate() {
        b.claim_welds(&welds, input_root);
        b.add_joint_body(i, name);
    }
    b.claim_welds(&welds, input_root);
    b.followers();
    let blade = leveler.map(|node| b.blade_link(node)).transpose()?;
    let rams = b.rams()?;
    for ram in &rams {
        b.f.claimed.insert(ram.barrel);
        for &rod in &ram.rods {
            b.f.claimed.insert(rod);
        }
    }
    b.draw();
    if let Some(link) = blade {
        b.cut_soil(link)?;
    }
    b.shanks();
    b.distribute_mass(&welds, input_root, blade);
    b.couple(&names);
    for (index, ram) in rams.iter().enumerate() {
        b.emit_ram(ram, index);
    }

    let in_ports = b.input_sites(id, input_world, &inputs);
    let outputs = b.mount_sites(id, input_world)?;
    let kinds: Vec<Kind> = b.joints.iter().map(|j| j.kind).collect();
    let coupler: Vec<NodeId> =
        b.joints.iter().filter(|j| j.kind != Kind::Grab).map(|j| j.driven).collect();
    let v = &b.f.loaded.vehicle;
    let digs = v.has_shovel
        && !kinds.contains(&Kind::Grab)
        && v.tools.iter().all(|t| match t.motion {
            Some(Motion::Animation(_)) => false,
            // One no input works stays put (the LR636's bucket's clam,
            // shut but for the configuration that opens it).
            Some(Motion::Rotation { .. }) => t.control.is_none() || b.f.node(&t.node).is_ok_and(|n| coupler.contains(&n)),
            _ => true,
        });
    let found = if digs { b.bucket_sites(input_world, spec) } else { None };
    let (bucket, sites) = found.map_or((None, None), |(row, body, s)| (Some(row), Some((body, s))));
    b.actuators(&names, spec);
    b.ripper_figures(spec);

    let joint_names: Vec<String> = {
        let mut out: Vec<String> = names.iter().filter(|n| CONTRACT.contains(&n.as_str())).cloned().collect();
        out.sort();
        out.dedup();
        out
    };
    Ok((in_ports, outputs, joint_names, bucket, sites))
}

/// A component with no motion: its root, and its parent's.
type Weld = (NodeId, NodeId);

/// A ram whose two ends ride different links.
struct RamParts {
    barrel: NodeId,
    eye: NodeId,
    rods: Vec<NodeId>,
    target: usize,
}

impl Build<'_, '_> {
    fn owner(&self, node: NodeId) -> usize {
        let scene = &self.f.loaded.scene;
        let mut at = Some(node);
        while let Some(n) = at {
            if let Some(&link) = self.home.get(&n) {
                return link;
            }
            at = scene.node(n).parent;
        }
        0
    }

    fn claim(&mut self, node: NodeId, link: usize) {
        self.home.insert(node, link);
        self.f.claimed.insert(node);
    }

    fn kind_of(&self, rotation: &Rotation, nodes: &[NodeId]) -> Kind {
        if rotation.limits().is_none() {
            return Kind::Rotator;
        }
        let carries = self.targets.iter().any(|&t| nodes.iter().any(|&n| under(self.f, t, n)));
        if carries { Kind::Tilt } else { Kind::Grab }
    }

    /// The tool whose control also moves `tool`, and the rate it follows at.
    fn leader_of(&self, tool: &MovingTool) -> (String, Option<f64>) {
        for leader in &self.f.loaded.vehicle.tools {
            for (name, scale) in &leader.dependents {
                if *name == tool.node {
                    let lead = Rotation::of(leader).map(|r| r.speed).filter(|s| *s != 0.0);
                    let own = Rotation::of(tool).map(|r| r.speed).filter(|s| *s != 0.0);
                    return (leader.node.clone(), lead.zip(own).map(|(l, o)| scale * o / l));
                }
            }
        }
        (tool.node.clone(), None)
    }

    /// Hinges between FS components, parents first, and the welds
    /// `(child root, its parent's root)` where a joint states no motion.
    fn component_joints(&self, input: NodeId) -> Result<(Vec<Joint>, Vec<Weld>)> {
        let (v, scene) = (&self.f.loaded.vehicle, &self.f.loaded.scene);
        let home = root_of(self.f, input);
        let Some(start) = scene.roots.iter().position(|&r| r == home) else {
            return Ok((Vec::new(), Vec::new()));
        };
        let mut reached = vec![start];
        let mut pending: Vec<&ComponentJoint> = v.joints.iter().collect();
        let (mut joints, mut welds) = (Vec::new(), Vec::new());
        while let Some(at) =
            pending.iter().position(|j| reached.contains(&j.a) != reached.contains(&j.b))
        {
            let step = pending.remove(at);
            let (parent, child) = if reached.contains(&step.a) { (step.a, step.b) } else { (step.b, step.a) };
            reached.push(child);
            let (Some(&child_root), Some(&parent_root)) = (scene.roots.get(child), scene.roots.get(parent)) else {
                continue;
            };
            let mass = v.components.get(child).map(|c| c.mass);
            match self.driven_joint(step, child_root, parent_root, mass) {
                Some(joint) => joints.push(joint),
                None => welds.push((child_root, parent_root)),
            }
        }
        Ok((joints, welds))
    }

    fn driven_joint(
        &self,
        cj: &ComponentJoint,
        child_root: NodeId,
        parent_root: NodeId,
        mass: Option<f64>,
    ) -> Option<Joint> {
        let f = &*self.f;
        let v = &f.loaded.vehicle;
        let node = f.node(&cj.node).ok()?;
        let actor = cj.node_actor.as_deref().and_then(|a| f.node(a).ok());
        for driver in actor.into_iter().chain([node]) {
            let found = v.tools.iter().find_map(|t| {
                let rotation = Rotation::of(t)?;
                let tn = f.node(&t.node).ok()?;
                (tn == driver || (Some(driver) == actor && under(f, driver, tn))).then_some((t, rotation, tn))
            });
            if let Some((tool, rotation, tn)) = found {
                let (group, ratio) = self.leader_of(tool);
                return Some(Joint {
                    kind: self.kind_of(&rotation, &[child_root]),
                    node,
                    rotation,
                    driven: tn,
                    starts: vec![child_root],
                    parent_hint: parent_root,
                    group,
                    mass,
                    ratio,
                });
            }
        }
        for tool in &v.tools {
            let Some(Motion::Animation(name)) = &tool.motion else { continue };
            let Some(animation) = v.animations.get(name) else { continue };
            for part in &animation.parts {
                if f.node(&part.node).ok() != Some(node) {
                    continue;
                }
                let (Some(a), Some(b)) = (part.start_rot, part.end_rot) else { continue };
                let delta = (b - a).to_array();
                let moved: Vec<usize> = (0..3).filter(|&i| delta[i].abs() > 1e-6).collect();
                let [axis] = moved[..] else { continue };
                let rotation = Rotation {
                    axis,
                    min: Some(a[axis].to_radians()),
                    max: Some(b[axis].to_radians()),
                    start: 0.0,
                    speed: 0.0,
                    sign: 1.0,
                };
                return Some(Joint {
                    kind: Kind::Grab,
                    node,
                    rotation,
                    driven: f.loaded.scene.node(node).parent.unwrap_or(node),
                    starts: vec![child_root],
                    parent_hint: parent_root,
                    group: tool.node.clone(),
                    mass,
                    ratio: None,
                });
            }
        }
        None
    }

    /// Coupler joints inside one component: a driven tool that carries an
    /// output or the shovel; then the tool's own function.
    fn tool_joints(&self, input: NodeId, actors: &[NodeId], spec: &ToolSpec) -> Result<Vec<Joint>> {
        let f = &*self.f;
        let mut found: BTreeMap<&str, Joint> = BTreeMap::new();
        for tool in &f.loaded.vehicle.tools {
            let Some(mut rotation) = Rotation::of(tool) else { continue };
            let Ok(driven) = f.node(&tool.node) else { continue };
            let Ok(node) = f.node(tool.delayed.as_deref().unwrap_or(&tool.node)) else { continue };
            if actors.contains(&driven) || under(f, input, node) || under(f, input, driven) {
                continue;
            }
            if !self.targets.iter().any(|&t| under(f, t, node) || under(f, t, driven)) {
                continue;
            }
            let kind = if rotation.limits().is_some() { Kind::Tilt } else { Kind::Rotator };
            if found.contains_key(kind.name()) {
                continue;
            }
            if kind == Kind::Tilt
                && let Some(axis) = spec.tilt_axis {
                    rotation.axis = axis - 1;
                }
            let starts = if driven == node { vec![node] } else { vec![node, driven] };
            found.insert(
                kind.name(),
                Joint {
                    kind,
                    node,
                    rotation,
                    driven,
                    starts,
                    parent_hint: f.loaded.scene.node(node).parent.unwrap_or(node),
                    group: tool.node.clone(),
                    mass: None,
                    ratio: None,
                },
            );
        }
        let mut out: Vec<Joint> = found.into_values().collect();
        out.sort_by_key(|j| depth(f, j.node));
        out.extend(self.grab_joints(input, actors));
        Ok(out)
    }

    /// The first end-stopped, operator-controlled tool that carries no
    /// output, and the tools its control also moves.
    fn grab_joints(&self, input: NodeId, actors: &[NodeId]) -> Vec<Joint> {
        let f = &*self.f;
        let tools = &f.loaded.vehicle.tools;
        for leader in tools {
            let Some(rotation) = Rotation::of(leader) else { continue };
            if rotation.limits().is_none() || leader.control.is_none() {
                continue;
            }
            let (Ok(driven), Ok(node)) =
                (f.node(&leader.node), f.node(leader.delayed.as_deref().unwrap_or(&leader.node)))
            else {
                continue;
            };
            if actors.contains(&driven) || under(f, input, node) {
                continue;
            }
            if self.targets.iter().any(|&t| under(f, t, node) || under(f, t, driven)) {
                continue;
            }
            let mut members: Vec<(&MovingTool, Option<f64>)> = vec![(leader, None)];
            for (name, scale) in &leader.dependents {
                if let Some(t) = tools.iter().find(|t| t.node == *name && Rotation::of(t).is_some()) {
                    members.push((t, Some(*scale)));
                }
            }
            let mut out = Vec::new();
            for (tool, scale) in members {
                let Some(own) = Rotation::of(tool) else { continue };
                let (Ok(d), Ok(n)) = (f.node(&tool.node), f.node(tool.delayed.as_deref().unwrap_or(&tool.node)))
                else {
                    continue;
                };
                let ratio = scale.filter(|_| own.speed != 0.0 && rotation.speed != 0.0).map(|s| s * own.speed / rotation.speed);
                out.push(Joint {
                    kind: Kind::Grab,
                    node: n,
                    rotation: own,
                    driven: d,
                    starts: if d == n { vec![n] } else { vec![n, d] },
                    parent_hint: f.loaded.scene.node(n).parent.unwrap_or(n),
                    group: leader.node.clone(),
                    mass: None,
                    ratio,
                });
            }
            return out;
        }
        Vec::new()
    }

    /// A subsoiler's frame and shanks as its fold animation turns them: each
    /// part turning about one axis a joint, the outermost leading and `+`
    /// raising the shanks, the parts nested in it following at their share
    /// of its turn, as a parallelogram ripper's shank beam keeps its pitch.
    fn fold_joints(&self, input: NodeId, range: Option<[f64; 2]>) -> Vec<Joint> {
        let f = &*self.f;
        let v = &f.loaded.vehicle;
        for name in &v.folding {
            let Some(animation) = v.animations.get(name) else { continue };
            let mut turns: Vec<(NodeId, Rotation)> = animation
                .parts
                .iter()
                .filter_map(|part| {
                    let node = f.node(&part.node).ok()?;
                    if under(f, input, node) {
                        return None;
                    }
                    let (a, b) = (part.start_rot?, part.end_rot?);
                    let delta = (b - a).to_array();
                    let moved: Vec<usize> = (0..3).filter(|&i| delta[i].abs() > 1e-6).collect();
                    let [axis] = moved[..] else { return None };
                    let time = (part.end_time - part.start_time).max(1e-3);
                    Some((
                        node,
                        Rotation {
                            axis,
                            min: Some(a[axis].to_radians()),
                            max: Some(b[axis].to_radians()),
                            start: f.loaded.scene.node(node).rotation[axis].to_radians(),
                            speed: delta[axis].to_radians() / time,
                            sign: 1.0,
                        },
                    ))
                })
                .collect();
            if turns.is_empty() {
                continue;
            }
            turns.sort_by_key(|(n, _)| depth(f, *n));
            let lead = turns[0].1.speed;
            if lead.abs() < 1e-9 {
                continue;
            }
            // The spec's stops for the leader; each part nested in it stops
            // where its share of the leader's travel takes it from the pose
            // it is drawn in, as the joint coupling it holds it: its own
            // keyframes, out of step with the leader's pose as a mod draws
            // it, held the D375A's shank short of half its depth.
            if let Some([lo, hi]) = range {
                (turns[0].1.min, turns[0].1.max) = (Some(lo.to_radians()), Some(hi.to_radians()));
            }
            let l = turns[0].1;
            for (_, r) in turns.iter_mut().skip(1) {
                let (share, start) = (r.speed / lead, r.start);
                let at = |end: Option<f64>| end.map(|e| start + share * (e - l.start));
                (r.min, r.max) = (at(l.min), at(l.max));
            }
            // Which way the deepest part's tips (its points furthest from
            // the leader's pin: built carried, its lowest are the beam's)
            // go as the leader turns toward its end: up is `+`.
            let pin = f.pos(turns[0].0);
            let low = f
                .points(turns[turns.len() - 1].0, &[])
                .into_iter()
                .max_by(|a, b| (*a - pin).length_squared().total_cmp(&(*b - pin).length_squared()))
                .unwrap_or_default();
            let rise: f64 = turns
                .iter()
                .map(|(n, r)| {
                    let axis = f.frame(*n).rot * r.unit();
                    r.speed / lead * axis.cross(low - f.pos(*n)).z
                })
                .sum();
            let flip = rise < 0.0;
            return turns
                .into_iter()
                .enumerate()
                .map(|(k, (node, rotation))| Joint {
                    kind: Kind::Ripper,
                    node,
                    rotation: if k == 0 && flip { rotation.reversed() } else { rotation },
                    driven: node,
                    starts: vec![node],
                    parent_hint: f.loaded.scene.node(node).parent.unwrap_or(node),
                    group: name.clone(),
                    mass: None,
                    ratio: (k > 0).then(|| rotation.speed / lead * if flip { -1.0 } else { 1.0 }),
                })
                .collect();
        }
        Vec::new()
    }

    /// A ripper's shanks: on the body its fold animation turns last
    /// ([`shanks`]).
    fn shanks(&mut self) {
        let Some(last) = self.joints.iter().rposition(|j| j.kind == Kind::Ripper) else { return };
        let Some(link) = self.links.iter().position(|l| l.joint == Some(last)) else { return };
        let points: Vec<DVec3> = self.links[link]
            .pieces
            .iter()
            .flat_map(|p| self.f.pieces[p.piece].positions.iter().copied())
            .collect();
        let input = self.f.bodies[self.links[0].body].world.pos;
        let work = self.f.to_drawn(self.joints[last].node);
        let tips = shanks(self.f, self.links[link].body, &points, input, work);
        self.tips.extend(tips);
    }

    /// How far a ripper's tips stand from its frame's pin, m.
    fn shank_lever(&self, joint: &Joint) -> f64 {
        let axis = (self.f.frame(joint.driven).rot * joint.rotation.unit()).normalize();
        let pin = self.f.pos(joint.node);
        let n = self.tips.len().max(1) as f64;
        self.tips
            .iter()
            .map(|t| {
                let d = *t - pin;
                (d - axis * d.dot(axis)).length()
            })
            .sum::<f64>()
            / n
    }

    /// A ripper's published figures into its `<custom>`, for the doctor.
    fn ripper_figures(&mut self, spec: &ToolSpec) {
        if self.tips.is_empty() {
            return;
        }
        let p = spec.published.unwrap_or_default();
        for (name, value) in [("ripper.penetration", p.penetration), ("ripper.clearance", p.clearance)] {
            if let Some(v) = value {
                self.f.custom.push(El::new("numeric").with("name", name).with("data", format!("{v:.4}")));
            }
        }
    }

    /// Contract names for the first of each kind, numbered after. A grab's
    /// rotator is `head_rotator`, so it can hang below a tilt-rotator.
    fn joint_names(&self) -> Vec<String> {
        let grabs = self.joints.iter().any(|j| j.kind == Kind::Grab);
        let mut taken: Vec<String> = Vec::new();
        self.joints
            .iter()
            .map(|j| {
                let kind = if grabs && j.kind == Kind::Rotator { "head_rotator" } else { j.kind.name() };
                let (mut name, mut n) = (kind.to_owned(), 1);
                while taken.contains(&name) {
                    n += 1;
                    name = format!("{kind}_{n}");
                }
                taken.push(name.clone());
                name
            })
            .collect()
    }

    fn claim_welds(&mut self, welds: &[(NodeId, NodeId)], input_root: NodeId) {
        for &(child, parent) in welds {
            if !self.home.contains_key(&child) && (parent == input_root || self.home.contains_key(&parent)) {
                let link = self.owner(parent);
                self.claim(child, link);
            }
        }
    }

    fn add_joint_body(&mut self, index: usize, name: &str) {
        let joint = self.joints[index].clone();
        let parent = self.owner(joint.parent_hint);
        let world = self.f.frame(joint.node);
        let label = if ["tilt", "rotator", "head_rotator", "ripper_lift"].contains(&name) {
            format!("{}_link", joint.kind.name())
        } else {
            format!("{name}_link")
        };
        let parent_body = self.links[parent].body;
        let body = self.f.add_body(&label, Some(parent_body), world);
        let axis = world
            .local_dir(self.f.frame(joint.driven).rot * joint.rotation.unit())
            .normalize();
        let plant = match joint.kind {
            Kind::Rotator => ROTATOR,
            Kind::Ripper => RIPPER,
            _ => TILT,
        };
        let el = hinge_joint(name, axis, plant);
        let el = match joint.rotation.limits() {
            Some([lo, hi]) => limited(el, lo, hi),
            None => el.with("limited", "false"),
        };
        self.f.bodies[body].items.push(el);
        let link = self.links.len();
        self.links.push(Link { body, joint: Some(index), pieces: Vec::new(), mass: joint.mass, parent: Some(parent) });
        for start in joint.starts {
            self.claim(start, link);
        }
    }

    /// A non-ram part that aims at another joint's body, pivoting where it
    /// does, rides that body.
    fn followers(&mut self) {
        let parts: Vec<_> = self
            .f
            .loaded
            .vehicle
            .parts
            .iter()
            .filter(|p| p.rods.is_empty())
            .filter_map(|p| {
                let node = self.f.node(&p.node).ok()?;
                let eye = self.f.node(p.reference_point.as_deref()?).ok()?;
                Some((node, eye, p.limited_axis))
            })
            .collect();
        for (node, eye, limited_axis) in parts {
            if self.home.contains_key(&node) {
                continue;
            }
            let (here, there) = (self.owner(node), self.owner(eye));
            let Some(index) = self.links[there].joint else { continue };
            if here != there && self.shares_pivot(node, limited_axis, index) {
                self.claim(node, there);
            }
        }
    }

    /// The link that turns the moldboard `leveler` is on, its body `blade`.
    fn blade_link(&mut self, leveler: &str) -> Result<usize> {
        let link = self.owner(self.f.node(leveler)?);
        anyhow::ensure!(link != 0, "{}: a blade on no joint of its own has no body to cut with", self.f.machine.name);
        let body = &mut self.f.bodies[self.links[link].body];
        // The soil reads a blade in its body's axes: x forward, z up.
        anyhow::ensure!(
            body.world.rot.angle_between(glam::DQuat::IDENTITY) < 0.01,
            "{}: its blade turns on a joint whose frame is not square to it",
            self.f.machine.name
        );
        "blade".clone_into(&mut body.name);
        Ok(link)
    }

    /// The blade's edge sites and soil plates, off the face its art draws.
    fn cut_soil(&mut self, link: usize) -> Result<()> {
        let body = self.links[link].body;
        let tris = plates::triangles(self.f, body);
        let map = plates::depth_map(&tris, plates::MAP_CELL).with_context(|| format!("{}: its blade draws nothing", self.f.machine.name))?;
        let points = || tris.iter().flatten();
        let z0 = map.origin[1];
        let half = points().map(|p| p.y.abs()).fold(0.0, f64::max);
        let x = points().filter(|p| p.z < z0 + EDGE_BAND).map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
        // How far its face leans back over its first 20 cm.
        let row = ((0.2 / map.cell) as usize).min(map.size[1] - 1);
        let mut face: Vec<f64> = (0..map.size[0]).filter_map(|i| map.at(i, row)).collect();
        face.sort_by(f64::total_cmp);
        let up = face.get(face.len() / 2).copied().unwrap_or(x);
        let rise = map.centre(0, row)[1] - z0;
        crate::blade::mark_edge(self.f, body, DVec3::new(x, half, z0), (x - up).atan2(rise));
        let placed = plates::place(self.f, body);
        anyhow::ensure!(placed > 0, "{}: its blade shows no face from the front", self.f.machine.name);
        Ok(())
    }

    fn shares_pivot(&self, node: NodeId, limited_axis: Option<usize>, joint: usize) -> bool {
        let j = &self.joints[joint];
        let offset = self.f.pos(node) - self.f.pos(j.node);
        if offset.length() < FOLLOWER_PIVOT {
            return true;
        }
        let Some(axis_index) = limited_axis else { return false };
        let axis = (self.f.frame(j.driven).rot * j.rotation.unit()).normalize();
        let parent = self.f.loaded.scene.node(node).parent.unwrap_or(node);
        let own = (self.f.frame(parent).rot * z_up([DVec3::X, DVec3::Y, DVec3::Z][axis_index])).normalize();
        if axis.dot(own).abs() < 0.99 {
            return false;
        }
        (offset - axis * offset.dot(axis)).length() < FOLLOWER_PIVOT
    }

    fn rams(&self) -> Result<Vec<RamParts>> {
        let mut out = Vec::new();
        if self.links.len() < 2 {
            return Ok(out);
        }
        for part in &self.f.loaded.vehicle.parts {
            if part.rods.is_empty() {
                continue;
            }
            let Some(reference) = &part.reference_point else { continue };
            let (Ok(barrel), Ok(eye)) = (self.f.node(&part.node), self.f.node(reference)) else { continue };
            let target = self.owner(eye);
            if target == self.owner(barrel) || self.links[target].joint.is_none() {
                continue;
            }
            let rods = part.rods.iter().filter_map(|r| self.f.node(&r.node).ok()).collect();
            out.push(RamParts { barrel, eye, rods, target });
        }
        Ok(out)
    }

    /// Each link's art, from every node it starts at.
    fn draw(&mut self) {
        let roots = self.f.loaded.scene.roots.clone();
        for i in 0..self.links.len() {
            let starts: Vec<NodeId> = if i == 0 {
                roots.iter().copied().filter(|r| !self.home.contains_key(r)).collect()
            } else {
                self.home.iter().filter(|(_, l)| **l == i).map(|(n, _)| *n).collect()
            };
            let body = self.links[i].body;
            let frame = self.f.bodies[body].world;
            let mut pieces = Vec::new();
            for start in starts {
                pieces.extend(self.f.collect(start, frame, false));
            }
            self.f.dress(body, &pieces, "exc_bucket");
            self.links[i].pieces = pieces;
        }
    }

    fn volume(&self, link: usize) -> f64 {
        let pieces = &self.links[link].pieces;
        if pieces.is_empty() {
            return 0.0;
        }
        let (lo, hi) = mass_box(pieces);
        let d = (hi - lo).max(DVec3::ZERO);
        d.x * d.y * d.z
    }

    fn component_mass(&self, root: NodeId) -> Option<f64> {
        let (v, scene) = (&self.f.loaded.vehicle, &self.f.loaded.scene);
        let index = scene.roots.iter().position(|&r| r == root)?;
        v.components.get(index).map(|c| c.mass)
    }

    /// FS component masses onto the bodies, summing to the tool's total: a
    /// component's body carries its mass, a link inside one is carved from
    /// it by volume, a welded component adds to its carrier, one component
    /// split by coupler joints shares evenly, the root keeps the rest. A
    /// root that draws nothing weighs nothing beside its `blade`: the mod
    /// splits the weight between two components where there is one steel.
    fn distribute_mass(&mut self, welds: &[(NodeId, NodeId)], home: NodeId, blade: Option<usize>) {
        let total: f64 = self.f.loaded.vehicle.components.iter().map(|c| c.mass).sum();
        let plain: Vec<usize> = (1..self.links.len()).filter(|&l| self.links[l].mass.is_none()).collect();
        if plain.len() < self.links.len() - 1 {
            self.carve(&plain, self.component_mass(home).unwrap_or(0.0));
        }
        let shared: Vec<usize> = plain.iter().copied().filter(|&l| self.links[l].mass.is_none()).collect();
        let share = total.max(1.0) / shared.len().max(1) as f64;
        for &(child, _) in welds {
            let carrier = self.home.get(&child).copied();
            if let (Some(c), Some(mass)) = (carrier.filter(|&c| c != 0), self.component_mass(child))
                && let Some(m) = &mut self.links[c].mass {
                    *m += mass;
                }
        }
        let mut placed = 0.0;
        for l in 1..self.links.len() {
            let body = self.links[l].body;
            let is_shared = shared.contains(&l);
            let inertial = match self.links[l].mass {
                Some(mass) if !self.links[l].pieces.is_empty() && !is_shared => {
                    let (lo, hi) = mass_box(&self.links[l].pieces);
                    placed += mass.max(1.0);
                    Inertial::solid_box(mass.max(1.0), lo, hi)
                }
                own => {
                    let half = if self.f.bodies[body].name == "tilt_link" { TILT_HALF } else { ROTATOR_HALF };
                    let mass = if is_shared { share } else { own.unwrap_or(0.0) }.max(1.0);
                    placed += mass;
                    Inertial::solid_box(mass, -half, half)
                }
            };
            self.f.bodies[body].inertial = Some(inertial);
        }
        let mut rest = total - placed;
        let root = self.links[0].body;
        if let Some(link) = blade.filter(|_| self.links[0].pieces.is_empty() && rest > 1.0) {
            let body = self.links[link].body;
            let (lo, hi) = mass_box(&self.links[link].pieces);
            let own = self.f.bodies[body].inertial.map_or(0.0, |i| i.mass);
            self.f.bodies[body].inertial = Some(Inertial::solid_box(own + rest, lo, hi));
            rest = 0.0;
        }
        self.f.bodies[root].inertial = Some(if rest <= 1.0 {
            Inertial { pos: DVec3::ZERO, mass: 1e-6, diagonal: DVec3::splat(1e-8) }
        } else if self.links[0].pieces.is_empty() {
            Inertial::solid_box(rest, -ROTATOR_HALF, ROTATOR_HALF)
        } else {
            let (lo, hi) = mass_box(&self.links[0].pieces);
            Inertial::solid_box(rest, lo, hi)
        });
    }

    fn carve(&mut self, plain: &[usize], root_mass: f64) {
        let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &link in plain {
            let mut owner = self.links[link].parent;
            while let Some(o) = owner {
                if o == 0 || self.links[o].mass.is_some() {
                    break;
                }
                owner = self.links[o].parent;
            }
            groups.entry(owner.unwrap_or(0)).or_default().push(link);
        }
        for (owner, carved) in groups {
            let mass = if owner == 0 { root_mass } else { self.links[owner].mass.unwrap_or(0.0) };
            let members: Vec<usize> = std::iter::once(owner).chain(carved).collect();
            let volumes: Vec<f64> = members.iter().map(|&m| self.volume(m)).collect();
            let sum: f64 = volumes.iter().sum();
            for (&member, volume) in members.iter().zip(&volumes) {
                if member != 0 {
                    let part = if sum > 1e-9 { volume / sum } else { 1.0 / members.len() as f64 };
                    self.links[member].mass = Some(mass * part);
                }
            }
        }
    }

    /// Every joint of one function follows its first: FS plays them as one.
    fn couple(&mut self, names: &[String]) {
        let mut firsts: HashMap<String, usize> = HashMap::new();
        for i in 0..self.joints.len() {
            let joint = &self.joints[i];
            if joint.group.is_empty() {
                continue;
            }
            let leader = *firsts.entry(joint.group.clone()).or_insert(i);
            if leader == i {
                continue;
            }
            let ratio = joint.ratio.unwrap_or_else(|| {
                let base = self.joints[leader].rotation.sweep();
                if base.abs() > 1e-9 { joint.rotation.sweep() / base } else { 1.0 }
            });
            self.f.equality.push(
                El::new("joint")
                    .with("name", format!("{}_follow", names[i]))
                    .with("joint1", names[i].clone())
                    .with("joint2", names[leader].clone())
                    .with("polycoef", format!("0 {ratio:.6} 0 0 0"))
                    .with("solref", "0.004 1")
                    .with("solimp", "0.9 0.95 0.01"),
            );
        }
    }

    /// A ram that must never hold the tool back: a weightless barrel on a
    /// ball, a free rod, its tip `<connect>`ed to the eye.
    fn emit_ram(&mut self, ram: &RamParts, index: usize) {
        let parent = self.f.loaded.scene.node(ram.barrel).parent.unwrap_or(ram.barrel);
        let base = self.links[self.owner(parent)].body;
        let origin = self.f.pos(ram.barrel);
        let eye = self.f.pos(ram.eye);
        let rest = (eye - origin).length();
        if rest < 1e-4 {
            return;
        }
        let base_world = self.f.bodies[base].world;
        let aim = base_world.local_dir(eye - origin);
        let world = Frame { rot: (base_world.rot * along(aim, DVec3::Y)).normalize(), pos: origin };
        let tiny = |x: f64| Inertial { pos: DVec3::X * x, mass: 1e-6, diagonal: DVec3::splat(1e-8) };
        let name = format!("ram{index}");
        let barrel = self.f.add_body(&name, Some(base), world);
        self.f.bodies[barrel].inertial = Some(tiny(rest * 0.27));
        self.f.bodies[barrel].items.push(
            El::new("joint")
                .with("name", format!("{name}_pivot"))
                .with("type", "ball")
                .with("damping", "20")
                .with("armature", "0.2"),
        );
        let pieces = {
            self.f.claimed.remove(&ram.barrel);
            let p = self.f.collect(ram.barrel, world, false);
            self.f.claimed.insert(ram.barrel);
            p
        };
        self.f.dress(barrel, &pieces, "exc_ram_barrel");
        let rod = self.f.add_body(&format!("{name}_rod"), Some(barrel), world);
        self.f.bodies[rod].inertial = Some(tiny(rest * 0.65));
        self.f.bodies[rod].items.push(
            El::new("joint")
                .with("name", format!("{name}_slide"))
                .with("type", "slide")
                .with("axis", "1 0 0")
                .with("limited", "false")
                .with("damping", "50")
                .with("armature", "2"),
        );
        for &node in &ram.rods {
            self.f.claimed.remove(&node);
            let pieces = self.f.collect(node, world, false);
            self.f.claimed.insert(node);
            self.f.dress(rod, &pieces, "exc_ram_rod");
        }
        self.f.bodies[rod].items.push(site(&format!("{name}_tip"), DVec3::X * rest, 3, 0.015));
        let target = self.links[ram.target].body;
        let at = self.f.bodies[target].world.local_point(eye);
        self.f.bodies[target].items.push(site(&format!("{name}_target"), at, 3, 0.015));
        self.f.equality.push(
            El::new("connect")
                .with("name", format!("{name}_connect"))
                .with("site1", format!("{name}_tip"))
                .with("site2", format!("{name}_target"))
                .with("solref", "0.004 1")
                .with("solimp", "0.9 0.95 0.01"),
        );
    }

    fn input_sites(&mut self, id: &str, input_world: Frame, inputs: &[(usize, NodeId)]) -> Vec<Port> {
        let mut seen: HashMap<String, usize> = HashMap::new();
        let root = self.links[0].body;
        let mut out = Vec::new();
        for &(index, node) in inputs {
            let joint = &self.f.loaded.vehicle.inputs[index];
            let base = format!("input_{}", type_slug(&joint.joint_type));
            let count = seen.entry(base.clone()).or_insert(0);
            *count += 1;
            let name = if *count == 1 { base } else { format!("{base}_{count}") };
            let port = Port {
                joint_type: joint.joint_type.clone(),
                sub_types: joint.sub_types.clone(),
                site: format!("{id}_{name}"),
                tips: true,
            };
            let relative = input_world.relative(self.f.frame(node));
            self.f.bodies[root].items.push(
                site(&name, relative.pos, HIDDEN, 0.04)
                    .with("rgba", "1 0.5 0 0.5")
                    .with("quat", quat(relative.rot)),
            );
            out.push(port);
        }
        out
    }

    fn mount_sites(&mut self, id: &str, input_world: Frame) -> Result<Vec<Port>> {
        let attachers: Vec<_> = self.f.loaded.vehicle.attachers.clone();
        let mut placed: Vec<(Port, String, usize, DVec3)> = Vec::new();
        for joint in attachers {
            let Ok(node) = self.f.node(&joint.node) else { continue };
            let owner = self.owner(node);
            let world = self.f.frame(node);
            if let Some(twin) = placed.iter_mut().find(|(p, _, o, at)| {
                p.joint_type == joint.joint_type && *o == owner && (*at - world.pos).length() < MOUNT_MERGE
            }) {
                twin.0.sub_types.extend(joint.sub_types.iter().cloned());
                twin.0.sub_types.sort();
                twin.0.sub_types.dedup();
                continue;
            }
            let base = format!("mount_{}", type_slug(&joint.joint_type));
            let count = placed.iter().filter(|(_, b, ..)| *b == base).count();
            let name = if count == 0 { base.clone() } else { format!("{base}_{}", count + 1) };
            let body = self.links[owner].body;
            let frame = self.f.bodies[body].world;
            let relative = frame.relative(world);
            self.f.bodies[body].items.push(
                site(&name, relative.pos, HIDDEN, 0.05)
                    .with("rgba", "0 0.5 1 0.5")
                    .with("quat", quat(relative.rot)),
            );
            self.fallback_tips(body, world, input_world, &name);
            let port = Port {
                joint_type: joint.joint_type.clone(),
                sub_types: joint.sub_types.clone(),
                site: format!("{id}_{name}"),
                tips: true,
            };
            placed.push((port, base, owner, world.pos));
        }
        Ok(placed.into_iter().map(|p| p.0).collect())
    }

    /// J at the bare output, heel back toward this tool's own input.
    fn fallback_tips(&mut self, body: usize, mount: Frame, input_world: Frame, name: &str) {
        let frame = self.f.bodies[body].world;
        let j = frame.local_point(mount.pos);
        let lateral = frame.local_dir(mount.rot * DVec3::Y);
        let toward = frame.local_dir(input_world.pos - mount.pos);
        let up = (toward - lateral * toward.dot(lateral)).try_normalize();
        let up = up.unwrap_or_else(|| frame.local_dir(mount.rot * DVec3::Z));
        let z = j + up * FALLBACK_HEEL;
        let half = lateral * FALLBACK_HALF_WIDTH;
        self.tip_sites(body, &format!("{name}_"), j, z, j + half, j - half);
    }

    fn tip_sites(&mut self, body: usize, prefix: &str, j: DVec3, z: DVec3, jl: DVec3, jr: DVec3) {
        let pin = (jr - jl).normalize_or_zero();
        let heel = z - j;
        let items = &mut self.f.bodies[body].items;
        items.push(site(&format!("{prefix}tool_tip_j"), j, HIDDEN, 0.05).with("rgba", "0 0.8 0 0.3"));
        items.push(
            site(&format!("{prefix}attachment_j"), j, HIDDEN, 0.08)
                .with("xyaxes", format!("{} {}", v3(pin), v3(heel)))
                .with("rgba", "1 0 1 0.5"),
        );
        items.push(site(&format!("{prefix}tool_tip_z"), z, HIDDEN, 0.05).with("rgba", "0 1 0 0.3"));
        items.push(site(&format!("{prefix}tool_tip_j_l"), jl, HIDDEN, 0.05).with("rgba", "0 0.8 0 0.3"));
        items.push(site(&format!("{prefix}tool_tip_j_r"), jr, HIDDEN, 0.05).with("rgba", "0 0.8 0 0.3"));
    }

    fn bucket_sites(&mut self, input_world: Frame, spec: &ToolSpec) -> Option<(BucketRow, usize, Sites)> {
        let shovel = self
            .targets
            .iter()
            .copied()
            .find(|&t| self.f.loaded.scene.node(t).name.to_lowercase().starts_with("shovel"));
        let owner = shovel.map_or(self.links.len() - 1, |s| self.owner(s));
        let (tip, source) = match spec.tip {
            Some(tip) => (tip, "measured"),
            None => {
                let points: Vec<DVec3> = self.links[owner]
                    .pieces
                    .iter()
                    .flat_map(|p| {
                        let piece = &self.f.pieces[p.piece];
                        piece.positions.iter().map(|v| input_world.local_point(*v))
                    })
                    .collect();
                (tips::estimate(&points)?, "mesh")
            }
        };
        let body = self.links[owner].body;
        let frame = self.f.bodies[body].world;
        let local = |p: DVec3| frame.local_point(input_world.point(p));
        let (j, z, jl, jr) = (local(tip.j()), local(tip.heel()), local(tip.left()), local(tip.right()));
        self.tip_sites(body, "", j, z, jl, jr);
        let row = BucketRow { source: source.to_owned(), width: (tip.width() * 1e4).round() / 1e4 };
        Some((row, body, Sites { j, jl, jr }))
    }

    fn actuators(&mut self, names: &[String], spec: &ToolSpec) {
        let figures = spec.published.unwrap_or_default();
        let weight = self.f.loaded.vehicle.components.iter().map(|c| c.mass).sum::<f64>() * 9.81;
        for (joint, name) in self.joints.iter().zip(names) {
            match name.as_str() {
                "ripper_lift" => {
                    let [lo, hi] = joint.rotation.limits().unwrap_or([-0.3, 0.3]);
                    let lever = self.shank_lever(joint).max(0.3);
                    let fallback = RIPPER_PRESS_WEIGHTS * weight;
                    let press = figures.penetration_force.map_or(fallback, |k| k * 1000.0) * lever;
                    let pry = figures.pryout_force.map_or(fallback, |k| k * 1000.0) * lever;
                    let rate = joint.rotation.speed.abs().max(0.05);
                    self.f.note(
                        "ripper",
                        "function.ripper_lift",
                        format!("{:.0} kN m down, {:.0} up, {rate:.3} rad/s", press / 1e3, pry / 1e3),
                        format!("its tips {lever:.2} m from the frame's pin; the published forces, else {RIPPER_PRESS_WEIGHTS} of its weight; its fold animation's time"),
                    );
                    self.f.actuator.push(
                        El::new("intvelocity")
                            .with("name", "function.ripper_lift")
                            .with("joint", name.clone())
                            .with("ctrlrange", format!("{:.5} {rate:.5}", -rate))
                            .with("actrange", format!("{lo:.5} {hi:.5}"))
                            .with("kp", format!("{:.4e}", press.max(pry) / RIPPER_GIVE))
                            .with("kv", "0")
                            .with("forcerange", format!("{:.0} {:.0}", -press, pry)),
                    );
                }
                "rotator" | "head_rotator" => self.f.actuator.push(
                    El::new("velocity")
                        .with("name", format!("function.{name}"))
                        .with("joint", name.clone())
                        .with("kv", "150000")
                        .with("ctrlrange", "-1 1")
                        .with("forcerange", "-30000 30000"),
                ),
                "tilt" | "grab" => {
                    let [lo, hi] = joint.rotation.limits().unwrap_or([-0.61, 0.61]);
                    let actuator = if name == "tilt" { "function.coupler_tilt".to_owned() } else { format!("function.{name}") };
                    // What full lever turns a grab at is the mod's to say.
                    let stated = joint.rotation.speed.abs();
                    let rate = if name == "grab" && stated > 0.01 { stated } else { 1.0 };
                    self.f.actuator.push(
                        El::new("intvelocity")
                            .with("name", actuator)
                            .with("joint", name.clone())
                            .with("ctrlrange", format!("{:.5} {rate:.5}", -rate))
                            .with("actrange", format!("{lo:.5} {hi:.5}"))
                            .with("kp", "1.2e7")
                            .with("kv", "0")
                            .with("forcerange", "-200000 200000"),
                    );
                }
                _ => {}
            }
        }
    }
}

/// A ripper's shanks on `body`, its art's `points` (world): each group of
/// points near the lowest standing apart across the others is a shank, its
/// tip their lowest. Each is a `ripper.shank_<n>` box site, x forward toward
/// `input` (where the ripper hangs), z up the shank from the tip, as long as
/// down from the beam's underside, as wide as the shank's tip. Its tips,
/// world.
///
/// `work` is the move, world, that takes the ripper from the pose
/// it is built in back to the pose its mod draws it in: the shanks are read
/// there, their tips lowest, and turned back with it. Built carried
/// ([`crate::ripper::carry`]), the lowest of its art was the frame's.
pub(crate) fn shanks(f: &mut Forge, body: usize, points: &[DVec3], input: DVec3, work: Frame) -> Vec<DVec3> {
    let points: Vec<DVec3> = points.iter().map(|&p| work.point(p)).collect();
    let points = &points[..];
    let back = |p: DVec3| work.inverse().point(p);
    let turn = work.rot;
    let mut tips = Vec::new();
    let Some(low) = points.iter().map(|p| p.z).reduce(f64::min) else { return tips };
    let mut band: Vec<DVec3> = points.iter().copied().filter(|p| p.z < low + SHANK_TIP_BAND).collect();
    band.sort_by(|a, b| b.y.total_cmp(&a.y));
    let mut groups: Vec<Vec<DVec3>> = Vec::new();
    for p in band {
        match groups.last_mut() {
            Some(g) if g.last().is_some_and(|q| q.y - p.y < SHANK_GAP) => g.push(p),
            _ => groups.push(vec![p]),
        }
    }
    let spans: Vec<(f64, f64)> = groups
        .iter()
        .map(|g| {
            let (lo, hi) = g.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.y), b.max(p.y)));
            ((lo + hi) / 2.0, (hi - lo) / 2.0)
        })
        .collect();
    // The beam's underside: the lowest of what stands clear of every shank.
    let beam = points
        .iter()
        .filter(|p| spans.iter().all(|(y, half)| (p.y - y).abs() > half + SHANK_GAP))
        .map(|p| p.z)
        .reduce(f64::min);
    let frame = f.bodies[body].world;
    for (k, (g, &(y, half))) in groups.iter().zip(&spans).enumerate() {
        let tip_z = g.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        let foot: Vec<DVec3> = g.iter().copied().filter(|p| p.z < tip_z + 0.03).collect();
        let tip = foot.iter().copied().sum::<DVec3>() / foot.len().max(1) as f64;
        let tip = DVec3::new(tip.x, y, tip_z);
        let upper: Vec<DVec3> = points
            .iter()
            .copied()
            .filter(|p| (p.y - y).abs() <= half + 0.03 && p.z > tip_z + 0.2 && p.z < tip_z + 0.6)
            .collect();
        let up = if upper.is_empty() {
            DVec3::Z
        } else {
            (upper.iter().copied().sum::<DVec3>() / upper.len() as f64 - tip).normalize_or(DVec3::Z)
        };
        // Up to the beam's underside, or as far up as the shank's own
        // stretch of the body reaches, whichever is longer: a giant
        // ripper's shank stands through its beam.
        let reach = points
            .iter()
            .filter(|p| (p.y - y).abs() <= half + 0.03)
            .map(|p| (*p - tip).dot(up))
            .fold(0.0, f64::max);
        let under_beam = beam.map_or(SHANK_LENGTH, |z| (z - tip_z) / up.z.max(0.3));
        let length = under_beam.max(reach).clamp(0.3, 3.0);
        let ahead = DVec3::X * (input.x - tip.x).signum();
        let x = (ahead - up * ahead.dot(up)).normalize_or(DVec3::X);
        let across = up.cross(x);
        let (lo, hi) = g.iter().filter(|p| p.z < tip_z + 0.1).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.x), b.max(p.x)));
        let thick = ((hi - lo) / 2.0).clamp(0.03, 0.3);
        let centre = back(tip + up * (length / 2.0));
        let (lx, ly) = (frame.local_dir(turn.inverse() * x), frame.local_dir(turn.inverse() * across));
        let tip = back(tip);
        let name = format!("ripper.shank_{}", k + 1);
        f.bodies[body].items.push(
            El::new("site")
                .with("name", name.clone())
                .with("type", "box")
                .with("pos", v3(frame.local_point(centre)))
                .with("xyaxes", format!("{} {}", v3(lx), v3(ly)))
                .with("size", format!("{thick:.4} {:.4} {:.4}", half.max(0.03), length / 2.0))
                .with("group", HIDDEN.to_string())
                .with("rgba", "1 0.3 0 0.4"),
        );
        f.note("ripper", &name, format!("tip ({:.3}, {:.3}, {:.3}), {:.0} mm wide, {length:.2} m long", tip.x, tip.y, tip.z, 2e3 * half), "the lowest points of the body its fold animation turns last");
        tips.push(tip);
    }
    tips
}

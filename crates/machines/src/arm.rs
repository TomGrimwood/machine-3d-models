//! An excavator's arm as its mod rigs it: the `<movingTool>`s from the swing to
//! the tool's attacher are its links, the two-bar `<movingPart>` its dogbone
//! and coupler, and the `<movingPart>`s with a rod its rams.

use std::collections::BTreeMap;

use anyhow::{Context, Result, bail};
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::vehicle::{Motion, MovingTool};
use i3d_to_mjcf::math::affine_z_up;
use i3d_to_mjcf::{Loaded, Scene};

use crate::{Link, Machine, Ram};

/// Body, joint and IMU of each link down a two-piece and a one-piece boom.
const TWO_PIECE: [(&str, &str, Option<&str>); 5] = [
    ("slew", "function.swing", Some("imu_cab")),
    ("boom_lower", "function.boom", Some("imu_boom_lower")),
    ("boom", "function.knuckle", Some("imu_boom")),
    ("stick", "function.stick", Some("imu_stick")),
    ("bucket", "function.curl", None),
];
const ONE_PIECE: [(&str, &str, Option<&str>); 4] = [
    ("slew", "function.swing", Some("imu_cab")),
    ("boom", "function.boom", Some("imu_boom")),
    ("stick", "function.stick", Some("imu_stick")),
    ("bucket", "function.curl", None),
];

fn depth(scene: &Scene, mut n: NodeId) -> usize {
    let mut d = 0;
    while let Some(p) = scene.node(n).parent {
        n = p;
        d += 1;
    }
    d
}

fn link(body: &str, mesh: &str, joint: &str, tool: Option<&str>, imu: Option<&str>) -> Link {
    Link {
        body: body.to_owned(),
        mesh: mesh.to_owned(),
        joint: Some(joint.to_owned()),
        tool: tool.map(str::to_owned),
        parent: None,
        material: None,
        imu: imu.map(str::to_owned),
        aim: None,
        range: None,
        offset: None,
        mass: None,
        inertia_skip: Vec::new(),
    }
}

/// The links and rams `machine`'s mod states, with the spec's figures on them.
///
/// # Errors
/// The mod's arm is not a swing, a boom, a stick and a tool on a two-bar.
pub fn rig(machine: &Machine, loaded: &Loaded) -> Result<(Vec<Link>, Vec<Ram>)> {
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    let id = |name: &str| v.node(scene, name).with_context(|| format!("{}: no node `{name}`", machine.name));
    let drawn = |t: &'_ MovingTool| t.delayed.clone().unwrap_or_else(|| t.node.clone());
    let attacher = id(&v.attachers.first().context("an excavator has an attacher")?.node)?;
    let rotating: Vec<&MovingTool> =
        v.tools.iter().filter(|t| matches!(t.motion, Some(Motion::Rotation { .. }))).collect();
    let carries = |t: &&MovingTool| {
        [t.node.clone(), drawn(t)].iter().any(|n| v.node(scene, n).is_some_and(|n| scene.is_under(attacher, n)))
    };
    let last = rotating.iter().rposition(carries).context("a tool above the attacher")?;
    let chain: Vec<&MovingTool> = rotating[..=last]
        .iter()
        .copied()
        .filter(|t| !machine.fixed_tools.contains(&t.node))
        .collect();
    let names: &[(&str, &str, Option<&str>)] = match chain.len() {
        5 => &TWO_PIECE,
        4 => &ONE_PIECE,
        n => bail!("{}: an arm of {n} tools", machine.name),
    };

    // The house's art: the swing's node if the boom hangs from it, else the
    // `<movingPart>` that carries the boom's art, else the top of its branch.
    let swing = id(&chain[0].node)?;
    let boom = id(&drawn(chain[1]))?;
    let carrier = v
        .parts
        .iter()
        .filter_map(|p| v.node(scene, &p.node))
        .filter(|&p| p != boom && scene.is_under(boom, p))
        .max_by_key(|&p| depth(scene, p));
    let house = if scene.is_under(boom, swing) {
        swing
    } else if let Some(part) = carrier {
        part
    } else {
        let mut n = boom;
        while let Some(p) = scene.node(n).parent {
            if scene.is_under(swing, p) {
                break;
            }
            n = p;
        }
        n
    };

    let mut links: Vec<Link> = Vec::new();
    for (i, (tool, (body, joint, imu))) in chain.iter().zip(names).enumerate() {
        let mesh = if i == 0 { scene.path_of(house) } else { drawn(tool) };
        links.push(link(body, &mesh, joint, Some(&tool.node), *imu));
    }
    let bucket = links.pop().context("a tool")?;

    let two_bar = v
        .parts
        .iter()
        .find(|p| p.local_reference.is_some() && p.reference_point.is_some())
        .context("a two-bar linkage")?;
    let far = two_bar.local_reference.clone().context("checked")?;
    let coupler = v.parts.iter().find(|p| p.node == far).context("the two-bar's second part")?;
    let aim = coupler.reference_point.clone().context("the two-bar's reference")?;
    links.push(Link {
        parent: Some("stick".into()),
        material: Some("exc_linkage_steel".into()),
        aim: Some(far.clone()),
        ..link("dogbone", &two_bar.node, "link.dogbone", None, Some("imu_dogbone"))
    });
    links.push(Link {
        parent: Some("dogbone".into()),
        material: Some("exc_linkage_steel".into()),
        aim: Some(aim),
        ..link("coupler", &far, "link.coupler", None, None)
    });
    links.push(Link { parent: Some("stick".into()), material: Some("exc_bucket".into()), ..bucket });

    // Which link a node rides: the innermost whose art or tool holds it.
    let mut anchors: Vec<(NodeId, usize, String)> = Vec::new();
    for l in &links {
        for name in [Some(l.mesh.as_str()), l.tool.as_deref()].into_iter().flatten() {
            let n = id(name)?;
            anchors.push((n, depth(scene, n), l.body.clone()));
        }
    }
    let body_of = |n: NodeId| {
        anchors
            .iter()
            .filter(|(a, ..)| scene.is_under(n, *a))
            .max_by_key(|(_, d, _)| *d)
            .map(|(.., b)| b.as_str())
    };
    let two_piece = chain.len() == 5;
    let mut rams = Vec::new();
    for part in v.parts.iter().filter(|p| !p.rods.is_empty()) {
        let Some(eye) = &part.reference_point else { continue };
        let (Ok(barrel), Ok(eye)) = (id(&part.node), id(eye)) else { continue };
        let (Some(base), Some(rod)) = (body_of(barrel), body_of(eye)) else { continue };
        if base == rod {
            continue;
        }
        // A curl ram pinned to the coupler's own node (the ZX300's
        // `bucketLink`) is on the pin it shares with the dogbone.
        let rod = if rod == "coupler" && v.node(scene, &far) == Some(eye) { "dogbone" } else { rod };
        let role = match rod {
            "boom_lower" => "boom",
            "boom" if two_piece => "knuckle",
            "boom" => "boom",
            "stick" => "stick",
            "dogbone" => "curl",
            _ => continue,
        };
        rams.push(Ram {
            part: part.node.clone(),
            role: role.to_owned(),
            base: base.to_owned(),
            rod: rod.to_owned(),
            pivot_range: machine.ram_pivot.get(role).copied(),
        });
    }
    for link in links.iter().filter(|l| l.joint.as_deref().is_some_and(|j| j.starts_with("function.") && j != "function.swing")) {
        let role = link.joint.as_deref().unwrap_or_default().trim_start_matches("function.");
        if !rams.iter().any(|r| r.role == role) {
            bail!("{}: no ram of the mod moves `{}` (function.{role}): its `<movingPart>` with a rod is missing, or its eye rides no link the arm has", machine.name, link.body);
        }
    }
    for l in &mut links {
        if let Some(figures) = machine.arm.get(&l.body) {
            l.mass = figures.mass;
            l.range = figures.range;
            l.offset = figures.offset;
            l.inertia_skip.clone_from(&figures.inertia_skip);
        }
    }
    Ok((links, rams))
}

/// Each road wheel's node (what FS links its tyre and rim under) and the body
/// it becomes, by where it stands.
///
/// # Errors
/// A wheel names a node the mod does not have.
pub fn wheels(machine: &Machine, loaded: &Loaded) -> Result<BTreeMap<String, String>> {
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    let world: Vec<_> = scene.worlds().into_iter().map(affine_z_up).collect();
    let mut hubs = Vec::new();
    for wheel in &v.wheels {
        let name = wheel.drive.clone().unwrap_or_else(|| wheel.repr.clone());
        let node = v.node(scene, &name).with_context(|| format!("{}: no wheel `{name}`", machine.name))?;
        hubs.push((name, world[node.index()].translation));
    }
    let middle = hubs.iter().map(|h| h.1.x).sum::<f64>() / hubs.len().max(1) as f64;
    Ok(hubs
        .into_iter()
        .map(|(name, p)| {
            let end = if p.x > middle { "front" } else { "rear" };
            let side = if p.y > 0.0 { "left" } else { "right" };
            (name, format!("wheel_{end}_{side}"))
        })
        .collect())
}

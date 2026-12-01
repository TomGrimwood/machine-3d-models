//! The importer's own reading of a mod, taken onto a [`Forge`]: the bodies,
//! joints, loops and couplings `i3d-to-mjcf` finds in what moves, weighed as
//! FS weighs its components. A class renames, re-hangs and trims the rig, then
//! adopts it and adds what no mod states: names, oil and drive.

use std::collections::HashMap;

use anyhow::{Context, Result};
use glam::DVec3;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::rig::{JointKind, Rig};
use i3d_to_mjcf::{Options, StartPose};

use crate::el::El;
use crate::excavator::{limited, sweep};
use crate::forge::{Forge, Inertial, v3};

/// How the adopted joints and loops are damped and held.
#[derive(Clone, Copy, Debug)]
pub struct Feel {
    pub damping: f64,
    pub armature: f64,
    /// The least a body may weigh, kg: the importer's share of a component
    /// leaves pins and shafts at grams.
    pub min_mass: f64,
}

/// The importer's rig of the mod being built, in the forge's pose.
///
/// # Errors
/// The scene has no nodes.
pub fn read(f: &Forge) -> Result<Rig> {
    let options = Options {
        pose: StartPose::Authored,
        data_dirs: f.data.clone(),
        ..Options::default()
    };
    i3d_to_mjcf::rig::build(
        &f.loaded.vehicle,
        &f.loaded.scene,
        &f.loaded.shapes,
        &options,
    )
}

/// The body a node rides: its own, or its nearest ancestor's.
#[must_use]
pub fn body_of(rig: &Rig, f: &Forge, mut node: NodeId) -> Option<usize> {
    loop {
        if let Some(b) = rig.body_of(node) {
            return Some(b);
        }
        node = f.loaded.scene.node(node).parent?;
    }
}

/// The joint called `name`: its body and index there.
fn find(rig: &Rig, name: &str) -> Option<(usize, usize)> {
    rig.bodies.iter().enumerate().find_map(|(b, body)| {
        body.joints
            .iter()
            .position(|j| j.name == name)
            .map(|j| (b, j))
    })
}

/// Rename a joint, and the couplings that name it.
///
/// # Errors
/// No such joint.
pub fn rename_joint(rig: &mut Rig, from: &str, to: &str) -> Result<()> {
    let (b, j) = find(rig, from).with_context(|| format!("no joint `{from}`"))?;
    rig.bodies[b].joints[j].name = to.to_owned();
    for c in &mut rig.couplings {
        for end in [&mut c.leader, &mut c.follower] {
            if end == from {
                *end = to.to_owned();
            }
        }
    }
    Ok(())
}

/// Turn a joint's positive way round, keeping every coupling true.
///
/// # Errors
/// No such joint.
pub fn flip(rig: &mut Rig, name: &str) -> Result<()> {
    let (b, j) = find(rig, name).with_context(|| format!("no joint `{name}`"))?;
    let joint = &mut rig.bodies[b].joints[j];
    joint.axis = -joint.axis;
    joint.range = joint.range.map(|[lo, hi]| [-hi, -lo]);
    for c in &mut rig.couplings {
        if c.leader == name {
            // f(-x): odd powers turn.
            c.poly[0] = -c.poly[0];
            c.poly[2] = -c.poly[2];
        }
        if c.follower == name {
            c.poly = c.poly.map(|k| -k);
        }
    }
    Ok(())
}

/// Hang `body` from `parent` instead: the rig is in world frames, so only
/// the tree changes.
pub fn rehang(rig: &mut Rig, body: usize, parent: usize) {
    rig.bodies[body].parent = Some(parent);
}

/// Take bodies out with what ties to them: loops, couplings, and their
/// joints. Their children must be re-hung first.
pub fn prune(rig: &mut Rig, gone: &[usize]) {
    let joints: Vec<String> = gone
        .iter()
        .flat_map(|&b| rig.bodies[b].joints.iter().map(|j| j.name.clone()))
        .collect();
    rig.couplings
        .retain(|c| !joints.contains(&c.leader) && !joints.contains(&c.follower));
    rig.closures
        .retain(|c| !gone.contains(&c.body) && !gone.contains(&c.other));
    rig.actuators.retain(|a| !joints.contains(&a.joint));
    let mut map = HashMap::new();
    let mut kept = Vec::new();
    for (i, body) in std::mem::take(&mut rig.bodies).into_iter().enumerate() {
        if !gone.contains(&i) {
            map.insert(i, kept.len());
            kept.push(body);
        }
    }
    for body in &mut kept {
        body.parent = body.parent.and_then(|p| map.get(&p).copied());
    }
    for c in &mut rig.closures {
        c.body = map[&c.body];
        c.other = map[&c.other];
    }
    rig.bodies = kept;
}

/// Claim every body's node, so a sweep stops at it and what hangs below rides
/// it. Before [`crate::skins::discover`], which needs to know every owner.
pub fn claim(f: &mut Forge, rig: &Rig) {
    for body in &rig.bodies {
        if let Some(node) = body.node {
            f.claimed.insert(node);
            f.owners.insert(node, body.name.clone());
        }
    }
}

/// Build every body of `rig` on the forge, with its art, collision, joints
/// and mass, and its loops and couplings. Returns each rig body's forge body.
///
/// # Errors
/// A collision shape cannot be written.
pub fn adopt(f: &mut Forge, rig: &Rig, feel: Feel) -> Result<Vec<usize>> {
    let mut index = Vec::with_capacity(rig.bodies.len());
    for body in &rig.bodies {
        let parent = body.parent.map(|p| index[p]);
        let at = f.add_body(&body.name, parent, body.frame);
        for j in &body.joints {
            let kind = match j.kind {
                JointKind::Hinge => "hinge",
                JointKind::Slide => "slide",
                JointKind::Ball => "ball",
            };
            let mut el = El::new("joint")
                .with("name", j.name.clone())
                .with("type", kind)
                .with("pos", v3(body.frame.local_point(j.pos)))
                .with("damping", (feel.damping + j.damping).to_string())
                .with("armature", feel.armature.to_string());
            if j.kind != JointKind::Ball {
                el.set("axis", v3(body.frame.local_dir(j.axis)));
            }
            if j.stiffness > 0.0 {
                el.set("stiffness", j.stiffness.to_string());
            }
            if let Some([lo, hi]) = j.range {
                el = limited(el, lo, hi);
            }
            f.bodies[at].items.push(el);
        }
        let inertial = body.inertial.map_or(
            Inertial {
                pos: DVec3::ZERO,
                mass: feel.min_mass,
                diagonal: DVec3::splat(feel.min_mass * 0.01),
            },
            |i| {
                let scale = (feel.min_mass / i.mass).max(1.0);
                let floor = DVec3::splat(feel.min_mass * 0.01);
                Inertial {
                    pos: i.com,
                    mass: i.mass * scale,
                    diagonal: (i.diagonal * scale).max(floor),
                }
            },
        );
        f.bodies[at].inertial = Some(inertial);
        if let Some(node) = body.node {
            let pieces = sweep(f, node, body.frame);
            f.dress(at, &pieces, "exc_brand");
            let hull = f.collect(node, body.frame, true);
            f.add_collision(at, &hull)?;
        }
        index.push(at);
    }
    for c in &rig.closures {
        let (body, other) = (&rig.bodies[c.body], &rig.bodies[c.other]);
        f.equality.push(
            El::new("connect")
                .with("name", format!("{}_closes", body.name))
                .with("body1", body.name.clone())
                .with("body2", other.name.clone())
                .with("anchor", v3(body.frame.local_point(c.anchor)))
                .with("solref", "0.004 1")
                .with("solimp", "0.9 0.95 0.001"),
        );
    }
    for c in &rig.couplings {
        let [a, b, c3, d] = c.poly;
        f.equality.push(
            El::new("joint")
                .with("name", format!("{}_follows", c.follower))
                .with("joint1", c.follower.clone())
                .with("joint2", c.leader.clone())
                .with("polycoef", format!("0 {a:.7} {b:.7} {c3:.7} {d:.7}"))
                .with("solref", "0.004 1")
                .with("solimp", "0.95 0.99 0.001"),
        );
    }
    Ok(index)
}
